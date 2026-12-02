#!/usr/bin/env python3
# Copyright 2026 Roland Arsenault, UNH CCOM
# All rights reserved.
#
# Software License Agreement (BSD 2-Clause Simplified License)
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions
# are met:
#
#  * Redistributions of source code must retain the above copyright
#    notice, this list of conditions and the following disclaimer.
#  * Redistributions in binary form must reproduce the above
#    copyright notice, this list of conditions and the following
#    disclaimer in the documentation and/or other materials provided
#    with the distribution.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
# "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
# LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
# FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
# COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
# INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
# BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
# LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
# CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
# LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
# ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.

"""
Start the whole demo under the launch manager: the one command.

``ros2 run marine_simulation demo_manager.py`` runs the ``demo`` profile: the boats, CAMP on the
demo's own settings, the target-area publisher, the coverage scorer and, once CAMP is up, the
window placement. ``--profile headless`` leaves CAMP and the placement out. The manager converges
every boat's lifecycle nodes to active, so a lost ``change_state`` reply (issue #96) no longer
leaves a boat dead, and closing CAMP stops everything and ends this process. CAMP comes back
with the window and map view it saved when it last closed; ``--camp-fresh`` discards them for a
start (the fitted view is only the default of a first start). rqt is imported from the shipped
perspective file on a first start and with ``--rqt-fresh``, and comes back as it was after.
``ros2 run launch_manager_proto launch_manager_proto status`` shows what it is doing.

Every run is recorded (the ``record`` group, ``config/demo_record.yaml``) into a new run
directory, ``~/data/logs/demo/<YYYYMMDD-HHMMSS>/bag`` (``$DEMO_LOG_ROOT`` instead of
``~/data/logs/demo``; ``run_demo.sh`` makes the run directory, writes its ``console.log`` there
and passes it as ``$DEMO_RUN_DIR``). ``--no-record`` switches it off. With less free disk than
the configuration's ``min_free_gb`` the demo runs without recording. Nothing here deletes or
overwrites anything under the log root.
``scripts/run_demo.sh`` is the helper's command; it finds this machine's files and calls this,
with ``--clean-shm``: clear what killed Fast DDS participants left in ``/dev/shm`` before the
groups start (off by default, since those files can be the same user's other ROS work).

Everything that would make the display wrong is refused before anything starts, with the
reason, as ``THE DEMO DID NOT START: ...`` and exit status 2: another demo running, a CAMP
already open, a missing or unusable file, a session the windows cannot be placed in.

The boat names come from the roster only: the manager configuration
(``config/demo_manager.yaml``) is written with placeholders that this script fills in.
"""

import argparse
import os
import re
import shutil
import subprocess
import sys
import tempfile
from typing import Dict, List, Sequence, Tuple

from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
from launch_manager_proto.config import ArgumentSpec
from marine_simulation import demo_nav
from marine_simulation import demo_record
from marine_simulation import demo_support
from marine_simulation import roster
import yaml

# Lifecycle nodes each boat runs (counted from a live run of demo_boats_launch.py). The
# manager calls the boats READY only once it has seen this many per boat, so a node that
# never appeared is reported ("N of M expected lifecycle nodes seen") instead of ignored.
# The CUBE is not per boat (the cube group runs the one for all of them).
MIN_LIFECYCLE_NODES_PER_BOAT = 8


def boats_regex(names: Sequence[str]) -> str:
    """Return the alternation matching the namespaces of these boats."""
    return '|'.join(re.escape(n) for n in names)


def scorer_template_path() -> str:
    """Return the scorer package's example parameter file, the template of the real ones."""
    return os.path.join(get_package_share_directory('coverage_assessment'),
                        'config', 'coverage_assessment.yaml')


def scorer_parameters(boats: Sequence, template: dict = None) -> dict:
    """
    Return the coverage_assessment parameters scoring the one fused CUBE grid.

    The scorer's ``map_frame`` is the grid's fixed ``demo_survey`` frame (``demo_cube``);
    its tide frames are the first boat's (every boat sees the same simulated tide).
    """
    if template is None:
        with open(scorer_template_path()) as f:
            template = yaml.safe_load(f)
    return demo_support.scorer_parameters(template, boats)


def boats_launch_arguments(spec, items: Sequence[str], declared: Sequence[str] = None) -> Dict:
    """
    Return the extra ``name:=value`` arguments for the ``boats`` group, checked.

    A name must be declared by ``demo_boats_launch.py`` (read from the launch file itself) and
    must not be one the configuration already gives the group (``--boats``, ``--roster``,
    ``--no-joysticks``/``--joysticks`` and the lifecycle guard are set by the manager).
    """
    if not items:
        return {}
    if 'boats' not in spec.groups:
        raise ValueError('this configuration has no boats group to give %s to' % ' '.join(items))
    if declared is None:
        declared = demo_support.declared_launch_arguments()
    return demo_support.parse_launch_arguments(
        items, declared, list(spec.groups['boats'].arguments))


def apply_discovery_server(spec, enabled: bool) -> None:
    """
    Keep the ``discovery`` group only when the Fast DDS discovery server is wanted.

    The configuration lists the group in every profile and makes ``boats`` require it; off
    (the default), both are taken out again, so nothing starts and nothing waits for it.
    """
    if enabled:
        return
    for name, members in spec.profiles.items():
        spec.profiles[name] = [g for g in members if g != 'discovery']
    spec.groups.pop('discovery', None)
    for group in spec.groups.values():
        group.requires = [g for g in group.requires if g != 'discovery']
        group.follows = [g for g in group.follows if g != 'discovery']


def apply_nav_map(spec, enable_nav: bool) -> None:
    """
    Keep the ``nav_map`` group (the costmaps' shared map server) only with ``--nav``.

    The configuration lists it in every profile and makes ``boats`` require it, so with
    nav the map is latched before the costmaps subscribe; without nav there are no
    costmaps, so the group and the requirement go, as ``apply_discovery_server`` does.
    """
    if enable_nav:
        return
    for name, members in spec.profiles.items():
        spec.profiles[name] = [g for g in members if g != 'nav_map']
    spec.groups.pop('nav_map', None)
    for group in spec.groups.values():
        group.requires = [g for g in group.requires if g != 'nav_map']
        group.follows = [g for g in group.follows if g != 'nav_map']


def default_record_config(share: str) -> str:
    """Return the installed recording configuration (what is recorded)."""
    return os.path.join(share, 'config', 'demo_record.yaml')


def drop_group(spec, name: str) -> None:
    """Take ``name`` out of every profile (the group stays defined, and is never started)."""
    for profile, members in spec.profiles.items():
        spec.profiles[profile] = [g for g in members if g != name]


def prepare_recording(enabled: bool, run_dir: str, config_path: str, environ,
                      min_free_gb: float = None, usage=None) -> Tuple[str, List[str]]:
    """
    Return the run directory to record into (``''``: no recording) and the lines to print.

    ``run_dir`` (``--run-dir`` or ``$DEMO_RUN_DIR``, which ``run_demo.sh`` sets to the
    directory holding this run's console log) is used when given and created when missing;
    otherwise a new one is made under the log root. A run directory is never chosen by
    reusing an old one, and the bag inside it is a name not yet taken (``demo_record``).
    Not recording is never an error: the reason is printed and the demo starts.
    """
    if not enabled:
        return '', ['Recording is off (--no-record).']
    try:
        config = demo_record.load_config(config_path)
    except (OSError, ValueError, yaml.YAMLError) as error:
        return '', ['WARNING: NOT RECORDING: the recording configuration: %s' % error]
    threshold = config['min_free_gb'] if min_free_gb is None else min_free_gb
    root = demo_record.log_root(environ)
    where = run_dir or root
    kwargs = {'usage': usage} if usage else {}
    try:
        ok, line = demo_record.check_free_space(where, threshold, **kwargs)
    except OSError as error:
        return '', ['WARNING: NOT RECORDING: cannot measure the free disk space of %s: %s'
                    % (where, error)]
    if not ok:
        return '', ['WARNING: ' + line]
    try:
        if run_dir:
            run_dir = os.path.abspath(os.path.expanduser(run_dir))
            os.makedirs(run_dir, exist_ok=True)
        else:
            run_dir = demo_record.new_run_dir(root)
    except OSError as error:
        return '', ['WARNING: NOT RECORDING: cannot make the run directory: %s' % error]
    return run_dir, [line[0].upper() + line[1:],
                     'Recording into %s' % os.path.join(run_dir, demo_record.BAG_NAME)]


def discovery_environment(enabled: bool, environ) -> Dict[str, str]:
    """
    Return the ROS environment of this demo's discovery: ``{}`` for plain peer-to-peer.

    With ``enabled`` it is ``ROS_DISCOVERY_SERVER`` for this ROS domain's server (every group
    inherits it). The manager's own participant is a super client whenever the demo goes
    through a server (``ROS_SUPER_CLIENT``), since it must see every boat's nodes; that
    variable is applied to the manager's node only (``run_manager(node_environment=...)``).
    """
    if not enabled:
        return {}
    return {demo_support.DISCOVERY_SERVER_VARIABLE: demo_support.discovery_server_address(
        demo_support.domain_id(environ))}


def substitutions(names: Sequence[str], boats_argument: str, enable_joysticks: bool,
                  scorer_params: str, roster_file: str, joystick_config: str,
                  layout_config: str, target_file: str,
                  camp_fresh: bool = False, rqt_fresh: bool = False,
                  enable_nav: bool = False, enable_watchdog: bool = True,
                  discovery_port: int = 0, enable_ais: bool = True,
                  enable_auto_reset: bool = True,
                  record_run_dir: str = '', record_config: str = '',
                  record_min_free_gb: str = '') -> Dict[str, str]:
    """Return the values for the ``${placeholders}`` of ``demo_manager.yaml``."""
    return {
        'record_run_dir': record_run_dir,
        'record_config': record_config,
        'record_min_free_gb': record_min_free_gb,
        'discovery_port': str(discovery_port),
        'boats': boats_argument,
        'boats_regex': boats_regex(names),
        'boats_expect': str(demo_nav.lifecycle_nodes_per_boat(
            MIN_LIFECYCLE_NODES_PER_BOAT, enable_nav) * len(names)),
        # nav2's own lifecycle manager owns these; the manager leaves them alone
        'boats_exclude': demo_nav.nav_exclude_regex(names),
        'enable_nav': 'true' if enable_nav else 'false',
        'enable_watchdog': 'true' if enable_watchdog else 'false',
        'enable_ais': 'true' if enable_ais else 'false',
        'enable_auto_reset': 'true' if enable_auto_reset else 'false',
        'enable_joysticks': 'true' if enable_joysticks else 'false',
        'scorer_params': scorer_params,
        'roster_file': roster_file,
        'joystick_config': joystick_config,
        'layout_config': layout_config,
        'target_file': target_file,
        'camp_fresh': 'true' if camp_fresh else 'false',
        'rqt_fresh': 'true' if rqt_fresh else 'false',
    }


def check_layout_tool(layout: str, tool: str = None) -> None:
    """
    Raise ``ValueError`` with the reason unless the windows can be placed on this session.

    Runs ``place_windows.py --check`` (X11, ``wmctrl``, a layout that parses, the monitors it
    names connected), the same check ``run_demo.sh`` makes, from beside this script.
    """
    tool = tool or os.environ.get('DEMO_PLACE_WINDOWS') or os.path.join(
        os.path.dirname(os.path.abspath(__file__)), 'place_windows.py')
    try:
        result = subprocess.run([tool, '--check', '--layout', layout], capture_output=True,
                                text=True, timeout=60)
    except (OSError, subprocess.SubprocessError) as error:
        raise ValueError('cannot run the window placement check %s: %s' % (tool, error)) \
            from None
    if result.returncode != 0:
        reason = (result.stderr or result.stdout).strip() or 'exit status %d' % result.returncode
        raise ValueError('the windows cannot be laid out: %s'
                         % reason.replace('place_windows: ', '', 1))


def check_target_tool(target: str, tool: str = None) -> None:
    """
    Raise ``ValueError`` with the reason unless ``target`` is a CAMP file the publisher accepts.

    Runs ``publish_survey_area.py --check``: without it a malformed file would only show as a
    publisher node that appears in the graph, publishes nothing and exits.
    """
    tool = tool or os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                'publish_survey_area.py')
    try:
        result = subprocess.run([tool, '--check', target], capture_output=True, text=True,
                                timeout=60)
    except (OSError, subprocess.SubprocessError) as error:
        raise ValueError('cannot run the target area check %s: %s' % (tool, error)) from None
    if result.returncode != 0:
        reason = (result.stderr or result.stdout).strip() or 'exit status %d' % result.returncode
        raise ValueError('the target area file cannot be used: %s'
                         % reason.replace('publish_survey_area: ', '', 1))


def preflight(members: Sequence[str], enable_joysticks: bool, joystick_config: str,
              layout_config: str, target_file: str, check_layout=None, camp_pids=None,
              check_target=None) -> None:
    """
    Refuse, with the reason, what would make the groups of ``members`` start wrong.

    Raises ``ValueError``. Run before any group starts, so a missing file, a running CAMP or
    a session without X11 stops the demo plainly instead of leaving a half-started display.
    """
    if 'boats' in members and enable_joysticks:
        demo_support.require_file(joystick_config, 'joystick file')
    if 'camp' in members or 'target_area' in members:
        demo_support.require_file(target_file, 'target area file')
        (check_target or check_target_tool)(target_file)
    if 'camp' in members:
        pids = (camp_pids or demo_support.running_camp_pids)()
        if pids:
            raise ValueError('CAMP is already running (process %s); close it first so the demo '
                             'starts its own CAMP' % ', '.join(map(str, pids)))
    if 'layout' in members:
        demo_support.require_file(layout_config, 'layout file')
        (check_layout or check_layout_tool)(layout_config)


def non_empty(text: str) -> str:
    """Return ``text``; an empty value is refused, never replaced by a default."""
    if not text.strip():
        raise argparse.ArgumentTypeError('needs a value, not an empty string')
    return text


def build_parser() -> argparse.ArgumentParser:
    # no abbreviations: run_demo.sh reads the full option names to decide which files it needs
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--profile', type=non_empty,
                        help='profile to start (default: the configured one)')
    parser.add_argument('--boats', default='',
                        help='comma separated boat names (default: the whole roster)')
    parser.add_argument('--roster', type=non_empty,
                        help='roster file (default: the installed one)')
    parser.add_argument('--config', type=non_empty,
                        help='manager configuration (default: the installed one)')
    parser.add_argument('--no-joysticks', action='store_true',
                        help='do not start the joy_linux drivers (pads not plugged in)')
    parser.add_argument('--nav', action=argparse.BooleanOptionalAction, default=False,
                        help='run the navigation stack on every boat (mission_manager and the '
                             'real ben_project11 nav2 bring-up); off unless given')
    parser.add_argument('--discovery-server', action=argparse.BooleanOptionalAction,
                        default=False,
                        help='discover through one Fast DDS discovery server (the first group '
                             'of the profile, ROS_DISCOVERY_SERVER set for every group, port '
                             '11811 + the ROS domain) instead of peer to peer between every '
                             'process; off unless given. The ros2 command line then needs '
                             'ROS_SUPER_CLIENT=TRUE to see the whole graph')
    parser.add_argument('--watchdog', action=argparse.BooleanOptionalAction, default=True,
                        help='with --nav, run the joystick watchdog on every boat (an idle or '
                             'pad-less boat surveys its section); on unless --no-watchdog')
    parser.add_argument('--ais', action=argparse.BooleanOptionalAction, default=True,
                        help='with --nav, every boat sees the others as simulated AIS targets '
                             'in its costmaps, which its planned transits go around (not its '
                             'survey lines; scripts/demo_ais.py, the ais_layer of demo_nav); '
                             'on unless --no-ais')
    parser.add_argument('--auto-reset', action=argparse.BooleanOptionalAction, default=True,
                        help='with --nav and the watchdog, reset the demo by itself (the tide '
                             "panel's Reset: boats to their starts, grid and score cleared) "
                             'once the survey covers 70 %% of the target area and every boat has '
                             'been autonomous for 30 s, at most every 120 s '
                             '(scripts/demo_auto_reset.py; the numbers are '
                             'config/demo_params.yaml, or auto_reset_coverage_threshold:=, '
                             'auto_reset_hold_s:=, auto_reset_min_interval_s:=); on unless '
                             '--no-auto-reset')
    parser.add_argument('--record', action=argparse.BooleanOptionalAction, default=True,
                        help='record the small topics of the run (pads, modes, poses, commands, '
                             'mission status, node logs; config/demo_record.yaml) into '
                             '~/data/logs/demo/<date-time>/bag; on unless --no-record')
    parser.add_argument('--run-dir', type=non_empty, metavar='DIR',
                        help="this run's directory, made when missing (default: "
                             '$DEMO_RUN_DIR, which run_demo.sh sets beside the console log, '
                             'else a new one under $DEMO_LOG_ROOT or ~/data/logs/demo)')
    parser.add_argument('--record-config', type=non_empty, metavar='FILE',
                        help='what to record (default: the installed demo_record.yaml)')
    parser.add_argument('--record-min-free-gb', type=float, metavar='GB',
                        help='free disk space below which the demo runs without recording '
                             "(default: the recording configuration's min_free_gb)")
    parser.add_argument('--joysticks', type=non_empty, metavar='FILE',
                        help="this computer's gamepad bindings (default: the installed example)")
    layout = parser.add_mutually_exclusive_group()
    layout.add_argument('--layout', type=non_empty, metavar='FILE',
                        help="this computer's window layout (default: the installed example)")
    layout.add_argument('--no-layout', action='store_true',
                        help='do not move the windows')
    parser.add_argument('--no-keeper', action='store_true',
                        help='do not reset a boat that strays off the map to its start '
                             '(demo_boat_keeper.py; the keeper allows the target area plus '
                             'margin_m:= metres, 400 by default)')
    parser.add_argument('--target', type=non_empty, metavar='FILE',
                        help='saved CAMP file holding the target survey area (default: the '
                             'installed demo polygon); CAMP opens it and the scorer uses it')
    parser.add_argument('--camp-fresh', action='store_true',
                        help='discard the window and map view CAMP saved when it last closed '
                             '(a first start); otherwise CAMP comes back as it was closed')
    parser.add_argument('--rqt-fresh', action='store_true',
                        help='import the shipped rqt perspective again (Survey Coverage and one '
                             'Ping Profile per boat), replacing the one rqt stored (a first '
                             'start); otherwise rqt comes back as it was closed')
    parser.add_argument('--clean-shm', action=argparse.BooleanOptionalAction, default=False,
                        help='just before the groups start, run "fastdds shm clean" and remove '
                             'every empty /dev/shm/fastrtps_* file older than 30 s (not the '
                             '_el/_sl locks), which would stall every new participant on this '
                             'computer. These files can belong to any ROS process of this user, '
                             'on any domain and not only a demo, so this can disturb your other '
                             'ROS work; off unless given (run_demo.sh gives it)')
    parser.add_argument('launch_args', nargs='*', metavar='name:=value',
                        help='more arguments of the boats launch (demo_boats_launch.py), '
                             'for example tide_speed_factor:=1; the ones the options above '
                             'set are refused')
    return parser


def main(argv: List[str] = None) -> int:
    args = build_parser().parse_args(argv)
    from launch_manager_proto.config import ConfigError, load_config
    from launch_manager_proto.manager import run_manager

    share = get_package_share_directory('marine_simulation')
    roster_file = os.path.abspath(os.path.expanduser(
        args.roster or os.path.join(share, 'config', 'demo_roster.yaml')))
    try:
        boats = roster.select_boats(roster.load_roster(roster_file), args.boats)
    except (ValueError, OSError, yaml.YAMLError) as error:
        print('roster problem: %s' % error, file=sys.stderr)
        return 2
    names = [b.name for b in boats]
    joysticks = os.path.abspath(os.path.expanduser(
        args.joysticks or os.path.join(share, 'config', 'demo_joysticks.yaml')))
    layout = os.path.abspath(os.path.expanduser(
        args.layout or os.path.join(share, 'config', 'demo_layout.yaml')))
    target = os.path.abspath(os.path.expanduser(
        args.target or os.path.join(share, 'config', 'demo_target_polygon_camp.json')))
    record_config = os.path.abspath(os.path.expanduser(
        args.record_config or default_record_config(share)))
    try:
        discovery_env = discovery_environment(args.discovery_server, os.environ)
        discovery_port = demo_support.discovery_server_port(
            demo_support.domain_id(os.environ)) if args.discovery_server else 0
    except ValueError as error:
        print('THE DEMO DID NOT START: %s' % error, file=sys.stderr)
        return 2
    try:
        demo_support.acquire_demo_lock(demo_support.state_dir())
    except (ValueError, OSError) as error:
        print('THE DEMO DID NOT START: %s' % error, file=sys.stderr)
        return 2
    state_dir = tempfile.mkdtemp(prefix='demo_manager_')
    try:
        scorer_path = os.path.join(state_dir, 'scorer_params.yaml')
        try:
            parameters = scorer_parameters(boats)
            with open(scorer_path, 'w') as f:
                yaml.safe_dump(parameters, f)
        except (ValueError, OSError, yaml.YAMLError, PackageNotFoundError, ImportError) as error:
            print('THE DEMO DID NOT START: cannot build the scorer parameters: %s: %s'
                  % (type(error).__name__, error), file=sys.stderr)
            return 2
        try:
            spec = load_config(
                args.config or os.path.join(share, 'config', 'demo_manager.yaml'),
                substitutions(names, args.boats, not args.no_joysticks, scorer_path,
                              roster_file, joysticks, layout, target, args.camp_fresh,
                              args.rqt_fresh, args.nav, args.watchdog, discovery_port,
                              args.ais, args.auto_reset, record_config=record_config,
                              record_min_free_gb=('' if args.record_min_free_gb is None
                                                  else repr(args.record_min_free_gb))))
        except ConfigError as error:
            print('configuration error:\n%s' % error, file=sys.stderr)
            return 2
        apply_discovery_server(spec, args.discovery_server)
        apply_nav_map(spec, args.nav)
        try:
            extra = boats_launch_arguments(spec, args.launch_args)
        except ValueError as error:
            print('THE DEMO DID NOT START: %s' % error, file=sys.stderr)
            return 2
        for name, value in extra.items():
            spec.groups['boats'].arguments[name] = ArgumentSpec(name, 'string', value)
        if args.profile:
            if args.profile not in spec.profiles:
                print('unknown profile %r; the configuration has %s'
                      % (args.profile, ', '.join(sorted(spec.profiles))), file=sys.stderr)
                return 2
            spec.default_profile = args.profile
        if args.no_layout:
            for name, members in spec.profiles.items():
                spec.profiles[name] = [g for g in members if g != 'layout']
        if args.no_keeper:
            drop_group(spec, 'keeper')
        try:
            preflight(spec.profiles[spec.default_profile], not args.no_joysticks, joysticks,
                      layout, target)
            if 'discovery' in spec.profiles[spec.default_profile]:
                demo_support.check_discovery_tool()
                demo_support.check_discovery_port_free(discovery_port)
        except ValueError as error:
            print('THE DEMO DID NOT START: %s' % error, file=sys.stderr)
            return 2
        if 'record' in spec.groups and 'record' in spec.profiles[spec.default_profile]:
            run_dir, lines = prepare_recording(
                args.record, args.run_dir or os.environ.get(demo_record.RUN_DIR_VARIABLE, ''),
                record_config, os.environ, args.record_min_free_gb)
            for line in lines:
                print(line, file=sys.stderr)
            if run_dir:
                spec.groups['record'].arguments['run_dir'] = ArgumentSpec(
                    'run_dir', 'string', run_dir)
            else:
                drop_group(spec, 'record')
        else:
            drop_group(spec, 'record')
        # every group inherits the server; only the manager's own node is a super client
        os.environ.update(discovery_env)
        node_environment = None
        if os.environ.get(demo_support.DISCOVERY_SERVER_VARIABLE):
            node_environment = {demo_support.SUPER_CLIENT_VARIABLE: 'TRUE'}
            # a super client exported in the caller's shell must not reach the groups either
            os.environ.pop(demo_support.SUPER_CLIENT_VARIABLE, None)
        # Only with --clean-shm (run_demo.sh passes it): a stale empty port file stalls every
        # new participant on the host, see clean_shared_memory. The lock is ours and every
        # check has passed, so no other demo is starting or stopping, but the lock is per home
        # directory and covers demos only: the files under /dev/shm can belong to any ROS
        # process of this user, on any domain (and the sticky /dev/shm keeps other users'
        # files out of reach). Just before the groups start.
        if args.clean_shm:
            print(demo_support.clean_shared_memory(), file=sys.stderr)
        return run_manager(spec, node_environment)
    finally:
        shutil.rmtree(state_dir, ignore_errors=True)


if __name__ == '__main__':
    sys.exit(main())
