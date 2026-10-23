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
Launch the demo boats: several simulated boats at once, with or without a navigation stack.

The boats come from ``config/demo_roster.yaml`` (the only place their names
appear). Each boat gets its own ROS namespace and TF frame prefix, its own
helm and sonar, and optionally a joystick. One shared ``asv_sim`` node simulates
all of them, and every boat's soundings go to the one CUBE of ``demo_cube_launch.py``
(``marine_simulation.demo_cube``), not to a CUBE per boat. See
``marine_simulation/README.md``.

The checks that stop a mis-wired demo from starting are plain functions at
module level (``load_roster``, ``select_boats``, ``assign_joysticks``,
``parse_bool``, ``check_datum_grids``, ...) so they can
be unit tested without a launch context.
"""

import glob
import os
import re
import sys
from typing import Callable, Dict, List, Optional, Sequence, Tuple

from ament_index_python.packages import get_package_prefix
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import ExecuteProcess
from launch.actions import GroupAction
from launch.actions import IncludeLaunchDescription
from launch.actions import OpaqueFunction
from launch.actions import SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command
from launch.substitutions import LaunchConfiguration
from launch.substitutions import PathJoinSubstitution
from launch.substitutions import TextSubstitution
from launch.utilities import perform_substitutions
from launch_ros.actions import Node
from launch_ros.actions import PushROSNamespace
from launch_ros.actions import SetParameter
from launch_ros.actions import SetParametersFromFile
from launch_ros.actions import SetRemap
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from launch_ros.utilities.evaluate_parameters import evaluate_parameter_dict
# The roster lives in the package so the launch manager can import it too.
from marine_simulation import ais_core
from marine_simulation import auto_reset_core
from marine_simulation import demo_costmap
from marine_simulation import demo_cube
from marine_simulation import demo_nav
from marine_simulation import demo_support
from marine_simulation import depth_contour
from marine_simulation.roster import Boat
from marine_simulation.roster import load_roster
from marine_simulation.roster import number
from marine_simulation.roster import parse_bool
from marine_simulation.roster import select_boats
import yaml

# The kernel joystick device a by-path link must resolve to (joy_linux reads the
# js API; an -event-joystick link resolves to eventN and reads as garbage).
_JS_DEVICE = re.compile(r'js[0-9]+')

# What a joystick file may say about a boat whose device is not there at launch
# (its ``when_missing`` key): refuse to start (the default, for by-path links: a
# missing pad is a wrong cable), or wait: the boat starts without it and joy_linux
# gets the path anyway (it retries opening a missing device every second).
MISSING_PAD_POLICIES = ('refuse', 'wait')

# Where chart_datum (mru_transform) looks for its geoid and VDatum grids when the
# launch does not override them. Without them it only warns and never publishes
# <boat>/chart_datum.
DATUM_ROOT = '~/data/world/datum'
GEOID_GRID = os.path.join('geoid', 'us_noaa_g2018u0.tif')
VDATUM_DIR = 'vdatum'

# Lifecycle nodes each boat runs (counted from a live run; demo_manager.py checks that its own
# copy of this number agrees). The guard below waits for this many per boat. The CUBE is not
# among them since it is one node for all boats (demo_cube_launch.py).
LIFECYCLE_NODES_PER_BOAT = 8
# The guard leaves a node alone until its state has been quiet this long, so a slow launch
# chain (which sends its transitions unconditionally) is never raced; rclpy lifecycle nodes
# die on a transition that is invalid for their state.
GUARD_SETTLE_SECONDS = 3.0
# It declares success once no new node has appeared for this long: the launch is still
# starting nodes for a while after the first ones are up.
GUARD_QUIET_SECONDS = 15.0
GUARD_TIMEOUT_SECONDS = 240.0
# The demo truth grid built by `ros2 run mbes_sim build_demo_bathy` with its land raised
# (see the README and demo_costmap). The launch uses it when it exists, else the grid as
# built (with a warning), and otherwise falls back to the packaged chart grid.
DEMO_GRID = demo_costmap.DEMO_GRID
DEMO_GRID_UNRAISED = demo_costmap.DEMO_GRID_UNRAISED
DEMO_GRID_ENV = demo_costmap.DEMO_GRID_ENV
BUILD_COMMAND = demo_costmap.BUILD_COMMAND

# asv_sim zeroes throttle and rudder after 0.5 s without a command, so a held
# stick needs the joystick driver to repeat faster than that (2 Hz) with margin.
MIN_AUTOREPEAT_HZ = 2.0

# config/demo_params.yaml next to this launch file (installed: share/marine_simulation/launch
# and share/marine_simulation/config), the node parameters of every boat
PARAMS_FILE = os.path.normpath(os.path.join(
    os.path.dirname(os.path.abspath(__file__)), '..', 'config', 'demo_params.yaml'))


class ScopedSetParameter(SetParameter):
    """
    SetParameter that stays inside its GroupAction.

    launch_ros appends to the existing ``global_params`` list in place, so once an
    outer scope has one, a nested group's parameters survive the end of that group
    and land on the next boat's nodes. This copies the list instead, which the
    group's scope then really does discard.
    """

    def execute(self, context):
        items = evaluate_parameter_dict(context, {self.name: self.value})
        existing = context.launch_configurations.get('global_params', [])
        context.launch_configurations['global_params'] = [*existing, *items.items()]


class ScopedSetRemap(SetRemap):
    """SetRemap that stays inside its GroupAction (same in-place list problem)."""

    def execute(self, context):
        src = perform_substitutions(context, self.src)
        dst = perform_substitutions(context, self.dst)
        existing = context.launch_configurations.get('ros_remaps', [])
        context.launch_configurations['ros_remaps'] = [*existing, (src, dst)]


def parse_float(text: str, what: str, low: float = None, high: float = None,
                positive: bool = False) -> float:
    """Parse a numeric launch argument; it must be finite (and positive if asked)."""
    try:
        value = float(text)
    except ValueError:
        raise ValueError('%s must be a number, got %r' % (what, text)) from None
    value = number(value, what, low, high)
    if positive and value <= 0.0:
        raise ValueError('%s must be greater than zero, got %s' % (what, text))
    return value


def optional_float(text: str, what: str, positive: bool = False) -> Optional[float]:
    """Parse a numeric launch argument that may be empty (empty: ``None``, not given)."""
    if not text.strip():
        return None
    return parse_float(text, what, positive=positive)


def parse_tide_speed_factor(text: str) -> float:
    """Parse ``tide_speed_factor``; 0 is allowed (asv_sim then holds the tide still)."""
    return parse_float(text, 'tide_speed_factor', low=0.0)


def parse_swath_angle(text: str) -> float:
    """Parse ``swath_angle`` (degrees): more than 0 and less than 180."""
    value = parse_float(text, 'swath_angle', positive=True)
    if value >= 180.0:
        raise ValueError('swath_angle must be less than 180 degrees, got %s' % text)
    return value


def parse_positive_int(text: str, what: str) -> int:
    """Parse an integer launch argument that must be at least 1."""
    try:
        value = int(text)
    except ValueError:
        raise ValueError('%s must be a whole number, got %r' % (what, text)) from None
    if value < 1:
        raise ValueError('%s must be at least 1, got %s' % (what, text))
    return value


def load_joystick_config(path: str) -> dict:
    """Read the joystick bindings file."""
    with open(path) as f:
        data = yaml.safe_load(f)
    if not isinstance(data, dict) or not isinstance(data.get('devices'), list):
        raise ValueError("%s: expected a 'devices' list" % path)
    return data


def _warn(message: str) -> None:
    print('[demo_boats_launch] ' + message, file=sys.stderr, flush=True)


def assign_joysticks(
        roster: Sequence[Boat], boats: Sequence[Boat], config: dict,
        exists: Callable[[str], bool] = os.path.exists,
        resolve: Callable[[str], str] = os.path.realpath,
        warn: Callable[[str], None] = _warn) -> Dict[str, str]:
    """
    Map each selected boat to its joystick device path, or raise.

    ``config['devices']`` pairs with the roster by position. Refusing to start
    is the point: two boats on one pad, or a boat on the wrong pad, only shows
    up as the wrong boat moving. A device must exist, must resolve to a kernel
    ``js<N>`` node (the ``-event-joystick`` link resolves to ``event<N>``, which
    ``joy_linux`` reads as garbage), and no two selected boats may resolve to the
    same node (two different links can name one pad).

    ``config['when_missing']`` (``MISSING_PAD_POLICIES``) decides about a device
    that is not there: ``refuse`` (the default) raises; ``wait`` keeps it in the
    assignment, says so through ``warn`` and skips the checks that need the
    device, so ``joy_linux`` opens the pad when it is plugged in. That is the
    plug-order mode (``/dev/input/js0``, ``js1``, ...: any number of pads).
    """
    policy = config.get('when_missing', 'refuse')
    if policy not in MISSING_PAD_POLICIES:
        raise ValueError('joystick when_missing = %r must be one of: %s'
                         % (policy, ', '.join(MISSING_PAD_POLICIES)))
    devices = config.get('devices')
    if not isinstance(devices, list) or not all(isinstance(d, str) and d for d in devices):
        raise ValueError('every joystick device must be a non-empty path string')
    if len(devices) != len(roster):
        raise ValueError('the roster has %d boats but the joystick config lists %d devices; '
                         'they pair by position' % (len(roster), len(devices)))
    duplicates = sorted({d for d in devices if devices.count(d) > 1})
    if duplicates:
        raise ValueError('the same joystick device is listed more than once: %s'
                         % ', '.join(duplicates))
    assignment = {b.name: devices[b.index] for b in boats}

    def describe(boat: Boat) -> str:
        return '%s (%s pad): %s' % (boat.name, boat.pad or 'no pad label', assignment[boat.name])

    absent = [b for b in boats if not exists(assignment[b.name])]
    if absent and policy == 'refuse':
        raise ValueError(
            'joystick device(s) not found; plug the pads into the labelled ports, check '
            "'ls -l /dev/input/by-path/ | grep -- -joystick$', or launch with "
            'enable_joysticks:=false:\n  ' + '\n  '.join(describe(b) for b in absent))
    # A missing device cannot be resolved, but its name can still give it away.
    wrong_name = [describe(b) for b in absent
                  if assignment[b.name].endswith('-event-joystick')]
    if wrong_name:
        raise ValueError(
            'joystick device(s) are not plugged in and are not kernel joystick links either; '
            "joy_linux needs the by-path link ending in '-joystick', not '-event-joystick':\n  "
            + '\n  '.join(wrong_name))
    for b in absent:
        warn('%s is not plugged in; the boat starts without a pad and joy_linux opens '
             'this device as soon as it appears' % describe(b))

    present = [b for b in boats if exists(assignment[b.name])]
    targets = {b.name: resolve(assignment[b.name]) for b in present}
    wrong_kind = ['%s resolves to %s' % (describe(b), targets[b.name])
                  for b in present if not _JS_DEVICE.fullmatch(os.path.basename(targets[b.name]))]
    if wrong_kind:
        raise ValueError(
            'joystick device(s) are not kernel joystick (js<N>) nodes; joy_linux needs '
            "the by-path link ending in '-joystick', not '-event-joystick':\n  "
            + '\n  '.join(wrong_kind))
    by_target = {}
    for b in present:
        by_target.setdefault(targets[b.name], []).append(b.name)
    shared = ['%s -> %s' % (', '.join(names), target)
              for target, names in sorted(by_target.items()) if len(names) > 1]
    if shared:
        raise ValueError('different joystick links resolve to the same device, so two boats '
                         'would share one pad: ' + '; '.join(shared))
    return assignment


def check_joystick_settings(deadzone: float, autorepeat_rate: float) -> None:
    """Raise if the joystick driver settings would make the boats unusable."""
    if not 0.0 <= deadzone < 1.0:
        raise ValueError('joystick deadzone = %s must be in [0, 1)' % deadzone)
    if autorepeat_rate <= MIN_AUTOREPEAT_HZ:
        raise ValueError(
            'joystick autorepeat_rate = %s Hz is too low: asv_sim zeroes throttle and rudder '
            'after 0.5 s without a command, so a held stick needs more than %s Hz'
            % (autorepeat_rate, MIN_AUTOREPEAT_HZ))


def require_package(package: str, hint: str, find: Callable[[str], str] = None) -> None:
    """Raise a plain message when an installed ROS package is missing."""
    if find is None:
        from ament_index_python.packages import get_package_prefix as find
    try:
        find(package)
    except Exception:  # PackageNotFoundError, or an unreadable index
        raise RuntimeError('the %s package is not installed (%s)' % (package, hint)) from None


def check_datum_grids(root: str = DATUM_ROOT) -> None:
    """
    Raise if the geoid or VDatum grids ``chart_datum`` loads are not on disk.

    ``chart_datum`` only warns about missing grids, and then never publishes
    ``<boat>/chart_datum`` or ``<boat>/chart_datum_mhhw``, so the launch would look
    healthy while every boat's TF tree stays incomplete.
    """
    root = os.path.expanduser(root)
    geoid = os.path.join(root, GEOID_GRID)
    vdatum = os.path.join(root, VDATUM_DIR)
    problems = []
    if not os.path.isfile(geoid):
        problems.append('geoid grid missing: %s' % geoid)
    if not glob.glob(os.path.join(vdatum, '*_mllw.gtx')):
        problems.append('no VDatum *_mllw.gtx grid in %s' % vdatum)
    if problems:
        raise RuntimeError(
            'chart_datum needs the datum grids under %s, which are not provisioned on this '
            'host (%s). Without them <boat>/chart_datum never appears.'
            % (root, '; '.join(problems)))


def asv_sim_parameters(
        boats: Sequence[Boat], tide_speed_factor: float, current_speed: float,
        grid_file: str = '', enc_dir: str = '') -> dict:
    """
    Return the ``asv_sim`` parameters for the selected boats.

    ``grid_file`` is the bathymetry the sonars sample; ``asv_sim`` grounds the boats on it
    (empty: boats still block each other but the sea floor and shore do not stop them).
    ``enc_dir`` holds the S-57 cells whose piers, pontoons, piles, beacons, rocks and wrecks
    block the boats (empty: charted objects do not); the buoys are left out
    (``demo_costmap.ENC_FOOTPRINTS``, the same list the nav costmap map gets).
    """
    params = {
        'platforms': [b.name for b in boats],
        'environment.tide.speed_factor': tide_speed_factor,
        'environment.current.speed': current_speed,
    }
    if grid_file:
        params['collision.grid_file'] = grid_file
    if enc_dir:
        params['collision.enc_dir'] = enc_dir
        params['collision.enc_footprints'] = list(demo_costmap.ENC_FOOTPRINTS)
    for b in boats:
        prefix = 'platforms.%s.' % b.name
        params[prefix + 'model'] = 'demo'
        params[prefix + 'start_lat'] = b.lat
        params[prefix + 'start_lon'] = b.lon
        params[prefix + 'start_heading'] = b.heading
        params[prefix + 'mru_frame'] = b.frame('motion_sensor')
    return params


def demo_model_file() -> str:
    """Return the asv_sim model file of the demo boats (also handed to asv_sim)."""
    return os.path.join(get_package_share_directory('asv_sim'), 'config', 'demo.yaml')


def read_hull(path: str) -> Tuple[float, float]:
    """
    Return (length, beam) in metres of the demo model from asv_sim's demo.yaml.

    CAMP draws each platform from the width and length platform_sender publishes,
    and asv_sim grounds and collides the same hull from ``models.demo.length`` /
    ``beam``; reading the size here keeps the drawn boat and the colliding boat the
    same, from the one place that holds it.
    """
    try:
        with open(path) as f:
            data = yaml.safe_load(f)
    except OSError as e:
        raise RuntimeError('cannot read the demo model file %s: %s' % (path, e)) from None
    try:
        params = data['asv_sim']['ros__parameters']
        length = params['models.demo.length']
        beam = params['models.demo.beam']
    except (KeyError, TypeError):
        raise ValueError('%s must hold asv_sim.ros__parameters.models.demo.length and '
                         '.beam (the hull CAMP draws and asv_sim collides)' % path) from None
    hull = (number(length, 'models.demo.length in ' + path),
            number(beam, 'models.demo.beam in ' + path))
    if min(hull) <= 0.0:
        raise ValueError('models.demo.length and .beam in %s must be greater than zero, '
                         'got %s and %s' % (path, length, beam))
    return hull


def asv_sim_remappings(boats: Sequence[Boat]) -> List[Tuple[str, str]]:
    """Return the ``asv_sim`` topic remappings, five per boat."""
    remaps = []
    for b in boats:
        n = b.name
        remaps.extend([
            (n + '/position', n + '/sensors/nav/position'),
            (n + '/orientation', n + '/sensors/nav/orientation'),
            (n + '/velocity', n + '/sensors/nav/velocity'),
            (n + '/throttle', n + '/control/throttle'),
            (n + '/rudder', n + '/control/rudder'),
        ])
    return remaps


def lifecycle_guard_command(
        boats: Sequence[Boat], executable: str, enable_nav: bool = False) -> List[str]:
    """
    Return the command of the post-launch lifecycle guard (``launch_manager_proto converge``).

    Each boat's lifecycle nodes are configured and activated by one-shot chains in the
    per-package launch files; when a ``change_state`` reply or a transition event is lost the
    chain stops and the node sits in ``inactive`` for the whole session (issue 96). The guard
    reads each node's state and takes it the rest of the way, exactly like the launch manager
    does (same convergence code), and prints what it could not fix.

    With ``enable_nav`` it also expects ``mission_manager`` and leaves nav2's own lifecycle
    nodes alone: nav2's lifecycle manager brings those up, and a second writer on a node is
    what the guard exists to avoid.
    """
    names = '|'.join(re.escape(b.name) for b in boats)
    per_boat = demo_nav.lifecycle_nodes_per_boat(LIFECYCLE_NODES_PER_BOAT, enable_nav)
    exclude = ['--exclude', demo_nav.nav_exclude_regex([b.name for b in boats])] \
        if enable_nav else []
    return [executable, 'converge', '--match', '^/(%s)/' % names] + exclude + [
            '--expect', str(per_boat * len(boats)),
            '--settle', repr(GUARD_SETTLE_SECONDS),
            '--quiet-period', repr(GUARD_QUIET_SECONDS),
            '--timeout', repr(GUARD_TIMEOUT_SECONDS)]


def _include(package: str, *path: str, launch_arguments: dict = None):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare(package), *path])),
        launch_arguments=(launch_arguments or {}).items())


def _frame_parameters(boat: Boat, **names: str) -> List[ScopedSetParameter]:
    """Return SetParameters for ``param=suffix`` pairs, e.g. map_frame='map'."""
    return [ScopedSetParameter(name=param, value=boat.frame(suffix))
            for param, suffix in names.items()]


def joy_to_helm_axes(params_file: str) -> List[int]:
    """
    Return the pad axes joy_to_helm drives with, as the parameter file sets them.

    The ``/**/joy_to_helm`` entry of ``params_file`` (``config/demo_params.yaml``, the file the
    boats load), read as joy_to_helm reads it: for throttle, slow mode and rudder the
    ``<function>_axes`` list, or while that is empty the scalar ``<function>_axis`` (node
    defaults 1, 2 and 3; -1 is none), and with ``allow_differential_drive`` the
    ``left_thrust_axis`` and ``right_thrust_axis`` too (defaults 1 and 4). These are the
    watchdog's ``activity_axes``: only a driving input takes a boat back from the survey, so
    an xpad trigger, which reads 0.0 until it is first pressed and rests at +1.0 after, cannot
    hold a boat in manual (2026-10-22). Sorted, each once. (A ``ros2 param set`` of
    joy_to_helm's axes on a running boat does not reach its watchdog.)
    """
    with open(params_file) as f:
        entry = (yaml.safe_load(f) or {}).get('/**/joy_to_helm') or {}
    values = entry.get('ros__parameters') or {}
    scalars = [('throttle', 1), ('slow_mode', 2), ('rudder', 3)]
    axes = set()
    for function, default in scalars:
        listed = [int(a) for a in (values.get(function + '_axes') or [])]
        axes.update(listed or [int(values.get(function + '_axis', default))])
    if values.get('allow_differential_drive', False):
        axes.add(int(values.get('left_thrust_axis', 1)))
        axes.add(int(values.get('right_thrust_axis', 4)))
    return sorted(a for a in axes if a >= 0)


def watchdog_parameters(boat: Boat, section_index: int, section_count: int,
                        overrides: dict, grid_file: str = '', costmap_yaml: str = '',
                        map_origin: Tuple[float, float] = None,
                        costmap_min_depth: float = None,
                        activity_axes: Sequence[int] = ()) -> dict:
    """
    Return the parameters of one boat's watchdog that the launch decides.

    The boat's name and map frame, and its place among the boats that run (section ``index`` of
    ``count`` in roster order). ``overrides`` are the timing arguments the launch was given;
    an argument left empty is not passed, so ``config/demo_params.yaml`` stays the one place
    the demo values live. ``grid_file`` is the bathymetry the sonars sample: the watchdog clips
    its survey lines to the water in it (the polygon's edges lie on the shore, and on
    2026-10-21 every boat drove its line ends onto the beach); empty, the polygon is trusted.
    ``costmap_yaml`` is the nav2 map both costmaps plan on (``demo_costmap``, built at
    ``map_origin``): the watchdog clips its lines to that map's free cells too, since the
    depth clip is one-dimensional and a line end can pass it yet sit on an obstacle the
    planner refuses (run 5, 2026-10-21); empty, no map clip. ``costmap_min_depth`` is the
    depth threshold that map was built with: it becomes the watchdog's ``min_depth_m``, so the
    grid's cuts weigh (and the depth clip, when on, keeps) the water the map calls free and no
    other (until 2026-10-22 the watchdog's 2 m stood apart from the map's own value).
    ``activity_axes`` are the pad axes that count as somebody at the pad
    (``joy_to_helm_axes``: the ones joy_to_helm drives with); empty, not passed (every axis).
    """
    params = {'boat': boat.name, 'map_frame': boat.frame('map'),
              'section_index': section_index, 'section_count': section_count}
    params.update({k: v for k, v in overrides.items() if v is not None})
    if grid_file:
        params['grid_file'] = grid_file
    if costmap_yaml:
        if map_origin is None:
            raise ValueError('a costmap_yaml for the watchdog needs the map origin it was '
                             'built at')
        params['costmap_yaml'] = costmap_yaml
        params['costmap_origin_latitude'] = float(map_origin[0])
        params['costmap_origin_longitude'] = float(map_origin[1])
    if costmap_min_depth is not None:
        params['min_depth_m'] = float(costmap_min_depth)
    if activity_axes:
        params['activity_axes'] = [int(a) for a in activity_axes]
    return params


def boat_actions(
        boat: Boat, joystick: str, settings: dict,
        section: Tuple[int, int] = (0, 1)) -> GroupAction:
    """
    Build the namespaced group for one boat.

    Every node comes from the same per-node launch file the real boats use
    (they configure and activate the lifecycle nodes through ``ros_namespace``),
    wrapped in a namespace push and the remaps the originals apply.
    """
    n = boat.name
    odom = '/%s/odom' % n

    actions = [
        PushROSNamespace(n),

        # Static and joint TF from the Ben URDF with every link prefixed by the boat.
        Node(
            package='robot_state_publisher', executable='robot_state_publisher',
            name='robot_state_publisher', emulate_tty=True,
            parameters=[{'robot_description': ParameterValue(
                Command(['xacro ', PathJoinSubstitution([
                    FindPackageShare('ben_description'), 'urdf', 'ben_mesh.xacro']),
                    ' namespace:=', n]), value_type=str)}]),
        Node(
            package='joint_state_publisher', executable='joint_state_publisher',
            name='joint_state_publisher', emulate_tty=True),

        # earth -> <n>/map -> <n>/odom -> <n>/base_link from the simulated nav source. Every
        # boat's map frame is anchored at the same point (the target area's centre, the
        # point the fused CUBE's demo_survey frame uses) instead of the boat's first fix,
        # so the four <n>/map frames coincide and one static costmap map (demo_costmap, in
        # that frame) serves every boat's nav2.
        Node(
            package='mru_transform', executable='mru_transform_node',
            name='mru_transform', emulate_tty=True,
            parameters=[{
                'base_frame': boat.frame('base_link'),
                'map_frame': boat.frame('map'),
                'odom_frame': boat.frame('odom'),
                'map_origin_latitude': settings['map_origin'][0],
                'map_origin_longitude': settings['map_origin'][1],
            }]),
        GroupAction([
            *_frame_parameters(boat, sea_surface_frame='map_tide',
                               chart_datum_frame='chart_datum',
                               mhhw_frame='chart_datum_mhhw'),
            _include('mru_transform', 'launch', 'sea_surface_estimator_launch.py'),
        ]),
        GroupAction([
            *_frame_parameters(boat, map_frame='map', chart_datum_frame='chart_datum',
                               mhhw_frame='chart_datum_mhhw', base_frame='base_link'),
            _include('mru_transform', 'launch', 'chart_datum_launch.py'),
        ]),

        # Helm: joystick -> helm_manager -> asv_helm -> throttle/rudder -> asv_sim.
        GroupAction([
            ScopedSetRemap(src='helm', dst='marine/control/helm'),
            ScopedSetRemap(src='cmd_vel', dst='marine/control/cmd_vel'),
            ScopedSetRemap(src='throttle', dst='control/throttle'),
            ScopedSetRemap(src='rudder', dst='control/rudder'),
            ScopedSetRemap(src='have_commands', dst='/asv_sim/%s/have_commands' % n),
            _include('asv_helm', 'launch', 'asv_helm_launch.py'),
        ]),
        GroupAction([
            ScopedSetRemap(src='out/helm', dst='marine/control/helm'),
            ScopedSetRemap(src='out/cmd_vel', dst='marine/control/cmd_vel'),
            ScopedSetRemap(src='heartbeat', dst='marine/heartbeat'),
            ScopedSetRemap(src='status/helm', dst='marine/status/helm'),
            _include('helm_manager', 'launch', 'helm_manager_launch.py'),
        ]),

        # What CAMP shows: one platform per boat, in the colour of its pad and the
        # size of the hull asv_sim collides (platform_sender's own default is 1 m by
        # 1 m), with the reference point (base_link) at the centre of the outline.
        GroupAction([
            ScopedSetParameter(name='color.red', value=boat.color[0]),
            ScopedSetParameter(name='color.green', value=boat.color[1]),
            ScopedSetParameter(name='color.blue', value=boat.color[2]),
            ScopedSetParameter(name='length', value=settings['hull'][0]),
            ScopedSetParameter(name='width', value=settings['hull'][1]),
            ScopedSetParameter(name='reference_x', value=0.0),
            ScopedSetParameter(name='reference_y', value=0.0),
            _include('marine_autonomy', 'launch', 'platform_sender_launch.py',
                     launch_arguments={'name': n}),
        ]),

        # Simulated multibeam.
        GroupAction([
            ScopedSetParameter(name='sonar_frame_id', value=boat.frame('mbes')),
            ScopedSetParameter(name='ping_interval', value=settings['ping_interval']),
            ScopedSetParameter(name='swath_angle', value=settings['swath_angle']),
            ScopedSetParameter(name='beam_count', value=settings['beam_count']),
            ScopedSetParameter(name='grid_file', value=settings['mbes_grid_file']),
            # The sonar lays its swath from the simulator's true pose, published on
            # every dynamics update, with a short attitude latency; the navigation
            # fixes (every nav_update_divisor-th update) are what the rest of the
            # stack, and so the soundings projection, sees.
            ScopedSetParameter(name='truth_pose_topic', value='/%s/sim/truth_pose' % n),
            ScopedSetParameter(name='attitude_latency', value=settings['attitude_latency']),
            # A heeled fan skims the horizon with its outer beams: cull them by range
            # and by angle from the vertical, or they land soundings hundreds of
            # metres out of the swath.
            ScopedSetParameter(name='max_range', value=settings['sonar_max_range']),
            ScopedSetParameter(name='max_incidence_deg', value=settings['sonar_max_incidence']),
            ScopedSetRemap(src='detections', dst='/%s/sensors/mbes/detections' % n),
            ScopedSetRemap(src='odom', dst=odom),
            ScopedSetRemap(src='soundings', dst='/%s/sensors/mbes/original_soundings' % n),
            ScopedSetRemap(src='tide_level', dst='/asv_sim/environment/tide_level'),
            _include('mbes_sim', 'launch', 'mbes_sim_launch.py'),
        ]),

        # Detections -> point cloud, in <n>/sensors/mbes; the cloud goes to the one CUBE of
        # the whole demo (demo_cube_launch.py), which fuses every boat's soundings.
        GroupAction([
            PushROSNamespace('sensors/mbes'),
            *_frame_parameters(boat, base_link_frame='base_link',
                               level_frame='base_link_north_up',
                               tide_frame='map_tide'),
            ScopedSetRemap(src='odom', dst=odom),
            ScopedSetRemap(src='soundings', dst=demo_cube.SOUNDINGS_TOPIC),
            # Belt and braces: the projector drops a detection beyond the same range
            # the sonar culls at (its own default is 12000 m; minimum_range stays 0).
            ScopedSetParameter(name='maximum_range', value=settings['sonar_max_range']),
            _include('cube_bathymetry', 'launch', 'detections_to_pointcloud_launch.py'),
        ]),
    ]

    if settings.get('enable_nav'):
        # mission_manager turns the task list a mission sends into goals for nav2's
        # ``run_tasks`` action. Its launch file pushes no namespace of its own (robot_core
        # puts it inside the boat's), so it sits in this group.
        actions.append(_include('mission_manager', 'launch', 'mission_manager_launch.py',
                                launch_arguments={'map_frame': boat.frame('map')}))

    if settings.get('enable_nav') and settings.get('enable_watchdog'):
        # decides who drives: the pad, or a survey of this boat's section (see the README)
        actions.append(Node(
            package='marine_simulation', executable='demo_watchdog.py', name='demo_watchdog',
            emulate_tty=True, respawn=True, respawn_delay=2.0,
            parameters=[watchdog_parameters(boat, section[0], section[1],
                                            settings['watchdog_overrides'],
                                            settings['mbes_grid_file'],
                                            settings.get('costmap_yaml', ''),
                                            settings.get('map_origin'),
                                            settings.get('costmap_min_depth'),
                                            settings.get('activity_axes', ()))]))

    if joystick is not None:
        actions.append(Node(
            package='joy_linux', executable='joy_linux_node', name='joy_node',
            emulate_tty=True,
            parameters=[{
                'dev': joystick,
                'dev_ff': '',
                'deadzone': settings['deadzone'],
                'autorepeat_rate': settings['autorepeat_rate'],
            }]))

    # joy_to_helm runs with or without a joystick driver: the self-test publishes
    # fake sensor_msgs/Joy on <n>/joy.
    actions.append(GroupAction([
        ScopedSetRemap(src='helm', dst='piloting_mode/manual/helm'),
        _include('joy_to_helm', 'launch', 'joy_to_helm_launch.py'),
    ]))
    return GroupAction(actions)


def nav_actions(boat: Boat, params_file: str, index: int = 0, shim: str = '',
                composition: bool = False, map_yaml: str = '') -> GroupAction:
    """
    Build the nav2 stack of one boat: Ben's real bring-up, in this boat's namespace.

    ``nav2_bringup_launch.py`` pushes the namespace itself (``use_namespace``), so this must
    sit outside the boat's own ``PushROSNamespace`` or the nodes would land in
    ``/<boat>/<boat>``. With ``composition`` (the demo's default, issue 116) the stack comes
    from ``demo_nav2_composed_launch.py``: one container per boat instead of eleven nav2
    processes (``ben_project11``'s own composed branch is not the same stack, see that launch
    file), the same node names, parameters and namespace. Without it, the real bring-up with
    ``use_composition: False``, as on the boat. A node that dies is not respawned, because
    nav2's lifecycle manager takes the whole stack down on a lost bond and a respawned node
    would not be brought back up. ``params_file`` is the demo's version of Ben's file
    (``marine_simulation.demo_nav``). nav2's lifecycle manager reads ``bond_timeout`` from the
    scope it is launched in, so the longer demo value is set here (the platform launch file
    gives it no parameter of its own). The navigator's Groot publisher binds fixed ZeroMQ
    ports, so with ``shim`` the boat's processes get their ports moved by ``index`` times
    ``demo_nav.ZMQ_PORT_STEP`` (``demo_nav`` says why); the group's environment changes end
    with the group.

    ``map_yaml`` is the static costmap map (``demo_costmap``) both costmaps read through
    their static layer; the one map server that publishes it is the launch manager's
    ``nav_map`` group (``demo_nav_map_launch.py``), shared by every boat, so neither
    bring-up starts one.
    """
    environment = []
    if shim:
        environment = [
            SetEnvironmentVariable('LD_PRELOAD', demo_nav.preload(
                shim, os.environ.get('LD_PRELOAD', ''))),
            SetEnvironmentVariable('DEMO_ZMQ_PORT_OFFSET', str(demo_nav.zmq_port_offset(index))),
        ]
    if composition:
        stack = _include('marine_simulation', 'launch', 'demo_nav2_composed_launch.py',
                         launch_arguments={'namespace': boat.name, 'params_file': params_file})
    else:
        stack = _include('ben_project11', 'launch', 'nav2_bringup_launch.py', launch_arguments={
            'namespace': boat.name,
            'use_namespace': 'true',
            'use_composition': 'False',
            'use_respawn': 'False',
            'params_file': params_file,
        })
    return GroupAction(environment + [
        ScopedSetParameter(name='bond_timeout', value=demo_nav.BOND_TIMEOUT_S),
        stack,
    ])


def ais_node(boats: Sequence[Boat], hull: Tuple[float, float]) -> Node:
    """
    Build the one simulated AIS node of the demo (``scripts/demo_ais.py``, ``/demo/demo_ais``).

    It reports every boat that runs to every other one on ``/<boat>/ais/contacts``, which
    each boat's AIS costmap layer reads (``demo_nav.nav2_params``); the MMSIs come from the
    boats' roster positions (``ais_core.mmsis``), the same numbers the layers ignore as their
    own. Outside every boat's namespace, like the CUBE: it belongs to no boat. Respawned like
    the watchdog: a crash costs one report, and the layers dead-reckon through it.
    """
    numbers = ais_core.mmsis(boats)
    return Node(
        package='marine_simulation', executable='demo_ais.py', name='demo_ais',
        namespace='/demo', emulate_tty=True, respawn=True, respawn_delay=2.0,
        parameters=[{
            'boats': [b.name for b in boats],
            'mmsis': [numbers[b.name] for b in boats],
            'length': float(hull[0]),
            'beam': float(hull[1]),
        }])


def auto_reset_parameters(boats: Sequence[Boat], overrides: dict) -> dict:
    """
    Return the parameters of the automatic reset that the launch decides.

    The boats that run (whose watchdog states it reads) and the threshold arguments the launch
    was given; one left empty (``None``) is not passed, so ``config/demo_params.yaml`` stays
    the one place the demo values live. The given ones are checked together with the demo
    defaults here, so a bad one refuses the start rather than respawning a node that refuses it.
    """
    given = {k: v for k, v in overrides.items() if v is not None}
    auto_reset_core.params_from(given)
    params = {'boats': [b.name for b in boats]}
    params.update(given)
    return params


def auto_reset_node(boats: Sequence[Boat], overrides: dict) -> Node:
    """
    Build the demo's automatic reset (``scripts/demo_auto_reset.py``, ``/demo/demo_auto_reset``).

    When the survey is mostly done and every boat has been left to its watchdog for a while it
    does the operator panel's one-click Reset (``marine_simulation.auto_reset_core``). It reads
    the watchdogs' states, so it runs only with them. Outside every boat's namespace, like the
    AIS node; respawned (a respawn starts the all-autonomous clock again, the safe side).
    """
    return Node(
        package='marine_simulation', executable='demo_auto_reset.py',
        name=auto_reset_core.NODE_NAME, namespace=auto_reset_core.NODE_NAMESPACE,
        emulate_tty=True, respawn=True, respawn_delay=2.0,
        parameters=[auto_reset_parameters(boats, overrides)])


def depth_contour_node(grid_file: str, target_file: str) -> Node:
    """
    Build the demo's depth contour node (``scripts/demo_depth_contour.py``, ``/demo``).

    The line where the truth grid (``grid_file``, the resolved ``mbes_grid_file`` the simulator
    grounds the boats on) holds ``contour_depth_m`` of water at the simulator's current tide,
    for CAMP (``marine_simulation.depth_contour``). It reads the grid around the target area's
    centre, the ``demo_survey`` origin, so it needs the target file too; the rest of its
    parameters are ``config/demo_params.yaml``'s. Outside every boat's namespace, like the AIS
    node; respawned (a respawn reads the grid again, a tenth of a second).
    """
    return Node(
        package='marine_simulation', executable='demo_depth_contour.py',
        name=depth_contour.NODE_NAME, namespace=depth_contour.NODE_NAMESPACE,
        emulate_tty=True, respawn=True, respawn_delay=2.0,
        parameters=[{'grid_file': grid_file, 'target_file': target_file}])


def nav_parameter_files(boats: Sequence[Boat], directory: str, map_yaml: str,
                        enable_ais: bool, write=None) -> Dict[str, str]:
    """
    Return ``{boat: nav2 parameter file}``: one shared file, or with ``enable_ais`` one each.

    The AIS layer's topic and the MMSI it ignores are the boat's own, and neither bring-up
    can fill a per-boat value into a shared file (they substitute ``<robot_namespace>`` and
    ``<tf_prefix>`` only), so with AIS every boat gets its own file.
    """
    write = write or demo_nav.write_params
    if not enable_ais:
        shared = write(directory, map_yaml=map_yaml)
        return {b.name: shared for b in boats}
    numbers = ais_core.mmsis(boats)
    return {b.name: write(directory, map_yaml=map_yaml,
                          ais=(ais_core.contacts_topic(b.name), numbers[b.name]), label=b.name)
            for b in boats}


def resolve_mbes_grid(requested: str, env, demo_grid: str, chart_grid: str,
                      unraised_grid: str) -> Tuple[str, str]:
    """
    Choose the ground-truth grid and say why (``demo_costmap.resolve_grid``).

    An explicit argument wins and must be a file. Otherwise ``$MBES_DEMO_GRID``, then the
    demo grid when it exists, then the grid as built before its land was raised (with a
    warning), then the packaged chart grid. Returns ``(path, message)``.
    The rule lives in ``demo_costmap`` because the map server launch must choose the same
    file.
    """
    return demo_costmap.resolve_grid(requested, env, demo_grid, chart_grid, unraised_grid)


def check_mbes_grid(path: str, boats: Sequence[Boat]) -> List[str]:
    """
    Refuse a grid the sonar cannot use and return warnings for one it can barely use.

    Raises ``ValueError`` when GDAL cannot read the file, or its CRS is not a projected one in
    metres (``mbes_sim`` converts positions with that CRS and treats the cell values as
    metres of depth, positive down). The warnings name every boat whose start position has no
    water (outside the grid, nodata, or a land or drying cell), since a sonar over such a
    cell publishes nothing.
    """
    from mbes_sim.bathy_grid import BathyGrid
    from osgeo import osr
    try:
        grid = BathyGrid(path)
        srs = osr.SpatialReference(wkt=grid.dataset.GetProjection())
        projected = bool(srs.IsProjected())
        metres = projected and abs(srs.GetLinearUnits() - 1.0) < 1e-9
    except (RuntimeError, AttributeError) as error:
        raise ValueError('mbes grid %r cannot be read by GDAL: %s' % (path, error))
    if not metres:
        raise ValueError('mbes grid %r is not in a projected CRS with metre units; mbes_sim '
                         'needs one (UTM)' % path)
    warnings = []
    for boat in boats:
        depth = grid.getDepthAtLatLon(boat.lat, boat.lon)
        if depth is None or depth <= 0:
            reason = 'off the grid or nodata' if depth is None else 'depth %.2f' % depth
            warnings.append('WARNING: boat %s starts at %.5f, %.5f where the grid has no water '
                            '(%s); its sonar will publish nothing there'
                            % (boat.name, boat.lat, boat.lon, reason))
    return warnings


def launch_setup(context, *args, **kwargs):
    """Resolve the arguments, run the fail-fast checks and build the boats."""

    def arg(name: str) -> str:
        return LaunchConfiguration(name).perform(context)

    enable_nav = parse_bool(arg('enable_nav'), 'enable_nav')
    nav_composition = parse_bool(arg('nav_composition'), 'nav_composition')
    enable_watchdog = parse_bool(arg('enable_watchdog'), 'enable_watchdog')
    enable_ais = parse_bool(arg('enable_ais'), 'enable_ais')
    enable_auto_reset = parse_bool(arg('enable_auto_reset'), 'enable_auto_reset')
    auto_reset_overrides = {
        'coverage_threshold': optional_float(arg('auto_reset_coverage_threshold'),
                                             'auto_reset_coverage_threshold', positive=True),
        'all_auto_hold_s': optional_float(arg('auto_reset_hold_s'), 'auto_reset_hold_s'),
        'min_interval_s': optional_float(arg('auto_reset_min_interval_s'),
                                         'auto_reset_min_interval_s'),
    }
    enable_depth_contour = parse_bool(arg('enable_depth_contour'), 'enable_depth_contour')
    enable_joysticks = parse_bool(arg('enable_joysticks'), 'enable_joysticks')
    lifecycle_guard = parse_bool(arg('lifecycle_guard'), 'lifecycle_guard')

    roster = load_roster(arg('roster_file'))
    boats = select_boats(roster, arg('boats'))

    chart_grid = os.path.join(get_package_share_directory('mbes_sim'), 'data', 'US5NH02M.tiff')
    mbes_grid_file, grid_message = resolve_mbes_grid(
        arg('mbes_grid_file'), os.environ, DEMO_GRID, chart_grid, DEMO_GRID_UNRAISED)
    print('[demo_boats_launch] ' + grid_message, file=sys.stderr, flush=True)
    for warning in check_mbes_grid(mbes_grid_file, boats):
        print('[demo_boats_launch] ' + warning, file=sys.stderr, flush=True)
    # The one point every boat's map frame is anchored at (mru_transform map origin), the
    # target area's centre: the same point demo_cube's demo_survey frame uses.
    map_origin = demo_cube.centre(demo_cube.target_bounds(arg('target_file')))
    costmap_min_depth = parse_float(arg('costmap_min_depth'), 'costmap_min_depth')
    costmap_margin = parse_float(arg('costmap_margin'), 'costmap_margin', low=0.0)
    # the one parameter file every boat loads, and the watchdogs read joy_to_helm's axes from
    params_file = PARAMS_FILE
    settings = {
        'map_origin': map_origin,
        'ping_interval': parse_float(arg('ping_interval'), 'ping_interval', positive=True),
        'beam_count': parse_positive_int(arg('beam_count'), 'beam_count'),
        # tan(swath/2) is the half width per metre of depth; 180 is infinite, so the
        # bound is exclusive at the top.
        'swath_angle': parse_swath_angle(arg('swath_angle')),
        # The sonar's attitude and heading latency: the pose it lays the swath
        # from is this much older than the ping (mbes_sim attitude_latency).
        'attitude_latency': parse_float(arg('attitude_latency'), 'attitude_latency',
                                        low=0.0),
        # Culls for the outer beams of a heeled fan (mbes_sim max_range and
        # max_incidence_deg; the projector's maximum_range follows the first).
        'sonar_max_range': parse_float(arg('sonar_max_range'), 'sonar_max_range',
                                       positive=True),
        'sonar_max_incidence': parse_float(arg('sonar_max_incidence'), 'sonar_max_incidence',
                                           positive=True, high=90.0),
        'mbes_grid_file': mbes_grid_file,
        'deadzone': 0.1,
        'autorepeat_rate': 10.0,
        'enable_nav': enable_nav,
        'hull': read_hull(demo_model_file()),
        'enable_watchdog': enable_watchdog,
        'watchdog_overrides': {
            'idle_timeout': optional_float(arg('idle_timeout'), 'idle_timeout', positive=True),
            'missing_pad_grace': optional_float(
                arg('missing_pad_grace'), 'missing_pad_grace', positive=True),
            'line_spacing': optional_float(arg('line_spacing'), 'line_spacing', positive=True),
        },
        # only the axes joy_to_helm drives with are activity for the watchdog (not the triggers)
        'activity_axes': joy_to_helm_axes(params_file),
    }
    tide_speed_factor = parse_tide_speed_factor(arg('tide_speed_factor'))
    enc_dir = ''
    if parse_bool(arg('charted_objects'), 'charted_objects'):
        enc_dir = os.path.join(get_package_share_directory('asv_sim'), 'enc')
        if not os.path.isdir(enc_dir):
            raise RuntimeError(
                'charted_objects is on but %s is not installed; rebuild asv_sim or launch '
                'with charted_objects:=false' % enc_dir)
    current_speed = parse_float(arg('current_speed'), 'current_speed', low=0.0)
    check_datum_grids()

    nav_params = {}
    map_yaml = ''
    if enable_nav:
        for package in ('mission_manager', 'ben_project11', 'nav2_bringup', 'manda_coverage',
                        'rclcpp_components'):
            require_package(package, 'it is part of the navigation stack; launch with '
                                     'enable_nav:=false to run the boats without it')

    joysticks = {}
    if enable_joysticks:
        require_package('joy_linux', 'install ros-jazzy-joy-linux, or launch with '
                                     'enable_joysticks:=false')
        config = load_joystick_config(arg('joystick_config'))
        joysticks = assign_joysticks(roster, boats, config)
        settings['deadzone'] = number(
            config.get('deadzone', settings['deadzone']), 'joystick deadzone')
        settings['autorepeat_rate'] = number(
            config.get('autorepeat_rate', settings['autorepeat_rate']),
            'joystick autorepeat_rate')
        check_joystick_settings(settings['deadzone'], settings['autorepeat_rate'])

    if enable_nav:
        # after every check that can refuse the start, so a refused start leaves no file
        shim = demo_nav.zmq_shim_path(get_package_prefix('marine_simulation'))
        if not os.path.isfile(shim):
            raise RuntimeError('%s is not installed (build marine_simulation); without it only '
                               'one boat can run a navigation goal' % shim)
        # the static costmap map: land and the shallows of the truth grid, in the shared
        # map frame, for both costmaps of every boat (demo_costmap says what and why)
        nav_dir = os.path.join(demo_support.state_dir(), 'nav')
        # ... and the charted piers, pontoons and piles the simulator collides with, from
        # the same ENC cells (empty enc_dir: charted_objects is off for the boats too)
        map_yaml = demo_costmap.write_occupancy_map(
            mbes_grid_file, nav_dir, map_origin[0], map_origin[1],
            min_depth_m=costmap_min_depth, margin_m=costmap_margin,
            resolution_m=demo_nav.GLOBAL_COSTMAP_RESOLUTION_M, enc_dir=enc_dir,
            enc_footprints=demo_costmap.ENC_FOOTPRINTS)
        # with AIS one file per boat (its own contacts topic and MMSI), else one for all
        nav_params = nav_parameter_files(boats, nav_dir, map_yaml, enable_ais)
        settings['costmap_yaml'] = map_yaml      # the watchdogs weigh (and trim) by it
        settings['costmap_min_depth'] = costmap_min_depth   # ... and by its depth threshold

    actions = [
        SetParametersFromFile(params_file),
        Node(
            package='asv_sim', executable='asv_sim', name='asv_sim', emulate_tty=True,
            parameters=[
                PathJoinSubstitution([FindPackageShare('asv_sim'), 'config', 'demo.yaml']),
                asv_sim_parameters(
                    boats, tide_speed_factor, current_speed, mbes_grid_file, enc_dir),
            ],
            remappings=asv_sim_remappings(boats)),
    ]
    actions.extend(boat_actions(b, joysticks.get(b.name), settings, (i, len(boats)))
                   for i, b in enumerate(boats))
    if enable_nav:
        actions.extend(nav_actions(b, nav_params[b.name], i, shim, nav_composition, map_yaml)
                       for i, b in enumerate(boats))
        if enable_ais:
            # the other boats as AIS targets, for the AIS layer of every boat's costmaps
            actions.append(ais_node(boats, settings['hull']))
        if enable_watchdog and enable_auto_reset:
            # reset the demo when the survey is mostly done and nobody is playing
            actions.append(auto_reset_node(boats, auto_reset_overrides))
    if enable_depth_contour:
        # the line of 1 m of water at the current tide over the truth grid, for CAMP
        actions.append(depth_contour_node(mbes_grid_file, arg('target_file')))
    if lifecycle_guard:
        executable = os.path.join(get_package_prefix('launch_manager_proto'), 'lib',
                                  'launch_manager_proto', 'launch_manager_proto')
        actions.append(ExecuteProcess(
            cmd=lifecycle_guard_command(boats, executable, enable_nav), name='lifecycle_guard',
            output='screen'))
    return actions


def generate_launch_description():
    def declare(name, default, description):
        return DeclareLaunchArgument(
            name, default_value=default, description=description)

    share = FindPackageShare('marine_simulation')
    return LaunchDescription([
        declare('boats', TextSubstitution(text=''),
                'Comma separated boat names to run (default: every boat in the roster).'),
        declare('roster_file',
                PathJoinSubstitution([share, 'config', 'demo_roster.yaml']),
                'Boat roster: names, platform colours and start poses.'),
        declare('joystick_config',
                PathJoinSubstitution([share, 'config', 'demo_joysticks.yaml']),
                'Joystick bindings (per host: by-path device links, ordered like the '
                'roster).'),
        declare('enable_joysticks', TextSubstitution(text='true'),
                'Start a joy_linux driver per boat. joy_to_helm always runs, so '
                'sensor_msgs/Joy published on <boat>/joy drives the boat either way.'),
        declare('enable_nav', TextSubstitution(text='false'),
                'Run the navigation stack per boat: mission_manager and the real ben_project11 '
                'nav2 bring-up (marine_simulation.demo_nav says how its parameters differ). '
                'Off by default.'),
        declare('nav_composition', TextSubstitution(text='true'),
                'With enable_nav: compose the nav2 servers of each boat into one container '
                '(demo_nav2_composed_launch.py, issue 116) instead of one process per server '
                '(the bring-up of ben_project11 with use_composition:=False, as on the boat).'),
        declare('target_file',
                PathJoinSubstitution([share, 'config', 'demo_target_polygon_camp.json']),
                'The CAMP file of the target area. Its bounding box centre is the point every '
                "boat's <boat>/map frame is anchored at (mru_transform map origin; the same "
                "point the fused CUBE's demo_survey frame uses), so the four map frames "
                'coincide and one static costmap map serves every boat with enable_nav.'),
        declare('costmap_min_depth', TextSubstitution(text=repr(demo_costmap.DEFAULT_MIN_DEPTH_M)),
                'With enable_nav: water shallower than this (metres, MLLW depth of the truth '
                'grid, no tide) is an obstacle in both nav2 costmaps of every boat, through a '
                'static layer fed from the truth grid (marine_simulation.demo_costmap). The '
                'hull draws 0.4 m and the lowest tide is 0.35 m below MLLW: 1 m keeps a '
                'quarter metre under the keel. The watchdogs weigh their cuts by the same '
                'depth.'),
        declare('costmap_margin', TextSubstitution(text=repr(demo_costmap.DEFAULT_MARGIN_M)),
                'With enable_nav: how far (metres) the obstacles of the static costmap layer '
                'are grown around the land and the shallows: half the 35 m hull plus turn '
                'room. 0 is allowed; a negative value is refused.'),
        declare('enable_watchdog', TextSubstitution(text='true'),
                'With enable_nav, run the watchdog of each boat: an idle or pad-less boat '
                'surveys its own section of the target area. Ignored without enable_nav.'),
        declare('enable_ais', TextSubstitution(text='true'),
                'With enable_nav: every boat sees the others as simulated AIS targets (one '
                'node, scripts/demo_ais.py, reporting the navigation of each boat every 2 s on '
                '/<boat>/ais/contacts of the others) and both of its nav2 costmaps mark them '
                '(an ais_layer::AISLayer, marine_simulation.demo_nav): planned transits go '
                'around them, survey lines are not planned. Ignored without enable_nav.'),
        declare('enable_auto_reset', TextSubstitution(text='true'),
                "With enable_nav and enable_watchdog: reset the demo (the operator panel's "
                'one-click Reset: every boat to its start, the grid and the score cleared) '
                'once the survey covers auto_reset_coverage_threshold of the target area and '
                'every boat has been autonomous for auto_reset_hold_s, at most once every '
                'auto_reset_min_interval_s (scripts/demo_auto_reset.py). Ignored without '
                'enable_nav or enable_watchdog.'),
        declare('enable_depth_contour', TextSubstitution(text='true'),
                'Draw in CAMP the line where the truth grid (mbes_grid_file) holds '
                "contour_depth_m (1 m) of water at the simulator's current tide, moved with the "
                'tide (scripts/demo_depth_contour.py, /demo/depth_contour; its values are '
                'config/demo_params.yaml).'),
        declare('auto_reset_coverage_threshold', TextSubstitution(text=''),
                'Automatic reset: the covered fraction of the target area (0 to 1, the '
                "coverage panel's covered figure) at or above which the demo may be reset. "
                'Empty: the demo value in config/demo_params.yaml.'),
        declare('auto_reset_hold_s', TextSubstitution(text=''),
                'Automatic reset: seconds every boat must have been autonomous without a break '
                '(a pad touch restarts it). Empty: the demo value in config/demo_params.yaml.'),
        declare('auto_reset_min_interval_s', TextSubstitution(text=''),
                "Automatic reset: seconds at least between two resets (the operator's count "
                'too). Empty: the demo value in config/demo_params.yaml.'),
        declare('idle_timeout', TextSubstitution(text=''),
                'Watchdog: seconds without pad activity before the boat surveys by itself. '
                'Empty: the demo value in config/demo_params.yaml.'),
        declare('missing_pad_grace', TextSubstitution(text=''),
                'Watchdog: seconds after start without any pad message before the boat surveys '
                'by itself. Empty: the demo value in config/demo_params.yaml.'),
        declare('line_spacing', TextSubstitution(text=''),
                'Watchdog: metres between survey lines. Empty: the demo value in '
                'config/demo_params.yaml.'),
        declare('tide_speed_factor', TextSubstitution(text='248'),
                'Tide speed multiplier on the constituent speeds: 248 = one M2 cycle every '
                '3.0 minutes (745.2 min / 248), 10 = about 75 min, 1 = real time, '
                '0 = a frozen tide.'),
        declare('charted_objects', TextSubstitution(text='true'),
                'true: piers, pontoons, piles, buoys, beacons, rocks and wrecks of the ENC cells '
                'installed with asv_sim block the boats; false: they do not.'),
        declare('current_speed', TextSubstitution(text='0.0'),
                'Water current in m/s. asv_sim itself defaults to 1.0 m/s toward 090, '
                'which drifts every boat; the demo defaults to none.'),
        declare('mbes_grid_file', TextSubstitution(text=''),
                'Ground-truth bathymetry GeoTIFF sampled by the simulated multibeams. Empty '
                '(default): $MBES_DEMO_GRID, else the demo truth grid at %s when it exists, '
                'else the grid as built at %s (its land floods at high water), else the '
                'packaged 5 m chart grid.' % (DEMO_GRID, DEMO_GRID_UNRAISED)),
        declare('ping_interval', TextSubstitution(text='0.1'),
                'Seconds between simulated multibeam pings. 0.1 (10 Hz): along-track spacing is '
                'speed times interval, so a boat leaves a ping every 2 m (one CUBE cell) up to '
                '20 m/s and gaps open above that: driving flat out (40 m/s) shows the holes too '
                'much speed leaves, on purpose. The sonars lay each ping from the truth pose of '
                'asv_sim, so pings at the 10 Hz of the navigation fixes are still distinct.'),
        declare('beam_count', TextSubstitution(text='60'),
                'Beams per simulated multibeam ping. At the demo cell size of 2 m a 150 degree '
                'swath is about 96 m wide in 13 m of water, so 60 beams is 1.6 m across-track '
                'spacing, still finer than a cell everywhere shallower than about 25 m, and it '
                'halves the sounding rate into the one CUBE.'),
        declare('attitude_latency', TextSubstitution(text='0.1'),
                'Seconds the attitude and heading the simulated multibeam lays its swath '
                'from lag the truth (mbes_sim attitude_latency; 0 = none). The sonar is '
                'positioned from the true pose of the simulator at the dynamics update rate; '
                'the navigation fix rate (asv_sim nav_update_divisor) is what the rest of '
                'the stack sees. A hard turn at speed with a latency misplaces the outer '
                'beams by about yaw rate times latency times range.'),
        declare('sonar_max_range', TextSubstitution(text='120.0'),
                'Metres: a simulated multibeam beam whose range to the seabed is longer is '
                'dropped (mbes_sim max_range; the projector drops a detection beyond the '
                'same range). At 150 degrees the outer beam is 75 degrees from the '
                'vertical and a heel of up to 25 degrees in a turn tilts it to the '
                'horizon; 120 m keeps every beam to about 80 degrees in 20 m of water and '
                '84 in 13 m, and drops the horizon-skimmers that land soundings hundreds '
                'of metres out.'),
        declare('sonar_max_incidence', TextSubstitution(text='85.0'),
                'Degrees from the vertical, after the attitude, beyond which a beam is '
                'dropped before it is cast (mbes_sim max_incidence_deg); 0 < value <= 90.'),
        declare('swath_angle', TextSubstitution(text='150'),
                'Full swath angle of the simulated multibeam in degrees (0 < angle < 180). '
                'The demo opens it from the mbes_sim default of 120 so the boats paint the '
                'survey area '
                'faster; the swath half width is depth times tan(angle / 2).'),
        declare('lifecycle_guard', TextSubstitution(text='true'),
                'Run the lifecycle guard: after the launch, drive every boat lifecycle node '
                'that a lost change_state reply left behind to active (issue 96). Turn it '
                'off when the launch manager runs this launch; it is the one writer then.'),
        OpaqueFunction(function=launch_setup),
    ])
