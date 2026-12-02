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
Tests for the demo's recording: what is recorded, where, and the recorder's supervision.

The topic tests run the installed rules (``config/demo_record.yaml``) against the topic list
of a live four-boat demo with ``--nav`` (``test/fixtures/demo_topics_4boats_nav.txt``,
captured with ``ros2 topic list -t`` on pickerel, 2026-10-22, plus the automatic reset's
``/demo/demo_auto_reset/state``, added by hand with that node). Every directory is a temporary
one: no test writes under ``~/data/logs``.
"""

from collections import namedtuple
import datetime
import importlib.util
import os
import pathlib
import re
import signal
import stat
import subprocess
import sys
import time

from marine_simulation import demo_record
from marine_simulation import roster
import pytest
import yaml

PACKAGE = pathlib.Path(__file__).resolve().parents[1]
CONFIG = PACKAGE / 'config' / 'demo_record.yaml'
ROSTER = PACKAGE / 'config' / 'demo_roster.yaml'
TOPICS = PACKAGE / 'test' / 'fixtures' / 'demo_topics_4boats_nav.txt'
SCRIPT = PACKAGE / 'scripts' / 'demo_record.py'
LAUNCH = PACKAGE / 'launch' / 'demo_record_launch.py'

# What a boat's recording must be, written out by hand (the config is regular expressions):
# a change to the config that adds or drops a topic shows here.
PER_BOAT = [
    '/{b}/joy', '/{b}/piloting_mode',
    '/{b}/piloting_mode/autonomous/active', '/{b}/piloting_mode/manual/active',
    '/{b}/piloting_mode/standby/active', '/{b}/demo_watchdog/state',
    '/{b}/sensors/nav/position', '/{b}/sensors/nav/orientation', '/{b}/sensors/nav/velocity',
    '/{b}/sim/truth_pose', '/{b}/control/throttle', '/{b}/control/rudder',
    '/{b}/marine/control/helm', '/{b}/marine/control/cmd_vel', '/{b}/cmd_vel_nav',
    '/{b}/piloting_mode/autonomous/cmd_vel', '/{b}/piloting_mode/autonomous/helm',
    '/{b}/marine/status/mission_tasks', '/{b}/marine/status/mission_manager',
    '/{b}/marine/mission_manager/command', '/{b}/marine/send_command',
    '/{b}/FollowPath/pid/pid_state', '/{b}/collision_monitor_state', '/{b}/plan',
    '/{b}/ais/contacts', '/asv_sim/{b}/sim_reset',
] + ['/asv_sim/{b}/diagnostics/%s' % d for d in (
    'throttle', 'rudder', 'rpm', 'drift_angle', 'sway', 'tide', 'current_speed',
    'current_direction')]
# the lifecycle nodes of one boat with --nav, each with its transition_event
PER_BOAT_LIFECYCLE = [
    'asv_helm', 'behavior_server', 'bt_task_navigator', 'chart_datum', 'collision_monitor',
    'controller_server', 'docking_server', 'global_costmap/global_costmap', 'helm_manager',
    'joy_to_helm', 'local_costmap/local_costmap', 'manda_coverage', 'mbes_sim',
    'mission_manager', 'planner_server', 'platform_sender', 'sea_surface_estimator',
    'sensors/mbes/detections_to_pointcloud', 'smoother_server', 'velocity_smoother',
    'waypoint_follower']
GLOBAL = [
    '/rosout', '/tf_static', '/asv_sim/collisions', '/asv_sim/environment/tide_level',
    '/asv_sim/sim_reset', '/survey_area', '/coverage_assessment', '/demo/demo_auto_reset/state',
    '/demo_manager/status',
    '/demo_manager/command', '/diagnostics', '/coverage_assessment/transition_event',
    '/demo/mbes/cube_bathymetry/transition_event', '/demo/nav/map_server/transition_event']
# never recorded: the big kinds, by name
BIG = re.compile(r'costmap|_layer|map$|grid|tiles|catalog|sounding|detections$|points|'
                 r'pointcloud|/scan$|image|marker|visuali[sz]ation|display$|plan_smoothed|'
                 r'received_global_plan|path$|trajectory|behavior_tree_log')


def _topics():
    return [line.split()[0] for line in TOPICS.read_text().splitlines() if line.strip()]


def _config():
    return demo_record.load_config(str(CONFIG))


def _names():
    return [b.name for b in roster.load_roster(str(ROSTER))]


def _expected(names):
    out = list(GLOBAL)
    for name in names:
        out += [t.format(b=name) for t in PER_BOAT]
        out += ['/%s/%s/transition_event' % (name, n) for n in PER_BOAT_LIFECYCLE]
    return sorted(out)


# -- what is recorded -------------------------------------------------------------------------

def test_the_fixture_is_the_whole_roster_with_nav():
    topics = _topics()
    assert len(topics) == 647
    for name in _names():
        assert '/%s/joy' % name in topics and '/%s/plan' % name in topics


def test_the_recorded_topics_of_the_live_demo_are_exactly_the_listed_ones():
    selected = demo_record.selected_topics(_topics(), _config(), _names())
    assert selected == _expected(_names())


def test_no_big_topic_is_recorded_and_the_big_ones_are_really_in_the_demo():
    topics = _topics()
    selected = demo_record.selected_topics(topics, _config(), _names())
    assert [t for t in selected if BIG.search(t) and not t.endswith('/transition_event')] == []
    big = [t for t in topics if BIG.search(t)]
    assert len(big) > 150     # the fixture does hold them: the check above is not vacuous
    for t in ('/demo/mbes/grid', '/demo/mbes/soundings', '/coverage_grid', '/tf',
              '/demo/nav/static_map', '/bluefin/local_costmap/costmap',
              '/bluefin/sensors/mbes/detections', '/bluefin/received_global_plan',
              '/bluefin/plan_smoothed', '/bluefin/behavior_tree_log', '/bluefin/odom',
              '/bluefin/scan', '/bluefin/hover_visualization', '/parameter_events'):
        assert t in topics and t not in selected, t


def test_tf_is_left_out_and_the_static_tree_kept():
    selected = demo_record.selected_topics(_topics(), _config(), _names())
    assert '/tf_static' in selected and '/tf' not in selected


def test_the_exclude_list_wins_over_an_include_pattern():
    config = dict(_config(), per_boat=_config()['per_boat'] + ['/{boat}/.*'])
    selected = demo_record.selected_topics(_topics(), config, ['bluefin'])
    assert '/bluefin/local_costmap/costmap' not in selected
    assert '/bluefin/sensors/mbes/soundings' not in selected
    assert '/bluefin/odom' in selected      # widened on purpose: small, so not excluded


def test_the_patterns_follow_the_roster_and_no_name_is_in_the_config():
    text = CONFIG.read_text()
    for name in _names():
        assert name not in text
    two = demo_record.selected_topics(_topics(), _config(), ['urchin', 'beluga'])
    assert two == sorted(t for t in _expected(['urchin', 'beluga']))
    assert not any(t.startswith(('/bluefin/', '/asv_sim/bluefin/')) for t in two)


def test_a_boat_whose_name_starts_another_boats_name_records_only_its_own_topics():
    selected = demo_record.selected_topics(_topics(), _config(), ['blue'])
    assert not any('bluefin' in t for t in selected)
    patterns = demo_record.topic_patterns(_config(), ['blue'])
    assert all(p.startswith('^') and p.endswith('$') for p in patterns)
    assert '^/blue/joy$' in patterns


def test_the_include_regex_is_one_anchored_alternation():
    regex = demo_record.include_regex(_config(), ['bluefin'])
    compiled = re.compile(regex)
    assert compiled.search('/bluefin/joy') and not compiled.search('/bluefin/joy/set_feedback')
    assert not compiled.search('/x/bluefin/joy')
    # the ECMAScript subset: no Python-only syntax reaches std::regex
    assert '(?P' not in regex and '(?<' not in regex and '\\A' not in regex


def test_no_boats_is_refused():
    with pytest.raises(ValueError):
        demo_record.topic_patterns(_config(), [])


def test_the_installed_configuration_values():
    config = _config()
    assert config['split_seconds'] == 600
    assert config['min_free_gb'] == 5.0
    assert config['storage_preset'] == 'zstd_fast'


def _write(tmp_path, record):
    path = tmp_path / 'record.yaml'
    path.write_text(yaml.safe_dump({'record': record}))
    return str(path)


GOOD = {'per_boat': ['/{boat}/joy'], 'global': ['/rosout'], 'exclude': ['costmap']}


@pytest.mark.parametrize('change,words', [
    ({'colour': 1}, "unknown key 'colour'"),
    ({'per_boat': ['/joy']}, 'has no {boat}'),
    ({'global': ['/{boat}/x']}, 'belongs in per_boat'),
    ({'global': ['/(unclosed']}, 'not a regular expression'),
    ({'exclude': []}, 'exclude must be a non-empty list'),
    ({'split_seconds': 5}, 'split_seconds must be a number of at least 60'),
    ({'min_free_gb': -1}, 'min_free_gb must be'),
    ({'min_free_gb': True}, 'min_free_gb must be'),
    ({'min_free_gb': float('nan')}, 'min_free_gb must be'),
    ({'min_free_gb': float('inf')}, 'min_free_gb must be'),
    ({'split_seconds': float('inf')}, 'split_seconds must be'),
    ({'split_seconds': float('nan')}, 'split_seconds must be'),
    ({'storage_preset': 'gzip'}, 'storage_preset must be one of'),
])
def test_a_bad_configuration_is_refused_with_the_reason(tmp_path, change, words):
    with pytest.raises(ValueError) as error:
        demo_record.load_config(_write(tmp_path, dict(GOOD, **change)))
    assert words in str(error.value)


def test_a_configuration_without_the_record_mapping_is_refused(tmp_path):
    path = tmp_path / 'x.yaml'
    path.write_text('other: 1\n')
    with pytest.raises(ValueError, match='record'):
        demo_record.load_config(str(path))


def test_the_record_command():
    command = demo_record.record_command('/r/bag', _config(), ['bluefin'], ros2='ROS2')
    assert command[:3] == ['ROS2', 'bag', 'record']

    def value(option):
        return command[command.index(option) + 1]
    assert value('--output') == '/r/bag'
    assert value('--storage') == 'mcap'
    assert value('--storage-preset-profile') == 'zstd_fast'
    assert value('--max-bag-duration') == '600'
    assert value('--regex') == demo_record.include_regex(_config(), ['bluefin'])
    assert value('--exclude-regex') == demo_record.exclude_regex(_config())
    assert '--disable-keyboard-controls' in command
    # rosbag2 adapts its QoS to the publishers (the latched topics come in transient local):
    # no override file that could make a subscription incompatible with a publisher
    assert '--qos-profile-overrides-path' not in command
    assert '--all' not in command and '--all-topics' not in command


# -- where: the run directory rules ------------------------------------------------------------

def test_the_log_root_is_the_override_or_data_logs_demo(tmp_path):
    assert demo_record.log_root({'DEMO_LOG_ROOT': str(tmp_path)}) == str(tmp_path)
    assert demo_record.log_root({'HOME': '/h'}) == '/h/data/logs/demo'
    assert demo_record.log_root({'DEMO_LOG_ROOT': '', 'HOME': '/h'}) == '/h/data/logs/demo'


NOW = datetime.datetime(2026, 10, 23, 9, 30, 5)


def test_a_new_run_directory_is_made_by_the_time_and_its_parents_too(tmp_path):
    root = tmp_path / 'data' / 'logs' / 'demo'
    run = demo_record.new_run_dir(str(root), NOW)
    assert run == str(root / '20261023-093005')
    assert os.path.isdir(run) and os.listdir(run) == []


def test_a_taken_run_directory_is_never_reused_or_touched(tmp_path):
    old = tmp_path / '20261023-093005'
    old.mkdir()
    (old / 'console.log').write_text('the earlier run\n')
    taken = tmp_path / '20261023-093005-2'
    taken.write_text('not even a directory')
    run = demo_record.new_run_dir(str(tmp_path), NOW)
    assert run == str(tmp_path / '20261023-093005-3')
    assert (old / 'console.log').read_text() == 'the earlier run\n'
    assert sorted(os.listdir(old)) == ['console.log']
    assert taken.read_text() == 'not even a directory'


def test_when_every_name_is_taken_no_directory_is_made(tmp_path):
    for n in range(1, demo_record.MAX_SUFFIX + 1):
        (tmp_path / ('20261023-093005' if n == 1 else '20261023-093005-%d' % n)).mkdir()
    before = sorted(os.listdir(tmp_path))
    with pytest.raises(OSError):
        demo_record.new_run_dir(str(tmp_path), NOW)
    assert sorted(os.listdir(tmp_path)) == before


def test_the_bag_directory_is_a_name_not_taken_yet(tmp_path):
    assert demo_record.next_bag_dir(str(tmp_path)) == str(tmp_path / 'bag')
    (tmp_path / 'bag').mkdir()
    (tmp_path / 'bag-2').write_text('a file')
    os.symlink(str(tmp_path / 'nowhere'), str(tmp_path / 'bag-3'))    # a dangling link counts
    assert demo_record.next_bag_dir(str(tmp_path)) == str(tmp_path / 'bag-4')
    assert not (tmp_path / 'bag-4').exists()      # rosbag2 makes it


Usage = namedtuple('Usage', 'total used free')


def test_free_space_is_measured_where_the_directory_will_be(tmp_path):
    seen = []

    def usage(path):
        seen.append(path)
        return Usage(0, 0, 10 * demo_record.GIB)
    ok, line = demo_record.check_free_space(str(tmp_path / 'not' / 'yet'), 5, usage)
    assert ok and seen == [str(tmp_path)]
    assert '10.0 GB' in line and str(tmp_path) in line


def test_too_little_free_space_means_no_recording_and_says_so(tmp_path):
    ok, line = demo_record.check_free_space(
        str(tmp_path), 5, lambda p: Usage(0, 0, int(4.9 * demo_record.GIB)))
    assert not ok
    assert 'NOT RECORDING' in line and 'the demo runs' in line and '4.9 GB' in line


def test_nothing_in_the_recording_code_deletes_or_prunes():
    """~/data/logs is data of record: none of this code has a way to delete a file."""
    for path in (PACKAGE / 'marine_simulation' / 'demo_record.py', SCRIPT, LAUNCH):
        text = path.read_text()
        for word in ('rmtree', 'unlink', 'os.remove', 'rmdir', 'truncate', "open(path, 'w"):
            assert word not in text, (path.name, word)


# -- the recorder's supervision (fakes) --------------------------------------------------------

def _load_script():
    spec = importlib.util.spec_from_file_location('demo_record_script', str(SCRIPT))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class FakeRecorder:
    """A recorder process: ends when told (``finish``) or after a SIGINT."""

    def __init__(self, ends_on_sigint=True, status_on_sigint=0):
        self.signals = []
        self.status = None
        self.ends_on_sigint = ends_on_sigint
        self.status_on_sigint = status_on_sigint

    def poll(self):
        return self.status

    def send_signal(self, signum):
        self.signals.append(signum)
        if self.ends_on_sigint and signum == signal.SIGINT:
            self.status = self.status_on_sigint


class Harness:

    def __init__(self, module, tmp_path, free=True, **kwargs):
        self.recorders = []
        self.commands = []
        self.time = 0.0
        self.free = [free] if isinstance(free, bool) else list(free)
        self.on_sleep = None
        self.supervisor = module.Supervisor(
            str(tmp_path), _config(), ['bluefin'], popen=self.popen, clock=lambda: self.time,
            sleep=self.sleep, check_free=self.check_free, **kwargs)

    def popen(self, command, preexec_fn=None):
        assert callable(preexec_fn)
        self.commands.append(command)
        recorder = FakeRecorder()
        self.recorders.append(recorder)
        return recorder

    def sleep(self, seconds):
        self.time += seconds
        if self.on_sleep:
            self.on_sleep(self)

    def check_free(self, path, threshold):
        ok = self.free.pop(0) if len(self.free) > 1 else self.free[0]
        return ok, 'free: %s' % ok


def test_a_stop_is_one_sigint_and_a_clean_exit(tmp_path):
    h = Harness(_load_script(), tmp_path)

    def stop_once(h):
        if h.time > 1 and not h.supervisor.stop_requested:
            h.supervisor.request_stop(signal.SIGHUP)
    h.on_sleep = stop_once
    assert h.supervisor.run() == 0
    (recorder,) = h.recorders
    assert recorder.signals == [signal.SIGINT]
    assert h.commands[0][h.commands[0].index('--output') + 1] == str(tmp_path / 'bag')


def test_a_second_sigterm_is_passed_on_as_sigterm_and_further_signals_are_not(tmp_path):
    h = Harness(_load_script(), tmp_path)
    stuck = FakeRecorder(ends_on_sigint=False)
    h.popen = lambda command, preexec_fn=None: (h.recorders.append(stuck), stuck)[1]
    h.supervisor._popen = h.popen

    def signals(h):
        if 1 < h.time < 1.3:
            h.supervisor.request_stop(signal.SIGINT)
            h.supervisor.request_stop(signal.SIGINT)       # a second ctrl-c: nothing more
            h.supervisor.request_stop(signal.SIGTERM)      # launch's escalation
        if h.time > 2:
            stuck.status = 0
    h.on_sleep = signals
    assert h.supervisor.run() == 0
    assert stuck.signals == [signal.SIGINT, signal.SIGTERM]


def test_a_stop_that_comes_while_the_recorder_is_being_started_is_passed_on(tmp_path):
    h = Harness(_load_script(), tmp_path)
    real = h.popen

    def popen(command, preexec_fn=None):
        h.supervisor.request_stop(signal.SIGTERM)      # before self.process is assigned
        return real(command, preexec_fn)
    h.supervisor._popen = popen
    assert h.supervisor.run() == 0
    assert h.recorders[0].signals == [signal.SIGINT]


def test_a_crashed_recorder_is_started_again_into_a_new_bag_and_gives_up_in_the_end(tmp_path):
    h = Harness(_load_script(), tmp_path, max_restarts=2, restart_delay=1.0)
    real = h.popen

    def popen(command, preexec_fn=None):
        recorder = real(command, preexec_fn)
        recorder.status = 7                            # dies at once
        os.mkdir(command[command.index('--output') + 1])   # as rosbag2 would have
        return recorder
    h.supervisor._popen = popen
    assert h.supervisor.run() == 1
    outputs = [c[c.index('--output') + 1] for c in h.commands]
    assert outputs == [str(tmp_path / n) for n in ('bag', 'bag-2', 'bag-3')]


def test_no_room_at_the_start_records_nothing_and_ends_cleanly(tmp_path):
    h = Harness(_load_script(), tmp_path, free=False)
    assert h.supervisor.run() == 0
    assert h.commands == []


def test_running_out_of_room_stops_the_recorder_cleanly(tmp_path):
    h = Harness(_load_script(), tmp_path, free=[True, True, False], disk_check_period=10.0)
    assert h.supervisor.run() == 0
    (recorder,) = h.recorders
    assert recorder.signals == [signal.SIGINT]
    assert 20 <= h.time < 31


def test_a_missing_run_directory_records_nothing(tmp_path):
    h = Harness(_load_script(), tmp_path / 'gone')
    h.supervisor.run_dir = str(tmp_path / 'gone')
    assert h.supervisor.run() == 1 and h.commands == []


# -- the recorder's supervision (real processes, a fake ros2) ----------------------------------

FAKE_ROS2 = r"""#!/usr/bin/env python3
import os, signal, sys, time
out = sys.argv[sys.argv.index('--output') + 1]
os.mkdir(out)
log = open(os.path.join(out, 'fake.log'), 'a', buffering=1)
log.write('started pid=%d sid=%d pgid=%d\n' % (os.getpid(), os.getsid(0), os.getpgid(0)))
def stop(signum, frame):
    log.write('got %s\n' % signal.Signals(signum).name)
    time.sleep(float(os.environ.get('FAKE_CLOSE_S', '0.3')))
    log.write('closed\n')
    sys.exit(0)
signal.signal(signal.SIGINT, stop)
signal.signal(signal.SIGTERM, stop)
log.write('hup=%s\n' % (signal.getsignal(signal.SIGHUP) == signal.SIG_IGN))
while True:
    time.sleep(0.05)
"""


@pytest.fixture
def fake_ros2(tmp_path):
    bin_dir = tmp_path / 'bin'
    bin_dir.mkdir()
    ros2 = bin_dir / 'ros2'
    ros2.write_text(FAKE_ROS2)
    ros2.chmod(ros2.stat().st_mode | stat.S_IXUSR)
    run = tmp_path / 'run'
    run.mkdir()
    env = dict(os.environ, PATH='%s:%s' % (bin_dir, os.environ['PATH']),
               PYTHONPATH=os.pathsep.join([str(PACKAGE)] + sys.path))
    started = []
    yield run, env, started
    # Teardown runs even when a test failed: no supervisor or recorder outlives it.
    for proc in started:
        if proc.poll() is None:
            try:
                os.killpg(proc.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
        proc.communicate(timeout=10)
    log = run / 'bag' / 'fake.log'
    if log.exists():
        for word in log.read_text().split():
            if word.startswith('pid='):
                try:
                    os.kill(int(word[4:]), signal.SIGKILL)
                except ProcessLookupError:
                    pass


def _start(run, env, started):
    proc = subprocess.Popen(
        [sys.executable, str(SCRIPT), '--run-dir', str(run), '--roster', str(ROSTER),
         '--config', str(CONFIG), '--min-free-gb', '0'],
        env=env, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True,
        start_new_session=True)
    started.append(proc)
    log = run / 'bag' / 'fake.log'
    end = time.monotonic() + 20
    while time.monotonic() < end:
        if log.exists() and 'hup=' in log.read_text():
            return proc, log
        time.sleep(0.05)
    proc.kill()
    raise AssertionError('the fake recorder never started: %s' % (proc.communicate(),))


@pytest.mark.parametrize('sig', [signal.SIGINT, signal.SIGTERM, signal.SIGHUP])
def test_ctrl_c_a_closed_terminal_or_a_stop_reach_the_recorder_as_one_sigint(fake_ros2, sig):
    run, env, started = fake_ros2
    proc, log = _start(run, env, started)
    text = log.read_text()
    assert 'sid=%d' % proc.pid not in text          # a session of its own
    assert 'hup=True' in text
    os.killpg(proc.pid, sig)                         # the whole foreground group, like a tty
    out, err = proc.communicate(timeout=20)
    assert proc.returncode == 0, err
    lines = log.read_text().splitlines()
    assert lines[-2:] == ['got SIGINT', 'closed']
    assert sum(1 for line in lines if line.startswith('got ')) == 1
    assert 'stopping the recorder (SIGINT)' in err and str(run / 'bag') in err


def test_a_killed_supervisor_still_lets_the_recorder_close_its_bag(fake_ros2):
    run, env, started = fake_ros2
    proc, log = _start(run, env, started)
    proc.kill()
    proc.wait(timeout=10)
    end = time.monotonic() + 10
    while time.monotonic() < end and 'closed' not in log.read_text():
        time.sleep(0.05)
    assert log.read_text().splitlines()[-2:] == ['got SIGINT', 'closed']


def test_the_supervisor_waits_for_a_slow_close(fake_ros2):
    run, env, started = fake_ros2
    env['FAKE_CLOSE_S'] = '2'
    proc, log = _start(run, env, started)
    started = time.monotonic()
    proc.send_signal(signal.SIGINT)
    proc.communicate(timeout=20)
    assert time.monotonic() - started >= 1.9
    assert log.read_text().splitlines()[-1] == 'closed'


def test_a_bad_roster_or_configuration_records_nothing_and_fails(tmp_path):
    result = subprocess.run(
        [sys.executable, str(SCRIPT), '--run-dir', str(tmp_path), '--roster',
         str(tmp_path / 'nope.yaml'), '--config', str(CONFIG)],
        env=dict(os.environ, PYTHONPATH=os.pathsep.join([str(PACKAGE)] + sys.path)),
        capture_output=True, text=True, timeout=30)
    assert result.returncode == 1 and 'NOT RECORDING' in result.stderr
    assert os.listdir(tmp_path) == []


# -- the launch file ---------------------------------------------------------------------------

def _launch_module():
    spec = importlib.util.spec_from_file_location('demo_record_launch', str(LAUNCH))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_launch_waits_long_enough_on_sigint_and_stays_inside_the_managers_guard():
    from launch_manager_proto import manager
    module = _launch_module()
    assert module.SIGTERM_TIMEOUT >= 30
    assert module.SIGTERM_TIMEOUT + module.SIGKILL_TIMEOUT < manager.TEARDOWN_GRACE_S
    process = module.record_process('/run', '/roster.yaml', 'a,b', '/c.yaml', '3')
    from launch import LaunchContext
    from launch.utilities import perform_substitutions
    context = LaunchContext()
    assert perform_substitutions(context, process._ExecuteLocal__sigterm_timeout) == '30'
    assert perform_substitutions(context, process._ExecuteLocal__sigkill_timeout) == '10'
    cmd = [perform_substitutions(context, part) for part in process.cmd]
    assert cmd[0].endswith('/demo_record.py')
    assert cmd[1:] == ['--run-dir', '/run', '--roster', '/roster.yaml', '--boats', 'a,b',
                       '--config', '/c.yaml', '--min-free-gb', '3']


def test_launch_refuses_a_missing_run_directory(tmp_path):
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument
    module = _launch_module()
    context = LaunchContext()
    for entity in module.generate_launch_description().entities:
        if isinstance(entity, DeclareLaunchArgument):
            entity.visit(context)
    context.launch_configurations['run_dir'] = str(tmp_path / 'gone')
    context.launch_configurations['roster_file'] = str(ROSTER)
    with pytest.raises(ValueError, match='not a directory'):
        module.launch_setup(context)
    context.launch_configurations['run_dir'] = ''
    with pytest.raises(ValueError, match='run_dir is required'):
        module.launch_setup(context)
    context.launch_configurations['run_dir'] = str(tmp_path)
    (process,) = module.launch_setup(context)
    assert os.listdir(tmp_path) == []           # the launch makes nothing itself
