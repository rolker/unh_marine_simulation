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
Tests of the demo's automatic reset: ``marine_simulation.auto_reset_core`` and its node.

The core tests need no ROS. The node tests run ``scripts/demo_auto_reset.py`` in-process on a
private ROS domain (never the live demo's), with its reset publisher and the three service
clients (the two reset services, CAMP's clear_tracks) replaced by recorders, so nothing is
published or called on a real graph; the clock is a fake one. The launch wiring is
``test_demo_boats_launch.py``'s and the manager's option ``test_demo_manager.py``'s.
"""

import importlib.util
import json
import math
import os
import pathlib

from marine_simulation import auto_reset_core as core
from marine_simulation import demo_perspective
from marine_simulation import demo_support
import pytest
import yaml

try:
    import rclpy
    from marine_interfaces.msg import CoverageAssessment
    from rclpy.parameter import Parameter
    from std_msgs.msg import Bool, String
    HAVE_ROS = True
except ImportError:             # pragma: no cover - the ROS tests are skipped without ROS
    HAVE_ROS = False

needs_ros = pytest.mark.skipif(not HAVE_ROS, reason='ROS 2 is not sourced')

PACKAGE = pathlib.Path(__file__).resolve().parents[1]
SCRIPT = PACKAGE / 'scripts' / 'demo_auto_reset.py'
PARAMS = PACKAGE / 'config' / 'demo_params.yaml'
RECORD = PACKAGE / 'config' / 'demo_record.yaml'
BOATS = ['bluefin', 'clownfish', 'urchin', 'beluga']


def _state(state='AUTONOMOUS', **extra):
    return json.dumps(dict(state=state, reason='', mission='RUNNING', **extra))


def _logged():
    lines = []
    return lines, lines.append


def _core(boats=BOATS, **params):
    lines, log = _logged()
    c = core.AutoResetCore(boats, core.params_from(params), log)
    return c, lines


def _all(c, now, state='AUTONOMOUS', boats=None):
    for b in boats or c.boats:
        c.on_state(b, _state(state), now)


def _ready(c, start=0.0, hold=30.0, covered=0.8):
    """Every boat AUTONOMOUS from ``start``, kept fresh up to ``start + hold``; coverage."""
    t = start
    while t <= start + hold + 1e-9:
        _all(c, t)
        t += 1.0
    c.on_coverage('target', 1000.0, covered * 1000.0)
    return start + hold


# -- the parameters ----------------------------------------------------------------------------

def test_the_defaults_are_the_users_spec():
    p = core.Params()
    assert (p.enabled, p.coverage_threshold, p.all_auto_hold_s, p.min_interval_s) == \
        (True, 0.7, 30.0, 120.0)
    p.validate()


def test_the_demo_params_file_holds_exactly_the_defaults():
    data = yaml.safe_load(PARAMS.read_text())
    values = data['/**/demo_auto_reset']['ros__parameters']
    assert set(values) == set(core.PARAM_NAMES)
    assert core.params_from(values) == core.Params()
    assert values['coverage_threshold'] == 0.7 and values['all_auto_hold_s'] == 30.0
    assert values['min_interval_s'] == 120.0 and values['enabled'] is True
    # floats in the file: a ROS parameter declared from them stays a double
    for name in ('coverage_threshold', 'all_auto_hold_s', 'min_interval_s', 'state_timeout_s'):
        assert isinstance(values[name], float)


@pytest.mark.parametrize('name, value', [
    ('coverage_threshold', 0.0), ('coverage_threshold', 1.01), ('coverage_threshold', 50),
    ('coverage_threshold', math.nan), ('coverage_threshold', '0.5'),
    ('coverage_threshold', True), ('all_auto_hold_s', -0.1), ('min_interval_s', -1),
    ('min_interval_s', math.inf), ('state_timeout_s', 0.0), ('enabled', 1),
    ('enabled', 'true')])
def test_a_bad_parameter_is_refused_with_its_name(name, value):
    with pytest.raises(ValueError, match=name):
        core.params_from({name: value})


def test_ints_become_floats_and_the_edges_are_allowed():
    p = core.params_from({'all_auto_hold_s': 0, 'min_interval_s': 0, 'coverage_threshold': 1})
    assert (p.all_auto_hold_s, p.min_interval_s, p.coverage_threshold) == (0.0, 0.0, 1.0)
    assert isinstance(p.all_auto_hold_s, float)


def test_an_unknown_parameter_is_refused():
    with pytest.raises(ValueError, match='unknown'):
        core.params_from({'hold': 3.0})


def test_params_from_applies_to_a_base():
    base = core.params_from({'coverage_threshold': 0.7})
    assert core.params_from({'min_interval_s': 10.0}, base).coverage_threshold == 0.7


@pytest.mark.parametrize('boats', [[], ['a', 'a'], [''], [3]])
def test_the_boats_must_be_given_once_each(boats):
    with pytest.raises(ValueError):
        core.AutoResetCore(boats)


# -- the inputs --------------------------------------------------------------------------------

def test_nothing_is_reset_before_any_input():
    c, _ = _core()
    d = c.evaluate(100.0)
    assert not d.reset and d.key == core.KEY_NO_STATE
    assert d.text == 'not resetting: no watchdog state from bluefin, clownfish, urchin, beluga'


def test_a_boat_with_no_state_blocks_and_is_named():
    c, _ = _core()
    for t in range(0, 40):
        _all(c, float(t), boats=BOATS[:3])
    c.on_coverage('target', 1000.0, 900.0)
    d = c.evaluate(39.0)
    assert d.key == core.KEY_NO_STATE and d.text.endswith('from beluga') and not d.reset


def test_a_stale_state_counts_as_missing_and_restarts_that_boats_clock():
    c, _ = _core(state_timeout_s=5.0)
    end = _ready(c, hold=40.0)
    assert c.evaluate(end).reset
    # beluga's watchdog goes quiet (died, respawning)
    for t in range(41, 47):
        _all(c, float(t), boats=BOATS[:3])
    assert c.evaluate(45.0).reset                    # 5 s after its last one: still fresh
    assert c.evaluate(45.5).key == core.KEY_NO_STATE  # past state_timeout_s
    c.on_state('beluga', _state(), 46.0)            # back: its clock starts again
    assert c.autonomous_for('beluga', 46.0) == 0.0
    assert c.evaluate(46.0).key == core.KEY_HOLD


def test_a_state_that_is_not_one_counts_as_missing_and_is_logged_once():
    c, lines = _core(boats=['a'])
    for text in ('not json', '[1, 2]', '{"reason": "idle"}', '{"state": ""}', '{"state": 3}'):
        c.on_state('a', text, 1.0)
    assert c.boat_state('a', 1.0) is None
    assert c.evaluate(1.0).key == core.KEY_NO_STATE
    assert len(lines) == 1 and 'counted as missing' in lines[0]
    c.on_state('a', _state(), 2.0)
    assert c.boat_state('a', 2.0) == 'AUTONOMOUS'
    c.on_state('a', 'garbage', 3.0)
    assert len(lines) == 2                          # a new bad run after a good one is logged


def test_another_boats_state_is_ignored():
    c, _ = _core(boats=['a'])
    c.on_state('zz', _state(), 1.0)
    assert c.evaluate(1.0).key == core.KEY_NO_STATE


# -- never while somebody plays ----------------------------------------------------------------

@pytest.mark.parametrize('state', ['MANUAL', 'BOOT', 'SOMETHING_NEW'])
def test_a_boat_that_is_not_autonomous_blocks_whatever_the_coverage(state):
    c, _ = _core()
    end = _ready(c, hold=600.0, covered=1.0)
    c.on_state('urchin', _state(state), end)
    d = c.evaluate(end)
    assert not d.reset and d.key == core.KEY_NOT_AUTONOMOUS
    assert d.text == 'not resetting: urchin %s' % state


def test_every_manual_boat_is_named():
    c, _ = _core()
    _all(c, 1.0, 'MANUAL')
    assert c.evaluate(1.0).text == ('not resetting: bluefin MANUAL, clownfish MANUAL, '
                                    'urchin MANUAL, beluga MANUAL')


def test_a_touch_restarts_the_clock():
    c, _ = _core()
    end = _ready(c, hold=29.0)                       # 29 s autonomous: one second short
    assert c.evaluate(end).key == core.KEY_HOLD
    c.on_state('clownfish', _state('MANUAL'), end + 0.5)   # a visitor touches the pad
    assert c.evaluate(end + 0.5).key == core.KEY_NOT_AUTONOMOUS
    # the watchdog hands over again after its idle timeout
    back = end + 10.0
    for t in range(int(end) + 1, int(back) + 1):
        _all(c, float(t), boats=['bluefin', 'urchin', 'beluga'])
    c.on_state('clownfish', _state(), back)
    assert c.autonomous_for('clownfish', back) == 0.0
    t = back
    while t <= back + 30.0:
        _all(c, t)
        t += 1.0
    assert c.evaluate(back + 29.0).key == core.KEY_HOLD
    assert c.evaluate(back + 30.0).reset


def test_repeated_autonomous_states_do_not_restart_the_clock():
    c, _ = _core(boats=['a'])
    for t in range(0, 31):
        c.on_state('a', _state(), float(t))
    assert c.autonomous_for('a', 30.0) == 30.0


def test_the_clock_starts_when_autonomous_is_first_received():
    # a latched AUTONOMOUS found at start says nothing about since when
    c, _ = _core(boats=['a'])
    c.on_state('a', _state(idle_s=500.0), 1000.0)
    c.on_coverage('target', 10.0, 9.0)
    assert c.evaluate(1000.0).key == core.KEY_HOLD


# -- the coverage ------------------------------------------------------------------------------

def test_no_coverage_yet_blocks():
    c, _ = _core(boats=['a'])
    for t in range(0, 40):
        c.on_state('a', _state(), float(t))
    d = c.evaluate(39.0)
    assert d.key == core.KEY_NO_COVERAGE and d.text.endswith('yet')


@pytest.mark.parametrize('covered, key', [
    (699.9, core.KEY_COVERAGE_LOW), (700.0, core.KEY_RESET), (700.1, core.KEY_RESET),
    (1000.0, core.KEY_RESET), (0.0, core.KEY_COVERAGE_LOW)])
def test_the_threshold_is_at_or_above(covered, key):
    c, _ = _core()
    end = _ready(c)
    c.on_coverage('target', 1000.0, covered)
    assert c.evaluate(end).key == key


def test_the_coverage_text_is_whole_percent():
    c, _ = _core()
    end = _ready(c)
    c.on_coverage('target', 1000.0, 314.9)
    assert c.evaluate(end).text == 'not resetting: coverage 31 %, below 70 %'


def test_the_coverage_is_the_panels_covered_fraction_pooled_over_the_areas():
    c, _ = _core(boats=['a'])
    c.on_coverage('one', 1000.0, 600.0)
    c.on_coverage('two', 3000.0, 600.0)
    assert c.coverage() == pytest.approx(1200.0 / 4000.0)
    c.on_coverage('one', 1000.0, 1000.0)             # the latest of an area replaces it
    assert c.coverage() == pytest.approx(1600.0 / 4000.0)


@pytest.mark.parametrize('total, covered, expected', [
    (1000.0, 1500.0, 1.0), (1000.0, math.nan, 0.0), (1000.0, -5.0, 0.0),
    (0.0, 10.0, None), (math.inf, 1.0, None), (-1.0, 0.0, None), ('x', 1.0, None)])
def test_the_coverage_is_sanitised_as_the_panel_does_it(total, covered, expected):
    c, _ = _core(boats=['a'])
    c.on_coverage('t', total, covered)
    assert c.coverage() == expected


def test_an_area_of_no_size_is_no_coverage():
    c, _ = _core()
    end = _ready(c)
    c.on_coverage('target', 0.0, 0.0)
    assert c.evaluate(end).key == core.KEY_NO_COVERAGE


# -- the hold ----------------------------------------------------------------------------------

def test_the_hold_edge():
    c, _ = _core()
    _ready(c, hold=30.0)
    d = c.evaluate(29.9)
    assert d.key == core.KEY_HOLD
    assert d.text == ('not resetting yet: coverage 80 %, all 4 boats autonomous for 29 s of '
                      '30 s')
    d = c.evaluate(30.0)
    assert d.reset and d.key == core.KEY_RESET
    assert d.text == ('coverage 80 % and all 4 boats autonomous for 30 s: resetting the demo')


def test_the_hold_is_the_shortest_boat():
    c, _ = _core(boats=['a', 'b'])
    for t in range(0, 41):
        c.on_state('a', _state(), float(t))
        if t >= 20:
            c.on_state('b', _state(), float(t))
        elif t >= 1:
            c.on_state('b', _state('MANUAL'), float(t))
    c.on_coverage('target', 10.0, 9.0)
    assert c.evaluate(40.0).text.endswith('autonomous for 20 s of 30 s')
    assert c.evaluate(40.0).text.startswith('not resetting yet: coverage 90 %, all 2 boats')


def test_one_boat_reads_as_the_boat():
    c, _ = _core(boats=['a'])
    end = _ready(c)
    assert c.evaluate(end).text == 'coverage 80 % and the boat autonomous for 30 s: ' \
        'resetting the demo'


def test_a_zero_hold_resets_at_once():
    c, _ = _core(all_auto_hold_s=0.0)
    _all(c, 5.0)
    c.on_coverage('target', 10.0, 8.0)
    assert c.evaluate(5.0).reset


# -- after a reset -----------------------------------------------------------------------------

def test_a_reset_forgets_the_coverage_and_waits_the_minimum_interval():
    c, _ = _core()
    end = _ready(c)
    assert c.evaluate(end).reset
    c.begin_reset(end)
    assert c.evaluate(end).key == core.KEY_BUSY      # while the steps run
    c.end_reset()
    assert c.resets == 1 and c.last_reset == end
    # the boats stay autonomous through it; the old assessment does not count any more
    for t in range(int(end), int(end) + 200):
        _all(c, float(t))
    d = c.evaluate(end + 5.0)
    assert d.key == core.KEY_NO_COVERAGE and d.text.endswith('since the last reset')
    c.on_coverage('target', 1000.0, 0.0)            # the scorer's emptied result
    assert c.evaluate(end + 5.0).key == core.KEY_COVERAGE_LOW
    # even a full survey again does not reset before min_interval_s
    c.on_coverage('target', 1000.0, 1000.0)
    d = c.evaluate(end + 119.0)
    assert d.key == core.KEY_INTERVAL
    assert d.text == ('not resetting yet: coverage 100 % and all 4 boats autonomous, but the '
                      'last reset was 119 s ago (minimum 120 s)')
    assert c.evaluate(end + 120.0).reset


def test_a_reset_by_the_operator_starts_the_interval_too():
    c, _ = _core()
    end = _ready(c)
    c.on_reset(end - 10.0)                           # the panel's Reset, seen on the topic
    assert c.coverage() is None
    c.on_coverage('target', 1000.0, 900.0)
    assert c.evaluate(end).key == core.KEY_INTERVAL
    assert c.resets == 0                             # not ours


def test_a_failed_scorer_reset_cannot_retrigger_before_the_interval():
    c, _ = _core()
    end = _ready(c)
    c.begin_reset(end)
    c.end_reset()
    # the scorer did not reset: its next assessment still says 80 %
    c.on_coverage('target', 1000.0, 800.0)
    for t in range(int(end), int(end) + 130):
        _all(c, float(t))
    assert c.evaluate(end + 60.0).key == core.KEY_INTERVAL
    assert c.evaluate(end + 120.0).reset


# -- switches ----------------------------------------------------------------------------------

def test_disabled_never_resets():
    c, _ = _core(enabled=False)
    end = _ready(c)
    assert c.evaluate(end).key == core.KEY_DISABLED and not c.evaluate(end).reset
    c.set_params(core.params_from({'enabled': True}, c.params))
    assert c.evaluate(end).reset


def test_a_bad_live_parameter_keeps_the_old_ones():
    c, _ = _core()
    with pytest.raises(ValueError):
        c.set_params(core.Params(coverage_threshold=2.0))
    assert c.params == core.Params()


def test_a_due_reset_waits_for_what_it_needs():
    c, _ = _core()
    end = _ready(c)
    d = c.evaluate(end, ['/demo/mbes/cube_bathymetry/reset is not available'])
    assert not d.reset and d.key == core.KEY_UNAVAILABLE
    assert d.text == ('coverage 80 % and all 4 boats autonomous for 30 s, but not resetting: '
                      '/demo/mbes/cube_bathymetry/reset is not available')
    assert c.evaluate(end).reset


def test_the_snapshot_is_json_with_the_decision():
    c, _ = _core(boats=['a', 'b'])
    end = _ready(c)
    d = c.evaluate(end)
    snap = json.loads(core.snapshot_json(c.snapshot(end, d)))
    assert snap['coverage'] == 0.8 and snap['decision'] == 'reset'
    assert snap['boats']['a'] == {'state': 'AUTONOMOUS', 'autonomous_s': 30.0}
    assert snap['params']['coverage_threshold'] == 0.7
    assert snap['since_reset_s'] is None and snap['resets'] == 0
    assert snap['reason'] == d.text and snap['in_progress'] is False


def test_the_report_uses_the_panels_words():
    assert core.report([(core.STEP_BOATS, True, ''), (core.STEP_GRID, False, 'down'),
                        (core.STEP_SCORE, True, 'reset')]) == \
        'boats reset; grid NOT cleared (down); score cleared'


# -- names -------------------------------------------------------------------------------------

def test_the_reset_is_the_tide_panels_reset():
    # the very names the operator's panel is configured with
    panel = yaml.safe_load(demo_perspective.sim_tide_config())
    module = _load()
    assert module.SIM_RESET_TOPIC == panel['reset_topic'] == '/asv_sim/sim_reset'
    assert module.CUBE_RESET_SERVICE == panel['cube_reset_service'] == \
        '/demo/mbes/cube_bathymetry/reset'
    assert module.SCORER_RESET_SERVICE == panel['scorer_reset_service'] == \
        '/coverage_assessment/reset'
    assert module.COVERAGE_TOPIC == '/coverage_assessment'


def test_the_status_topic_is_recorded():
    full = core.NODE_NAMESPACE + '/' + core.STATUS_TOPIC
    assert full == '/demo/demo_auto_reset/state'
    record = yaml.safe_load(RECORD.read_text())['record']
    assert full in record['global']


# -- the node ----------------------------------------------------------------------------------

def _load(name='demo_auto_reset'):
    if not HAVE_ROS:
        pytest.skip('ROS 2 is not sourced')
    spec = importlib.util.spec_from_file_location(name, SCRIPT)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class Clock:

    def __init__(self, now=1000.0):
        self.now = now

    def __call__(self):
        return self.now


class FakeFuture:

    def __init__(self):
        self._callbacks = []
        self._done = False
        self._result = None

    def add_done_callback(self, callback):
        self._callbacks.append(callback)

    def answer(self, success=True, message=''):
        from std_srvs.srv import Trigger
        self._done = True
        self._result = Trigger.Response(success=success, message=message)
        for callback in self._callbacks:
            callback(self)

    def result(self):
        return self._result


class FakeClient:

    def __init__(self, service, events, ready=True):
        self.service, self.events, self.ready = service, events, ready
        self.futures = []

    def service_is_ready(self):
        return self.ready

    def call_async(self, request):
        self.events.append(('call', self.service))
        future = FakeFuture()
        self.futures.append(future)
        return future


class FakePublisher:

    def __init__(self, topic, events):
        self.topic, self.events = topic, events

    def publish(self, msg):
        self.events.append(('publish', self.topic, msg.data))


@pytest.fixture
def ros(monkeypatch):
    if not HAVE_ROS:
        pytest.skip('ROS 2 is not sourced')
    # 101..200: never a live demo's domain (run_demo.sh uses 42)
    monkeypatch.setenv('ROS_DOMAIN_ID', str(101 + os.getpid() % 100))
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    created = []

    def start(*params, boats=('a', 'b')):
        args = ['--ros-args', '-r', '__ns:=/demo', '-p', 'boats:=[%s]' % ', '.join(boats)]
        for p in params:
            args += ['-p', p]
        rclpy.init(args=args)
        module = _load()
        clock = Clock()
        node = module.DemoAutoReset(clock=clock)
        created.append(node)
        events = []
        node.reset_pub = FakePublisher(module.SIM_RESET_TOPIC, events)
        node.cube_client = FakeClient(module.CUBE_RESET_SERVICE, events)
        node.scorer_client = FakeClient(module.SCORER_RESET_SERVICE, events)
        # its own record: the reset's steps above are not changed by CAMP's track clearing
        node.camp_client = FakeClient(module.CAMP_CLEAR_TRACKS_SERVICE, [])
        node.unavailable_real = node.unavailable
        node.unavailable = lambda: []
        return module, node, clock, events
    yield start
    for node in created:
        node.destroy_node()
    rclpy.try_shutdown()


def _subscription(node, topic):
    (sub,) = [s for s in node.subscriptions if s.topic_name == topic]
    return sub


def _feed(node, clock, seconds, state='AUTONOMOUS', boats=('a', 'b'), covered=800.0):
    """Every boat's watchdog state every second for ``seconds``, then one assessment."""
    end = clock.now + seconds
    while clock.now <= end + 1e-9:
        for b in boats:
            _subscription(node, '/%s/demo_watchdog/state' % b).callback(
                String(data=_state(state)))
        clock.now += 1.0
    clock.now = end
    msg = CoverageAssessment()
    msg.area.id = 'target'
    msg.area_total, msg.area_covered = 1000.0, covered
    _subscription(node, '/coverage_assessment').callback(msg)


@needs_ros
def test_the_node_reads_the_watchdogs_and_the_scorer_and_publishes_its_status(ros):
    module, node, clock, events = ros()
    assert node.get_fully_qualified_name() == '/demo/demo_auto_reset'
    topics = {s.topic_name for s in node.subscriptions}
    assert topics == {'/a/demo_watchdog/state', '/b/demo_watchdog/state',
                      '/coverage_assessment', '/asv_sim/sim_reset'}
    from rclpy.qos import DurabilityPolicy
    for topic in ('/a/demo_watchdog/state', '/coverage_assessment'):
        assert _subscription(node, topic).qos_profile.durability == \
            DurabilityPolicy.TRANSIENT_LOCAL
    assert _subscription(node, '/coverage_assessment').qos_profile.depth == 100
    assert node.status_pub.topic_name == '/demo/demo_auto_reset/state'
    assert node.cube_client.service == '/demo/mbes/cube_bathymetry/reset'


@needs_ros
def test_the_reset_is_the_panels_steps_in_its_order(ros):
    module, node, clock, events = ros()
    _feed(node, clock, 30.0)
    node.tick()
    assert node.decision.reset and node.core.in_progress
    # the boats first, then the CUBE; the scorer only once the CUBE has answered
    assert events == [('publish', '/asv_sim/sim_reset', True),
                      ('call', '/demo/mbes/cube_bathymetry/reset')]
    node.cube_client.futures[0].answer(True, 'reset')
    assert events[-1] == ('call', '/coverage_assessment/reset')
    assert node.core.in_progress
    node.scorer_client.futures[0].answer(True, 'reset (active)')
    assert not node.core.in_progress and node.core.resets == 1
    assert len(events) == 3
    # no second reset: the coverage is forgotten and the interval runs
    clock.now += 1.0
    node.tick()
    assert node.decision.key == core.KEY_NO_COVERAGE and len(events) == 3


@needs_ros
def test_a_failed_or_missing_cube_still_clears_the_score(ros):
    module, node, clock, events = ros()
    _feed(node, clock, 30.0)
    node.tick()
    node.cube_client.futures[0].answer(False, 'not configured')
    assert events[-1] == ('call', '/coverage_assessment/reset')
    node.scorer_client.futures[0].answer(True, '')
    assert node.core.resets == 1 and not node.core.in_progress


@needs_ros
def test_a_service_that_went_away_between_the_check_and_the_call_is_a_failed_step(ros):
    module, node, clock, events = ros()
    node.cube_client.ready = False
    _feed(node, clock, 30.0)
    node.tick()
    assert events == [('publish', '/asv_sim/sim_reset', True),
                      ('call', '/coverage_assessment/reset')]
    node.scorer_client.futures[0].answer(True, '')
    assert not node.core.in_progress


@needs_ros
def test_a_step_that_never_answers_times_out_and_its_late_answer_is_ignored(ros):
    module, node, clock, events = ros()
    _feed(node, clock, 30.0)
    node.tick()
    clock.now += module.CALL_TIMEOUT_S + 0.1
    node.tick()
    assert events[-1] == ('call', '/coverage_assessment/reset')
    node.cube_client.futures[0].answer(True, '')     # too late
    assert len(node.scorer_client.futures) == 1
    clock.now += module.CALL_TIMEOUT_S + 0.1
    node.tick()                                      # the scorer never answers either
    assert not node.core.in_progress and node.core.resets == 1
    node.scorer_client.futures[0].answer(True, '')
    assert node.core.resets == 1 and len(events) == 3


@needs_ros
def test_nothing_is_sent_while_a_boat_is_manual(ros):
    module, node, clock, events = ros()
    _feed(node, clock, 600.0, covered=1000.0)
    _subscription(node, '/b/demo_watchdog/state').callback(String(data=_state('MANUAL')))
    node.tick()
    assert events == [] and node.decision.key == core.KEY_NOT_AUTONOMOUS


@needs_ros
def test_nothing_is_sent_when_the_reset_cannot_be_done_whole(ros):
    module, node, clock, events = ros()
    node.unavailable = lambda: ['/coverage_assessment/reset is not available']
    _feed(node, clock, 30.0)
    node.tick()
    assert events == [] and node.decision.key == core.KEY_UNAVAILABLE


@needs_ros
def test_unavailable_wants_asv_sim_on_the_topic_and_both_services(ros, monkeypatch):
    module, node, clock, events = ros()
    node.unavailable = node.unavailable_real

    class Info:

        def __init__(self, name):
            self.node_name = name
    infos = [Info('demo_auto_reset'), Info('demo_recorder')]
    monkeypatch.setattr(node, 'get_subscriptions_info_by_topic', lambda topic: infos)
    node.scorer_client.ready = False
    assert node.unavailable() == ['/asv_sim/sim_reset has no asv_sim subscribed',
                                  '/coverage_assessment/reset is not available']
    infos.append(Info('asv_sim'))
    node.scorer_client.ready = True
    assert node.unavailable() == []


@needs_ros
def test_an_operator_reset_starts_the_interval_but_our_own_echo_does_not_count_twice(ros):
    module, node, clock, events = ros()
    reset = _subscription(node, '/asv_sim/sim_reset')
    reset.callback(Bool(data=True))
    assert node.core.last_reset == clock.now
    reset.callback(Bool(data=False))                # not a reset
    clock.now += 200.0
    _feed(node, clock, 30.0)
    node.tick()
    started = node.core.last_reset
    reset.callback(Bool(data=True))                 # our own publication coming back
    assert node.core.last_reset == started


@needs_ros
def test_the_thresholds_are_live_parameters(ros):
    module, node, clock, events = ros()
    result = node.set_parameters([Parameter('coverage_threshold', value=0.75),
                                  Parameter('all_auto_hold_s', value=45)])
    assert all(r.successful for r in result)
    assert node.core.params.coverage_threshold == 0.75
    assert node.core.params.all_auto_hold_s == 45.0
    bad = node.set_parameters([Parameter('coverage_threshold', value=75.0)])
    assert not bad[0].successful and 'coverage_threshold' in bad[0].reason
    assert node.core.params.coverage_threshold == 0.75
    off = node.set_parameters([Parameter('enabled', value=False)])
    assert off[0].successful and node.core.params.enabled is False
    _feed(node, clock, 60.0, covered=1000.0)
    node.tick()
    assert events == [] and node.decision.key == core.KEY_DISABLED


@needs_ros
def test_the_boats_are_read_only(ros):
    module, node, clock, events = ros()
    result = node.set_parameters([Parameter('boats', value=['x'])])
    assert not result[0].successful


@needs_ros
def test_the_status_is_latched_json(ros, monkeypatch):
    module, node, clock, events = ros()
    sent = []
    monkeypatch.setattr(node.status_pub, 'publish', sent.append)
    _feed(node, clock, 10.0)
    node.tick()
    status = json.loads(sent[-1].data)
    assert status['decision'] == core.KEY_HOLD and status['coverage'] == 0.8
    assert set(status['boats']) == {'a', 'b'}


@needs_ros
def test_parameters_from_the_command_line(ros):
    module, node, clock, events = ros('coverage_threshold:=0.8', 'min_interval_s:=300')
    assert node.core.params.coverage_threshold == 0.8
    assert node.core.params.min_interval_s == 300.0         # an int given: a float held


@needs_ros
@pytest.mark.parametrize('args, match', [
    (['-p', 'boats:=[a]', '-p', 'coverage_threshold:=5.0'], 'coverage_threshold'),
    (['-p', 'all_auto_hold_s:=1.0'], 'boats'), (['-p', 'boats:=[]'], 'boats')])
def test_a_bad_start_parameter_refuses_the_start(monkeypatch, args, match):
    monkeypatch.setenv('ROS_DOMAIN_ID', str(101 + os.getpid() % 100))
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    module = _load('demo_auto_reset_bad')
    rclpy.init(args=['--ros-args'] + args)
    try:
        with pytest.raises(ValueError, match=match):
            module.DemoAutoReset()
    finally:
        rclpy.try_shutdown()


# -- CAMP's tracks -----------------------------------------------------------------------------

class FakeLogger:

    def __init__(self):
        self.lines = []

    def info(self, text):
        self.lines.append(('info', text))

    def warning(self, text):
        self.lines.append(('warning', text))

    def error(self, text):
        self.lines.append(('error', text))


def _camp_lines(logger):
    return [line for line in logger.lines if 'CAMP' in line[1] or 'clear_tracks' in line[1]]


def test_the_camp_service_is_camps_own_clear_tracks():
    module = _load()
    # camp PlatformManager: node-private ~/clear_tracks; the demo starts CAMP as node camp
    assert module.CAMP_CLEAR_TRACKS_SERVICE == '/%s/clear_tracks' % demo_support.CAMP_NODE_NAME
    assert module.CAMP_CLEAR_TRACKS_SERVICE == '/camp/clear_tracks'
    assert module.CAMP_CLEAR_DELAY_S > 0.0


@needs_ros
def test_our_reset_clears_camps_tracks_once_after_the_delay(ros):
    module, node, clock, events = ros()
    camp = node.camp_client
    assert node.camp_client.service == '/camp/clear_tracks'
    _feed(node, clock, 30.0)
    node.tick()
    assert node.core.in_progress and camp.events == []     # not at once: boats first
    _subscription(node, '/asv_sim/sim_reset').callback(Bool(data=True))   # our echo
    clock.now += module.CAMP_CLEAR_DELAY_S - 0.1
    node.tick()
    assert camp.events == []
    clock.now += 0.2
    node.tick()
    assert camp.events == [('call', '/camp/clear_tracks')]
    clock.now += 10.0
    node.tick()
    assert len(camp.events) == 1                           # once per reset, echo or not
    # the reset's own steps are untouched
    assert events == [('publish', '/asv_sim/sim_reset', True),
                      ('call', '/demo/mbes/cube_bathymetry/reset'),
                      ('call', '/coverage_assessment/reset')]


@needs_ros
def test_our_reset_clears_camps_tracks_without_its_echo(ros):
    module, node, clock, events = ros()
    _feed(node, clock, 30.0)
    node.tick()
    clock.now += module.CAMP_CLEAR_DELAY_S
    node.tick()
    assert node.camp_client.events == [('call', '/camp/clear_tracks')]


@needs_ros
def test_the_operators_reset_clears_camps_tracks_too(ros):
    module, node, clock, events = ros()
    reset = _subscription(node, '/asv_sim/sim_reset')
    reset.callback(Bool(data=False))                       # not a reset
    clock.now += module.CAMP_CLEAR_DELAY_S + 1.0
    node.tick()
    assert node.camp_client.events == []
    reset.callback(Bool(data=True))                        # the panel's Reset
    clock.now += module.CAMP_CLEAR_DELAY_S
    node.tick()
    assert node.camp_client.events == [('call', '/camp/clear_tracks')]
    assert events == []                                    # nothing of ours is sent


@needs_ros
def test_a_reset_while_disabled_still_clears_camps_tracks(ros):
    module, node, clock, events = ros('enabled:=false')
    _subscription(node, '/asv_sim/sim_reset').callback(Bool(data=True))
    clock.now += module.CAMP_CLEAR_DELAY_S
    node.tick()
    assert node.camp_client.events == [('call', '/camp/clear_tracks')]


@needs_ros
def test_camps_answer_is_logged(ros, monkeypatch):
    module, node, clock, events = ros()
    logger = FakeLogger()
    monkeypatch.setattr(node, 'get_logger', lambda: logger)
    reset = _subscription(node, '/asv_sim/sim_reset')
    for success, message in ((True, 'cleared 412 track points from 4 nav sources on 4 '
                                    'platforms'), (False, 'busy')):
        reset.callback(Bool(data=True))
        clock.now += 200.0
        node.tick()
        node.camp_client.futures[-1].answer(success, message)
    lines = _camp_lines(logger)
    assert ('info', 'CAMP tracks: cleared 412 track points from 4 nav sources on 4 '
            'platforms') in lines
    assert ('warning', 'CAMP tracks not cleared: /camp/clear_tracks busy') in lines


@needs_ros
def test_a_failed_camp_call_is_logged_and_not_raised(ros, monkeypatch):
    module, node, clock, events = ros()
    logger = FakeLogger()
    monkeypatch.setattr(node, 'get_logger', lambda: logger)

    class Broken(FakeFuture):

        def result(self):
            raise RuntimeError('gone')

    future = Broken()
    monkeypatch.setattr(node.camp_client, 'call_async', lambda request: future)
    node.schedule_camp_clear(clock.now)
    clock.now += module.CAMP_CLEAR_DELAY_S
    node.tick()
    future.answer()
    assert ('warning', 'CAMP tracks not cleared: /camp/clear_tracks call failed: %r'
            % (RuntimeError('gone'),)) in _camp_lines(logger)

    def refuse(request):
        raise RuntimeError('context invalid')
    monkeypatch.setattr(node.camp_client, 'call_async', refuse)
    node.schedule_camp_clear(clock.now)
    clock.now += module.CAMP_CLEAR_DELAY_S
    node.tick()
    assert ('warning', 'CAMP tracks not cleared: /camp/clear_tracks call failed: %r'
            % (RuntimeError('context invalid'),)) in _camp_lines(logger)


@needs_ros
def test_camp_not_running_is_said_once_and_never_blocks_a_reset(ros, monkeypatch):
    module, node, clock, events = ros()
    logger = FakeLogger()
    monkeypatch.setattr(node, 'get_logger', lambda: logger)
    node.camp_client.ready = False
    for _ in range(3):
        _feed(node, clock, 30.0)
        node.tick()
        node.cube_client.futures[-1].answer(True, '')
        node.scorer_client.futures[-1].answer(True, '')
        clock.now += module.CAMP_CLEAR_DELAY_S
        node.tick()
        clock.now += 200.0
    assert node.core.resets == 3 and node.camp_client.events == []
    missing = [line for line in _camp_lines(logger) if 'not available' in line[1]]
    assert len(missing) == 1 and missing[0][0] == 'info'
    # back: said once, and cleared
    node.camp_client.ready = True
    node.schedule_camp_clear(clock.now)
    clock.now += module.CAMP_CLEAR_DELAY_S
    node.tick()
    assert node.camp_client.events == [('call', '/camp/clear_tracks')]
    assert ('info', '/camp/clear_tracks is available again') in logger.lines
