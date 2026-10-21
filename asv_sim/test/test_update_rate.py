"""The node's update_rate and nav_update_divisor parameters.

One timer steps the dynamics; the navigation outputs go out on every
``nav_update_divisor``-th tick from inside that callback. The defaults
reproduce the two fixed timers the node used to have (0.05 s dynamics,
0.2 s nav). Both parameters are live: ``update_rate`` re-creates the
timer, ``nav_update_divisor`` takes effect on the next update.

Runs under plain pytest (``colcon test``); the node is constructed directly
and ``update()`` is called by hand, no executor spins.
"""

import math
import pathlib

from asv_sim import asv_sim_node
from asv_sim.asv_sim_node import AsvSim
import pytest
import rclpy
from rclpy.parameter import Parameter
import yaml

DEMO_CONFIG = pathlib.Path(__file__).resolve().parents[1] / 'config' / 'demo.yaml'


@pytest.fixture
def sim(request):
    """Build an AsvSim with one default platform and the given -p overrides."""
    overrides = getattr(request, 'param', [])
    args = ['--ros-args', '-p', 'environment.current.speed:=0.0']
    for text in overrides:
        args += ['-p', text]
    rclpy.init(args=args)
    node = None
    try:
        node = AsvSim()
        yield node
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


def _count_nav(sim):
    calls = []
    sim.updateNav = lambda: calls.append(sim.get_clock().now())
    return calls


def _set(sim, name, value):
    return sim.set_parameters([Parameter(name, value=value)])[0]


def test_defaults_are_the_old_fixed_timers(sim):
    assert sim.get_parameter('update_rate').value == 20.0
    assert sim.get_parameter('nav_update_divisor').value == 4
    assert sim.update_timer.timer_period_ns == 50_000_000
    assert not hasattr(sim, 'nav_time'), 'the second timer is gone'
    assert list(sim.timers) == [sim.update_timer]


def test_nav_goes_out_on_every_divisor_th_update(sim):
    calls = _count_nav(sim)
    for i in range(1, 9):
        sim.update()
        assert len(calls) == i // 4, 'after update %d' % i


@pytest.mark.parametrize('sim', [['nav_update_divisor:=1']], indirect=True)
def test_divisor_one_publishes_nav_on_every_update(sim):
    calls = _count_nav(sim)
    for i in range(1, 6):
        sim.update()
        assert len(calls) == i


def test_nav_is_published_after_that_ticks_dynamics(sim):
    """At divisor 1 every nav message carries the state of the update it follows."""
    assert _set(sim, 'nav_update_divisor', 1).successful
    stamps = []
    platform = sim.platforms[0]
    sim.updateNav = lambda: stamps.append(platform.dynamics.last_update)
    sim.update()
    first = platform.dynamics.last_update
    sim.update()
    assert stamps == [first, platform.dynamics.last_update]
    assert stamps[1] > stamps[0]


def test_divisor_change_takes_effect_on_the_next_update(sim):
    calls = _count_nav(sim)
    sim.update()
    sim.update()
    assert calls == []
    assert _set(sim, 'nav_update_divisor', 2).successful
    sim.update()    # the two updates already counted satisfy a divisor of 2
    assert len(calls) == 1
    sim.update()
    sim.update()
    assert len(calls) == 2
    assert _set(sim, 'nav_update_divisor', 1).successful
    sim.update()
    assert len(calls) == 3


def test_update_rate_change_replaces_the_timer(sim):
    old = sim.update_timer
    result = _set(sim, 'update_rate', 25.0)
    assert result.successful, result.reason
    assert sim.update_timer is not old
    assert sim.update_timer.timer_period_ns == 40_000_000
    assert list(sim.timers) == [sim.update_timer], 'the old timer is destroyed'
    assert sim.update_rate == 25.0


def test_setting_the_same_update_rate_keeps_the_timer(sim):
    old = sim.update_timer
    assert _set(sim, 'update_rate', 20.0).successful
    assert sim.update_timer is old


@pytest.mark.parametrize('value', [0.0, -1.0, math.nan, math.inf, -math.inf, 0.05, 500.0])
def test_update_rate_outside_the_range_is_refused(sim, value):
    result = _set(sim, 'update_rate', value)
    assert not result.successful
    assert 'update_rate' in result.reason
    assert sim.update_rate == 20.0
    assert sim.update_timer.timer_period_ns == 50_000_000


@pytest.mark.parametrize('value', [0, -3, 2000])
def test_nav_update_divisor_outside_the_range_is_refused(sim, value):
    result = _set(sim, 'nav_update_divisor', value)
    assert not result.successful
    assert 'nav_update_divisor' in result.reason
    assert sim.nav_update_divisor == 4


@pytest.mark.parametrize('name, value', [('update_rate', 25), ('nav_update_divisor', 2.0),
                                         ('nav_update_divisor', True)])
def test_a_wrong_type_is_refused_not_coerced(sim, name, value):
    # rclpy's own static-type check answers before any callback runs; its
    # reason names the types, not the parameter. An integer 25 for
    # update_rate is the common slip: ros2 param set needs 25.0.
    result = _set(sim, name, value)
    assert not result.successful
    assert 'type' in result.reason.lower()
    assert sim.update_rate == 20.0
    assert sim.nav_update_divisor == 4


def test_rate_problem_names_every_refusal():
    assert asv_sim_node.AsvSim._rateProblem('update_rate', 20.0) == ''
    assert asv_sim_node.AsvSim._rateProblem('nav_update_divisor', 1) == ''
    assert asv_sim_node.AsvSim._rateProblem('something_else', 'x') == ''
    assert 'finite' in asv_sim_node.AsvSim._rateProblem('update_rate', math.nan)
    assert 'between' in asv_sim_node.AsvSim._rateProblem('update_rate', 0.0)
    assert 'double' in asv_sim_node.AsvSim._rateProblem('update_rate', 20)
    assert 'integer' in asv_sim_node.AsvSim._rateProblem('nav_update_divisor', 2.0)
    assert 'integer' in asv_sim_node.AsvSim._rateProblem('nav_update_divisor', True)
    assert 'between' in asv_sim_node.AsvSim._rateProblem('nav_update_divisor', 0)


def test_the_demo_steps_at_30_hz_with_fixes_every_third_update():
    """The demo config: 30 Hz dynamics (and truth poses), 10 Hz navigation fixes."""
    params = yaml.safe_load(DEMO_CONFIG.read_text())['asv_sim']['ros__parameters']
    assert params['update_rate'] == 30.0
    assert params['nav_update_divisor'] == 3
