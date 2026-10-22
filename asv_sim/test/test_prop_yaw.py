"""Yaw of the prop drive in ``asv_sim.dynamics.Dynamics``: cap and lag.

The rudder asks for ``rudder_coefficient * water speed over the rudder *
sin(rudder) / rudder_distance``, which grows with the speed (a fixed turning
radius) and used to be applied at once: 373 deg/s at 100 m/s in the arcade
demo. It is now capped at ``max_turn_rate`` and followed with a first-order
lag of ``yaw_time_constant`` seconds, 0 (the default) being the historical
instant response, so the only prop model in the configs (drix) is unchanged.

Runs under plain pytest (``colcon test``); no launch_test runner needed.
"""

import math
import random

from asv_sim import dynamics
from asv_sim import model
import pytest
import rclpy
import rclpy.node
from rclpy.parameter import Parameter
from rclpy.time import Time


def ns(seconds):
    return Time(nanoseconds=int(round(seconds * 1e9)))


@pytest.fixture
def node():
    rclpy.init()
    n = rclpy.node.Node('prop_yaw_test')
    try:
        yield n
    finally:
        n.destroy_node()
        rclpy.shutdown()


@pytest.fixture
def prop(node):
    m = model.Model('prop', node)
    m.idle_rpm = 0.0
    m.clutch_engagement_rpm = 0.0
    m.max_speed = 10.0
    m.max_power = 7700.0 * 10.0
    m.max_rpm_change_rate = 1e9
    m.max_rudder_change_rate = 1e9
    m.max_turn_rate = 1e6          # no cap unless a test sets one
    m.propulsion_type = 'prop'
    m.prop_pitch = m.max_rpm * m.gearbox_ratio / 15.0
    m.update_coefficients()
    return m


def asked_for(m, speed, rudder=1.0, prop_speed=15.0):
    """Return the yaw rate the rudder asks for, as the prop branch computes it."""
    rudder_speed = max(math.sqrt(prop_speed), speed)
    return (m.rudder_coefficient * rudder_speed
            * math.sin(math.radians(rudder * m.max_rudder_angle))
            / m.rudder_distance)


def boat(m, speed):
    d = dynamics.Dynamics(m, name='boat')
    d.update(0.0, 0.0, ns(0.0), apply_noise=False)
    d.speed = speed
    d.rpm = m.max_rpm
    return d


def test_default_lag_zero_is_the_historical_instant_yaw(prop):
    assert prop.yaw_time_constant == 0.0
    d = boat(prop, 6.0)
    d.update(1.0, 1.0, ns(0.05), apply_noise=False)
    assert d.yaw_rate == pytest.approx(asked_for(prop, 6.0), rel=0.05)


def test_the_yaw_rate_is_capped_at_max_turn_rate(prop):
    prop.max_turn_rate = 20.0
    d = boat(prop, 100.0)
    d.update(1.0, 1.0, ns(0.05), apply_noise=False)
    assert asked_for(prop, 100.0) > math.radians(20.0) * 5
    assert d.yaw_rate == pytest.approx(math.radians(20.0))
    d.update(1.0, -1.0, ns(0.10), apply_noise=False)
    assert d.yaw_rate == pytest.approx(-math.radians(20.0))


def test_the_lag_follows_the_rudder_as_a_first_order_response(prop):
    prop.yaw_time_constant = 0.5
    d = boat(prop, 6.0)
    target = asked_for(prop, 6.0)
    d.update(1.0, 1.0, ns(0.05), apply_noise=False)
    first = d.yaw_rate
    # One implicit step of dt: dt / (tau + dt) of the way (about 9 %).
    assert first == pytest.approx(target * 0.05 / 0.55, rel=0.1)
    assert 0.0 < first < 0.2 * target
    steps = int(round(5 * 0.5 / 0.05))
    for i in range(2, steps + 2):
        d.speed = 6.0    # hold the speed: the target depends on it
        d.update(1.0, 1.0, ns(i * 0.05), apply_noise=False)
    assert d.yaw_rate == pytest.approx(target, rel=0.02)


def test_one_long_step_lands_between_old_rate_and_target(prop):
    prop.yaw_time_constant = 0.5
    d = boat(prop, 6.0)
    d.update(1.0, 1.0, ns(10.0), apply_noise=False)
    # The gap is sub-stepped and the boat speeds up meanwhile, so the target
    # rises from the 6 m/s value to the one at the final speed; the rate
    # lands between them, never past the larger.
    assert asked_for(prop, 6.0) * 0.9 < d.yaw_rate
    assert d.yaw_rate <= asked_for(prop, d.speed) * (1.0 + 1e-9)


def test_no_time_passing_still_sets_the_rate_at_once(prop):
    prop.yaw_time_constant = 0.5
    d = dynamics.Dynamics(prop, name='boat')
    d.speed = 6.0
    d.rpm = prop.max_rpm
    d.rudder_angle = prop.max_rudder_angle    # the slew needs time too
    diagnostics = {}
    d._step(1.0, False, 1.0, None, False, diagnostics)
    assert d.yaw_rate == pytest.approx(asked_for(prop, 6.0))


@pytest.mark.parametrize('value', [-0.1, math.nan, math.inf])
def test_a_bad_time_constant_is_refused(node, prop, value):
    result = node.set_parameters([Parameter(
        'models.prop.yaw_time_constant', Parameter.Type.DOUBLE, value)])[0]
    assert not result.successful
    assert prop.yaw_time_constant == 0.0


def test_a_good_time_constant_is_applied_live(node, prop):
    result = node.set_parameters([Parameter(
        'models.prop.yaw_time_constant', Parameter.Type.DOUBLE, 0.7)])[0]
    assert result.successful
    assert prop.yaw_time_constant == 0.7


def heading_swings(m, seed, seconds=30.0, rate=30.0):
    """Return the heading change (deg) of a run at full throttle, rudder centred."""
    random.seed(seed)
    d = dynamics.Dynamics(m, name='boat')
    d.update(0.0, 0.0, ns(0.0), apply_noise=False)
    total, previous = 0.0, d.heading
    for i in range(1, int(seconds * rate)):
        d.update(1.0, 0.0, ns(i / rate), apply_noise=True)
        total += (d.heading - previous + math.pi) % (2.0 * math.pi) - math.pi
        previous = d.heading
    return math.degrees(total)


def test_yaw_noise_does_not_build_up_under_the_lag(prop):
    # The noise used to go on the lagged rate and decay only by dt / (tau + dt)
    # a step: a centred rudder wandered up to 190 deg in 30 s (demo, 2026-10-22).
    prop.max_turn_rate = 30.0
    prop.yaw_time_constant = 0.0
    instant = [abs(heading_swings(prop, seed)) for seed in range(10)]
    prop.yaw_time_constant = 0.5
    lagged = [abs(heading_swings(prop, seed)) for seed in range(10)]
    assert max(lagged) < 15.0
    assert max(lagged) <= max(instant) + 1e-9 or max(lagged) < 5.0
