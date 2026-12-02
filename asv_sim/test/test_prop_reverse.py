"""Thrust sign of the prop drive in ``asv_sim.dynamics.Dynamics``.

The prop thrust is coefficient * (wash^2 - speed^2), from the NASA propeller
page, which assumes the wash and the boat move the same way. Reverse flipped
the sign of the wash and the square threw it away again, so a reversed prop
pushed the boat forward. No configured model reversed a prop (drix is the only
prop model and is driven by the autonomy stack), so it went unseen. The squares
are now signed (x * |x|); these tests pin every sign case, and the jet branch's
reverse, so both drives stay honest.

Runs under plain pytest (``colcon test``); no launch_test runner needed.
"""

from asv_sim import dynamics
from asv_sim import model
import pytest
import rclpy
import rclpy.node
from rclpy.time import Time

TOP_SPEED = 10.0
WASH_AT_FULL_RPM = 15.0


def ns(seconds):
    return Time(nanoseconds=int(round(seconds * 1e9)))


@pytest.fixture
def node():
    rclpy.init()
    n = rclpy.node.Node('prop_reverse_test')
    try:
        yield n
    finally:
        n.destroy_node()
        rclpy.shutdown()


@pytest.fixture
def jet(node):
    m = model.Model('jet', node)
    _arcade(m)
    m.propulsion_type = 'jet'
    m.update_coefficients()
    return m


@pytest.fixture
def prop(node):
    m = model.Model('prop', node)
    _arcade(m)
    m.propulsion_type = 'prop'
    m.prop_pitch = m.max_rpm * m.gearbox_ratio / WASH_AT_FULL_RPM
    m.update_coefficients()
    return m


def _arcade(m):
    """Give the model the demo drive: no idle or clutch, instant slews."""
    m.idle_rpm = 0.0
    m.clutch_engagement_rpm = 0.0
    m.max_speed = TOP_SPEED
    m.max_power = 7700.0 * TOP_SPEED
    m.max_rpm_change_rate = 1e9
    m.max_rudder_change_rate = 1e9
    m.bucket_efficiency = 0.2


def run(d, throttle, seconds, step=0.05, speed=None):
    """Drive straight at ``throttle`` for ``seconds``; return the speed."""
    d.update(0.0, 0.0, ns(0.0), apply_noise=False)
    if speed is not None:
        d.speed = speed
    count = int(round(seconds / step))
    for i in range(1, count + 1):
        d.update(throttle, 0.0, ns(i * step), apply_noise=False)
    return d.speed


def thrust_at(mdl, throttle, speed):
    """Return the thrust the model gives at one instant (no time passes)."""
    d = dynamics.Dynamics(mdl, name='boat')
    d.speed = speed
    d.rpm = mdl.max_rpm * abs(throttle)
    d.update(0.0, 0.0, ns(0.0), apply_noise=False)
    d.speed = speed
    d.rpm = mdl.max_rpm * abs(throttle)
    diagnostics = {}
    d._step(abs(throttle), throttle < 0, 0.0, None, False, diagnostics)
    return diagnostics['thrust']


# -- the prop thrust keeps its sign ------------------------------------------

def test_forward_wash_on_a_forward_boat_is_the_original_formula(prop):
    c = prop.prop_coefficient
    assert thrust_at(prop, 1.0, 4.0) == pytest.approx(
        c * (WASH_AT_FULL_RPM**2 - 4.0**2))


def test_a_stopped_prop_brakes_a_moving_boat(prop):
    c = prop.prop_coefficient
    assert thrust_at(prop, 0.0, 6.0) == pytest.approx(-c * 36.0)
    assert thrust_at(prop, 0.0, -6.0) == pytest.approx(c * 36.0)


def test_a_reversed_prop_on_a_forward_boat_brakes_harder_than_coasting(prop):
    coasting = thrust_at(prop, 0.0, 6.0)
    reversed_ = thrust_at(prop, -1.0, 6.0)
    assert coasting < 0.0
    assert reversed_ < coasting


def test_reverse_thrust_at_rest_is_the_bucket_fraction_of_forward(prop):
    forward = thrust_at(prop, 1.0, 0.0)
    assert forward > 0.0
    assert thrust_at(prop, -1.0, 0.0) == pytest.approx(
        -prop.bucket_efficiency * forward)


# -- and the boat does what a driver expects --------------------------------

def test_full_throttle_reaches_the_top_speed(prop):
    d = dynamics.Dynamics(prop, name='boat')
    assert run(d, 1.0, 30.0) == pytest.approx(TOP_SPEED, rel=0.01)


def test_a_released_stick_stops_the_arcade_boat_within_a_minute(prop):
    d = dynamics.Dynamics(prop, name='boat')
    assert run(d, 0.0, 60.0, speed=TOP_SPEED) < 0.5


def test_engine_braking_beats_drag_alone(prop, jet):
    """The same hull and drag: the stopped prop slows it, the jet only coasts."""
    jet.clutch_engagement_rpm = 1e12  # no thrust at all, drag only
    with_prop = run(dynamics.Dynamics(prop, name='p'), 0.0, 5.0, speed=TOP_SPEED)
    drag_only = run(dynamics.Dynamics(jet, name='j'), 0.0, 5.0, speed=TOP_SPEED)
    assert 0.0 < with_prop < drag_only


def test_full_reverse_from_speed_stops_and_then_backs_up(prop):
    d = dynamics.Dynamics(prop, name='boat')
    after_two = run(d, -1.0, 2.0, speed=TOP_SPEED)
    assert after_two < run(dynamics.Dynamics(prop, name='c'), 0.0, 2.0,
                           speed=TOP_SPEED)
    assert run(dynamics.Dynamics(prop, name='r'), -1.0, 30.0,
               speed=TOP_SPEED) < 0.0


def test_reverse_from_rest_settles_slower_than_forward(prop):
    astern = run(dynamics.Dynamics(prop, name='boat'), -1.0, 60.0)
    assert astern < 0.0
    assert abs(astern) < 0.7 * TOP_SPEED


def test_coasting_astern_is_slowed_not_pushed(prop):
    d = dynamics.Dynamics(prop, name='boat')
    speed = run(d, 0.0, 10.0, speed=-4.0)
    assert -4.0 < speed < 0.0


# -- the jet branch already reversed; keep it that way ----------------------

def test_jet_reverse_backs_up_and_brakes(jet):
    assert run(dynamics.Dynamics(jet, name='j'), -1.0, 30.0) < 0.0
    assert thrust_at(jet, -1.0, 0.0) == pytest.approx(
        -jet.bucket_efficiency * thrust_at(jet, 1.0, 0.0))
