"""The ``drag_exponent`` model parameter of ``asv_sim.dynamics.Dynamics``.

Hull drag is ``drag_coefficient * |v|^n``, sign-preserving, with the
coefficient derived so thrust and drag balance at ``max_speed`` whatever
``n`` is. ``n = 3`` is the historical cubic law (the default; the pins in
``test_dynamics_stability.py`` hold unchanged). ``n = 1`` (linear) gives one
time constant, ``max_speed * mass / max_force``, to the launch from rest and
to the coast-down with the stick released, which is what an arcade boat that
must slow when a child lets go of the stick needs. These tests pin the two
analytic cases, the stability of a long step under either, and the validation.

Runs under plain pytest (``colcon test``); no launch_test runner needed.
"""

import math

from asv_sim import dynamics
from asv_sim import model
import pytest
import rclpy
import rclpy.node
from rclpy.parameter import Parameter
from rclpy.time import Time

MAX_SPEED = 10.0
MAX_FORCE = 7700.0
MASS = 2000.0
TAU = MAX_SPEED * MASS / MAX_FORCE      # the linear law's time constant


def ns(seconds):
    return Time(nanoseconds=int(round(seconds * 1e9)))


@pytest.fixture
def node():
    rclpy.init()
    n = rclpy.node.Node('drag_exponent_test')
    try:
        yield n
    finally:
        n.destroy_node()
        rclpy.shutdown()


@pytest.fixture
def jet(node):
    """Return a jet boat with instant rpm, so the thrust is a step: analytic cases."""
    m = model.Model('jet', node)
    m.idle_rpm = 0.0
    m.clutch_engagement_rpm = 0.0
    m.max_speed = MAX_SPEED
    m.max_power = MAX_FORCE * MAX_SPEED
    m.mass = MASS
    m.max_rpm_change_rate = 1e9
    m.propulsion_type = 'jet'
    m.update_coefficients()
    return m


def run(d, throttle, seconds, step=0.05, speed=None):
    """Drive straight at ``throttle`` for ``seconds``; return the speed."""
    d.update(0.0, 0.0, ns(0.0), apply_noise=False)
    if speed is not None:
        d.speed = speed
    count = int(round(seconds / step))
    for i in range(1, count + 1):
        d.update(throttle, 0.0, ns(i * step), apply_noise=False)
    return d.speed


# -- the default is the cubic law -------------------------------------------

def test_the_default_exponent_is_the_cubic_law(jet):
    assert jet.drag_exponent == 3.0
    assert jet.drag_coefficient == pytest.approx(MAX_FORCE / MAX_SPEED**3)


@pytest.mark.parametrize('exponent', [1.0, 1.5, 2.0, 3.0, 4.0])
def test_thrust_and_drag_balance_at_top_speed_for_every_exponent(jet, exponent):
    jet.drag_exponent = exponent
    jet.update_coefficients()
    assert jet.drag_coefficient * MAX_SPEED**exponent == pytest.approx(MAX_FORCE)
    assert run(dynamics.Dynamics(jet, name='b'), 1.0, 20 * TAU) == pytest.approx(
        MAX_SPEED, rel=0.01)


# -- n = 1: one time constant for launch and coast-down ---------------------

def test_linear_drag_launch_reaches_63_percent_at_one_time_constant(jet):
    jet.drag_exponent = 1.0
    jet.update_coefficients()
    speed = run(dynamics.Dynamics(jet, name='b'), 1.0, TAU)
    assert speed == pytest.approx(MAX_SPEED * (1.0 - math.exp(-1.0)), rel=0.03)


def test_linear_drag_coast_down_decays_with_the_same_time_constant(jet):
    jet.drag_exponent = 1.0
    jet.update_coefficients()
    for n in (1.0, 2.0):
        speed = run(dynamics.Dynamics(jet, name='b'), 0.0, n * TAU, speed=MAX_SPEED)
        assert speed == pytest.approx(MAX_SPEED * math.exp(-n), rel=0.03)


def test_linear_drag_coast_down_keeps_the_sign_astern(jet):
    jet.drag_exponent = 1.0
    jet.update_coefficients()
    speed = run(dynamics.Dynamics(jet, name='b'), 0.0, TAU, speed=-MAX_SPEED)
    assert speed == pytest.approx(-MAX_SPEED * math.exp(-1.0), rel=0.03)


@pytest.mark.parametrize('exponent', [1.0, 2.0])
def test_one_ten_second_step_of_drag_never_reverses_or_overshoots(jet, exponent):
    jet.drag_exponent = exponent
    jet.max_step = 10.0                       # one integrator step, no sub-stepping
    jet.update_coefficients()
    d = dynamics.Dynamics(jet, name='b')
    d.update(0.0, 0.0, ns(0.0), apply_noise=False)
    d.speed = MAX_SPEED
    d.update(0.0, 0.0, ns(10.0), apply_noise=False)
    assert 0.0 < d.speed < MAX_SPEED
    d.update(1.0, 0.0, ns(20.0), apply_noise=False)
    assert 0.0 < d.speed <= MAX_SPEED * 1.001  # under thrust: never past top speed


# -- n = 2: the quadratic law against its closed form -----------------------

def test_quadratic_drag_coast_down_matches_the_closed_form(jet):
    """With drag c v^2 alone, 1/v = 1/v0 + (c/m) t."""
    jet.drag_exponent = 2.0
    jet.update_coefficients()
    k = jet.drag_coefficient / MASS
    for t in (2.0, 10.0):
        speed = run(dynamics.Dynamics(jet, name='b'), 0.0, t, speed=MAX_SPEED)
        assert speed == pytest.approx(1.0 / (1.0 / MAX_SPEED + k * t), rel=0.02)


def test_quadratic_drag_reaches_top_speed(jet):
    jet.drag_exponent = 2.0
    jet.update_coefficients()
    assert run(dynamics.Dynamics(jet, name='b'), 1.0, 60.0) == pytest.approx(
        MAX_SPEED, rel=0.01)


# -- the solver --------------------------------------------------------------

@pytest.mark.parametrize('exponent', [1.0, 1.5, 2.0, 3.0, 4.0])
@pytest.mark.parametrize('rhs', [0.0, 3.0, -3.0, 1e6, -1e6])
def test_the_implicit_step_solves_its_equation(exponent, rhs):
    beta = 0.7
    v = dynamics.Dynamics._implicit_drag_speed(rhs, beta, exponent)
    assert math.isfinite(v)
    assert v + beta * abs(v)**exponent * math.copysign(1.0, v) == pytest.approx(
        rhs, rel=1e-9, abs=1e-12)


def test_the_solver_default_exponent_is_cubic():
    assert dynamics.Dynamics._implicit_drag_speed(5.0, 0.7) == pytest.approx(
        dynamics.Dynamics._implicit_drag_speed(5.0, 0.7, 3.0))


def test_an_overflowing_speed_falls_back_to_a_finite_one():
    for exponent in (1.0, 2.0, 3.0, 4.0):
        v = dynamics.Dynamics._implicit_drag_speed(1e300, 1e-3, exponent)
        assert math.isfinite(v) and 0.0 <= v <= 1e300


@pytest.mark.parametrize('exponent', [1.0, 2.0, 4.0])
def test_a_huge_speed_does_not_raise_under_any_exponent(jet, exponent):
    jet.drag_exponent = exponent
    jet.update_coefficients()
    d = dynamics.Dynamics(jet, name='b')
    d.update(1.0, 0.0, ns(0.0), apply_noise=False)
    d.speed = 1e200
    d.update(1.0, 0.0, ns(0.05), apply_noise=False)
    assert math.isfinite(d.speed)


# -- validation and live change ---------------------------------------------

@pytest.mark.parametrize('value', [0.5, 0.0, -1.0, math.nan, math.inf, 5.0])
def test_a_bad_exponent_is_refused(node, jet, value):
    result = node.set_parameters([Parameter(
        'models.jet.drag_exponent', Parameter.Type.DOUBLE, value)])[0]
    assert not result.successful
    assert 'drag_exponent' in result.reason
    assert jet.drag_exponent == 3.0


def test_a_good_exponent_is_applied_live_and_rebalances_the_drag(node, jet):
    result = node.set_parameters([Parameter(
        'models.jet.drag_exponent', Parameter.Type.DOUBLE, 1.0)])[0]
    assert result.successful
    assert jet.drag_exponent == 1.0
    assert jet.drag_coefficient == pytest.approx(MAX_FORCE / MAX_SPEED)
