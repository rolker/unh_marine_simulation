"""Heel in a turn, trim under throttle and the sea-state scale.

``Dynamics`` adds two driving-induced angles to the wave attitude: a heel of
``heel_sign * heel_factor * atan2(speed * yaw_rate, g)`` (the apparent-gravity
angle of the lateral acceleration, ``+1`` leaning into the turn) and a trim of
``trim_factor * atan2(a, g)`` plus ``running_trim_deg * (v / vmax)^2`` bow up,
each clamped and followed with a first-order lag. Pitch is positive bow DOWN
(REP-103, as the IMU publishes it), so bow-up trim is a negative pitch. The
factors default to 0, so every existing model's attitude is the waves alone.
``environment.waves.scale`` multiplies the wave amplitudes at evaluation.

Runs under plain pytest (``colcon test``); no launch_test runner needed.
"""

import math
import random

from asv_sim import dynamics
from asv_sim import model
from asv_sim.environment import Environment
import pytest
import rclpy
import rclpy.node
from rclpy.parameter import Parameter
from rclpy.time import Time

G = 9.80665


def ns(seconds):
    return Time(nanoseconds=int(round(seconds * 1e9)))


@pytest.fixture
def node():
    rclpy.init()
    n = rclpy.node.Node('attitude_test')
    try:
        yield n
    finally:
        n.destroy_node()
        rclpy.shutdown()


@pytest.fixture
def mdl(node):
    m = model.Model('demo', node)
    m.update_coefficients()
    return m


@pytest.fixture
def env(node):
    e = Environment(node)
    node.set_parameters([Parameter('environment.current.speed', value=0.0)])
    return e


def boat(m, env=None, speed=0.0, yaw_rate=0.0, accel=0.0):
    """Return a boat whose speed, yaw rate and acceleration are held as given.

    The integrator is stubbed out: these tests are about what the attitude
    does for a kinematic state, not how the state comes about.
    """
    d = dynamics.Dynamics(m, env=env, name='boat')
    d.update(0.0, 0.0, ns(0.0), apply_noise=False)
    d._step = lambda *args, **kwargs: None
    d.speed, d.yaw_rate, d.a = speed, yaw_rate, accel
    return d


def settle(d, m, seconds=30.0, step=0.05, speed=None, yaw_rate=None, accel=None):
    """Hold the given kinematic state fixed and run the attitude lag out."""
    count = int(round(seconds / step))
    for i in range(1, count + 1):
        d.update(0.0, 0.0, ns(i * step), apply_noise=False)
        # a stopped boat with no thrust would coast down: pin the state
        if speed is not None:
            d.speed = speed
        if yaw_rate is not None:
            d.yaw_rate = yaw_rate
        if accel is not None:
            d.a = accel
    return d


# -- heel -------------------------------------------------------------------

def test_no_heel_or_trim_by_default(mdl):
    assert (mdl.heel_factor, mdl.trim_factor, mdl.running_trim_deg) == (0.0, 0.0, 0.0)
    d = settle(boat(mdl, speed=10.0, yaw_rate=0.5, accel=5.0), mdl, speed=10.0,
               yaw_rate=0.5, accel=5.0)
    assert (d.heel, d.trim, d.roll, d.pitch) == (0.0, 0.0, 0.0, 0.0)


def test_heel_is_the_apparent_gravity_angle_times_the_factor(mdl):
    mdl.heel_factor, mdl.heel_sign, mdl.heel_time_constant = 0.5, 1.0, 0.0
    d = boat(mdl, speed=10.0, yaw_rate=math.radians(30.0))
    d.update(0.0, 0.0, ns(0.05), apply_noise=False)
    expected = 0.5 * math.atan2(10.0 * math.radians(30.0), G)
    assert d.heel == pytest.approx(expected)
    assert math.degrees(expected) == pytest.approx(14.0, abs=0.1)
    assert d.roll == pytest.approx(expected)      # no environment: roll is the heel


def test_heel_sign_leans_into_or_out_of_the_turn(mdl):
    mdl.heel_factor, mdl.heel_time_constant = 1.0, 0.0
    # a turn to starboard (positive yaw rate), starboard down is positive roll
    mdl.heel_sign = 1.0
    d = boat(mdl, speed=10.0, yaw_rate=0.3)
    d.update(0.0, 0.0, ns(0.05), apply_noise=False)
    assert d.heel > 0.0
    mdl.heel_sign = -1.0
    d.update(0.0, 0.0, ns(0.10), apply_noise=False)
    assert d.heel < 0.0
    # a turn to port heels the other way
    mdl.heel_sign = 1.0
    d.yaw_rate = -0.3
    d.update(0.0, 0.0, ns(0.15), apply_noise=False)
    assert d.heel < 0.0


def test_heel_is_clamped_to_max_heel(mdl):
    mdl.heel_factor, mdl.heel_time_constant, mdl.max_heel = 1.0, 0.0, 25.0
    d = boat(mdl, speed=100.0, yaw_rate=math.radians(30.0))
    d.update(0.0, 0.0, ns(0.05), apply_noise=False)
    assert math.degrees(d.heel) == pytest.approx(25.0)


def test_heel_follows_its_target_with_the_lag_and_never_overshoots(mdl):
    mdl.heel_factor, mdl.heel_time_constant = 0.5, 0.5
    target = 0.5 * math.atan2(10.0 * 0.5, G)
    d = boat(mdl, speed=10.0, yaw_rate=0.5)
    d.update(0.0, 0.0, ns(0.05), apply_noise=False)
    first = d.heel
    assert 0.0 < first < target
    # implicit step: one 0.05 s step covers dt / (tau + dt) of the way
    assert first == pytest.approx(target * 0.05 / 0.55)
    settle(d, mdl, seconds=5.0, speed=10.0, yaw_rate=0.5)
    assert d.heel == pytest.approx(target, rel=1e-3)
    # one very long step lands on the target, not past it
    d.update(0.0, 0.0, ns(100.0), apply_noise=False)
    d.speed, d.yaw_rate = 10.0, 0.5
    assert 0.0 < d.heel <= target * (1 + 1e-9)


# -- trim ---------------------------------------------------------------------

def test_trim_is_bow_up_under_acceleration_and_bow_down_when_braking(mdl):
    mdl.trim_factor, mdl.trim_time_constant = 0.1, 0.0
    d = boat(mdl, accel=10.0)
    d.update(0.0, 0.0, ns(0.05), apply_noise=False)
    d.a = 10.0
    # pitch is positive bow down, so bow-up trim is a negative pitch
    assert d.pitch == pytest.approx(-0.1 * math.atan2(10.0, G))
    assert math.degrees(-d.pitch) == pytest.approx(4.6, abs=0.1)
    d.a = -10.0
    d.update(0.0, 0.0, ns(0.10), apply_noise=False)
    assert d.pitch == pytest.approx(0.1 * math.atan2(10.0, G))


def test_running_trim_rises_with_the_speed_squared(mdl):
    mdl.running_trim_deg, mdl.trim_time_constant, mdl.max_speed = 4.0, 0.0, 10.0
    d = boat(mdl, speed=5.0)
    d.update(0.0, 0.0, ns(0.05), apply_noise=False)
    assert math.degrees(-d.pitch) == pytest.approx(1.0)      # (5/10)^2 * 4
    d.speed = 10.0
    d.update(0.0, 0.0, ns(0.10), apply_noise=False)
    assert math.degrees(-d.pitch) == pytest.approx(4.0)


def test_trim_is_clamped_to_max_trim(mdl):
    mdl.trim_factor, mdl.trim_time_constant, mdl.max_trim = 10.0, 0.0, 20.0
    d = boat(mdl, accel=50.0)
    d.update(0.0, 0.0, ns(0.05), apply_noise=False)
    assert math.degrees(-d.pitch) == pytest.approx(20.0)


def test_diagnostics_carry_heel_and_trim_in_degrees_bow_up_positive(mdl):
    mdl.heel_factor, mdl.trim_factor = 1.0, 1.0
    mdl.heel_time_constant = mdl.trim_time_constant = 0.0
    d = boat(mdl, speed=10.0, yaw_rate=0.2, accel=2.0)
    diag = d.update(0.0, 0.0, ns(0.05), apply_noise=False)
    assert diag['heel'] == pytest.approx(math.degrees(math.atan2(10.0 * 0.2, G)))
    assert diag['trim'] == pytest.approx(math.degrees(math.atan2(2.0, G)))


def test_set_pose_puts_the_boat_back_level(mdl):
    mdl.heel_factor = mdl.trim_factor = 1.0
    mdl.heel_time_constant = mdl.trim_time_constant = 0.0
    d = boat(mdl, speed=10.0, yaw_rate=0.5, accel=5.0)
    d.update(0.0, 0.0, ns(0.05), apply_noise=False)
    assert d.heel != 0.0 and d.trim != 0.0
    d.set(43.0, -70.7, 60.0)
    assert (d.heel, d.trim) == (0.0, 0.0)


# -- with the waves -----------------------------------------------------------

def test_heel_and_trim_add_to_the_wave_attitude(mdl, env):
    mdl.heel_factor, mdl.heel_time_constant = 1.0, 0.0
    d = boat(mdl, env, speed=10.0, yaw_rate=0.5)
    d.update(0.0, 0.0, ns(3.0), apply_noise=False)
    d.speed, d.yaw_rate = 10.0, 0.5
    waves = env.getWaves(ns(3.0))
    assert d.roll == pytest.approx(waves['roll'] + math.atan2(10.0 * 0.5, G))
    assert d.pitch == pytest.approx(waves['pitch'])


def test_zero_factors_leave_the_old_wave_attitude_byte_identical(mdl, env):
    random.seed(7)
    d = boat(mdl, env, speed=10.0, yaw_rate=0.5, accel=3.0)
    d.update(0.0, 0.0, ns(2.5), apply_noise=True)
    waves = env.getWaves(ns(2.5))
    assert d.roll == waves['roll'] and d.pitch == waves['pitch']


@pytest.mark.parametrize('scale', [0.0, 0.5, 2.0])
def test_waves_scale_multiplies_every_amplitude(node, env, scale):
    reference = env.getWaves(ns(4.2))
    (result,) = node.set_parameters([Parameter('environment.waves.scale', value=scale)])
    assert result.successful
    scaled = env.getWaves(ns(4.2))
    for axis in ('heave', 'roll', 'pitch'):
        assert scaled[axis] == pytest.approx(reference[axis] * scale)
    if scale == 0.0:
        assert scaled == {'heave': 0.0, 'roll': 0.0, 'pitch': 0.0}


def test_flat_calm_leaves_only_the_heel_and_trim(mdl, node, env):
    node.set_parameters([Parameter('environment.waves.scale', value=0.0)])
    mdl.heel_factor = mdl.trim_factor = 1.0
    mdl.heel_time_constant = mdl.trim_time_constant = 0.0
    d = boat(mdl, env, speed=10.0, yaw_rate=0.5, accel=2.0)
    d.update(0.0, 0.0, ns(1.0), apply_noise=False)
    d.speed, d.yaw_rate, d.a = 10.0, 0.5, 2.0
    assert d.roll == pytest.approx(math.atan2(10.0 * 0.5, G))
    assert d.pitch == pytest.approx(-math.atan2(2.0, G))


# -- validation ---------------------------------------------------------------

@pytest.mark.parametrize('name, value', [
    ('models.demo.heel_sign', 0.5), ('models.demo.heel_sign', 2.0),
    ('models.demo.heel_factor', -1.0), ('models.demo.heel_factor', math.nan),
    ('models.demo.max_heel', 95.0), ('models.demo.trim_time_constant', -0.1),
    ('models.demo.running_trim_deg', 50.0), ('models.demo.max_trim', math.inf),
])
def test_bad_attitude_parameters_are_refused(node, mdl, name, value):
    (result,) = node.set_parameters([Parameter(name, value=value)])
    assert not result.successful


@pytest.mark.parametrize('value', [-0.5, math.nan, math.inf])
def test_bad_waves_scale_is_refused(node, env, value):
    (result,) = node.set_parameters([Parameter('environment.waves.scale', value=value)])
    assert not result.successful
    assert env.wave_scale == 1.0


def test_attitude_parameters_apply_live(node, mdl):
    node.set_parameters([Parameter('models.demo.heel_factor', value=0.7),
                         Parameter('models.demo.heel_sign', value=-1.0),
                         Parameter('models.demo.running_trim_deg', value=-2.0)])
    assert (mdl.heel_factor, mdl.heel_sign, mdl.running_trim_deg) == (0.7, -1.0, -2.0)
