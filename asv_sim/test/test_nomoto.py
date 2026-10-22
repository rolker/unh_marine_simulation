"""The prop drive's Nomoto yaw model in ``asv_sim.dynamics.Dynamics``.

With ``nomoto_length`` > 0 the prop drive's yaw rate is a first-order state,
``T * dr/dt + r = r_ss``: ``r_ss`` is the rudder law's rate
(``rudder_coefficient * rudder_speed * sin(rudder) / rudder_distance``, so a
steady turn is unchanged) and ``T = nomoto_length / max(|rudder_speed|,
nomoto_min_speed)``, capped at ``nomoto_max_time_constant`` when that is > 0.
It is integrated exactly per sub-step, so no step length makes it overshoot.
The yaw-rate noise reaches the published and integrated rate only, never the
state. ``nomoto_length`` defaults to 0: the rate is the rudder law's at once
and every existing model integrates exactly as before (pinned below).

Runs under plain pytest (``colcon test``); no launch_test runner needed.
"""

import math
import pathlib
import random

from asv_sim import collision
from asv_sim import dynamics
from asv_sim import model
import pytest
import rclpy
import rclpy.node
from rclpy.parameter import Parameter
from rclpy.time import Time
import yaml

CONFIG = pathlib.Path(__file__).resolve().parents[1] / 'config'

# The demo drive (config/demo.yaml at 5982827, before the Nomoto model): the
# pins below were recorded with it, sideslip included.
PROP = {
    'max_rpm': 3200.0, 'max_power': 800000.0, 'idle_rpm': 0.0,
    'clutch_engagement_rpm': 0.0, 'gearbox_ratio': 1.0,
    'propulsion_type': 'prop', 'prop_pitch': 53.333,
    'bucket_efficiency': 0.6, 'bucket_change_rate': 0.5,
    'max_rpm_change_rate': 6400.0, 'max_speed': 40.0, 'drag_exponent': 1.0,
    'mass': 2000.0, 'max_rudder_angle': 33.0, 'max_rudder_change_rate': 30.0,
    'rudder_coefficient': 0.25, 'rudder_distance': 2.0,
    'max_lateral_acceleration': 5.0, 'drift_drag_coefficient': 1.0,
    'heel_factor': 0.5, 'heel_sign': 1.0, 'heel_time_constant': 0.5,
    'max_heel': 25.0, 'trim_factor': 0.1, 'running_trim_deg': 3.0,
    'trim_time_constant': 0.5, 'max_trim': 20.0, 'length': 35.0, 'beam': 15.0,
    'draft': 0.4,
}
LENGTH = 10.0
A_MAX = PROP['max_lateral_acceleration']
DT = 1.0 / 30.0


def ns(seconds):
    return Time(nanoseconds=int(round(seconds * 1e9)))


@pytest.fixture
def node():
    rclpy.init()
    overrides = []
    # 'jet' and 'jet_lag' are the node defaults (a jet) apart from the lag.
    for name, extra in (('off', {}),
                        ('lag', {'nomoto_length': LENGTH}),
                        ('grip', {'nomoto_length': LENGTH,
                                  'max_lateral_acceleration': 0.0,
                                  'drift_drag_coefficient': 0.0}),
                        ('grip_off', {'max_lateral_acceleration': 0.0,
                                      'drift_drag_coefficient': 0.0})):
        for key, value in dict(PROP, **extra).items():
            overrides.append(Parameter('models.%s.%s' % (name, key), value=value))
    overrides.append(Parameter('models.jet_lag.nomoto_length', value=LENGTH))
    n = rclpy.node.Node('nomoto_test', parameter_overrides=overrides)
    try:
        yield n
    finally:
        n.destroy_node()
        rclpy.shutdown()


@pytest.fixture
def lag(node):
    return model.Model('lag', node)


@pytest.fixture
def grip(node):
    """Return the demo drive with the lag and without sideslip (a steady speed)."""
    return model.Model('grip', node)


def throttle_for(m, speed):
    wash = math.sqrt(speed * speed + m.drag_coefficient * speed / m.prop_coefficient)
    return wash * m.prop_pitch / m.max_rpm


def rudder_speed_at(m, speed):
    """Water speed over the rudder on a steady straight run at ``speed``."""
    wash = throttle_for(m, speed) * m.max_rpm / m.prop_pitch
    return max(math.sqrt(wash), speed)


def at_speed(m, speed, contact=None):
    """Return a boat running straight at ``speed`` with the throttle that holds it."""
    throttle = throttle_for(m, speed)
    d = dynamics.Dynamics(m, name='boat', contact=contact)
    d.update(throttle, 0.0, ns(0.0), apply_noise=False)
    d.rpm = throttle * m.max_rpm
    d.speed = speed
    return d, throttle


def drive(d, throttle, rudder, t0, seconds, step=DT, noise=False, watch=None):
    count = int(round(seconds / step))
    for i in range(1, count + 1):
        d.update(throttle, rudder, ns(t0 + i * step), apply_noise=noise)
        if watch is not None:
            watch(d)
    return t0 + count * step


def wrap(angle):
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def law(m, rudder_speed, rudder_angle_deg):
    """Return the rudder law's (steady) yaw rate."""
    return (m.rudder_coefficient * rudder_speed * math.sin(math.radians(rudder_angle_deg))
            / m.rudder_distance)


# -- off by default: exactly the historical model ---------------------------

def test_the_parameters_default_to_off(node):
    m = model.Model('jet', node)
    assert m.nomoto_length == 0.0
    assert m.nomoto_min_speed == 1.0
    assert m.nomoto_max_time_constant == 0.0


@pytest.mark.parametrize('config', sorted(
    p.name for p in CONFIG.glob('*.yaml') if p.name != 'demo.yaml'))
def test_only_the_demo_opts_in(config):
    assert 'nomoto' not in (CONFIG / config).read_text()


def test_the_demo_opts_in_with_a_time_constant_of_1_to_2_s_at_10_m_s():
    params = yaml.safe_load((CONFIG / 'demo.yaml').read_text())['asv_sim']['ros__parameters']
    length = params['models.demo.nomoto_length']
    floor = params['models.demo.nomoto_min_speed']
    cap = params['models.demo.nomoto_max_time_constant']
    assert length > 0.0 and floor > 0.0 and cap >= 0.0
    tau = length / max(10.0, floor)
    if cap > 0.0:
        tau = min(tau, cap)
    assert 1.0 <= tau <= 2.0


# Recorded before the Nomoto model existed (float.hex of latitude, longitude,
# heading, speed, sway, yaw_rate, heel, trim, cog, sog at 5, 10, 15, 20, 21 and
# 23.5 s), without noise and with noise from random.seed(20261023).
PINS = {
    False: [
        ('0x1.80e91a16d3f4ap-1', '-0x1.3beec6893b8a6p+0', '0x1.75f795042fce9p+1',
         '0x1.3bb154123ffb0p+3', '-0x1.aaf7fa3de8ba4p+3', '0x1.58ec581c3b72ep-1',
         '0x1.23348ea627b12p-3', '0x1.45c7ed9c3a8bfp-5', '0x1.fccc4b4373c8ap+0',
         '0x1.09805ff125731p+4'),
        ('0x1.80e893d218f29p-1', '-0x1.3bef2559972aap+0', '0x1.517a32f14fcfap+2',
         '0x1.3bead23cc0b2cp+3', '0x1.fbc1ff8ad4a11p-5', '-0x1.2bf66d6a72f49p-1',
         '-0x1.458e85df07aa8p-8', '-0x1.7d9a1bd4715c2p-7', '0x1.51e10fc77f111p+2',
         '0x1.3bec6a2d4ac20p+3'),
        ('0x1.80e87f3050074p-1', '-0x1.3bef791cc9808p+0', '0x1.e29e3ddf7df1ap+1',
         '-0x1.ec422d48f2d48p+0', '0x0.0p+0', '-0x1.3f7ed163954dfp-5',
         '-0x1.2ed10695941b4p-10', '0x1.93c0597623366p-6', '0x1.41fa228239141p-1',
         '0x1.ec422cf499487p+0'),
        ('0x1.80e90568e345fp-1', '-0x1.3bef59242a9cap+0', '0x1.982356878eea0p+1',
         '-0x1.e60fe9f4b7969p+2', '0x0.0p+0', '-0x1.4d38229bba8e6p-3',
         '0x1.dadd680dd861dp-5', '0x1.09ff1a33a18f9p-8', '0x1.80e8509e57660p-5',
         '0x1.e60fe9f860a95p+2'),
        ('0x1.80e92e9588d5bp-1', '-0x1.3bef5a68280ddp+0', '0x1.82b7545ee39adp+1',
         '-0x1.ffec42b518295p+2', '0x0.0p+0', '-0x1.5e870cc32fee7p-3',
         '0x1.0bb41fbd5d01cp-4', '0x1.3008bd4e61a34p-9', '0x1.8a6b84d2801a8p+2',
         '0x1.ffec42b863e82p+2'),
        ('0x1.80e994e4baec3p-1', '-0x1.3bef7417363f7p+0', '0x1.49826995e3c56p+1',
         '-0x1.12a1e0c9179f7p+3', '0x0.0p+0', '-0x1.7910f1e1e4538p-3',
         '0x1.3cc5aa80fe472p-4', '-0x1.543b5d97fb978p-12', '0x1.6dd10f6e30301p+2',
         '0x1.12a1e0bac9d6ap+3'),
    ],
    True: [
        ('0x1.80e932f1470acp-1', '-0x1.3beece41d8e9cp+0', '0x1.6b72a7f845cabp+1',
         '0x1.3f258dba2f035p+3', '-0x1.a96fb06492c6cp+3', '0x1.6006cc2eec3ddp-1',
         '0x1.238469f3cfb46p-3', '0x1.38511225a2088p-5', '0x1.e988f139c43b4p+0',
         '0x1.09eb2446f536ap+4'),
        ('0x1.80e89ce1dcf11p-1', '-0x1.3bef246405f85p+0', '0x1.4ae45dcbae1acp+2',
         '0x1.42d4c910ba188p+3', '0x0.0p+0', '-0x1.fe21da4406033p-2',
         '0x1.6335ed47f5400p-12', '-0x1.93ae263151f7bp-7', '0x1.4ae45dcf6760ap+2',
         '0x1.42d4c8fe61fa0p+3'),
        ('0x1.80e87b8046b0dp-1', '-0x1.3bef79875caebp+0', '0x1.dc5e2b4c908a6p+1',
         '-0x1.d344858c6354ap+0', '0x0.0p+0', '-0x1.693906455e751p-6',
         '-0x1.8aaa326a32628p-10', '0x1.8db6578afc1dep-6', '0x1.28f9d82da191ep-1',
         '0x1.d34485651d7d5p+0'),
        ('0x1.80e905db937a7p-1', '-0x1.3bef5f0e15af3p+0', '0x1.8e28f8083bf51p+1',
         '-0x1.ea9b3b9fefba7p+2', '0x0.0p+0', '-0x1.eb56309c94b60p-8',
         '0x1.092bd4574f72cp-4', '0x1.7e9e1326d56b7p-9', '0x1.902456a7d5e0dp+2',
         '0x1.ea9b3ba337f3bp+2'),
        ('0x1.80e92f3b1a87dp-1', '-0x1.3bef62cfdb09ep+0', '0x1.77786494ca2c7p+1',
         '-0x1.00a20b66faf34p+3', '0x0.0p+0', '-0x1.cdc4f69ecc878p-6',
         '0x1.dfbb650fab0a2p-6', '-0x1.d7bb1fd580dfep-10', '0x1.84cc0cee482c0p+2',
         '0x1.00a20b62493d2p+3'),
        ('0x1.80e98fd18db6ap-1', '-0x1.3bef85a11712dp+0', '0x1.374b17f35855ep+1',
         '-0x1.145e4d7cf6101p+3', '0x0.0p+0', '-0x1.ca8aa9a91f4e3p-4',
         '0x1.789a2102a4a4ep-5', '-0x1.44f07907bfa38p-8', '0x1.64b5669e58e01p+2',
         '0x1.145e4d6d3c895p+3'),
    ],
}
PIN_TIMES = (5.0, 10.0, 15.0, 20.0, 21.0, 23.5)
PIN_KEYS = ('latitude', 'longitude', 'heading', 'speed', 'sway', 'yaw_rate', 'heel', 'trim',
            'cog', 'sog')


def schedule(t):
    if t < 3.0:
        return 1.0, 0.0
    if t < 8.0:
        return 1.0, 1.0
    if t < 12.0:
        return 0.5, -1.0
    return -0.5, 0.3


@pytest.mark.parametrize('noise', [False, True])
def test_without_the_lag_the_trajectory_is_the_historical_one(node, noise):
    """The demo drive, bit for bit, sub-steps and the random stream included."""
    m = model.Model('off', node)
    random.seed(20261023)
    d = dynamics.Dynamics(m, name='pin')
    d.update(0.0, 0.0, ns(0.0), apply_noise=noise)
    got = []
    # 20 s at 20 Hz, then a 1 s and a 2.5 s gap (sub-stepped at max_step).
    for t in [round(0.05 * i, 2) for i in range(1, 401)] + [21.0, 23.5]:
        throttle, rudder = schedule(t)
        diagnostics = d.update(throttle, rudder, ns(t), apply_noise=noise)
        assert 'nomoto_time_constant' not in diagnostics
        if t in PIN_TIMES:
            got.append(tuple(float(getattr(d, k)) for k in PIN_KEYS))
    assert got == [tuple(float.fromhex(x) for x in pin) for pin in PINS[noise]]


def test_the_jet_drive_ignores_the_lag(node):
    runs = []
    models = {name: model.Model(name, node) for name in ('jet', 'jet_lag')}
    assert models['jet_lag'].nomoto_length == LENGTH
    for m in models.values():
        d = dynamics.Dynamics(m, name='j')
        d.update(0.0, 0.0, ns(0.0), apply_noise=False)
        for t in [round(0.05 * i, 2) for i in range(1, 401)]:
            throttle, rudder = schedule(t)
            d.update(throttle, rudder, ns(t), apply_noise=False)
        runs.append((d.latitude, d.longitude, d.heading, d.speed, d.yaw_rate))
    assert runs[0] == runs[1]


# -- the response -----------------------------------------------------------

def test_the_steady_turn_is_the_rudder_law(node, grip):
    off = model.Model('grip_off', node)
    runs = {}
    for label, m in (('off', off), ('lag', grip)):
        d, throttle = at_speed(m, 10.0)
        drive(d, throttle, 0.3, 0.0, 20.0)
        speed = d.speed
        diagnostics = d.update(throttle, 0.3, ns(20.0 + DT), apply_noise=False)
        runs[label] = (d.yaw_rate, speed, d.rudder_angle, diagnostics)
    rate, speed, angle, diagnostics = runs['lag']
    # The water over the rudder is the surge here (the wash's root is 4.9 m/s).
    assert math.sqrt(diagnostics['propwash_speed']) < speed
    assert diagnostics['yaw_rate_steady'] == pytest.approx(law(grip, speed, angle), rel=1e-12)
    assert rate == pytest.approx(diagnostics['yaw_rate_steady'], rel=1e-5)
    assert rate == pytest.approx(runs['off'][0], rel=1e-5)
    # Without sideslip the yaw never reaches the surge.
    assert speed == runs['off'][1]


def response_time(m, speed, rudder=0.05):
    """Time to 63 % of the new rate after a rudder step (no slew), and its T."""
    d, throttle = at_speed(m, speed)
    d.rudder_angle = rudder * m.max_rudder_angle
    samples = []
    drive(d, throttle, rudder, 0.0, 40.0, step=0.01,
          watch=lambda d: samples.append(d.yaw_rate))
    final = samples[-1]
    for i, r in enumerate(samples):
        if r >= (1.0 - math.exp(-1.0)) * final:
            tau = d.update(throttle, rudder, ns(40.01),
                           apply_noise=False)['nomoto_time_constant']
            return (i + 1) * 0.01, tau
    raise AssertionError('never reached 63 %')


@pytest.mark.parametrize('speed', [3.0, 10.0, 20.0, 35.0])
def test_the_63_percent_time_is_the_time_constant(grip, speed):
    t63, tau = response_time(grip, speed)
    assert tau == pytest.approx(LENGTH / rudder_speed_at(grip, speed), rel=1e-3)
    assert t63 == pytest.approx(tau, abs=0.011)


def test_the_time_constant_scales_with_one_over_the_speed(grip):
    _, at_10 = response_time(grip, 10.0)
    _, at_20 = response_time(grip, 20.0)
    _, at_35 = response_time(grip, 35.0)
    assert at_10 / at_20 == pytest.approx(2.0, rel=1e-3)
    assert at_10 / at_35 == pytest.approx(3.5, rel=1e-3)


def nomoto_step(m, steady, rudder_speed, dt, start=0.0):
    d = dynamics.Dynamics(m, name='unit')
    d.nomoto_yaw_rate = start
    diagnostics = {}
    rate = d._nomoto(steady, rudder_speed, dt, diagnostics)
    return rate, diagnostics['nomoto_time_constant']


@pytest.mark.parametrize('rudder_speed, tau', [
    (20.0, LENGTH / 20.0), (-20.0, LENGTH / 20.0),     # astern: the same lag
    (0.5, LENGTH / 1.0), (0.0, LENGTH / 1.0)])         # the floor
def test_the_time_constant_and_its_floor(grip, rudder_speed, tau):
    rate, got = nomoto_step(grip, 1.0, rudder_speed, 0.1)
    assert got == pytest.approx(tau, rel=1e-12)
    assert rate == pytest.approx(1.0 - math.exp(-0.1 / tau), rel=1e-12)


def test_the_floor_and_the_cap_are_live(grip):
    grip.nomoto_min_speed = 4.0
    assert nomoto_step(grip, 1.0, 0.0, 0.1)[1] == pytest.approx(LENGTH / 4.0)
    grip.nomoto_max_time_constant = 2.0
    assert nomoto_step(grip, 1.0, 0.0, 0.1)[1] == 2.0
    assert nomoto_step(grip, 1.0, 20.0, 0.1)[1] == pytest.approx(LENGTH / 20.0)


def test_the_integration_is_exact_for_held_inputs(grip):
    d = dynamics.Dynamics(grip, name='unit')
    for _ in range(100):
        d._nomoto(0.4, 10.0, 0.01, {})
    assert d.nomoto_yaw_rate == pytest.approx(0.4 * (1.0 - math.exp(-1.0)), rel=1e-12)


def test_no_time_passing_changes_nothing(grip):
    rate, _ = nomoto_step(grip, 1.0, 10.0, None, start=0.25)
    assert rate == 0.25


# -- stable at any step length ----------------------------------------------

@pytest.mark.parametrize('dt', [0.5, 2.0, 10.0])
@pytest.mark.parametrize('start, steady', [(0.0, 1.0), (1.0, 0.0), (-0.5, 0.7), (0.7, -0.5)])
def test_a_long_step_moves_toward_the_steady_rate_and_never_past_it(grip, dt, start, steady):
    rate, _ = nomoto_step(grip, steady, 10.0, dt, start=start)
    assert min(start, steady) <= rate <= max(start, steady)
    assert rate != start


@pytest.mark.parametrize('gap', [0.5, 2.0, 10.0])
def test_one_long_boat_step_stays_between_rest_and_the_rudder_law(grip, gap):
    grip.max_step = 10.0                 # the gap in one integrator step
    d, throttle = at_speed(grip, 20.0)
    d.rudder_angle = grip.max_rudder_angle
    diagnostics = d.update(throttle, 1.0, ns(gap), apply_noise=False)
    assert 0.0 < d.yaw_rate < diagnostics['yaw_rate_steady']
    assert d.yaw_rate == pytest.approx(
        diagnostics['yaw_rate_steady'] * (1.0 - math.exp(-gap / (LENGTH / 20.0))),
        rel=1e-12)


@pytest.mark.parametrize('speed', [3.0, 10.0, 35.0])
def test_the_rate_never_overshoots_a_rudder_step(grip, speed):
    """Each step lands between the last rate and the rudder law's, never past it.

    The rudder law's rate itself falls in the turn (the rudder's drag slows
    the boat), so the rate rises and then follows it down.
    """
    d, throttle = at_speed(grip, speed)
    last = d.yaw_rate
    for i in range(1, int(20.0 / DT)):
        steady = d.update(throttle, 1.0, ns(i * DT), apply_noise=False)['yaw_rate_steady']
        assert min(last, steady) <= d.yaw_rate <= max(last, steady)
        last = d.yaw_rate
    assert d.yaw_rate == pytest.approx(steady, rel=1e-2)


# -- the noise does not accumulate ------------------------------------------

def heading_changes(m, speed, seeds=20, seconds=30.0):
    out = []
    for seed in range(seeds):
        random.seed(seed)
        d, throttle = at_speed(m, speed)
        h0 = d.heading
        drive(d, throttle, 0.0, 0.0, seconds, noise=True)
        assert d.nomoto_yaw_rate == 0.0      # the state never saw the noise
        out.append(math.degrees(wrap(d.heading - h0)))
    return out


@pytest.mark.parametrize('speed', [10.0, 35.0])
def test_a_centred_rudder_with_noise_holds_its_heading_as_without_the_lag(node, lag, speed):
    """Regression: noise fed into a lagged rate summed into a 190 deg wander in 30 s."""
    with_lag = heading_changes(lag, speed)
    without = heading_changes(model.Model('off', node), speed)
    assert max(abs(h) for h in with_lag) <= 12.0
    assert with_lag == pytest.approx(without, abs=1e-9)


def test_the_noise_reaches_the_published_rate(lag):
    random.seed(3)
    d, throttle = at_speed(lag, 10.0)
    rates = []
    drive(d, throttle, 0.0, 0.0, 2.0, noise=True, watch=lambda d: rates.append(d.yaw_rate))
    assert max(abs(r) for r in rates) > 0.05
    assert d.nomoto_yaw_rate == 0.0


# -- with the sideslip -------------------------------------------------------

def test_a_hard_turn_with_the_lag_and_the_skid_stays_bounded(node, lag):
    """From 35 m/s: full rudder, full opposite rudder at full throttle, straight."""
    peaks = {}
    for label, m in (('lag', lag), ('off', model.Model('off', node))):
        random.seed(11)
        d, throttle = at_speed(m, 35.0)
        state = {'drift': 0.0}

        def watch(d):
            for value in (d.speed, d.sway, d.yaw_rate, d.nomoto_yaw_rate, d.heading,
                          d.latitude, d.longitude, d.drift, d.lateral_acceleration):
                assert math.isfinite(value)
            assert abs(d.drift) <= math.pi / 2.0
            assert abs(d.lateral_acceleration) <= A_MAX * (1.0 + 1e-9)
            assert math.hypot(d.speed, d.sway) <= m.max_speed
            state['drift'] = max(state['drift'], abs(d.drift))

        t = drive(d, throttle, 1.0, 0.0, 8.0, noise=True, watch=watch)
        t = drive(d, 1.0, -1.0, t, 8.0, noise=True, watch=watch)
        drive(d, throttle, 0.0, t, 8.0, noise=True, watch=watch)
        assert abs(d.drift) < math.radians(1.0)         # the hull grips again
        peaks[label] = state['drift']
    # The lagged bow rate trails the rudder law's as the skid takes the surge
    # (and with it the water over the rudder) away, so the bow swings on a
    # little longer: the peak drift is larger (73 deg against 60 recorded),
    # but bounded, and the hull grips again.
    assert peaks['off'] < peaks['lag'] < math.radians(80.0)


def test_random_steps_and_commands_stay_bounded(lag):
    rng = random.Random(7)
    d, _ = at_speed(lag, 20.0)
    t = 0.0
    for _ in range(2000):
        t += rng.choice([0.001, 0.03, 0.1, 0.7, 3.0])
        d.update(rng.uniform(-1, 1), rng.uniform(-1, 1), ns(t), apply_noise=True)
        v = math.hypot(d.speed, d.sway)
        assert math.isfinite(v) and v < 2.0 * lag.max_speed
        assert math.isfinite(d.nomoto_yaw_rate)
        assert abs(d.drift) <= math.pi / 2.0 + 1e-12


# -- nothing keeps a stale rate ---------------------------------------------

def turning(m):
    d, throttle = at_speed(m, 10.0)
    drive(d, throttle, 1.0, 0.0, 1.5)
    assert d.nomoto_yaw_rate > 0.1
    return d


def test_set_and_reset_clear_the_state(lag):
    for clear in (lambda d: d.reset(), lambda d: d.set(43.07, -70.71, 90.0)):
        d = turning(lag)
        clear(d)
        assert d.nomoto_yaw_rate == 0.0 and d.yaw_rate == 0.0


@pytest.mark.parametrize('name', ['yaw_rate', 'nomoto_yaw_rate', 'speed'])
def test_an_excursion_recovery_clears_the_state(lag, name):
    d = turning(lag)
    setattr(d, name, math.nan)
    d.update(0.0, 1.0, ns(5.0), apply_noise=False)
    assert d.nomoto_yaw_rate == 0.0 and d.yaw_rate == 0.0
    d.update(0.0, 1.0, ns(5.0 + DT), apply_noise=False)
    assert math.isfinite(d.nomoto_yaw_rate) and d.nomoto_yaw_rate >= 0.0


def test_switching_the_lag_on_live_starts_from_the_current_rate(node):
    m = model.Model('grip_off', node)
    d, throttle = at_speed(m, 10.0)
    t = drive(d, throttle, 1.0, 0.0, 3.0)
    before = d.yaw_rate
    m.nomoto_length = LENGTH
    drive(d, throttle, 1.0, t, DT)
    assert d.yaw_rate == pytest.approx(before, rel=0.01)


def test_switching_the_lag_off_live_is_the_rudder_law_at_once(lag):
    d = turning(lag)
    lag.nomoto_length = 0.0
    speed = d.speed
    diagnostics = d.update(1.0, 1.0, ns(1.5 + DT), apply_noise=False)
    assert 'nomoto_time_constant' not in diagnostics
    rudder_speed = max(math.sqrt(diagnostics['propwash_speed']), speed)
    assert d.yaw_rate == pytest.approx(law(lag, rudder_speed, d.rudder_angle), rel=1e-12)
    assert d.nomoto_yaw_rate == d.yaw_rate


class Wall:
    """A contact source: a wall to the east of x = 0 (normal pointing west)."""

    uses_tide = False

    def __init__(self, kind):
        self.kind = kind

    def correct(self, step, lat, lon):
        lat0, lon0 = step.prev
        east, north = collision.offset_en(lat0, lon0, lat, lon)
        if east <= 0.0:
            return lat, lon, []
        lat, lon = collision.move_en(lat, lon, -east, 0.0)
        return lat, lon, [collision.Contact(
            self.kind, 'wall', (-1.0, 0.0), (0.0, 0.0), math.nan)]


@pytest.mark.parametrize('kind, stop, heading, cleared', [
    (collision.KIND_TERRAIN, True, 60.0, True),      # the shore stops it dead
    (collision.KIND_TERRAIN, False, 30.0, False),    # sliding along: still turning
    (collision.KIND_OBJECT, False, 30.0, False)])
def test_a_contact_that_stops_the_boat_clears_the_state(grip, kind, stop, heading, cleared):
    contacts = collision.Collisions(boats=False, stop_on_terrain=stop)
    contacts.sources.append(Wall(kind))
    d = dynamics.Dynamics(grip, name='boat', contact=contacts)
    d.set(43.07, -70.71, heading)
    d.update(0.0, 0.0, ns(0.0), apply_noise=False)
    d.speed = 3.0
    d.nomoto_yaw_rate = 0.05
    d.update(0.0, 0.0, ns(DT), apply_noise=False)
    if cleared:
        assert d.speed == 0.0
        assert d.nomoto_yaw_rate == 0.0
    else:
        assert d.speed > 0.0
        assert d.nomoto_yaw_rate > 0.0


# -- parameters -------------------------------------------------------------

@pytest.mark.parametrize('key, value', [
    (k, v) for k in ('nomoto_length', 'nomoto_max_time_constant')
    for v in (-1.0, math.nan, math.inf)] + [
    ('nomoto_min_speed', v) for v in (0.0, -1.0, math.nan, math.inf)])
def test_a_bad_value_is_refused(node, lag, key, value):
    before = getattr(lag, key)
    result = node.set_parameters([Parameter('models.lag.' + key, value=value)])[0]
    assert not result.successful
    assert getattr(lag, key) == before


@pytest.mark.parametrize('key', ['nomoto_length', 'nomoto_min_speed',
                                 'nomoto_max_time_constant'])
def test_a_good_value_is_applied_live(node, lag, key):
    result = node.set_parameters([Parameter('models.lag.' + key, value=2.5)])[0]
    assert result.successful
    assert getattr(lag, key) == 2.5


def test_a_live_length_reaches_the_dynamics(node, lag):
    d, throttle = at_speed(lag, 10.0)
    diagnostics = d.update(throttle, 0.0, ns(DT), apply_noise=False)
    assert diagnostics['nomoto_time_constant'] == pytest.approx(LENGTH / 10.0)
    node.set_parameters([Parameter('models.lag.nomoto_length', value=20.0)])
    diagnostics = d.update(throttle, 0.0, ns(2.0 * DT), apply_noise=False)
    assert diagnostics['nomoto_time_constant'] == pytest.approx(2.0, rel=1e-3)
    node.set_parameters([Parameter('models.lag.nomoto_length', value=0.0)])
    diagnostics = d.update(throttle, 0.0, ns(3.0 * DT), apply_noise=False)
    assert 'nomoto_time_constant' not in diagnostics
