"""Sideslip of ``asv_sim.dynamics.Dynamics``: a hard turn skids and sheds speed.

With ``max_lateral_acceleration`` > 0 the water-relative velocity is the vector
(``speed``, ``sway``) in the boat's axes. The bow turns as the rudder asks; the
hull side force bends the path toward the bow by at most
``max_lateral_acceleration / |V|`` radians per second, and what it cannot take
back stays as drift, which costs ``drift_drag_coefficient * |sway|`` of
deceleration along the velocity. Position follows the whole vector, so ``cog``
and ``sog`` show the skid, and so does the body-axes velocity the platform
publishes. Both parameters default to 0: the velocity stays on the heading and
every existing model integrates exactly as before (pinned below).

Runs under plain pytest (``colcon test``); no launch_test runner needed.
"""

import math
import pathlib
import random
import types

from asv_sim import collision
from asv_sim import dynamics
from asv_sim import model
from asv_sim.sim_platform import enu_to_body
from asv_sim.sim_platform import Platform
import pytest
import rclpy
import rclpy.node
from rclpy.parameter import Parameter
from rclpy.time import Time
import yaml

CONFIG = pathlib.Path(__file__).resolve().parents[1] / 'config'

# The demo prop drive as it was before the sideslip (config/demo.yaml at
# 0cefe5e): the pins below were recorded with it.
PROP = {
    'max_rpm': 3200.0, 'max_power': 800000.0, 'idle_rpm': 0.0,
    'clutch_engagement_rpm': 0.0, 'gearbox_ratio': 1.0,
    'propulsion_type': 'prop', 'prop_pitch': 53.333,
    'bucket_efficiency': 0.6, 'bucket_change_rate': 0.5,
    'max_rpm_change_rate': 6400.0, 'max_speed': 40.0, 'drag_exponent': 1.0,
    'mass': 2000.0, 'max_rudder_angle': 33.0, 'max_rudder_change_rate': 30.0,
    'rudder_coefficient': 0.25, 'rudder_distance': 2.0, 'heel_factor': 0.5,
    'heel_sign': 1.0, 'heel_time_constant': 0.5, 'max_heel': 25.0,
    'trim_factor': 0.1, 'running_trim_deg': 3.0, 'trim_time_constant': 0.5,
    'max_trim': 20.0, 'length': 35.0, 'beam': 15.0, 'draft': 0.4,
}
A_MAX = 5.0
K_DRIFT = 1.0
DT = 1.0 / 30.0


def ns(seconds):
    return Time(nanoseconds=int(round(seconds * 1e9)))


@pytest.fixture
def node():
    rclpy.init()
    overrides = []
    # 'jet' is the node defaults (a jet), so it takes no overrides.
    for name, extra in (('pinned', {}),
                        ('skid', {'max_lateral_acceleration': A_MAX,
                                  'drift_drag_coefficient': K_DRIFT})):
        for key, value in dict(PROP, **extra).items():
            overrides.append(Parameter('models.%s.%s' % (name, key), value=value))
    n = rclpy.node.Node('sideslip_test', parameter_overrides=overrides)
    try:
        yield n
    finally:
        n.destroy_node()
        rclpy.shutdown()


@pytest.fixture
def skid(node):
    return model.Model('skid', node)


def at_speed(m, speed, throttle=None, contact=None, env=None):
    """Return a boat running straight at ``speed`` with the throttle that holds it."""
    if throttle is None:
        wash = math.sqrt(speed * speed + m.drag_coefficient * speed / m.prop_coefficient)
        throttle = wash * m.prop_pitch / m.max_rpm
    d = dynamics.Dynamics(m, env=env, name='boat', contact=contact)
    d.update(throttle, 0.0, ns(0.0), apply_noise=False)
    d.rpm = throttle * m.max_rpm
    d.speed = speed
    return d, throttle


def course(d):
    """Water-relative course of the boat (no current here): bow plus drift."""
    return d.heading + math.atan2(d.sway, d.speed)


def wrap(angle):
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def drive(d, throttle, rudder, t0, seconds, step=DT, watch=None):
    count = int(round(seconds / step))
    for i in range(1, count + 1):
        d.update(throttle, rudder, ns(t0 + i * step), apply_noise=False)
        if watch is not None:
            watch(d)
    return t0 + count * step


# -- off by default: exactly the historical model ---------------------------

def test_the_parameters_default_to_off(node):
    m = model.Model('jet', node)
    assert m.max_lateral_acceleration == 0.0
    assert m.drift_drag_coefficient == 0.0


@pytest.mark.parametrize('config', sorted(
    p.name for p in CONFIG.glob('*.yaml') if p.name != 'demo.yaml'))
def test_only_the_demo_opts_in(config):
    text = (CONFIG / config).read_text()
    assert 'max_lateral_acceleration' not in text
    assert 'drift_drag_coefficient' not in text


def test_the_demo_opts_in():
    params = yaml.safe_load((CONFIG / 'demo.yaml').read_text())['asv_sim']['ros__parameters']
    assert params['models.demo.max_lateral_acceleration'] > 0.0
    assert params['models.demo.drift_drag_coefficient'] > 0.0


# Recorded before the sideslip existed (float.hex of latitude, longitude,
# heading, speed, yaw_rate, heel, trim, cog, sog at 5, 10, 15, 20, 21, 23.5 s).
PINS = {
    'demo': [
        (
            '0x1.80e85c683db15p-1', '-0x1.3bef2acec91ccp+0', '0x1.29d23cfa29fccp+2',
            '0x1.1c7a6dd34c841p+5', '0x1.3579eac867890p+1', '0x1.b4c2df7251b31p-2',
            '-0x1.befa9617eeae9p-5', '0x1.29d23cf9ca479p+2', '0x1.1c7a6dd5a2e72p+5',
        ),
        (
            '0x1.80e99db2fed34p-1', '-0x1.3bef19a05e3fcp+0', '0x1.8bab1a3f0ebecp+2',
            '0x1.7331b3d8bc609p+4', '-0x1.657c11acc06cbp+0', '-0x1.2e75cab751e37p-2',
            '0x1.a8be877af9fffp-6', '0x1.8bab1a3f62705p+2', '0x1.7331b3d26f5e1p+4',
        ),
        (
            '0x1.80e92a40c261ap-1', '-0x1.3bef7cf34a465p+0', '0x1.974957e731dc3p+1',
            '0x1.d6419d63d9465p+0', '0x1.5f07fd7efa6a0p-5', '0x1.5343b646fae29p-7',
            '0x1.1e1cfa8c5d4eap-5', '0x1.974957e3c474dp+1', '0x1.d6419da9d3eaap+0',
        ),
        (
            '0x1.80e983e5d3d11p-1', '-0x1.3bef859959afbp+0', '0x1.68f2f6f8f9c72p+1',
            '-0x1.ae3bd8a721b2ep+2', '-0x1.26355310e4c92p-3', '0x1.60aa534cc020fp-5',
            '0x1.00dd98f9f3ac2p-7', '0x1.7d89561f5f6c3p+2', '0x1.ae3bd8aa9677cp+2',
        ),
        (
            '0x1.80e9a63c10eeap-1', '-0x1.3bef8fa17ddd2p+0', '0x1.559d50eaff998p+1',
            '-0x1.d763d65d0beb3p+2', '-0x1.41bd2b0cb1b2fp-3', '0x1.b645097eddafbp-5',
            '0x1.54c59325675c0p-8', '0x1.73de831ad440ap+2', '0x1.d763d65e304f7p+2',
        ),
        (
            '0x1.80e9f5e8cc559p-1', '-0x1.3befbcb9df6a1p+0', '0x1.1f6fcfde784f8p+1',
            '-0x1.09af385b20052p+3', '-0x1.6c5883b1c8404p-3', '0x1.23a928bff0f3cp-4',
            '0x1.1b9455c03f77cp-10', '0x1.58c7c294259f8p+2', '0x1.09af384c14961p+3',
        ),
    ],
    'jet': [
        (
            '0x1.80e869513bf4bp-1', '-0x1.3beff15f5d14fp+0', '0x1.a10e154748ff4p+0',
            '0x1.4c32173d99f45p+1', '0x1.bd852dcde446cp-2', '0x0.0p+0',
            '0x0.0p+0', '0x1.a10e15499f4c8p+0', '0x1.4c3217274af5dp+1',
        ),
        (
            '0x1.80e8362212054p-1', '-0x1.3befdde3d827fp+0', '0x1.90e044e193360p+1',
            '0x1.26159c122f6d6p+1', '-0x1.7d723678c3420p-3', '0x0.0p+0',
            '0x0.0p+0', '0x1.90e045221f4dfp+1', '0x1.26159c19a6150p+1',
        ),
        (
            '0x1.80e815191af87p-1', '-0x1.3befd543f8e22p+0', '0x1.492d9a49c2d42p+1',
            '-0x1.e73182bfc0b1bp-9', '-0x1.166aae4bc437fp-6', '0x0.0p+0',
            '0x0.0p+0', '0x1.6da6a17f9a1a6p+2', '0x1.e7313c9f8b977p-9',
        ),
        (
            '0x1.80e82851d290dp-1', '-0x1.3befdeb04e039p+0', '0x1.3e4c05f062f3bp+1',
            '-0x1.541ac8c2f8c65p+0', '-0x1.169065319fa75p-6', '0x0.0p+0',
            '0x0.0p+0', '0x1.6835dda1f26a0p+2', '0x1.541ac90c9d1c9p+0',
        ),
        (
            '0x1.80e82de3820c5p-1', '-0x1.3befe1a9a17cdp+0', '0x1.3c1ee525ffb3fp+1',
            '-0x1.597fa072894f2p+0', '-0x1.169065319fe62p-6', '0x0.0p+0',
            '0x0.0p+0', '0x1.671f4d32571f5p+2', '0x1.597fa0521565ep+0',
        ),
        (
            '0x1.80e83ba4ab2dcp-1', '-0x1.3befe97806217p+0', '0x1.36ae132c07949p+1',
            '-0x1.5c7f7f44e4aecp+0', '-0x1.169065319fe73p-6', '0x0.0p+0',
            '0x0.0p+0', '0x1.6466e43bdd87ap+2', '0x1.5c7f7f31185fap+0',
        ),
    ],
}
PIN_TIMES = (5.0, 10.0, 15.0, 20.0, 21.0, 23.5)
PIN_KEYS = ('latitude', 'longitude', 'heading', 'speed', 'yaw_rate', 'heel', 'trim',
            'cog', 'sog')


def schedule(t):
    if t < 3.0:
        return 1.0, 0.0
    if t < 8.0:
        return 1.0, 1.0
    if t < 12.0:
        return 0.5, -1.0
    return -0.5, 0.3


@pytest.mark.parametrize('name', ['pinned', 'jet'])
def test_without_sideslip_the_trajectory_is_the_historical_one(node, name):
    """A hard-turning prop (the demo drive) and the default jet, sub-steps included."""
    m = model.Model(name, node)
    pins = PINS['demo' if name == 'pinned' else 'jet']
    d = dynamics.Dynamics(m, name='pin')
    d.update(0.0, 0.0, ns(0.0), apply_noise=False)
    got = []
    # 20 s at 20 Hz, then a 1 s and a 2.5 s gap (sub-stepped at max_step).
    for t in [round(0.05 * i, 2) for i in range(1, 401)] + [21.0, 23.5]:
        throttle, rudder = schedule(t)
        d.update(throttle, rudder, ns(t), apply_noise=False)
        assert d.sway == 0.0 and d.drift == 0.0
        if t in PIN_TIMES:
            got.append(tuple(getattr(d, k) for k in PIN_KEYS))
    for row, pin in zip(got, pins):
        assert row == pytest.approx([float.fromhex(x) for x in pin], rel=1e-12, abs=1e-15)


def test_a_straight_run_with_sideslip_is_the_run_without(node, skid):
    plain = model.Model('pinned', node)
    runs = []
    for m in (plain, skid):
        d = dynamics.Dynamics(m, name='b')
        d.update(0.0, 0.0, ns(0.0), apply_noise=False)
        drive(d, 1.0, 0.0, 0.0, 10.0)
        drive(d, 0.0, 0.0, 10.0, 5.0)
        runs.append((d.latitude, d.longitude, d.heading, d.speed, d.sway, d.cog, d.sog))
    assert runs[0] == runs[1]


# -- the skid ---------------------------------------------------------------

def test_the_path_turns_no_faster_than_the_side_force_allows(skid):
    """Throttle off (no thrust along a drifting bow): course rate <= a_max / |V|."""
    d, _ = at_speed(skid, 35.0)
    state = {'course': course(d), 'speed': 35.0, 'skidding': 0}

    def watch(d):
        rate = wrap(course(d) - state['course']) / DT
        assert rate <= A_MAX / state['speed'] * (1.0 + 1e-9) + 1e-12
        assert abs(d.lateral_acceleration) <= A_MAX * (1.0 + 1e-9)
        if d.drift != 0.0:
            state['skidding'] += 1
        state['course'] = course(d)
        state['speed'] = math.hypot(d.speed, d.sway)

    drive(d, 0.0, 1.0, 0.0, 5.0, watch=watch)
    assert state['skidding'] > 30


def test_at_full_throttle_the_side_force_still_never_exceeds_the_limit(skid):
    d, _ = at_speed(skid, 35.0, throttle=1.0)
    peak = []
    drive(d, 1.0, 1.0, 0.0, 8.0, watch=lambda d: peak.append(abs(d.lateral_acceleration)))
    assert max(peak) <= A_MAX * (1.0 + 1e-9)
    assert max(peak) == pytest.approx(A_MAX, rel=1e-3)


def test_the_bow_outruns_the_path_early_in_a_hard_turn(skid):
    d, throttle = at_speed(skid, 35.0)
    h0, c0 = d.heading, course(d)
    drive(d, throttle, 1.0, 0.0, 1.5)
    assert wrap(d.heading - h0) > 3.0 * wrap(course(d) - c0) > 0.0


def test_drift_grows_in_a_hard_turn_and_decays_when_straight(skid):
    d, throttle = at_speed(skid, 35.0)
    t = drive(d, throttle, 1.0, 0.0, 2.0)
    # a turn to starboard: the boat slides to port of its bow
    assert d.sway < 0.0 and math.degrees(d.drift) < -30.0
    drifts = []
    t = drive(d, throttle, 0.0, t, 6.0, watch=lambda d: drifts.append(abs(d.drift)))
    assert all(b <= a + 1e-12 for a, b in zip(drifts, drifts[1:]))
    assert d.drift == 0.0 and d.sway == 0.0      # the hull grips again


def test_a_skid_sheds_speed(node, skid):
    plain = model.Model('pinned', node)
    end = {}
    for label, m in (('off', plain), ('skid', skid)):
        d, throttle = at_speed(m, 35.0)
        drive(d, throttle, 1.0, 0.0, 5.0)
        end[label] = math.hypot(d.speed, d.sway)
    assert end['off'] > 30.0
    assert end['skid'] < 0.5 * 35.0


def test_the_drift_drag_is_what_sheds_it(skid):
    after = {}
    for k in (K_DRIFT, 0.0):
        skid.drift_drag_coefficient = k
        d, throttle = at_speed(skid, 35.0)
        drive(d, throttle, 1.0, 0.0, 1.0)
        after[k] = math.hypot(d.speed, d.sway)
    assert after[K_DRIFT] < after[0.0] - 3.0


def test_a_gentle_turn_at_low_speed_does_not_skid(skid):
    d, throttle = at_speed(skid, 5.0)
    drifts = []
    drive(d, throttle, 0.3, 0.0, 5.0, watch=lambda d: drifts.append(d.drift))
    assert drifts == [0.0] * len(drifts)


def test_the_position_follows_the_velocity_and_cog_shows_the_skid(skid):
    d, throttle = at_speed(skid, 35.0)
    drive(d, throttle, 1.0, 0.0, 2.0)
    lat, lon = d.latitude, d.longitude
    d.update(throttle, 1.0, ns(2.0 + DT), apply_noise=False)
    assert d.sog == pytest.approx(math.hypot(d.speed, d.sway), rel=1e-6)
    assert wrap(d.cog - course(d)) == pytest.approx(0.0, abs=1e-6)
    assert abs(wrap(d.cog - d.heading)) > math.radians(20.0)
    assert (lat, lon) != (d.latitude, d.longitude)


def test_heel_follows_the_side_force_not_speed_times_yaw_rate(node, skid):
    plain = model.Model('pinned', node)
    heel = {}
    for label, m in (('off', plain), ('skid', skid)):
        d, throttle = at_speed(m, 35.0)
        drive(d, throttle, 1.0, 0.0, 5.0)
        heel[label] = d.heel
    # off: speed * yaw_rate, about 80 m/s^2, clamps the heel at max_heel
    assert heel['off'] == pytest.approx(math.radians(PROP['max_heel']), rel=1e-3)
    cap = PROP['heel_factor'] * math.atan2(A_MAX, dynamics.G)
    assert 0.0 < heel['skid'] <= cap * (1.0 + 1e-9)


def test_backing_and_turning_grips_on_the_stern(skid):
    d, _ = at_speed(skid, -3.0, throttle=0.0)
    drive(d, -1.0, 1.0, 0.0, 5.0)
    assert d.speed < 0.0 and abs(d.drift) <= math.pi / 2.0


# -- stable at any step length ----------------------------------------------

@pytest.mark.parametrize('gap', [0.5, 2.0, 10.0])
def test_one_long_step_stays_bounded(skid, gap):
    skid.max_step = 10.0                 # the gap in one integrator step
    d, throttle = at_speed(skid, 35.0)
    d.update(1.0, 1.0, ns(gap), apply_noise=False)
    d.update(1.0, 1.0, ns(2.0 * gap), apply_noise=False)
    v = math.hypot(d.speed, d.sway)
    assert math.isfinite(v) and v <= skid.max_speed * 1.001
    assert abs(d.drift) <= math.pi / 2.0
    assert abs(d.lateral_acceleration) <= A_MAX * (1.0 + 1e-9)


def test_the_skid_converges_with_the_step_length(skid):
    ends = []
    for step in (0.1, 0.01):
        d, throttle = at_speed(skid, 35.0)
        drive(d, throttle, 1.0, 0.0, 5.0, step=step)
        ends.append((math.hypot(d.speed, d.sway), d.drift))
    assert ends[0][0] == pytest.approx(ends[1][0], rel=0.1)
    assert ends[0][1] == pytest.approx(ends[1][1], abs=math.radians(5.0))


def test_random_steps_and_commands_stay_bounded(skid):
    rng = random.Random(7)
    d, _ = at_speed(skid, 20.0)
    t = 0.0
    for _ in range(2000):
        t += rng.choice([0.001, 0.03, 0.1, 0.7, 3.0])
        d.update(rng.uniform(-1, 1), rng.uniform(-1, 1), ns(t), apply_noise=True)
        v = math.hypot(d.speed, d.sway)
        assert math.isfinite(v) and v < 2.0 * skid.max_speed
        assert abs(d.drift) <= math.pi / 2.0 + 1e-12


# -- nothing reads a stale sway ---------------------------------------------

def skidding(m):
    d, throttle = at_speed(m, 35.0)
    drive(d, throttle, 1.0, 0.0, 1.5)
    assert d.sway != 0.0
    return d


def test_set_and_reset_clear_the_sway(skid):
    for clear in (lambda d: d.reset(), lambda d: d.set(43.07, -70.71, 90.0)):
        d = skidding(skid)
        clear(d)
        assert (d.sway, d.drift, d.lateral_acceleration) == (0.0, 0.0, 0.0)
        d.update(0.0, 0.0, ns(10.0), apply_noise=False)
        d.update(0.0, 0.0, ns(10.0 + DT), apply_noise=False)
        assert d.sway == 0.0 and d.sog == pytest.approx(0.0, abs=1e-6)


def test_an_excursion_recovery_clears_the_sway(skid):
    d = skidding(skid)
    d.sway = math.nan
    d.update(0.0, 0.0, ns(5.0), apply_noise=False)
    assert (d.sway, d.speed, d.drift, d.lateral_acceleration) == (0.0, 0.0, 0.0, 0.0)
    d.update(0.0, 0.0, ns(5.0 + DT), apply_noise=False)
    assert math.isfinite(d.latitude) and d.sway == 0.0


def test_switching_the_sideslip_off_live_drops_the_sway(skid):
    d = skidding(skid)
    skid.max_lateral_acceleration = 0.0
    d.update(0.0, 0.0, ns(1.5 + DT), apply_noise=False)
    assert d.sway == 0.0 and d.drift == 0.0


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


@pytest.mark.parametrize('kind, stop', [
    (collision.KIND_TERRAIN, True), (collision.KIND_TERRAIN, False),
    (collision.KIND_OBJECT, False)])
def test_a_contact_takes_the_sway_into_it_away(skid, kind, stop):
    """Heading north, sliding east (to starboard) into a wall to the east."""
    contacts = collision.Collisions(boats=False, stop_on_terrain=stop)
    contacts.sources.append(Wall(kind))
    skid.drift_drag_coefficient = 0.0
    skid.max_lateral_acceleration = 1e-6        # keep the slide going
    d = dynamics.Dynamics(skid, name='boat', contact=contacts)
    d.set(43.07, -70.71, 0.0)
    d.update(0.0, 0.0, ns(0.0), apply_noise=False)
    d.speed, d.sway = 2.0, 6.0
    d.update(0.0, 0.0, ns(DT), apply_noise=False)
    assert d.sway == 0.0
    if stop:
        assert d.speed == 0.0
    else:
        assert d.speed > 0.0           # sliding along the wall is kept


def test_a_contact_keeps_the_sway_away_from_it(skid):
    contacts = collision.Collisions(boats=False, stop_on_terrain=False)
    contacts.sources.append(Wall(collision.KIND_OBJECT))
    skid.drift_drag_coefficient = 0.0
    skid.max_lateral_acceleration = 1e-6
    d = dynamics.Dynamics(skid, name='boat', contact=contacts)
    d.set(43.07, -70.71, 90.0)     # heading east, into the wall; sway to the south
    d.update(0.0, 0.0, ns(0.0), apply_noise=False)
    d.speed, d.sway = 3.0, 2.0
    d.update(0.0, 0.0, ns(DT), apply_noise=False)
    assert d.speed == pytest.approx(0.0, abs=1e-9)
    assert d.sway > 1.9


def test_another_boats_skid_is_its_velocity_in_a_contact(skid):
    contacts = collision.Collisions(boats=True)
    mine = dynamics.Dynamics(skid, name='mine', contact=contacts)
    theirs = dynamics.Dynamics(skid, name='theirs', contact=contacts)
    for d in (mine, theirs):
        contacts.register(d)
        d.set(43.07, -70.71, 0.0)          # on top of each other, heading north
    theirs.speed, theirs.sway = 0.0, 4.0     # sliding east (to its starboard)
    step = collision._Step(mine, (mine.latitude, mine.longitude), 0.0, 0.0, 0.0)
    _, _, found = contacts.sources[0].correct(step, mine.latitude, mine.longitude)
    assert len(found) == 1
    assert found[0].other_velocity == pytest.approx((4.0, 0.0), abs=1e-12)


# -- the published body velocity shows the sway -----------------------------

class Recorder:

    def __init__(self):
        self.messages = []

    def publish(self, msg):
        self.messages.append(msg)


def test_the_body_velocity_shows_a_skid_as_sway(skid):
    d = skidding(skid)
    d.update(1.0, 1.0, ns(1.5 + DT), apply_noise=False)
    nav = types.SimpleNamespace(
        dynamics=d, mru_frame='boat/motion_sensor', gps_horizontal_noise=0.0,
        gps_vertical_noise=0.0, imu_orientation_noise=0.0, imu_angular_rate_noise=0.0,
        velocity_speed_noise=0.0, velocity_course_noise=0.0,
        position_publisher=Recorder(), orientation_publisher=Recorder(),
        velocity_publisher=Recorder())
    Platform.updateNav(nav)
    linear = nav.velocity_publisher.messages[-1].twist.twist.linear
    # REP 103: x forward, y LEFT; the sim's sway is positive to starboard.
    # (to the heel and trim: the velocity is turned into the IMU's attitude)
    assert linear.x == pytest.approx(d.speed, rel=0.02)
    assert linear.y == pytest.approx(-d.sway, rel=0.05)
    assert linear.y > 5.0          # a starboard turn slides the boat to port


def test_enu_to_body_of_the_skid_matches_surge_and_sway(skid):
    d = skidding(skid)
    yaw = math.radians(90.0) - d.heading
    course_angle = math.radians(90.0) - d.cog
    x, y, _ = enu_to_body(math.cos(course_angle) * d.sog, math.sin(course_angle) * d.sog,
                          0.0, yaw, d.pitch, d.roll)
    assert x == pytest.approx(d.speed, rel=0.02)
    assert -y == pytest.approx(d.sway, rel=0.05)


# -- parameters -------------------------------------------------------------

@pytest.mark.parametrize('key', ['max_lateral_acceleration', 'drift_drag_coefficient'])
@pytest.mark.parametrize('value', [-1.0, math.nan, math.inf])
def test_a_bad_value_is_refused(node, skid, key, value):
    before = getattr(skid, key)
    result = node.set_parameters([Parameter('models.skid.' + key, value=value)])[0]
    assert not result.successful
    assert getattr(skid, key) == before


@pytest.mark.parametrize('key', ['max_lateral_acceleration', 'drift_drag_coefficient'])
def test_a_good_value_is_applied_live(node, skid, key):
    result = node.set_parameters([Parameter('models.skid.' + key, value=2.5)])[0]
    assert result.successful
    assert getattr(skid, key) == 2.5
    result = node.set_parameters([Parameter('models.skid.' + key, value=0.0)])[0]
    assert result.successful and getattr(skid, key) == 0.0
