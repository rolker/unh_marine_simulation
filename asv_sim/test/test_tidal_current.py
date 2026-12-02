"""The spatially varying tidal current of ``asv_sim.environment`` (git-bug 4f8744a).

A few stations on the channel axis, each a flood direction and a peak speed;
speed and direction interpolated separately by inverse distance squared;
driven by the normalised derivative of the harmonic tide; attenuated by
depth; added to the steady current. Off by default, so the steady-only path
is byte for byte what it was.

Runs under plain pytest (``colcon test``); no launch_test runner needed.
"""

import math
import random

from asv_sim.environment import Environment
import pytest
import rclpy
import rclpy.node
from rclpy.parameter import Parameter
import rclpy.time

PREFIX = 'environment.current.tidal.'
M2_HOURS = 360.0 / 28.984          # one M2 cycle at speed factor 1


@pytest.fixture
def node():
    rclpy.init()
    n = rclpy.node.Node('test_tidal_current')
    try:
        yield n
    finally:
        n.destroy_node()
        rclpy.shutdown()


@pytest.fixture
def env(node):
    e = Environment(node)
    node.set_parameters([Parameter('environment.current.speed', value=0.0)])
    return e


def hours(h):
    return rclpy.time.Time(nanoseconds=int(round(h * 3.6e12)))


def set_params(node, **values):
    """Set tidal parameters (keys without the prefix) as one atomic set."""
    result = node.set_parameters_atomically(
        [Parameter(PREFIX + k.replace('__', '.'), value=v) for k, v in values.items()])
    return [result]


def ok(results):
    return all(r.successful for r in results)


def stations(node, lats, lons, dirs, speeds, **more):
    r = set_params(node, stations__latitudes=lats, stations__longitudes=lons,
                   stations__flood_directions=dirs, stations__peak_speeds=speeds,
                   enabled=True, **more)
    assert ok(r), [x.reason for x in r]


# -- the time signal ----------------------------------------------------------

def test_signal_is_zero_at_the_extrema_and_full_at_mid_tide(env, node):
    # M2 only, so the extrema and the mid-tides are exact.
    node.set_parameters([
        Parameter('environment.tide.constituents.amplitudes', value=[1.0]),
        Parameter('environment.tide.constituents.speeds', value=[28.984]),
        Parameter('environment.tide.constituents.phases', value=[0.0])])
    assert env.tideSignal(hours(0.0)) == pytest.approx(0.0, abs=1e-9)      # high water
    assert env.tideSignal(hours(M2_HOURS / 2)) == pytest.approx(0.0, abs=1e-9)
    assert env.tideSignal(hours(M2_HOURS / 4)) == pytest.approx(-1.0)      # falling
    assert env.tideSignal(hours(3 * M2_HOURS / 4)) == pytest.approx(1.0)   # rising


def test_signal_sign_follows_the_tide_with_the_default_constituents(env):
    for h in (0.3, 2.7, 5.1, 9.9, 17.0):
        before, after = env.getTide(hours(h - 0.01)), env.getTide(hours(h + 0.01))
        s = env.tideSignal(hours(h))
        assert abs(s) <= 1.0
        if after - before > 1e-4:
            assert s > 0.0
        elif after - before < -1e-4:
            assert s < 0.0


def test_speed_factor_compresses_the_signal_but_keeps_its_peak(env, node):
    node.set_parameters([
        Parameter('environment.tide.constituents.amplitudes', value=[1.0]),
        Parameter('environment.tide.constituents.speeds', value=[28.984]),
        Parameter('environment.tide.constituents.phases', value=[0.0])])
    slow = [env.tideSignal(hours(h)) for h in (M2_HOURS / 4, 3 * M2_HOURS / 4)]
    node.set_parameters([Parameter('environment.tide.speed_factor', value=100.0)])
    fast = [env.tideSignal(hours(h / 100.0)) for h in (M2_HOURS / 4, 3 * M2_HOURS / 4)]
    assert fast == pytest.approx(slow)
    node.set_parameters([Parameter('environment.tide.speed_factor', value=0.0)])
    assert env.tideSignal(hours(1.0)) == 0.0


# -- the stations -------------------------------------------------------------

LAT, LON = 43.07, -70.70
EAST_1KM = 1000.0 / (111320.0 * math.cos(math.radians(LAT)))   # degrees of longitude per km


def test_on_a_station_the_blend_is_that_station(env, node):
    stations(node, [LAT, LAT], [LON, LON + 2 * EAST_1KM], [10.0, 200.0], [1.0, 3.0])
    speed, direction, taper = env.stationBlend(LAT, LON)
    assert speed == pytest.approx(1.0, abs=1e-3)
    assert direction == pytest.approx(10.0, abs=0.1)
    assert taper == 1.0


def test_midway_keeps_the_mean_speed_even_at_right_angles(env, node):
    stations(node, [LAT, LAT], [LON, LON + 2 * EAST_1KM], [0.0, 90.0], [2.0, 4.0])
    speed, direction, _ = env.stationBlend(LAT, LON + EAST_1KM)
    assert speed == pytest.approx(3.0)               # not 3 * cos(45) as a vector blend
    assert direction == pytest.approx(45.0)


def test_direction_blends_across_north(env, node):
    stations(node, [LAT, LAT], [LON, LON + 2 * EAST_1KM], [350.0, 10.0], [1.0, 1.0])
    _, direction, _ = env.stationBlend(LAT, LON + EAST_1KM)
    assert direction == pytest.approx(0.0, abs=1e-6) or direction == pytest.approx(360.0)


def test_the_tidal_part_fades_to_zero_beyond_the_influence(env, node):
    stations(node, [LAT], [LON], [0.0], [1.0], influence_m=1000.0)
    _, _, inside = env.stationBlend(LAT, LON + 0.7 * EAST_1KM)
    _, _, edge = env.stationBlend(LAT, LON + 0.9 * EAST_1KM)
    _, _, outside = env.stationBlend(LAT, LON + 1.5 * EAST_1KM)
    assert inside == 1.0 and outside == 0.0 and 0.0 < edge < 1.0
    assert edge == pytest.approx(0.5, abs=0.02)
    assert env.stationBlend(LAT, LON + 0.999 * EAST_1KM)[2] == pytest.approx(0.0, abs=0.01)


# -- depth attenuation --------------------------------------------------------

def test_depth_scales_the_speed_down_to_the_floor(env, node):
    stations(node, [LAT], [LON], [0.0], [1.0], channel_depth=10.0, shallow_floor=0.25)
    env.depth_at = lambda lat, lon: 20.0
    assert env.depthFactor(LAT, LON) == 1.0
    env.depth_at = lambda lat, lon: 5.0
    assert env.depthFactor(LAT, LON) == pytest.approx(0.5)
    env.depth_at = lambda lat, lon: 0.5
    assert env.depthFactor(LAT, LON) == 0.25
    env.depth_at = lambda lat, lon: -3.0          # land
    assert env.depthFactor(LAT, LON) == 0.25


def test_no_depth_means_no_attenuation_and_one_warning(env, node, monkeypatch):
    warnings = []
    monkeypatch.setattr(node.get_logger(), 'warning', lambda m: warnings.append(m))
    stations(node, [LAT], [LON], [0.0], [1.0], channel_depth=10.0)
    assert env.depth_at is None
    assert env.depthFactor(LAT, LON) == 1.0
    env.depth_at = lambda lat, lon: None
    assert env.depthFactor(LAT, LON) == 1.0
    assert len(warnings) == 1 and 'channel_depth' in warnings[0]
    set_params(node, channel_depth=0.0)
    env.depth_at = lambda lat, lon: 0.1
    assert env.depthFactor(LAT, LON) == 1.0        # attenuation off


# -- composition --------------------------------------------------------------

def test_tidal_current_reverses_on_the_ebb_and_uses_the_ebb_factor(env, node):
    node.set_parameters([
        Parameter('environment.tide.constituents.amplitudes', value=[1.0]),
        Parameter('environment.tide.constituents.speeds', value=[28.984]),
        Parameter('environment.tide.constituents.phases', value=[0.0])])
    stations(node, [LAT], [LON], [30.0], [4.0], ebb_factor=0.5)
    flood = env.tidalCurrent(LAT, LON, hours(3 * M2_HOURS / 4))
    ebb = env.tidalCurrent(LAT, LON, hours(M2_HOURS / 4))
    assert flood[0] == pytest.approx(4.0) and flood[1] == pytest.approx(30.0)
    assert ebb[0] == pytest.approx(2.0) and ebb[1] == pytest.approx(210.0)
    assert flood[2] == pytest.approx(1.0) and ebb[2] == pytest.approx(-1.0)


def test_the_steady_and_tidal_currents_add_as_vectors(env, node):
    node.set_parameters([
        Parameter('environment.tide.constituents.amplitudes', value=[1.0]),
        Parameter('environment.tide.constituents.speeds', value=[28.984]),
        Parameter('environment.tide.constituents.phases', value=[0.0]),
        Parameter('environment.current.speed', value=3.0),
        Parameter('environment.current.direction', value=90.0)])
    stations(node, [LAT], [LON], [0.0], [4.0])
    c = env.getCurrent(math.radians(LAT), math.radians(LON), False,
                       hours(3 * M2_HOURS / 4))
    assert c['speed'] == pytest.approx(5.0)                  # 3 east + 4 north
    assert c['direction'] == pytest.approx(math.degrees(math.atan2(3.0, 4.0)))
    assert c['tide_signal'] == pytest.approx(1.0)


def test_disabled_is_byte_identical_to_the_steady_current(env, node):
    node.set_parameters([Parameter('environment.current.speed', value=1.5),
                         Parameter('environment.current.direction', value=80.0)])
    stations(node, [LAT], [LON], [0.0], [4.0])
    set_params(node, enabled=False)
    random.seed(7)
    got = env.getCurrent(math.radians(LAT), math.radians(LON), True, hours(1.0))
    random.seed(7)
    want_speed = random.gauss(1.5, 1.5 * env.current_speed_noise)
    want_direction = 80.0 + random.gauss(0.0, env.current_direction_noise)
    assert got == {'speed': want_speed, 'direction': want_direction}
    # and without a timestamp (the old call shape) the tidal part is skipped too
    set_params(node, enabled=True)
    assert set(env.getCurrent(0.0, 0.0, False)) == {'speed', 'direction'}


# -- validation ---------------------------------------------------------------

@pytest.mark.parametrize('values', [
    {'stations__latitudes': [LAT, LAT], 'stations__longitudes': [LON],
     'stations__flood_directions': [0.0], 'stations__peak_speeds': [1.0], 'enabled': True},
    {'stations__latitudes': [float('nan')]},
    {'stations__latitudes': [95.0]},
    {'stations__peak_speeds': [-1.0]},
    {'enabled': True},                                   # no stations at all
    {'influence_m': 0.0},
    {'shallow_floor': 1.5},
    {'ebb_factor': float('inf')},
])
def test_bad_tidal_parameters_are_refused_with_a_reason(env, node, values):
    results = set_params(node, **values)
    assert not ok(results)
    assert any('environment.current.tidal' in r.reason for r in results if not r.successful)


def test_station_arrays_may_change_one_at_a_time_while_enabled(env, node):
    stations(node, [LAT], [LON], [0.0], [1.0])
    # a fourth station arrives one array at a time, as ros2 param set does
    for key, value in (('latitudes', [LAT, LAT]), ('longitudes', [LON, LON + EAST_1KM]),
                       ('flood_directions', [0.0, 90.0]), ('peak_speeds', [1.0, 3.0])):
        r = node.set_parameters([Parameter(PREFIX + 'stations.' + key, value=value)])
        assert r[0].successful, r[0].reason
        # until the set agrees again, the stations are read to the shortest array
        env.stationBlend(LAT, LON)
    speed, _, _ = env.stationBlend(LAT, LON + EAST_1KM)
    assert speed == pytest.approx(3.0, abs=1e-3)


def test_enabling_an_inconsistent_station_set_is_refused(env, node):
    r = node.set_parameters([Parameter(PREFIX + 'stations.latitudes', value=[LAT, LAT])])
    assert r[0].successful
    r = node.set_parameters([Parameter(PREFIX + 'enabled', value=True)])
    assert not r[0].successful and 'one length' in r[0].reason


def test_the_demo_station_set_is_accepted(env, node):
    stations(node, [43.071413, 43.075804, 43.077392],
             [-70.702483, -70.704945, -70.711008],
             [344.0, 314.0, 303.0], [5.0, 5.0, 5.0],
             influence_m=1500.0, channel_depth=15.0, shallow_floor=0.2)
    speed, direction, taper = env.stationBlend(43.0743, -70.7050)
    assert speed == pytest.approx(5.0) and taper == 1.0 and 300.0 < direction < 350.0
