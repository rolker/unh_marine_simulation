"""
Tests for ``mbes_sim.swath``: beams, the ray to the seabed, the pose buffer.

No ROS here.  The seabed is a function of the horizontal offset from the sonar,
as the node hands it to ``cast_swath``.
"""

import math

from mbes_sim import swath
import numpy as np
import pytest

DEG = math.pi / 180.0
IDENTITY = (1.0, 0.0, 0.0, 0.0)


def flat(depth):
    return lambda e, n: depth


# -- beams -----------------------------------------------------------------------

def test_across_spacing_is_the_old_flat_swath_sampling():
    # The flat swath stepped beam_count points from -W by 2W/beam_count.
    angles = swath.beam_angles(120.0, 4, 'across')
    w = math.tan(60.0 * DEG)
    expected = [math.atan2(-w + i * (2.0 * w / 4), 1.0) for i in range(4)]
    assert np.allclose(angles, expected)


def test_angle_spacing_is_even_in_angle_and_symmetric():
    angles = swath.beam_angles(150.0, 5, 'angle')
    assert np.allclose(angles, np.radians([-75.0, -37.5, 0.0, 37.5, 75.0]))
    assert swath.beam_angles(150.0, 1, 'angle') == pytest.approx([0.0])


@pytest.mark.parametrize('spacing, count', [('sideways', 4), ('across', 0)])
def test_bad_beam_settings_are_refused(spacing, count):
    with pytest.raises(ValueError):
        swath.beam_angles(120.0, count, spacing)


# -- the ray to the seabed ------------------------------------------------------------------

def test_zero_attitude_over_a_flat_seabed_is_the_old_formula():
    angles = swath.beam_angles(150.0, 60, 'across')
    soundings, up, dry, _far, _oblique = swath.cast_swath(angles, IDENTITY, 13.0, flat(13.0))
    assert (up, dry) == (0, 0) and len(soundings) == 60
    old = swath.flat_swath(angles, 13.0, heading_deg=90.0)   # yaw 0 = heading east
    for got, ref in zip(soundings, old):
        assert got.angle == ref.angle
        assert got.range_m == pytest.approx(ref.range_m, rel=1e-12)
        assert (got.east, got.north) == pytest.approx((ref.east, ref.north), abs=1e-9)


def test_heading_turns_the_footprints_but_not_the_ranges():
    angles = swath.beam_angles(120.0, 7, 'angle')
    q = swath.quat_from_rpy(0.0, 0.0, 90.0 * DEG)        # yaw 90 = heading north
    soundings, *_ = swath.cast_swath(angles, q, 10.0, flat(10.0))
    ref = swath.flat_swath(angles, 10.0, heading_deg=0.0)
    for got, r in zip(soundings, ref):
        assert got.range_m == pytest.approx(r.range_m)
        # starboard of a north-going boat is east
        assert got.east == pytest.approx(10.0 * math.tan(got.angle), abs=1e-9)
        assert got.north == pytest.approx(0.0, abs=1e-9)


def test_roll_tilts_the_fan_and_the_seabed_depths_stay():
    angles = np.radians([-60.0, -30.0, 0.0, 30.0, 60.0])
    roll = 10.0 * DEG   # port side up: the starboard beams steepen, the port ones flatten
    q = swath.quat_from_rpy(roll, 0.0, 0.0)              # heading east, starboard = south
    soundings, up, dry, _far, _oblique = swath.cast_swath(angles, q, 20.0, flat(20.0))
    assert (up, dry) == (0, 0)
    for s in soundings:
        tilted = s.angle - roll                           # the ray's angle from vertical
        assert s.range_m == pytest.approx(20.0 / math.cos(tilted))
        assert -s.north == pytest.approx(20.0 * math.tan(tilted))   # across = south
        assert s.east == pytest.approx(0.0, abs=1e-9)
        # the sounding reported in the sonar frame is still the beam's own angle,
        # so a projector that applies the same roll puts it back on the seabed
        assert s.range_m * math.cos(s.angle) < 20.0 / math.cos(tilted) + 1e-9


def test_pitch_moves_the_footprints_along_track():
    angles = np.radians([-40.0, 0.0, 40.0])
    pitch = 5.0 * DEG   # REP-103: bow down
    q = swath.quat_from_rpy(0.0, pitch, 0.0)             # heading east
    soundings, *_ = swath.cast_swath(angles, q, 20.0, flat(20.0))
    nadir = soundings[1]
    # bow down tilts the hull's down direction aft, so the nadir footprint moves astern
    assert nadir.east == pytest.approx(-20.0 * math.tan(pitch))
    assert nadir.north == pytest.approx(0.0, abs=1e-9)
    assert nadir.range_m == pytest.approx(20.0 / math.cos(pitch))


def test_a_beam_rolled_above_the_horizon_is_skipped_not_cast():
    angles = np.radians([-75.0, 0.0, 75.0])
    q = swath.quat_from_rpy(20.0 * DEG, 0.0, 0.0)        # port up by 20: the port beam is at 95
    soundings, up, dry, _far, _oblique = swath.cast_swath(angles, q, 10.0, flat(10.0))
    assert up == 1 and dry == 0 and [s.angle for s in soundings] == pytest.approx(angles[1:])


def test_a_dry_footprint_is_skipped():
    angles = np.radians([-60.0, 0.0, 60.0])

    def shore(e, n):
        return None if n < -5.0 else 10.0                 # land to the south

    # heading east
    soundings, up, dry, _far, _oblique = swath.cast_swath(angles, IDENTITY, 10.0, shore)
    assert up == 0 and dry == 1 and len(soundings) == 2


def test_a_beam_past_max_range_is_dropped_and_counted_one_just_under_is_kept():
    angles = np.radians([0.0, 60.0, 80.0])           # ranges 10, 20, 57.6 on a flat 10 m seabed
    soundings, up, dry, far, oblique = swath.cast_swath(
        angles, IDENTITY, 10.0, flat(10.0), max_range=30.0)
    assert (up, dry, far, oblique) == (0, 0, 1, 0)
    assert [s.angle for s in soundings] == pytest.approx(angles[:2])
    # the limit is a strict "past": 20.01 keeps the 60 degree beam, 19.99 drops it
    kept, *_ = swath.cast_swath(angles, IDENTITY, 10.0, flat(10.0), max_range=20.01)
    assert len(kept) == 2
    dropped, _up, _dry, far, _ob = swath.cast_swath(
        angles, IDENTITY, 10.0, flat(10.0), max_range=19.99)
    assert len(dropped) == 1 and far == 2


def test_the_walk_stops_before_the_first_lookup_of_a_beam_past_max_range():
    calls = []

    def counted(e, n):
        calls.append((e, n))
        return 10.0

    angles = np.radians([0.0, 85.0])                  # the 85 degree first guess is 114.7 m
    soundings, _up, _dry, far, _ob = swath.cast_swath(
        angles, IDENTITY, 10.0, counted, max_range=50.0)
    assert far == 1 and len(soundings) == 1
    assert len(calls) == 4                            # the nadir beam's four, none for the other


def test_a_beam_steeper_than_max_incidence_is_dropped_before_any_lookup():
    calls = []

    def counted(e, n):
        calls.append((e, n))
        return 10.0

    angles = np.radians([-75.0, -60.0, 0.0])
    q = swath.quat_from_rpy(20.0 * DEG, 0.0, 0.0)     # port up by 20: -75 -> 95, -60 -> 80
    soundings, up, dry, far, oblique = swath.cast_swath(
        angles, q, 10.0, counted, max_incidence=70.0 * DEG)
    assert (up, dry, far, oblique) == (1, 0, 0, 1)
    assert [s.angle for s in soundings] == pytest.approx(angles[2:])
    assert len(calls) == 4                            # only the kept beam was walked
    # the incidence is judged in the world frame: the same beam at zero roll passes
    kept, *_ = swath.cast_swath(angles[1:], IDENTITY, 10.0, flat(10.0),
                                max_incidence=70.0 * DEG)
    assert len(kept) == 2


def test_both_culls_off_leave_the_old_results_unchanged():
    angles = np.radians([-75.0, -40.0, 0.0, 40.0, 75.0])
    q = swath.quat_from_rpy(10.0 * DEG, 3.0 * DEG, 0.5)
    plain = swath.cast_swath(angles, q, 12.0, flat(12.0))
    explicit = swath.cast_swath(angles, q, 12.0, flat(12.0), max_range=0.0, max_incidence=0.0)
    assert plain == explicit and plain[3] == 0 and plain[4] == 0


def test_a_sloping_seabed_converges_onto_the_slope():
    grade = 0.1

    def slope(e, n):
        return 15.0 + grade * n                            # deeper to the north

    angles = np.radians([-70.0, -30.0, 0.0, 30.0, 70.0])
    q = swath.quat_from_rpy(0.0, 0.0, 0.0)               # heading east: port = north
    soundings, up, dry, _far, _oblique = swath.cast_swath(angles, q, 15.0, slope)
    assert (up, dry) == (0, 0)
    for s in soundings:
        depth_on_ray = s.range_m * math.cos(s.angle)        # zero attitude: vertical component
        assert depth_on_ray == pytest.approx(slope(s.east, s.north), abs=0.05)
        # and the exact intersection: r cos a = 15 + grade * (-r sin a)
        exact = 15.0 / (math.cos(s.angle) + grade * math.sin(s.angle))
        assert s.range_m == pytest.approx(exact, rel=2e-3)


# -- the pose buffer ----------------------------------------------------------------------------

def pose(t, lat=43.0, lon=-70.0, heading=0.0, roll=0.0, pitch=0.0, alt=0.0):
    """Build a pose from degrees: compass heading, REP-103 roll and pitch."""
    yaw = (90.0 - heading) * DEG
    return swath.Pose(t, lat * DEG, lon * DEG, alt,
                      swath.quat_from_rpy(roll * DEG, pitch * DEG, yaw))


def test_interpolation_between_two_poses():
    b = swath.PoseBuffer()
    b.add(pose(0.0, lat=43.0, lon=-70.0, heading=10.0))
    b.add(pose(1.0, lat=43.001, lon=-70.002, heading=30.0))
    p, how = b.at(0.25)
    assert how == 'interpolated'
    assert math.degrees(p.lat) == pytest.approx(43.00025)
    assert math.degrees(p.lon) == pytest.approx(-70.0005)
    assert p.heading() == pytest.approx(15.0)


def test_heading_interpolates_across_north_by_the_short_arc():
    b = swath.PoseBuffer()
    b.add(pose(0.0, heading=359.0))
    b.add(pose(1.0, heading=1.0))
    p, _ = b.at(0.5)
    assert p.heading() == pytest.approx(0.0, abs=1e-3)
    p, _ = b.at(0.25)
    assert p.heading() == pytest.approx(359.5, abs=1e-3)


def test_attitude_interpolates_too():
    b = swath.PoseBuffer()
    b.add(pose(0.0, roll=0.0))
    b.add(pose(2.0, roll=10.0))
    p, _ = b.at(1.0)
    roll, _, _ = swath.rpy_from_quat(p.q)
    assert math.degrees(roll) == pytest.approx(5.0, abs=1e-6)


def test_before_the_oldest_is_clamped_and_exact_times_are_exact():
    b = swath.PoseBuffer()
    b.add(pose(1.0, heading=5.0))
    b.add(pose(2.0, heading=6.0))
    assert b.at(0.5) == (b._poses[0], 'clamped')
    assert b.at(1.0)[1] == 'exact' and b.at(2.0)[1] == 'exact'


def test_after_the_newest_extrapolates_for_one_interval_then_clamps():
    b = swath.PoseBuffer()
    b.add(pose(0.0, lat=43.0))
    b.add(pose(0.05, lat=43.0001, heading=20.0))
    p, how = b.at(0.075)
    assert how == 'extrapolated'
    assert math.degrees(p.lat) == pytest.approx(43.00015)
    assert p.heading() == pytest.approx(20.0)             # attitude held, not spun on
    p, how = b.at(0.2)
    assert how == 'clamped' and p is b.latest()


def test_before_returns_the_newest_fix_at_or_before_the_time():
    b = swath.PoseBuffer()
    for t in (0.0, 0.2, 0.4):
        b.add(pose(t, heading=t * 100.0))
    assert b.before(0.3)[0].heading() == pytest.approx(20.0)
    assert b.before(0.4) == (b._poses[2], False)
    assert b.before(-1.0) == (b._poses[0], True)
    assert swath.PoseBuffer().before(0.0) == (None, True)


def test_old_poses_are_dropped_but_two_are_always_kept():
    b = swath.PoseBuffer(keep_seconds=1.0)
    for t in (0.0, 0.5, 1.0, 3.0):
        b.add(pose(t))
    assert [p.t for p in b._poses] == [1.0, 3.0]
    assert b.at(2.0)[1] == 'interpolated'


def test_out_of_order_samples_are_sorted_in():
    b = swath.PoseBuffer()
    b.add(pose(1.0, heading=10.0))
    b.add(pose(0.0, heading=0.0))
    assert [p.t for p in b._poses] == [0.0, 1.0]
    assert b.at(0.5)[0].heading() == pytest.approx(5.0)


def test_latency_in_a_turn_displaces_the_outer_beams():
    """Lay the swath from a 0.2 s old heading in a turn: it moves by yaw rate x latency x range."""
    yaw_rate = 25.0
    latency = 0.2
    b = swath.PoseBuffer()
    for i in range(6):
        t = 0.1 * i
        b.add(pose(t, heading=yaw_rate * t))
    t_ping = 0.5
    truth, _ = b.at(t_ping)
    lagged, _ = b.at(t_ping - latency)
    angles = np.radians([75.0])
    now, *_ = swath.cast_swath(angles, truth.q, 20.0, flat(20.0))
    late, *_ = swath.cast_swath(angles, lagged.q, 20.0, flat(20.0))
    displacement = math.hypot(now[0].east - late[0].east, now[0].north - late[0].north)
    expected = math.radians(yaw_rate * latency) * now[0].range_m * math.sin(angles[0])
    assert displacement == pytest.approx(expected, rel=0.02)
    # and with no latency, nothing moves
    again, *_ = swath.cast_swath(angles, truth.q, 20.0, flat(20.0))
    assert again[0] == now[0]


def test_quaternion_helpers_round_trip_and_rotate_rep103():
    q = swath.quat_from_rpy(0.3, -0.2, 2.5)
    assert swath.rpy_from_quat(q) == pytest.approx((0.3, -0.2, 2.5))
    port = swath.quat_rotate(swath.quat_from_rpy(0.3, 0.0, 0.0), (0.0, 1.0, 0.0))
    bow = swath.quat_rotate(swath.quat_from_rpy(0.0, 0.3, 0.0), (1.0, 0.0, 0.0))
    assert port[2] > 0 and bow[2] < 0      # roll lifts port, pitch lowers the bow
    assert swath.heading_from_quat(swath.quat_from_rpy(0.0, 0.0, 0.0)) == pytest.approx(90.0)
    with pytest.raises(ValueError):
        swath.quat_normalize((0.0, 0.0, 0.0, 0.0))
