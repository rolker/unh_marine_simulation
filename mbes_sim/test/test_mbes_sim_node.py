"""
Tests for the ``mbes_sim`` node: the truth pose feed, the odometry path, the ping.

A real ``SonarSim`` is configured and activated in-process on a synthetic flat grid
(UTM 19N around Portsmouth), its lifecycle publishers replaced by recorders, and
poses injected straight into the callbacks.  No executor spins and nothing is
published on a live topic.

Runs under plain pytest (``colcon test``).
"""

import math
import time

from geographic_msgs.msg import GeoPoseStamped
from mbes_sim import swath
from mbes_sim.mbes_sim import SonarSim
import numpy as np
from osgeo import gdal
from osgeo import osr
import pytest
import rclpy
from rclpy.parameter import Parameter
from rclpy.time import Time
from std_msgs.msg import Float64

gdal.UseExceptions()

LAT, LON = 43.072, -70.706        # Portsmouth Harbour, well inside the synthetic grid
DEPTH = 13.0
CELL = 2.0
DEG = math.pi / 180.0


def _utm():
    srs = osr.SpatialReference()
    srs.ImportFromEPSG(32619)
    srs.SetAxisMappingStrategy(osr.OAMS_TRADITIONAL_GIS_ORDER)
    return srs


def _wgs84():
    srs = osr.SpatialReference()
    srs.ImportFromEPSG(4326)
    srs.SetAxisMappingStrategy(osr.OAMS_TRADITIONAL_GIS_ORDER)
    return srs


def write_flat_grid(path, depth=DEPTH, half_extent_m=600.0):
    """Write a flat grid of ``depth`` centred on LAT/LON, with land north of +400 m."""
    x, y, _ = osr.CoordinateTransformation(_wgs84(), _utm()).TransformPoint(LON, LAT)
    n = int(2 * half_extent_m / CELL)
    origin_x = math.floor((x - half_extent_m) / CELL) * CELL
    origin_y = math.ceil((y + half_extent_m) / CELL) * CELL
    data = np.full((n, n), depth, dtype=np.float32)
    land_rows = int((half_extent_m - 400.0) / CELL)
    data[:land_rows, :] = -2.0
    dataset = gdal.GetDriverByName('GTiff').Create(str(path), n, n, 1, gdal.GDT_Float32)
    dataset.SetGeoTransform((origin_x, CELL, 0.0, origin_y, 0.0, -CELL))
    dataset.SetProjection(_utm().ExportToWkt())
    dataset.GetRasterBand(1).WriteArray(data)
    dataset = None
    return str(path)


class Recorder:
    """Stands in for a lifecycle publisher: keeps what was published."""

    is_activated = True

    def __init__(self):
        self.messages = []

    def publish(self, msg):
        self.messages.append(msg)


def truth_msg(t, lat=LAT, lon=LON, heading=0.0, roll=0.0, pitch=0.0):
    msg = GeoPoseStamped()
    msg.header.stamp = Time(nanoseconds=int(t * 1e9)).to_msg()
    msg.header.frame_id = 'boat/base_link'
    msg.pose.position.latitude = lat
    msg.pose.position.longitude = lon
    q = swath.quat_from_rpy(roll * DEG, pitch * DEG, (90.0 - heading) * DEG)
    msg.pose.orientation.w, msg.pose.orientation.x = q[0], q[1]
    msg.pose.orientation.y, msg.pose.orientation.z = q[2], q[3]
    return msg


@pytest.fixture(scope='module')
def ros():
    rclpy.init()
    yield
    rclpy.shutdown()


def make_node(grid, **overrides):
    params = {'grid_file': grid, 'swath_angle': 150.0, 'beam_count': 60,
              'ping_interval': 0.05, 'sonar_frame_id': 'boat/mbes'}
    params.update(overrides)
    node = SonarSim('mbes_sim_test', parameter_overrides=[
        Parameter(k, value=v) for k, v in params.items()])
    node.trigger_configure()
    node.trigger_activate()
    node.depth_publisher = Recorder()
    node.detections_publisher = Recorder()
    node.ping_publisher = Recorder()
    return node


@pytest.fixture
def grid(tmp_path):
    return write_flat_grid(tmp_path / 'flat.tif')


@pytest.fixture
def truth_node(ros, grid):
    node = make_node(grid, truth_pose_topic='sim/truth_pose')
    yield node
    node.trigger_deactivate()
    node.destroy_node()


@pytest.fixture
def odom_node(ros, grid):
    node = make_node(grid)
    yield node
    node.trigger_deactivate()
    node.destroy_node()


def test_the_truth_feed_replaces_odom(truth_node, odom_node):
    assert truth_node.truth_subscription is not None and truth_node.odom_subscription is None
    assert odom_node.odom_subscription is not None and odom_node.truth_subscription is None


def test_a_ping_on_a_flat_sea_matches_the_old_formula(truth_node):
    truth_node.truth_callback(truth_msg(10.0, heading=45.0))
    assert truth_node.ping(truth_node.pose_for_ping(10.0), Time(nanoseconds=10 * 10**9))
    (detections,) = truth_node.detections_publisher.messages
    (cloud,) = truth_node.ping_publisher.messages
    assert cloud.header.frame_id == 'boat/mbes' and cloud.width == 60
    angles = swath.beam_angles(150.0, 60, 'across')
    assert np.allclose(detections.rx_angles, angles)
    ranges = np.array(detections.two_way_travel_times) * 1500.0 / 2.0
    assert np.allclose(ranges, DEPTH / np.cos(angles), rtol=1e-6)
    assert truth_node.depth_publisher.messages[0].data == pytest.approx(DEPTH)
    assert truth_node.stats['pings'] == 1 and truth_node.stats['beams_dry'] == 0


def test_pings_between_fixes_are_interpolated(truth_node):
    # 10 Hz truth, a ping at 0.25 s: the pose is the mean of the 0.2 and 0.3 s fixes.
    for i in range(5):
        truth_node.truth_callback(truth_msg(i * 0.1, lat=LAT + i * 1e-5, heading=i * 10.0))
    pose = truth_node.pose_for_ping(0.25)
    assert math.degrees(pose.lat) == pytest.approx(LAT + 2.5e-5)
    assert pose.heading() == pytest.approx(25.0)
    assert truth_node.stats['extrapolated'] == 0
    # a ping just after the newest fix is extrapolated, not stacked on it
    pose = truth_node.pose_for_ping(0.42)
    assert math.degrees(pose.lat) == pytest.approx(LAT + 4.2e-5)
    assert truth_node.stats['extrapolated'] == 1


def test_latency_lays_the_swath_from_an_earlier_pose(ros, grid):
    node = make_node(grid, truth_pose_topic='sim/truth_pose', attitude_latency=0.2)
    try:
        for i in range(6):
            node.truth_callback(truth_msg(i * 0.1, heading=i * 2.5))   # 25 deg/s turn
        pose = node.pose_for_ping(0.5)
        assert pose.heading() == pytest.approx(7.5)                    # 0.3 s, not 0.5 s
        assert node.stats['latency_clamped'] == 0
        pose = node.pose_for_ping(0.1)                                 # wants -0.1 s
        assert pose.heading() == pytest.approx(0.0)
        assert node.stats['latency_clamped'] == 1
    finally:
        node.trigger_deactivate()
        node.destroy_node()


def test_roll_tilts_the_published_swath(truth_node):
    truth_node.truth_callback(truth_msg(1.0, roll=15.0))
    truth_node.ping(truth_node.pose_for_ping(1.0), Time(nanoseconds=10**9))
    (detections,) = truth_node.detections_publisher.messages
    ranges = np.array(detections.two_way_travel_times) * 1500.0 / 2.0
    angles = np.array(detections.rx_angles)
    # port side up by 15: the starboard beams are steeper than their angle says
    # (shorter), the port beams flatter (longer); the angles are still the beams' own,
    # and the outermost port beams, rolled to the horizon, are not returned at all
    all_angles = swath.beam_angles(150.0, 60, 'across')
    dropped = 60 - len(angles)
    assert 0 < dropped < 10 and np.allclose(angles, all_angles[dropped:])
    assert truth_node.stats['beams_up'] + truth_node.stats['beams_dry'] == dropped
    # float32 on the wire, and the outermost kept beam is nearly flat
    assert np.allclose(ranges, DEPTH / np.cos(angles - 15.0 * DEG), rtol=1e-4)


def test_a_dry_footprint_drops_the_beam(truth_node):
    # land starts 400 m north; heading east, the port beams reach north
    truth_node.truth_callback(truth_msg(1.0, lat=LAT + 395.0 / 111320.0, heading=90.0))
    truth_node.ping(truth_node.pose_for_ping(1.0), Time(nanoseconds=10**9))
    (detections,) = truth_node.detections_publisher.messages
    assert 0 < len(detections.rx_angles) < 60 and truth_node.stats['beams_dry'] > 0


def test_no_ping_without_a_pose_or_over_land(truth_node):
    assert truth_node.pose_for_ping(0.0) is None and truth_node.stats['no_pose'] == 1
    truth_node.truth_callback(truth_msg(1.0, lat=LAT + 500.0 / 111320.0))
    assert not truth_node.ping(truth_node.pose_for_ping(1.0), Time(nanoseconds=10**9))
    assert truth_node.detections_publisher.messages == []


def test_ground_above_low_water_pings_when_the_tide_covers_it(truth_node):
    # the test grid's land is 2 m above MLLW: a 3 m tide leaves 1 m of water over it
    over_flats = truth_msg(1.0, lat=LAT + 500.0 / 111320.0)
    truth_node.tide_callback(Float64(data=2.0))
    truth_node.truth_callback(over_flats)
    assert not truth_node.ping(truth_node.pose_for_ping(1.0), Time(nanoseconds=10**9))
    truth_node.tide_callback(Float64(data=3.0))
    assert truth_node.ping(truth_node.pose_for_ping(1.0), Time(nanoseconds=10**9))
    (depth,) = truth_node.depth_publisher.messages
    assert depth.data == pytest.approx(1.0)
    assert len(truth_node.detections_publisher.messages) == 1


def test_a_tide_that_is_not_a_number_pings_nothing(truth_node):
    truth_node.truth_callback(truth_msg(1.0))
    for bad in (float('nan'), float('inf')):
        truth_node.tide_callback(Float64(data=bad))
        assert not truth_node.ping(truth_node.pose_for_ping(1.0), Time(nanoseconds=10**9))
    assert truth_node.depth_publisher.messages == []
    assert truth_node.detections_publisher.messages == []
    truth_node.tide_callback(Float64(data=0.0))
    assert truth_node.ping(truth_node.pose_for_ping(1.0), Time(nanoseconds=10**9))


def test_the_odom_path_uses_the_latest_fix_and_latency_the_newest_before(ros, grid):
    node = make_node(grid, attitude_latency=0.15)
    try:
        assert node.pose_for_ping(0.0) is None
        for i in range(4):
            node.poses.add(swath.Pose(i * 0.1, LAT * DEG, LON * DEG, 0.0,
                                      swath.quat_from_rpy(0.0, 0.0, (90.0 - i * 10.0) * DEG)))
        # wants 0.25 s: the 0.2 s fix, never a pose made up between fixes
        assert node.pose_for_ping(0.4).heading() == pytest.approx(20.0)
        node.set_parameters([Parameter('attitude_latency', value=0.0)])
        assert node.pose_for_ping(0.4).heading() == pytest.approx(30.0)
    finally:
        node.trigger_deactivate()
        node.destroy_node()


def test_a_bad_truth_pose_is_dropped(truth_node):
    msg = truth_msg(1.0)
    msg.pose.orientation.w = msg.pose.orientation.z = 0.0
    truth_node.truth_callback(msg)
    msg = truth_msg(2.0)
    msg.pose.position.latitude = float('nan')
    truth_node.truth_callback(msg)
    assert len(truth_node.poses) == 0


def test_max_range_and_incidence_culls_are_live_and_counted(truth_node):
    truth_node.truth_callback(truth_msg(1.0, roll=15.0))
    pose = truth_node.pose_for_ping(1.0)
    stamp = Time(nanoseconds=10**9)
    stats = truth_node.stats

    def dropped_by(ping):
        before = dict(stats)
        ping()
        keys = ('beams_up', 'beams_dry', 'beams_far', 'beams_oblique')
        return {k: stats[k] - before[k] for k in keys}

    plain = dropped_by(lambda: truth_node.ping(pose, stamp))
    (full,) = truth_node.detections_publisher.messages
    assert plain['beams_far'] == 0 and plain['beams_oblique'] == 0
    # rolled 15 degrees, the outermost kept port beams are near the horizon and long
    truth_node.set_parameters([Parameter('max_range', value=2.0 * DEPTH)])
    ranged = dropped_by(lambda: truth_node.ping(pose, stamp))
    _, by_range = truth_node.detections_publisher.messages
    assert 0 < len(by_range.rx_angles) < len(full.rx_angles)
    assert ranged['beams_far'] > 0 and sum(ranged.values()) == 60 - len(by_range.rx_angles)
    assert max(by_range.two_way_travel_times) * 1500.0 / 2.0 <= 2.0 * DEPTH
    truth_node.set_parameters([Parameter('max_range', value=0.0),
                               Parameter('max_incidence_deg', value=60.0)])
    oblique = dropped_by(lambda: truth_node.ping(pose, stamp))
    *_, by_angle = truth_node.detections_publisher.messages
    assert 0 < len(by_angle.rx_angles) < len(full.rx_angles)
    assert oblique['beams_oblique'] > 0 and oblique['beams_far'] == 0
    assert sum(oblique.values()) == 60 - len(by_angle.rx_angles)
    # a bad value is a cull switched off, with a warning, not a stopped sonar
    truth_node.set_parameters([Parameter('max_incidence_deg', value=-5.0)])
    truth_node.ping(pose, stamp)
    assert len(truth_node.detections_publisher.messages[-1].rx_angles) == len(full.rx_angles)


def test_a_ping_interval_change_replaces_the_timer(truth_node):
    first = truth_node.ping_timer
    truth_node.set_parameters([Parameter('ping_interval', value=0.1)])
    truth_node.truth_callback(truth_msg(1.0))
    truth_node.ping_callback()
    assert truth_node.ping_timer is not first and truth_node.ping_rate == 0.1


def test_sixty_beams_ping_in_a_few_milliseconds(truth_node):
    truth_node.truth_callback(truth_msg(1.0, roll=5.0, pitch=2.0, heading=30.0))
    pose = truth_node.pose_for_ping(1.0)
    stamp = Time(nanoseconds=10**9)
    truth_node.ping(pose, stamp)
    start = time.perf_counter()
    for _ in range(50):
        truth_node.ping(pose, stamp)
    per_ping = (time.perf_counter() - start) / 50
    print('\n%.2f ms per 60-beam ping' % (per_ping * 1e3))
    assert per_ping < 0.02        # 20 Hz pings x 4 boats share a core comfortably


def test_every_published_beam_carries_the_receive_beam_width(truth_node):
    truth_node.truth_callback(truth_msg(10.0, heading=45.0))
    assert truth_node.ping(truth_node.pose_for_ping(10.0), Time(nanoseconds=10 * 10**9))
    (detections,) = truth_node.detections_publisher.messages
    widths = list(detections.ping_info.rx_beamwidths)
    assert len(widths) == len(detections.rx_angles) == 60
    assert np.allclose(widths, np.radians(1.0))
    truth_node.set_parameters([rclpy.parameter.Parameter(
        'rx_beamwidth_deg', rclpy.parameter.Parameter.Type.DOUBLE, 2.0)])
    assert truth_node.ping(truth_node.pose_for_ping(10.0), Time(nanoseconds=11 * 10**9))
    assert np.allclose(truth_node.detections_publisher.messages[-1].ping_info.rx_beamwidths,
                       np.radians(2.0))
    truth_node.set_parameters([rclpy.parameter.Parameter(
        'rx_beamwidth_deg', rclpy.parameter.Parameter.Type.DOUBLE, -1.0)])
    assert truth_node.ping(truth_node.pose_for_ping(10.0), Time(nanoseconds=12 * 10**9))
    assert np.allclose(truth_node.detections_publisher.messages[-1].ping_info.rx_beamwidths,
                       np.radians(1.0))              # a bad value falls back to the default


def test_a_beam_count_below_one_falls_back_to_the_default(truth_node):
    truth_node.truth_callback(truth_msg(10.0))
    truth_node.set_parameters([rclpy.parameter.Parameter(
        'beam_count', rclpy.parameter.Parameter.Type.INTEGER, 0)])
    assert truth_node.ping(truth_node.pose_for_ping(10.0), Time(nanoseconds=10 * 10**9))
    (detections,) = truth_node.detections_publisher.messages
    assert len(detections.rx_angles) == 120
