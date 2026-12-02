#!/usr/bin/env python3
"""
A multibeam echosounder simulated on a bathymetry grid.

Each ping lays ``beam_count`` beams across a ``swath_angle`` fan in the sonar frame,
tilts the fan by the boat's attitude (roll and pitch as well as heading) and walks
every beam down to the grid, so the detections are consistent with a projector
that rotates the sonar frame by the same attitude.  The pose comes either from
``odom`` (the navigation estimate, the latest message, as a real sonar would be
fed) or, when ``truth_pose_topic`` is set, from the simulator's true pose,
interpolated at the ping time.  ``attitude_latency`` lays the swath from the pose
of that many seconds earlier, which is what makes a hard turn misplace the outer
beams the way a real attitude sensor's lag does.  See ``swath.py`` for the
geometry and the README for the parameters.
"""

import math
import pathlib
from typing import Optional

from ament_index_python import get_package_share_directory
from geographic_msgs.msg import GeoPoseStamped
from marine_acoustic_msgs.msg import DetectionFlag
from marine_acoustic_msgs.msg import SonarDetections
import marine_autonomy.geodesic
import marine_autonomy.nav
import marine_autonomy.wgs84
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.executors import SingleThreadedExecutor
from rclpy.lifecycle import LifecyclePublisher
from rclpy.lifecycle import Node
from rclpy.lifecycle import State
from rclpy.time import Time
from rclpy.timer import Timer
from sensor_msgs.msg import PointCloud2
from sensor_msgs.msg import PointField
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Float32
from std_msgs.msg import Float64
from std_msgs.msg import Header
from tf2_geometry_msgs import do_transform_pose_stamped

from .bathy_grid import BathyGrid
from .swath import beam_angles
from .swath import BEAM_SPACINGS
from .swath import cast_swath
from .swath import Pose
from .swath import PoseBuffer
from .swath import quat_normalize

POINT_FIELDS = [
    PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
    PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
    PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
]


class SonarSim(Node):
    """The lifecycle node: configure declares the parameters, activate starts pinging."""

    def __init__(self, node_name='mbes_sim', **kwargs):
        super().__init__(node_name, **kwargs)
        self.get_logger().debug('SonarSim init')
        self.depth_publisher: Optional[LifecyclePublisher] = None
        self.detections_publisher: Optional[LifecyclePublisher] = None
        self.ping_publisher: Optional[LifecyclePublisher] = None
        self.ping_timer: Optional[Timer] = None
        self.tide_subscription = None
        self.odom_subscription = None
        self.truth_subscription = None
        self.robot = None
        self.bathy = None
        self.sound_speed = 1500.0  # m/s, typical speed of sound in water
        self.frequency = 200000.0  # Hz, typical frequency for multibeam sonar
        self.grid_file = ''
        self.tide_level = 0.0  # meters above MLLW, updated by subscription
        self.ping_rate = 0.0
        self.poses = PoseBuffer()
        # Counters a test or an operator can read; see the README.
        self.stats = {'pings': 0, 'no_pose': 0, 'latency_clamped': 0, 'extrapolated': 0,
                      'beams_up': 0, 'beams_dry': 0, 'beams_far': 0, 'beams_oblique': 0}

    # -- lifecycle ----------------------------------------------------------------

    def on_configure(self, state: State):
        default_grid_file = (pathlib.Path(get_package_share_directory('mbes_sim'))
                             / 'data' / 'US5NH02M.tiff')
        self.declare_parameter('grid_file', str(default_grid_file))
        self.declare_parameter('swath_angle', 120.0)
        self.declare_parameter('beam_count', 120)
        self.declare_parameter('beam_spacing', 'across')
        self.declare_parameter('ping_interval', 1.0)
        self.declare_parameter('sonar_frame_id', 'mbes')
        self.declare_parameter('tide_level_topic', 'tide_level')
        self.declare_parameter('attitude_latency', 0.0)
        self.declare_parameter('max_range', 0.0)
        self.declare_parameter('max_incidence_deg', 0.0)
        self.declare_parameter('truth_pose_topic', '')
        self.declare_parameter('pose_buffer_seconds', 2.0)
        self.declare_parameter('rx_beamwidth_deg', 1.0)
        self.depth_publisher = self.create_lifecycle_publisher(Float32, 'depth', 5)
        self.detections_publisher = self.create_lifecycle_publisher(
            SonarDetections, 'detections', 5)
        self.ping_publisher = self.create_lifecycle_publisher(PointCloud2, 'soundings', 10)
        tide_topic = self.get_parameter('tide_level_topic').get_parameter_value().string_value
        self.tide_subscription = self.create_subscription(
            Float64, tide_topic, self.tide_callback, 5)
        return super().on_configure(state)

    def tide_callback(self, msg: Float64):
        self.tide_level = msg.data

    def on_activate(self, state):
        self.grid_file = self.get_parameter('grid_file').get_parameter_value().string_value
        self.get_logger().debug(f'opening grid_file: {self.grid_file}')
        self.bathy = BathyGrid(self.grid_file)
        self.get_logger().debug('initializing robot')
        # Owns the TF buffer the odometry path georeferences through.
        self.robot = marine_autonomy.nav.RobotNavigation(self)
        keep = self.get_parameter('pose_buffer_seconds').get_parameter_value().double_value
        latency = self._attitude_latency()
        self.poses = PoseBuffer(max(keep, 2.0 * latency, 0.5))
        self.truth_topic = (
            self.get_parameter('truth_pose_topic').get_parameter_value().string_value)
        if self.truth_topic:
            self.truth_subscription = self.create_subscription(
                GeoPoseStamped, self.truth_topic, self.truth_callback, 10)
            self.get_logger().info(
                'pose from the true pose on %s, interpolated at the ping time' % self.truth_topic)
        else:
            self.odom_subscription = self.create_subscription(
                Odometry, 'odom', self.odom_callback, 10)
            self.get_logger().info('pose from odom (latest message)')
        self._start_timer(self.get_parameter('ping_interval').get_parameter_value().double_value)
        return super().on_activate(state)

    def _attitude_latency(self) -> float:
        latency = self.get_parameter('attitude_latency').get_parameter_value().double_value
        if not math.isfinite(latency) or latency < 0.0:
            self.get_logger().warning(
                'attitude_latency %r is not a non-negative number; using 0' % latency,
                throttle_duration_sec=10.0)
            return 0.0
        return latency

    def _cull_limit(self, name: str) -> float:
        """Read a cull parameter (0 = off); a negative or non-finite value is 0 with a warning."""
        value = self.get_parameter(name).get_parameter_value().double_value
        if not math.isfinite(value) or value < 0.0:
            self.get_logger().warning(
                '%s %r is not a non-negative number; cull off' % (name, value),
                throttle_duration_sec=10.0)
            return 0.0
        return value

    def _start_timer(self, ping_rate: float) -> None:
        """(Re)create the ping timer; a non-positive interval stops pinging."""
        if self.ping_timer is not None:
            self.destroy_timer(self.ping_timer)
            self.ping_timer = None
        self.ping_rate = ping_rate if ping_rate > 0.0 else 0.0
        period = ping_rate if ping_rate > 0.0 else 1.0
        self.get_logger().debug(f'initializing timer with ping interval: {period}')
        self.ping_timer = self.create_timer(period, self.ping_callback)

    def _stop(self):
        if self.ping_timer is not None:
            self.destroy_timer(self.ping_timer)
        self.ping_timer = None
        for name in ('odom_subscription', 'truth_subscription'):
            subscription = getattr(self, name)
            if subscription is not None:
                self.destroy_subscription(subscription)
                setattr(self, name, None)

    def _release(self):
        self._stop()
        for name in ('depth_publisher', 'detections_publisher', 'ping_publisher'):
            publisher = getattr(self, name)
            if publisher is not None:
                self.destroy_publisher(publisher)
                setattr(self, name, None)
        if self.tide_subscription is not None:
            self.destroy_subscription(self.tide_subscription)
            self.tide_subscription = None

    def on_deactivate(self, state):
        self._stop()
        return super().on_deactivate(state)

    def on_cleanup(self, state):
        self._release()
        return super().on_cleanup(state)

    def on_shutdown(self, state):
        self._release()
        return super().on_shutdown(state)

    # -- poses -------------------------------------------------------------------------

    def truth_callback(self, msg: GeoPoseStamped):
        """Buffer the simulator's true pose (ENU quaternion, as asv_sim's IMU)."""
        o = msg.pose.orientation
        try:
            q = quat_normalize((o.w, o.x, o.y, o.z))
        except ValueError:
            self.get_logger().warning('a truth pose with a zero quaternion was dropped',
                                      throttle_duration_sec=10.0)
            return
        p = msg.pose.position
        if not all(math.isfinite(v) for v in (p.latitude, p.longitude, p.altitude) + q):
            self.get_logger().warning('a truth pose with a non-finite value was dropped',
                                      throttle_duration_sec=10.0)
            return
        self.poses.add(Pose(Time.from_msg(msg.header.stamp).nanoseconds * 1e-9,
                            math.radians(p.latitude), math.radians(p.longitude),
                            p.altitude, q))

    def odom_callback(self, msg: Odometry):
        """Buffer the navigation pose, georeferenced through TF as the nav helper does."""
        try:
            to_earth = self.robot.tf_buffer.lookup_transform(
                'earth', msg.header.frame_id, Time())
        except Exception as e:  # noqa: B902 - tf2 raises several, all mean "not yet"
            self.get_logger().warning(
                'cannot transform %s to earth yet: %s' % (msg.header.frame_id, e),
                throttle_duration_sec=5.0)
            return
        ecef = do_transform_pose_stamped(msg.pose, to_earth).pose.position
        lat, lon, alt = marine_autonomy.wgs84.fromECEFtoLatLong(ecef.x, ecef.y, ecef.z)
        o = msg.pose.pose.orientation
        try:
            q = quat_normalize((o.w, o.x, o.y, o.z))
        except ValueError:
            q = (1.0, 0.0, 0.0, 0.0)
        self.poses.add(Pose(Time.from_msg(msg.header.stamp).nanoseconds * 1e-9,
                            lat, lon, alt, q))

    def pose_for_ping(self, now_seconds: float):
        """Return the pose the swath is laid from at this ping, or None."""
        latency = self._attitude_latency()
        wanted = now_seconds - latency
        if self.truth_subscription is not None:
            pose, how = self.poses.at(wanted)
        elif latency > 0.0:
            # The navigation path is "latest message": the newest fix at or before
            # the wanted time, never one made up between fixes.
            pose, clamped = self.poses.before(wanted)
            how = 'clamped' if clamped else 'latest'
        else:
            pose, how = self.poses.latest(), 'latest'
        if pose is None:
            self.stats['no_pose'] += 1
            return None
        if how == 'clamped' and latency > 0.0:
            self.stats['latency_clamped'] += 1
            self.get_logger().warning(
                'attitude_latency %.3f s reaches further back than the %d buffered poses; '
                'using the oldest' % (latency, len(self.poses)), throttle_duration_sec=10.0)
        elif how == 'extrapolated':
            self.stats['extrapolated'] += 1
        return pose

    # -- the ping -------------------------------------------------------------------------

    def ping_callback(self):
        if self.depth_publisher is None or not self.depth_publisher.is_activated:
            return

        grid_file = self.get_parameter('grid_file').get_parameter_value().string_value
        if grid_file != self.grid_file:
            self.grid_file = grid_file
            self.get_logger().debug(f'opening grid_file: {grid_file}')
            self.bathy = BathyGrid(grid_file)

        ping_rate = self.get_parameter('ping_interval').get_parameter_value().double_value
        if ping_rate != self.ping_rate:
            self._start_timer(ping_rate)
        if self.ping_rate <= 0.0:
            return

        now = self.get_clock().now()
        pose = self.pose_for_ping(now.nanoseconds * 1e-9)
        if pose is None:
            return
        self.ping(pose, now)

    def ping(self, pose: Pose, now: Time) -> bool:
        """Lay the swath from ``pose``, stamp it ``now``, publish; True when a ping went out."""
        swath_angle = self.get_parameter('swath_angle').get_parameter_value().double_value
        beam_count = self.get_parameter('beam_count').get_parameter_value().integer_value
        if beam_count < 1:
            self.get_logger().warning(
                'beam_count %r is not at least 1; using 120' % (beam_count,),
                throttle_duration_sec=10.0)
            beam_count = 120
        spacing = self.get_parameter('beam_spacing').get_parameter_value().string_value
        if spacing not in BEAM_SPACINGS:
            self.get_logger().warning(
                'beam_spacing %r is not one of %s; using across' % (spacing, BEAM_SPACINGS),
                throttle_duration_sec=10.0)
            spacing = 'across'
        frame_id = self.get_parameter('sonar_frame_id').get_parameter_value().string_value
        beamwidth = self.get_parameter('rx_beamwidth_deg').get_parameter_value().double_value
        if not (math.isfinite(beamwidth) and beamwidth > 0.0):
            self.get_logger().warning(
                'rx_beamwidth_deg %r is not a positive number; using 1.0' % (beamwidth,),
                throttle_duration_sec=10.0)
            beamwidth = 1.0

        lat_deg = math.degrees(pose.lat)
        lon_deg = math.degrees(pose.lon)
        chart_depth = self.bathy.getDepthAtLatLon(lat_deg, lon_deg)
        # No ping over a cell with no data, or one the tide leaves dry. A cell above MLLW
        # (chart_depth < 0, intertidal) under enough tide is water like any other: the
        # beams already use the same chart depth + tide, and so does asv_sim's grounding,
        # so a boat there at high water used to run silent (the kids found it, 2026-10-23).
        # A tide that is not a finite number (NaN from a bad source) pings nothing, as before.
        if (chart_depth is None or not math.isfinite(self.tide_level)
                or chart_depth + self.tide_level <= 0):
            return False
        # Actual water depth = chart depth (MLLW) + tide above MLLW
        depth = float(chart_depth) + self.tide_level
        depth_msg = Float32()
        depth_msg.data = depth
        self.depth_publisher.publish(depth_msg)

        # Grid positions of the sonar and of one metre east and north of it: the
        # footprints are placed on this local linear frame, two geodesic solves per
        # ping instead of one per beam (and per iteration).
        x0, y0 = self.bathy.getXY(lat_deg, lon_deg)
        east = marine_autonomy.geodesic.direct(pose.lon, pose.lat, math.radians(90.0), 1.0)
        north = marine_autonomy.geodesic.direct(pose.lon, pose.lat, 0.0, 1.0)
        xe, ye = self.bathy.getXY(math.degrees(east[1]), math.degrees(east[0]))
        xn, yn = self.bathy.getXY(math.degrees(north[1]), math.degrees(north[0]))
        ex, ey = xe - x0, ye - y0
        nx, ny = xn - x0, yn - y0
        tide = self.tide_level
        bathy = self.bathy

        def water_depth(e, n):
            return bathy.getWaterDepth(x0 + e * ex + n * nx, y0 + e * ey + n * ny, tide)

        angles = beam_angles(swath_angle, beam_count, spacing)
        # Both culls are read every ping (live) and off at 0: a beam past max_range
        # metres along its ray, or steeper than max_incidence_deg from the vertical
        # after the attitude, is not published (a near-horizontal beam otherwise
        # lands a sounding hundreds of metres out).
        soundings, up, dry, far, oblique = cast_swath(
            angles, pose.q, depth, water_depth,
            max_range=self._cull_limit('max_range'),
            max_incidence=math.radians(self._cull_limit('max_incidence_deg')))
        self.stats['beams_up'] += up
        self.stats['beams_dry'] += dry
        self.stats['beams_far'] += far
        self.stats['beams_oblique'] += oblique
        self.stats['pings'] += 1

        header = Header()
        header.frame_id = frame_id
        header.stamp = now.to_msg()
        # Sonar frame: x forward, y starboard, z down; the beam's own angle and range.
        points = [(0.0, s.range_m * math.sin(s.angle), s.range_m * math.cos(s.angle))
                  for s in soundings]
        self.ping_publisher.publish(point_cloud2.create_cloud(header, POINT_FIELDS, points))

        detections = SonarDetections()
        detections.header = header
        detections.ping_info.frequency = self.frequency
        detections.ping_info.sound_speed = self.sound_speed
        # one across-track beam width per published beam (radians): the projector's error
        # model takes a generic device value, and warns, when the array is empty
        detections.ping_info.rx_beamwidths = [math.radians(beamwidth)] * len(soundings)
        for s in soundings:
            detections.two_way_travel_times.append(2.0 * s.range_m / self.sound_speed)
            detections.flags.append(DetectionFlag(flag=DetectionFlag.DETECT_OK))
            detections.rx_angles.append(s.angle)
            detections.intensities.append(1.0)
        self.detections_publisher.publish(detections)
        return True


def main(args=None):
    rclpy.init()
    executor = SingleThreadedExecutor()
    sim = SonarSim('mbes_sim')
    executor.add_node(sim)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
