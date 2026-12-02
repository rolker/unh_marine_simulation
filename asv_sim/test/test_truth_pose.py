"""The per-platform truth pose: the simulator's own position and attitude.

Consumers that are part of the simulation (``mbes_sim`` lays its swath from
it) get ``geographic_msgs/GeoPoseStamped`` on ``<namespace>/sim/truth_pose``
on EVERY dynamics update, no sensor noise, stamped with the update time and
in the IMU's ENU convention (yaw counter-clockwise from east, ``euler2quat(90
deg - heading, pitch, roll)``). The navigation outputs keep their own rate and
noise: they are what the rest of the stack sees.

Built like ``test_update_rate``: the node is constructed directly and
``update()`` is called by hand, no executor spins.
"""

import math

from asv_sim import asv_sim_node
from geographic_msgs.msg import GeoPoseStamped
import pytest
import rclpy
from rclpy.parameter import Parameter
import transforms3d


@pytest.fixture
def sim(request):
    overrides = getattr(request, 'param', [])
    args = ['--ros-args', '-p', 'environment.current.speed:=0.0']
    for text in overrides:
        args += ['-p', text]
    rclpy.init(args=args)
    node = None
    try:
        node = asv_sim_node.AsvSim()
        yield node
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


def _record(platform):
    sent = []
    platform.truth_pose_publisher.publish = sent.append
    return sent


def test_the_truth_pose_goes_out_on_every_update_while_nav_is_every_divisor_th(sim):
    platform = sim.platforms[0]
    sim.set_parameters([Parameter('nav_update_divisor', value=3)])
    truth = _record(platform)
    nav = []
    platform.updateNav = lambda: nav.append(1)
    for _ in range(6):
        sim.update()
    assert len(truth) == 6 and len(nav) == 2


def test_the_truth_pose_is_the_true_state_with_no_noise(sim):
    platform = sim.platforms[0]
    sim.set_parameters([Parameter(platform.ns('sensor_noise.gps.horizontal'), value=50.0)]) \
        if sim.has_parameter(platform.ns('sensor_noise.gps.horizontal')) else None
    truth = _record(platform)
    sim.update()
    d = platform.dynamics
    d.roll, d.pitch = 0.1, -0.05          # pretend the boat is heeled and trimmed
    msg = platform.truthPose()
    assert isinstance(truth[0], GeoPoseStamped)
    assert msg.header.frame_id == platform.base_link_frame == platform.name + '/base_link'
    assert msg.header.stamp == d.last_update.to_msg()
    assert msg.pose.position.latitude == math.degrees(d.latitude)
    assert msg.pose.position.longitude == math.degrees(d.longitude)
    assert msg.pose.position.altitude == d.altitude
    q = transforms3d.taitbryan.euler2quat(math.radians(90.0) - d.heading, d.pitch, d.roll)
    assert (msg.pose.orientation.w, msg.pose.orientation.x,
            msg.pose.orientation.y, msg.pose.orientation.z) == tuple(q)
    # the same angles the IMU would publish for a noiseless sensor
    yaw, pitch, roll = transforms3d.taitbryan.quat2euler(q)
    assert (yaw, pitch, roll) == pytest.approx(
        (math.radians(90.0) - d.heading, -0.05, 0.1))


def test_the_publisher_can_be_switched_off_and_on(sim):
    platform = sim.platforms[0]
    assert platform.truth_pose_publisher is not None
    sim.set_parameters([Parameter(platform.ns('publish_truth_pose'), value=False)])
    assert platform.truth_pose_publisher is None
    sim.update()                           # nothing to publish, nothing raised
    sim.set_parameters([Parameter(platform.ns('publish_truth_pose'), value=True)])
    assert platform.truth_pose_publisher is not None
    assert platform.truth_pose_publisher.topic_name.endswith('/sim/truth_pose')


def test_the_topic_is_under_the_platform_namespace(sim):
    platform = sim.platforms[0]
    assert platform.truth_pose_publisher.topic_name == platform.namespace + '/sim/truth_pose'
