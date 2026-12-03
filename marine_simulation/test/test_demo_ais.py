# Copyright 2026 Roland Arsenault, UNH CCOM
# All rights reserved.
#
# Software License Agreement (BSD 2-Clause Simplified License)
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions
# are met:
#
#  * Redistributions of source code must retain the above copyright
#    notice, this list of conditions and the following disclaimer.
#  * Redistributions in binary form must reproduce the above
#    copyright notice, this list of conditions and the following
#    disclaimer in the documentation and/or other materials provided
#    with the distribution.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
# "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
# LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
# FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
# COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
# INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
# BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
# LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
# CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
# LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
# ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.

"""
Tests of the demo's simulated AIS: ``marine_simulation.ais_core`` and ``scripts/demo_ais.py``.

The core tests need no ROS. The contact tests fill a real ``marine_ais_msgs/AISContact`` and
read it back the way ``ais_layer::AISLayer`` (``ais_layer.cpp``) reads it; the node tests run
the node in-process on a private ROS domain, with its publishers replaced by recorders.
"""

import importlib.util
import math
import os
import pathlib

from marine_simulation import ais_core
from marine_simulation.roster import load_roster, select_boats
import pytest

try:
    import rclpy
    from geometry_msgs.msg import Point32
    from marine_ais_msgs.msg import AISContact
    HAVE_ROS = True
except ImportError:             # pragma: no cover - the ROS tests are skipped without ROS
    HAVE_ROS = False

needs_ros = pytest.mark.skipif(not HAVE_ROS, reason='ROS 2 is not sourced')

PACKAGE = pathlib.Path(__file__).resolve().parents[1]
SCRIPT = PACKAGE / 'scripts' / 'demo_ais.py'
ROSTER = PACKAGE / 'config' / 'demo_roster.yaml'
# what ais_layer.cpp treats as an unknown variance (unknown_variance_threshold_)
LAYER_UNKNOWN_VARIANCE = 1.0e5
SEC = 1000000000
NOW = 1792679000 * SEC


@pytest.fixture
def roster():
    return load_roster(str(ROSTER))


# -- MMSIs ----------------------------------------------------------------------------------

def test_every_roster_boat_has_a_distinct_nine_digit_mmsi_that_no_real_ship_can_have(roster):
    numbers = ais_core.mmsis(roster)
    assert set(numbers) == {b.name for b in roster}
    assert len(set(numbers.values())) == len(roster)
    for value in numbers.values():
        assert len(str(value)) == 9 and str(value)[0] == '9'    # ship MIDs are 201..775
        assert str(value)[:3] not in ('970', '972', '974')      # SART, MOB, EPIRB
        assert str(value)[:2] not in ('98', '99')               # craft, aids to navigation


def test_a_boat_keeps_its_mmsi_when_a_subset_is_run(roster):
    every = ais_core.mmsis(roster)
    last = roster[-1].name
    subset = select_boats(roster, last)
    assert ais_core.mmsis(subset) == {last: every[last]}
    assert every[last] == ais_core.DEMO_MMSI_BASE + len(roster)


@pytest.mark.parametrize('index', [-1, ais_core.MAX_BOATS, 1.0, True, '0'])
def test_a_bad_roster_index_gets_no_mmsi(index):
    with pytest.raises(ValueError):
        ais_core.mmsi(index)


def test_the_same_boat_twice_is_refused(roster):
    with pytest.raises(ValueError, match='twice'):
        ais_core.mmsis([roster[0], roster[0]])


def test_the_topics_are_the_boats_own_and_absolute():
    assert ais_core.contacts_topic('bluefin') == '/bluefin/ais/contacts'
    assert ais_core.POSITION_TOPIC % 'b' == '/b/sensors/nav/position'
    assert ais_core.ORIENTATION_TOPIC % 'b' == '/b/sensors/nav/orientation'
    assert ais_core.VELOCITY_TOPIC % 'b' == '/b/sensors/nav/velocity'


def test_a_report_goes_to_every_other_boat_and_never_back_to_its_sender():
    names = ['a', 'b', 'c', 'd']
    for name in names:
        assert ais_core.recipients(names, name) == [n for n in names if n != name]
    assert ais_core.recipients(['a'], 'a') == []


# -- the hull -------------------------------------------------------------------------------

def test_the_footprint_is_the_35_by_15_hull_about_its_centre_in_body_axes():
    points = ais_core.body_footprint(35.0, 15.0)
    assert points == [(17.5, 7.5), (-17.5, 7.5), (-17.5, -7.5), (17.5, -7.5)]


def test_the_ais_dimensions_add_up_to_the_hull():
    assert ais_core.static_dimensions(35.0, 15.0) == (18, 17, 8, 7)
    assert ais_core.static_dimensions(30.0, 10.0) == (15, 15, 5, 5)


@pytest.mark.parametrize('length, beam', [(0.0, 15.0), (35.0, -1.0), (math.nan, 15.0),
                                          ('35', 15.0), (35.0, 200.0)])
def test_a_hull_that_is_not_one_is_refused(length, beam):
    with pytest.raises(ValueError):
        ais_core.static_dimensions(length, beam)


# -- the report -----------------------------------------------------------------------------

def _fix(age=0.1, lat=43.073, lon=-70.714):
    return (NOW - int(age * SEC), lat, lon)


def test_no_fix_or_a_stale_one_is_no_report():
    assert ais_core.build_report('a', 1, NOW, None) is None
    assert ais_core.build_report('a', 1, NOW, _fix(ais_core.MAX_FIX_AGE_S + 0.5)) is None
    assert ais_core.build_report('a', 1, NOW, _fix(3.0), max_fix_age_s=2.0) is None
    assert ais_core.build_report('a', 1, NOW, _fix(lat=math.nan)) is None
    assert ais_core.build_report('a', 1, NOW, (0, 43.0, -70.0)) is None


def test_the_report_is_stamped_with_the_fix_not_with_now():
    report = ais_core.build_report('a', 7, NOW, _fix(1.5))
    assert report.stamp_ns == NOW - int(1.5 * SEC)
    assert (report.mmsi, report.name) == (7, 'a')


def test_a_stale_or_broken_velocity_or_heading_is_reported_unknown():
    stale = NOW - int((ais_core.MAX_FIX_AGE_S + 1.0) * SEC)
    report = ais_core.build_report('a', 1, NOW, _fix(), (stale, 5.0, 1.0), (stale, 0.3, 0.0))
    assert math.isnan(report.east) and math.isnan(report.north) and math.isnan(report.yaw)
    report = ais_core.build_report('a', 1, NOW, _fix(), (NOW, math.nan, 1.0),
                                   (NOW, math.nan, 0.0))
    assert math.isnan(report.east) and math.isnan(report.yaw)
    report = ais_core.build_report('a', 1, NOW, _fix(), (NOW, 5.0, -2.0), (NOW, 0.3, 0.1))
    assert (report.east, report.north, report.yaw, report.yaw_rate) == (5.0, -2.0, 0.3, 0.1)


def test_yaw_and_quaternion_are_enu_and_round_trip():
    for yaw in (0.0, 0.5, math.pi / 2, -2.5):
        q = ais_core.quaternion_from_yaw(yaw)
        assert ais_core.yaw_from_quaternion(*q) == pytest.approx(yaw)
    assert math.isnan(ais_core.yaw_from_quaternion(0.0, 0.0, 0.0, 0.0))


# -- the contact, as the layer reads it -----------------------------------------------------

def _contact(**report):
    values = {'mmsi': 900000002, 'name': 'clownfish', 'stamp_ns': NOW - SEC // 2,
              'latitude': 43.0729, 'longitude': -70.7135, 'east': -3.0, 'north': 9.5,
              'yaw': math.radians(72.0), 'yaw_rate': 0.05}
    values.update(report)
    contact = AISContact()
    ais_core.fill_contact(contact, ais_core.Report(**values), ais_core.body_footprint(35.0, 15.0),
                          ais_core.static_dimensions(35.0, 15.0), Point32)
    return contact


@needs_ros
def test_the_contact_carries_the_fix_time_mmsi_and_a_class_a_report():
    c = _contact()
    assert c.header.stamp.sec * SEC + c.header.stamp.nanosec == NOW - SEC // 2
    assert c.id == 900000002 and c.position_message_id == 1      # class A: max_age_class_a
    assert (c.pose.position.latitude, c.pose.position.longitude) == (43.0729, -70.7135)
    assert math.isnan(c.pose.position.altitude)                 # the layer reads it as 0
    assert c.navigational_status.status == 0                    # under way: dead reckoned


@needs_ros
def test_the_contact_velocity_is_enu_metres_per_second_known_to_the_layer():
    c = _contact()
    # ais_layer adds twist.linear straight to the position in <boat>/map_tide (x east)
    assert (c.twist.twist.linear.x, c.twist.twist.linear.y) == (-3.0, 9.5)
    assert 0.0 < c.twist.covariance[0] < LAYER_UNKNOWN_VARIANCE
    assert c.twist.covariance[0] == pytest.approx(ais_core.SPEED_SIGMA_MPS ** 2)


@needs_ros
def test_the_contact_position_and_heading_are_known_to_the_layer():
    c = _contact()
    assert 0.0 < c.covariance[0] == c.covariance[7] < LAYER_UNKNOWN_VARIANCE
    assert 0.0 < c.covariance[35] < LAYER_UNKNOWN_VARIANCE       # heading reported
    q = c.pose.orientation
    assert ais_core.yaw_from_quaternion(q.x, q.y, q.z, q.w) == pytest.approx(math.radians(72))


@needs_ros
def test_without_a_heading_the_contact_says_so_as_the_parser_does():
    c = _contact(yaw=math.nan, yaw_rate=math.nan)
    q = c.pose.orientation
    assert (q.x, q.y, q.z, q.w) == (0.0, 0.0, 0.0, 0.0)          # not the identity (east)
    assert c.covariance[35] >= LAYER_UNKNOWN_VARIANCE


@needs_ros
def test_without_a_velocity_the_contact_says_so_as_the_parser_does():
    c = _contact(east=math.nan, north=math.nan)
    assert math.isnan(c.twist.twist.linear.x) and math.isnan(c.twist.twist.linear.y)
    assert c.twist.covariance[0] >= LAYER_UNKNOWN_VARIANCE


@needs_ros
def test_the_contact_footprint_and_dimensions_are_the_hull():
    c = _contact()
    assert [(p.x, p.y) for p in c.footprint.points] == ais_core.body_footprint(35.0, 15.0)
    s = c.static_info
    assert (s.reference_to_bow_distance, s.reference_to_stern_distance,
            s.reference_to_port_distance, s.reference_to_starboard_distance) == (18, 17, 8, 7)
    assert s.name == 'CLOWNFISH'


# -- the node -------------------------------------------------------------------------------

class Recorder:

    def __init__(self):
        self.sent = []

    def publish(self, msg):
        self.sent.append(msg)


def _load(name='demo_ais'):
    spec = importlib.util.spec_from_file_location(name, SCRIPT)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.fixture
def ros(monkeypatch):
    # 101..200: never a live demo's domain (run_demo.sh uses 42)
    monkeypatch.setenv('ROS_DOMAIN_ID', str(101 + os.getpid() % 100))
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    created = []

    def start(*params):
        args = ['--ros-args']
        for p in params:
            args += ['-p', p]
        rclpy.init(args=args)
        node = _load().DemoAis()
        created.append(node)
        return node
    yield start
    for node in created:
        node.destroy_node()
    rclpy.try_shutdown()


BOATS = ['boats:=[bluefin, clownfish, urchin]', 'mmsis:=[900000001, 900000002, 900000003]']


def _navigation(node, boat, now_ns, east=4.0, north=3.0, yaw=0.6):
    from geometry_msgs.msg import TwistWithCovarianceStamped
    from sensor_msgs.msg import Imu, NavSatFix
    fix, imu, vel = NavSatFix(), Imu(), TwistWithCovarianceStamped()
    for m in (fix, imu, vel):
        m.header.stamp.sec, m.header.stamp.nanosec = now_ns // SEC, now_ns % SEC
    fix.latitude, fix.longitude = 43.07, -70.71
    q = ais_core.quaternion_from_yaw(yaw)
    imu.orientation.x, imu.orientation.y, imu.orientation.z, imu.orientation.w = q
    # the nav velocity is in body axes (x forward, y left), as asv_sim publishes it
    vel.twist.twist.linear.x = east * math.cos(yaw) + north * math.sin(yaw)
    vel.twist.twist.linear.y = -east * math.sin(yaw) + north * math.cos(yaw)
    for kind, msg in (('position', fix), ('orientation', imu), ('velocity', vel)):
        node._keeper(boat, kind)(msg)


@needs_ros
def test_the_node_subscribes_to_the_nav_topics_and_publishes_each_boats_contacts(ros):
    node = ros(*BOATS)
    subscribed = {s.topic_name for s in node.subscriptions}
    for boat in ('bluefin', 'clownfish', 'urchin'):
        for topic in (ais_core.POSITION_TOPIC, ais_core.ORIENTATION_TOPIC,
                      ais_core.VELOCITY_TOPIC):
            assert topic % boat in subscribed
        assert node.publishers_[boat].topic_name == '/%s/ais/contacts' % boat
    assert not any('truth' in t for t in subscribed)                # never the truth


@needs_ros
def test_every_boat_gets_the_others_and_never_itself(ros):
    node = ros(*BOATS)
    sent = {b: Recorder() for b in node.boats}
    node.publishers_ = sent
    now = node.get_clock().now().nanoseconds
    for boat in node.boats:
        _navigation(node, boat, now)
    node.tick()
    for boat, mmsi in zip(node.boats, node.mmsis):
        ids = sorted(c.id for c in sent[boat].sent)
        assert ids == sorted(m for m in node.mmsis if m != mmsi)


@needs_ros
def test_a_boat_without_a_fresh_fix_is_not_reported(ros):
    node = ros(*BOATS)
    sent = {b: Recorder() for b in node.boats}
    node.publishers_ = sent
    now = node.get_clock().now().nanoseconds
    _navigation(node, 'bluefin', now)
    _navigation(node, 'clownfish', now - int((ais_core.MAX_FIX_AGE_S + 1.0) * SEC))
    node.tick()                                             # urchin has never published
    assert [c.id for c in sent['urchin'].sent] == [900000001]
    assert [c.id for c in sent['clownfish'].sent] == [900000001]
    assert sent['bluefin'].sent == []


@needs_ros
def test_the_nodes_contact_is_the_boats_navigation(ros):
    node = ros(*BOATS, 'length:=35.0', 'beam:=15.0')
    sent = {b: Recorder() for b in node.boats}
    node.publishers_ = sent
    now = node.get_clock().now().nanoseconds - SEC // 4
    _navigation(node, 'urchin', now, east=-6.0, north=2.0, yaw=-1.2)
    node.tick()
    (contact,) = sent['bluefin'].sent
    assert contact.id == 900000003
    assert contact.header.stamp.sec * SEC + contact.header.stamp.nanosec == now
    # east and north again, from the body-axes nav velocity
    assert (contact.twist.twist.linear.x, contact.twist.twist.linear.y) == \
        pytest.approx((-6.0, 2.0))
    q = contact.pose.orientation
    assert ais_core.yaw_from_quaternion(q.x, q.y, q.z, q.w) == pytest.approx(-1.2)
    assert len(contact.footprint.points) == 4
    assert contact.footprint.points[0].x == pytest.approx(17.5)


@needs_ros
def test_the_node_reports_every_two_seconds_by_default(ros):
    node = ros(*BOATS)
    assert node.timer.timer_period_ns == int(ais_core.REPORT_PERIOD_S * SEC) == 2 * SEC


@needs_ros
def test_the_report_period_is_a_parameter(ros):
    node = ros(*BOATS, 'report_period:=5.0')
    assert node.timer.timer_period_ns == 5 * SEC


@needs_ros
@pytest.mark.parametrize('params, match', [
    (['boats:=[a, a]', 'mmsis:=[1, 2]'], 'distinct boat names'),
    (['boats:=[a, b]', 'mmsis:=[1]'], 'one distinct MMSI'),
    (['boats:=[a, b]', 'mmsis:=[1, 1]'], 'one distinct MMSI'),
    (BOATS + ['report_period:=0.0'], 'report_period'),
    (BOATS + ['max_fix_age:=-1.0'], 'max_fix_age'),
    (BOATS + ['beam:=0.0'], 'beam'),
])
def test_bad_parameters_are_refused_at_start(ros, params, match):
    with pytest.raises(ValueError, match=match):
        ros(*params)


@pytest.mark.parametrize('yaw_deg, forward, left, east, north', [
    (0.0, 5.0, 0.0, 5.0, 0.0),          # heading east, going ahead
    (90.0, 5.0, 0.0, 0.0, 5.0),         # heading north, going ahead
    (180.0, 5.0, 0.0, -5.0, 0.0),       # heading west: ahead is west, not -east as surge
    (90.0, 0.0, 2.0, -2.0, 0.0),        # heading north, sliding to port: west
])
def test_body_velocity_turns_to_east_and_north_by_the_heading(
        yaw_deg, forward, left, east, north):
    q = ais_core.quaternion_from_yaw(math.radians(yaw_deg))
    assert ais_core.body_to_enu(*q, forward, left) == pytest.approx((east, north), abs=1e-9)


def test_a_broken_quaternion_leaves_the_velocity_unknown():
    assert all(math.isnan(v) for v in ais_core.body_to_enu(0.0, 0.0, 0.0, 0.0, 5.0, 0.0))


@needs_ros
def test_the_node_reports_ground_velocity_from_the_body_velocity(ros):
    node = ros(*BOATS)
    now = node.get_clock().now().nanoseconds
    _navigation(node, 'bluefin', now, east=-6.0, north=2.0, yaw=2.5)
    _, velocity, _ = node.samples('bluefin')
    assert velocity[1:] == pytest.approx((-6.0, 2.0))
