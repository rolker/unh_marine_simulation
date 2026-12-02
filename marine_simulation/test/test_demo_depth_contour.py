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
Tests of the demo's depth contour node, ``scripts/demo_depth_contour.py``.

The node runs in-process on a private ROS domain (never the live demo's) on a synthetic grid,
with its publisher replaced by a recorder and a fake clock; the tide is fed to its
subscription's callback. The core is ``test_depth_contour.py``'s, the launch wiring
``test_demo_boats_launch.py``'s.
"""

import importlib.util
import os
import pathlib

from marine_simulation import depth_contour as dc
import numpy as np
import pytest

try:
    import rclpy
    from rclpy.parameter import Parameter
    from std_msgs.msg import Float64
    from visualization_msgs.msg import Marker
    HAVE_ROS = True
except ImportError:             # pragma: no cover - the ROS tests are skipped without ROS
    HAVE_ROS = False

needs_ros = pytest.mark.skipif(not HAVE_ROS, reason='ROS 2 is not sourced')

PACKAGE = pathlib.Path(__file__).resolve().parents[1]
SCRIPT = PACKAGE / 'scripts' / 'demo_depth_contour.py'


def _load():
    spec = importlib.util.spec_from_file_location('demo_depth_contour_under_test', SCRIPT)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _grid():
    """Return a grid with the shore to the west: depth = 0.1 * east, east from -100 m."""
    x = -100.0 + np.arange(201)
    return dc.DepthGrid(np.tile(0.1 * x, (201, 1)), -100.0, -100.0, 1.0)


class Clock:

    def __init__(self, now=1000.0):
        self.now = now

    def __call__(self):
        return self.now


class FakePublisher:

    def __init__(self, topic):
        self.topic_name = topic
        self.sent = []

    def publish(self, msg):
        self.sent.append(msg)


@pytest.fixture
def ros(monkeypatch):
    if not HAVE_ROS:
        pytest.skip('ROS 2 is not sourced')
    # 101..200: never a live demo's domain (run_demo.sh uses 42)
    monkeypatch.setenv('ROS_DOMAIN_ID', str(101 + os.getpid() % 100))
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    created = []

    def start(*params, grid=True):
        args = ['--ros-args', '-r', '__ns:=/demo']
        for p in params:
            args += ['-p', p]
        rclpy.init(args=args)
        module = _load()
        clock = Clock()
        node = module.DemoDepthContour(clock=clock, grid=_grid() if grid else None)
        created.append(node)
        node.real_pub = node.pub
        node.pub = FakePublisher(node.real_pub.topic_name)
        return module, node, clock
    yield start
    for node in created:
        node.destroy_node()
    rclpy.try_shutdown()


def _tide(node, value):
    (sub,) = [s for s in node.subscriptions if s.topic_name == dc.TIDE_TOPIC]
    sub.callback(Float64(data=value))


def _east(msg):
    return float(np.mean([p.x for p in msg.markers[0].points]))


@needs_ros
def test_the_node_reads_the_tide_and_publishes_a_latched_marker_array(ros):
    from rclpy.qos import DurabilityPolicy, ReliabilityPolicy
    module, node, clock = ros()
    assert node.get_fully_qualified_name() == '/demo/demo_depth_contour'
    assert [s.topic_name for s in node.subscriptions] == ['/asv_sim/environment/tide_level']
    assert node.real_pub.topic_name == '/demo/depth_contour'
    assert node.real_pub.qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL
    assert node.real_pub.qos_profile.reliability == ReliabilityPolicy.RELIABLE


@needs_ros
def test_nothing_before_the_tide_then_one_line_list_in_demo_survey(ros):
    module, node, clock = ros()
    node.tick()
    assert node.pub.sent == []
    _tide(node, 0.0)
    node.tick()
    (msg,) = node.pub.sent
    (marker,) = msg.markers
    assert marker.header.frame_id == 'demo_survey'
    assert (marker.ns, marker.id) == ('depth_contour', 0)
    assert marker.type == Marker.LINE_LIST and marker.action == Marker.ADD
    assert marker.pose.orientation.w == 1.0
    assert marker.scale.x == pytest.approx(dc.Params().line_width)
    assert (marker.color.r, marker.color.g, marker.color.b, marker.color.a) == \
        pytest.approx(dc.Params().color)
    assert marker.lifetime.sec == 0 and marker.lifetime.nanosec == 0     # forever
    assert len(marker.points) % 2 == 0 and marker.points
    # 1 m of water at tide 0 is the 1 m grid depth: east = 10 m
    assert all(p.x == pytest.approx(10.0) and p.z == 0.0 for p in marker.points)


@needs_ros
def test_the_line_follows_the_tide_past_the_threshold_only(ros):
    module, node, clock = ros('min_tide_change_m:=0.05', 'min_period_s:=1.0',
                              'max_period_s:=30.0')
    _tide(node, 0.0)
    node.tick()
    clock.now += 2.0
    _tide(node, 0.04)
    node.tick()
    assert len(node.pub.sent) == 1
    _tide(node, 1.0)                     # rising: 1 m of water is now at grid depth 0
    node.tick()
    assert len(node.pub.sent) == 2
    assert _east(node.pub.sent[-1]) == pytest.approx(0.0)
    assert _east(node.pub.sent[-1]) < _east(node.pub.sent[0])     # toward the shore
    clock.now += 0.5
    _tide(node, 3.0)                     # a jump within min_period_s waits ...
    node.tick()
    assert len(node.pub.sent) == 2
    clock.now += 0.5
    node.tick()                          # ... and is drawn as soon as it is allowed
    assert len(node.pub.sent) == 3
    assert _east(node.pub.sent[-1]) == pytest.approx(-20.0)
    clock.now += 30.0
    node.tick()                          # a still tide: republished every max_period_s
    assert len(node.pub.sent) == 4


@needs_ros
def test_no_line_is_a_delete_and_so_is_switching_off(ros):
    module, node, clock = ros()
    _tide(node, -20.0)                   # 21 m of grid depth: deeper than the grid
    node.tick()
    (marker,) = node.pub.sent[-1].markers
    assert marker.action == Marker.DELETE and (marker.ns, marker.id) == ('depth_contour', 0)
    _tide(node, 0.0)
    clock.now += 2.0
    node.tick()
    assert node.pub.sent[-1].markers[0].action == Marker.ADD
    result = node.set_parameters([Parameter('enabled', value=False)])
    assert result[0].successful
    node.tick()
    node.tick()
    assert node.pub.sent[-1].markers[0].action == Marker.DELETE
    assert len(node.pub.sent) == 3       # once
    node.set_parameters([Parameter('enabled', value=True)])
    node.tick()
    assert node.pub.sent[-1].markers[0].action == Marker.ADD


@needs_ros
def test_a_live_change_is_validated_and_drawn_at_once(ros):
    module, node, clock = ros()
    _tide(node, 0.0)
    node.tick()
    result = node.set_parameters([Parameter('contour_depth_m', value=2)])
    assert result[0].successful
    node.tick()
    assert len(node.pub.sent) == 2 and _east(node.pub.sent[-1]) == pytest.approx(20.0)
    result = node.set_parameters([Parameter('color', value=[1.0, 0.0, 0.0])])
    assert not result[0].successful and 'color' in result[0].reason
    result = node.set_parameters([Parameter('grid_file', value='/elsewhere.tif')])
    assert not result[0].successful            # read only
    assert node.policy.params.contour_depth_m == 2.0


@needs_ros
def test_the_grid_and_target_are_required(ros):
    with pytest.raises(ValueError, match='grid_file and target_file'):
        ros(grid=False)
