#!/usr/bin/env python3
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
Publish the target survey area(s) of a saved CAMP project file to the coverage scorer.

CAMP saves a project (File > Save) as JSON: a tree of items, where a ``SurveyArea`` item
has ``Waypoint`` children carrying ``latitude`` and ``longitude``. This node reads such
a file once, builds one ``marine_interfaces/SurveyArea`` per ``SurveyArea`` item and
publishes them latched (reliable, transient_local, depth 100), which is what
``coverage_assessment`` requires: a volatile publisher never reaches it.

    ros2 run marine_simulation publish_survey_area.py --ros-args -p file:=/path/to/file.json

The node keeps spinning after publishing: the latched samples live in the publisher, so
they stay available to a scorer
that starts later. To pick up an edited file, restart the node: the scorer replaces an
area when the same id arrives again with a newer stamp.

The file parsing lives in the importable ``marine_simulation.survey_area`` (shared with the
boat keeper) and is re-exported here; it and the message data are plain functions with no
ROS import, so they are tested without a ROS graph (``test/test_publish_survey_area.py``
loads this script by path). ``rclpy`` and the message packages are imported inside ``main``.
"""

import math
import sys
from typing import Any, List, Optional, Sequence, Tuple

from marine_simulation import survey_area

# IHO S-44 Order 1a: allowed(depth) = sqrt(a^2 + (b * depth)^2), 95 % confidence.
DEFAULT_STANDARD_NAME = 'demo'
DEFAULT_STANDARD_A = 0.5
DEFAULT_STANDARD_B = 0.013
# The scorer's survey_area subscription (coverage_assessment README): reliable,
# transient_local, depth 100. The parser caps the areas at the same number
# (survey_area.MAX_AREAS): more would silently evict the oldest for a late scorer.
QOS_DEPTH = survey_area.MAX_AREAS

# The CAMP file parser lives in marine_simulation.survey_area (shared with the boat
# keeper); these names are re-exported because the tests load this script by path.
Area = survey_area.Area
DEFAULT_FILE_NAME = survey_area.DEFAULT_FILE_NAME
MAX_AREAS = survey_area.MAX_AREAS
MAX_VERTICES = survey_area.MAX_VERTICES
SurveyAreaFileError = survey_area.SurveyAreaFileError
default_file = survey_area.default_file
load_survey_areas = survey_area.load_survey_areas
parse_survey_areas = survey_area.parse_survey_areas


def _number(value: Any, name: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise SurveyAreaFileError('%s must be a number, got %r' % (name, value))
    try:
        return float(value)
    except OverflowError:
        raise SurveyAreaFileError('%s=%r is too large' % (name, value))


def validate_standard(a: float, b: float) -> None:
    """
    Refuse a standard the scorer would read as "not set".

    ``SurveyStandard`` treats ``a = b = 0``, or a NaN, negative or infinite value, as not
    set, and nothing meets it: the scoreboard would sit at 0 % without saying why.
    """
    for name, value in (('standard_a', a), ('standard_b', b)):
        if not math.isfinite(value) or value < 0.0:
            raise SurveyAreaFileError('%s must be finite and >= 0, got %r' % (name, value))
    if a == 0.0 and b == 0.0:
        raise SurveyAreaFileError(
            'standard_a and standard_b are both 0: the scorer reads that as "not set" '
            'and nothing would meet it')


def area_ids(areas: Sequence[Area], area_id: str = '') -> List[str]:
    """
    Return the id of each area: its CAMP label, or ``area_id`` for a single-area file.

    An explicit ``area_id`` with several areas would give them all one id, so the scorer
    would keep only the last: refused.
    """
    if not area_id:
        return [label for label, _ in areas]
    if len(areas) != 1:
        raise SurveyAreaFileError(
            "'area_id' is %r but the file holds %d areas; leave it empty to use the "
            'CAMP labels' % (area_id, len(areas)))
    return [area_id]


def build_survey_areas(
        areas: Sequence[Area], ids: Sequence[str], stamp: Any, standard_name: str,
        standard_a: float, standard_b: float, priority: int) -> List[Any]:
    """Build one ``marine_interfaces/SurveyArea`` per area; ``stamp`` is a builtin Time."""
    from geographic_msgs.msg import GeoPoint
    from marine_interfaces.msg import GeoPolygon, SurveyArea, SurveyStandard

    messages = []
    for (_, vertices), area_id in zip(areas, ids):
        message = SurveyArea()
        message.id = area_id
        message.stamp = stamp
        message.polygon = GeoPolygon(
            points=[GeoPoint(latitude=lat, longitude=lon, altitude=0.0)
                    for lat, lon in vertices])
        message.standard = SurveyStandard(name=standard_name, a=standard_a, b=standard_b)
        message.priority = priority
        messages.append(message)
    return messages


def latched_qos() -> Any:
    """Return the QoS the scorer's ``survey_area`` subscription needs."""
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    return QoSProfile(
        history=HistoryPolicy.KEEP_LAST, depth=QOS_DEPTH,
        reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def make_node(args: Optional[Sequence[str]] = None) -> Any:
    """
    Create the node, read its parameters and publish the areas.

    Raises ``SurveyAreaFileError`` for anything that makes publishing wrong; the node is
    destroyed first. Returns the node, which the caller spins.
    """
    from marine_interfaces.msg import SurveyArea
    import rclpy
    from rclpy.clock import Clock, ClockType
    from rcl_interfaces.msg import ParameterDescriptor
    from rclpy.exceptions import ParameterException
    from rclpy.node import Node

    if not rclpy.ok():
        rclpy.init(args=args)
    node = Node('survey_area_publisher')
    try:
        file_path = node.declare_parameter('file', default_file()).value
        topic = node.declare_parameter('topic', 'survey_area').value
        area_id = node.declare_parameter('area_id', '').value
        priority = node.declare_parameter('priority', 0).value
        standard_name = node.declare_parameter('standard_name', DEFAULT_STANDARD_NAME).value
        # Dynamic typing so `-p standard_a:=1` (an integer) is accepted as 1.0.
        loose = ParameterDescriptor(dynamic_typing=True)
        standard_a = _number(
            node.declare_parameter('standard_a', DEFAULT_STANDARD_A, loose).value, 'standard_a')
        standard_b = _number(
            node.declare_parameter('standard_b', DEFAULT_STANDARD_B, loose).value, 'standard_b')
        if not -32768 <= priority <= 32767:
            raise SurveyAreaFileError('priority %r does not fit an int16' % priority)
        validate_standard(standard_a, standard_b)
        areas = load_survey_areas(file_path)
        ids = area_ids(areas, area_id)
        publisher = node.create_publisher(SurveyArea, topic, latched_qos())
        # Wall-clock time, not the node clock: under use_sim_time the node clock reads 0
        # until /clock arrives, and a restart after an edit would then carry a stamp the
        # scorer ignores as not newer than the one it holds for the same id.
        stamp = Clock(clock_type=ClockType.SYSTEM_TIME).now().to_msg()
        for message in build_survey_areas(
                areas, ids, stamp, standard_name, standard_a, standard_b, priority):
            publisher.publish(message)
        node.get_logger().info(
            'published %d survey area(s) %s from %s on %s' % (
                len(ids), ids, file_path, publisher.topic_name))
        # Keep a reference: a destroyed publisher takes its latched samples with it.
        node.publisher_ = publisher
    except ParameterException as error:
        node.destroy_node()
        raise SurveyAreaFileError('bad parameter: %s' % error)
    except BaseException:
        node.destroy_node()
        raise
    return node


def check_file(path: str) -> int:
    """
    Dry run: parse ``path`` as ``make_node`` would; return 0 or 2 and say why.

    The launch manager's preflight runs this (``publish_survey_area.py --check FILE``), so a
    malformed target stops the demo before anything starts instead of leaving a publisher
    node that appears in the graph and then exits.
    """
    try:
        areas = load_survey_areas(path)
        ids = area_ids(areas)
    except SurveyAreaFileError as error:
        print('publish_survey_area: refused: %s' % error, file=sys.stderr)
        return 2
    print('publish_survey_area: %s holds %d survey area(s) %s' % (path, len(ids), ids))
    return 0


def bounds_of(path: str) -> Tuple[float, float, float, float]:
    """Return ``(min_lat, min_lon, max_lat, max_lon)`` over every vertex of every area."""
    areas = load_survey_areas(path)
    lats = [lat for _, points in areas for lat, _ in points]
    lons = [lon for _, points in areas for _, lon in points]
    return min(lats), min(lons), max(lats), max(lons)


def main(args: Optional[Sequence[str]] = None) -> int:
    """Run the node; return a non-zero exit status when the inputs are refused."""
    argv = sys.argv[1:] if args is None else list(args)
    if argv[:1] == ['--bounds']:
        # For the demo: CAMP's starting view is fitted to this box (demo_support.target_bounds).
        if len(argv) != 2:
            print('usage: publish_survey_area.py --bounds FILE', file=sys.stderr)
            return 2
        try:
            print('%.9f %.9f %.9f %.9f' % bounds_of(argv[1]))
        except SurveyAreaFileError as error:
            print('publish_survey_area: refused: %s' % error, file=sys.stderr)
            return 2
        return 0
    if argv[:1] == ['--check']:
        if len(argv) != 2:
            print('usage: publish_survey_area.py --check FILE', file=sys.stderr)
            return 2
        return check_file(argv[1])
    import rclpy
    from rclpy.executors import ExternalShutdownException

    try:
        node = make_node(args)
    except SurveyAreaFileError as error:
        message = 'publish_survey_area: refused: %s' % error
        print(message, file=sys.stderr)
        rclpy.logging.get_logger('survey_area_publisher').error(message)
        if rclpy.ok():
            rclpy.shutdown()
        return 1
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
