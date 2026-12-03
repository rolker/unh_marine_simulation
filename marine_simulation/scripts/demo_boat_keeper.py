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
Put a demo boat back at its start when it strays off the part of the map the audience sees.

The Ocean Discovery Day boats are fast and driven by children: one that is sent out of the
harbour at full throttle leaves the map CAMP shows and is lost to its driver. This node
watches every boat's navigation fix and, when a boat has been outside the allowed region for
``grace_s`` seconds, publishes ``true`` on the boat's ``sim_reset`` topic, which ``asv_sim``
answers by placing the boat at its roster start pose, at rest, with any pending command
dropped (``asv_sim.sim_platform.Platform.reset_callback``). The start pose stays the roster's,
so there is one place that holds it.

The region is the target survey area of the CAMP file the scorer uses, grown by ``margin_m``
metres: the survey box plus the water around it, which is about what one screen shows.
Distances are computed in a local metric frame, an equirectangular projection about the
centroid of the area: a few kilometres across at 43 degrees north, the error of that is well
under a metre, far below the margin. A file holding several areas allows the union of them.

    ros2 run marine_simulation demo_boat_keeper.py --ros-args -p margin_m:=400.0

Hysteresis: a fix outside the region starts a clock; the reset is sent only once the boat has
been outside continuously for ``grace_s``, so a fast boat that clips the edge and turns back
is left alone. After a reset the boat is ignored for ``cooldown_s``, long enough for its
navigation to report the start pose, so one excursion is one reset. A fix older than
``stale_s`` is not evidence of anything: the boat is neither inside nor outside, and the
node warns once that the fixes stopped.

The region and the hysteresis are plain classes with no ROS import (``Region``, ``Keeper``),
tested without a graph by ``test/test_demo_boat_keeper.py``, which loads this script by
path. The CAMP file is parsed by ``marine_simulation.survey_area``, the same module the
scorer's publisher uses, so the keeper and the scorer read one file in one way.
"""
import math
import os
import sys
from typing import Any, Dict, List, Optional, Sequence, Tuple

from marine_simulation import survey_area

NODE_NAME = 'demo_boat_keeper'
DEFAULT_MARGIN_M = 400.0
DEFAULT_GRACE_S = 3.0
DEFAULT_COOLDOWN_S = 5.0
DEFAULT_STALE_S = 5.0
DEFAULT_RESET_TOPIC_TEMPLATE = '/asv_sim/{name}/sim_reset'
DEFAULT_POSITION_TOPIC_TEMPLATE = '/{name}/sensors/nav/position'
TICK_S = 0.25
# Metres per degree of latitude (WGS84 mean); longitude scales by cos(latitude).
METRES_PER_DEGREE = 111320.0
# A region smaller than this is a file that holds no survey box worth guarding.
MIN_AREA_M2 = 100.0

LatLon = Tuple[float, float]
XY = Tuple[float, float]


class KeeperError(Exception):
    """The keeper cannot run on its inputs."""


def load_polygons(path: str) -> List[List[LatLon]]:
    """Return every survey area of the CAMP file as a list of (lat, lon) rings."""
    try:
        areas = survey_area.load_survey_areas(path)
    except survey_area.SurveyAreaFileError as error:
        raise KeeperError(str(error)) from None
    if not areas:
        raise KeeperError('%s holds no survey area' % path)
    return [list(points) for _, points in areas]


class Region:
    """One or more polygons grown by a margin, in a local metric frame."""

    def __init__(self, polygons: Sequence[Sequence[LatLon]], margin_m: float):
        if not math.isfinite(margin_m) or margin_m < 0.0:
            raise KeeperError('margin_m must be a finite number of metres >= 0, got %r'
                              % (margin_m,))
        vertices = [p for polygon in polygons for p in polygon]
        if len(vertices) < 3:
            raise KeeperError('the region needs at least three vertices')
        for lat, lon in vertices:
            if not (math.isfinite(lat) and math.isfinite(lon)
                    and -90.0 <= lat <= 90.0 and -180.0 <= lon <= 180.0):
                raise KeeperError('vertex (%r, %r) is not a position' % (lat, lon))
        self.lat0 = sum(lat for lat, _ in vertices) / len(vertices)
        self.lon0 = sum(lon for _, lon in vertices) / len(vertices)
        self._kx = METRES_PER_DEGREE * math.cos(math.radians(self.lat0))
        self._ky = METRES_PER_DEGREE
        self.margin_m = float(margin_m)
        self.polygons: List[List[XY]] = []
        for polygon in polygons:
            ring = [self.to_xy(lat, lon) for lat, lon in polygon]
            if len(ring) >= 2 and ring[0] == ring[-1]:
                ring.pop()
            if len(ring) < 3 or abs(_signed_area(ring)) < MIN_AREA_M2:
                raise KeeperError('a survey area is degenerate (fewer than three distinct '
                                  'vertices, or under %g m2)' % MIN_AREA_M2)
            self.polygons.append(ring)

    def to_xy(self, lat: float, lon: float) -> XY:
        """Return metres east and north of the centroid."""
        return ((lon - self.lon0) * self._kx, (lat - self.lat0) * self._ky)

    def distance_outside(self, lat: float, lon: float) -> float:
        """Return how far beyond the grown region a position is; 0 when it is allowed."""
        point = self.to_xy(lat, lon)
        best = math.inf
        for ring in self.polygons:
            if _inside(point, ring):
                return 0.0
            best = min(best, _distance_to_ring(point, ring))
        return max(0.0, best - self.margin_m)


def _signed_area(ring: Sequence[XY]) -> float:
    total = 0.0
    for i, (x0, y0) in enumerate(ring):
        x1, y1 = ring[(i + 1) % len(ring)]
        total += x0 * y1 - x1 * y0
    return total / 2.0


def _inside(point: XY, ring: Sequence[XY]) -> bool:
    """Even-odd rule; a point on an edge counts as inside through the distance test."""
    x, y = point
    inside = False
    for i, (x0, y0) in enumerate(ring):
        x1, y1 = ring[(i + 1) % len(ring)]
        if (y0 > y) != (y1 > y):
            cross = x0 + (y - y0) * (x1 - x0) / (y1 - y0)
            if x < cross:
                inside = not inside
    return inside


def _distance_to_ring(point: XY, ring: Sequence[XY]) -> float:
    x, y = point
    best = math.inf
    for i, (x0, y0) in enumerate(ring):
        x1, y1 = ring[(i + 1) % len(ring)]
        dx, dy = x1 - x0, y1 - y0
        length2 = dx * dx + dy * dy
        if length2 == 0.0:
            t = 0.0
        else:
            t = max(0.0, min(1.0, ((x - x0) * dx + (y - y0) * dy) / length2))
        best = min(best, math.hypot(x - (x0 + t * dx), y - (y0 + t * dy)))
    return best


class Keeper:
    """
    The decision logic: which boats to reset now.

    Pure: times are given by the caller (seconds on any monotonic clock), so the tests drive
    it without ROS. ``fix`` records a boat's position; ``tick`` returns the boats to reset
    and the warnings to log.
    """

    def __init__(self, region: Region, boats: Sequence[str], grace_s: float = DEFAULT_GRACE_S,
                 cooldown_s: float = DEFAULT_COOLDOWN_S, stale_s: float = DEFAULT_STALE_S):
        for name, value in (('grace_s', grace_s), ('cooldown_s', cooldown_s),
                            ('stale_s', stale_s)):
            if not math.isfinite(value) or value < 0.0:
                raise KeeperError('%s must be a finite number of seconds >= 0, got %r'
                                  % (name, value))
        if not boats or len(set(boats)) != len(boats) or any(not b for b in boats):
            raise KeeperError('boats must be a non-empty list of distinct names, got %r'
                              % (list(boats),))
        self.region = region
        self.boats = list(boats)
        self.grace_s = grace_s
        self.cooldown_s = cooldown_s
        self.stale_s = stale_s
        self._fix: Dict[str, Tuple[float, float]] = {}        # name -> (time, metres outside)
        self._outside_since: Dict[str, Optional[float]] = dict.fromkeys(boats, None)
        self._reset_at: Dict[str, Optional[float]] = dict.fromkeys(boats, None)
        self._stale_warned: Dict[str, bool] = dict.fromkeys(boats, False)

    def fix(self, name: str, lat: float, lon: float, now: float) -> None:
        """Record a navigation fix of ``name`` taken at ``now``."""
        if name not in self._outside_since:
            raise KeeperError('fix for an unknown boat %r' % name)
        if not (math.isfinite(lat) and math.isfinite(lon)):
            return
        self._fix[name] = (now, self.region.distance_outside(lat, lon))

    def tick(self, now: float) -> Tuple[List[Tuple[str, float]], List[str]]:
        """Return ``([(boat, metres outside), ...], [warning, ...])`` for the time ``now``."""
        resets: List[Tuple[str, float]] = []
        warnings: List[str] = []
        for name in self.boats:
            fix = self._fix.get(name)
            fresh = fix is not None and now - fix[0] <= self.stale_s
            if not fresh:
                self._outside_since[name] = None
                if fix is not None and not self._stale_warned[name]:
                    self._stale_warned[name] = True
                    warnings.append('%s: no navigation fix for %.0f s; the keeper cannot see '
                                    'it' % (name, now - fix[0]))
                continue
            self._stale_warned[name] = False
            reset_at = self._reset_at[name]
            if reset_at is not None and now - reset_at < self.cooldown_s:
                self._outside_since[name] = None
                continue
            outside = fix[1]
            if outside <= 0.0:
                self._outside_since[name] = None
                continue
            since = self._outside_since[name]
            if since is None:
                self._outside_since[name] = since = now
            if now - since >= self.grace_s:
                resets.append((name, outside))
                self._reset_at[name] = now
                self._outside_since[name] = None
        return resets, warnings


def default_target_file() -> str:
    """Return the installed demo polygon, or '' when the package is not installed."""
    return survey_area.default_file()


def default_roster_file() -> str:
    """Return the installed roster, or '' when the package is not installed."""
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory('marine_simulation'), 'config',
                            'demo_roster.yaml')
    except Exception:  # noqa: B902 (package not found: boats is then required)
        return ''


def roster_boats(roster_file: str) -> List[str]:
    """Return the boat names of the roster file, in roster order."""
    from marine_simulation.roster import load_roster
    try:
        return [b.name for b in load_roster(roster_file)]
    except (OSError, ValueError) as error:
        raise KeeperError('cannot read the roster %s: %s' % (roster_file, error)) from None


def make_node(args: Optional[Sequence[str]] = None) -> Any:
    """
    Create the node and read its parameters; raise ``KeeperError`` when they are refused.

    The node is destroyed before raising. Returns the node, which the caller spins.
    """
    import rclpy
    from rcl_interfaces.msg import ParameterDescriptor
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import NavSatFix
    from std_msgs.msg import Bool

    if not rclpy.ok():
        rclpy.init(args=args)
    node = Node(NODE_NAME)
    try:
        def param(name, default, text):
            return node.declare_parameter(name, default, ParameterDescriptor(
                description=text)).value

        target_file = param('target_file', default_target_file(),
                            'Saved CAMP .json whose survey areas, grown by margin_m, are '
                            'where the boats may be.')
        roster_file = param('roster_file', default_roster_file(),
                            'Boat roster; its names are the default of boats.')
        boats = param('boats', [''], 'Boats to keep (default: every boat of the roster).')
        margin_m = param('margin_m', DEFAULT_MARGIN_M,
                         'Metres around the survey area a boat may wander.')
        grace_s = param('grace_s', DEFAULT_GRACE_S,
                        'Seconds a boat must be outside before it is reset.')
        cooldown_s = param('cooldown_s', DEFAULT_COOLDOWN_S,
                           'Seconds after a reset during which the boat is left alone.')
        stale_s = param('stale_s', DEFAULT_STALE_S,
                        'A fix older than this is no evidence of where the boat is.')
        reset_template = param('reset_topic_template', DEFAULT_RESET_TOPIC_TEMPLATE,
                               'Reset topic per boat; {name} is the boat.')
        position_template = param('position_topic_template',
                                  DEFAULT_POSITION_TOPIC_TEMPLATE,
                                  'NavSatFix topic per boat; {name} is the boat.')
        boats = [b for b in boats if b]
        if not boats:
            if not roster_file:
                raise KeeperError('no boats given and no roster file to take them from')
            boats = roster_boats(roster_file)
        for template in (reset_template, position_template):
            if '{name}' not in template:
                raise KeeperError('topic template %r has no {name}' % template)
        if not target_file:
            raise KeeperError("the 'target_file' parameter is empty and the package's own "
                              'polygon is not installed')
        region = Region(load_polygons(os.path.expanduser(target_file)), margin_m)
        keeper = Keeper(region, boats, grace_s, cooldown_s, stale_s)
    except Exception:
        node.destroy_node()
        raise

    clock = node.get_clock()

    def now() -> float:
        return clock.now().nanoseconds * 1e-9

    publishers = {}
    for name in boats:
        publishers[name] = node.create_publisher(Bool, reset_template.format(name=name), 5)

        def on_fix(msg, name=name):
            keeper.fix(name, msg.latitude, msg.longitude, now())

        node.create_subscription(NavSatFix, position_template.format(name=name), on_fix,
                                 qos_profile_sensor_data)

    def on_tick():
        resets, warnings = keeper.tick(now())
        for warning in warnings:
            node.get_logger().warning(warning)
        for name, outside in resets:
            node.get_logger().info('%s is %.0f m beyond the %.0f m margin of the survey area: '
                                   'reset to its start' % (name, outside, region.margin_m))
            publishers[name].publish(Bool(data=True))

    node.create_timer(TICK_S, on_tick)
    node.get_logger().info('keeping %s within %.0f m of the survey area of %s (grace %.1f s)'
                           % (', '.join(boats), region.margin_m, target_file, grace_s))
    node.keeper = keeper
    return node


def main(args: Optional[Sequence[str]] = None) -> int:
    """Run the node; return a non-zero exit status when the inputs are refused."""
    import rclpy
    from rclpy.executors import ExternalShutdownException

    try:
        node = make_node(args)
    except KeeperError as error:
        message = '%s: refused: %s' % (NODE_NAME, error)
        print(message, file=sys.stderr)
        rclpy.logging.get_logger(NODE_NAME).error(message)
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
