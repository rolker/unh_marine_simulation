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
The demo's tide-following depth contour: one plain node that draws the 1 m line in CAMP.

It reads the simulator's TRUTH bathymetry once (``grid_file``, the resolved ``mbes_grid_file``
the sonars sample and ``asv_sim`` grounds the boats on), cropped to the target area's bounding
box plus ``crop_margin_m`` around the ``demo_survey`` origin (the box's centre, as
``demo_cube`` puts it), and draws where the water is ``contour_depth_m`` deep NOW: the grid
depth ``contour_depth_m - tide`` (``marine_simulation.depth_contour`` says why that is the
quantity the simulator grounds on). It draws again when the tide has moved
``min_tide_change_m`` (not sooner than ``min_period_s`` after the last line, so a tide that
jumps, a whole-demo reset or a changed tide setting, shows within about a second), and every
``max_period_s`` whatever the tide.

Topics:

- in: ``/asv_sim/environment/tide_level`` (``std_msgs/Float64``, metres above MLLW). Nothing
  is drawn before the first tide.
- out: ``/demo/depth_contour`` (``visualization_msgs/MarkerArray``, reliable and transient
  local): ONE ``LINE_LIST`` marker (namespace ``depth_contour``, id 0, so every line replaces
  the last) in ``demo_survey``, ``scale.x`` = ``line_width`` metres and ``color``; a ``DELETE``
  of that marker when there is no line (or ``enabled`` is set false). CAMP makes a layer of the
  topic (``demo_support`` seeds it visible).

Parameters: ``grid_file``, ``target_file``, ``crop_margin_m`` and ``resolution_m`` (read only,
the grid is read once) and the live ones of ``depth_contour.Params``: ``enabled``,
``contour_depth_m``, ``min_tide_change_m``, ``min_period_s``, ``max_period_s``, ``simplify_m``,
``min_length_m``, ``line_width``, ``color`` (``ros2 param set /demo/demo_depth_contour ...``;
a bad value is refused with the reason and the old one kept; a change draws the line again at
once). The first line is logged with its point count and compute time, and a summary (lines
drawn, points, mean and worst compute time) every ``LOG_REPEAT_S``.
"""

import math
import time

from geometry_msgs.msg import Point
from marine_simulation import demo_cube
from marine_simulation import depth_contour as core_module
from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float64
from visualization_msgs.msg import Marker, MarkerArray

TICK_S = 0.25
# The summary of the lines drawn is logged this often.
LOG_REPEAT_S = 60.0
DEFAULT_CROP_MARGIN_M = 300.0
DEFAULT_RESOLUTION_M = 2.0          # the demo truth grid's own cell

LATCHED = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     history=HistoryPolicy.KEEP_LAST, depth=1)
# asv_sim publishes the tide reliable, volatile, keep last 5; only the latest matters here
TIDE_QOS = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                      history=HistoryPolicy.KEEP_LAST, depth=1)


def marker_array(contour, params, stamp, frame_id=core_module.FRAME) -> MarkerArray:
    """
    Return the MarkerArray of one contour: its LINE_LIST, or a DELETE when there is no line.

    ``contour`` None is the DELETE too (nothing to show: switched off).
    """
    marker = Marker()
    marker.header.frame_id = frame_id
    marker.header.stamp = stamp
    marker.ns = core_module.MARKER_NS
    marker.id = core_module.MARKER_ID
    if contour is None or not contour.lines:
        marker.action = Marker.DELETE
        return MarkerArray(markers=[marker])
    marker.type = Marker.LINE_LIST
    marker.action = Marker.ADD
    marker.pose.orientation.w = 1.0
    marker.scale.x = float(params.line_width)
    marker.color.r, marker.color.g, marker.color.b, marker.color.a = (
        float(c) for c in params.color)
    marker.points = [Point(x=float(x), y=float(y), z=0.0)
                     for x, y in core_module.line_list(contour.lines)]
    return MarkerArray(markers=[marker])


class DemoDepthContour(Node):
    """Draw where the truth grid holds ``contour_depth_m`` of water at the current tide."""

    def __init__(self, clock=time.monotonic, grid=None):
        super().__init__(core_module.NODE_NAME)
        self._monotonic = clock
        defaults = core_module.Params()
        read_only = ParameterDescriptor(read_only=True)
        grid_file = self.declare_parameter('grid_file', '', read_only).value
        target_file = self.declare_parameter('target_file', '', read_only).value
        crop_margin_m = float(self.declare_parameter(
            'crop_margin_m', DEFAULT_CROP_MARGIN_M,
            ParameterDescriptor(read_only=True, dynamic_typing=True)).value)
        resolution_m = float(self.declare_parameter(
            'resolution_m', DEFAULT_RESOLUTION_M,
            ParameterDescriptor(read_only=True, dynamic_typing=True)).value)
        for name in core_module.PARAM_NAMES:
            value = getattr(defaults, name)
            if name == 'color':
                value = list(value)
            # numbers accept an int too (ros2 param set ... contour_depth_m 2)
            self.declare_parameter(name, value, ParameterDescriptor(
                dynamic_typing=not isinstance(value, (bool, list))))
        params = core_module.params_from(
            {name: self.get_parameter(name).value for name in core_module.PARAM_NAMES})
        self.policy = core_module.RecomputePolicy(params)
        self.add_on_set_parameters_callback(self._on_set_parameters)

        if grid is None:
            if not grid_file or not target_file:
                raise ValueError('grid_file and target_file are required (the launch passes '
                                 'the resolved mbes_grid_file and the target area)')
            if not (math.isfinite(crop_margin_m) and crop_margin_m >= 0.0):
                raise ValueError('crop_margin_m must be a finite number of metres >= 0, '
                                 'got %r' % crop_margin_m)
            bounds = demo_cube.target_bounds(target_file)
            origin = demo_cube.centre(bounds)
            half_extent = max(demo_cube.half_extents_m(bounds)) + crop_margin_m
            started = time.perf_counter()
            grid = core_module.load_grid(grid_file, origin[0], origin[1], half_extent,
                                         resolution_m)
            self.get_logger().info(
                'truth grid %s: %d x %d cells of %g m, %g m around %.6f, %.6f (%s), read in '
                '%.2f s' % (grid_file, grid.depth.shape[1], grid.depth.shape[0], resolution_m,
                            half_extent, origin[0], origin[1], core_module.FRAME,
                            time.perf_counter() - started))
        self.grid = grid

        self.tide = None
        self.contour = None
        self._shown_off = False
        self._summary = {'count': 0, 'seconds': 0.0, 'worst': 0.0}
        self._summary_at = self._monotonic()
        self.create_subscription(Float64, core_module.TIDE_TOPIC, self.on_tide, TIDE_QOS)
        self.pub = self.create_publisher(MarkerArray, core_module.TOPIC, LATCHED)
        self.create_timer(TICK_S, self.tick)
        p = self.policy.params
        self.get_logger().info(
            'the %g m depth contour at the tide of %s on %s, again after %g m of tide (at most '
            'every %g s) or every %g s%s' % (
                p.contour_depth_m, core_module.TIDE_TOPIC, core_module.TOPIC,
                p.min_tide_change_m, p.min_period_s, p.max_period_s,
                '' if p.enabled else ' (off: enabled false)'))

    # -- inputs ----------------------------------------------------------------------------------

    def on_tide(self, msg):
        if math.isfinite(msg.data):
            self.tide = float(msg.data)

    def _on_set_parameters(self, parameters):
        values = {}
        for parameter in parameters:
            if parameter.name in core_module.PARAM_NAMES:
                values[parameter.name] = parameter.value
        if not values:
            return SetParametersResult(successful=True)
        try:
            params = core_module.params_from(values, self.policy.params)
        except (ValueError, TypeError) as error:
            return SetParametersResult(successful=False, reason=str(error))
        old = self.policy.params
        self.policy.params = params
        self.policy.invalidate()
        for name in sorted(values):
            if getattr(old, name) != getattr(params, name):
                self.get_logger().info('%s: %r (was %r)'
                                       % (name, getattr(params, name), getattr(old, name)))
        return SetParametersResult(successful=True)

    # -- the line --------------------------------------------------------------------------------

    def tick(self):
        now = self._monotonic()
        params = self.policy.params
        if not params.enabled:
            if not self._shown_off:
                self._shown_off = True
                self.contour = None
                self.pub.publish(marker_array(None, params, self.get_clock().now().to_msg()))
            return
        self._shown_off = False
        reason = self.policy.due(now, self.tide)
        if reason is None:
            self._log_summary(now)
            return
        tide = self.tide
        contour = core_module.compute(self.grid, tide, params)
        self.pub.publish(marker_array(contour, params, self.get_clock().now().to_msg()))
        self.policy.done(now, tide)
        self.contour = contour
        s = self._summary
        s['count'] += 1
        s['seconds'] += contour.seconds
        s['worst'] = max(s['worst'], contour.seconds)
        if reason in (core_module.REASON_FIRST, core_module.REASON_PARAMETERS):
            self.get_logger().info(self._describe(contour, reason))
        self._log_summary(now)

    def _describe(self, contour, reason):
        return ('%s line (%s): tide %.2f m above MLLW, grid depth %.2f m, %d pieces, %d points '
                '(%d before simplifying), %.1f ms' % (
                    'first' if reason == core_module.REASON_FIRST else 'new', reason,
                    contour.tide_m, contour.level_m, len(contour.lines), contour.points,
                    contour.raw_points, contour.seconds * 1e3))

    def _log_summary(self, now):
        if now - self._summary_at < LOG_REPEAT_S:
            return
        s = self._summary
        if s['count'] and self.contour is not None:
            self.get_logger().info(
                '%d lines in %g s, mean %.1f ms, worst %.1f ms; now tide %.2f m, %d points'
                % (s['count'], now - self._summary_at, s['seconds'] / s['count'] * 1e3,
                   s['worst'] * 1e3, self.contour.tide_m, self.contour.points))
        elif self.tide is None and self.policy.params.enabled:
            self.get_logger().warning('no tide yet on %s: nothing drawn'
                                      % core_module.TIDE_TOPIC)
        self._summary = {'count': 0, 'seconds': 0.0, 'worst': 0.0}
        self._summary_at = now


def main(args=None):
    rclpy.init(args=args)
    try:
        node = DemoDepthContour()
    except ValueError as error:
        print('demo_depth_contour: %s' % error, flush=True)
        rclpy.try_shutdown()
        raise SystemExit(2)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass                    # SIGINT, or the SIGTERM launch sends on shutdown
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
