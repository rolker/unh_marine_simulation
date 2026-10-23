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
The joystick watchdog of one demo boat: a plain node that decides who drives the boat.

It runs in the boat's namespace. While somebody touches the boat's pad it leaves the boat in
``manual``; when nobody has for ``idle_timeout`` seconds, or there is no pad, it publishes
``autonomous`` on ``piloting_mode`` and sends the boat's section of the target area to
``mission_manager`` as a CAMP ``SurveyPattern``; the first touch of the pad hands the boat back
at once and clears the mission. The decisions are ``marine_simulation.watchdog_core``, the
section and the plan are ``marine_simulation.survey_sections``; this file only connects them to
topics.

Topics (relative to the boat's namespace unless they start with a slash):

- in:  ``joy`` (``sensor_msgs/Joy``), ``sensors/nav/position`` (``sensor_msgs/NavSatFix``,
  where the boat is: its section starts at the corner nearest it), ``/asv_sim/collisions``
  (``asv_sim_msgs/Collision``, this boat's terrain and charted-object contacts: it is aground,
  see the recovery in ``watchdog_core``), ``marine/heartbeat``
  (``marine_interfaces/Heartbeat``, key
  ``piloting_mode``), ``marine/status/mission_tasks`` (``marine_nav_interfaces/TaskFeedback``),
  ``/survey_area`` (``marine_interfaces/SurveyArea``, reliable and transient local, the first
  area by id), and TF ``earth`` to the boat's map frame.
- out: ``piloting_mode`` and ``marine/mission_manager/command`` (``std_msgs/String``),
  ``marine/control/helm`` (``marine_interfaces/Helm``, the reverse of a recovery, given to
  ``asv_helm`` directly while the helm manager is in ``standby``), and ``demo_watchdog/state``
  (``std_msgs/String``, latched JSON: state, reason, mission state, lines done and failed, pad
  and helm mode, recoveries).

Parameters: ``boat`` (the name used in task labels), ``section_index`` and ``section_count``
(this boat's place among the boats that run), ``map_frame``, the timing ones of
``watchdog_core.Params`` and ``line_spacing``, ``edge_margin``, ``min_line_length``,
``survey_speed_knots``, ``line_heading_deg`` (NaN: the long side of the area),
``section_layout`` (``bands``: parallel bands across the lines; ``grid``: a checkerboard whose
neighbouring cells run square to each other, ``survey_sections.plan_section``), ``grid_cells``
(with ``grid``: the cell of each section index, a permutation of ``0 .. section_count - 1``, so
the boats' transits from their starts do not cross; empty, or a list for another number of
boats, is the natural order), ``grid_extend_east``, ``grid_extend_west``, ``grid_extend_north``
and ``grid_extend_south`` (with ``grid``: metres each section index's cell grows past its cuts
that way, into its neighbours, so the boats' surveys overlap; one value per section index,
``[0.0]`` or a list for another number of boats is no extension), and
``grid_file`` (a bathymetry GeoTIFF, the one the sonars sample: water at least
``min_depth_m`` deep is surveyable) and ``costmap_yaml`` (the nav2 map_server map both costmaps
read, built at ``costmap_origin_latitude``/``longitude``: its free cells ``map_clearance_m``
from an obstacle are surveyable). What they are used for is three switches:
``weight_cells_by_water`` (with ``grid``: the cuts share out surveyable water rather than the
polygon), ``clip_lines_to_water`` (each line cut back to its longest run of such water, with
``shore_margin_m`` to spare) and ``clip_lines_to_map`` (and again to the map's free cells), and
a fourth for the map alone: ``trim_line_ends_to_map`` (each line's two ends cut back off the
map's obstacles to free cells ``line_end_clearance_m`` clear, the rest of the line kept whole).
The same map, at ``free_water_clearance_m``, is where the aground recovery backs the boat out
to: every tick the node tells the core whether the boat's last position fix (no older than
``POSITION_STALE_S``) is on such a cell (``WatchdogCore.on_water``), and no lines are sent
from anywhere else; without the map or a fix the recovery reverses for its fixed time.
The demo weighs the cuts, trims the ends and clips nothing: its lines run from edge to edge of
the area (``edge_margin`` 0) less the ends on the flats and the shore, and the navigator keeps
the boat off the land and shallows they still cross. A file nothing uses is not loaded.
"""

import dataclasses
import math
import time

from marine_simulation import survey_sections
from marine_simulation import watchdog_core
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import Bool, String

TICK_SECONDS = 0.1
STATE_SECONDS = 1.0
AREA_RETRY_SECONDS = 30.0
# a mode the helm is asked for again and again is logged once a minute, a change at once
MODE_LOG_REPEAT_S = 60.0
# a position fix older than this says nothing about where the boat is (the fixes come at 10 Hz)
POSITION_STALE_S = 2.0

# The demo's values (config/demo_params.yaml sets the same; the launch may override a few).
# 60 m lines against a 150 degree swath (about 96 m wide in 13 m of water), 19.4 knots =
# 9.98 m/s (the crabbing path follower's hard upper bound on default_speed is 20.0 m/s).
SECTION_DEFAULTS = {
    'line_spacing': 60.0,
    # 0: the lines run from edge to edge of the target polygon (2026-10-22). It was 40 m,
    # the run-out that kept the slowed turn-around inside the area; the lines now cross
    # whatever the polygon takes in, and keeping the boat off it is the navigator's job
    # (the avoidance controller on the line, NavFn on the transits; demo_nav)
    'edge_margin': 0.0,
    'min_line_length': 30.0,
    'survey_speed_knots': 19.4,
    'line_heading_deg': float('nan'),
    # water this deep (MLLW) is surveyable: the grid's cuts share it out
    # (weight_cells_by_water), and with clip_lines_to_water the lines are cut back to it, with
    # shore_margin_m of such water to spare along the line at both ends; needs grid_file. The
    # costmap map's threshold (demo_costmap.DEFAULT_MIN_DEPTH_M: the 0.4 m draft at the
    # -0.35 m lowest tide, a quarter metre to spare), so the cuts weigh the water the map
    # calls free; the boats launch passes its costmap_min_depth here. 2.0 until 2026-10-22.
    'min_depth_m': 1.0,
    'shore_margin_m': 50.0,
    # with costmap_yaml, a free cell of the costmap map at least this far from an obstacle
    # is surveyable too (2-D, the map nav2 plans on): the cuts weigh it, and with
    # clip_lines_to_map the lines are cut back to it (the grid clip is 1-D along the line
    # and let a line end sit on an occupied cell, run 5 of 2026-10-21; 120 m: a 20 m/s boat
    # with a current under it coasted about 100 m past a line end, run 7)
    'map_clearance_m': 120.0,
    # with costmap_yaml and trim_line_ends_to_map, a line's ends are cut back to the first and
    # last free cells of the map this far from any occupied or caution cell (a disc, beyond
    # the map's 30 m caution band, so about 40 m from an occupied cell): with the band, room
    # to turn at the end of a 35 m hull. It was 40 m (about 70 m from occupied), which cost
    # about 1.4 km of line. Only the ends: an obstacle mid-line stays for the avoider.
    'line_end_clearance_m': 10.0,
    # with costmap_yaml, the aground recovery reverses until the boat's position is on a cell
    # of the map this far from any occupied or caution cell, and no lines are sent from
    # anywhere else (watchdog_core). 0: a free cell, which is past the map's 30 m caution
    # band, so at least 30 m from water under 1 m at MLLW: the planner plans from it at cost
    # 0 (it refuses only lethal cells and the robot radius around them, 3 m), and the whole
    # 35 m hull is over water that floats it at any tide. More would only reverse further.
    'free_water_clearance_m': 0.0,
}
# What the files above are used for. The demo's lines are the polygon's chords (no clip),
# and the grid's cuts still share out surveyable water, so each boat gets a fair share of
# what can be surveyed rather than of the polygon, which takes in land (an equal share of
# the polygon left the fourth boat one 105 m line, 2026-10-22). Their ends are trimmed off
# the map's obstacles (trim_line_ends_to_map): the avoidance controller's corridor is pinned
# to a line's ends, so an end on an obstacle cannot be avoided and a start on one fails
# NavFn's transit (2026-10-22).
SECTION_SWITCHES = {
    'clip_lines_to_water': False,
    'clip_lines_to_map': False,
    'weight_cells_by_water': True,
    'trim_line_ends_to_map': True,
}


def _parameter_value(default, value):
    """Return a ROS parameter's value as the type of its ``watchdog_core.Params`` default."""
    if isinstance(default, tuple):
        # an int list, [-1] meaning empty (a list parameter cannot be declared empty)
        return tuple(int(v) for v in value if int(v) >= 0)
    return type(default)(value)


class DemoWatchdog(Node):
    """Connect the watchdog's state machine to the boat's topics."""

    def __init__(self):
        super().__init__('demo_watchdog')
        self._last_mode_log = (None, float('-inf'))
        from marine_interfaces.msg import Heartbeat, SurveyArea
        from marine_nav_interfaces.msg import TaskFeedback
        from sensor_msgs.msg import Joy
        from sensor_msgs.msg import NavSatFix
        from tf2_ros import Buffer, TransformListener

        self.declare_parameter('boat', '')
        self.declare_parameter('map_frame', '')
        self.declare_parameter('section_index', 0)
        self.declare_parameter('section_count', 1)
        defaults = watchdog_core.Params()
        for field in dataclasses.fields(defaults):
            value = getattr(defaults, field.name)
            if isinstance(value, tuple):
                # an empty list has no parameter type: [-1] (no axis) stands for empty
                value = [int(v) for v in value] or [-1]
            self.declare_parameter(field.name, value)
        for name, value in SECTION_DEFAULTS.items():
            self.declare_parameter(name, value)
        for name, value in SECTION_SWITCHES.items():
            self.declare_parameter(name, value)
        self.declare_parameter('section_layout', 'bands')
        self.declare_parameter('grid_cells', [-1])
        for direction in survey_sections.COMPASS:
            # [0.0]: no extension (a list parameter cannot be declared empty)
            self.declare_parameter('grid_extend_' + direction, [0.0])
        self.declare_parameter('grid_file', '')
        self.declare_parameter('costmap_yaml', '')
        self.declare_parameter('costmap_origin_latitude', float('nan'))
        self.declare_parameter('costmap_origin_longitude', float('nan'))

        self.boat = self.get_parameter('boat').value
        self.map_frame = self.get_parameter('map_frame').value
        if not self.boat or not self.map_frame:
            raise ValueError("the 'boat' and 'map_frame' parameters are required")
        self.section_index = int(self.get_parameter('section_index').value)
        self.section_count = int(self.get_parameter('section_count').value)
        params = watchdog_core.Params(**{
            f.name: _parameter_value(getattr(defaults, f.name), self.get_parameter(f.name).value)
            for f in dataclasses.fields(defaults)})
        self.section_settings = {name: float(self.get_parameter(name).value)
                                 for name in SECTION_DEFAULTS}
        self.section_switches = {}
        for name in SECTION_SWITCHES:
            value = self.get_parameter(name).value
            if not isinstance(value, bool):
                raise ValueError('%s must be true or false, got %r' % (name, value))
            self.section_switches[name] = value
        self.section_layout = str(self.get_parameter('section_layout').value)
        if self.section_layout not in survey_sections.LAYOUTS:
            raise ValueError('section_layout %r is not one of %s'
                             % (self.section_layout, ', '.join(survey_sections.LAYOUTS)))
        self.cell_index = self.section_index
        cells = [int(c) for c in self.get_parameter('grid_cells').value if int(c) >= 0]
        if self.section_layout == 'grid' and len(cells) == self.section_count:
            if sorted(cells) != list(range(self.section_count)):
                raise ValueError('grid_cells %r is not a permutation of 0 to %d'
                                 % (cells, self.section_count - 1))
            self.cell_index = cells[self.section_index]
        self.grid_extend = self._grid_extension()
        self.grid_file = str(self.get_parameter('grid_file').value)
        self.depth_at = None            # loaded at the first plan (GDAL, a few seconds)
        self.costmap_yaml = str(self.get_parameter('costmap_yaml').value)
        self.costmap_origin = (float(self.get_parameter('costmap_origin_latitude').value),
                               float(self.get_parameter('costmap_origin_longitude').value))
        if self.costmap_yaml and not all(math.isfinite(v) for v in self.costmap_origin):
            raise ValueError('costmap_yaml needs costmap_origin_latitude and '
                             'costmap_origin_longitude (the origin the map was built at)')
        self.navigable_at = None        # loaded at the first plan (the map's dilation)
        self.trim_navigable_at = None   # the same map, line_end_clearance_m to spare
        self._map = None                # read_map's answer, shared by the two
        self.free_water = None          # MapClearance at free_water_clearance_m (the recovery)
        self._free_water_tried = False
        self._water_error_logged = False
        self.position_at = None         # time.monotonic() of the last position fix
        self.areas = survey_sections.AreaBook()
        self.section = None             # the section last planned whole (a resume cuts it)
        self._area_type = SurveyArea
        self._area_asked = time.monotonic()
        # a respawned node restarts its generations at 1: the nonce keeps the task ids of this
        # instance apart from those mission_manager may still report for the one before it
        self.nonce = '%x' % (time.time_ns() // 1000000 % 0xFFFFFFF)
        self.core = watchdog_core.WatchdogCore(
            params, time.monotonic(), self.make_mission,
            lambda text: self.get_logger().info(text), self.nonce)

        latched = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.mode_pub = self.create_publisher(String, 'piloting_mode', 10)
        from marine_interfaces.msg import Helm
        self._helm_type = Helm
        self.helm_pub = self.create_publisher(Helm, 'marine/control/helm', 10)
        self.command_pub = self.create_publisher(String, 'marine/mission_manager/command', 10)
        # the simulator's per-boat reset (the boat keeper's topic too): a stuck boat goes
        # back to its start; absolute, asv_sim is not in the boat's namespace
        self.reset_pub = self.create_publisher(Bool, '/asv_sim/%s/sim_reset' % self.boat, 10)
        # the whole demo's reset (the tide panel's Reset, the automatic reset): every boat is
        # back at its start and the grid is cleared, so a surveying boat starts its section over
        self.create_subscription(Bool, '/asv_sim/sim_reset', self.on_world_reset, 10)
        self.state_pub = self.create_publisher(
            String, 'demo_watchdog/state',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       reliability=ReliabilityPolicy.RELIABLE))
        self.create_subscription(Joy, 'joy', self.on_joy, 10)
        # where the boat is, so its section starts at the corner nearest it (nav2 plans the
        # transit in a window around the boat: on 2026-10-21 a far first corner was outside it)
        self.position = None
        self.create_subscription(NavSatFix, 'sensors/nav/position', self.on_position, 10)
        self.create_subscription(Heartbeat, 'marine/heartbeat', self.on_heartbeat, 10)
        self._collision_kinds = ()
        try:
            from asv_sim_msgs.msg import Collision
        except ImportError:                 # a real boat has no simulator; no recovery either
            self.get_logger().warning('asv_sim_msgs is not installed: no aground recovery')
        else:
            self._collision_kinds = (Collision.KIND_TERRAIN, Collision.KIND_OBJECT)
            self.create_subscription(Collision, '/asv_sim/collisions', self.on_collision, 10)
        self.create_subscription(TaskFeedback, 'marine/status/mission_tasks', self.on_tasks, 10)
        self._area_qos = latched
        self.area_sub = self.create_subscription(SurveyArea, '/survey_area', self.on_area, latched)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_timer(TICK_SECONDS, self.tick)
        self.create_timer(STATE_SECONDS, self.publish_state)
        self._published_changes = -1
        self.get_logger().info(
            'watchdog for %s: section %d of %d (%s, cell %d%s), idle %g s, missing-pad grace %g s'
            % (self.boat, self.section_index + 1, self.section_count, self.section_layout,
               self.cell_index + 1,
               ''.join(', %g m %s' % (m, d) for d, m in (self.grid_extend or {}).items()),
               params.idle_timeout, params.missing_pad_grace))
        self.get_logger().info(self.describe_lines())

    # -- the mission ---------------------------------------------------------------------------

    def make_mission(self, generation, nonce='', lines=None):
        """
        Return ``(command, set task id, [line task ids])`` for this boat's section.

        ``lines`` ``None`` plans the whole section afresh (from the corner nearest the boat)
        and keeps it; a list of line numbers of that section sends only those (a resume after
        a recovery, ``watchdog_core``), as planned then. Anything that goes wrong in planning
        (a malformed polygon included, or a resume with no section planned) is a
        ``ValueError``, which the core reads as "nothing to survey" (for a resume: send the
        whole section instead); an exception of another kind would end the spin and a respawn
        would repeat it.
        """
        try:
            if lines is not None:
                return self._resume_mission(generation, nonce, lines)
            return self._make_mission(generation, nonce)
        except ValueError:
            raise
        except Exception as error:
            raise ValueError('the area cannot be planned: %s: %s'
                             % (type(error).__name__, error)) from None

    def weights_cells(self):
        """Return whether the section planner weighs the grid's cuts by surveyable water."""
        return self.section_layout == 'grid' and self.section_switches['weight_cells_by_water']

    def _grid_extension(self):
        """
        Return this section's ``grid_extend_<direction>`` metres for ``plan_section``, or ``None``.

        Each parameter holds one value per section index, like ``grid_cells``, and like it a
        list for another number of boats is not used (the same file runs fewer boats; with
        ``grid_cells`` in the natural order the values would land on the wrong cells), with a
        warning when it asks for any extension. Bands ignore them. A negative or non-finite
        value is a ``ValueError`` at start, whatever the list's length.
        """
        extend = {}
        for direction in survey_sections.COMPASS:
            name = 'grid_extend_' + direction
            values = [float(v) for v in self.get_parameter(name).value]
            if not all(math.isfinite(v) and v >= 0.0 for v in values):
                raise ValueError('%s %r: every value must be a finite number of metres, not '
                                 'negative' % (name, values))
            if self.section_layout != 'grid' or not any(values):
                continue
            if len(values) != self.section_count:
                self.get_logger().warning(
                    '%s %r has %d values for %d boats: not used (one per section index)'
                    % (name, values, len(values), self.section_count))
                continue
            if values[self.section_index] > 0.0:
                extend[direction] = values[self.section_index]
        return extend or None

    def describe_lines(self):
        """Return one log line that says what the lines are clipped to and the cuts weigh."""
        s, w = self.section_settings, self.section_switches
        clips = []
        if w['clip_lines_to_water']:
            clips.append('%g m of water by %s' % (s['min_depth_m'], self.grid_file)
                         if self.grid_file else 'water (but no grid_file: not clipped)')
        if w['clip_lines_to_map']:
            clips.append('the free cells of %s with %g m to spare'
                         % (self.costmap_yaml, s['map_clearance_m'])
                         if self.costmap_yaml else 'the map (but no costmap_yaml: not clipped)')
        text = 'lines clipped to %s' % ' and '.join(clips) if clips else \
            'lines from edge to edge of the area (edge_margin %g m, no water or map clip)' \
            % s['edge_margin']
        if w['trim_line_ends_to_map']:
            text += ('; their ends trimmed to the free cells of %s with %g m to spare'
                     % (self.costmap_yaml, s['line_end_clearance_m'])
                     if self.costmap_yaml else '; ends not trimmed (no costmap_yaml)')
        if self.weights_cells():
            judges = [j for j, f in (('water %g m deep' % s['min_depth_m'], self.grid_file),
                                     ('map cells %g m clear' % s['map_clearance_m'],
                                      self.costmap_yaml)) if f]
            text += '; the grid cells share out %s' % (
                ' and '.join(judges) if judges else 'the polygon (no grid_file, no costmap_yaml)')
        return text

    def load_depth(self):
        """
        Return the depth lookup of ``grid_file`` (``None`` with no file), loading it once.

        Only loaded when something uses it (the water clip or the weighted cuts).

        A file that cannot be read is a ``ValueError``: a section planned without the depths
        it was told to respect would send the boat onto the shore, so no section at all.
        """
        if not self.grid_file or not (self.section_switches['clip_lines_to_water']
                                      or self.weights_cells()):
            return None
        if self.depth_at is None:
            try:
                from mbes_sim.bathy_grid import BathyGrid
                grid = BathyGrid(self.grid_file)
            except Exception as error:
                raise ValueError('cannot read grid_file %s: %s: %s'
                                 % (self.grid_file, type(error).__name__, error)) from None
            self.depth_at = grid.getDepthAtLatLon
        return self.depth_at

    def load_map(self):
        """
        Return ``navigable_at`` of ``costmap_yaml`` (``None`` with no file), loading it once.

        Only loaded when something uses it (the map clip or the weighted cuts).

        A map that cannot be read is a ``ValueError`` (no section), like an unreadable grid:
        a section planned without the map it was told to respect ends on the obstacles.
        """
        if not self.costmap_yaml or not (self.section_switches['clip_lines_to_map']
                                         or self.weights_cells()):
            return None
        if self.navigable_at is None:
            self.navigable_at = self._clearance(self.section_settings['map_clearance_m'])
        return self.navigable_at

    def load_trim_map(self):
        """
        Return the ``navigable_at`` the line ends are trimmed by (``None``: no trim).

        The same map as ``load_map``, read once, with ``line_end_clearance_m`` to spare
        instead of ``map_clearance_m``. Only with ``trim_line_ends_to_map`` and a
        ``costmap_yaml``; an unreadable map is a ``ValueError`` (no section): untrimmed, a line
        end on an obstacle is one the navigator cannot avoid.
        """
        if not self.costmap_yaml or not self.section_switches['trim_line_ends_to_map']:
            return None
        if self.trim_navigable_at is None:
            self.trim_navigable_at = self._clearance(
                self.section_settings['line_end_clearance_m'])
        return self.trim_navigable_at

    def _clearance(self, clearance_m):
        """Return ``navigable_at`` of ``costmap_yaml`` with ``clearance_m`` to spare."""
        return self._clearance_map(clearance_m).navigable_at

    def _clearance_map(self, clearance_m):
        """Return the ``MapClearance`` of ``costmap_yaml`` with ``clearance_m`` to spare."""
        try:
            from marine_simulation import demo_costmap
            if self._map is None:
                self._map = demo_costmap.read_map(self.costmap_yaml)
            occupied, unknown, resolution, origin_xy = self._map
            clearance = demo_costmap.MapClearance(
                occupied, unknown, resolution, origin_xy, self.costmap_origin[0],
                self.costmap_origin[1], clearance_m)
        except Exception as error:
            raise ValueError('cannot read costmap_yaml %s: %s: %s'
                             % (self.costmap_yaml, type(error).__name__, error)) from None
        return clearance

    def load_free_water(self):
        """
        Return the ``MapClearance`` the recovery backs out to (``None``: no map), loading once.

        ``costmap_yaml`` at ``free_water_clearance_m``. Loaded at the first tick, not at the
        first plan: a boat a visitor drove into the shallows is checked at its first hand-over.
        A map that cannot be read is logged and leaves the recovery on its fixed time, since
        the section itself does not depend on it.
        """
        if not self.costmap_yaml or self._free_water_tried:
            return self.free_water
        self._free_water_tried = True
        clearance_m = self.section_settings['free_water_clearance_m']
        try:
            self.free_water = self._clearance_map(clearance_m)
        except ValueError as error:
            self.get_logger().warning('no free-water check for the aground recovery (it '
                                      'reverses for a fixed time): %s' % error)
        else:
            self.get_logger().info('the aground recovery backs out to the free cells of %s '
                                   'with %g m to spare' % (self.costmap_yaml, clearance_m))
        return self.free_water

    def water_answer(self, now):
        """
        Return ``(free, metres to go)`` for the boat's position, or ``(None, None)``.

        ``None``: no map, no fix within ``POSITION_STALE_S``, or a lookup that failed (logged
        once); the core then backs off for its fixed time and sends wherever the boat is.
        """
        clearance = self.load_free_water()
        if clearance is None or self.position is None or self.position_at is None \
                or now - self.position_at > POSITION_STALE_S:
            return None, None
        try:
            if clearance.navigable_at(*self.position):
                return True, 0.0
            return False, clearance.distance_to_navigable(*self.position)
        except Exception as error:
            if not self._water_error_logged:
                self._water_error_logged = True
                self.get_logger().warning('the free-water lookup failed: %s: %s'
                                          % (type(error).__name__, error))
            return None, None

    def _make_mission(self, generation, nonce):
        first = self.areas.first()
        if first is None:
            raise ValueError('no target area has arrived')
        s = self.section_settings
        heading = None if math.isnan(s['line_heading_deg']) else s['line_heading_deg']
        depth_at = self.load_depth()
        navigable_at = self.load_map()
        trim_ends_at = self.load_trim_map()
        try:
            section = survey_sections.plan_section(
                first[1], self.cell_index, self.section_count, s['line_spacing'],
                s['edge_margin'], s['min_line_length'], heading, self.position,
                depth_at, s['min_depth_m'], s['shore_margin_m'], navigable_at,
                self.section_layout,
                clip_to_depth=self.section_switches['clip_lines_to_water'],
                clip_to_navigable=self.section_switches['clip_lines_to_map'],
                weight_cells=self.section_switches['weight_cells_by_water'],
                trim_ends_at=trim_ends_at,
                extend=self.grid_extend if self.section_layout == 'grid' else None)
        except survey_sections.SectionError as error:
            raise ValueError(str(error)) from None
        self.section = section
        return self._mission_of(section, generation, nonce)

    def _resume_mission(self, generation, nonce, lines):
        if self.section is None:
            raise ValueError('no section has been planned to resume')
        try:
            section = self.section.resume(lines)
        except survey_sections.SectionError as error:
            raise ValueError(str(error)) from None
        return self._mission_of(section, generation, nonce)

    def _mission_of(self, section, generation, nonce):
        prefix = '%s_%s_s%d' % (self.boat, nonce, generation) if nonce \
            else '%s_s%d' % (self.boat, generation)
        plan = survey_sections.mission_plan(section, prefix,
                                            self.section_settings['survey_speed_knots'])
        set_id, line_ids = survey_sections.task_ids(prefix, len(plan[0]['children']))
        return survey_sections.mission_command(plan), set_id, line_ids

    # -- topics in -----------------------------------------------------------------------------

    def on_position(self, msg):
        if math.isfinite(msg.latitude) and math.isfinite(msg.longitude):
            self.position = (msg.latitude, msg.longitude)
            self.position_at = time.monotonic()

    def on_joy(self, msg):
        self.perform(self.core.on_joy(time.monotonic(), msg.axes, msg.buttons))

    def on_collision(self, msg):
        """Take a contact of this boat with the bottom or a charted object: it is aground."""
        if msg.platform != self.boat or msg.kind not in self._collision_kinds:
            return
        what = 'aground' if msg.other == '' else 'held by %s' % msg.other
        self.perform(self.core.on_aground(time.monotonic(), what))

    def on_world_reset(self, msg):
        """Take the whole demo's reset (``/asv_sim/sim_reset``); a false is no reset."""
        if msg.data:
            self.perform(self.core.on_world_reset(time.monotonic()))

    def on_heartbeat(self, msg):
        for item in msg.values:
            if item.key == 'piloting_mode':
                self.perform(self.core.on_heartbeat(time.monotonic(), item.value))

    def on_tasks(self, msg):
        self.perform(self.core.on_tasks(
            time.monotonic(), [(t.id, t.done, t.status) for t in msg.tasks]))

    def on_area(self, msg):
        points = [(p.latitude, p.longitude) for p in msg.polygon.points]
        changed = self.areas.update(msg.id, points, (msg.stamp.sec, msg.stamp.nanosec))
        if changed:
            self.get_logger().info('target area %r: %d vertices' % (msg.id, len(points)))
            first = self.areas.first()
            if first is not None and first[0] == msg.id:
                self.section = None         # nothing of the old area is resumed
                self.perform(self.core.on_area(time.monotonic()))

    def check_area_subscription(self, now):
        """
        Subscribe again when no area has arrived for ``AREA_RETRY_SECONDS``.

        A latched sample reaches a late subscriber when its publisher is discovered, and with a
        hundred processes on one computer that takes tens of seconds (a boat can be up before
        the publisher is known to it). A new subscription asks for the sample again, and the
        log says what the boat is waiting for. Returns whether it subscribed again.
        """
        if self.areas or now - self._area_asked < AREA_RETRY_SECONDS:
            return False
        self._area_asked = now
        self.get_logger().warning(
            "no target area after %g s: is the manager's target_area group running? "
            'subscribing to /survey_area again' % AREA_RETRY_SECONDS)
        self.destroy_subscription(self.area_sub)
        self.area_sub = self.create_subscription(
            self._area_type, '/survey_area', self.on_area, self._area_qos)
        return True

    # -- the clock and topics out --------------------------------------------------------------

    def tick(self):
        now = time.monotonic()
        try:
            ready = self.tf_buffer.can_transform('earth', self.map_frame, Time(),
                                                 Duration(seconds=0.0))
        except Exception:                      # an unknown frame is simply "not yet"
            ready = False
        self.core.on_tf(now, ready)
        self.check_area_subscription(now)
        self.core.on_water(now, *self.water_answer(now))
        self.perform(self.core.tick(now))
        if self.core.changes != self._published_changes:
            self.publish_state()

    def publish_state(self):
        self._published_changes = self.core.changes
        self.state_pub.publish(String(data=self.core.snapshot_json(time.monotonic())))

    def perform(self, actions):
        for kind, text in actions:
            if kind == 'mode':
                self.mode_pub.publish(String(data=text))
                # the core re-asks the helm every few seconds until it answers; the log
                # line is for a CHANGE (a hand-over) and once a minute while it waits,
                # not every ask (seen: 391 lines in 30 min while nav was down)
                now = time.monotonic()
                last_text, last_at = self._last_mode_log
                if text != last_text or now - last_at >= MODE_LOG_REPEAT_S:
                    self._last_mode_log = (text, now)
                    self.get_logger().info('piloting_mode %s' % text)
            elif kind == 'command':
                self.command_pub.publish(String(data=text))
                self.get_logger().info('mission_manager command: %s' % text[:60])
            elif kind == 'helm':
                throttle, rudder = (float(v) for v in text.split())
                helm = self._helm_type()
                helm.header.stamp = self.get_clock().now().to_msg()
                helm.throttle, helm.rudder = throttle, rudder
                self.helm_pub.publish(helm)
            elif kind == 'reset':
                self.reset_pub.publish(Bool(data=True))
                self.get_logger().info('sim_reset: the boat is back at its start')


def main(args=None):
    rclpy.init(args=args)
    node = DemoWatchdog()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
