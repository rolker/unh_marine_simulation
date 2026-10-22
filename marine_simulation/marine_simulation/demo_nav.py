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
The navigation stack of the demo boats: what differs from Ben's, and what to leave alone.

Each boat runs the real ``ben_project11`` nav2 bring-up and ``mission_manager``. The only
change to Ben's nav2 parameters is the small, named delta in ``nav2_params``. Plain functions
with no launch context, so they are unit tested directly.
"""

import copy
import hashlib
import os
import re
from typing import Dict, Sequence

import yaml

# The lifecycle servers ben_project11's navigation_launch.py starts (its ``lifecycle_nodes``
# list) and nav2's own lifecycle manager brings up. The demo launch manager must not touch
# them: two writers on one node is how a lifecycle node ends up in the wrong state.
NAV2_SERVERS = (
    'controller_server', 'smoother_server', 'planner_server', 'behavior_server',
    'manda_coverage', 'velocity_smoother', 'collision_monitor', 'bt_task_navigator',
    'waypoint_follower', 'docking_server',
)
# The costmap nodes the controller and planner servers create (also lifecycle nodes, also
# configured by their parent server).
NAV2_COSTMAPS = ('local_costmap/local_costmap', 'global_costmap/global_costmap')

# The nav2 servers of one boat as composable nodes (issue 116): ``(package, plugin, name,
# remappings)``, the same nodes with the same remappings as the non-composed branch of
# ben_project11's ``navigation_launch.py`` (test_demo_nav compares the two, so a platform change
# cannot leave the composed boat different). ``manda_coverage`` is not a registered component:
# it stays its own process (COMPOSED_SEPARATE).
CMD_VEL_NAV = ('cmd_vel', 'cmd_vel_nav')
COMPOSED_NODES = (
    ('nav2_controller', 'nav2_controller::ControllerServer', 'controller_server',
     (CMD_VEL_NAV,)),
    ('nav2_smoother', 'nav2_smoother::SmootherServer', 'smoother_server', ()),
    ('nav2_planner', 'nav2_planner::PlannerServer', 'planner_server', ()),
    ('nav2_behaviors', 'behavior_server::BehaviorServer', 'behavior_server', (CMD_VEL_NAV,)),
    ('nav2_velocity_smoother', 'nav2_velocity_smoother::VelocitySmoother', 'velocity_smoother',
     (CMD_VEL_NAV, ('cmd_vel_smoothed', 'piloting_mode/autonomous/cmd_vel'))),
    ('nav2_collision_monitor', 'nav2_collision_monitor::CollisionMonitor', 'collision_monitor',
     ()),
    ('nav2_bt_navigator', 'nav2_bt_navigator::BtNavigator', 'bt_task_navigator', ()),
    ('nav2_waypoint_follower', 'nav2_waypoint_follower::WaypointFollower', 'waypoint_follower',
     ()),
    ('opennav_docking', 'opennav_docking::DockingServer', 'docking_server', ()),
)
COMPOSED_SEPARATE = {'manda_coverage': (('soundings', 'sensors/mbes/soundings'),)}
CONTAINER_NAME = 'nav2_container'
LIFECYCLE_MANAGER_NAME = 'lifecycle_manager_navigation'
LIFECYCLE_MANAGER_PLUGIN = 'nav2_lifecycle_manager::LifecycleManager'

# Lifecycle nodes the demo launch manager owns per boat when navigation is on, on top of the
# eight of a boat without it: ``mission_manager``. (The static costmap layer's map server is
# ONE node for every boat, the manager's ``nav_map`` group, not a boat node: four map servers
# loading the same 4.5 MB image at once through ImageMagick inside the nav2 containers took
# one container down with a segfault on 2026-10-21, run 5, and the boat with it.)
NAV_MANAGED_NODES_PER_BOAT = 1

# The static costmap layer that tells both costmaps where the land is (demo_costmap builds
# the map from the truth grid; without it both costmaps were empty and nav2 planned every
# transit straight through the beach, seen live 2026-10-21). ONE map server serves every
# boat (``demo_nav_map_launch.py``, the manager's ``nav_map`` group): node
# ``STATIC_MAP_NODE`` in ``STATIC_MAP_NAMESPACE`` publishing ``STATIC_MAP_TOPIC`` (absolute),
# the map in ``STATIC_MAP_FRAME``, the static ``demo_survey`` frame the fused CUBE uses;
# every boat's ``<boat>/map`` is anchored at that same point and the static layer transforms
# from the map's frame into its costmap's frame through TF, which connects via ``earth``.
# The layer's ``map_topic`` is absolute because the layer lives in the costmap NODE's
# namespace (``/<boat>/global_costmap``), where a relative name resolved to
# ``/<boat>/global_costmap/nav/static_map``: nothing published there, the layer never
# became current, every plan failed with 'Costmap timed out waiting for update' (run 4,
# 2026-10-21). Not ``map``: that word is the boat's map FRAME (``<boat>/map``), and a topic
# of the same name would read as the frame in every log line.
STATIC_LAYER = 'static_layer'
STATIC_MAP_NAMESPACE = '/demo/nav'
STATIC_MAP_NODE = 'map_server'
STATIC_MAP_NODE_NAME = STATIC_MAP_NAMESPACE + '/' + STATIC_MAP_NODE
STATIC_MAP_TOPIC = STATIC_MAP_NAMESPACE + '/static_map'
STATIC_MAP_FRAME = 'demo_survey'
STATIC_LAYER_MAP_TOPIC = STATIC_MAP_TOPIC
# Ben's inflation radius is 150 m, sized for charted shoals around a 2.75 m/s boat on an
# otherwise empty costmap. The demo's map is three quarters occupied (land, shallows and
# a 30 m hull margin already dilated into it), so a 150 m inflation of that at 1 Hz over
# 2.6 million cells is most of a core per boat and drowns the channel in cost; 40 m keeps
# a gradient off the margin without closing the river.
INFLATION_LAYER = 'inflation_layer'
INFLATION_RADIUS_M = 40.0
# The other boats, as AIS targets (``ais_core``, ``scripts/demo_ais.py``): ``AIS_LAYER``
# (``ais_layer::AISLayer``) in both costmaps, between the static layer and inflation as on
# bizzyboat (bizzyboat_project11/config/nav2_overlay.yaml), whose field values these are:
# contact_cost 252 (MAX_NON_OBSTACLE, not lethal: strongly repulsive, but a boat that finds
# itself inside another's envelope can still plan out, and the inflation layer, which grows
# only lethal cells, leaves it alone), envelope_edge_cost 1 (a gradient to the envelope's
# edge rather than a cliff), unknown_speed 1.0 and max_envelope 40.0 (the reachable-set halo
# of a contact without a velocity bounded to what still tells the planner something). The
# rest is the demo's: the feed is ours and reports every 2 s, so a contact that stops
# reporting is gone (max_age_class_a, 90 s by default) and its dead-reckoned corridor capped
# (max_prediction_time, 120 s by default) at 30 s: at 90 s a boat at 10 m/s would paint a
# 900 m corridor of 252 across the survey for a minute and a half after its feed stopped.
# max_samples (hulls painted along the corridor, 64 by default) 16: consecutive hulls are at
# most 120 m / 16 = 7.5 m apart at 40 m/s and a 3 s old report, inside the 15 m beam, so
# the corridor stays closed, at a quarter of the painting on the 0.5 m local costmap.
# ``ignore_mmsis`` is the boat's own MMSI, belt and braces: the AIS node never sends a boat
# its own report. The topic and the MMSI differ per boat, so with AIS each boat gets a
# parameter file of its own (``write_params(..., ais=...)``).
AIS_LAYER = 'ais_layer'
AIS_LAYER_PARAMETERS = {
    'plugin': 'ais_layer::AISLayer',
    'enabled': True,
    'contact_cost': 252,
    'envelope_edge_cost': 1,
    'unknown_speed': 1.0,
    'max_envelope': 40.0,
    'max_age_class_a': 30.0,
    'max_prediction_time': 30.0,
    'max_samples': 16,
}
MAP_SERVER_PACKAGE = 'nav2_map_server'
MAP_SERVER_EXECUTABLE = 'map_server'
STATIC_LAYER_PARAMETERS = {
    'plugin': 'nav2_costmap_2d::StaticLayer',
    'enabled': True,
    'map_topic': STATIC_LAYER_MAP_TOPIC,
    'map_subscribe_transient_local': True,
    'subscribe_to_updates': False,
    'transform_tolerance': 1.0,
    # The map has three levels (demo_costmap): land and shallows lethal, the hull margin
    # a grey CAUTION band, water free. Trinary would make the band unknown (or lethal);
    # scale mode turns its grid value into a cost of about 150 of 254, which NavFn pays
    # to leave when a boat ends up inside it (run 6 of 2026-10-21: boats that overran a
    # line end into a lethal band could never plan out).
    'trinary_costmap': False,
}

# nav2's lifecycle manager gives a server this long to answer on its bond (heartbeat), at
# bring-up and while running; the default is 4 s. Starting four boats with nav saturates a
# 16 core computer for over a minute, a bond then times out, and the manager aborts that
# boat's whole bring-up for good (seen: one of four boats stayed inactive). A node that dies
# is still noticed, after this long.
BOND_TIMEOUT_S = 30.0

# The global costmap of Ben's file is 5000 m x 5000 m at 1 m (25 million cells per boat, sent
# in full every second). The demo target is under 2 km across and the window follows the boat.
# 2400 m at 1 m (5.8 million cells) still made four boats' planners miss nav2's ten second
# acknowledge timeout on a 16 core computer, so the resolution is coarser too. The planner only
# plans transits between survey lines, the lines themselves are followed as sent, but it plans
# THROUGH the line (compute_path_through_poses), so its goal is the far END of the line: up to
# 1.6 km from a boat on the starting line (seen 2026-10-21: 3200 m, +/-1600, answered 'Goal
# Coordinates ... outside bounds' for two boats). 4000 m (+/-2000) covers every line end of the
# shipped target from every start with 400 m to spare; 2.5 m keeps the cell count at the
# 2.6 million that 3200 m at 2 m had (1600 x 1600).
GLOBAL_COSTMAP_SIZE_M = 4000
GLOBAL_COSTMAP_RESOLUTION_M = 2.5

# Ben's planner is SmacPlannerHybrid, tuned for the harbour's charted shallows. On the demo's
# empty costmap it gave up on a transit of 700 m or more (`no valid path found` after its 5 s
# budget, seen live), and a survey section starts with exactly such a transit. A boat's first
# line is up to a kilometre and a half away and the window follows the boat, hence 4000 m too.
# NavFn plans a straight line in open water in a moment; the planner id (GridBased) is kept.
PLANNER_PLUGIN = 'nav2_navfn_planner::NavfnPlanner'

# The speed chain under nav, sized for the demo's survey (60 m lines, 20 m/s; a section of
# the shipped target is about 7.4 km of lines, 6 minutes plus turns, derived not measured).
# Ben's file is tuned for a 2.75 m/s boat; every limit between the follower and the helm
# would otherwise clamp the demo at that. 20 m/s is the crabbing path follower's hard upper
# bound on FollowPath.default_speed (kDefaultSpeedMax in marine_nav_crabbing_path_follower):
# a mission speed above it is refused by the parameter set, so the survey speed is 20, not
# the 25 m/s first asked for; raising that bound is a change to unh_marine_navigation.
# Each key: Ben's value -> the demo's, and why.
#   controller_server.FollowPath.default_speed 2.75 -> 20.0: the speed before the first task's
#     own speed arrives (the task sets it per line through the SetControllerSpeed BT node).
#   FollowPath.lookahead_time 0.0 -> 2.0 s, lookahead_min_distance 1.0 -> 10.0 m: the follower's
#     look-ahead scales with speed (40 m at 20 m/s), which the anticipatory turn-speed
#     regulation below needs (it is off without a look-ahead).
#   FollowPath.turn_speed_curvature_min_radius 0.0 (off) -> 60.0 m, turn_speed_min_factor
#     0.3 (kept): the boat slows to 30 % (6 m/s) when the path ahead bends tighter than 60 m,
#     which is every turn-around (the lines are 60 m apart). At the model's 30 deg/s cap the
#     turn radius is speed / 0.52 rad/s: 38 m at 20 m/s (a U-turn of 76 m, wider than the
#     60 m to the next line, so the boat would overshoot and S-turn back) and 11 m at 6 m/s,
#     which fits. The section planner's lines run to the edge of the target area
#     (demo_watchdog edge_margin 0; it was a 40 m run-out that kept the slowed turn inside the
#     area), so the turn is outside it; nav2 plans the transit between the end of one line
#     and the start of the next (NavFn, around the land), the follower turns.
#   FollowPath.max_yaw_rate pi -> 0.52 rad/s: the heading loop's clamp, the model's cap.
#   FollowPath.pid.gain_ref_speed 0.0 (off) -> 2.75: Ben's cross-track gains were tuned at
#     2.75 m/s; the schedule scales the crab angle by 2.75 / speed, so the same metre of
#     error asks for a seventh of the crab at 20 m/s (lateral speed is speed x sin(crab)).
#   general_goal_checker.xy_goal_tolerance 4.5 -> 10.0 m: at 20 m/s and the 5 Hz controller
#     a boat moves 4 m per cycle, so 4.5 m could be stepped over; 10 m is a sixth of the spacing.
#   velocity_smoother.max_velocity [2.75, 0, 0.45] -> [20.0, 0, 0.52], min_velocity
#     [-0.5, 0, -0.45] -> [-2.0, 0, -0.52], max_accel [0.8, 0, 0.2] -> [3.0, 0, 0.5], max_decel
#     [-0.45, 0, -0.2] -> [-3.0, 0, -0.5]: the smoother clamps the follower's command before
#     the helm; 3 m/s^2 is a third of what the demo hull can do (0 to 20 m/s in 7 s) and keeps
#     the trim small; the yaw figures are the 30 deg/s cap.
# Not changed: controller_frequency 5 Hz (four boats already ran the controllers CPU-bound at
# 2.6 to 4 Hz; a higher target would not be met), the local costmap (350 m window, 7 s of
# travel to its edge at 20 m/s, updated at 5 Hz), the collision monitor (no scan source in
# the simulation; unchanged from the Stage 2 runs). helm_manager and asv_helm, the rest of the
# chain, are set in config/demo_params.yaml (output_type dual: the autonomous twist is
# closed on the odometry speed by asv_helm's PID).
# 10 m/s, not the 20 the follower allows: in eleven nav-on runs of 2026-10-21 every
# remaining failure scaled with speed (line-end overrun with the current under the hull,
# transits through the piers at 27 m/s over the ground, boats crossing at the start). Ben's
# nav2 loop (5 Hz control, 2.5 m cells, 0.2 Hz planner, 10 m goal tolerance) holds a boat
# at 10 m/s in this harbour; a section then takes about twelve minutes.
SURVEY_SPEED_MPS = 10.0
# What the chain below the follower allows (velocity smoother, helm caps in demo_params):
# the follower's own hard upper bound, kept so a faster survey is one live parameter away.
SPEED_CHAIN_MPS = 20.0
MAX_YAW_RATE_RADS = 0.52
FOLLOW_PATH_DELTA = {
    'default_speed': SURVEY_SPEED_MPS,
    'lookahead_time': 2.0,
    'lookahead_min_distance': 10.0,
    'turn_speed_curvature_min_radius': 60.0,
    'turn_speed_min_factor': 0.3,
    'max_yaw_rate': MAX_YAW_RATE_RADS,
}
FOLLOW_PATH_PID_DELTA = {'gain_ref_speed': 2.75}
XY_GOAL_TOLERANCE_M = 10.0
# Survey lines end at an end gate (marine_nav_crabbing_path_follower::EndGateGoalChecker):
# crossing the line through the line's end, square to it, within END_GATE_CORRIDOR_M of the
# line counts as the line done, as well as the XY_GOAL_TOLERANCE_M radius. With the radius
# alone, a boat that reached the end of a line more than 10 m to one side (the current under
# a 35 m hull at 10 m/s) was past the end and never "at" it, and sat on a zero command
# (2026-10-22). 30 m is half the 60 m line spacing: closer than that, the line is covered;
# farther, the follower's stall detection ends the goal and the line is retried, then failed.
# Transits keep the radius (general_goal_checker), since a transit has no line to gate.
GENERAL_GOAL_CHECKER = 'general_goal_checker'
END_GATE_GOAL_CHECKER = 'end_gate_goal_checker'
END_GATE_CORRIDOR_M = 30.0
END_GATE_PARAMETERS = {
    'plugin': 'marine_nav_crabbing_path_follower::EndGateGoalChecker',
    'corridor_half_width': END_GATE_CORRIDOR_M,
    'xy_goal_tolerance': XY_GOAL_TOLERANCE_M,
}
NAVIGATOR = 'run_tasks'

# Survey lines are avoided on (2026-10-22). The SurveyLine subtree hands FollowPath the nominal
# line with no planner, and Ben's FollowPath is the bare crabbing follower, so nothing avoided
# anything on a line; with the lines running edge to edge of the area (demo_watchdog
# edge_margin 0, no clip) they cross land and shallows at the polygon's edges. FollowPath
# becomes the avoidance decorator (marine_nav_avoidance_controller::AvoidanceController, the
# BizzyBoat field wiring, bizzyboat_project11/config/nav2_overlay.yaml): it reshapes the line
# against the controller_server's own LOCAL costmap (static_layer, ais_layer, inflation; 350 m
# rolling window at 0.5 m) and hands the reshaped path to the crabbing follower, its primary.
# The decorator configures the primary under the SAME plugin name, so every follower key of
# FOLLOW_PATH_DELTA, its pid.* and stall.* stay where they are (FollowPath.*) and the per-line
# speed the BT pushes to FollowPath.default_speed still reaches the follower.
# ``marine_control.namespace`` gives the follower's panel channel a name of its own: both
# plugins would otherwise advertise ~/control/FollowPath/* (the BizzyBoat finding).
#
# The corridor solver (marine_nav_utilities planCorridorOffsets): stations every
# along_track_spacing along the line, each offset d in [-max_deviation, +max_deviation] at
# lateral_resolution; per station w_xte * d^2 + w_obs * cost(costmap) (a cost >= 253 is a
# wall), plus w_smooth * (d_i - d_i-1)^2 and w_temporal * (d - last tick's d)^2, with
# |d_i - d_i-1| <= max_lateral_change. The optimised stations run from anchor_behind_distance
# behind the boat to the first station outside the local window (or the line's end), and BOTH
# ends of that range are pinned to d = 0. No solution (a wall across the whole corridor, or
# a pinned end on a wall) passes the NOMINAL line through: see the README on lines that end
# on land.
#   max_deviation 60 m (Bizzy 6 m for a 1.7 m hull): the line spacing, so a detour stays on
#     the survey's own tracks, and enough for the other boats as the AIS layer paints them:
#     a hull (35 x 15 m) at contact_cost 252, then max_envelope 40 m tapering to 1 (with
#     the default 25 m position sigma the envelope is always the full 40 m). A boat lying
#     along the line needs 7.5 m (its half beam) + 40 m (envelope) + 7.5 m (our half beam)
#     = 55 m to be cleared outright. Land wider than that across the line cannot be avoided
#     by a corridor at all; NavFn would have to plan round it.
#   along_track_spacing 5 m, lateral_resolution 2 m: a 15 m beam does not need the 0.5 m
#     cells; 61 offsets by about 60 stations in the window is about 0.2 million steps of the
#     dynamic program per control cycle (core_ws builds without optimisation flags, four
#     boats share one computer whose controllers already run below their 5 Hz).
#   max_lateral_change 4 m per 5 m station: a 39 degree detour, which a 35 m hull at
#     10 m/s (turn radius 19 m at the 0.52 rad/s cap) follows. It must be steep: the far end
#     of the window (175 m ahead, 250 m on a diagonal) is pinned to d = 0, so a 55 m detour
#     needs 69 m to come back before it; at Bizzy's 1 m per 2 m it would need 110 m each way,
#     and nothing more than about 40 m from the boat could be avoided at all.
#   anchor_behind_distance 75 m: the pinned start must be far enough back for the full
#     60 m to be held at the boat under the 0.8 slope (60 / 0.8); closer, a boat alongside
#     an obstacle at 40 m off would find no solution and be handed the nominal line, into it.
#   line_following_weight 1, obstacle_avoidance_weight 25 (Bizzy 1 and 1): the costs that
#     matter here are not walls. The other boats' AIS hulls are 252 (not lethal, so that a
#     boat inside another's envelope can still plan out), their 40 m envelopes taper from
#     252 to 1: a boat is avoided only where the solver finds the cost of driving through it
#     (weight x cost, per station) dearer than the detour (d^2 per station). Checked on a
#     port of the solver with these values (35 x 15 m contact on the line, 100 m and 60 m
#     ahead): at 15 a contact lying ALONG the line is passed 21 m hull to hull but one lying
#     ACROSS it is driven straight through (three stations of hull against a 57 m detour);
#     at 25 both are passed, 21 to 30 m hull to hull. The static map's caution band is ~149
#     (the 30 m hull margin around land and shallows, scale mode) and the inflation layer
#     grows land 40 m (252 down to ~36, 0.05/m), then nothing: a line that runs within 40 m
#     of land and parallel to it is moved out to that edge, 40 m off (32 m of water beside
#     the hull), the same at 15, 25 or 30, since inside the band the cost is flat and only
#     leaving the inflation altogether pays.
#   smoothness_weight 10 (Bizzy 2), chatter_damping_weight 1.0 (Bizzy 0.5): field issue
#     nav#63 was the avoider weaving a line along a long, gentle inflation gradient (Ben's
#     150 m). Here the gradient is short (40 m) and mostly a plateau, so the solution is
#     all-or-nothing per stretch of line, and the smoothness term (10 * 4^2 = 160 per
#     full-slope step) makes the detour one smooth offset rather than a step per station;
#     along a wavy shore the path follows the 40 m contour (on the port: 12 to 30 m off for
#     a shore 10 to 30 m off, smoothly over 250 m). The temporal term keeps tick-to-tick
#     changes small. Neither stops the one step back to the nominal line when the solve
#     fails ahead of a shore the line runs into (10 to 20 m on the port; README).
#   avoid_speed 5 m/s (Bizzy off): half the survey speed while the path deviates, so a
#     detour that appears late (it can be solved only once it can also come back inside the
#     window) is flown at a 9.6 m turn radius, and a closing AIS contact gives twice the
#     time. The follower's stall monitor holds its no-progress rules while the decorator
#     deviates (stall.max_avoid_hold_s, its default 120 s).
AVOIDANCE_CONTROLLER = 'marine_nav_avoidance_controller::AvoidanceController'
CRABBING_FOLLOWER = 'marine_nav_crabbing_path_follower::CrabbingPathFollower'
FOLLOWER_PANEL_NAMESPACE = 'crabbing'
AVOIDANCE_PARAMETERS = {
    'max_deviation': 60.0,
    'along_track_spacing': 5.0,
    'lateral_resolution': 2.0,
    'max_lateral_change': 4.0,
    'anchor_behind_distance': 75.0,
    'line_following_weight': 1.0,
    'obstacle_avoidance_weight': 25.0,
    'smoothness_weight': 10.0,
    'chatter_damping_weight': 1.0,
    'avoid_speed': 5.0,
}
VELOCITY_SMOOTHER_DELTA = {
    'max_velocity': [SPEED_CHAIN_MPS, 0.0, MAX_YAW_RATE_RADS],
    'min_velocity': [-2.0, 0.0, -MAX_YAW_RATE_RADS],
    'max_accel': [3.0, 0.0, 0.5],
    'max_decel': [-3.0, 0.0, -0.5],
}
# Ben's chart layer needs the S57 ENC tree and one ``s57_grids`` node per boat; the demo has
# neither, and its boats are put on open water.
CHART_LAYER = 'chart_layer'

# marine_nav_bt_task_navigator opens a BT::Groot2Publisher (ZeroMQ, ports 1667 and 1668) on every
# goal with no way to change or switch it off, so a second boat on the same computer cannot run a
# goal ("Address already in use", seen live: only one boat ever ran its section). The nav2
# processes of each boat are started with this library preloaded and DEMO_ZMQ_PORT_OFFSET set
# to a different number, which moves their ZeroMQ binds (src/demo_zmq_ports.c).
ZMQ_SHIM_LIBRARY = 'libdemo_zmq_ports.so'
ZMQ_PORT_STEP = 10

SOURCE_PACKAGE = 'ben_project11'
SOURCE_FILE = 'nav2_params.yaml'


def nav_exclude_regex(names: Sequence[str]) -> str:
    """Return the regular expression matching the nav2 lifecycle nodes of these boats."""
    boats = '|'.join(re.escape(n) for n in names)
    nodes = '|'.join(re.escape(n) for n in NAV2_SERVERS + NAV2_COSTMAPS)
    return '^/(%s)/(%s)$' % (boats, nodes)


def ais_layer_parameters(topic: str, own_mmsi: int) -> dict:
    """Return the ``AIS_LAYER`` block of one boat: its contacts topic and its own MMSI."""
    if not isinstance(topic, str) or not topic.startswith('/'):
        # relative, it would resolve under the costmap node's namespace (see STATIC_LAYER)
        raise ValueError('the AIS contacts topic must be absolute, got %r' % (topic,))
    if isinstance(own_mmsi, bool) or not isinstance(own_mmsi, int) \
            or not 0 < own_mmsi < 2 ** 32:
        raise ValueError('an MMSI is a positive 32 bit number, got %r' % (own_mmsi,))
    return dict(AIS_LAYER_PARAMETERS, topic=topic, ignore_mmsis=[own_mmsi])


def nav2_params(source: dict, map_yaml: str = '', ais: tuple = None) -> dict:
    """
    Return Ben's nav2 parameters with the demo's delta applied (``source`` is not changed).

    The delta: the chart layer is removed from both costmaps (no ENC tree, no ``s57_grids``)
    and, with ``map_yaml``, replaced in both by ``STATIC_LAYER`` in its place, reading the
    one shared map server's ``STATIC_MAP_TOPIC`` (``demo_nav_map_launch.py`` starts it from
    the same file ``demo_costmap`` writes; ``map_yaml`` only decides whether the layer is
    there); with ``ais``, ``(contacts topic, own MMSI)`` of one boat, ``AIS_LAYER`` is put
    in both costmaps just before the inflation layer (``ais_layer_parameters``); the global
    costmap is
    ``GLOBAL_COSTMAP_SIZE_M`` square at ``GLOBAL_COSTMAP_RESOLUTION_M`` instead of 5000 m at
    1 m, the ``GridBased`` planner is ``PLANNER_PLUGIN``, and the speed chain is the demo's
    (``FOLLOW_PATH_DELTA``, ``FOLLOW_PATH_PID_DELTA``, ``XY_GOAL_TOLERANCE_M``,
    ``VELOCITY_SMOOTHER_DELTA``; the reasoning is in the comment above them), survey lines
    end at the end gate (``END_GATE_PARAMETERS``) while transits keep the general goal
    checker: both ids are set on the navigator, since with two goal checkers loaded an empty
    id aborts the FollowPath goal, and ``FollowPath`` is the avoidance controller with the
    crabbing follower as its primary (``AVOIDANCE_PARAMETERS``, the reasoning in the comment
    above them; the follower's own keys stay under ``FollowPath``). Raises
    ``ValueError`` when the source does not have the shape the delta needs, so a platform
    change cannot make it a silent no-op.
    """
    params = copy.deepcopy(source)
    ais_block = ais_layer_parameters(*ais) if ais is not None else None
    for costmap in ('local_costmap', 'global_costmap'):
        try:
            node = params[costmap][costmap]['ros__parameters']
            plugins = list(node['plugins'])
        except (KeyError, TypeError):
            raise ValueError('the nav2 parameters have no %s.%s.ros__parameters.plugins'
                             % (costmap, costmap)) from None
        if CHART_LAYER not in plugins or CHART_LAYER not in node:
            raise ValueError('the %s of the nav2 parameters no longer has a %s to remove'
                             % (costmap, CHART_LAYER))
        if STATIC_LAYER in plugins or STATIC_LAYER in node:
            raise ValueError('the %s of the nav2 parameters already has a %s; the demo adds '
                             'its own' % (costmap, STATIC_LAYER))
        # the static layer takes the chart layer's place in the order, so inflation (which
        # Ben lists after the chart layer) still inflates what the layer before it marks
        if map_yaml:
            node['plugins'] = [STATIC_LAYER if p == CHART_LAYER else p for p in plugins]
            node[STATIC_LAYER] = dict(STATIC_LAYER_PARAMETERS)
            try:
                node[INFLATION_LAYER]['inflation_radius'] = INFLATION_RADIUS_M
            except (KeyError, TypeError):
                raise ValueError('the %s of the nav2 parameters has no %s.inflation_radius '
                                 'for the demo to shrink' % (costmap, INFLATION_LAYER)) from None
        else:
            node['plugins'] = [p for p in plugins if p != CHART_LAYER]
        del node[CHART_LAYER]
        if ais_block is not None:
            if AIS_LAYER in plugins or AIS_LAYER in node:
                raise ValueError('the %s of the nav2 parameters already has an %s; the demo '
                                 'adds its own' % (costmap, AIS_LAYER))
            if INFLATION_LAYER not in node['plugins']:
                raise ValueError('the %s of the nav2 parameters has no %s to put the %s '
                                 'before' % (costmap, INFLATION_LAYER, AIS_LAYER))
            at = node['plugins'].index(INFLATION_LAYER)
            node['plugins'].insert(at, AIS_LAYER)
            node[AIS_LAYER] = copy.deepcopy(ais_block)
    if 'map_server' in params:
        raise ValueError('the nav2 parameters have a map_server block; the demo runs one '
                         'shared map server outside the stack (demo_nav_map_launch.py)')
    try:
        node = params['global_costmap']['global_costmap']['ros__parameters']
        for key in ('width', 'height'):
            if key not in node:
                raise KeyError(key)
            node[key] = GLOBAL_COSTMAP_SIZE_M
        if 'resolution' not in node:
            raise KeyError('resolution')
        node['resolution'] = GLOBAL_COSTMAP_RESOLUTION_M
    except KeyError as error:
        raise ValueError('the global costmap of the nav2 parameters has no %s' % error) from None
    try:
        planner = params['planner_server']['ros__parameters']['GridBased']
    except (KeyError, TypeError):
        raise ValueError('the nav2 parameters have no planner_server GridBased planner') from None
    params['planner_server']['ros__parameters']['GridBased'] = {
        'plugin': PLANNER_PLUGIN,
        'tolerance': planner.get('tolerance', 1.5),
        'use_astar': True,
        'allow_unknown': True,
    }
    try:
        controller = params['controller_server']['ros__parameters']
        follow = controller['FollowPath']
        checker = controller['general_goal_checker']
        if 'default_speed' not in follow or 'xy_goal_tolerance' not in checker:
            raise KeyError('FollowPath.default_speed / general_goal_checker.xy_goal_tolerance')
    except (KeyError, TypeError) as error:
        raise ValueError('the nav2 parameters have no controller_server FollowPath and '
                         'general_goal_checker with the keys the delta sets (%s)'
                         % error) from None
    if follow.get('plugin') != CRABBING_FOLLOWER:
        raise ValueError('the nav2 parameters have a FollowPath plugin %r, not the %s the demo '
                         'wraps in its avoidance controller' % (follow.get('plugin'),
                                                                CRABBING_FOLLOWER))
    clash = sorted(k for k in list(AVOIDANCE_PARAMETERS) + ['primary_controller']
                   if k in follow)
    if clash:
        raise ValueError('the nav2 parameters already have FollowPath.%s; the demo sets the '
                         'avoidance controller itself' % ', FollowPath.'.join(clash))
    follow.update(FOLLOW_PATH_DELTA)
    follow.setdefault('pid', {})
    if not isinstance(follow['pid'], dict):
        raise ValueError('the nav2 parameters have a FollowPath.pid that is not a mapping')
    follow['pid'].update(FOLLOW_PATH_PID_DELTA)
    # the decorator in the follower's slot, the follower as its primary, under one name
    follow['plugin'] = AVOIDANCE_CONTROLLER
    follow['primary_controller'] = CRABBING_FOLLOWER
    follow.update(AVOIDANCE_PARAMETERS)
    panel = follow.setdefault('marine_control', {})
    if not isinstance(panel, dict):
        raise ValueError('the nav2 parameters have a FollowPath.marine_control that is not a '
                         'mapping')
    panel['namespace'] = FOLLOWER_PANEL_NAMESPACE
    checker['xy_goal_tolerance'] = XY_GOAL_TOLERANCE_M
    checkers = controller.get('goal_checker_plugins')
    if not isinstance(checkers, list) or GENERAL_GOAL_CHECKER not in checkers:
        raise ValueError('the nav2 parameters have no controller_server goal_checker_plugins '
                         'list with %s' % GENERAL_GOAL_CHECKER)
    if END_GATE_GOAL_CHECKER in checkers or END_GATE_GOAL_CHECKER in controller:
        raise ValueError('the nav2 parameters already have a %s; the demo adds its own'
                         % END_GATE_GOAL_CHECKER)
    controller['goal_checker_plugins'] = list(checkers) + [END_GATE_GOAL_CHECKER]
    controller[END_GATE_GOAL_CHECKER] = dict(END_GATE_PARAMETERS)
    try:
        navigator = params['bt_task_navigator']['ros__parameters']
        if NAVIGATOR not in navigator.get('navigators', []):
            raise KeyError('navigators')
        run_tasks = navigator[NAVIGATOR]
        if not isinstance(run_tasks, dict):
            raise KeyError(NAVIGATOR)
    except (KeyError, TypeError) as error:
        raise ValueError('the nav2 parameters have no bt_task_navigator %s navigator (%s) '
                         'to select the goal checkers on' % (NAVIGATOR, error)) from None
    run_tasks['transit_goal_checker_id'] = GENERAL_GOAL_CHECKER
    run_tasks['survey_line_goal_checker_id'] = END_GATE_GOAL_CHECKER
    try:
        smoother = params['velocity_smoother']['ros__parameters']
        for key in VELOCITY_SMOOTHER_DELTA:
            if key not in smoother:
                raise KeyError(key)
    except (KeyError, TypeError) as error:
        raise ValueError('the nav2 parameters have no velocity_smoother with %s' % error) from None
    smoother.update(copy.deepcopy(VELOCITY_SMOOTHER_DELTA))
    return params


def source_path() -> str:
    """Return the installed ``ben_project11`` nav2 parameter file."""
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory(SOURCE_PACKAGE), 'config', SOURCE_FILE)


def write_params(directory: str, source_file: str = None, map_yaml: str = '',
                 ais: tuple = None, label: str = '') -> str:
    """
    Write the demo's nav2 parameters under ``directory`` and return the file's path.

    ``map_yaml`` is the static costmap map (``demo_costmap.write_occupancy_map``); empty
    leaves both costmaps without it. ``ais`` is one boat's ``(contacts topic, own MMSI)``
    (``nav2_params``), and ``label`` (the boat's name) goes into the file name so the
    per-boat files are told apart. The name carries a hash of the content, so a start
    with the same inputs reuses the file and two demos never overwrite each other's.
    """
    if label and not re.fullmatch(r'[A-Za-z0-9_]+', label):
        raise ValueError('a parameter file label is letters, digits and _, got %r' % label)
    with open(source_file or source_path()) as f:
        source = yaml.safe_load(f)
    text = yaml.safe_dump(nav2_params(source, map_yaml, ais), default_flow_style=False,
                          sort_keys=False)
    digest = hashlib.sha256(text.encode()).hexdigest()[:12]
    os.makedirs(directory, exist_ok=True)
    path = os.path.join(directory, 'nav2_params-%s%s.yaml'
                        % (label + '-' if label else '', digest))
    try:
        with open(path) as f:
            if f.read() == text:
                return path
    except OSError:
        pass            # absent, or unreadable: written below
    tmp = '%s.%d.tmp' % (path, os.getpid())
    try:
        with open(tmp, 'w') as f:
            f.write(text)
            f.flush()
            os.fsync(f.fileno())
        os.replace(tmp, path)
    except BaseException:
        try:
            os.unlink(tmp)
        except OSError:
            pass
        raise
    return path


def lifecycle_nodes_per_boat(base: int, enable_nav: bool) -> int:
    """Return how many lifecycle nodes the launch manager owns per boat."""
    return base + (NAV_MANAGED_NODES_PER_BOAT if enable_nav else 0)


def container_name(boat: str) -> str:
    """Return the fully qualified name of one boat's nav2 container (composed bring-up)."""
    return '/%s/%s' % (boat, CONTAINER_NAME)


def nav_node_names(boat: str) -> Dict[str, str]:
    """Return ``{short name: fully qualified name}`` of one boat's nav2 lifecycle nodes."""
    return {n: '/%s/%s' % (boat, n) for n in NAV2_SERVERS + NAV2_COSTMAPS}


def static_map_parameters(map_yaml: str) -> dict:
    """
    Return the parameters of the one shared map server (``demo_nav_map_launch.py``).

    ``topic_name`` is relative to the node's namespace ``STATIC_MAP_NAMESPACE`` and so
    resolves to ``STATIC_MAP_TOPIC``, the name every boat's static layer subscribes.
    """
    return {
        'yaml_filename': map_yaml,
        'topic_name': STATIC_MAP_TOPIC[len(STATIC_MAP_NAMESPACE) + 1:],
        'frame_id': STATIC_MAP_FRAME,
    }


def zmq_port_offset(index: int) -> int:
    """Return the ZeroMQ port offset of the ``index``-th boat that runs (the first keeps 0)."""
    if index < 0:
        raise ValueError('a boat index is not negative')
    return index * ZMQ_PORT_STEP


def zmq_shim_path(prefix: str) -> str:
    """Return where the ZeroMQ port shim is installed under a package ``prefix``."""
    return os.path.join(prefix, 'lib', 'marine_simulation', ZMQ_SHIM_LIBRARY)


def preload(shim: str, existing: str = '') -> str:
    """Return an ``LD_PRELOAD`` value that has ``shim`` first and keeps what was there."""
    kept = [p for p in existing.replace(':', ' ').split() if p != shim]
    return ' '.join([shim] + kept)
