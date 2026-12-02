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
Serve the demo's costmap map to every boat's nav2 stack (the manager's ``nav_map`` group).

One ``nav2_map_server`` (``/demo/nav/map_server``, a lifecycle node the manager converges)
publishes the land-and-shallows map ``marine_simulation.demo_costmap`` builds from the truth
grid, on ``/demo/nav/static_map`` in the ``demo_survey`` frame, transient-local, so the
static layer of each boat's costmaps (``demo_nav``) folds it in whenever it comes up. The
map is built here with the same inputs the boats launch uses for its nav2 parameters and
the watchdogs' line clipping (grid, target area centre, threshold, margin, resolution), so
the cached file is the same one: this launch only has to say the same thing.

Why one server outside the nav2 containers: four map servers, one composed into each
boat's container, loaded the same 4.5 MB image at once through ImageMagick and one of
them segfaulted its whole container (2026-10-21, run 5), taking that boat's navigation
with it. One plain process, started before the boats, cannot do that.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import LogInfo
from launch.actions import OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch.substitutions import TextSubstitution
from launch_ros.actions import LifecycleNode
from marine_simulation import demo_costmap
from marine_simulation import demo_cube
from marine_simulation import demo_nav
from marine_simulation import demo_support
from marine_simulation import roster
from marine_simulation import survey_area


def _number(context, name: str, low: float = None) -> float:
    text = LaunchConfiguration(name).perform(context).strip()
    try:
        value = float(text)
    except ValueError:
        raise ValueError('%s must be a number, got %r' % (name, text)) from None
    if value != value or value in (float('inf'), float('-inf')):
        raise ValueError('%s must be a finite number, got %r' % (name, text))
    if low is not None and value < low:
        raise ValueError('%s must be at least %g, got %g' % (name, low, value))
    return value


def charted_objects_dir() -> str:
    """Return asv_sim's installed ENC cells, the ones the simulator's charted objects use."""
    enc_dir = os.path.join(get_package_share_directory('asv_sim'), 'enc')
    if not os.path.isdir(enc_dir):
        raise RuntimeError('charted_objects is on but %s is not installed; rebuild asv_sim or '
                           'launch with charted_objects:=false' % enc_dir)
    return enc_dir


def map_server_node(map_yaml: str) -> LifecycleNode:
    """Return the one map server, in ``demo_nav.STATIC_MAP_NAMESPACE``."""
    return LifecycleNode(
        package=demo_nav.MAP_SERVER_PACKAGE, executable=demo_nav.MAP_SERVER_EXECUTABLE,
        name=demo_nav.STATIC_MAP_NODE, namespace=demo_nav.STATIC_MAP_NAMESPACE,
        emulate_tty=True, parameters=[demo_nav.static_map_parameters(map_yaml)])


def launch_setup(context, *args, **kwargs):
    """Build (or reuse) the map and return the server; refuse what cannot be used."""
    target_file = LaunchConfiguration('target_file').perform(context).strip()
    if target_file:
        target_file = os.path.abspath(os.path.expanduser(target_file))
    else:
        target_file = survey_area.default_file()
    demo_support.require_file(target_file, 'target_file')
    grid_file, grid_message = demo_costmap.resolve_grid(
        LaunchConfiguration('mbes_grid_file').perform(context).strip(), os.environ)
    min_depth = _number(context, 'costmap_min_depth')
    margin = _number(context, 'costmap_margin', low=0.0)
    enc_dir = ''
    if roster.parse_bool(LaunchConfiguration('charted_objects').perform(context).strip(),
                         'charted_objects'):
        enc_dir = charted_objects_dir()
    lat, lon = demo_cube.centre(demo_cube.target_bounds(target_file))
    map_yaml = demo_costmap.write_occupancy_map(
        grid_file, os.path.join(demo_support.state_dir(), 'nav'), lat, lon,
        min_depth_m=min_depth, margin_m=margin,
        resolution_m=demo_nav.GLOBAL_COSTMAP_RESOLUTION_M, enc_dir=enc_dir,
        enc_footprints=demo_costmap.ENC_FOOTPRINTS)
    return [LogInfo(msg='%s; costmap map %s (origin %.6f, %.6f; shallower than %g m%s and %g m '
                        'around it occupied) served on %s in frame %s'
                        % (grid_message, map_yaml, lat, lon, min_depth,
                           ', the charted objects of %s' % enc_dir if enc_dir else '',
                           margin, demo_nav.STATIC_MAP_TOPIC, demo_nav.STATIC_MAP_FRAME)),
            map_server_node(map_yaml)]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'target_file', default_value=TextSubstitution(text=''),
            description='The CAMP file of the target area; its bounding box centre is the '
                        "origin the map is built at, the same point every boat's map frame "
                        'is anchored at (default: the installed demo polygon).'),
        DeclareLaunchArgument(
            'mbes_grid_file', default_value=TextSubstitution(text=''),
            description='The ground-truth grid the map is built from, chosen as the boats '
                        'launch chooses it (empty: $MBES_DEMO_GRID, else the demo truth grid, '
                        'else the grid as built before its land was raised, else the packaged '
                        'chart grid).'),
        DeclareLaunchArgument(
            'costmap_min_depth',
            default_value=TextSubstitution(text=repr(demo_costmap.DEFAULT_MIN_DEPTH_M)),
            description='Water shallower than this (metres, MLLW) is an obstacle.'),
        DeclareLaunchArgument(
            'costmap_margin',
            default_value=TextSubstitution(text=repr(demo_costmap.DEFAULT_MARGIN_M)),
            description='How far (metres) the obstacles are grown around land and shallows.'),
        DeclareLaunchArgument(
            'charted_objects', default_value=TextSubstitution(text='true'),
            description='The piers, pontoons, piles, buoys, beacons, rocks and wrecks of the '
                        'ENC cells installed with asv_sim are obstacles in the map too, as they '
                        'are for the boats; the same value as the boats launch, or the map '
                        'the planners read is not the one the survey sections were cut by.'),
        OpaqueFunction(function=launch_setup),
    ])
