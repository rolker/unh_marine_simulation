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
The demo's one fused CUBE grid (``marine_simulation.demo_cube`` and ``demo_cube_launch.py``).

Pins the survey frame (a level east-north-up frame at the target's centre, at ellipsoid
altitude 0, what every ``<boat>/map`` is), the window that covers the target area, the
CUBE's parameters, and the launch's assembly. Runs under plain pytest; no ROS graph.
"""

import importlib.util
import math
import pathlib

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, LogInfo
from launch_ros.actions import LifecycleNode, LifecycleTransition, Node
from launch_ros.utilities import evaluate_parameters
from marine_simulation import demo_cube
import pytest

PACKAGE = pathlib.Path(__file__).resolve().parents[1]
CONFIG = PACKAGE / 'config'
POLYGON = str(CONFIG / 'demo_target_polygon_camp.json')
PARAMS = str(CONFIG / 'demo_params.yaml')

PORTSMOUTH = (43.0737, -70.7055)


# --- the frame --------------------------------------------------------------------------

def test_ecef_round_trips_and_matches_the_stacks_wgs84():
    lat, lon = PORTSMOUTH
    x, y, z = demo_cube.to_ecef(lat, lon, 0.0)
    assert math.hypot(x, y, z) == pytest.approx(6368000.0, abs=5000.0)   # on the ellipsoid
    back = demo_cube.from_ecef(x, y, z)
    assert back[0] == pytest.approx(lat, abs=1e-9)
    assert back[1] == pytest.approx(lon, abs=1e-9)
    assert back[2] == pytest.approx(0.0, abs=1e-4)
    wgs84 = pytest.importorskip('marine_autonomy.wgs84')     # the stack's own conversion
    assert wgs84.toECEFfromDegrees(lat, lon, 0.0) == pytest.approx((x, y, z), abs=1e-3)


def test_the_survey_frame_is_east_north_up_at_its_origin():
    lat, lon = PORTSMOUTH
    # The WGS84 radii of curvature at lat, written out independently of the module: the
    # prime vertical N (east-west) and the meridian M (north-south). 100 m east: longitude
    # grows by 100 / (N cos lat) radians; 100 m north: latitude by 100 / M; 10 m up:
    # altitude 10. The ENU convention of the ROS map frames. (This used to take a sphere's
    # 111320 m per degree, which is 0.16 % off the ellipsoid's east-west degree at 43 N:
    # 1.9e-6 degrees at 100 m, ten times the tolerance, so it failed against a correct
    # module; the test was not registered with CTest, so colcon test never ran it.)
    a, f = 6378137.0, 1.0 / 298.257223563
    e2 = f * (2.0 - f)
    s2 = math.sin(math.radians(lat)) ** 2
    prime_vertical = a / math.sqrt(1.0 - e2 * s2)
    meridian = a * (1.0 - e2) / (1.0 - e2 * s2) ** 1.5
    east = demo_cube.local_to_lat_lon(lat, lon, 100.0, 0.0)
    # the tangent plane leaves the ellipsoid by 100^2 / 2R (under a millimetre): 1e-8 degrees
    assert east[0] == pytest.approx(lat, abs=2e-8)
    east_degrees = math.degrees(100.0 / (prime_vertical * math.cos(math.radians(lat))))
    assert east[1] == pytest.approx(lon + east_degrees, abs=2e-8)
    north = demo_cube.local_to_lat_lon(lat, lon, 0.0, 100.0)
    assert north[0] == pytest.approx(lat + math.degrees(100.0 / meridian), abs=2e-8)
    assert north[1] == pytest.approx(lon, abs=2e-8)
    up = demo_cube.local_to_lat_lon(lat, lon, 0.0, 0.0, 10.0)
    assert up[2] == pytest.approx(10.0, abs=1e-3)
    q = demo_cube.enu_quaternion(lat, lon)
    assert math.sqrt(sum(c * c for c in q)) == pytest.approx(1.0)


@pytest.mark.parametrize('lat, lon', [(0.0, 0.0), (89.0, 10.0), (-45.0, 170.0), (43.07, -70.7),
                                      (10.0, -179.0)])
def test_the_rotation_is_proper_everywhere(lat, lon):
    q = demo_cube.enu_quaternion(lat, lon)
    e = demo_cube.rotate(q, (1.0, 0.0, 0.0))
    n = demo_cube.rotate(q, (0.0, 1.0, 0.0))
    u = demo_cube.rotate(q, (0.0, 0.0, 1.0))
    # unit, orthogonal, right handed, and 'up' points away from the earth's centre
    for v in (e, n, u):
        assert math.sqrt(sum(c * c for c in v)) == pytest.approx(1.0)
    assert sum(a * b for a, b in zip(e, n)) == pytest.approx(0.0, abs=1e-12)
    cross = (e[1] * n[2] - e[2] * n[1], e[2] * n[0] - e[0] * n[2], e[0] * n[1] - e[1] * n[0])
    assert cross == pytest.approx(u, abs=1e-12)
    x, y, z = demo_cube.to_ecef(lat, lon)
    r = math.hypot(x, y, z)
    assert sum(a * b for a, b in zip(u, (x / r, y / r, z / r))) == pytest.approx(1.0, abs=1e-4)


def test_the_transform_tuple_is_what_the_static_publisher_gets():
    lat, lon = PORTSMOUTH
    x, y, z, qx, qy, qz, qw = demo_cube.survey_frame_transform(lat, lon)
    assert (x, y, z) == demo_cube.to_ecef(lat, lon, 0.0)
    args = demo_cube.static_frame_arguments(lat, lon)
    assert args[-4:] == ['--frame-id', 'earth', '--child-frame-id', 'demo_survey']
    assert args[:2] == ['--x', repr(x)] and args[12:14] == ['--qw', repr(qw)]
    assert isinstance(demo_cube.static_frame_node(lat, lon), Node)


# --- the window -------------------------------------------------------------------------

def test_the_shipped_target_gives_a_window_that_covers_it_with_the_margin():
    bounds = demo_cube.target_bounds(POLYGON)
    assert bounds[0] < bounds[2] and bounds[1] < bounds[3]
    ns, ew = demo_cube.half_extents_m(bounds)
    # the shipped polygon is about 1408 m north-south by 1774 m east-west
    assert 650.0 < ns < 750.0 and 850.0 < ew < 950.0
    assert demo_cube.window_radius_m(bounds, 100.0) == math.ceil(max(ns, ew) + 100.0)
    assert demo_cube.window_radius_m(bounds, 0.0) == math.ceil(max(ns, ew))
    lat, lon = demo_cube.centre(bounds)
    assert bounds[0] < lat < bounds[2] and bounds[1] < lon < bounds[3]


@pytest.mark.parametrize('margin', [-1.0, float('nan'), float('inf')])
def test_a_bad_margin_is_refused(margin):
    with pytest.raises(ValueError, match='window_margin_m'):
        demo_cube.window_radius_m((43.0, -70.7, 43.01, -70.69), margin)


def test_a_target_file_that_cannot_be_used_is_refused(tmp_path):
    with pytest.raises(ValueError, match='target area file'):
        demo_cube.target_bounds(str(tmp_path / 'absent.json'))
    empty = tmp_path / 'empty.json'
    empty.write_text('{"children": []}')
    with pytest.raises(ValueError):
        demo_cube.target_bounds(str(empty))


# --- the CUBE ---------------------------------------------------------------------------

def test_the_cube_lives_in_the_survey_frame_with_a_fixed_window():
    params = demo_cube.cube_parameters(1000.0, 2.0, 0.5)
    assert params == {'map_frame': 'demo_survey', 'window_frame': 'demo_survey',
                      'base_link_frame': 'demo_survey', 'ca_window_radius_m': 1000.0,
                      'cell_size': 2.0, 'grid_publish_interval': 0.5}
    for bad in (0.0, -2.0, float('nan')):
        with pytest.raises(ValueError, match='cell_size'):
            demo_cube.cube_parameters(1000.0, bad, 0.5)
        with pytest.raises(ValueError, match='grid_publish_interval'):
            demo_cube.cube_parameters(1000.0, 2.0, bad)


def test_the_cube_node_takes_the_params_file_first_and_the_shared_topics():
    node, transition = demo_cube.cube_node(PARAMS, 1000.0, 2.0, 0.5)
    assert isinstance(node, LifecycleNode) and isinstance(transition, LifecycleTransition)
    context = LaunchContext()
    node._perform_substitutions(context)
    assert node.node_name == '/demo/mbes/cube_bathymetry'
    assert node.expanded_remapping_rules == [('soundings', '/demo/mbes/soundings'),
                                             ('grid', '/demo/mbes/grid')]
    # [params file, the demo's own values]; launch_ros normalizes a dict's keys and values
    # into substitutions at construction, so they are read back evaluated, as the node
    # would get them (indexing the raw dict by name was a KeyError on every launch_ros)
    given = evaluate_parameters(context, node._Node__parameters)
    assert len(given) == 2 and isinstance(given[1], dict)
    assert str(given[0]) == PARAMS
    assert given[1] == demo_cube.cube_parameters(1000.0, 2.0, 0.5)
    assert given[1]['window_frame'] == 'demo_survey'


def test_cube_actions_are_the_frame_then_the_cube():
    actions = demo_cube.cube_actions(POLYGON, PARAMS)
    assert [type(a) for a in actions] == [LogInfo, Node, LifecycleNode, LifecycleTransition]
    radius = demo_cube.window_radius_m(demo_cube.target_bounds(POLYGON))
    assert radius == demo_cube.cube_parameters(radius, 2.0, 0.5)['ca_window_radius_m']


# --- the launch file --------------------------------------------------------------------

def _launch_module():
    spec = importlib.util.spec_from_file_location(
        'cube_launch_for_test', str(PACKAGE / 'launch' / 'demo_cube_launch.py'))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_the_launch_declares_its_arguments_with_the_demo_defaults():
    launch = _launch_module()
    declared = {a.name: a.default_value[0].text for a in
                launch.generate_launch_description().entities
                if isinstance(a, DeclareLaunchArgument)}
    assert declared == {'target_area_file': '', 'params_file': '', 'cell_size': '2.0',
                        'window_margin_m': '100.0', 'grid_publish_interval': '0.5'}


def test_the_launch_builds_the_cube_group_from_the_given_files(tmp_path):
    launch = _launch_module()
    context = LaunchContext()
    context.launch_configurations.update({
        'target_area_file': POLYGON, 'params_file': PARAMS, 'cell_size': '2.0',
        'window_margin_m': '50', 'grid_publish_interval': '0.25'})
    actions = launch.launch_setup(context)
    assert [type(a) for a in actions] == [LogInfo, Node, LifecycleNode, LifecycleTransition]
    for bad, message in (({'cell_size': 'two'}, 'cell_size'),
                         ({'grid_publish_interval': '0'}, 'grid_publish_interval'),
                         ({'target_area_file': str(tmp_path / 'nope.json')}, 'target_area_file')):
        context = LaunchContext()
        context.launch_configurations.update({
            'target_area_file': POLYGON, 'params_file': PARAMS, 'cell_size': '2.0',
            'window_margin_m': '50', 'grid_publish_interval': '0.25', **bad})
        with pytest.raises(ValueError, match=message):
            launch.launch_setup(context)
