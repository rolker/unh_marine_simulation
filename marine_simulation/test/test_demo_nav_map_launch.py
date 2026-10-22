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
"""The map server launch: one shared server, the same map file the boats launch builds."""

import importlib.util
import os
import pathlib

from launch import LaunchContext
from launch.actions import LogInfo
from launch_ros.actions import LifecycleNode
from launch_ros.utilities import evaluate_parameters
from marine_simulation import demo_costmap
from marine_simulation import demo_cube
from marine_simulation import demo_nav
import pytest

PACKAGE = pathlib.Path(__file__).resolve().parents[1]
_spec = importlib.util.spec_from_file_location(
    'demo_nav_map_launch', PACKAGE / 'launch' / 'demo_nav_map_launch.py')
launch = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(launch)
TARGET = PACKAGE / 'config' / 'demo_target_polygon_camp.json'


def _context(**values):
    context = LaunchContext()
    defaults = {'target_file': '', 'mbes_grid_file': '', 'costmap_min_depth': '1.0',
                'costmap_margin': '30.0', 'charted_objects': 'true'}
    defaults.update(values)
    context.launch_configurations.update(defaults)
    return context


@pytest.fixture
def stubs(monkeypatch, tmp_path):
    """Keep the map out of the state directory and record how it is built."""
    calls = []
    grid = tmp_path / 'grid.tiff'
    grid.write_bytes(b'x')

    def write_map(grid_file, directory, origin_lat, origin_lon, **kw):
        calls.append((grid_file, directory, origin_lat, origin_lon, kw))
        return os.path.join(directory, 'costmap-stub.yaml')

    monkeypatch.setattr(launch.demo_costmap, 'write_occupancy_map', write_map)
    monkeypatch.setattr(launch.demo_support, 'state_dir', lambda home=None: str(tmp_path / 's'))
    monkeypatch.setattr(launch, 'charted_objects_dir', lambda: '/share/asv_sim/enc')
    return calls, str(grid)


def test_the_server_is_one_lifecycle_node_in_the_shared_namespace():
    node = launch.map_server_node('/s/nav/costmap-a.yaml')
    assert isinstance(node, LifecycleNode)
    assert (node.node_package, node.node_executable) == (demo_nav.MAP_SERVER_PACKAGE,
                                                         demo_nav.MAP_SERVER_EXECUTABLE)
    context = LaunchContext()

    def text(value):
        if isinstance(value, str):
            return value
        return ''.join(p.perform(context) for p in value)
    assert text(node._Node__node_name) == demo_nav.STATIC_MAP_NODE
    assert text(node._Node__node_namespace) == demo_nav.STATIC_MAP_NAMESPACE
    (params,) = evaluate_parameters(context, node._Node__parameters)
    assert dict(params) == demo_nav.static_map_parameters('/s/nav/costmap-a.yaml')


def test_the_map_is_built_as_the_boats_launch_builds_it(stubs):
    calls, grid = stubs
    actions = launch.launch_setup(_context(mbes_grid_file=grid, costmap_min_depth='1.5',
                                           costmap_margin='12'))
    (call,) = calls
    grid_file, directory, lat, lon, kw = call
    assert grid_file == grid and directory.endswith(os.path.join('s', 'nav'))
    assert (lat, lon) == demo_cube.centre(demo_cube.target_bounds(str(TARGET)))
    assert kw == {'min_depth_m': 1.5, 'margin_m': 12.0,
                  'resolution_m': demo_nav.GLOBAL_COSTMAP_RESOLUTION_M,
                  'enc_dir': '/share/asv_sim/enc',     # the charted objects, as the boats
                  'enc_footprints': demo_costmap.ENC_FOOTPRINTS}   # less the buoys, as the boats
    assert isinstance(actions[0], LogInfo) and isinstance(actions[-1], LifecycleNode)
    (params,) = evaluate_parameters(LaunchContext(), actions[-1]._Node__parameters)
    assert params['yaml_filename'].endswith('costmap-stub.yaml')


@pytest.mark.parametrize('values', [{'costmap_margin': '-1'}, {'costmap_min_depth': 'nan'},
                                    {'costmap_margin': 'wide'}])
def test_bad_numbers_are_refused(stubs, values):
    _, grid = stubs
    with pytest.raises(ValueError, match='costmap'):
        launch.launch_setup(_context(mbes_grid_file=grid, **values))


def test_a_missing_target_or_grid_is_refused(stubs, tmp_path):
    _, grid = stubs
    with pytest.raises(ValueError, match='target_file'):
        launch.launch_setup(_context(mbes_grid_file=grid, target_file=str(tmp_path / 'no.json')))
    with pytest.raises(ValueError, match='mbes_grid_file'):
        launch.launch_setup(_context(mbes_grid_file=str(tmp_path / 'no.tif')))


def test_without_charted_objects_the_map_is_the_bathymetry_alone(stubs):
    calls, grid = stubs
    launch.launch_setup(_context(mbes_grid_file=grid, charted_objects='false'))
    assert calls[0][4]['enc_dir'] == ''
    with pytest.raises(ValueError, match='charted_objects'):
        launch.launch_setup(_context(mbes_grid_file=grid, charted_objects='maybe'))


def test_the_arguments_are_the_ones_the_manager_passes():
    declared = {e.name for e in launch.generate_launch_description().entities
                if hasattr(e, 'default_value')}
    assert declared == {'target_file', 'mbes_grid_file', 'costmap_min_depth', 'costmap_margin',
                        'charted_objects'}


def test_the_depth_threshold_default_is_the_boats_launchs():
    declared = {e.name: e for e in launch.generate_launch_description().entities
                if hasattr(e, 'default_value')}
    assert declared['costmap_min_depth'].default_value[0].text == '1.0'
