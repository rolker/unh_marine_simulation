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

"""Unit tests for marine_simulation.demo_nav (the nav2 parameter delta and node names)."""

import copy
import pathlib
import re

from marine_simulation import demo_nav
import pytest
import yaml

SOURCE = yaml.safe_load("""
bt_task_navigator:
  ros__parameters:
    global_frame: <tf_prefix>/map
    navigators: ["run_tasks"]
    run_tasks:
      plugin: "marine_nav_bt_task_navigator::TaskNavigator"
local_costmap:
  local_costmap:
    ros__parameters:
      width: 350
      resolution: 0.5
      plugins: ["chart_layer", "inflation_layer"]
      chart_layer: {plugin: "s57_layer::S57Layer", enabled: true}
      inflation_layer: {plugin: "nav2_costmap_2d::InflationLayer"}
global_costmap:
  global_costmap:
    ros__parameters:
      width: 5000
      height: 5000
      resolution: 1.0
      plugins: ["chart_layer", "inflation_layer"]
      chart_layer: {plugin: "s57_layer::S57Layer", enabled: true}
      inflation_layer: {plugin: "nav2_costmap_2d::InflationLayer"}
planner_server:
  ros__parameters:
    planner_plugins: ["GridBased"]
    GridBased:
      plugin: "nav2_smac_planner::SmacPlannerHybrid"
      tolerance: 1.5
      minimum_turning_radius: 5.0
controller_server:
  ros__parameters:
    controller_frequency: 5.0
    goal_checker_plugins: ["general_goal_checker"]
    general_goal_checker:
      stateful: true
      xy_goal_tolerance: 4.5
      yaw_goal_tolerance: 5.0
    FollowPath:
      plugin: "marine_nav_crabbing_path_follower::CrabbingPathFollower"
      default_speed: 2.75
      visualization: true
      pid:
        p: -6.0
        i: -0.5
velocity_smoother:
  ros__parameters:
    smoothing_frequency: 10.0
    max_velocity: [2.75, 0.0, 0.45]
    min_velocity: [-0.5, 0.0, -0.45]
    max_accel: [0.8, 0.0, 0.2]
    max_decel: [-0.45, 0.0, -0.2]
""")


def test_the_delta_drops_the_chart_layer_and_shrinks_only_the_global_window():
    out = demo_nav.nav2_params(SOURCE)
    for costmap in ('local_costmap', 'global_costmap'):
        node = out[costmap][costmap]['ros__parameters']
        assert node['plugins'] == ['inflation_layer']
        assert 'chart_layer' not in node
    node = out['global_costmap']['global_costmap']['ros__parameters']
    assert node['width'] == node['height'] == demo_nav.GLOBAL_COSTMAP_SIZE_M
    assert node['resolution'] == demo_nav.GLOBAL_COSTMAP_RESOLUTION_M
    # the local costmap, the one the controller avoids obstacles in, is Ben's
    assert out['local_costmap']['local_costmap']['ros__parameters']['resolution'] == 0.5


def test_everything_outside_the_delta_is_the_source():
    out = demo_nav.nav2_params(SOURCE)
    expected = copy.deepcopy(SOURCE)
    for costmap in ('local_costmap', 'global_costmap'):
        node = expected[costmap][costmap]['ros__parameters']
        node['plugins'] = ['inflation_layer']
        del node['chart_layer']
    expected['planner_server']['ros__parameters']['GridBased'] = {
        'plugin': demo_nav.PLANNER_PLUGIN, 'tolerance': 1.5, 'use_astar': True,
        'allow_unknown': True}
    expected['global_costmap']['global_costmap']['ros__parameters'].update(
        width=demo_nav.GLOBAL_COSTMAP_SIZE_M, height=demo_nav.GLOBAL_COSTMAP_SIZE_M,
        resolution=demo_nav.GLOBAL_COSTMAP_RESOLUTION_M)
    controller = expected['controller_server']['ros__parameters']
    controller['FollowPath'].update(demo_nav.FOLLOW_PATH_DELTA)
    controller['FollowPath']['pid'].update(demo_nav.FOLLOW_PATH_PID_DELTA)
    controller['FollowPath'].update(demo_nav.AVOIDANCE_PARAMETERS)
    controller['FollowPath'].update(
        plugin=demo_nav.AVOIDANCE_CONTROLLER, primary_controller=demo_nav.CRABBING_FOLLOWER,
        marine_control={'namespace': 'crabbing'})
    controller['general_goal_checker']['xy_goal_tolerance'] = demo_nav.XY_GOAL_TOLERANCE_M
    controller['goal_checker_plugins'] = ['general_goal_checker', 'end_gate_goal_checker']
    controller['end_gate_goal_checker'] = demo_nav.END_GATE_PARAMETERS
    expected['bt_task_navigator']['ros__parameters']['run_tasks'].update(
        transit_goal_checker_id='general_goal_checker',
        survey_line_goal_checker_id='end_gate_goal_checker')
    expected['velocity_smoother']['ros__parameters'].update(demo_nav.VELOCITY_SMOOTHER_DELTA)
    assert out == expected


# -- the static costmap layer (land from the truth grid) --------------------------------

def test_with_a_map_the_static_layer_takes_the_chart_layers_place_in_both_costmaps():
    out = demo_nav.nav2_params(SOURCE, '/state/nav/costmap-abc.yaml')
    for costmap in ('local_costmap', 'global_costmap'):
        node = out[costmap][costmap]['ros__parameters']
        assert node['plugins'] == ['static_layer', 'inflation_layer']   # chart's slot
        assert 'chart_layer' not in node
        assert node['static_layer'] == demo_nav.STATIC_LAYER_PARAMETERS
        assert node['static_layer']['plugin'] == 'nav2_costmap_2d::StaticLayer'
        # absolute, with the bring-up's namespace placeholder: a relative name would resolve
        # under the costmap node's own namespace, where nothing publishes (run 4, 2026-10-21)
        assert node['static_layer']['map_topic'] == demo_nav.STATIC_MAP_TOPIC
        assert node['static_layer']['map_subscribe_transient_local'] is True
        # scale mode: the map's caution band is a cost the planner can leave, not lethal
        assert node['static_layer']['trinary_costmap'] is False
        assert node['inflation_layer']['inflation_radius'] == demo_nav.INFLATION_RADIUS_M == 40.0
    # the one shared map server runs outside the stack (demo_nav_map_launch.py): no block
    assert 'map_server' not in out
    # the map topic is absolute (the layer lives in the costmap node's namespace, run 4) and
    # not the map FRAME's name; the map is in the static demo_survey frame
    assert demo_nav.STATIC_MAP_TOPIC == '/demo/nav/static_map'
    assert demo_nav.STATIC_MAP_FRAME == 'demo_survey'


def test_without_a_map_nothing_of_the_static_layer_is_written():
    out = demo_nav.nav2_params(SOURCE)
    assert 'map_server' not in out
    for costmap in ('local_costmap', 'global_costmap'):
        node = out[costmap][costmap]['ros__parameters']
        assert 'static_layer' not in node and 'static_layer' not in node['plugins']


def test_everything_outside_the_delta_is_the_source_with_a_map_too():
    out = demo_nav.nav2_params(SOURCE, '/m.yaml')
    expected = demo_nav.nav2_params(SOURCE)
    for costmap in ('local_costmap', 'global_costmap'):
        node = expected[costmap][costmap]['ros__parameters']
        node['plugins'] = ['static_layer', 'inflation_layer']
        node['static_layer'] = dict(demo_nav.STATIC_LAYER_PARAMETERS)
        node['inflation_layer']['inflation_radius'] = demo_nav.INFLATION_RADIUS_M
    assert out == expected


@pytest.mark.parametrize('mutate', [
    lambda s: s['global_costmap']['global_costmap']['ros__parameters']['plugins'].append(
        'static_layer'),
    lambda s: s['local_costmap']['local_costmap']['ros__parameters'].update(
        static_layer={'plugin': 'x'}),
    lambda s: s.update(map_server={'ros__parameters': {'yaml_filename': '/theirs.yaml'}}),
])
def test_a_source_that_already_has_a_static_layer_or_map_server_is_refused(mutate):
    source = copy.deepcopy(SOURCE)
    mutate(source)
    with pytest.raises(ValueError):
        demo_nav.nav2_params(source, '/m.yaml')


def test_the_map_server_is_one_shared_node_outside_bens_stack():
    assert (demo_nav.MAP_SERVER_PACKAGE, demo_nav.MAP_SERVER_EXECUTABLE) == \
        ('nav2_map_server', 'map_server')
    assert demo_nav.STATIC_MAP_NODE_NAME == '/demo/nav/map_server'
    assert demo_nav.STATIC_MAP_NODE not in demo_nav.NAV2_SERVERS
    assert demo_nav.STATIC_MAP_NODE not in [n for _, _, n, _ in demo_nav.COMPOSED_NODES]


def test_static_map_parameters_publish_the_absolute_topic_in_the_survey_frame():
    params = demo_nav.static_map_parameters('/m.yaml')
    assert params == {'yaml_filename': '/m.yaml', 'topic_name': 'static_map',
                      'frame_id': 'demo_survey'}
    # relative to the server's namespace, the layers' absolute name
    assert demo_nav.STATIC_MAP_NAMESPACE + '/' + params['topic_name'] == \
        demo_nav.STATIC_MAP_TOPIC


def test_write_params_carries_the_map_and_is_a_different_file_with_it(tmp_path):
    source = tmp_path / 'src.yaml'
    source.write_text(yaml.safe_dump(SOURCE))
    without = demo_nav.write_params(str(tmp_path), str(source))
    with_map = demo_nav.write_params(str(tmp_path), str(source), map_yaml='/m.yaml')
    assert with_map != without
    written = yaml.safe_load(pathlib.Path(with_map).read_text())
    costmap = written['global_costmap']['global_costmap']['ros__parameters']
    assert costmap['static_layer']['map_topic'] == demo_nav.STATIC_MAP_TOPIC
    assert 'map_server' not in written       # the shared server is not in the boats' file
    assert 'static_layer' not in yaml.safe_load(pathlib.Path(without).read_text())[
        'global_costmap']['global_costmap']['ros__parameters']


def _composed_launch_module():
    import importlib.util
    path = pathlib.Path(__file__).resolve().parents[1] / 'launch' / 'demo_nav2_composed_launch.py'
    spec = importlib.util.spec_from_file_location('demo_nav2_composed_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_the_composed_stack_holds_no_map_server():
    from launch import LaunchContext
    from launch.utilities import perform_substitutions
    launch = _composed_launch_module()
    nodes = launch.composed_nodes('params', 'true', list(demo_nav.NAV2_SERVERS))
    names = [perform_substitutions(LaunchContext(), n.node_name) for n in nodes]
    assert names[-1] == demo_nav.LIFECYCLE_MANAGER_NAME
    assert names[:-1] == [n for _, _, n, _ in demo_nav.COMPOSED_NODES]
    assert demo_nav.STATIC_MAP_NODE not in names     # one shared server, outside (run 5)
    from launch_ros.utilities import evaluate_parameters
    (params,) = evaluate_parameters(LaunchContext(), nodes[-1].parameters)
    assert list(params['node_names']) == list(demo_nav.NAV2_SERVERS)  # Ben's list, untouched
    assert 'map_server' not in params['node_names']


# -- the speed chain (60 m lines at 20 m/s) ---------------------------------------------

def test_the_follower_is_set_up_for_the_survey_speed_old_to_new():
    follow = demo_nav.nav2_params(SOURCE)['controller_server']['ros__parameters']['FollowPath']
    assert SOURCE['controller_server']['ros__parameters']['FollowPath']['default_speed'] == 2.75
    assert follow['default_speed'] == demo_nav.SURVEY_SPEED_MPS == 10.0
    # the follower refuses a default_speed above its own bound of 20 m/s
    assert demo_nav.SURVEY_SPEED_MPS <= 20.0
    assert follow['lookahead_time'] == 2.0 and follow['lookahead_min_distance'] == 10.0
    assert follow['turn_speed_curvature_min_radius'] == 60.0
    assert follow['turn_speed_min_factor'] == 0.3
    assert follow['max_yaw_rate'] == demo_nav.MAX_YAW_RATE_RADS
    # Ben's cross-track gains are kept and scheduled against the speed they were tuned at
    assert follow['pid'] == {'p': -6.0, 'i': -0.5, 'gain_ref_speed': 2.75}
    # the follower is the avoidance controller's primary, configured under the same name
    assert follow['primary_controller'] == \
        'marine_nav_crabbing_path_follower::CrabbingPathFollower'


# -- the avoidance controller on the survey lines ---------------------------------------------

def _follow(source=SOURCE, *args):
    return demo_nav.nav2_params(source, *args)['controller_server']['ros__parameters'][
        'FollowPath']


def test_follow_path_is_the_avoidance_controller_wrapping_the_crabbing_follower():
    follow = _follow()
    assert follow['plugin'] == 'marine_nav_avoidance_controller::AvoidanceController'
    assert follow['primary_controller'] == \
        'marine_nav_crabbing_path_follower::CrabbingPathFollower'


@pytest.mark.parametrize('extra', [{}, {'/m.yaml': None}])
def test_the_followers_own_keys_stay_where_the_primary_reads_them(extra):
    # AvoidanceController::configure calls primary_->configure(parent, name_, ...) with its
    # own plugin name, so the follower reads FollowPath.<key> exactly as before
    args = ('/m.yaml',) if extra else ()
    follow = _follow(SOURCE, *args)
    for key, value in demo_nav.FOLLOW_PATH_DELTA.items():
        assert follow[key] == value, key
    assert follow['default_speed'] == demo_nav.SURVEY_SPEED_MPS  # the BT pushes it per line
    assert follow['pid'] == {'p': -6.0, 'i': -0.5, 'gain_ref_speed': 2.75}
    assert follow['visualization'] is True                       # Ben's, kept
    # its panel channel has a name of its own (the decorator advertises ~/control/FollowPath)
    assert follow['marine_control'] == {'namespace': 'crabbing'}


def test_the_followers_stall_settings_in_the_source_are_kept_beside_the_avoider():
    source = copy.deepcopy(SOURCE)
    stall = {'enabled': True, 'progress_window_s': 30.0, 'max_avoid_hold_s': 120.0}
    source['controller_server']['ros__parameters']['FollowPath']['stall'] = dict(stall)
    source['controller_server']['ros__parameters']['FollowPath']['marine_control'] = {
        'other': 1}
    follow = _follow(source)
    assert follow['stall'] == stall
    assert follow['marine_control'] == {'other': 1, 'namespace': 'crabbing'}


def test_the_avoidance_values_are_the_demos_and_inside_the_controllers_ranges():
    follow = _follow()
    expected = {
        'max_deviation': 60.0, 'along_track_spacing': 5.0, 'lateral_resolution': 2.0,
        'max_lateral_change': 4.0, 'anchor_behind_distance': 75.0,
        'line_following_weight': 1.0, 'obstacle_avoidance_weight': 25.0,
        'smoothness_weight': 10.0, 'chatter_damping_weight': 1.0, 'avoid_speed': 5.0}
    assert {k: follow[k] for k in expected} == expected
    # avoidance_controller.cpp kTunables' built-in ranges (no *_range is set by the demo)
    ranges = {'max_deviation': (0.1, 100.0), 'along_track_spacing': (0.1, 50.0),
              'lateral_resolution': (0.05, 10.0), 'max_lateral_change': (0.01, 50.0),
              'anchor_behind_distance': (0.0, 100.0), 'line_following_weight': (0.0, 1000.0),
              'obstacle_avoidance_weight': (0.0, 1000.0), 'smoothness_weight': (0.0, 1000.0),
              'chatter_damping_weight': (0.0, 1000.0), 'avoid_speed': (0.0, 20.0)}
    for key, (low, high) in ranges.items():
        assert low <= follow[key] <= high, key
        assert isinstance(follow[key], float), key        # a double parameter, not an int
    assert not any(k.endswith('_range') for k in follow)


def test_the_corridor_is_sized_for_the_hull_the_ais_envelope_and_the_window():
    a = demo_nav.AVOIDANCE_PARAMETERS
    ais = demo_nav.AIS_LAYER_PARAMETERS
    half_beam = 15.0 / 2.0
    # a boat lying along the line, cleared outright: its half beam, its envelope, ours
    assert a['max_deviation'] >= half_beam + ais['max_envelope'] + half_beam
    # a step is at least one lateral cell, or the corridor could never leave d = 0
    assert a['max_lateral_change'] >= a['lateral_resolution']
    slope = a['max_lateral_change'] / a['along_track_spacing']
    # the full deviation can be held at the boat from the pinned anchor behind it
    assert a['anchor_behind_distance'] * slope >= a['max_deviation'] - 1e-9
    # and a detour of the whole corridor comes back well inside the 175 m half window
    half_window = 350 / 2.0
    assert a['max_deviation'] / slope <= 0.5 * half_window
    # the AIS hull (contact_cost, not lethal) is worth leaving across the whole corridor
    w = a['obstacle_avoidance_weight'] / a['line_following_weight']
    assert ais['contact_cost'] < 253                    # not a wall to the corridor solver
    assert w * ais['contact_cost'] > a['max_deviation'] ** 2
    # slower while deviating than the survey
    assert 0.0 < a['avoid_speed'] < demo_nav.SURVEY_SPEED_MPS


@pytest.mark.parametrize('mutate, match', [
    (lambda f: f.update(plugin='some::Other'), 'not the'),
    (lambda f: f.update(plugin=demo_nav.AVOIDANCE_CONTROLLER), 'not the'),
    (lambda f: f.update(primary_controller='x'), 'already have'),
    (lambda f: f.update(max_deviation=6.0), 'already have'),
    (lambda f: f.update(marine_control='x'), 'marine_control'),
])
def test_a_follow_path_the_avoider_cannot_wrap_is_refused(mutate, match):
    broken = copy.deepcopy(SOURCE)
    mutate(broken['controller_server']['ros__parameters']['FollowPath'])
    with pytest.raises(ValueError, match=match):
        demo_nav.nav2_params(broken)


def test_the_shipped_ben_file_gets_the_avoider_around_its_follower():
    with open(demo_nav.source_path()) as f:
        source = yaml.safe_load(f)
    ben = source['controller_server']['ros__parameters']['FollowPath']
    follow = _follow(source)
    assert follow['plugin'] == demo_nav.AVOIDANCE_CONTROLLER
    assert follow['primary_controller'] == ben['plugin'] == demo_nav.CRABBING_FOLLOWER
    for key in set(ben) - {'plugin', 'default_speed', 'pid'}:
        assert follow[key] == ben[key], key
    for key in ben['pid']:
        assert follow['pid'][key] == ben['pid'][key], key


def test_the_turn_round_fits_between_the_lines_only_slowed():
    """At the model's 30 deg/s cap the turn radius is speed / 0.52; the slowed turn fits."""
    import math
    spacing = 60.0
    cap = math.radians(30.0)
    assert demo_nav.MAX_YAW_RATE_RADS == pytest.approx(cap, abs=0.01)
    full = demo_nav.SURVEY_SPEED_MPS / cap
    slowed = demo_nav.SURVEY_SPEED_MPS * demo_nav.FOLLOW_PATH_DELTA['turn_speed_min_factor'] / cap
    assert 2.0 * full < spacing            # at 10 m/s even a full-speed U-turn (38 m) fits
    assert 2.0 * slowed < spacing          # and the slowed one with room to spare
    chain = demo_nav.SPEED_CHAIN_MPS / cap
    assert 2.0 * chain > spacing           # at the chain's 20 m/s ceiling it would not: hence 10
    assert demo_nav.FOLLOW_PATH_DELTA['turn_speed_curvature_min_radius'] >= spacing
    # the section planner's run-out leaves room for the slowed turn inside the area
    assert 40.0 >= slowed * 2.0


def test_the_goal_tolerance_is_wider_than_one_control_step_at_speed():
    out = demo_nav.nav2_params(SOURCE)['controller_server']['ros__parameters']
    step = demo_nav.SURVEY_SPEED_MPS / out['controller_frequency']
    assert out['general_goal_checker']['xy_goal_tolerance'] == demo_nav.XY_GOAL_TOLERANCE_M
    assert demo_nav.XY_GOAL_TOLERANCE_M > 2.0 * step
    assert out['general_goal_checker']['yaw_goal_tolerance'] == 5.0     # untouched


def test_the_velocity_smoother_is_raised_to_the_survey_speed_old_to_new():
    old = SOURCE['velocity_smoother']['ros__parameters']
    new = demo_nav.nav2_params(SOURCE)['velocity_smoother']['ros__parameters']
    assert old['max_velocity'] == [2.75, 0.0, 0.45]
    assert new['max_velocity'] == [demo_nav.SPEED_CHAIN_MPS, 0.0, demo_nav.MAX_YAW_RATE_RADS]
    assert demo_nav.SPEED_CHAIN_MPS == 20.0 and demo_nav.SURVEY_SPEED_MPS == 10.0
    assert new['min_velocity'] == [-2.0, 0.0, -demo_nav.MAX_YAW_RATE_RADS]
    assert new['max_accel'] == [3.0, 0.0, 0.5] and new['max_decel'] == [-3.0, 0.0, -0.5]
    assert new['smoothing_frequency'] == 10.0                            # untouched
    # the lists in the module constant are not shared with the output
    new['max_velocity'][0] = 1.0
    assert demo_nav.VELOCITY_SMOOTHER_DELTA['max_velocity'][0] == 20.0


def test_the_planner_keeps_its_id_and_tolerance_but_is_navfn():
    out = demo_nav.nav2_params(SOURCE)['planner_server']['ros__parameters']
    assert out['planner_plugins'] == ['GridBased']
    assert out['GridBased']['plugin'] == 'nav2_navfn_planner::NavfnPlanner'
    assert out['GridBased']['tolerance'] == 1.5 and out['GridBased']['use_astar'] is True


def test_the_window_covers_the_whole_demo_target_from_any_start():
    # the target is about 1.8 km across and a boat can start at one corner of it; the planner's
    # goal is the far end of a line (through poses), up to 1.6 km from the starting line
    assert demo_nav.GLOBAL_COSTMAP_SIZE_M / 2.0 >= 2000.0
    cells = (demo_nav.GLOBAL_COSTMAP_SIZE_M / demo_nav.GLOBAL_COSTMAP_RESOLUTION_M) ** 2
    assert cells <= 2.6e6                       # what four planners kept up with


def test_the_source_is_not_changed():
    before = copy.deepcopy(SOURCE)
    demo_nav.nav2_params(SOURCE)
    assert SOURCE == before


@pytest.mark.parametrize('mutate', [
    lambda p: p.pop('local_costmap'),
    lambda p: p['planner_server']['ros__parameters'].pop('GridBased'),
    lambda p: p['global_costmap']['global_costmap']['ros__parameters'].pop('plugins'),
    lambda p: p['global_costmap']['global_costmap']['ros__parameters']['plugins'].remove(
        'chart_layer'),
    lambda p: p['global_costmap']['global_costmap']['ros__parameters'].pop('width'),
    lambda p: p['global_costmap']['global_costmap']['ros__parameters'].pop('resolution'),
    lambda p: p.pop('controller_server'),
    lambda p: p['controller_server']['ros__parameters'].pop('FollowPath'),
    lambda p: p['controller_server']['ros__parameters']['FollowPath'].pop('default_speed'),
    lambda p: p['controller_server']['ros__parameters'].pop('general_goal_checker'),
    lambda p: p['controller_server']['ros__parameters']['FollowPath'].update(pid='x'),
    lambda p: p.pop('velocity_smoother'),
    lambda p: p['velocity_smoother']['ros__parameters'].pop('max_accel'),
])
def test_a_source_that_no_longer_fits_the_delta_is_refused_not_ignored(mutate):
    broken = copy.deepcopy(SOURCE)
    mutate(broken)
    with pytest.raises(ValueError):
        demo_nav.nav2_params(broken)


def test_the_shipped_ben_file_takes_the_delta():
    """The real file (installed with ben_project11) still has what the delta removes."""
    with open(demo_nav.source_path()) as f:
        out = demo_nav.nav2_params(yaml.safe_load(f))
    assert out['global_costmap']['global_costmap']['ros__parameters']['plugins'] == [
        'inflation_layer']


def test_write_params_is_content_addressed_and_reused(tmp_path):
    source = tmp_path / 'ben.yaml'
    source.write_text(yaml.safe_dump(SOURCE))
    first = demo_nav.write_params(str(tmp_path / 'out'), str(source))
    again = demo_nav.write_params(str(tmp_path / 'out'), str(source))
    assert first == again and re.search(r'nav2_params-[0-9a-f]{12}\.yaml$', first)
    assert yaml.safe_load(open(first)) == demo_nav.nav2_params(SOURCE)
    assert [p.name for p in (tmp_path / 'out').iterdir()] == [first.rsplit('/', 1)[1]]


def test_write_params_rewrites_a_damaged_file_and_leaves_no_temporary(tmp_path):
    source = tmp_path / 'ben.yaml'
    source.write_text(yaml.safe_dump(SOURCE))
    path = demo_nav.write_params(str(tmp_path / 'out'), str(source))
    good = open(path).read()
    open(path, 'w').write(good[:20])            # a truncated file under the right name
    assert demo_nav.write_params(str(tmp_path / 'out'), str(source)) == path
    assert open(path).read() == good
    assert [p.name for p in (tmp_path / 'out').iterdir()] == [path.rsplit('/', 1)[1]]


def test_the_exclude_regex_matches_nav2_nodes_of_the_named_boats_only():
    regex = re.compile(demo_nav.nav_exclude_regex(['a', 'b_c']))
    for node in ('/a/controller_server', '/b_c/bt_task_navigator',
                 '/a/local_costmap/local_costmap', '/a/global_costmap/global_costmap'):
        assert regex.search(node), node
    for node in ('/a/mission_manager', '/a/helm_manager', '/c/controller_server',
                 '/a/sensors/mbes/cube_bathymetry', '/aa/controller_server',
                 '/a/controller_server_extra'):
        assert not regex.search(node), node


def test_every_nav2_server_of_ben_launch_is_listed():
    """The list is the lifecycle_nodes list of ben_project11's navigation_launch.py."""
    import os
    from ament_index_python.packages import get_package_share_directory
    path = os.path.join(get_package_share_directory('ben_project11'), 'launch',
                        'navigation_launch.py')
    text = open(path).read()
    start = text.index('lifecycle_nodes = [')
    block = text[start:text.index(']', start)]
    in_launch = set(re.findall(r"^\s*'([a-z_]+)',", block, re.M))
    assert in_launch == set(demo_nav.NAV2_SERVERS)


def test_node_counts_and_names():
    assert demo_nav.lifecycle_nodes_per_boat(9, False) == 9
    # mission_manager; the static costmap layer's map server is one node for every boat
    assert demo_nav.lifecycle_nodes_per_boat(9, True) == 10
    names = demo_nav.nav_node_names('a')
    assert names['controller_server'] == '/a/controller_server'
    assert len(names) == len(demo_nav.NAV2_SERVERS) + len(demo_nav.NAV2_COSTMAPS)


def test_the_bond_timeout_is_longer_than_nav2s_default_of_four_seconds():
    assert demo_nav.BOND_TIMEOUT_S > 4.0


# --- composed nav2 (issue 116) -------------------------------------------------------------

def test_the_composed_nodes_are_the_nav2_servers_but_manda_coverage():
    composed = [name for _, _, name, _ in demo_nav.COMPOSED_NODES]
    assert sorted(composed + list(demo_nav.COMPOSED_SEPARATE)) == sorted(demo_nav.NAV2_SERVERS)
    assert len(set(composed)) == len(composed)


def test_the_container_is_named_inside_the_boats_namespace():
    assert demo_nav.container_name('bluefin') == '/bluefin/nav2_container'


def _ben_navigation_launch():
    try:
        from ament_index_python.packages import get_package_share_directory
        return pathlib.Path(get_package_share_directory('ben_project11'), 'launch',
                            'navigation_launch.py').read_text()
    except Exception:       # noqa: B902  the platform package is not part of every checkout
        return None


def _noncomposed_nodes(source):
    """Return ``{name: (executable, {remapping pairs})}`` of ben's non-composed LifecycleNodes."""
    import ast
    nodes = {}
    for call in ast.walk(ast.parse(source)):
        if not (isinstance(call, ast.Call) and getattr(call.func, 'id', '') == 'LifecycleNode'):
            continue
        keywords = {k.arg: k.value for k in call.keywords}
        pairs = {(t.elts[0].value, t.elts[1].value)
                 for t in ast.walk(keywords.get('remappings', ast.Constant(None)))
                 if isinstance(t, ast.Tuple) and len(t.elts) == 2
                 and all(isinstance(e, ast.Constant) for e in t.elts)}
        nodes[keywords['name'].value] = pairs
    return nodes


def test_the_composed_nodes_and_remappings_match_bens_noncomposed_bringup():
    """A platform change that adds, drops or remaps a server must not leave the demo behind."""
    source = _ben_navigation_launch()
    if source is None:
        pytest.skip('ben_project11 is not installed')
    ben = _noncomposed_nodes(source)
    mine = {name: set(remaps) for _, _, name, remaps in demo_nav.COMPOSED_NODES}
    mine.update({name: set(remaps) for name, remaps in demo_nav.COMPOSED_SEPARATE.items()})
    assert mine == ben


def test_the_lifecycle_managers_list_is_bens_list_in_bens_order():
    source = _ben_navigation_launch()
    if source is None:
        pytest.skip('ben_project11 is not installed')
    import ast
    names = None
    for node in ast.walk(ast.parse(source)):
        if (isinstance(node, ast.Assign)
                and getattr(node.targets[0], 'id', '') == 'lifecycle_nodes'):
            names = [e.value for e in node.value.elts]
            break
    assert names is not None, 'ben_project11 no longer has a lifecycle_nodes list'
    assert names == list(demo_nav.NAV2_SERVERS)


def test_the_port_offsets_step_by_boat_and_the_first_boat_keeps_its_ports():
    assert [demo_nav.zmq_port_offset(i) for i in range(4)] == [0, 10, 20, 30]
    with pytest.raises(ValueError):
        demo_nav.zmq_port_offset(-1)


def test_the_preload_has_the_shim_first_and_keeps_the_rest_once():
    shim = '/p/libdemo_zmq_ports.so'
    assert demo_nav.preload(shim) == shim
    assert demo_nav.preload(shim, '/a.so:/b.so') == shim + ' /a.so /b.so'
    assert demo_nav.preload(shim, shim + ' /a.so') == shim + ' /a.so'
    assert demo_nav.zmq_shim_path('/prefix') == '/prefix/lib/marine_simulation/' + \
        demo_nav.ZMQ_SHIM_LIBRARY


# -- the AIS layer (the other boats, marine_simulation.ais_core) ---------------------------

AIS = ('/bluefin/ais/contacts', 900000001)


@pytest.mark.parametrize('map_yaml, plugins', [
    ('/m.yaml', ['static_layer', 'ais_layer', 'inflation_layer']),
    ('', ['ais_layer', 'inflation_layer']),
])
def test_with_ais_both_costmaps_get_the_layer_just_before_inflation(map_yaml, plugins):
    out = demo_nav.nav2_params(SOURCE, map_yaml, AIS)
    for costmap in ('local_costmap', 'global_costmap'):
        node = out[costmap][costmap]['ros__parameters']
        assert node['plugins'] == plugins
        layer = node['ais_layer']
        assert layer['plugin'] == 'ais_layer::AISLayer' and layer['enabled'] is True
        assert layer['topic'] == '/bluefin/ais/contacts'
        assert layer['ignore_mmsis'] == [900000001]


def test_the_ais_layer_is_the_same_in_both_costmaps():
    out = demo_nav.nav2_params(SOURCE, '/m.yaml', AIS)
    local = out['local_costmap']['local_costmap']['ros__parameters']['ais_layer']
    global_ = out['global_costmap']['global_costmap']['ros__parameters']['ais_layer']
    assert local == global_


def test_the_ais_layer_takes_bizzyboats_field_values_and_bounds_its_cost():
    layer = demo_nav.nav2_params(SOURCE, '', AIS)['global_costmap']['global_costmap'][
        'ros__parameters']['ais_layer']
    assert (layer['contact_cost'], layer['envelope_edge_cost']) == (252, 1)
    assert (layer['unknown_speed'], layer['max_envelope']) == (1.0, 40.0)
    assert (layer['max_age_class_a'], layer['max_prediction_time']) == (30.0, 30.0)
    assert layer['max_samples'] == 16
    # the corridor of a 40 m/s boat 3 s after its report stays closed: hulls < a beam apart
    assert 40.0 * 3.0 / layer['max_samples'] < 15.0


BIZZYBOAT = pathlib.Path(__file__).resolve().parents[5] / 'platforms_ws' / 'src' / \
    'unh_echoboats_project11' / 'bizzyboat_project11' / 'config' / 'nav2_overlay.yaml'


@pytest.mark.skipif(not BIZZYBOAT.is_file(), reason='bizzyboat_project11 is not checked out')
def test_the_field_values_are_still_bizzyboats():
    field = yaml.safe_load(BIZZYBOAT.read_text())
    for costmap in ('local_costmap', 'global_costmap'):
        theirs = field[costmap][costmap]['ros__parameters']['ais_layer']
        for key in ('plugin', 'contact_cost', 'envelope_edge_cost', 'unknown_speed',
                    'max_envelope'):
            assert demo_nav.AIS_LAYER_PARAMETERS[key] == theirs[key], (costmap, key)


def test_without_ais_no_layer_is_written():
    out = demo_nav.nav2_params(SOURCE, '/m.yaml')
    for costmap in ('local_costmap', 'global_costmap'):
        node = out[costmap][costmap]['ros__parameters']
        assert 'ais_layer' not in node and 'ais_layer' not in node['plugins']


def test_everything_outside_the_ais_layer_is_the_same_with_it():
    without = demo_nav.nav2_params(SOURCE, '/m.yaml')
    out = demo_nav.nav2_params(SOURCE, '/m.yaml', AIS)
    for costmap in ('local_costmap', 'global_costmap'):
        node = out[costmap][costmap]['ros__parameters']
        node['plugins'].remove('ais_layer')
        del node['ais_layer']
    assert out == without


@pytest.mark.parametrize('ais, match', [
    (('bluefin/ais/contacts', 1), 'absolute'),
    (('/b/ais/contacts', 0), 'MMSI'),
    (('/b/ais/contacts', 2 ** 32), 'MMSI'),
    (('/b/ais/contacts', True), 'MMSI'),
])
def test_a_bad_ais_topic_or_mmsi_is_refused(ais, match):
    with pytest.raises(ValueError, match=match):
        demo_nav.nav2_params(SOURCE, '', ais)


@pytest.mark.parametrize('mutate', [
    lambda s: s['local_costmap']['local_costmap']['ros__parameters'].update(ais_layer={}),
    lambda s: s['global_costmap']['global_costmap']['ros__parameters']['plugins'].append(
        'ais_layer'),
    lambda s: s['global_costmap']['global_costmap']['ros__parameters']['plugins'].remove(
        'inflation_layer'),
])
def test_a_source_the_ais_layer_does_not_fit_is_refused(mutate):
    source = copy.deepcopy(SOURCE)
    mutate(source)
    with pytest.raises(ValueError, match='ais_layer'):
        demo_nav.nav2_params(source, '', AIS)


def test_the_shipped_ben_file_takes_the_ais_layer():
    with open(demo_nav.source_path()) as f:
        out = demo_nav.nav2_params(yaml.safe_load(f), '/m.yaml', AIS)
    for costmap in ('local_costmap', 'global_costmap'):
        assert out[costmap][costmap]['ros__parameters']['plugins'] == [
            'static_layer', 'ais_layer', 'inflation_layer']


def test_write_params_writes_one_file_per_boat_with_ais(tmp_path):
    source = tmp_path / 'source.yaml'
    source.write_text(yaml.safe_dump(SOURCE))
    one = demo_nav.write_params(str(tmp_path / 'out'), str(source), '/m.yaml',
                                ais=('/a/ais/contacts', 900000001), label='a')
    two = demo_nav.write_params(str(tmp_path / 'out'), str(source), '/m.yaml',
                                ais=('/b/ais/contacts', 900000002), label='b')
    assert one != two
    assert pathlib.Path(one).name.startswith('nav2_params-a-')
    layer = yaml.safe_load(open(two))['local_costmap']['local_costmap']['ros__parameters'][
        'ais_layer']
    assert (layer['topic'], layer['ignore_mmsis']) == ('/b/ais/contacts', [900000002])


@pytest.mark.parametrize('label', ['a/b', '../x', 'a b'])
def test_a_label_that_is_not_a_plain_name_is_refused(tmp_path, label):
    source = tmp_path / 'source.yaml'
    source.write_text(yaml.safe_dump(SOURCE))
    with pytest.raises(ValueError, match='label'):
        demo_nav.write_params(str(tmp_path), str(source), label=label)


# -- survey lines end at the end gate, transits at the radius --------------------------------

def test_survey_lines_end_at_the_end_gate_and_transits_keep_the_radius():
    out = demo_nav.nav2_params(SOURCE)
    controller = out['controller_server']['ros__parameters']
    assert controller['goal_checker_plugins'] == ['general_goal_checker', 'end_gate_goal_checker']
    gate = controller['end_gate_goal_checker']
    assert gate['plugin'] == 'marine_nav_crabbing_path_follower::EndGateGoalChecker'
    assert gate['xy_goal_tolerance'] == controller['general_goal_checker']['xy_goal_tolerance']
    run_tasks = out['bt_task_navigator']['ros__parameters']['run_tasks']
    # with two goal checkers an empty id aborts FollowPath: both are set
    assert run_tasks['transit_goal_checker_id'] == 'general_goal_checker'
    assert run_tasks['survey_line_goal_checker_id'] == 'end_gate_goal_checker'


def test_the_end_gate_corridor_is_half_the_line_spacing():
    import pathlib
    params = yaml.safe_load((pathlib.Path(__file__).resolve().parents[1] / 'config' /
                             'demo_params.yaml').read_text())
    spacing = params['/**/demo_watchdog']['ros__parameters']['line_spacing']
    assert demo_nav.END_GATE_CORRIDOR_M == pytest.approx(spacing / 2.0)


@pytest.mark.parametrize('mutate, match', [
    (lambda p: p['controller_server']['ros__parameters'].pop('goal_checker_plugins'),
     'goal_checker_plugins'),
    (lambda p: p['controller_server']['ros__parameters'].update(
        goal_checker_plugins=['general_goal_checker', 'end_gate_goal_checker']),
     'already have'),
    (lambda p: p['bt_task_navigator']['ros__parameters'].pop('run_tasks'), 'run_tasks'),
    (lambda p: p['bt_task_navigator']['ros__parameters'].update(navigators=['other']),
     'run_tasks'),
])
def test_a_source_the_goal_checker_delta_cannot_apply_to_is_refused(mutate, match):
    source = copy.deepcopy(SOURCE)
    mutate(source)
    with pytest.raises(ValueError, match=match):
        demo_nav.nav2_params(source)


@pytest.mark.skipif(not BIZZYBOAT.is_file(), reason='bizzyboat_project11 is not checked out')
def test_the_wiring_is_bizzyboats():
    field = yaml.safe_load(BIZZYBOAT.read_text())['controller_server']['ros__parameters'][
        'FollowPath']
    follow = _follow()
    for key in ('plugin', 'primary_controller'):
        assert follow[key] == field[key], key
    assert follow['marine_control'] == field['marine_control']
    assert set(demo_nav.AVOIDANCE_PARAMETERS) <= set(field)    # the same tunables, demo values
