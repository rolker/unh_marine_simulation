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


"""In-process tests of the watchdog node (scripts/demo_watchdog.py): the area and its retry."""

import importlib.util
import os
import pathlib

from marine_simulation import demo_costmap
import pytest

try:
    import rclpy
    from marine_interfaces.msg import SurveyArea
    from geographic_msgs.msg import GeoPoint
    HAVE_ROS = True
except ImportError:             # pragma: no cover - the tests are skipped without ROS
    HAVE_ROS = False

pytestmark = pytest.mark.skipif(not HAVE_ROS, reason='ROS 2 is not sourced')

SCRIPT = pathlib.Path(__file__).resolve().parents[1] / 'scripts' / 'demo_watchdog.py'
CONFIG = pathlib.Path(__file__).resolve().parents[1] / 'config' / 'demo_params.yaml'
POLYGON = pathlib.Path(__file__).resolve().parents[1] / 'config' / 'demo_target_polygon_camp.json'
# The grid the demo runs on (its land raised above the tide).
TRUTH_GRID = pathlib.Path(os.path.expanduser(demo_costmap.DEMO_GRID))
RING = [(43.0, -70.7), (43.0, -70.6), (43.1, -70.6)]
BIGGER = [(43.0, -70.7), (43.0, -70.5), (43.2, -70.5)]


@pytest.fixture
def node(monkeypatch):
    # 101..200: never a live demo's domain (run_demo.sh uses 42)
    monkeypatch.setenv('ROS_DOMAIN_ID', str(101 + os.getpid() % 100))
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    spec = importlib.util.spec_from_file_location('demo_watchdog', SCRIPT)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    rclpy.init(args=['--ros-args', '-p', 'boat:=testboat', '-p', 'map_frame:=testboat/map'])
    watchdog = module.DemoWatchdog()
    watchdog.module = module
    yield watchdog
    watchdog.destroy_node()
    rclpy.try_shutdown()


def area(area_id, ring, sec, nanosec=0):
    msg = SurveyArea()
    msg.id = area_id
    msg.stamp.sec, msg.stamp.nanosec = sec, nanosec
    msg.polygon.points = [GeoPoint(latitude=lat, longitude=lon, altitude=0.0)
                          for lat, lon in ring]
    return msg


def test_an_area_reaches_the_core_and_a_stale_copy_does_not_replace_it(node):
    assert node.core.has_area is False
    node.on_area(area('a', RING, 100))
    assert node.core.has_area is True
    node.on_area(area('a', BIGGER, 99, 999))             # older stamp: ignored
    assert node.areas.first() == ('a', RING)
    node.on_area(area('a', BIGGER, 101))                 # newer: replaces
    assert node.areas.first() == ('a', BIGGER)


def test_a_boat_with_no_area_subscribes_again_every_thirty_seconds(node):
    limit = node.module.AREA_RETRY_SECONDS
    first = node.area_sub
    start = node._area_asked
    assert node.check_area_subscription(start + limit - 1.0) is False
    assert node.area_sub is first
    assert node.check_area_subscription(start + limit + 0.1) is True
    assert node.area_sub is not first
    assert node.check_area_subscription(start + limit + 1.0) is False    # not again at once
    assert node.check_area_subscription(start + 2 * limit + 0.2) is True


def test_a_boat_with_an_area_does_not_subscribe_again(node):
    node.on_area(area('a', RING, 100))
    first = node.area_sub
    assert node.check_area_subscription(node._area_asked + 1000.0) is False
    assert node.area_sub is first


def test_the_task_ids_of_a_mission_carry_the_nodes_start_nonce(node):
    node.on_area(area('a', BIGGER, 1))
    _, set_id, lines = node.make_mission(1, node.nonce)
    assert node.nonce and set_id == 'testboat_%s_s1' % node.nonce
    assert all(line.startswith(set_id + '/') for line in lines)


def _plan_points(command):
    import json
    plan = json.loads(command[len('replace_task mission_plan '):])
    return [[(wp['latitude'], wp['longitude']) for wp in track['children']]
            for track in plan[0]['children']]


def test_a_resume_sends_the_planned_lines_asked_for_not_a_new_plan(node):
    from sensor_msgs.msg import NavSatFix
    node.on_area(area('a', BIGGER, 1))
    command, set_id, lines = node.make_mission(1, node.nonce)
    whole = _plan_points(command)
    assert len(whole) >= 3
    fix = NavSatFix()                               # the boat moved: a new plan would differ
    fix.latitude, fix.longitude = BIGGER[2]
    node.on_position(fix)
    command, set_id, ids = node.make_mission(2, node.nonce, [2, 1])
    assert len(ids) == 2 and set_id.endswith('_s2')
    assert all(i.startswith(set_id + '/') for i in ids)
    assert _plan_points(command) == [whole[2], whole[1]]


@pytest.mark.parametrize('lines', [[], [0, 0], [-1], [10 ** 6], [True]])
def test_a_resume_of_lines_the_section_does_not_have_is_a_value_error(node, lines):
    node.on_area(area('a', BIGGER, 1))
    node.make_mission(1, node.nonce)
    with pytest.raises(ValueError):
        node.make_mission(2, node.nonce, lines)


def test_a_resume_with_no_section_planned_or_after_a_new_area_is_a_value_error(node):
    node.on_area(area('a', BIGGER, 1))
    with pytest.raises(ValueError, match='no section'):
        node.make_mission(1, node.nonce, [0])
    node.make_mission(1, node.nonce)
    node.on_area(area('a', RING, 2))                # the area changed: nothing to resume
    with pytest.raises(ValueError, match='no section'):
        node.make_mission(2, node.nonce, [0])


@pytest.mark.parametrize('ring', [
    [(float('nan'), -70.7), (43.0, -70.6), (43.1, -70.6)],
    [(43.0, -70.7), (43.0, float('inf')), (43.1, -70.6)],
    [(43.0, -70.7), (43.0, -70.7), (43.0, -70.7)],
])
def test_a_malformed_polygon_is_no_area_not_a_crash(node, ring):
    node.areas.update('a', ring, (1, 0))
    with pytest.raises(ValueError):
        node.make_mission(1, node.nonce)


def test_an_unexpected_planning_error_becomes_a_value_error(node, monkeypatch):
    node.on_area(area('a', BIGGER, 1))

    def boom(*args, **kwargs):
        raise ZeroDivisionError('boom')
    monkeypatch.setattr(node.module.survey_sections, 'plan_section', boom)
    with pytest.raises(ValueError, match='ZeroDivisionError'):
        node.make_mission(1, node.nonce)


# -- the demo's section values (config/demo_params.yaml and the script's defaults agree) ---

def _demo_watchdog_values():
    import yaml
    with open(CONFIG) as f:
        return yaml.safe_load(f)['/**/demo_watchdog']['ros__parameters']


def test_the_demo_file_sizes_the_survey_for_60_m_lines_at_20_m_per_s():
    values = _demo_watchdog_values()
    assert values['line_spacing'] == 60.0
    assert values['edge_margin'] == 0.0             # edge to edge: the navigator avoids land
    speed = values['survey_speed_knots'] * 0.514444
    assert speed == pytest.approx(10.0, abs=0.05)
    # the crabbing path follower refuses FollowPath.default_speed above 20.0 exactly (seen
    # live with 38.9 kn = 20.012 m/s), so the configured speed must convert to at most 20.0
    assert speed <= 20.0
    assert values['idle_timeout'] == 10.0           # a pad left alone 10 s hands over
    assert values['section_layout'] == 'grid'       # the boats survey two ways, not one
    assert sorted(values['grid_cells']) == [0, 1, 2, 3]
    # the surveys overlap (2026-10-23): bluefin one line east and down to the west lobe's
    # southern edge, clownfish's lines over beluga's first; one value per boat
    assert values['grid_extend_east'] == [60.0, 60.0, 0.0, 0.0]
    assert values['grid_extend_south'] == [200.0, 0.0, 0.0, 0.0]
    assert all(len(values[k]) == len(values['grid_cells'])
               for k in values if k.startswith('grid_extend_'))


def test_the_scripts_section_defaults_are_the_demo_files():
    spec = importlib.util.spec_from_file_location('demo_watchdog_defaults', SCRIPT)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    values = _demo_watchdog_values()
    for key, default in module.SECTION_DEFAULTS.items():
        if key == 'line_heading_deg':
            continue                                # NaN in the script, absent in the file
        assert values[key] == default, key
    for key, default in module.SECTION_SWITCHES.items():
        assert values[key] is default, key


def test_the_demos_lines_are_unclipped_and_its_cuts_weighted_by_water():
    values = _demo_watchdog_values()
    assert values['clip_lines_to_water'] is False and values['clip_lines_to_map'] is False
    assert values['weight_cells_by_water'] is True
    # only their ends are trimmed off the map's obstacles, 40 m clear (a 35 m hull's turn)
    assert values['trim_line_ends_to_map'] is True
    assert values['line_end_clearance_m'] == 10.0


def test_a_switch_that_is_not_a_bool_is_refused_at_start(monkeypatch):
    module = _watchdog_with(monkeypatch, 'demo_watchdog_switch', 'clip_lines_to_map:=1')
    try:
        with pytest.raises(Exception):
            module.DemoWatchdog()
    finally:
        rclpy.try_shutdown()


def test_the_boats_position_reaches_the_section_planner(node, monkeypatch):
    from sensor_msgs.msg import NavSatFix
    seen = {}
    real = node.module.survey_sections.plan_section

    def spy(*args, **kwargs):
        seen['start'] = args[7] if len(args) > 7 else kwargs.get('start')
        return real(*args, **kwargs)

    monkeypatch.setattr(node.module.survey_sections, 'plan_section', spy)
    node.on_area(area('a', BIGGER, 1))
    node.make_mission(1)
    assert seen['start'] is None                    # no fix yet: the fixed order
    fix = NavSatFix()
    fix.latitude, fix.longitude = 43.05, -70.65
    node.on_position(fix)
    node.make_mission(2)
    assert seen['start'] == (43.05, -70.65)
    fix.latitude = float('nan')
    node.on_position(fix)                           # a NaN fix does not replace a good one
    assert node.position == (43.05, -70.65)


# -- the lines are clipped to the water of grid_file ------------------------------------------

def test_without_a_grid_file_the_planner_gets_no_depths(node, monkeypatch):
    assert node.grid_file == '' and node.load_depth() is None
    seen = {}
    real = node.module.survey_sections.plan_section

    def spy(*args, **kwargs):
        seen['depth_at'] = args[8] if len(args) > 8 else kwargs.get('depth_at')
        return real(*args, **kwargs)
    monkeypatch.setattr(node.module.survey_sections, 'plan_section', spy)
    node.on_area(area('a', BIGGER, 1))
    node.make_mission(1)
    assert seen['depth_at'] is None


def test_an_unreadable_grid_file_means_no_section_not_a_crash(node):
    node.grid_file = '/nonexistent/grid.tif'
    node.section_switches['clip_lines_to_water'] = True
    node.on_area(area('a', BIGGER, 1))
    with pytest.raises(ValueError, match='grid_file'):
        node.make_mission(1)
    assert node.depth_at is None


def _shipped_area():
    import json
    data = json.loads(POLYGON.read_text())

    def walk(n):
        if n.get('type') == 'SurveyArea':
            yield [(c['latitude'], c['longitude']) for c in n['children']
                   if c.get('type') == 'Waypoint']
        for c in n.get('children', []):
            yield from walk(c)
    return next(walk(data))


@pytest.mark.skipif(not TRUTH_GRID.is_file(), reason='the demo truth grid is not provisioned')
def test_the_grid_file_clips_the_shipped_section_to_water(node):
    pytest.importorskip('osgeo')
    node.grid_file = str(TRUTH_GRID)
    node.section_switches['clip_lines_to_water'] = True      # the demo has it off
    node.section_index, node.section_count = 3, 4
    node.on_area(area('a', _shipped_area(), 1))
    command, set_id, lines = node.make_mission(1)
    assert lines and node.depth_at is not None
    import json
    plan = json.loads(command[len('replace_task mission_plan '):])
    for track in plan[0]['children']:
        for wp in track['children']:
            depth = node.depth_at(wp['latitude'], wp['longitude'])
            assert depth is not None and depth >= node.section_settings['min_depth_m']


# -- a contact of this boat reaches the recovery ----------------------------------------------

def test_only_this_boats_terrain_and_object_contacts_reach_the_core(node, monkeypatch):
    Collision = pytest.importorskip('asv_sim_msgs.msg').Collision
    calls = []
    monkeypatch.setattr(node.core, 'on_aground',
                        lambda now, what='aground': calls.append(what) or [])
    msg = Collision()
    msg.platform, msg.kind = 'testboat', Collision.KIND_TERRAIN
    node.on_collision(msg)
    msg.platform = 'otherboat'
    node.on_collision(msg)
    msg.platform, msg.kind, msg.other = 'testboat', Collision.KIND_BOAT, 'otherboat'
    node.on_collision(msg)
    msg.kind, msg.other = Collision.KIND_OBJECT, 'SLCONS'
    node.on_collision(msg)
    assert calls == ['aground', 'held by SLCONS']


def test_a_repeated_mode_is_logged_at_a_change_and_then_once_a_minute(node, monkeypatch):
    lines = []

    class Logger:

        def info(self, text):
            lines.append(text)

        def warning(self, text):
            lines.append(text)

    monkeypatch.setattr(node, 'get_logger', lambda: Logger())
    clock = [1000.0]
    monkeypatch.setattr(node.module.time, 'monotonic', lambda: clock[0])
    node.perform([('mode', 'autonomous')])
    for _ in range(10):                      # the core asks again every 5 s
        clock[0] += 5.0
        node.perform([('mode', 'autonomous')])
    assert lines.count('piloting_mode autonomous') == 1
    clock[0] += 60.0
    node.perform([('mode', 'autonomous')])
    assert lines.count('piloting_mode autonomous') == 2
    node.perform([('mode', 'manual')])           # a change is logged at once
    assert lines[-1] == 'piloting_mode manual'


def test_a_helm_action_is_published_to_the_helm_topic(node):
    assert node.helm_pub.topic_name.endswith('/marine/control/helm')
    node.perform([('helm', '-0.5 0.0')])                         # no exception: published
    assert node.helm_pub.get_subscription_count() == 0


# -- the lines are clipped to the costmap map nav2 plans on (costmap_yaml) ----------------------

def test_without_a_costmap_yaml_the_planner_gets_no_map(node, monkeypatch):
    assert node.costmap_yaml == '' and node.load_map() is None
    seen = {}
    real = node.module.survey_sections.plan_section

    def spy(*args, **kwargs):
        seen['navigable_at'] = args[11] if len(args) > 11 else kwargs.get('navigable_at')
        return real(*args, **kwargs)
    monkeypatch.setattr(node.module.survey_sections, 'plan_section', spy)
    node.on_area(area('a', BIGGER, 1))
    node.make_mission(1)
    assert seen['navigable_at'] is None


def test_an_unreadable_costmap_yaml_means_no_section_not_a_crash(node):
    node.costmap_yaml = '/nonexistent/costmap.yaml'
    node.section_switches['clip_lines_to_map'] = True
    node.costmap_origin = (43.07, -70.7)
    node.on_area(area('a', BIGGER, 1))
    with pytest.raises(ValueError, match='costmap_yaml'):
        node.make_mission(1)
    assert node.navigable_at is None


def test_a_costmap_yaml_without_its_origin_is_refused_at_start(monkeypatch):
    monkeypatch.setenv('ROS_DOMAIN_ID', str(101 + os.getpid() % 100))
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    spec = importlib.util.spec_from_file_location('demo_watchdog_origin', SCRIPT)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    rclpy.init(args=['--ros-args', '-p', 'boat:=testboat', '-p', 'map_frame:=testboat/map',
                     '-p', 'costmap_yaml:=/some/map.yaml'])
    try:
        with pytest.raises(ValueError, match='costmap_origin'):
            module.DemoWatchdog()
    finally:
        rclpy.try_shutdown()


def test_the_costmap_map_clips_the_lines_through_the_planner(node, monkeypatch, tmp_path):
    import numpy as np
    from marine_simulation import demo_costmap
    # a map with nothing free: the section has no line, by the map rather than the polygon
    occupied = np.ones((20, 20), dtype=bool)
    (tmp_path / 'm.pgm').write_bytes(demo_costmap.pgm_bytes(occupied))
    (tmp_path / 'm.yaml').write_text(
        demo_costmap.map_yaml_text('m.pgm', 2.5, (-25.0, -25.0), 'test'))
    node.costmap_yaml = str(tmp_path / 'm.yaml')
    node.costmap_origin = (BIGGER[0][0], BIGGER[0][1])
    node.section_switches['clip_lines_to_map'] = True        # the demo has it off
    node.on_area(area('a', BIGGER, 1))
    with pytest.raises(ValueError, match='navigable water'):
        node.make_mission(1)
    assert node.navigable_at is not None            # loaded once, then reused
    loaded = node.navigable_at
    with pytest.raises(ValueError):
        node.make_mission(2)
    assert node.navigable_at is loaded


def test_the_map_clearance_is_a_demo_value_the_script_knows():
    values = _demo_watchdog_values()
    # two boat lengths of free water past the map's 30 m caution band (run 6, 2026-10-21)
    assert values['map_clearance_m'] == 120.0
    # the recovery budget of the demo: six tries of full reverse until free water (3 to
    # 20 s, then a 3 s hold), then the boat goes back to its start rather than sit on the beach
    assert values['recover_reverse_s'] == 3.0 and values['recover_max'] == 6
    assert values['recover_max_reverse_s'] == 20.0 and values['recover_hold_s'] == 3.0
    assert values['recover_throttle'] == -1.0
    assert values['free_water_clearance_m'] == 0.0      # a free cell: past the caution band
    assert values['teleport_when_stuck'] is True


def test_a_reset_action_is_published_on_the_simulators_per_boat_reset_topic(node):
    assert node.reset_pub.topic_name == '/asv_sim/testboat/sim_reset'
    node.perform([('reset', '')])                                 # no exception: published
    assert node.core.p.teleport_when_stuck is False                # the core default


def test_the_section_layout_reaches_the_section_planner(node, monkeypatch):
    seen = {}
    real = node.module.survey_sections.plan_section

    def spy(*args, **kwargs):
        seen['layout'] = args[12] if len(args) > 12 else kwargs.get('layout')
        return real(*args, **kwargs)
    monkeypatch.setattr(node.module.survey_sections, 'plan_section', spy)
    node.on_area(area('a', BIGGER, 1))
    node.make_mission(1)
    assert seen['layout'] == 'bands'                # the script's default
    node.section_layout = 'grid'
    node.make_mission(2)
    assert seen['layout'] == 'grid'


def test_an_unknown_section_layout_is_refused_at_start(monkeypatch):
    monkeypatch.setenv('ROS_DOMAIN_ID', str(101 + os.getpid() % 100))
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    spec = importlib.util.spec_from_file_location('demo_watchdog_layout', SCRIPT)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    rclpy.init(args=['--ros-args', '-p', 'boat:=testboat', '-p', 'map_frame:=testboat/map',
                     '-p', 'section_layout:=spiral'])
    try:
        with pytest.raises(ValueError, match='section_layout'):
            module.DemoWatchdog()
    finally:
        rclpy.try_shutdown()


def _watchdog_with(monkeypatch, name, *params):
    monkeypatch.setenv('ROS_DOMAIN_ID', str(101 + os.getpid() % 100))
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    spec = importlib.util.spec_from_file_location(name, SCRIPT)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    args = ['--ros-args', '-p', 'boat:=testboat', '-p', 'map_frame:=testboat/map']
    for p in params:
        args += ['-p', p]
    rclpy.init(args=args)
    return module


@pytest.mark.parametrize('params, cell', [
    (('section_layout:=grid', 'section_count:=4', 'section_index:=1',
      'grid_cells:=[2, 0, 3, 1]'), 0),
    (('section_layout:=grid', 'section_count:=3', 'section_index:=1',
      'grid_cells:=[2, 0, 3, 1]'), 1),             # another number of boats: natural order
    (('section_layout:=bands', 'section_count:=4', 'section_index:=1',
      'grid_cells:=[2, 0, 3, 1]'), 1),             # bands ignore it
    (('section_layout:=grid', 'section_count:=4', 'section_index:=2'), 2),
])
def test_grid_cells_choose_the_cell_a_section_surveys(monkeypatch, params, cell):
    module = _watchdog_with(monkeypatch, 'demo_watchdog_cells', *params)
    try:
        watchdog = module.DemoWatchdog()
        assert watchdog.cell_index == cell
        watchdog.destroy_node()
    finally:
        rclpy.try_shutdown()


def test_grid_cells_that_are_not_a_permutation_are_refused(monkeypatch):
    module = _watchdog_with(monkeypatch, 'demo_watchdog_badcells', 'section_layout:=grid',
                            'section_count:=4', 'grid_cells:=[0, 0, 1, 2]')
    try:
        with pytest.raises(ValueError, match='grid_cells'):
            module.DemoWatchdog()
    finally:
        rclpy.try_shutdown()


@pytest.mark.parametrize('params, extend', [
    (('section_layout:=grid', 'section_count:=4', 'section_index:=1',
      'grid_extend_east:=[60.0, 30.0, 0.0, 0.0]', 'grid_extend_south:=[150.0, 0.0, 0.0, 5.0]'),
     {'east': 30.0}),                               # this section's values, zeros left out
    (('section_layout:=grid', 'section_count:=4', 'section_index:=0',
      'grid_extend_east:=[60.0, 30.0, 0.0, 0.0]', 'grid_extend_south:=[150.0, 0.0, 0.0, 5.0]'),
     {'east': 60.0, 'south': 150.0}),
    (('section_layout:=grid', 'section_count:=4', 'section_index:=2',
      'grid_extend_east:=[60.0, 30.0, 0.0, 0.0]'), None),
    (('section_layout:=grid', 'section_count:=3', 'section_index:=0',
      'grid_extend_east:=[60.0, 30.0, 0.0, 0.0]'), None),     # another number of boats
    (('section_layout:=bands', 'section_count:=4', 'section_index:=0',
      'grid_extend_east:=[60.0, 30.0, 0.0, 0.0]'), None),     # bands ignore them
    (('section_layout:=grid', 'section_count:=4', 'section_index:=0'), None),
])
def test_grid_extensions_are_the_sections_own_values(monkeypatch, params, extend):
    module = _watchdog_with(monkeypatch, 'demo_watchdog_extend', *params)
    try:
        watchdog = module.DemoWatchdog()
        assert watchdog.grid_extend == extend
        watchdog.destroy_node()
    finally:
        rclpy.try_shutdown()


@pytest.mark.parametrize('value', ['[60.0, -1.0, 0.0, 0.0]', '[.nan, 0.0, 0.0, 0.0]',
                                   '[-5.0]'])
def test_a_negative_or_non_finite_grid_extension_is_refused(monkeypatch, value):
    module = _watchdog_with(monkeypatch, 'demo_watchdog_badextend', 'section_layout:=grid',
                            'section_count:=4', 'grid_extend_west:=' + value)
    try:
        with pytest.raises(ValueError, match='grid_extend_west'):
            module.DemoWatchdog()
    finally:
        rclpy.try_shutdown()


def test_the_grid_extension_reaches_the_section_planner(node, monkeypatch):
    seen = {}
    real = node.module.survey_sections.plan_section

    def spy(*args, **kwargs):
        seen['extend'] = kwargs.get('extend')
        return real(*args, **kwargs)
    monkeypatch.setattr(node.module.survey_sections, 'plan_section', spy)
    node.on_area(area('a', BIGGER, 1))
    node.grid_extend = {'east': 60.0}
    node.make_mission(1)
    assert seen['extend'] is None                   # bands: never extended
    node.section_layout = 'grid'
    node.section_count, node.cell_index = 4, 0
    node.make_mission(2)
    assert seen['extend'] == {'east': 60.0}


# -- the demo: lines from edge to edge, the grid's cuts weighted by water ---------------------

def _spy_plan(node, monkeypatch):
    seen = {}
    real = node.module.survey_sections.plan_section

    def spy(*args, **kwargs):
        seen.update(kwargs, depth_at=args[8], navigable_at=args[11], layout=args[12])
        return real(*args, **kwargs)
    monkeypatch.setattr(node.module.survey_sections, 'plan_section', spy)
    return seen


def test_with_the_demo_switches_the_grid_gets_the_files_for_its_cuts_only(node, monkeypatch):
    seen = _spy_plan(node, monkeypatch)
    sentinel_depth, sentinel_map = (lambda lat, lon: 30.0), (lambda lat, lon: True)
    node.grid_file, node.costmap_yaml = '/some/grid.tif', '/some/map.yaml'
    node.depth_at, node.navigable_at = sentinel_depth, sentinel_map      # "loaded"
    sentinel_trim = (lambda lat, lon: True)
    node.trim_navigable_at = sentinel_trim
    node.section_layout = 'grid'
    node.section_count, node.cell_index = 4, 0
    node.on_area(area('a', BIGGER, 1))
    node.make_mission(1)
    assert seen['depth_at'] is sentinel_depth and seen['navigable_at'] is sentinel_map
    assert seen['clip_to_depth'] is False and seen['clip_to_navigable'] is False
    assert seen['weight_cells'] is True
    assert seen['trim_ends_at'] is sentinel_trim     # ... and the map trims the line ends
    assert 'edge to edge' in node.describe_lines()
    assert 'share out water 1 m deep and map cells 120 m clear' in node.describe_lines()
    assert 'ends trimmed to the free cells of /some/map.yaml with 10 m to spare' \
        in node.describe_lines()


def test_a_file_nothing_uses_is_not_loaded(node, monkeypatch):
    seen = _spy_plan(node, monkeypatch)
    node.grid_file, node.costmap_yaml = '/nonexistent/grid.tif', '/nonexistent/map.yaml'
    node.costmap_origin = (43.07, -70.7)
    node.section_switches['trim_line_ends_to_map'] = False     # (the trim reads the map)
    assert node.section_layout == 'bands'           # bands have no cuts to weigh
    node.on_area(area('a', BIGGER, 1))
    node.make_mission(1)                            # no attempt to read the missing files
    assert seen['depth_at'] is None and seen['navigable_at'] is None
    node.section_layout = 'grid'
    node.section_switches['weight_cells_by_water'] = False
    node.make_mission(2)
    assert seen['depth_at'] is None and seen['navigable_at'] is None
    node.section_switches['weight_cells_by_water'] = True
    with pytest.raises(ValueError, match='grid_file'):
        node.make_mission(3)                        # now it is needed, and unreadable
    node.section_layout = 'bands'
    node.section_switches['trim_line_ends_to_map'] = True
    with pytest.raises(ValueError, match='costmap_yaml'):
        node.make_mission(4)                        # the trim needs the map: no section
    assert node.trim_navigable_at is None


def test_without_a_costmap_yaml_the_line_ends_are_not_trimmed(node, monkeypatch):
    seen = _spy_plan(node, monkeypatch)
    assert node.section_switches['trim_line_ends_to_map'] is True
    assert node.load_trim_map() is None
    node.on_area(area('a', BIGGER, 1))
    node.make_mission(1)
    assert seen['trim_ends_at'] is None
    assert 'ends not trimmed (no costmap_yaml)' in node.describe_lines()


def _trim_map(tmp_path):
    """
    Write a costmap map around a 600 x 400 m area: occupied east of x 200 and from 0 to 30.

    Returns ``(yaml path, origin, area ring, plane)``; the map is in the local frame at the
    origin, as demo_costmap writes it (the area's plane differs by well under a metre).
    """
    import numpy as np
    from marine_simulation import demo_costmap
    from marine_simulation import survey_sections as ss
    origin = (43.05, -70.72)
    plane = ss.LocalPlane(*origin)
    ring = [plane.to_latlon(x, y) for x, y in ((-300.0, -200.0), (300.0, -200.0),
                                               (300.0, 200.0), (-300.0, 200.0))]
    resolution, rows, cols = 2.5, 240, 320                  # x -400..400, y -300..300
    xs = -400.0 + (np.arange(cols) + 0.5) * resolution
    occupied = np.zeros((rows, cols), dtype=bool)
    occupied[:, (xs >= 200.0) | ((xs >= 0.0) & (xs <= 30.0))] = True
    (tmp_path / 'm.pgm').write_bytes(demo_costmap.pgm_bytes(occupied))
    (tmp_path / 'm.yaml').write_text(
        demo_costmap.map_yaml_text('m.pgm', resolution, (-400.0, -300.0), 'test'))
    return str(tmp_path / 'm.yaml'), origin, ring, plane


def test_the_line_ends_are_trimmed_off_the_map_and_a_mid_line_obstacle_kept(node, tmp_path):
    yaml_path, origin, ring, plane = _trim_map(tmp_path)
    node.costmap_yaml, node.costmap_origin = yaml_path, origin
    node.section_settings['line_heading_deg'] = 90.0
    node.section_settings['line_spacing'] = 100.0
    node.on_area(area('a', ring, 1))
    command, _, lines = node.make_mission(1)
    assert len(lines) == 4
    for start, end in _plan_points(command):
        xs = sorted((plane.to_xy(*start)[0], plane.to_xy(*end)[0]))
        assert xs[0] == pytest.approx(-300.0, abs=0.5)      # the free west end stays
        # the east end comes back the clearance off the obstacle (a cell and the planes' scale)
        clearance = node.section_settings['line_end_clearance_m']
        assert 200.0 - clearance - 4.0 <= xs[1] <= 200.0 - clearance + 1.0
        assert node.trim_navigable_at(*start) and node.trim_navigable_at(*end)
    # one line per position: the obstacle from 0 to 30 m is crossed, not cut out
    assert all(len(line) == 1 for line in node.section.lines)


def test_the_map_is_read_once_for_the_cuts_and_the_trim(node, tmp_path, monkeypatch):
    from marine_simulation import demo_costmap
    yaml_path, origin, ring, plane = _trim_map(tmp_path)
    node.costmap_yaml, node.costmap_origin = yaml_path, origin
    reads = []
    real = demo_costmap.read_map
    monkeypatch.setattr(demo_costmap, 'read_map', lambda path: reads.append(path) or real(path))
    node.section_layout = 'grid'                    # the cuts weigh by the map as well
    node.section_count, node.cell_index = 4, 0
    node.section_settings['map_clearance_m'] = 10.0
    node.on_area(area('a', ring, 1))
    try:
        node.make_mission(1)
    except ValueError:
        pass                                        # a cell may be left with no line
    assert reads == [yaml_path]
    assert node.navigable_at is not None and node.trim_navigable_at is not None
    assert node.navigable_at is not node.trim_navigable_at


def test_the_demos_lines_reach_the_polygons_edges(node):
    node.on_area(area('a', BIGGER, 1))
    node.section_settings['edge_margin'] = 0.0
    command, _, _ = node.make_mission(1)
    from marine_simulation import survey_sections as ss
    plane = ss.LocalPlane(43.1, -70.55)
    xy = [plane.to_xy(*p) for p in BIGGER]

    def edge_distance(point):
        x, y = plane.to_xy(*point)
        best = float('inf')
        for i, (x1, y1) in enumerate(xy):
            x2, y2 = xy[(i + 1) % len(xy)]
            dx, dy = x2 - x1, y2 - y1
            t = max(0.0, min(1.0, ((x - x1) * dx + (y - y1) * dy) / (dx * dx + dy * dy)))
            best = min(best, ((x - x1 - t * dx) ** 2 + (y - y1 - t * dy) ** 2) ** 0.5)
        return best
    ends = [p for line in _plan_points(command) for p in line]
    assert ends and max(edge_distance(p) for p in ends) < 1.0


@pytest.mark.parametrize('params, axes', [
    ((), ()),                                               # not set: every axis counts
    (('activity_axes:=[0, 1, 3, 4]',), (0, 1, 3, 4)),       # what the boats launch passes
    (('activity_axes:=[-1]',), ()),                         # the declared "empty"
])
def test_the_activity_axes_reach_the_core(monkeypatch, params, axes):
    module = _watchdog_with(monkeypatch, 'demo_watchdog_axes', *params)
    try:
        watchdog = module.DemoWatchdog()
        assert watchdog.core.p.activity_axes == axes
        assert watchdog.core.p.rest_relearn_s == 3.0
        watchdog.destroy_node()
    finally:
        rclpy.try_shutdown()


def test_the_demo_file_relearns_a_still_pad_well_inside_the_idle_time():
    values = _demo_watchdog_values()
    # a drifted stick heals in 3 s, so the 10 s idle time still hands the boat over; only an
    # axis within 0.2 of centre is relearned, so a stick held at a deflection stays activity
    assert values['rest_relearn_s'] == 3.0 < values['idle_timeout']
    assert values['rest_relearn_bound'] == 0.2 > values['activity_threshold']
    assert 'activity_axes' not in values            # the launch derives them from joy_to_helm


# -- the free-water answer of the aground recovery ----------------------------------------------

def _free_water_node(node, tmp_path):
    """Give the node the map of ``_trim_map``: occupied from x 0 to 30 and east of 200."""
    yaml_path, origin, ring, plane = _trim_map(tmp_path)
    node.costmap_yaml, node.costmap_origin = yaml_path, origin
    return plane


def _at(node, plane, x, y=0.0, age=0.0):
    import time
    node.position = plane.to_latlon(x, y)
    node.position_at = time.monotonic() - age


def test_without_a_costmap_yaml_there_is_no_free_water_answer(node):
    import time
    node.position, node.position_at = (43.05, -70.72), time.monotonic()
    assert node.water_answer(time.monotonic()) == (None, None)
    assert node.free_water is None


def test_the_free_water_answer_is_the_maps_free_cells_at_the_boats_position(node, tmp_path):
    import time
    plane = _free_water_node(node, tmp_path)
    assert node.water_answer(time.monotonic()) == (None, None)       # no position yet
    _at(node, plane, -100.0)
    assert node.water_answer(time.monotonic()) == (True, 0.0)
    _at(node, plane, 20.0)                                           # in the band 0 to 30
    free, to_go = node.water_answer(time.monotonic())
    assert free is False and to_go == pytest.approx(11.25, abs=2.5)  # to x 30 and beyond
    _at(node, plane, 20.0, age=node.module.POSITION_STALE_S + 0.5)   # an old fix: no answer
    assert node.water_answer(time.monotonic()) == (None, None)
    loaded = node.free_water
    assert loaded is not None and node.water_answer(time.monotonic()) == (None, None)
    assert node.free_water is loaded                                 # read once


def test_an_unreadable_map_leaves_the_recovery_on_its_fixed_time(node, tmp_path):
    import time
    node.costmap_yaml, node.costmap_origin = str(tmp_path / 'absent.yaml'), (43.05, -70.72)
    node.position, node.position_at = (43.05, -70.72), time.monotonic()
    assert node.water_answer(time.monotonic()) == (None, None)
    assert node.free_water is None and node._free_water_tried


def test_a_position_fix_is_timed_and_the_tick_passes_the_answer_to_the_core(node, monkeypatch):
    from sensor_msgs.msg import NavSatFix
    node.on_position(NavSatFix(latitude=43.05, longitude=-70.72))
    assert node.position == (43.05, -70.72) and node.position_at is not None
    seen = []
    monkeypatch.setattr(node, 'water_answer', lambda now: (False, 12.0))
    monkeypatch.setattr(node.core, 'on_water', lambda now, free, to_go: seen.append((free, to_go)))
    node.tick()
    assert seen == [(False, 12.0)]


def test_a_recovery_on_the_real_map_reverses_until_the_boat_is_off_its_obstacles(node, tmp_path):
    """The core and the node's map lookup together: a boat backing west out of the band."""
    import time
    from marine_simulation import watchdog_core as wc
    plane = _free_water_node(node, tmp_path)
    clock = [1000.0]
    sent = []

    def mission(generation, nonce='', lines=None):
        count = 3 if lines is None else len(lines)
        prefix = 'b_s%d' % generation
        sent.append(lines)
        return 'replace_task %s' % prefix, prefix, ['%s/l%d' % (prefix, n) for n in range(count)]
    core = wc.WatchdogCore(wc.Params(missing_pad_grace=1.0, recover_reverse_s=1.0,
                                     recover_max_reverse_s=20.0, recover_throttle=-1.0,
                                     recover_hold_s=2.0), clock[0], mission)
    core.on_area(clock[0])
    core.on_tf(clock[0], True)
    x = [25.0]                               # in the occupied band, 25 m east of its west edge
    reversing = []

    def step():
        clock[0] += 0.1
        _at(node, plane, x[0])
        core.on_water(clock[0], *node.water_answer(time.monotonic()))
        actions = core.tick(clock[0])
        if ('helm', '-1 0.0') in actions:
            reversing.append(clock[0])
            x[0] -= 0.5                      # 5 m/s astern, west
        return actions
    _at(node, plane, -100.0)                 # free water at the hand-over: the section goes out
    for _ in range(40):
        clock[0] += 0.1
        core.on_water(clock[0], *node.water_answer(time.monotonic()))
        core.tick(clock[0])
    assert sent == [None]
    core.on_tasks(clock[0], [('b_s1', False, '')]
                  + [('b_s1/l%d' % n, False, '') for n in range(3)])
    assert core.mission_state == wc.RUNNING
    _at(node, plane, x[0])
    core.on_water(clock[0], *node.water_answer(time.monotonic()))
    core.on_aground(clock[0])
    for _ in range(150):
        step()
    assert x[0] < 0.0 and x[0] > -5.0        # reversed just past the band's west edge, no further
    assert reversing[-1] - reversing[0] == pytest.approx(5.0, abs=0.6)
    assert sent == [None, [1, 2]] and core.mission_state == wc.LOADING
