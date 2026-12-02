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
Tests of ``scripts/demo_boat_keeper.py``: the region, the hysteresis and the refusals.

The script is loaded by path (it is not an importable package). The region and the keeper
are plain classes driven with injected times; the node is started once, against a missing
file, to pin that it refuses rather than runs on nothing.
"""

import importlib.util
import json
import pathlib

import pytest
import yaml

PACKAGE = pathlib.Path(__file__).resolve().parents[1]
SCRIPT = PACKAGE / 'scripts' / 'demo_boat_keeper.py'
DEMO_FILE = PACKAGE / 'config' / 'demo_target_polygon_camp.json'
ROSTER = PACKAGE / 'config' / 'demo_roster.yaml'
_spec = importlib.util.spec_from_file_location('demo_boat_keeper', SCRIPT)
keeper_module = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(keeper_module)

# A 1 km square about (43.07 N, 70.71 W): 1 km is 0.008984 degrees of latitude and
# 0.012298 of longitude here (111320 * cos 43.07 = 81318 m per degree).
LAT0, LON0 = 43.07, -70.71
DLAT, DLON = 500.0 / 111320.0, 500.0 / (111320.0 * 0.73049)
SQUARE = [(LAT0 - DLAT, LON0 - DLON), (LAT0 - DLAT, LON0 + DLON),
          (LAT0 + DLAT, LON0 + DLON), (LAT0 + DLAT, LON0 - DLON)]


def _region(margin=100.0, polygons=(SQUARE,)):
    return keeper_module.Region(polygons, margin)


def _write_camp_file(tmp_path, vertices, name='target.json'):
    children = [{'type': 'Waypoint', 'label': 'w%d' % i, 'latitude': lat, 'longitude': lon}
                for i, (lat, lon) in enumerate(vertices)]
    project = {'type': 'Group', 'label': 'root', 'children': [
        {'type': 'SurveyArea', 'label': 'a0', 'children': children}]}
    path = tmp_path / name
    path.write_text(json.dumps(project))
    return str(path)


# -- the region ------------------------------------------------------------------------------

def test_the_centre_and_the_corners_are_inside():
    region = _region(margin=0.0)
    assert region.distance_outside(LAT0, LON0) == 0.0
    for lat, lon in SQUARE:
        assert region.distance_outside(lat, lon) == pytest.approx(0.0, abs=0.01)


def test_a_point_within_the_margin_is_allowed_and_beyond_it_is_not():
    region = _region(margin=100.0)
    east_of_edge = LON0 + DLON + 80.0 / 81318.0     # 80 m east of the east edge
    assert region.distance_outside(LAT0, east_of_edge) == 0.0
    far = LON0 + DLON + 250.0 / 81318.0             # 250 m east: 150 m beyond the margin
    assert region.distance_outside(LAT0, far) == pytest.approx(150.0, abs=1.0)


def test_distance_is_measured_to_the_nearest_edge_or_corner():
    region = _region(margin=0.0)
    north = LAT0 + DLAT + 300.0 / 111320.0
    assert region.distance_outside(north, LON0) == pytest.approx(300.0, abs=1.0)
    corner_lat = LAT0 + DLAT + 300.0 / 111320.0
    corner_lon = LON0 + DLON + 400.0 / 81318.0
    assert region.distance_outside(corner_lat, corner_lon) == pytest.approx(500.0, abs=2.0)


def test_several_areas_are_a_union():
    far_square = [(lat + 10 * DLAT, lon) for lat, lon in SQUARE]       # 5 km north
    region = _region(margin=0.0, polygons=(SQUARE, far_square))
    assert region.distance_outside(LAT0 + 10 * DLAT, LON0) == 0.0
    between = LAT0 + 5 * DLAT
    assert region.distance_outside(between, LON0) == pytest.approx(2000.0, abs=5.0)


@pytest.mark.parametrize('polygons', [
    [],                                                     # nothing
    [[(LAT0, LON0), (LAT0 + DLAT, LON0)]],                  # two vertices
    [[(LAT0, LON0), (LAT0 + DLAT, LON0), (LAT0 + 2 * DLAT, LON0)]],   # a line
    [[(LAT0, LON0), (LAT0, LON0), (LAT0, LON0)]],           # one point thrice
])
def test_a_degenerate_region_is_refused(polygons):
    with pytest.raises(keeper_module.KeeperError):
        keeper_module.Region(polygons, 100.0)


@pytest.mark.parametrize('margin', [-1.0, float('nan'), float('inf')])
def test_a_bad_margin_is_refused(margin):
    with pytest.raises(keeper_module.KeeperError, match='margin_m'):
        keeper_module.Region([SQUARE], margin)


def test_the_shipped_demo_polygon_makes_a_region():
    polygons = keeper_module.load_polygons(str(DEMO_FILE))
    region = keeper_module.Region(polygons, 400.0)
    assert region.distance_outside(region.lat0, region.lon0) == 0.0
    assert region.distance_outside(region.lat0 + 0.1, region.lon0) > 5000.0


def test_a_missing_or_empty_file_is_refused(tmp_path):
    with pytest.raises(keeper_module.KeeperError, match='not found'):
        keeper_module.load_polygons(str(tmp_path / 'absent.json'))
    empty = tmp_path / 'empty.json'
    empty.write_text(json.dumps({'type': 'Group', 'label': 'root', 'children': []}))
    with pytest.raises(keeper_module.KeeperError, match='no SurveyArea'):
        keeper_module.load_polygons(str(empty))


# -- the hysteresis --------------------------------------------------------------------------

OUT = (LAT0, LON0 + DLON + 1000.0 / 81318.0)      # 1 km east of the east edge
IN = (LAT0, LON0)


def _keeper(**kwargs):
    return keeper_module.Keeper(_region(100.0), ['a', 'b'], **kwargs)


def test_a_boat_outside_for_the_grace_period_is_reset_once():
    k = _keeper(grace_s=3.0, cooldown_s=5.0, stale_s=5.0)
    k.fix('a', *OUT, now=0.0)
    assert k.tick(0.0) == ([], [])
    k.fix('a', *OUT, now=2.9)
    assert k.tick(2.9) == ([], [])
    k.fix('a', *OUT, now=3.0)
    resets, warnings = k.tick(3.0)
    assert [name for name, _ in resets] == ['a'] and warnings == []
    assert resets[0][1] == pytest.approx(900.0, abs=2.0)
    # still outside (nav has not caught up): the cooldown holds the next reset
    k.fix('a', *OUT, now=4.0)
    assert k.tick(4.0) == ([], [])
    k.fix('a', *OUT, now=7.9)
    assert k.tick(7.9) == ([], [])
    # after the cooldown the grace period starts over
    k.fix('a', *OUT, now=8.0)
    assert k.tick(8.0) == ([], [])
    k.fix('a', *OUT, now=11.0)
    assert [n for n, _ in k.tick(11.0)[0]] == ['a']


def test_a_brief_excursion_is_not_reset():
    k = _keeper(grace_s=3.0)
    k.fix('a', *OUT, now=0.0)
    k.tick(0.0)
    k.fix('a', *IN, now=2.0)
    assert k.tick(2.0) == ([], [])
    k.fix('a', *OUT, now=2.5)
    assert k.tick(2.5) == ([], [])          # the clock restarted at 2.5
    k.fix('a', *OUT, now=5.4)
    assert k.tick(5.4) == ([], [])
    k.fix('a', *OUT, now=5.5)
    assert [n for n, _ in k.tick(5.5)[0]] == ['a']


def test_a_stale_fix_counts_for_nothing_and_warns_once():
    k = _keeper(grace_s=1.0, stale_s=5.0)
    k.fix('a', *OUT, now=0.0)
    k.tick(0.0)
    resets, warnings = k.tick(6.0)
    assert resets == [] and len(warnings) == 1 and warnings[0].startswith('a:')
    assert k.tick(7.0) == ([], [])                  # warned once
    k.fix('a', *OUT, now=8.0)                       # fixes resume: the clock starts afresh
    assert k.tick(8.0) == ([], [])
    k.fix('a', *OUT, now=9.0)
    assert [n for n, _ in k.tick(9.0)[0]] == ['a']
    resets, warnings = k.tick(20.0)                 # stale again: warns again
    assert resets == [] and len(warnings) == 1


def test_a_boat_that_never_reported_is_neither_reset_nor_warned_about():
    k = _keeper(grace_s=0.0)
    k.fix('a', *OUT, now=0.0)
    resets, warnings = k.tick(0.0)
    assert [n for n, _ in resets] == ['a'] and warnings == []


def test_boats_are_independent():
    k = _keeper(grace_s=0.0)
    k.fix('a', *OUT, now=0.0)
    k.fix('b', *IN, now=0.0)
    assert [n for n, _ in k.tick(0.0)[0]] == ['a']


def test_a_fix_for_an_unknown_boat_is_refused():
    k = _keeper()
    with pytest.raises(keeper_module.KeeperError, match='unknown boat'):
        k.fix('zebra', *IN, now=0.0)


def test_a_non_finite_fix_is_ignored():
    k = _keeper(grace_s=0.0)
    k.fix('a', float('nan'), LON0, now=0.0)
    assert k.tick(0.0) == ([], [])


@pytest.mark.parametrize('kwargs', [{'grace_s': -1.0}, {'cooldown_s': float('nan')},
                                    {'stale_s': float('inf')}])
def test_bad_timings_are_refused(kwargs):
    with pytest.raises(keeper_module.KeeperError):
        _keeper(**kwargs)


@pytest.mark.parametrize('boats', [[], ['a', 'a'], ['']])
def test_bad_boat_lists_are_refused(boats):
    with pytest.raises(keeper_module.KeeperError, match='boats'):
        keeper_module.Keeper(_region(), boats)


# -- the roster and the node -----------------------------------------------------------------

def test_the_default_boats_are_the_rosters():
    names = [b['name'] for b in yaml.safe_load(ROSTER.read_text())['boats']]
    assert keeper_module.roster_boats(str(ROSTER)) == names


def test_an_unreadable_roster_is_refused(tmp_path):
    with pytest.raises(keeper_module.KeeperError, match='roster'):
        keeper_module.roster_boats(str(tmp_path / 'absent.yaml'))


try:
    import rclpy
except ImportError:  # pragma: no cover
    rclpy = None

needs_ros = pytest.mark.skipif(rclpy is None, reason='rclpy is not importable')


@needs_ros
def test_the_node_refuses_a_missing_target_file(tmp_path, capsys):
    status = keeper_module.main(['--ros-args', '-p', 'target_file:=%s'
                                 % (tmp_path / 'absent.json')])
    assert status == 1
    assert 'refused' in capsys.readouterr().err
    assert not rclpy.ok()


@needs_ros
def test_the_node_refuses_an_area_with_one_distinct_vertex(tmp_path, capsys):
    path = _write_camp_file(tmp_path, [(LAT0, LON0), (LAT0, LON0), (LAT0, LON0)])
    status = keeper_module.main(['--ros-args', '-p', 'target_file:=%s' % path])
    assert status == 1
    assert 'distinct vertices' in capsys.readouterr().err


@needs_ros
def test_the_node_starts_on_the_shipped_polygon_and_the_roster(tmp_path):
    node = keeper_module.make_node(['--ros-args', '-p', 'roster_file:=%s' % ROSTER,
                                    '-p', 'target_file:=%s' % DEMO_FILE])
    try:
        names = [b['name'] for b in yaml.safe_load(ROSTER.read_text())['boats']]
        assert node.keeper.boats == names
        assert node.keeper.region.margin_m == keeper_module.DEFAULT_MARGIN_M
        topics = {name for name, _ in node.get_topic_names_and_types()}
        for name in names:
            assert '/asv_sim/%s/sim_reset' % name in topics
            assert '/%s/sensors/nav/position' % name in topics
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_the_script_is_executable_and_installed():
    import os
    assert os.access(SCRIPT, os.X_OK)
    cmake = (PACKAGE / 'CMakeLists.txt').read_text()
    assert 'scripts/demo_boat_keeper.py' in cmake
