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

"""Tests of marine_simulation.survey_sections on the shipped target polygon and small shapes."""

import json
import math
import os
import pathlib

from marine_simulation import demo_costmap
from marine_simulation import survey_sections as ss
import pytest

PACKAGE = pathlib.Path(__file__).resolve().parents[1]
POLYGON = PACKAGE / 'config' / 'demo_target_polygon_camp.json'


def shipped_area():
    data = json.loads(POLYGON.read_text())

    def walk(node):
        if node.get('type') == 'SurveyArea':
            yield [(c['latitude'], c['longitude']) for c in node['children']
                   if c.get('type') == 'Waypoint']
        for child in node.get('children', []):
            yield from walk(child)

    return next(walk(data))


def square(lat=43.0, lon=-70.7, side=500.0):
    """Return a square of ``side`` metres as (lat, lon) vertices."""
    plane = ss.LocalPlane(lat, lon)
    h = side / 2.0
    return [plane.to_latlon(x, y) for x, y in ((-h, -h), (h, -h), (h, h), (-h, h))]


def inside(ring, point, plane):
    """Ray-casting point-in-polygon on the local plane."""
    xy = [plane.to_xy(*p) for p in ring]
    x, y = plane.to_xy(*point)
    hit = False
    for i, (x1, y1) in enumerate(xy):
        x2, y2 = xy[(i + 1) % len(xy)]
        if (y1 > y) != (y2 > y) and x < x1 + (y - y1) * (x2 - x1) / (y2 - y1):
            hit = not hit
    return hit


def length_m(plane, a, b):
    (x1, y1), (x2, y2) = plane.to_xy(*a), plane.to_xy(*b)
    return math.hypot(x2 - x1, y2 - y1)


@pytest.mark.parametrize('count', [1, 2, 3, 4])
def test_every_section_of_the_shipped_area_has_lines_inside_it(count):
    area = shipped_area()
    plane = ss.LocalPlane(sum(p[0] for p in area) / len(area), sum(p[1] for p in area) / len(area))
    for index in range(count):
        section = ss.plan_section(area, index, count, 80.0)
        assert section.lines
        for start, end in section.segments():
            for point in (start, end):
                assert inside(area, point, plane), (index, point)
            assert length_m(plane, start, end) >= 30.0 - 1e-6


@pytest.mark.parametrize('count', [2, 3, 4])
def test_the_sections_have_equal_areas(count):
    area = shipped_area()
    areas = [ss.plan_section(area, i, count, 80.0).area_m2 for i in range(count)]
    assert max(areas) - min(areas) < 0.03 * (sum(areas) / count)
    assert sum(areas) == pytest.approx(
        ss.plan_section(area, 0, 1, 80.0).area_m2, rel=0.03)


@pytest.mark.parametrize('count', [2, 3, 4])
def test_the_bands_are_disjoint_and_ordered(count):
    area = shipped_area()
    bands = [ss.plan_section(area, i, count, 80.0).band for i in range(count)]
    for (low1, high1), (low2, high2) in zip(bands, bands[1:]):
        assert high1 == pytest.approx(low2) and low1 < high1


def test_lines_of_neighbouring_boats_are_at_least_a_spacing_apart():
    area = shipped_area()
    plane = ss.LocalPlane(sum(p[0] for p in area) / len(area), sum(p[1] for p in area) / len(area))
    a, b = (ss.plan_section(area, i, 2, 80.0) for i in (0, 1))
    angle = math.radians(a.angle_deg)

    def across(section):
        return sorted(ss.rotate(plane.to_xy(*line[0][0]), -angle)[1] for line in section.lines)

    gap = across(b)[0] - across(a)[-1]
    assert gap >= 80.0 * 0.5          # half a spacing from each side of the shared edge, at least


def test_the_plan_is_deterministic():
    area = shipped_area()
    one = ss.mission_plan(ss.plan_section(area, 1, 3, 80.0), 'x_s1', 4.0)
    two = ss.mission_plan(ss.plan_section(area, 1, 3, 80.0), 'x_s1', 4.0)
    assert one == two


def test_lines_alternate_direction():
    section = ss.plan_section(square(), 0, 1, 100.0)
    plane = ss.LocalPlane(43.0, -70.7)
    ends = [(plane.to_xy(*s), plane.to_xy(*e)) for s, e in section.segments()]
    headings = [math.atan2(e[1] - s[1], e[0] - s[0]) for s, e in ends]
    for a, b in zip(headings, headings[1:]):
        assert abs(abs(a - b) - math.pi) < 0.01


def test_a_concave_outline_gives_several_segments_on_one_line():
    # a U: the line through both arms has two segments
    plane = ss.LocalPlane(43.0, -70.7)
    ring = [plane.to_latlon(*p) for p in
            ((0, 0), (600, 0), (600, 600), (400, 600), (400, 200), (200, 200), (200, 600),
             (0, 600))]
    section = ss.plan_section(ring, 0, 1, 100.0, heading_deg=90.0)
    assert any(len(line) == 2 for line in section.lines)
    for start, end in section.segments():
        assert inside(ring, start, plane) and inside(ring, end, plane)
    # no segment crosses the gap of the U
    for start, end in section.segments():
        mid = ((start[0] + end[0]) / 2, (start[1] + end[1]) / 2)
        assert inside(ring, mid, plane)


def test_the_heading_argument_sets_the_direction_of_the_lines():
    plane = ss.LocalPlane(43.0, -70.7)
    for heading in (0.0, 90.0, 45.0):
        section = ss.plan_section(square(), 0, 1, 100.0, heading_deg=heading)
        (x1, y1), (x2, y2) = (plane.to_xy(*p) for p in section.segments()[0])
        compass = math.degrees(math.atan2(x2 - x1, y2 - y1)) % 180.0
        assert compass == pytest.approx(heading % 180.0, abs=0.5)


@pytest.mark.parametrize('area, message', [
    ([(43.0, -70.7), (43.1, -70.7)], 'at least three'),
    ([(43.0, -70.7), (43.0, -70.7), (43.0, -70.7)], 'at least three'),
    ([(43.0, -70.7), (43.001, -70.7), (43.002, -70.7)], 'smaller than'),
    ([(43.0, -70.7), (43.1, -70.7), (float('nan'), -70.6)], 'not a latitude'),
    ([(43.0, -70.7), (43.1, -70.7), (95.0, -70.6)], 'not a latitude'),
])
def test_unusable_areas_are_refused_with_a_reason(area, message):
    with pytest.raises(ss.SectionError, match=message):
        ss.plan_section(area, 0, 1, 80.0)


@pytest.mark.parametrize('index, count', [(2, 2), (-1, 2), (0, 0)])
def test_a_section_that_does_not_exist_is_refused(index, count):
    with pytest.raises(ss.SectionError, match='does not exist'):
        ss.plan_section(square(), index, count, 80.0)


def test_an_area_too_small_for_the_spacing_and_line_length_is_refused():
    with pytest.raises(ss.SectionError, match='no line'):
        ss.plan_section(square(side=40.0), 0, 1, 80.0, edge_margin=15.0, min_length=30.0)


@pytest.mark.parametrize('name', ['spacing', 'edge_margin', 'min_length', 'heading_deg'])
@pytest.mark.parametrize('bad', [float('nan'), float('inf'), float('-inf')])
def test_non_finite_numbers_are_refused(name, bad):
    values = {'spacing': 80.0, 'edge_margin': 15.0, 'min_length': 30.0, 'heading_deg': 0.0}
    values[name] = bad
    with pytest.raises(ss.SectionError, match='finite'):
        ss.plan_section(square(), 0, 1, **values)


@pytest.mark.parametrize('bad', [float('nan'), float('inf'), 0.0, -1.0])
def test_a_non_finite_or_non_positive_speed_is_refused(bad):
    section = ss.plan_section(square(), 0, 1, 80.0)
    with pytest.raises(ss.SectionError, match='speed'):
        ss.mission_plan(section, 'x_s1', bad)


def test_a_bad_spacing_is_refused():
    for spacing in (0.0, -5.0, float('nan')):
        with pytest.raises(ss.SectionError):
            ss.plan_section(square(), 0, 1, spacing)


def test_the_mission_has_the_shape_camp_sends_and_mission_manager_reads():
    section = ss.plan_section(shipped_area(), 0, 2, 80.0)
    (pattern,) = ss.mission_plan(section, 'bluefin_s1', 4.0)
    assert pattern['type'] == 'SurveyPattern' and pattern['label'] == 'bluefin_s1'
    lines = pattern['children']
    assert len(lines) == len(section.segments())
    for number, line in enumerate(lines):
        assert line['type'] == 'TrackLine' and line['label'] == 'bluefin_s1_l%03d' % number
        assert line['speed'] == 4.0
        assert [w['type'] for w in line['children']] == ['Waypoint', 'Waypoint']
    command = ss.mission_command([pattern])
    verb, kind, payload = command.split(None, 2)
    assert (verb, kind) == ('replace_task', 'mission_plan')
    assert json.loads(payload) == [pattern]


def test_task_ids_are_what_mission_manager_derives():
    section = ss.plan_section(shipped_area(), 0, 2, 80.0)
    plan = ss.mission_plan(section, 'a_s2', 4.0)
    set_id, line_ids = ss.task_ids('a_s2', len(plan[0]['children']))
    assert set_id == 'a_s2'
    assert line_ids[0] == 'a_s2/a_s2_l000' and len(line_ids) == len(plan[0]['children'])


def test_a_resume_keeps_the_planned_segments_asked_for_in_that_order():
    plane = ss.LocalPlane(43.0, -70.7)
    ring = [plane.to_latlon(*p) for p in
            ((0, 0), (600, 0), (600, 600), (400, 600), (400, 200), (200, 200), (200, 600),
             (0, 600))]
    section = ss.plan_section(ring, 0, 1, 100.0, heading_deg=90.0)
    segments = section.segments()
    resumed = section.resume([3, 1])
    assert resumed.segments() == [segments[3], segments[1]]
    assert all(len(line) == 1 for line in resumed.lines)      # one line each, concave or not
    assert (resumed.index, resumed.count, resumed.angle_deg) == \
        (section.index, section.count, section.angle_deg)
    plan = ss.mission_plan(resumed, 'a_s3', 4.0)
    assert [c['label'] for c in plan[0]['children']] == ['a_s3_l000', 'a_s3_l001']
    assert section.segments() == segments                      # the section is not changed


@pytest.mark.parametrize('bad', [[], [0, 0], [-1], [99], [1.0], [True]])
def test_a_resume_of_no_line_a_repeated_line_or_a_line_not_there_is_refused(bad):
    section = ss.plan_section(square(), 0, 1, 100.0, heading_deg=90.0)
    with pytest.raises(ss.SectionError):
        section.resume(bad)


def test_generations_give_distinct_task_ids():
    assert ss.task_ids('a_s1', 2)[1] != ss.task_ids('a_s2', 2)[1]


def test_the_mission_message_is_small_enough_for_a_string_topic():
    section = ss.plan_section(shipped_area(), 0, 1, 40.0)       # the largest case: one boat
    assert len(ss.mission_command(ss.mission_plan(section, 'x_s1', 4.0))) < 64 * 1024


def test_a_request_that_would_make_thousands_of_lines_is_refused():
    with pytest.raises(ss.SectionError, match='lines; the limit'):
        ss.plan_section(square(side=50000.0), 0, 1, 80.0)


def test_a_request_that_would_need_millions_of_samples_is_refused():
    with pytest.raises(ss.SectionError, match='samples'):
        ss.plan_section(square(side=50000.0), 0, 1, 1.0)


def test_an_absurd_number_of_boats_is_refused():
    with pytest.raises(ss.SectionError, match='sections'):
        ss.plan_section(square(), 0, ss.MAX_BOATS + 1, 80.0)


def test_the_section_carries_the_maths_angle_not_a_heading():
    section = ss.plan_section(square(), 0, 1, 100.0, heading_deg=90.0)     # due east
    assert section.angle_deg % 180.0 == pytest.approx(0.0, abs=0.5)
    assert not hasattr(section, 'heading')


def test_the_area_book_ignores_an_older_stamp_and_takes_a_newer_one():
    book = ss.AreaBook()
    ring = [(43.0, -70.7), (43.0, -70.6), (43.1, -70.6)]
    other = [(44.0, -70.7), (44.0, -70.6), (44.1, -70.6)]
    assert book.update('a', ring, (100, 0)) is True
    assert book.update('a', other, (99, 5)) is False         # stale copy: ignored
    assert book.first() == ('a', ring)
    assert book.update('a', ring, (100, 0)) is False         # the same again: no change
    assert book.update('a', other, (100, 1)) is True         # newer: replaces
    assert book.first() == ('a', other)


def test_the_area_book_hands_out_the_smallest_id_and_is_falsy_when_empty():
    book = ss.AreaBook()
    assert not book and book.first() is None
    ring = [(43.0, -70.7), (43.0, -70.6), (43.1, -70.6)]
    book.update('b', ring, (1, 0))
    book.update('a', ring[::-1], (1, 0))
    assert book and book.first()[0] == 'a'


def _distance_to_segment(p, a, b):
    ax, ay = a
    bx, by = b
    dx, dy = bx - ax, by - ay
    t = max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / (dx * dx + dy * dy)))
    return math.hypot(p[0] - (ax + t * dx), p[1] - (ay + t * dy))


@pytest.mark.parametrize('margin', [10.0, 25.0])
def test_the_edge_margin_is_clearance_square_to_an_oblique_boundary(margin):
    plane = ss.LocalPlane(43.0, -70.7)
    metres = [(0.0, 0.0), (800.0, 0.0), (500.0, 400.0), (0.0, 400.0)]    # a slanted east side
    area = [plane.to_latlon(x, y) for x, y in metres]
    section = ss.plan_section(area, 0, 1, 100.0, edge_margin=margin, min_length=10.0,
                              heading_deg=90.0)
    assert section.segments()
    for start, end in section.segments():
        for point in (start, end):
            xy = plane.to_xy(*point)
            nearest = min(_distance_to_segment(xy, metres[i], metres[(i + 1) % 4])
                          for i in range(4))
            assert nearest >= margin - 0.5


# -- the lines start at the corner nearest the boat ------------------------------------------

def _xy_segments(section, plane):
    return [(plane.to_xy(*s), plane.to_xy(*e)) for s, e in section.segments()]


def _first_point(section, plane):
    return _xy_segments(section, plane)[0][0]


def test_without_a_start_the_order_is_the_fixed_one():
    assert ss.plan_section(square(), 0, 1, 100.0).segments() == \
        ss.plan_section(square(), 0, 1, 100.0, start=None).segments()


@pytest.mark.parametrize('side', ['west', 'east'])
def test_the_first_line_begins_at_the_end_nearer_the_boat(side):
    # a 500 m square: lines run east-west (its long side is either, the fixed pick is east)
    plane = ss.LocalPlane(43.0, -70.7)
    boat = plane.to_latlon(-400.0 if side == 'west' else 400.0, -240.0)
    section = ss.plan_section(square(), 0, 1, 100.0, start=boat)
    (x0, _), (x1, _) = _xy_segments(section, plane)[0]
    assert (x0 < x1) == (side == 'west')      # from the west end going east, or the reverse
    assert abs(_first_point(section, plane)[1] - (-200.0)) < 1.0   # and on the southernmost line


def test_a_boat_beyond_the_far_side_gets_the_far_line_first():
    plane = ss.LocalPlane(43.0, -70.7)
    boat = plane.to_latlon(-400.0, 240.0)             # north of the square
    fixed = ss.plan_section(square(), 0, 1, 100.0)
    section = ss.plan_section(square(), 0, 1, 100.0, start=boat)
    assert abs(_first_point(section, plane)[1] - 200.0) < 1.0     # the northernmost line first
    assert sorted(map(tuple, section.segments())) == sorted(map(tuple, fixed.segments()))


def test_the_reordered_lines_still_alternate_direction():
    plane = ss.LocalPlane(43.0, -70.7)
    boat = plane.to_latlon(400.0, 240.0)
    section = ss.plan_section(square(), 0, 1, 100.0, start=boat)
    headings = [math.atan2(e[1] - s[1], e[0] - s[0]) for s, e in _xy_segments(section, plane)]
    for a, b in zip(headings, headings[1:]):
        assert abs(abs(a - b) - math.pi) < 0.01


def test_a_bad_start_is_refused():
    with pytest.raises(ss.SectionError, match='start'):
        ss.plan_section(square(), 0, 1, 100.0, start=(float('nan'), -70.7))
    with pytest.raises(ss.SectionError, match='start'):
        ss.plan_section(square(), 0, 1, 100.0, start=(95.0, -70.7))


def _roster_starts():
    import yaml
    with open(PACKAGE / 'config' / 'demo_roster.yaml') as f:
        return [(b['start']['lat'], b['start']['lon']) for b in yaml.safe_load(f)['boats']]


def test_every_boat_starts_its_section_inside_the_planning_window():
    # nav2 plans the transit in a window around the boat (demo_nav.GLOBAL_COSTMAP_SIZE_M, 4000 m)
    # and its goal is the far END of the first line (it plans through the line), so from its
    # start every boat's first waypoint and every end of its lines must sit well inside +/-2000 m
    area = shipped_area()
    starts = _roster_starts()
    plane = ss.LocalPlane(sum(p[0] for p in area) / len(area),
                          sum(p[1] for p in area) / len(area))
    for index, start in enumerate(starts):
        section = ss.plan_section(area, index, len(starts), 60.0, 40.0, 30.0, None, start)
        here = plane.to_xy(*start)
        first = _first_point(section, plane)
        assert math.hypot(first[0] - here[0], first[1] - here[1]) < 1500.0
        for s, e in _xy_segments(section, plane):
            for x, y in (s, e):
                assert math.hypot(x - here[0], y - here[1]) < 1700.0


# -- the lines are clipped to navigable water ------------------------------------------------

def test_navigable_runs_erodes_the_margin_around_every_gap_and_at_the_ends():
    depths = [5.0] * 10 + [None] + [5.0] * 10
    assert ss.navigable_runs(depths, 1.0, 2.0, 0.0) == [(0, 9), (11, 20)]
    assert ss.navigable_runs(depths, 1.0, 2.0, 3.0) == [(0, 6), (14, 20)]
    # the margin erodes around gaps and at a gap's edge, not at the ends of a line: beyond
    # the ends the polygon's own edge margin applies, and all-water samples keep the run
    assert ss.navigable_runs([5.0] * 5, 1.0, 2.0, 100.0) == [(0, 4)]
    assert ss.navigable_runs([1.0, 2.0, float('nan'), 3.0], 1.0, 2.0, 0.0) == [(1, 1), (3, 3)]


def _slab(lat=43.0, lon=-70.7):
    """Return a plane and a 800 x 400 m rectangle on it, survey lines east-west (90)."""
    plane = ss.LocalPlane(lat, lon)
    area = [plane.to_latlon(x, y) for x, y in ((0.0, 0.0), (800.0, 0.0), (800.0, 400.0),
                                               (0.0, 400.0))]
    return plane, area


def _depth_by_x(plane, rule):
    def depth_at(lat, lon):
        return rule(plane.to_xy(lat, lon)[0])
    return depth_at


def _x_spans(section, plane):
    spans = []
    for s, e in section.segments():
        x0, x1 = plane.to_xy(*s)[0], plane.to_xy(*e)[0]
        spans.append((min(x0, x1), max(x0, x1)))
    return spans


def test_a_line_that_crosses_the_shore_is_cut_back_by_the_margin():
    plane, area = _slab()
    shore = _depth_by_x(plane, lambda x: 10.0 if x < 600.0 else -1.0)
    section = ss.plan_section(area, 0, 1, 100.0, edge_margin=0.0, min_length=10.0,
                              heading_deg=90.0, depth_at=shore, min_depth_m=2.0,
                              shore_margin_m=50.0)
    assert section.segments()
    for lo, hi in _x_spans(section, plane):
        assert lo == pytest.approx(0.0, abs=2.5)
        assert hi == pytest.approx(550.0, abs=2.5)


def test_a_line_entirely_on_land_is_dropped_and_an_all_land_band_is_refused():
    plane, area = _slab()
    land = _depth_by_x(plane, lambda x: -1.0)
    with pytest.raises(ss.SectionError, match='navigable water'):
        ss.plan_section(area, 0, 1, 100.0, heading_deg=90.0, depth_at=land, min_depth_m=2.0)
    # the north half is land: the lines there go, the rest stay
    north_land = (lambda lat, lon: 10.0 if plane.to_xy(lat, lon)[1] < 200.0 else None)
    section = ss.plan_section(area, 0, 1, 100.0, edge_margin=0.0, heading_deg=90.0,
                              depth_at=north_land, min_depth_m=2.0)
    ys = [plane.to_xy(*s)[1] for s, _ in section.segments()]
    assert ys and max(ys) < 200.0


def test_a_lagoon_splits_a_line_and_the_longest_run_is_kept():
    plane, area = _slab()
    shoal = _depth_by_x(plane, lambda x: 0.5 if 300.0 <= x <= 400.0 else 10.0)
    section = ss.plan_section(area, 0, 1, 100.0, edge_margin=0.0, min_length=10.0,
                              heading_deg=90.0, depth_at=shoal, min_depth_m=2.0,
                              shore_margin_m=50.0)
    for lo, hi in _x_spans(section, plane):
        assert lo == pytest.approx(450.0, abs=2.5)          # the east run (350 m), not the west
        assert hi == pytest.approx(800.0, abs=2.5)


def test_without_a_depth_source_the_lines_are_the_plain_ones():
    plane, area = _slab()
    plain = ss.plan_section(area, 0, 1, 100.0, heading_deg=90.0)
    deep = ss.plan_section(area, 0, 1, 100.0, heading_deg=90.0,
                           depth_at=lambda lat, lon: 30.0, min_depth_m=2.0, shore_margin_m=50.0)
    assert plain.segments() == ss.plan_section(area, 0, 1, 100.0, heading_deg=90.0,
                                               depth_at=None).segments()
    for (s1, e1), (s2, e2) in zip(plain.segments(), deep.segments()):
        assert length_m(plane, s1, e1) == pytest.approx(length_m(plane, s2, e2), abs=2.5)


def test_the_clipped_lines_still_start_at_the_corner_nearest_the_boat():
    plane, area = _slab()
    shore = _depth_by_x(plane, lambda x: 10.0 if x < 600.0 else -1.0)
    boat = plane.to_latlon(590.0, 390.0)                  # north-east, past the clip
    section = ss.plan_section(area, 0, 1, 100.0, edge_margin=0.0, heading_deg=90.0,
                              start=boat, depth_at=shore, min_depth_m=2.0, shore_margin_m=50.0)
    first = _first_point(section, plane)
    assert first[0] == pytest.approx(550.0, abs=2.5) and first[1] > 300.0


@pytest.mark.parametrize('bad', [{'min_depth_m': -1.0}, {'shore_margin_m': float('nan')}])
def test_a_bad_depth_setting_is_refused(bad):
    with pytest.raises(ss.SectionError, match='depth'):
        ss.plan_section(square(), 0, 1, 100.0, depth_at=lambda a, b: 10.0, **bad)


# The grid the demo runs on (its land raised above the tide).
TRUTH_GRID = pathlib.Path(os.path.expanduser(demo_costmap.DEMO_GRID))


@pytest.mark.skipif(not TRUTH_GRID.is_file(), reason='the demo truth grid is not provisioned')
def test_every_boats_section_on_the_truth_grid_stays_in_two_metres_of_water():
    pytest.importorskip('osgeo')
    from mbes_sim.bathy_grid import BathyGrid
    grid = BathyGrid(str(TRUTH_GRID))
    area = shipped_area()
    starts = _roster_starts()
    plane = ss.LocalPlane(sum(p[0] for p in area) / len(area),
                          sum(p[1] for p in area) / len(area))
    for index, start in enumerate(starts):
        section = ss.plan_section(area, index, len(starts), 60.0, 40.0, 30.0, None, start,
                                  grid.getDepthAtLatLon, 2.0, 50.0)
        assert section.segments(), index
        for s, e in section.segments():
            (x0, y0), (x1, y1) = plane.to_xy(*s), plane.to_xy(*e)
            n = max(2, int(math.hypot(x1 - x0, y1 - y0) / 2.0) + 1)
            for k in range(n):
                f = k / (n - 1)
                lat, lon = plane.to_latlon(x0 + f * (x1 - x0), y0 + f * (y1 - y0))
                depth = grid.getDepthAtLatLon(lat, lon)
                assert depth is not None and depth >= 2.0, (index, lat, lon, depth)


# -- the lines are clipped to the costmap map nav2 plans on (clip_to_map) --------------------

def _navigable_by_x(plane, rule):
    def navigable_at(lat, lon):
        return rule(plane.to_xy(lat, lon)[0])
    return navigable_at


def test_a_line_into_an_obstacle_of_the_map_is_cut_back_at_the_obstacle():
    # the clearance is already inside navigable_at: no erosion here, the run ends where it says
    plane, area = _slab()
    section = ss.plan_section(area, 0, 1, 100.0, edge_margin=0.0, min_length=10.0,
                              heading_deg=90.0, navigable_at=_navigable_by_x(
                                  plane, lambda x: x < 600.0))
    assert section.segments()
    for lo, hi in _x_spans(section, plane):
        assert lo == pytest.approx(0.0, abs=2.5)
        assert hi == pytest.approx(600.0, abs=2.5)


def test_a_line_entirely_in_the_maps_obstacles_is_dropped_and_an_all_blocked_band_refused():
    plane, area = _slab()
    with pytest.raises(ss.SectionError, match='navigable water'):
        ss.plan_section(area, 0, 1, 100.0, heading_deg=90.0,
                        navigable_at=lambda lat, lon: False)
    north_blocked = (lambda lat, lon: plane.to_xy(lat, lon)[1] < 200.0)
    section = ss.plan_section(area, 0, 1, 100.0, edge_margin=0.0, heading_deg=90.0,
                              navigable_at=north_blocked)
    ys = [plane.to_xy(*s)[1] for s, _ in section.segments()]
    assert ys and max(ys) < 200.0


def test_an_obstacle_in_the_middle_keeps_the_longest_free_run_of_the_line():
    plane, area = _slab()
    section = ss.plan_section(area, 0, 1, 100.0, edge_margin=0.0, min_length=10.0,
                              heading_deg=90.0, navigable_at=_navigable_by_x(
                                  plane, lambda x: not 300.0 <= x <= 400.0))
    for lo, hi in _x_spans(section, plane):
        assert lo == pytest.approx(400.0, abs=2.5)          # the east run (400 m)
        assert hi == pytest.approx(800.0, abs=2.5)


def test_the_map_clip_comes_after_the_depth_clip_and_the_nearest_corner_start_after_both():
    plane, area = _slab()
    shore = _depth_by_x(plane, lambda x: 10.0 if x < 700.0 else -1.0)      # depth: to 650
    section = ss.plan_section(area, 0, 1, 100.0, edge_margin=0.0, heading_deg=90.0,
                              start=plane.to_latlon(590.0, 390.0),
                              depth_at=shore, min_depth_m=2.0, shore_margin_m=50.0,
                              navigable_at=_navigable_by_x(plane, lambda x: x < 600.0))
    for lo, hi in _x_spans(section, plane):
        assert hi == pytest.approx(600.0, abs=2.5)          # the map is the tighter of the two
    first = _first_point(section, plane)
    assert first[0] == pytest.approx(600.0, abs=2.5) and first[1] > 300.0


def test_without_a_map_the_lines_are_the_plain_ones():
    plane, area = _slab()
    plain = ss.plan_section(area, 0, 1, 100.0, heading_deg=90.0)
    free = ss.plan_section(area, 0, 1, 100.0, heading_deg=90.0,
                           navigable_at=lambda lat, lon: True)
    for (s1, e1), (s2, e2) in zip(plain.segments(), free.segments()):
        assert length_m(plane, s1, e1) == pytest.approx(length_m(plane, s2, e2), abs=2.5)


# -- the line ends are trimmed to the map, the rest is kept whole (trim_ends_to_map) ----------

def _directed_x(section, plane):
    """Return ``(x of the start, x of the end)`` of every segment, in running order."""
    return [(plane.to_xy(*s)[0], plane.to_xy(*e)[0]) for s, e in section.segments()]


def _trimmed(area, rule, plane, **kw):
    return ss.plan_section(area, 0, 1, 100.0, edge_margin=0.0, min_length=10.0,
                           heading_deg=90.0, trim_ends_at=_navigable_by_x(plane, rule), **kw)


def test_a_leading_obstacle_is_trimmed_off_the_start_of_the_line():
    plane, area = _slab()
    section = _trimmed(area, lambda x: x >= 150.0, plane)
    runs = _directed_x(section, plane)
    assert len(runs) == 4
    for x0, x1 in runs:
        if x1 > x0:                                         # eastbound: the start is cut
            assert x0 == pytest.approx(150.0, abs=2.5) and x1 == pytest.approx(800.0, abs=0.1)
        else:                                               # westbound: the end is
            assert x0 == pytest.approx(800.0, abs=0.1) and x1 == pytest.approx(150.0, abs=2.5)
    assert {x1 > x0 for x0, x1 in runs} == {True, False}    # directions still alternate


def test_a_trailing_obstacle_is_trimmed_off_the_end_of_the_line():
    plane, area = _slab()
    section = _trimmed(area, lambda x: x <= 620.0, plane)
    for x0, x1 in _directed_x(section, plane):
        assert sorted((x0, x1)) == [pytest.approx(0.0, abs=0.1), pytest.approx(620.0, abs=2.5)]


def test_an_obstacle_in_the_middle_of_a_line_stays_in_it():
    # the navigator goes around a patch mid-line; clip_to_map would have kept 400 of 800 m
    plane, area = _slab()
    section = _trimmed(area, lambda x: not 300.0 <= x <= 400.0, plane)
    assert all(len(line) == 1 for line in section.lines) and len(section.lines) == 4
    for lo, hi in _x_spans(section, plane):
        assert lo == pytest.approx(0.0, abs=0.1) and hi == pytest.approx(800.0, abs=0.1)
    # ... and both ends cut while the middle stays, in one segment
    section = _trimmed(area, lambda x: 100.0 <= x <= 300.0 or 400.0 <= x <= 700.0, plane)
    for lo, hi in _x_spans(section, plane):
        assert lo == pytest.approx(100.0, abs=2.5) and hi == pytest.approx(700.0, abs=2.5)


def test_a_line_entirely_on_obstacles_is_dropped_and_an_all_blocked_section_refused():
    plane, area = _slab()
    north_blocked = (lambda lat, lon: plane.to_xy(lat, lon)[1] < 200.0)
    section = ss.plan_section(area, 0, 1, 100.0, edge_margin=0.0, heading_deg=90.0,
                              trim_ends_at=north_blocked)
    ys = [plane.to_xy(*s)[1] for s, _ in section.segments()]
    assert len(ys) == 2 and max(ys) < 200.0
    for lo, hi in _x_spans(section, plane):                 # the lines kept are whole
        assert lo == pytest.approx(0.0, abs=0.1) and hi == pytest.approx(800.0, abs=0.1)
    with pytest.raises(ss.SectionError, match='navigable water'):
        ss.plan_section(area, 0, 1, 100.0, heading_deg=90.0,
                        trim_ends_at=lambda lat, lon: False)


def test_a_trimmed_end_shorter_than_the_minimum_length_is_dropped():
    plane, area = _slab()
    with pytest.raises(ss.SectionError, match='navigable water'):
        _trimmed(area, lambda x: 395.0 <= x <= 400.0, plane)       # 5 m < min_length 10
    section = _trimmed(area, lambda x: 380.0 <= x <= 400.0, plane)
    for lo, hi in _x_spans(section, plane):
        assert hi - lo == pytest.approx(20.0, abs=2.5)


def test_the_trim_keeps_the_maps_clearance_around_the_new_ends():
    # the real judge: a costmap map whose cells east of 600 m are occupied, and a 40 m
    # clearance; the clearance is a disc around each end, so the end sits 40 m short of it
    pytest.importorskip('osgeo')
    import numpy as np
    from marine_simulation import demo_costmap
    lat0, lon0 = 43.0, -70.7
    plane, area = _slab(lat0, lon0)
    resolution, rows, cols = 2.5, 280, 440                  # x -100..1000, y -100..600
    origin_xy = (-100.0, -100.0)
    xs = origin_xy[0] + (np.arange(cols) + 0.5) * resolution
    occupied = np.zeros((rows, cols), dtype=bool)
    occupied[:, xs >= 600.0] = True
    clearance = demo_costmap.MapClearance(occupied, np.zeros_like(occupied), resolution,
                                          origin_xy, lat0, lon0, clearance_m=40.0)
    section = ss.plan_section(area, 0, 1, 100.0, edge_margin=0.0, min_length=10.0,
                              heading_deg=90.0, trim_ends_at=clearance.navigable_at)
    assert len(section.segments()) == 4
    for start, end in section.segments():
        for point in (start, end):
            assert clearance.navigable_at(*point)
        x_end = max(plane.to_xy(*start)[0], plane.to_xy(*end)[0])
        # 40 m short of the first occupied cell, give or take a cell and the two planes'
        # scale (the plane's sphere against the map's ellipsoid: about 0.3 %)
        assert 600.0 - 40.0 - 5.0 <= x_end <= 600.0 - 40.0 + 2.5
        # and the map nav2 plans on agrees: no occupied cell within 40 m of the end
        x_map, y_map = clearance._xy(*(start if plane.to_xy(*start)[0] == x_end else end))
        cx = xs[None, :].repeat(rows, axis=0)[occupied]
        ys = origin_xy[1] + (rows - 1 - np.arange(rows) + 0.5) * resolution
        cy = ys[:, None].repeat(cols, axis=1)[occupied]
        assert np.hypot(cx - x_map, cy - y_map).min() >= 40.0 - resolution


def test_every_segment_of_a_concave_line_is_trimmed_at_its_own_ends():
    # a U (arms 0..200 and 400..600 above y 200): the lines through the arms have two
    # segments, each trimmed at both its ends; an arm wholly on obstacles drops its segment
    plane = ss.LocalPlane(43.0, -70.7)
    ring = [plane.to_latlon(*p) for p in
            ((0, 0), (600, 0), (600, 600), (400, 600), (400, 200), (200, 200), (200, 600),
             (0, 600))]

    def trimmed(rule):
        return ss.plan_section(ring, 0, 1, 100.0, edge_margin=0.0, min_length=10.0,
                               heading_deg=90.0, trim_ends_at=_navigable_by_x(plane, rule))

    # obstacles along the inner sides of both arms (on into the gap) and the outer side of
    # the east one
    section = trimmed(lambda x: not (150.0 <= x <= 450.0 or x >= 560.0))
    arms = [line for line in section.lines if len(line) == 2]
    assert arms
    for line in arms:
        spans = sorted(sorted(plane.to_xy(*p)[0] for p in segment) for segment in line)
        assert spans[0] == [pytest.approx(0.0, abs=0.1), pytest.approx(150.0, abs=2.5)]
        assert spans[1] == [pytest.approx(450.0, abs=2.5), pytest.approx(560.0, abs=2.5)]
    # the lines below the U's gap are one segment, 0..600, whose middle (150..450) is
    # obstacle: kept whole between their trimmed ends
    for line in section.lines:
        if len(line) == 1:
            xs = sorted(plane.to_xy(*p)[0] for p in line[0])
            assert xs == [pytest.approx(0.0, abs=0.1), pytest.approx(560.0, abs=2.5)]
    # the west arm wholly on obstacles: its segment goes, the east arm's stays
    section = trimmed(lambda x: x > 250.0)
    for line in section.lines:
        for segment in line:
            xs = sorted(plane.to_xy(*p)[0] for p in segment)
            assert xs[0] >= 200.0 - 2.5
    assert any(min(plane.to_xy(*p)[0] for p in line[0]) >= 400.0 - 2.5
               for line in section.lines)


def test_the_trim_comes_after_the_map_clip_and_the_nearest_corner_start_after_it():
    plane, area = _slab()
    section = ss.plan_section(area, 0, 1, 100.0, edge_margin=0.0, min_length=10.0,
                              heading_deg=90.0, start=plane.to_latlon(560.0, 390.0),
                              navigable_at=_navigable_by_x(plane, lambda x: x < 600.0),
                              trim_ends_at=_navigable_by_x(plane, lambda x: x < 560.0))
    for lo, hi in _x_spans(section, plane):
        assert hi == pytest.approx(560.0, abs=2.5)
    first = _first_point(section, plane)
    assert first[0] == pytest.approx(560.0, abs=2.5) and first[1] > 300.0


def test_without_a_trim_judge_the_lines_are_the_plain_ones():
    plane, area = _slab()
    assert ss.plan_section(area, 0, 1, 100.0, heading_deg=90.0).segments() == ss.plan_section(
        area, 0, 1, 100.0, heading_deg=90.0, trim_ends_at=None).segments()
    free = ss.plan_section(area, 0, 1, 100.0, heading_deg=90.0,
                           trim_ends_at=lambda lat, lon: True)
    plain = ss.plan_section(area, 0, 1, 100.0, heading_deg=90.0)
    for (s1, e1), (s2, e2) in zip(plain.segments(), free.segments()):
        assert length_m(plane, s1, e1) == pytest.approx(length_m(plane, s2, e2), abs=1e-6)


# -- the grid layout: a checkerboard of equal cells, neighbours square to each other ----------

@pytest.mark.parametrize('count, rows', [(1, [1]), (2, [2]), (3, [2, 1]), (4, [2, 2]),
                                         (5, [3, 2]), (9, [3, 3, 3])])
def test_the_grid_has_rows_of_about_the_square_root(count, rows):
    assert ss.grid_rows(count) == rows and sum(rows) == count


@pytest.mark.parametrize('count', [1, 2, 3, 4])
def test_every_grid_cell_has_an_equal_share_and_lines_inside_the_area(count):
    area = shipped_area()
    plane = ss.LocalPlane(sum(p[0] for p in area) / len(area), sum(p[1] for p in area) / len(area))
    whole = ss.plan_section(area, 0, 1, 60.0, 40.0, 30.0).area_m2
    for index in range(count):
        section = ss.plan_section(area, index, count, 60.0, 40.0, 30.0, layout='grid')
        assert section.area_m2 == pytest.approx(whole / count, rel=0.02)
        assert section.lines
        for start, end in section.segments():
            assert inside(area, start, plane) and inside(area, end, plane)


def test_four_boats_in_a_grid_run_two_directions_square_to_each_other():
    area = shipped_area()
    angles = [ss.plan_section(area, i, 4, 60.0, 40.0, 30.0, layout='grid').angle_deg
              for i in range(4)]
    base = ss.plan_section(area, 0, 4, 60.0, 40.0, 30.0).angle_deg
    # cells 0 and 3 (row + column even) keep the heading, 1 and 2 turn a quarter
    assert angles[0] == pytest.approx(base) and angles[3] == pytest.approx(base)
    assert angles[1] == pytest.approx((base + 90.0) % 180.0)
    assert angles[2] == pytest.approx((base + 90.0) % 180.0)


def test_grid_cells_do_not_overlap():
    area = shipped_area()
    plane = ss.LocalPlane(sum(p[0] for p in area) / len(area), sum(p[1] for p in area) / len(area))
    sections = [ss.plan_section(area, i, 4, 60.0, 40.0, 30.0, layout='grid') for i in range(4)]
    xy = [plane.to_xy(*p) for p in area]
    angle = math.radians(sections[0].angle_deg)
    rotated = [ss.rotate(p, -angle) for p in xy]
    cells = [ss.grid_cell(rotated, i, 4, 3.0)[0] for i in range(4)]
    for i, section in enumerate(sections):
        for start, end in section.segments():
            for point in (start, end):
                p = ss.rotate(plane.to_xy(*point), -angle)
                owners = [j for j, cell in enumerate(cells)
                          if inside([plane.to_latlon(*ss.rotate(c, angle)) for c in cell],
                                    plane.to_latlon(*ss.rotate(p, angle)), plane)]
                assert owners == [i]


def test_the_grid_of_one_boat_is_the_whole_area_along_its_heading():
    area = shipped_area()
    bands = ss.plan_section(area, 0, 1, 60.0, 40.0, 30.0)
    grid = ss.plan_section(area, 0, 1, 60.0, 40.0, 30.0, layout='grid')
    assert grid.angle_deg == pytest.approx(bands.angle_deg)
    assert grid.area_m2 == pytest.approx(bands.area_m2, rel=0.02)


def test_an_unknown_layout_is_refused():
    with pytest.raises(ss.SectionError, match='layout'):
        ss.plan_section(square(), 0, 1, 80.0, layout='spiral')


def test_clip_band_keeps_the_part_of_a_ring_between_two_values():
    ring = [(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0)]
    assert ss.polygon_area(ss.clip_band(ring, 2.0, 5.0)) == pytest.approx(30.0)
    assert ss.clip_band(ring, 20.0, 30.0) == []


def test_grid_cells_share_out_water_not_the_polygon():
    # a 2 km square whose east third is land: an equal split of the polygon gives the east
    # cells little water; weighted by water, every cell gets about a quarter of it
    ring = square(side=2000.0)
    plane = ss.LocalPlane(43.0, -70.7)

    def depth_at(lat, lon):
        x, _ = plane.to_xy(lat, lon)
        return 10.0 if x < 1000.0 / 3.0 else -5.0

    def water(section):
        return sum(length_m(plane, a, b) for a, b in section.segments())

    weighted = [ss.plan_section(ring, i, 4, 50.0, 0.0, 10.0, 0.0, None, depth_at, 2.0, 0.0,
                                None, 'grid') for i in range(4)]
    amounts = [water(s) for s in weighted]
    assert min(amounts) > 0.75 * max(amounts), amounts
    plain = [ss.plan_section(ring, i, 4, 50.0, 0.0, 10.0, 0.0, layout='grid') for i in range(4)]
    assert any(s.area_m2 == pytest.approx(ring_area, rel=0.05)
               for s in plain for ring_area in [2000.0 * 2000.0 / 4.0])


def test_with_the_clips_off_the_lines_are_the_chords_and_the_cuts_still_weigh_water():
    # the demo: lines from edge to edge, the cells still a fair share of the water
    ring = square(side=2000.0)
    plane = ss.LocalPlane(43.0, -70.7)

    def depth_at(lat, lon):
        return 10.0 if plane.to_xy(lat, lon)[0] < 1000.0 / 3.0 else -5.0

    def navigable_at(lat, lon):
        return plane.to_xy(lat, lon)[0] < 1000.0 / 3.0

    for i in range(4):
        clipped = ss.plan_section(ring, i, 4, 50.0, 0.0, 10.0, 0.0, None, depth_at, 2.0, 0.0,
                                  navigable_at, 'grid')
        chords = ss.plan_section(ring, i, 4, 50.0, 0.0, 10.0, 0.0, None, depth_at, 2.0, 0.0,
                                 navigable_at, 'grid', clip_to_depth=False,
                                 clip_to_navigable=False)
        plain = ss.plan_section(ring, i, 4, 50.0, 0.0, 10.0, 0.0, None, depth_at, 2.0, 0.0,
                                navigable_at, 'grid', clip_to_depth=False,
                                clip_to_navigable=False, weight_cells=False)
        # the same weighted cell, so the same lines' positions; unclipped they are longer
        assert chords.area_m2 == pytest.approx(clipped.area_m2)
        assert chords.band == pytest.approx(clipped.band)
        assert len(chords.segments()) >= len(clipped.segments())
        unweighted = ss.plan_section(ring, i, 4, 50.0, 0.0, 10.0, 0.0, layout='grid')
        assert plain.area_m2 == pytest.approx(unweighted.area_m2)
        assert plain.segments() == unweighted.segments()
        # unclipped, the lines run over the land third too: never shorter in all
        assert sum(length_m(plane, a, b) for a, b in chords.segments()) >= \
            sum(length_m(plane, a, b) for a, b in clipped.segments()) - 1e-6
    # and the weighting did change the cuts: the land third went to fewer cells' share
    weighted = [ss.plan_section(ring, i, 4, 50.0, 0.0, 10.0, 0.0, None, depth_at, 2.0, 0.0,
                                None, 'grid', clip_to_depth=False).area_m2 for i in range(4)]
    assert max(weighted) > 1.2 * min(weighted)


def test_with_the_clips_off_a_band_reaches_land_the_clip_would_cut():
    plane, area = _slab()
    shore = _depth_by_x(plane, lambda x: 10.0 if x < 600.0 else -1.0)
    section = ss.plan_section(area, 0, 1, 100.0, edge_margin=0.0, min_length=10.0,
                              heading_deg=90.0, depth_at=shore, min_depth_m=2.0,
                              shore_margin_m=50.0, clip_to_depth=False)
    for lo, hi in _x_spans(section, plane):
        assert (lo, hi) == (pytest.approx(0.0, abs=0.5), pytest.approx(800.0, abs=0.5))
    with pytest.raises(ss.SectionError, match='too small'):    # no "navigable water" hint
        ss.plan_section(area, 0, 1, 100.0, edge_margin=0.0, min_length=1000.0,
                        heading_deg=90.0, depth_at=shore, clip_to_depth=False)


def test_surveyable_length_counts_only_the_usable_samples():
    ring = [(0.0, 0.0), (100.0, 0.0), (100.0, 10.0), (0.0, 10.0)]
    assert ss.surveyable_length(ring, 5.0, lambda u, v: True) == pytest.approx(100.0)
    assert ss.surveyable_length(ring, 5.0, lambda u, v: u < 40.0) == pytest.approx(40.0)
    assert ss.surveyable_length(ring, 50.0, lambda u, v: True) == 0.0


# -- a grid cell grown past its cuts: neighbouring boats' surveys overlap ----------------------

def _spans(section, plane, axis):
    """Return each segment's (low, high) along ``axis`` (0: x, east; 1: y, north)."""
    out = []
    for s, e in section.segments():
        a, b = plane.to_xy(*s)[axis], plane.to_xy(*e)[axis]
        out.append((min(a, b), max(a, b)))
    return out


@pytest.mark.parametrize('angle_deg, expected', [
    # (u_low, u_high, v_low, v_high) for east 1, north 2, west 3, south 4
    (0.0, (3.0, 1.0, 4.0, 2.0)),            # u east, v north
    (30.0, (3.0, 1.0, 4.0, 2.0)),           # still nearest: +u at 30, +v at 120 degrees
    (60.0, (4.0, 2.0, 1.0, 3.0)),           # u nearer north, v nearer west
    (90.0, (4.0, 2.0, 1.0, 3.0)),           # u north, v west
    (135.0, (4.0, 2.0, 1.0, 3.0)),          # a tie: east to the side counter-clockwise of it
    (179.0, (1.0, 3.0, 2.0, 4.0)),          # u west, v south
])
def test_a_compass_extension_goes_to_the_side_facing_nearest_it(angle_deg, expected):
    extend = {'east': 1.0, 'north': 2.0, 'west': 3.0, 'south': 4.0}
    assert ss.grid_extension(extend, math.radians(angle_deg)) == expected


@pytest.mark.parametrize('angle_deg', [k * 7.5 for k in range(24)] + [45.0, 135.0])
def test_every_compass_direction_gets_a_side_of_its_own(angle_deg):
    for direction in ss.COMPASS:
        sides = ss.grid_extension({direction: 1.0}, math.radians(angle_deg))
        assert sorted(sides) == [0.0, 0.0, 0.0, 1.0]
    together = ss.grid_extension({'east': 1.0, 'north': 2.0, 'west': 3.0, 'south': 4.0},
                                 math.radians(angle_deg))
    assert sorted(together) == [1.0, 2.0, 3.0, 4.0]


def test_an_extension_grows_the_cell_and_adds_lines():
    # a 2 km square, lines east-west: four 1 km cells, the SW one (0) runs east-west, the SE
    # one (1) north-south
    ring = square(side=2000.0)
    plane = ss.LocalPlane(43.0, -70.7)
    plain = ss.plan_section(ring, 0, 4, 50.0, 0.0, 10.0, 90.0, layout='grid')
    assert len(plain.lines) == 20
    for lo, hi in _spans(plain, plane, 0):
        assert (lo, hi) == (pytest.approx(-1000.0, abs=0.5), pytest.approx(0.0, abs=0.5))
    east = ss.plan_section(ring, 0, 4, 50.0, 0.0, 10.0, 90.0, layout='grid',
                           extend={'east': 100.0})
    assert len(east.lines) == 20                    # the same lines, longer ...
    for lo, hi in _spans(east, plane, 0):
        assert (lo, hi) == (pytest.approx(-1000.0, abs=0.5), pytest.approx(100.0, abs=0.5))
    assert east.area_m2 == pytest.approx(1100.0 * 1000.0, rel=1e-3)
    north = ss.plan_section(ring, 0, 4, 50.0, 0.0, 10.0, 90.0, layout='grid',
                            extend={'north': 100.0})
    assert len(north.lines) == 22                   # ... or more of them, into the next row
    assert max(hi for _, hi in _spans(north, plane, 1)) == pytest.approx(75.0, abs=0.5)
    # the SE cell's lines run north-south: west of it is across them, one more line each 50 m
    across = ss.plan_section(ring, 1, 4, 50.0, 0.0, 10.0, 90.0, layout='grid',
                             extend={'west': 100.0})
    assert len(across.lines) == len(ss.plan_section(
        ring, 1, 4, 50.0, 0.0, 10.0, 90.0, layout='grid').lines) + 2
    assert min(lo for lo, _ in _spans(across, plane, 0)) == pytest.approx(-75.0, abs=0.5)


def test_an_extension_follows_the_compass_on_a_turned_area():
    # lines north-south: the base frame's u runs north and v west, so the first cell (low u,
    # low v) is the SE one and its lines run north-south
    ring = square(side=2000.0)
    plane = ss.LocalPlane(43.0, -70.7)

    def plan(**extend):
        return ss.plan_section(ring, 0, 4, 50.0, 0.0, 10.0, 0.0, layout='grid',
                               extend=extend)

    plain = plan()
    xs = [plane.to_xy(*s)[0] for s, _ in plain.segments()]
    assert min(xs) > 0.0 and max(xs) < 1000.0       # the SE cell
    for lo, hi in _spans(plain, plane, 1):
        assert (lo, hi) == (pytest.approx(-1000.0, abs=0.5), pytest.approx(0.0, abs=0.5))
    west = plan(west=100.0)                         # across the lines: two more of them
    assert len(west.lines) == len(plain.lines) + 2
    assert min(plane.to_xy(*s)[0] for s, _ in west.segments()) == pytest.approx(-75.0, abs=0.5)
    north = plan(north=100.0)                       # along them: longer lines
    for lo, hi in _spans(north, plane, 1):
        assert (lo, hi) == (pytest.approx(-1000.0, abs=0.5), pytest.approx(100.0, abs=0.5))
    # east and south are the area's edges here: nothing to grow into
    assert plan(east=100.0, south=100.0).segments() == plain.segments()


def test_no_extension_is_the_plan_as_cut():
    area = shipped_area()
    for index in range(4):
        plain = ss.plan_section(area, index, 4, 60.0, 0.0, 30.0, layout='grid')
        for extend in (None, {}, {'east': 0.0, 'west': 0, 'north': 0.0, 'south': 0.0}):
            same = ss.plan_section(area, index, 4, 60.0, 0.0, 30.0, layout='grid',
                                   extend=extend)
            assert same.segments() == plain.segments()
            assert same.area_m2 == plain.area_m2 and same.band == plain.band
    # the bands layout takes a zero extension too
    assert ss.plan_section(area, 1, 4, 60.0, extend={'east': 0.0}).segments() == \
        ss.plan_section(area, 1, 4, 60.0).segments()


def test_an_extension_stays_inside_the_area():
    ring = square(side=2000.0)
    plane = ss.LocalPlane(43.0, -70.7)
    huge = ss.plan_section(ring, 0, 4, 50.0, 0.0, 10.0, 90.0, layout='grid',
                           extend={'east': 1e6, 'north': 1e6, 'west': 1e6, 'south': 1e6})
    assert huge.area_m2 == pytest.approx(2000.0 * 2000.0, rel=1e-3)
    assert len(huge.lines) == 40
    for lo, hi in _spans(huge, plane, 0):
        assert lo >= -1000.5 and hi <= 1000.5
    for lo, hi in _spans(huge, plane, 1):
        assert lo >= -1000.5 and hi <= 1000.5


def test_the_demo_extension_gives_the_shipped_areas_nw_cell_a_line_and_a_longer_reach():
    area = shipped_area()
    plane = ss.LocalPlane(sum(p[0] for p in area) / len(area), sum(p[1] for p in area) / len(area))
    # a metre of margin keeps the ends off the boundary, where the ray cast is undecided
    plain = ss.plan_section(area, 2, 4, 60.0, 1.0, 30.0, layout='grid')
    grown = ss.plan_section(area, 2, 4, 60.0, 1.0, 30.0, layout='grid',
                            extend={'east': 60.0, 'south': 200.0})
    assert len(grown.lines) == len(plain.lines) + 1
    assert max(hi for _, hi in _spans(grown, plane, 0)) > \
        max(hi for _, hi in _spans(plain, plane, 0)) + 30.0
    assert min(lo for lo, _ in _spans(grown, plane, 1)) < \
        min(lo for lo, _ in _spans(plain, plane, 1)) - 100.0
    for start, end in grown.segments():
        assert inside(area, start, plane) and inside(area, end, plane)


@pytest.mark.parametrize('extend, match', [
    ({'east': -1.0}, 'east extension'),
    ({'north': float('nan')}, 'north extension'),
    ({'south': float('inf')}, 'south extension'),
    ({'west': True}, 'west extension'),
    ({'west': '10'}, 'west extension'),
    ({'up': 10.0}, "'up' is not one of east, north, west, south"),
    ([10.0, 0.0, 0.0, 0.0], 'compass directions'),
])
def test_a_bad_extension_is_refused(extend, match):
    with pytest.raises(ss.SectionError, match=match):
        ss.plan_section(square(), 0, 4, 50.0, layout='grid', extend=extend)


def test_only_the_grid_extends_a_section():
    with pytest.raises(ss.SectionError, match='only the grid'):
        ss.plan_section(square(), 0, 4, 50.0, extend={'east': 10.0})
