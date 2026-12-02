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
Split a target area into one section per boat and turn a section into a survey mission.

The area is the polygon of a latched ``marine_interfaces/SurveyArea`` (latitude and longitude).
It is cut across the survey lines into as many bands of equal area as there are boats; the
i-th selected boat, in roster order, gets the i-th band (the ``bands`` layout). The ``grid``
layout cuts it into a checkerboard of cells of equal area instead (2 by 2 for four boats), and
neighbouring cells run their lines square to each other, so the boats do not all survey the
same way. Inside its part a boat runs parallel lines, alternating direction, as a CAMP
``SurveyPattern`` whose ``TrackLine`` children each have
two ``Waypoint`` children: the plan ``mission_manager`` reads from
``marine/mission_manager/command`` (``replace_task mission_plan <json>``), so a real boat would
run the same thing.

Everything is plain Python on a local tangent plane at the polygon's centre (the area is a few
kilometres across, so the error is well under a metre); nothing here needs ROS.
"""

import json
import math
from typing import Callable, Dict, List, Mapping, Optional, Sequence, Tuple

EARTH_RADIUS_M = 6371008.8
KNOTS_TO_MS = 0.514444

# limits that keep a bad request (a huge area, a tiny spacing) from running for minutes or
# producing a plan mission_manager cannot take
MAX_BAND_STEPS = 200000
MAX_LINES = 500
MAX_BOATS = 64

# an extra sample of the area per spacing/this many metres when integrating band areas
_SAMPLES_PER_SPACING = 20.0
# the depth along a line is sampled at most this far apart (the demo truth grid's cell)
CLIP_STEP_M = 2.0

# how the area is shared out (plan_section): parallel bands, or a checkerboard of cells
LAYOUTS = ('bands', 'grid')
# the grid's cuts measure surveyable water on lines this far apart, sampled this often along
# them: coarse, since they only share the work out (the lines themselves clip at CLIP_STEP_M)
GRID_WEIGHT_STEP_M = 20.0
GRID_WEIGHT_SAMPLE_M = 10.0
# the compass directions a grid cell can be extended in (plan_section's ``extend``), in the
# order of their maths angles: east 0, north a quarter turn, and so on
COMPASS = ('east', 'north', 'west', 'south')


class SectionError(ValueError):
    """The area cannot be split or surveyed as asked."""


Point = Tuple[float, float]


class LocalPlane:
    """An equirectangular tangent plane at ``(lat0, lon0)``, in metres east and north."""

    def __init__(self, lat0: float, lon0: float):
        self.lat0 = lat0
        self.lon0 = lon0
        self._k = math.radians(1.0) * EARTH_RADIUS_M
        self._cos = math.cos(math.radians(lat0))

    def to_xy(self, lat: float, lon: float) -> Point:
        return ((lon - self.lon0) * self._k * self._cos, (lat - self.lat0) * self._k)

    def to_latlon(self, x: float, y: float) -> Point:
        return (self.lat0 + y / self._k, self.lon0 + x / (self._k * self._cos))


def polygon_area(points: Sequence[Point]) -> float:
    """Return the absolute area of a simple polygon (shoelace)."""
    total = 0.0
    for i, (x1, y1) in enumerate(points):
        x2, y2 = points[(i + 1) % len(points)]
        total += x1 * y2 - x2 * y1
    return abs(total) / 2.0


def rotate(point: Point, angle: float) -> Point:
    """Rotate ``point`` by ``angle`` radians counter-clockwise about the origin."""
    c, s = math.cos(angle), math.sin(angle)
    return (point[0] * c - point[1] * s, point[0] * s + point[1] * c)


def line_heading(points: Sequence[Point]) -> float:
    """
    Return the direction, in radians, of the long side of the polygon's smallest bounding box.

    The box is tried along every edge direction; ties go to the first edge, so the answer is
    deterministic. Survey lines run along the long side: fewer, longer lines.
    """
    best = None
    for i, (x1, y1) in enumerate(points):
        x2, y2 = points[(i + 1) % len(points)]
        if x1 == x2 and y1 == y2:
            continue
        angle = math.atan2(y2 - y1, x2 - x1)
        turned = [rotate(p, -angle) for p in points]
        width = max(p[0] for p in turned) - min(p[0] for p in turned)
        height = max(p[1] for p in turned) - min(p[1] for p in turned)
        if best is None or width * height < best[0] - 1e-9:
            best = (width * height, angle if width >= height else angle + math.pi / 2.0)
    if best is None:
        raise SectionError('the area has no edge')
    return best[1] % math.pi


def crossings(points: Sequence[Point], v: float) -> List[float]:
    """
    Return the sorted ``u`` where the horizontal line at ``v`` crosses the polygon's boundary.

    An edge counts when ``v`` is in ``[low, high)`` of its ends, so a line through a vertex is
    counted once or not at all, and the answer always has an even length.
    """
    found = []
    for i, (u1, v1) in enumerate(points):
        u2, v2 = points[(i + 1) % len(points)]
        if v1 == v2:
            continue
        low, high = (v1, v2) if v1 < v2 else (v2, v1)
        if low <= v < high:
            found.append(u1 + (v - v1) * (u2 - u1) / (v2 - v1))
    return sorted(found)


def crossing_clearances(points: Sequence[Point], v: float) -> List[Tuple[float, float]]:
    """
    Return ``(u, sin)`` for every crossing of the horizontal line at ``v``, sorted by ``u``.

    ``sin`` is the sine of the angle between the line and the edge crossed (1.0: square on). A
    point ``m`` metres from the edge, measured square to it, is ``m / sin`` along the line, so
    that is how far a segment's end must be pulled in to keep ``m`` of clearance.
    """
    found = []
    for i, (u1, v1) in enumerate(points):
        u2, v2 = points[(i + 1) % len(points)]
        if v1 == v2:
            continue
        low, high = (v1, v2) if v1 < v2 else (v2, v1)
        if low <= v < high:
            length = math.hypot(u2 - u1, v2 - v1)
            found.append((u1 + (v - v1) * (u2 - u1) / (v2 - v1), abs(v2 - v1) / length))
    return sorted(found)


def covered_length(points: Sequence[Point], v: float) -> float:
    """Return the length of the line at ``v`` that is inside the polygon."""
    xs = crossings(points, v)
    return sum(xs[i + 1] - xs[i] for i in range(0, len(xs) - 1, 2))


def band_edges(points: Sequence[Point], count: int, step: float,
               weights: Optional[Sequence[float]] = None,
               length_at: Optional[Callable[[float], float]] = None) -> List[float]:
    """
    Return the ``count + 1`` values of ``v`` that cut the polygon into bands of equal area.

    The covered length is integrated across ``v`` in steps of ``step`` metres and the cuts are
    interpolated where the running area reaches each equal share. ``weights`` (one per band)
    makes the shares proportional to them instead. ``length_at(v)`` replaces the covered
    length (``surveyable_length``: equal shares of water rather than of area).
    """
    if length_at is None:
        def length_at(v):
            return covered_length(points, v)
    low = min(p[1] for p in points)
    high = max(p[1] for p in points)
    steps = max(1, int(math.ceil((high - low) / step)))
    if steps > MAX_BAND_STEPS:
        raise SectionError('the area is %.0f spacings across; the limit is %d samples'
                           % ((high - low) / (step * _SAMPLES_PER_SPACING), MAX_BAND_STEPS))
    h = (high - low) / steps
    cumulative = [0.0]
    for k in range(steps):
        cumulative.append(cumulative[-1] + length_at(low + (k + 0.5) * h) * h)
    total = cumulative[-1]
    if total <= 0.0:
        raise SectionError('the area has no extent')
    if weights is None:
        weights = [1.0] * count
    shares = [sum(weights[:b]) / sum(weights) for b in range(count + 1)]
    edges = [low]
    k = 0
    for b in range(1, count):
        target = total * shares[b]
        while k < steps - 1 and cumulative[k + 1] < target:
            k += 1
        span = cumulative[k + 1] - cumulative[k]
        fraction = (target - cumulative[k]) / span if span > 0.0 else 0.0
        edges.append(low + (k + fraction) * h)
    edges.append(high)
    return edges


def band_lines(points: Sequence[Point], v_low: float, v_high: float, spacing: float,
               edge_margin: float, min_length: float) -> List[List[Tuple[float, float, float]]]:
    """
    Return the survey lines of one band as ``[[(v, u_start, u_end), ...], ...]``.

    One entry per line position, in increasing ``v``; the inner list holds the segments of that
    line inside the polygon (more than one where the outline is concave). The first line is half
    a spacing from the band's lower edge, so the lines of two neighbouring bands are a full
    spacing apart. Segments are pulled in from the boundary by ``edge_margin`` at both ends,
    measured square to the edge crossed (not along the line), and dropped when
    shorter than ``min_length``. Direction alternates from line to line (boustrophedon).
    """
    width = v_high - v_low
    count = max(1, int(round(width / spacing)))
    if count > MAX_LINES:
        raise SectionError('a band of %.0f m at a spacing of %g m is %d lines; the limit is %d'
                           % (width, spacing, count, MAX_LINES))
    positions = [v_low + width * (k + 0.5) / count for k in range(count)]
    lines = []
    for index, v in enumerate(positions):
        xs = crossing_clearances(points, v)
        segments = []
        for i in range(0, len(xs) - 1, 2):
            # inset square to the edge, not along the line: at an oblique boundary the end moves
            # in by margin / sin(angle), so the clearance is the margin whatever the angle
            u0 = xs[i][0] + edge_margin / xs[i][1]
            u1 = xs[i + 1][0] - edge_margin / xs[i + 1][1]
            if u1 - u0 >= min_length:
                segments.append((v, u0, u1))
        if index % 2:
            segments = [(v_, u1, u0) for v_, u0, u1 in reversed(segments)]
        if segments:
            lines.append(segments)
    return lines


def clip_band(points: Sequence[Point], v_low: float, v_high: float) -> List[Point]:
    """
    Return the part of the polygon with ``v_low <= v <= v_high``, as a ring.

    Sutherland-Hodgman against the two edges of the band. A concave outline that leaves the
    band and comes back gives one ring joined along the band's edge; that edge lies on the cut,
    so the crossings of a survey line pair up as they would on the separate pieces.
    """
    def clip(ring, keep, cut):
        out = []
        for i, current in enumerate(ring):
            previous = ring[i - 1]
            if keep(current):
                if not keep(previous):
                    out.append(cut(previous, current))
                out.append(current)
            elif keep(previous):
                out.append(cut(previous, current))
        return out

    def at(v):
        def cut(a, b):
            t = (v - a[1]) / (b[1] - a[1])
            return (a[0] + t * (b[0] - a[0]), v)
        return cut

    ring = clip(list(points), lambda p: p[1] >= v_low, at(v_low))
    return clip(ring, lambda p: p[1] <= v_high, at(v_high)) if ring else []


def surveyable_length(points: Sequence[Point], v: float,
                      usable: Callable[[float, float], bool],
                      sample: float = GRID_WEIGHT_SAMPLE_M) -> float:
    """
    Return how much of the line at ``v`` inside the polygon is ``usable(u, v)``, in metres.

    Each inside segment is sampled at the middles of ``sample``-metre pieces; a usable sample
    counts for its piece.
    """
    xs = crossings(points, v)
    total = 0.0
    for i in range(0, len(xs) - 1, 2):
        span = xs[i + 1] - xs[i]
        pieces = max(1, int(math.ceil(span / sample)))
        piece = span / pieces
        total += piece * sum(1 for k in range(pieces)
                             if usable(xs[i] + (k + 0.5) * piece, v))
    return total


def grid_rows(count: int) -> List[int]:
    """Return the cells per row of the checkerboard for ``count`` boats (4: ``[2, 2]``)."""
    columns = int(math.ceil(math.sqrt(count)))
    rows = int(math.ceil(count / columns))
    return [columns] * (rows - 1) + [count - columns * (rows - 1)]


def grid_cell(rotated: Sequence[Point], index: int, count: int, step: float,
              usable: Optional[Callable[[float, float], bool]] = None,
              extend: Optional[Sequence[float]] = None) -> Tuple[List[Point], bool]:
    """
    Return cell ``index`` of the checkerboard, in the frame of ``rotated``, and whether it turns.

    The rows are bands across ``v`` with areas in proportion to their cells, each row is cut
    along ``u`` into cells of equal area, so every cell has the same share; cells count along
    the rows. ``usable(u, v)`` (in the frame of ``rotated``) makes the shares equal shares of
    usable water instead (``surveyable_length``, measured every ``GRID_WEIGHT_STEP_M``): the
    area's polygon takes in land and shallows, and an equal share of it left a corner cell a
    single line (2026-10-22). A cell whose row and column add up to an odd number runs its
    lines square to the rest (``True``): neighbours never share a direction. ``extend``
    (``u_low, u_high, v_low, v_high``, metres, ``grid_extension``) grows the cell past its
    cuts on those sides, into its neighbours: the cuts are made as without it, so no other
    cell moves, and the grown cell is still clipped to the area (an outer side of the grid has
    no cut and follows the area). ``None`` or all zeros is the cell as cut.
    """
    rows = grid_rows(count)
    if usable is not None:
        step = max(step, GRID_WEIGHT_STEP_M)

    def water(ring, ok):
        if usable is None:
            return None
        return lambda v: surveyable_length(ring, v, ok)

    edges = band_edges(rotated, len(rows), step, rows, water(rotated, usable))
    row = 0
    while index >= sum(rows[:row + 1]):
        row += 1
    column = index - sum(rows[:row])
    strip = clip_band(rotated, edges[row], edges[row + 1])
    if len(strip) < 3 or polygon_area(strip) <= 0.0:
        raise SectionError('row %d of the grid has no extent' % (row + 1))
    # a quarter turn makes u the band axis: (u, v) -> (-v, u)
    turned = [rotate(p, math.pi / 2.0) for p in strip]
    cuts = band_edges(turned, rows[row], step, None, water(
        turned, None if usable is None
        else lambda u, v: usable(*rotate((u, v), -math.pi / 2.0))))
    if extend is not None and any(extend):
        u_low, u_high, v_low, v_high = extend
        strip = clip_band(rotated, edges[row] - v_low, edges[row + 1] + v_high)
        turned = [rotate(p, math.pi / 2.0) for p in strip]
        # the grown strip can reach past the row's own ends: an outer side stays open
        cell = clip_band(turned, cuts[column] - u_low if column > 0 else -math.inf,
                         cuts[column + 1] + u_high if column < rows[row] - 1 else math.inf)
    else:
        cell = clip_band(turned, cuts[column], cuts[column + 1])
    if len(cell) < 3 or polygon_area(cell) <= 0.0:
        raise SectionError('cell %d of the grid has no extent' % (index + 1))
    return [rotate(p, -math.pi / 2.0) for p in cell], (row + column) % 2 == 1


def grid_extension(extend: Optional[Mapping[str, float]], angle: float
                   ) -> Tuple[float, float, float, float]:
    """
    Return ``extend`` (metres by compass direction) as ``(u_low, u_high, v_low, v_high)``.

    ``angle`` is the maths angle of the base frame's ``u`` axis (east 0, counter-clockwise):
    ``+u`` points at ``angle``, ``+v`` a quarter turn on, ``-u`` a half, ``-v`` three
    quarters. Each direction goes to the side whose outward normal is nearest it; the four
    are a quarter turn apart, as the sides are, so one shift maps them all and no two share a
    side (a base frame 45 degrees off, a tie, takes east to the side counter-clockwise of it).
    Raises ``SectionError`` for a direction that is not one of ``COMPASS`` or a distance that
    is negative or not a finite number. ``None`` or ``{}`` is no extension.
    """
    sides = [0.0] * 4                   # +u, +v, -u, -v
    if extend is None:
        return (0.0, 0.0, 0.0, 0.0)
    if not isinstance(extend, Mapping):
        raise SectionError('the extension must map compass directions to metres, got %r'
                           % (extend,))
    # the side east falls on; north, west and south follow a quarter turn apart
    shift = int(math.floor(((-angle) % (2.0 * math.pi)) / (math.pi / 2.0) + 0.5))
    for direction, metres in extend.items():
        if direction not in COMPASS:
            raise SectionError('extension %r is not one of %s'
                               % (direction, ', '.join(COMPASS)))
        if isinstance(metres, bool) or not isinstance(metres, (int, float)) \
                or not math.isfinite(metres) or metres < 0.0:
            raise SectionError('the %s extension must be a finite number of metres, not '
                               'negative, got %r' % (direction, metres))
        sides[(shift + COMPASS.index(direction)) % 4] = float(metres)
    return (sides[2], sides[0], sides[3], sides[1])


def _flip(line: List[Tuple[float, float, float]]) -> List[Tuple[float, float, float]]:
    """Return the line run the other way: segments in reverse order, each end for end."""
    return [(v, u1, u0) for v, u0, u1 in reversed(line)]


def _runs_up(line: List[Tuple[float, float, float]]) -> bool:
    """Whether the line is run toward increasing ``u``."""
    return line[0][2] > line[0][1]


def nearest_first(lines: List[List[Tuple[float, float, float]]],
                  boat: Tuple[float, float]) -> List[List[Tuple[float, float, float]]]:
    """
    Reorder a band's lines so the boat starts at the corner nearest to it.

    ``lines`` is ``band_lines``' answer (one entry per line position, in increasing ``v``,
    directions alternating) and ``boat`` the boat's ``(u, v)`` in the same rotated frame. The
    lines are run from whichever end of the band is nearer the boat (the first line is the
    nearest of the two outermost lines), and the first line begins at its end nearer the boat;
    the direction alternates from there. The set of lines is unchanged, only the order and the
    ends. A boat in the middle of a band still starts at an outer line, so the lines stay a
    single sweep with no jump back.

    Found live (2026-10-21): the bands' fixed first corner put two boats' first goal 1.65 km
    away, outside nav2's planning window, and those sections failed before they began.
    """
    if not lines:
        return lines
    u_boat, v_boat = boat
    ordered = list(lines)
    if abs(ordered[-1][0][0] - v_boat) < abs(ordered[0][0][0] - v_boat):
        ordered.reverse()
    first = ordered[0]
    near_u, far_u = first[0][1], first[-1][2]
    if abs(far_u - u_boat) < abs(near_u - u_boat):
        ordered[0] = _flip(first)
    out = [ordered[0]]
    for line in ordered[1:]:
        if _runs_up(line) == _runs_up(out[-1]):
            line = _flip(line)
        out.append(line)
    return out


Depth = Callable[[float, float], Optional[float]]
# ``navigable_at(lat, lon)``: True where a boat may be, judged on the SAME map nav2 plans on
# (``demo_costmap.MapClearance``); the clearance from the map's obstacles is built into it.
Navigable = Callable[[float, float], bool]


def navigable_runs(depths: Sequence[Optional[float]], step: float, min_depth: float,
                   margin: float) -> List[Tuple[int, int]]:
    """
    Return the ``(first, last)`` sample indices of every run of navigable samples.

    A sample is navigable when its depth is a number at least ``min_depth`` (``None``, off the
    grid or no data, is not), and when every sample within ``margin`` metres of it along the
    line (``step`` metres apart) is navigable too: the runs are eroded by the margin at both
    ends and around every gap, so a line end keeps that much water between it and the shore.
    """
    good = [d is not None and math.isfinite(d) and d >= min_depth for d in depths]
    n = len(good)
    reach = int(math.ceil(margin / step)) if step > 0.0 and margin > 0.0 else 0
    bad_before = [0]
    for g in good:
        bad_before.append(bad_before[-1] + (0 if g else 1))
    kept = []
    for i in range(n):
        lo, hi = max(0, i - reach), min(n, i + reach + 1)
        kept.append(bad_before[hi] - bad_before[lo] == 0)
    runs = []
    start = None
    for i, k in enumerate(kept + [False]):
        if k and start is None:
            start = i
        elif not k and start is not None:
            runs.append((start, i - 1))
            start = None
    return runs


def clip_to_water(lines: List[List[Tuple[float, float, float]]], to_latlon,
                  depth_at: Depth, min_depth: float, margin: float,
                  min_length: float) -> List[List[Tuple[float, float, float]]]:
    """
    Cut every segment of ``lines`` back to the longest run of navigable water along it.

    ``lines`` is ``band_lines``' answer in the rotated frame and ``to_latlon(u, v)`` maps a
    point of that frame to (lat, lon) for ``depth_at``. Each segment is sampled every
    ``CLIP_STEP_M`` (or less) from end to end; ``navigable_runs`` says which parts are water
    with ``margin`` to spare, and the longest such run replaces the segment (one run, so a
    line stays one straight pass; a second pocket of water on the same line is left for a
    later survey). Runs shorter than ``min_length`` are dropped, and so are lines left with no
    segment; the running direction of each segment is kept.

    Found live (2026-10-21): the target polygon's edges lie on the shore, the geometric
    ``edge_margin`` knows nothing of depth, and all four boats drove their line ends onto the
    beach at 13 to 22 m/s and stuck there.
    """
    out = []
    for line in lines:
        clipped = []
        for v, u0, u1 in line:
            forward = u1 >= u0
            lo, hi = (u0, u1) if forward else (u1, u0)
            length = hi - lo
            count = max(2, int(math.ceil(length / CLIP_STEP_M)) + 1)
            step = length / (count - 1)
            us = [lo + k * step for k in range(count)]
            depths = [depth_at(*to_latlon(u, v)) for u in us]
            best = None
            for first, last in navigable_runs(depths, step, min_depth, margin):
                if best is None or last - first > best[1] - best[0]:
                    best = (first, last)
            if best is None:
                continue
            a, b = us[best[0]], us[best[1]]
            if b - a < min_length:
                continue
            clipped.append((v, a, b) if forward else (v, b, a))
        if clipped:
            out.append(clipped)
    return out


def clip_to_map(lines: List[List[Tuple[float, float, float]]], to_latlon,
                navigable_at: Navigable, min_length: float
                ) -> List[List[Tuple[float, float, float]]]:
    """
    Cut every segment back to its longest run of samples ``navigable_at`` accepts.

    The same sampling as ``clip_to_water`` (every ``CLIP_STEP_M`` or less, both ends
    included), but the judge is the costmap map nav2 plans on, with the clearance from its
    obstacles already built into ``navigable_at``: no erosion here, a sample is in or out.
    The longest run of each segment is kept, runs under ``min_length`` and lines left with
    no segment are dropped, directions are kept.

    Found live (2026-10-21, run 5): the grid clip is one-dimensional along the line while
    the costmap's obstacles are grown in two dimensions, so a line end 27 m from the
    nearest shallow cell passed the clip and sat on an occupied cell; NavFn refused every
    plan to it and the boat ran its line into the obstacle regardless.
    """
    out = []
    for line in lines:
        clipped = []
        for v, u0, u1 in line:
            forward = u1 >= u0
            lo, hi = (u0, u1) if forward else (u1, u0)
            length = hi - lo
            count = max(2, int(math.ceil(length / CLIP_STEP_M)) + 1)
            step = length / (count - 1)
            us = [lo + k * step for k in range(count)]
            good = [bool(navigable_at(*to_latlon(u, v))) for u in us]
            best = None
            start = None
            for i, g in enumerate(good + [False]):
                if g and start is None:
                    start = i
                elif not g and start is not None:
                    if best is None or i - 1 - start > best[1] - best[0]:
                        best = (start, i - 1)
                    start = None
            if best is None:
                continue
            a, b = us[best[0]], us[best[1]]
            if b - a < min_length:
                continue
            clipped.append((v, a, b) if forward else (v, b, a))
        if clipped:
            out.append(clipped)
    return out


def _samples(u0: float, u1: float) -> Tuple[List[float], bool]:
    """Return the ``u`` sampled along a segment, low to high, and whether it runs up."""
    forward = u1 >= u0
    lo, hi = (u0, u1) if forward else (u1, u0)
    count = max(2, int(math.ceil((hi - lo) / CLIP_STEP_M)) + 1)
    step = (hi - lo) / (count - 1)
    return [lo + k * step for k in range(count)], forward


def trim_ends_to_map(lines: List[List[Tuple[float, float, float]]], to_latlon,
                     navigable_at: Navigable, min_length: float
                     ) -> List[List[Tuple[float, float, float]]]:
    """
    Cut back the stretches at both ends of every segment that ``navigable_at`` refuses.

    Sampled as ``clip_to_map`` (every ``CLIP_STEP_M`` or less, both ends included) and judged
    by the same ``navigable_at`` (``demo_costmap.MapClearance``: a free cell of the map nav2
    plans on with its clearance to spare, so the clearance is a disc around the new end, not
    a distance along the line). Each segment then runs from its first accepted sample to its
    last; whatever lies between stays, refused or not: an intertidal patch or an island in
    the middle of a line is the navigator's to go around. Only the ends must be reachable:
    the avoidance controller's corridor is pinned to them, so it cannot move an end that lies
    on an obstacle (it hands the nominal line through and the boat grounds), and NavFn
    refuses a transit to a start on one. Every segment of a line (``band_lines`` gives
    several where the outline is concave) is trimmed at its own two ends. A segment with no
    accepted sample, or shorter than ``min_length`` once trimmed, is dropped, and so is a line
    left with none; running directions are kept.

    Unlike ``clip_to_map``, which keeps the longest navigable run and so splits or shortens a
    line at a patch in its middle, this keeps the line whole between its new ends
    (2026-10-22: the demo's lines run edge to edge, and their ends on the flats and the shore
    were the ones the boats could not avoid).
    """
    out = []
    for line in lines:
        trimmed = []
        for v, u0, u1 in line:
            us, forward = _samples(u0, u1)
            good = [i for i, u in enumerate(us) if navigable_at(*to_latlon(u, v))]
            if not good:
                continue
            a, b = us[good[0]], us[good[-1]]
            if b - a < min_length:
                continue
            trimmed.append((v, a, b) if forward else (v, b, a))
        if trimmed:
            out.append(trimmed)
    return out


class Section:
    """One boat's part of the area: its lines in order, as latitude/longitude end points."""

    def __init__(self, index: int, count: int, lines: List[List[Tuple[Point, Point]]],
                 band: Tuple[float, float], angle_deg: float, area_m2: float):
        self.index = index
        self.count = count
        self.lines = lines          # [[(start, end), ...] per line position]
        self.band = band
        self.angle_deg = angle_deg      # the lines' direction as a maths angle (east = 0, ccw)
        self.area_m2 = area_m2

    def segments(self) -> List[Tuple[Point, Point]]:
        """Return every segment in the order the boat runs them."""
        return [s for line in self.lines for s in line]

    def resume(self, numbers: Sequence[int]) -> 'Section':
        """
        Return the section cut down to the segments ``numbers`` (of ``segments()``), in order.

        A recovery resends the lines of a section that were not run yet (``watchdog_core``):
        the same segments, ends and directions as planned, not a new plan from where the boat
        is, so the numbers the mission's line tasks carry keep their meaning. Each segment is
        a line of its own. Raises ``SectionError`` for an empty list, a repeated number or one
        that is not a segment of this section.
        """
        segments = self.segments()
        numbers = list(numbers)
        if not numbers:
            raise SectionError('a resume needs at least one line')
        if len(set(numbers)) != len(numbers):
            raise SectionError('a resume lists a line twice: %r' % (numbers,))
        for n in numbers:
            if isinstance(n, bool) or not isinstance(n, int) or not 0 <= n < len(segments):
                raise SectionError('line %r is not one of the %d lines of the section'
                                   % (n, len(segments)))
        return Section(self.index, self.count, [[segments[n]] for n in numbers], self.band,
                       self.angle_deg, self.area_m2)


def plan_section(area: Sequence[Point], index: int, count: int, spacing: float,
                 edge_margin: float = 15.0, min_length: float = 30.0,
                 heading_deg: Optional[float] = None,
                 start: Optional[Point] = None,
                 depth_at: Optional[Depth] = None, min_depth_m: float = 0.0,
                 shore_margin_m: float = 0.0,
                 navigable_at: Optional[Navigable] = None,
                 layout: str = 'bands', clip_to_depth: bool = True,
                 clip_to_navigable: bool = True, weight_cells: bool = True,
                 trim_ends_at: Optional[Navigable] = None,
                 extend: Optional[Dict[str, float]] = None) -> Section:
    """
    Return section ``index`` (0-based) of ``count`` of the ``area`` (a ring of (lat, lon)).

    ``heading_deg`` is the compass heading of the survey lines; ``None`` picks the long side of
    the area's smallest bounding box. ``layout`` ``bands`` (the default) cuts the area across the
    lines into ``count`` bands of equal area; ``grid`` cuts it into a checkerboard of ``count``
    cells of equal area (``grid_cell``; of equal surveyable water when ``depth_at`` or
    ``navigable_at`` is given and ``weight_cells`` is true) whose lines turn a quarter from
    cell to cell, the heading being that of the even cells. ``start`` is where the boat is
    (lat, lon): the lines are then run from the end of the band nearer the boat, the first
    line beginning at the end nearer the boat, alternating from there (``nearest_first``);
    ``None`` keeps the fixed order. ``depth_at(lat, lon)`` (metres, positive down, ``None``
    off the grid) clips every line to its longest run of water at least ``min_depth_m``
    deep with ``shore_margin_m`` of such water to spare along the line at both ends
    (``clip_to_water``), unless ``clip_to_depth`` is false; ``None`` trusts the polygon.
    ``navigable_at(lat, lon)`` (``demo_costmap.MapClearance.navigable_at``: the costmap map
    nav2 plans on, with a clearance from its obstacles) clips every line again to its longest
    run of navigable samples (``clip_to_map``), after the depth clip when both are given,
    unless ``clip_to_navigable`` is false; ``None`` skips it. With both clips off the lines are the
    polygon's chords less ``edge_margin`` (with ``edge_margin`` 0, edge to edge), and
    ``depth_at``/``navigable_at`` only weight the grid's cuts: avoiding the land the lines
    then cross is the navigator's business. ``trim_ends_at`` (a ``navigable_at`` of its own,
    usually with a smaller clearance: a turning room, not a coasting distance) cuts back the
    ends of every segment that lie on the map's obstacles and keeps the rest whole, mid-line
    obstacles included (``trim_ends_to_map``), after any clip; ``None`` skips it. ``extend``
    (``grid`` only) grows the cell past its cuts by so many metres per compass direction
    (``east``, ``west``, ``north``, ``south``), each on the cell side facing nearest that way
    (``grid_extension``), so neighbouring boats' surveys overlap; the cuts, and so the other
    cells, do not move, and the grown cell stays inside the area. ``None``, ``{}`` or zeros is
    the cell as cut. Raises ``SectionError`` for a bad request or an area that leaves this
    section no line.
    """
    if count > MAX_BOATS:
        raise SectionError('%d sections; the limit is %d' % (count, MAX_BOATS))
    if count < 1 or not 0 <= index < count:
        raise SectionError('section %d of %d does not exist' % (index, count))
    if not all(math.isfinite(v) for v in (spacing, edge_margin, min_length)):
        raise SectionError('spacing, margin and minimum length must be finite numbers')
    if heading_deg is not None and not math.isfinite(heading_deg):
        raise SectionError('the heading must be a finite number')
    if layout not in LAYOUTS:
        raise SectionError('layout %r is not one of %s' % (layout, ', '.join(LAYOUTS)))
    if start is not None:
        if not (len(start) == 2 and all(math.isfinite(v) for v in start)
                and -90 <= start[0] <= 90 and -180 <= start[1] <= 180):
            raise SectionError('the start (%r) is not a latitude and longitude' % (start,))
    if not spacing > 0.0 or edge_margin < 0.0 or min_length < 0.0:
        raise SectionError('spacing must be positive, the margin and the minimum length not '
                           'negative')
    if not all(math.isfinite(v) and v >= 0.0 for v in (min_depth_m, shore_margin_m)):
        raise SectionError('the minimum depth and the shore margin must be finite and not '
                           'negative')
    grow = grid_extension(extend, 0.0)  # checked now; mapped below, once the angle is known
    if any(grow) and layout != 'grid':
        raise SectionError('only the grid layout extends a section, not %r' % layout)
    ring = list(dict.fromkeys(tuple(p) for p in area))
    if len(ring) < 3:
        raise SectionError('an area needs at least three distinct vertices, got %d' % len(ring))
    for lat, lon in ring:
        if not (math.isfinite(lat) and math.isfinite(lon) and -90 <= lat <= 90
                and -180 <= lon <= 180):
            raise SectionError('vertex (%r, %r) is not a latitude and longitude' % (lat, lon))
    plane = LocalPlane(sum(p[0] for p in ring) / len(ring), sum(p[1] for p in ring) / len(ring))
    xy = [plane.to_xy(lat, lon) for lat, lon in ring]
    if polygon_area(xy) < 1.0:
        raise SectionError('the area is smaller than one square metre')
    if heading_deg is None:
        angle = line_heading(xy)
    else:
        # compass heading (clockwise from north) to the mathematical angle of the east axis
        angle = (math.pi / 2.0 - math.radians(heading_deg)) % math.pi
    rotated = [rotate(p, -angle) for p in xy]
    step = spacing / _SAMPLES_PER_SPACING
    if layout == 'bands':
        edges = band_edges(rotated, count, step)
        v_low, v_high = edges[index], edges[index + 1]
        band_area = sum(covered_length(rotated, v_low + (k + 0.5) * (v_high - v_low) / 50.0)
                        for k in range(50)) * (v_high - v_low) / 50.0
    else:
        def water(u, v):
            lat, lon = plane.to_latlon(*rotate((u, v), angle))
            if depth_at is not None:
                depth = depth_at(lat, lon)
                if depth is None or not depth >= min_depth_m:
                    return False
            return navigable_at is None or bool(navigable_at(lat, lon))
        usable = water if weight_cells and (depth_at is not None or navigable_at is not None) \
            else None
        cell, turns = grid_cell(rotated, index, count, step, usable,
                                grid_extension(extend, angle))
        band_area = polygon_area(cell)
        if turns:
            # the cell's lines run along the base frame's v: work in the frame turned with them
            angle -= math.pi / 2.0
            cell = [rotate(p, math.pi / 2.0) for p in cell]
        rotated = cell
        v_low, v_high = min(p[1] for p in cell), max(p[1] for p in cell)
    raw = band_lines(rotated, v_low, v_high, spacing, edge_margin, min_length)
    clips = (clip_to_depth and depth_at is not None,
             clip_to_navigable and navigable_at is not None)
    if raw and clips[0]:
        raw = clip_to_water(raw, lambda u, v: plane.to_latlon(*rotate((u, v), angle)),
                            depth_at, min_depth_m, shore_margin_m, min_length)
    if raw and clips[1]:
        raw = clip_to_map(raw, lambda u, v: plane.to_latlon(*rotate((u, v), angle)),
                          navigable_at, min_length)
    if raw and trim_ends_at is not None:
        raw = trim_ends_to_map(raw, lambda u, v: plane.to_latlon(*rotate((u, v), angle)),
                               trim_ends_at, min_length)
    if raw and start is not None:
        raw = nearest_first(raw, rotate(plane.to_xy(start[0], start[1]), -angle))
    if not raw:
        raise SectionError('section %d of %d has no line: the area is too small for a spacing '
                           'of %g m and a minimum line length of %g m%s'
                           % (index + 1, count, spacing, min_length,
                              ', or has no navigable water'
                              if any(clips) or trim_ends_at is not None else ''))
    lines = []
    for line in raw:
        out = []
        for v, u0, u1 in line:
            a = plane.to_latlon(*rotate((u0, v), angle))
            b = plane.to_latlon(*rotate((u1, v), angle))
            out.append((a, b))
        lines.append(out)
    return Section(index, count, lines, (v_low, v_high), math.degrees(angle % math.pi),
                   band_area)


class AreaBook:
    """
    The target areas heard so far, by id, each with the stamp of the message that carried it.

    A message older than the one held for its id is ignored, as the scorer does: the same area
    arrives again (a publisher restart, a second path) and a stale copy must never replace a
    newer one. ``first()`` is the area a boat surveys: the one with the smallest id.
    """

    def __init__(self):
        self.points: dict = {}
        self.stamps: dict = {}

    def update(self, area_id: str, points: Sequence[Point], stamp: Tuple[int, int]) -> bool:
        """Take an area; return whether the book changed (the ring or a first sight of the id)."""
        points = [tuple(p) for p in points]
        known = self.stamps.get(area_id)
        if known is not None and tuple(stamp) < known:
            return False
        changed = self.points.get(area_id) != points
        self.points[area_id] = points
        self.stamps[area_id] = tuple(stamp)
        return changed

    def first(self) -> Optional[Tuple[str, List[Point]]]:
        """Return ``(id, ring)`` of the area with the smallest id, or ``None`` when empty."""
        if not self.points:
            return None
        area_id = min(self.points)
        return area_id, self.points[area_id]

    def __bool__(self) -> bool:
        return bool(self.points)


def line_label(prefix: str, number: int) -> str:
    """Return the label of line ``number`` of the mission whose label is ``prefix``."""
    return '%s_l%03d' % (prefix, number)


def mission_plan(section: Section, prefix: str, speed_knots: float) -> list:
    """
    Return the CAMP mission plan for ``section``.

    A single ``SurveyPattern`` labelled ``prefix`` whose ``TrackLine`` children are labelled
    ``<prefix>_l000``, ``<prefix>_l001``, ... in running order. ``mission_manager`` makes the
    tasks ``<prefix>`` and ``<prefix>/<prefix>_l000`` and so on; ``prefix`` must therefore be
    unique per send, so that feedback of an earlier send is never taken for this one.
    """
    if not (math.isfinite(speed_knots) and speed_knots > 0.0):
        raise SectionError('speed must be a positive, finite number')

    def waypoint(name, point):
        return {'type': 'Waypoint', 'label': name, 'latitude': point[0], 'longitude': point[1]}

    children = []
    for number, (start, end) in enumerate(section.segments()):
        label = line_label(prefix, number)
        children.append({
            'type': 'TrackLine', 'label': label, 'speed': speed_knots, 'priority': 0,
            'children': [waypoint('start', start), waypoint('end', end)],
        })
    return [{'type': 'SurveyPattern', 'label': prefix, 'speed': speed_knots, 'priority': 0,
             'children': children}]


def mission_command(plan: list) -> str:
    """Return the String ``mission_manager`` receives for ``plan``."""
    return 'replace_task mission_plan ' + json.dumps(plan)


def task_ids(prefix: str, lines: int) -> Tuple[str, List[str]]:
    """Return ``(set task id, [line task ids])`` mission_manager derives from a plan."""
    return prefix, ['%s/%s' % (prefix, line_label(prefix, n)) for n in range(lines)]
