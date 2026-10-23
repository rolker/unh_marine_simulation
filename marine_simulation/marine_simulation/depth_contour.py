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
The demo's tide-following depth contour, without ROS: where is the water ``contour_depth_m`` deep.

CAMP draws one line (``scripts/demo_depth_contour.py`` publishes it): where the water is NOW
``contour_depth_m`` (1 m) deep, over the simulator's TRUTH bathymetry (``mbes_grid_file``, the
grid the sonars sample and ``asv_sim`` grounds the boats on), not the boats' survey. It moves
with the simulated tide.

The datum. The truth grid holds depth in metres below MLLW, positive down (land and drying
ground negative; ``mbes_sim.bathy_grid``, ``mbes_sim.demo_bathy``). ``asv_sim``'s tide is the
height of the water above MLLW (``Environment.getTide``: ``msl_above_mllw`` plus the harmonic
constituents), and the simulator decides a grounding on their SUM: ``TerrainSource._depth`` in
``asv_sim/collision.py`` returns ``grid depth + tide`` as the water depth at a hull point, and
a boat touches bottom where that is less than its draft (``BathyGrid.getWaterDepth`` is the
same sum). The tide it uses is ``getTide`` at the step's time, the value ``asv_sim`` publishes
on ``/asv_sim/environment/tide_level`` (``std_msgs/Float64``, metres above MLLW, every
navigation update). So the water is ``contour_depth_m`` deep where the grid depth is
:func:`datum_depth` = ``contour_depth_m - tide``: a rising tide lowers that grid depth, and the
line moves toward the shore, over shallower ground. (The boats' ``chart_datum`` node only
publishes TF frames for the datum; it plays no part in a grounding.)

The grid is read once (:func:`load_grid`), cropped to a square around the demo's
``demo_survey`` origin (the target area's centre, ``demo_cube``) and resampled onto the
transverse Mercator plane centred there, which is that frame's east-north-up tangent plane to
millimetres over the demo's 2 km (``demo_costmap`` says why). The contour is then contourpy's
(the marching squares matplotlib uses, ``python3-contourpy``, which ``python3-matplotlib``
brings), each piece simplified (Douglas-Peucker, ``simplify_m``) and the pieces shorter than
``min_length_m`` dropped, in metres east and north of the origin: the points of a marker in
``demo_survey``. :class:`RecomputePolicy` says when to draw it again.

GDAL is imported only to read the grid; no ROS, so it is unit tested directly.
"""

from dataclasses import dataclass, fields, replace
import math
import time
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

# The node: one for the demo, outside every boat's namespace (like demo_auto_reset).
NODE_NAMESPACE = '/demo'
NODE_NAME = 'demo_depth_contour'
# What it publishes: a latched visualization_msgs/MarkerArray. CAMP makes a layer of every
# marker topic it discovers, named by the topic (demo_support seeds it visible).
TOPIC = NODE_NAMESPACE + '/depth_contour'
# The one marker: always this namespace and id, so a new line replaces the last one.
MARKER_NS = 'depth_contour'
MARKER_ID = 0
# The frame its points are in: demo_cube.SURVEY_FRAME (a test compares them), the static,
# level east-north-up frame at the target's centre. CAMP places a marker by transforming its
# pose to earth and draws the points as east/north metres around it, so the frame must be ENU.
FRAME = 'demo_survey'
# What it reads: asv_sim's tide, metres above MLLW (asv_sim_node.py, ``~/environment/tide_level``
# of the node the boats launch names asv_sim, at /).
TIDE_TOPIC = '/asv_sim/environment/tide_level'


@dataclass(frozen=True)
class Params:
    """The contour's live parameters (the demo values: ``config/demo_params.yaml``)."""

    enabled: bool = True
    contour_depth_m: float = 1.0        # m of water the line marks (at the current tide)
    min_tide_change_m: float = 0.05     # m the tide must move before the line is drawn again
    min_period_s: float = 1.0           # s at least between two computations
    max_period_s: float = 30.0          # s at most between two publications
    simplify_m: float = 2.0             # m Douglas-Peucker tolerance (0: every contour point)
    min_length_m: float = 20.0          # m a piece must be long to be drawn (0: every piece)
    line_width: float = 3.0             # m (marker scale.x; CAMP also draws a 2 px line)
    color: Tuple[float, ...] = (1.0, 0.3, 0.0, 1.0)     # r, g, b, a in [0, 1]: orange-red

    def validate(self) -> None:
        """Raise ``ValueError`` for a value the contour cannot work with."""
        if not isinstance(self.enabled, bool):
            raise ValueError('enabled must be true or false, got %r' % (self.enabled,))
        for name in ('contour_depth_m', 'min_tide_change_m', 'min_period_s', 'max_period_s',
                     'simplify_m', 'min_length_m', 'line_width'):
            value = getattr(self, name)
            if isinstance(value, bool) or not isinstance(value, (int, float)) \
                    or not math.isfinite(value):
                raise ValueError('%s must be a finite number, got %r' % (name, value))
        for name in ('min_tide_change_m', 'min_period_s', 'simplify_m', 'min_length_m'):
            if getattr(self, name) < 0.0:
                raise ValueError('%s must not be negative, got %r' % (name, getattr(self, name)))
        for name in ('max_period_s', 'line_width'):
            if not getattr(self, name) > 0.0:
                raise ValueError('%s must be greater than zero, got %r'
                                 % (name, getattr(self, name)))
        if self.max_period_s < self.min_period_s:
            raise ValueError('max_period_s (%r) must not be less than min_period_s (%r)'
                             % (self.max_period_s, self.min_period_s))
        color = self.color
        if not isinstance(color, (tuple, list)) or len(color) != 4 or any(
                isinstance(c, bool) or not isinstance(c, (int, float))
                or not (0.0 <= c <= 1.0) for c in color):
            raise ValueError('color must be four numbers r, g, b, a in [0, 1], got %r'
                             % (color,))


PARAM_NAMES = tuple(f.name for f in fields(Params))


def params_from(values: Dict[str, object], base: Params = Params()) -> Params:
    """Return ``base`` with ``values`` (name: value) applied and validated; ints become floats."""
    unknown = set(values) - set(PARAM_NAMES)
    if unknown:
        raise ValueError('unknown parameter(s): %s' % ', '.join(sorted(unknown)))
    clean = {}
    for name, value in values.items():
        if name == 'color':
            try:
                value = tuple(float(c) if not isinstance(c, bool) else c for c in value)
            except TypeError:
                pass                # validate() names it
        elif name != 'enabled' and isinstance(value, int) and not isinstance(value, bool):
            value = float(value)
        clean[name] = value
    params = replace(base, **clean)
    params.validate()
    return params


def datum_depth(contour_depth_m: float, tide_m: float) -> float:
    """
    Return the grid depth (m below MLLW, positive down) where the water is ``contour_depth_m``.

    ``asv_sim``'s water depth is grid depth + tide (``collision.py`` ``TerrainSource._depth``).
    """
    return contour_depth_m - tide_m


# -- the grid ----------------------------------------------------------------------------------

class DepthGrid:
    """Depths on a regular east/north grid around an origin; contoured on demand."""

    def __init__(self, depth: np.ndarray, x0: float, y0: float, resolution_m: float):
        """
        Hold a grid.

        :param depth: m below MLLW, positive down, NaN without data; ``depth[row, col]`` is the
            cell centre at east ``x0 + col * resolution_m``, north ``y0 + row * resolution_m``
            (rows SOUTH to north).
        """
        depth = np.asarray(depth, dtype=np.float64)
        if depth.ndim != 2 or depth.shape[0] < 2 or depth.shape[1] < 2:
            raise ValueError('a depth grid needs at least 2 x 2 cells, got shape %r'
                             % (depth.shape,))
        if not (math.isfinite(resolution_m) and resolution_m > 0.0):
            raise ValueError('the resolution must be a positive number of metres, got %r'
                             % (resolution_m,))
        self.depth = depth
        self.x0, self.y0, self.resolution_m = float(x0), float(y0), float(resolution_m)
        self.x = self.x0 + np.arange(depth.shape[1]) * self.resolution_m
        self.y = self.y0 + np.arange(depth.shape[0]) * self.resolution_m
        self._generator = None

    @property
    def valid_fraction(self) -> float:
        return float(np.isfinite(self.depth).mean())

    def _contours(self):
        if self._generator is None:
            import contourpy
            self._generator = contourpy.contour_generator(
                x=self.x, y=self.y, z=np.ma.masked_invalid(self.depth), line_type='Separate',
                name='serial')
        return self._generator

    def contour(self, level: float) -> List[np.ndarray]:
        """Return the raw contour pieces at a grid depth, ``(n, 2)`` east/north arrays."""
        return [np.asarray(line, dtype=np.float64) for line in self._contours().lines(level)
                if len(line) >= 2]


def load_grid(grid_file: str, origin_lat: float, origin_lon: float, half_extent_m: float,
              resolution_m: float) -> DepthGrid:
    """
    Read a GeoTIFF of positive-down depth into a :class:`DepthGrid` around a lat/lon.

    The square ``half_extent_m`` on every side of the origin, resampled (bilinear, nodata kept
    out) onto the transverse Mercator plane centred on it: metres east and north of the origin,
    which is ``demo_survey`` when the origin is the target's centre. Raises ``ValueError``.
    """
    if not (math.isfinite(half_extent_m) and half_extent_m > 0.0):
        raise ValueError('the crop half extent must be a positive number of metres, got %r'
                         % (half_extent_m,))
    if not (math.isfinite(resolution_m) and resolution_m > 0.0):
        raise ValueError('the resolution must be a positive number of metres, got %r'
                         % (resolution_m,))
    from osgeo import gdal
    gdal.UseExceptions()
    try:
        source = gdal.Open(grid_file)
    except RuntimeError as error:
        raise ValueError('cannot open the bathymetry grid %s: %s' % (grid_file, error)) from None
    projection = ('+proj=tmerc +lat_0=%.10f +lon_0=%.10f +k=1 +x_0=0 +y_0=0 +ellps=WGS84 '
                  '+units=m +no_defs' % (origin_lat, origin_lon))
    # whole cells, centred on the origin: the outer edges at -/+ (n * resolution) / 2
    n = int(math.ceil(2.0 * half_extent_m / resolution_m))
    edge = n * resolution_m / 2.0
    options = gdal.WarpOptions(
        format='MEM', dstSRS=projection, outputBounds=(-edge, -edge, edge, edge),
        width=n, height=n, resampleAlg='bilinear', dstNodata=float('nan'),
        outputType=gdal.GDT_Float32)
    warped = gdal.Warp('', source, options=options)
    band = warped.GetRasterBand(1)
    depth = band.ReadAsArray().astype(np.float64)
    nodata = band.GetNoDataValue()
    if nodata is not None and math.isfinite(nodata):
        depth[depth == nodata] = np.nan
    # GDAL's rows run north to south; DepthGrid's south to north
    depth = depth[::-1, :]
    half_cell = resolution_m / 2.0
    grid = DepthGrid(depth, -edge + half_cell, -edge + half_cell, resolution_m)
    if grid.valid_fraction == 0.0:
        raise ValueError('the bathymetry grid %s has no data within %g m of %.6f, %.6f'
                         % (grid_file, half_extent_m, origin_lat, origin_lon))
    return grid


# -- the line ----------------------------------------------------------------------------------

def simplify(line: np.ndarray, tolerance_m: float) -> np.ndarray:
    """
    Return ``line`` simplified by Douglas-Peucker: no point moves more than ``tolerance_m``.

    The ends are kept (a closed ring keeps its closing point); 0 returns the line as it is.
    """
    line = np.asarray(line, dtype=np.float64)
    if tolerance_m <= 0.0 or len(line) < 3:
        return line
    keep = np.zeros(len(line), dtype=bool)
    keep[0] = keep[-1] = True
    stack = [(0, len(line) - 1)]
    while stack:
        first, last = stack.pop()
        if last - first < 2:
            continue
        a, b = line[first], line[last]
        inner = line[first + 1:last]
        ab = b - a
        length = math.hypot(ab[0], ab[1])
        if length == 0.0:           # a closed ring's ends: the distance to the point
            distance = np.hypot(inner[:, 0] - a[0], inner[:, 1] - a[1])
        else:
            distance = np.abs(ab[0] * (inner[:, 1] - a[1]) - ab[1] * (inner[:, 0] - a[0])) \
                / length
        i = int(np.argmax(distance))
        if distance[i] > tolerance_m:
            split = first + 1 + i
            keep[split] = True
            stack.append((first, split))
            stack.append((split, last))
    return line[keep]


def length_m(line: np.ndarray) -> float:
    """Return the length of a polyline in metres."""
    line = np.asarray(line, dtype=np.float64)
    if len(line) < 2:
        return 0.0
    return float(np.hypot(*np.diff(line, axis=0).T).sum())


@dataclass(frozen=True)
class Contour:
    """One computed line: what it is of, its pieces and what it cost."""

    tide_m: float
    contour_depth_m: float
    level_m: float                   # the grid depth contoured (datum_depth)
    lines: Tuple[np.ndarray, ...]    # pieces, (n, 2) east/north metres in FRAME
    raw_points: int                  # contour points before simplifying and dropping
    seconds: float                   # compute time

    @property
    def points(self) -> int:
        return sum(len(line) for line in self.lines)

    @property
    def segments(self) -> int:
        return sum(len(line) - 1 for line in self.lines)


def compute(grid: DepthGrid, tide_m: float, params: Params, clock=time.perf_counter) -> Contour:
    """Return the line where the water is ``params.contour_depth_m`` deep at ``tide_m``."""
    start = clock()
    level = datum_depth(params.contour_depth_m, tide_m)
    raw = grid.contour(level)
    lines = []
    for piece in raw:
        if params.min_length_m > 0.0 and length_m(piece) < params.min_length_m:
            continue
        piece = simplify(piece, params.simplify_m)
        if len(piece) >= 2:
            lines.append(piece)
    return Contour(tide_m=float(tide_m), contour_depth_m=params.contour_depth_m, level_m=level,
                   lines=tuple(lines), raw_points=sum(len(p) for p in raw),
                   seconds=clock() - start)


def line_list(lines: Sequence[np.ndarray]) -> np.ndarray:
    """
    Return the pieces as LINE_LIST point pairs, ``(2 * segments, 2)``.

    Every segment of every piece is its own pair, so the pieces stay apart in one marker
    (a LINE_STRIP would join the end of one piece to the start of the next).
    """
    pairs = [np.stack([line[:-1], line[1:]], axis=1).reshape(-1, 2) for line in lines
             if len(line) >= 2]
    if not pairs:
        return np.zeros((0, 2))
    return np.concatenate(pairs)


# -- when to draw it again ---------------------------------------------------------------------

REASON_FIRST = 'first'
REASON_PARAMETERS = 'parameters'
REASON_TIDE = 'tide'
REASON_PERIOD = 'period'


class RecomputePolicy:
    """
    Decide when the line is computed again (the node asks on every tick).

    Nothing before the first tide. Then: at once for the first tide and after a change of
    parameters (:meth:`invalidate`); when the tide has moved ``min_tide_change_m`` from the
    tide of the line shown, but not sooner than ``min_period_s`` after the last computation
    (a tide that jumps, a whole-demo reset or a changed tide setting, is therefore drawn
    within ``min_period_s`` plus a tick); and every ``max_period_s`` whatever the tide, so a
    late subscriber that missed the latched message (CAMP subscribes volatile) gets one.
    """

    def __init__(self, params: Params = Params()):
        self.params = params
        self.last_tide: Optional[float] = None
        self.last_time: Optional[float] = None
        self._dirty = False

    def invalidate(self) -> None:
        self._dirty = True

    def due(self, now: float, tide: Optional[float]) -> Optional[str]:
        """Return why the line is due now (a ``REASON_*``), or None."""
        p = self.params
        if not p.enabled or tide is None or not math.isfinite(tide):
            return None
        if self.last_time is None:
            return REASON_FIRST
        if self._dirty:
            return REASON_PARAMETERS
        since = now - self.last_time
        if since < p.min_period_s:
            return None
        if abs(tide - self.last_tide) >= p.min_tide_change_m:
            return REASON_TIDE
        if since >= p.max_period_s:
            return REASON_PERIOD
        return None

    def done(self, now: float, tide: float) -> None:
        """Record that the line of ``tide`` was computed and published at ``now``."""
        self.last_tide, self.last_time, self._dirty = float(tide), now, False
