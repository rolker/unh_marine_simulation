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
The occupancy map that tells the demo boats' nav2 costmaps where the land is.

Ben's costmaps learn the shallows from the ENC through ``s57_layer``; the demo has no ENC
tree and used to run both costmaps empty, so nav2 planned every transit in a straight line,
beach or not (seen live 2026-10-21: boats into the shore at 13 to 22 m/s on the way to their
first survey line). This module turns the ground-truth bathymetry the demo's sonars sample
(``mbes_grid_file``, a GeoTIFF of MLLW depth, positive down, land negative) into a nav2
``map_server`` map with THREE levels: every cell shallower than ``min_depth_m`` (or with
no data) is occupied, the band ``margin_m`` wide around that is CAUTION, the rest free.
With ``enc_dir`` the charted objects the simulator collides with (piers, pontoons, piles,
beacons, rocks and wrecks of the installed ENC cells, through ``asv_sim.charts``, less the
buoys of ``ENC_FOOTPRINTS``) are occupied too, with the band around them: the planner used
to route through the pontoons by the Coast Guard station, and a boat backing off its line
was held by them (run 10 of 2026-10-21).
``nav2_costmap_2d::StaticLayer`` folds it into both costmaps (``demo_nav``), so NavFn
routes through water. The band used to be occupied too; occupied is LETHAL to NavFn,
which refuses to plan FROM a lethal cell, and a boat that overran a line end at 20 m/s
or backed into the band during a recovery was stuck there for good (run 6 of 2026-10-21:
'Failed to create plan with tolerance of: 1.5', dozens per boat). The band is now a cost
the planner pays but can leave: the map's yaml says ``mode: scale`` and the static layer
``trinary_costmap: false`` (see ``CAUTION`` below for the arithmetic). The survey
planner counts the band as no surveyable water (``MapClearance`` treats it as blocked), for
the grid's cuts and for its map clip (off in the demo: its lines run edge to edge).

The map is expressed in the boats' shared ``<boat>/map`` frame: the demo anchors every
boat's ``mru_transform`` map origin at one point (the target area's centre, the same point
the fused CUBE's ``demo_survey`` frame uses), so one file serves all four. The GeoTIFF is
resampled from its UTM grid onto a transverse Mercator projection centred on that origin
(``k = 1``, ``x_0 = y_0 = 0``): east/north metres from the origin, which is what
``mru_transform``'s local east-north-up tangent plane is to well under a metre over the
2 km of the target (the two differ by the plane's curvature, about ``d^2 / 2R``, 0.3 m of
height and millimetres of position at 2 km). The depth of an output cell is the MINIMUM
of the source cells it covers (``GRA_Min``), so a 2.5 m cell is "shallow" when any 2 m
source cell under it is.

The depth is MLLW depth with no tide: the demo's tide runs from -0.35 m to +3.2 m above
MLLW, so the threshold is exact at low water and conservative by up to 3.6 m at high
water. ``DEFAULT_MIN_DEPTH_M`` (1.0 m) is derived from the hull and the tide below: the
simulator grounds a boat where the truth grid's depth plus the tide is less than its draft,
so water 1.0 m deep at MLLW keeps a quarter of a metre under the keel at the lowest tide.
It was 2.0 m until 2026-10-22 (its note: the grid's noise and a boat's trim). But the map
and the simulator's terrain are the same truth grid (and the map takes the minimum of the
cells under each of its own), so there is no noise between them, and the simulator's
grounding test has no trim. And 2 m made obstacles of the 0 to 2 m water, navigable at
every tide, in which the demo's full-chord survey lines spend 17 % of their length: the
corridor of the avoidance controller is pinned to a line's ends, so a line end inside an
obstacle cannot be avoided, and a line start inside one fails NavFn's transit.

Plain Python (GDAL and numpy, both already dependencies through ``mbes_sim``); no ROS, so
it is unit tested directly.
"""

import hashlib
import math
import os
from typing import Optional, Sequence, Tuple

import numpy as np

# The demo hull's draft (asv_sim/config/demo.yaml ``models.demo.draft``): asv_sim grounds a
# boat where grid depth + tide - draft < 0 at any of five hull points (asv_sim collision.py,
# TerrainSource). No heave or trim enters that test.
DEMO_DRAFT_M = 0.4
# The lowest the demo's tide goes, metres above MLLW: asv_sim's harmonic tide is
# msl_above_mllw + sum(amplitude * cos(...)) (environment.py getTide), with Fort Point's
# 1.43 m and M2, N2, S2 of 1.295, 0.289 and 0.197 m (asv_sim/config/environment.yaml, the
# node's defaults; demo.yaml and the launch change only the speed), so its floor is
# 1.43 - 1.781 = -0.351 m. The tests read both values back from asv_sim.
LOWEST_TIDE_M = -0.351
# Water shallower than this at MLLW is an obstacle: the draft, the depth the lowest tide
# takes away, and a quarter of a metre to spare (UNDER_KEEL_AT_LOWEST_TIDE_M), rounded to
# the decimetre. Shallower than 2.0 m until 2026-10-22 (see the module's docstring).
DEFAULT_MIN_DEPTH_M = 1.0
UNDER_KEEL_AT_LOWEST_TIDE_M = DEFAULT_MIN_DEPTH_M + LOWEST_TIDE_M - DEMO_DRAFT_M   # 0.249
# Half the 35 m hull plus a little turn room; nav2's inflation layer (Ben's, 150 m at a
# gentle slope) adds the "keep away from the shore" cost on top of this hard margin. It is
# horizontal room for the hull's ends (asv_sim tests the bow and stern, 17.5 m from the
# centre, against the depth too), so it does not depend on the depth threshold: at 1.0 m
# the band lies over the 1 to 2 m water around the shallows, all navigable.
DEFAULT_MARGIN_M = 30.0
# The global costmap's resolution (demo_nav.GLOBAL_COSTMAP_RESOLUTION_M): the static layer
# resamples the map to each costmap's own resolution, so the map need not be finer.
DEFAULT_RESOLUTION_M = 2.5

# The charted classes the demo leaves out, as ``asv_sim.charts`` CLASS=metres overrides (0
# drops a class): the buoys. A real boat's costmap does not carry them either, since buoys
# drag and get moved, and its perception finds the actual buoy; CAMP does not draw them, so
# a visitor's boat stopped dead on something nobody could see (bluefin on a BOYLAT,
# 2026-10-22). The fixed beacons stay. The simulator's ``collision.enc_footprints`` and this
# map get the same list, so the planner and the boats agree on what is solid.
ENC_FOOTPRINTS = ('BOYCAR=0', 'BOYINB=0', 'BOYISD=0', 'BOYLAT=0', 'BOYSAW=0', 'BOYSPP=0')

# The demo truth grid: the one `ros2 run mbes_sim build_demo_bathy` builds (see the README),
# with its land raised 20 m above MLLW by `raise_demo_land`. The chart grid that fills it
# maps all land as one plateau 2 m above MLLW, which the tide (up to +3.2 m) floods: boats
# drove over the shore (2026-10-23). The launches use it when it exists, else the grid as
# built (DEMO_GRID_UNRAISED, with a warning: land floods at high water), else the packaged
# chart grid.
DEMO_GRID = '~/data/sim/mbes_truth/portsmouth_demo_utm19n_land20.tif'
DEMO_GRID_UNRAISED = '~/data/sim/mbes_truth/portsmouth_demo_utm19n.tif'
DEMO_GRID_ENV = 'MBES_DEMO_GRID'
BUILD_COMMAND = ('ros2 run mbes_sim build_demo_bathy --bbox -70.7405 43.0537 -70.6695 43.0937 '
                 '--land-elevation 20 --out ' + DEMO_GRID)

# What a source cell with no data is turned into before the warp (shallower than any
# threshold, so the minimum resample carries it), and what the warp writes outside the
# source's extent; both end up occupied.
NO_DATA_DEPTH = -10000.0
OUTSIDE = -99999.0

# The nav2 map_server thresholds the yaml carries (map_saver's defaults).
OCCUPIED_THRESH = 0.65
FREE_THRESH = 0.25

# PGM values (negate 0: occupancy = (255 - value) / 255). nav2's map_server in ``scale``
# mode (map_io.cpp) turns a pixel into an OccupancyGrid value: 100 above occupied_thresh,
# 0 below free_thresh, else rint((occupancy - free_thresh) / (occupied_thresh -
# free_thresh) * 100). The static layer with ``trinary_costmap: false`` then makes the
# cost value / lethal_threshold (100) * LETHAL_OBSTACLE (254), lethal at 100
# (StaticLayer::interpretValue). CAUTION is chosen for a cost near 150 of 254: high enough
# that NavFn goes around the band when it can, low enough that a boat inside it can plan
# its way out. The functions below are that arithmetic, pinned by the tests.
OCCUPIED = 0        # black: occupancy 1.0, grid value 100, cost 254 (lethal)
CAUTION = 131       # grey: occupancy 0.486, grid value 59, cost 149 (passable, dear)
FREE = 254          # white: occupancy 0.004, under free_thresh, grid value 0, cost 0
LETHAL_THRESHOLD = 100
LETHAL_OBSTACLE = 254


def grid_value(pixel: int) -> int:
    """Return the OccupancyGrid value nav2's map_server gives a PGM pixel in scale mode."""
    occupancy = (255 - pixel) / 255.0
    if occupancy > OCCUPIED_THRESH:
        return 100
    if occupancy < FREE_THRESH:
        return 0
    return int(round((occupancy - FREE_THRESH) / (OCCUPIED_THRESH - FREE_THRESH) * 100.0))


def static_layer_cost(value: int) -> int:
    """Return the costmap cost of a grid value under ``trinary_costmap: false``."""
    if value >= LETHAL_THRESHOLD:
        return LETHAL_OBSTACLE
    return int(value / LETHAL_THRESHOLD * LETHAL_OBSTACLE)


def chart_grid_path() -> str:
    """Return the packaged 5 m chart grid, the fallback when the demo truth grid is absent."""
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory('mbes_sim'), 'data', 'US5NH02M.tiff')


def resolve_grid(requested: str, env, demo_grid: str = DEMO_GRID,
                 chart_grid: str = None, unraised_grid: str = DEMO_GRID_UNRAISED
                 ) -> Tuple[str, str]:
    """
    Choose the ground-truth grid and say why; one rule for every launch of the demo.

    An explicit argument wins and must be a file. Otherwise ``$MBES_DEMO_GRID``, then the
    demo grid when it exists, then the grid as built before its land was raised (a host
    that has not run ``raise_demo_land`` still runs, with a warning), then the packaged
    chart grid. Returns ``(path, message)``.
    The boats launch (the sonars, the collision terrain, the costmap map) and the map
    server launch (the same costmap map, served) must agree on the file, or the map the
    planners read is not the one the survey planner weighed its cuts (or clipped its lines) by.
    """
    if requested:
        path = os.path.expanduser(requested)
        if not os.path.isfile(path):
            raise ValueError('mbes_grid_file %r is not a file' % requested)
        return path, 'mbes_grid_file: %s (argument)' % path
    from_env = env.get(DEMO_GRID_ENV, '')
    if from_env:
        path = os.path.expanduser(from_env)
        if not os.path.isfile(path):
            raise ValueError('$%s=%r is not a file' % (DEMO_GRID_ENV, from_env))
        return path, 'mbes_grid_file: %s (from $%s)' % (path, DEMO_GRID_ENV)
    demo = os.path.expanduser(demo_grid)
    if os.path.isfile(demo):
        return demo, 'mbes_grid_file: %s (demo truth grid)' % demo
    unraised = os.path.expanduser(unraised_grid) if unraised_grid else ''
    if unraised and os.path.isfile(unraised):
        return unraised, (
            'WARNING: mbes_grid_file: demo truth grid not found at %s; using the grid as built, '
            '%s, whose land is 2 m above MLLW and floods at high water (boats can drive over '
            'it). Raise its land with: ros2 run mbes_sim raise_demo_land --land-elevation 20 '
            '--in %s --out %s' % (demo, unraised, unraised, demo))
    if chart_grid is None:
        chart_grid = chart_grid_path()
    return chart_grid, (
        'WARNING: mbes_grid_file: demo truth grid not found at %s; falling back to the 5 m '
        'chart grid '
        '%s. Build the demo grid with: %s' % (demo, chart_grid, BUILD_COMMAND))


def local_projection(lat_deg: float, lon_deg: float) -> str:
    """Return the PROJ string of the east/north metre grid centred on a lat/lon."""
    return ('+proj=tmerc +lat_0=%.10f +lon_0=%.10f +k=1 +x_0=0 +y_0=0 +ellps=WGS84 '
            '+units=m +no_defs' % (lat_deg, lon_deg))


def check_parameters(min_depth_m: float, margin_m: float, resolution_m: float) -> None:
    """Refuse a depth, margin or resolution the map cannot be built with."""
    if not (math.isfinite(min_depth_m)):
        raise ValueError('costmap_min_depth must be a finite number of metres, got %r'
                         % (min_depth_m,))
    if not (math.isfinite(margin_m) and margin_m >= 0.0):
        raise ValueError('costmap_margin must be a finite number of metres >= 0, got %r'
                         % (margin_m,))
    if not (math.isfinite(resolution_m) and resolution_m > 0.0):
        raise ValueError('the map resolution must be a positive number of metres, got %r'
                         % (resolution_m,))


def occupancy(depth: np.ndarray, valid: np.ndarray, min_depth_m: float) -> np.ndarray:
    """
    Return the occupied mask: shallower than ``min_depth_m``, or no data.

    A cell with no data is occupied: the grid covers the harbour, so what it does not
    cover is not water the boats may use.
    """
    return (~valid) | (depth < min_depth_m)


def dilate(mask: np.ndarray, radius_cells: int) -> np.ndarray:
    """
    Return ``mask`` grown by a disc of ``radius_cells`` (Euclidean), with numpy only.

    Every offset inside the disc is applied as one shifted OR; a 12 cell radius is 441
    offsets over the array, a few seconds for the demo's four million cells, once.
    """
    if radius_cells <= 0:
        return mask.copy()
    out = mask.copy()
    rows, cols = mask.shape
    r2 = radius_cells * radius_cells
    for dy in range(-radius_cells, radius_cells + 1):
        for dx in range(-radius_cells, radius_cells + 1):
            if dx == 0 and dy == 0 or dx * dx + dy * dy > r2:
                continue
            if abs(dy) >= rows or abs(dx) >= cols:
                continue        # an offset past the array's edge reaches no cell at all
            # out[y, x] |= mask[y - dy, x - dx] for every cell where that source exists
            ys = slice(max(0, dy), rows + min(0, dy))
            xs = slice(max(0, dx), cols + min(0, dx))
            src_ys = slice(max(0, -dy), rows + min(0, -dy))
            src_xs = slice(max(0, -dx), cols + min(0, -dx))
            out[ys, xs] |= mask[src_ys, src_xs]
    return out


def pgm_bytes(occupied: np.ndarray, caution: Optional[np.ndarray] = None) -> bytes:
    """
    Return a binary PGM (P5) of the map: row 0 is the northern edge, as nav2 reads it.

    ``caution`` cells (the margin band) are grey; an occupied cell stays occupied.
    """
    rows, cols = occupied.shape
    pixels = np.where(occupied, OCCUPIED, FREE).astype(np.uint8)
    if caution is not None:
        pixels = np.where(caution & ~occupied, CAUTION, pixels).astype(np.uint8)
    return b'P5\n%d %d\n255\n' % (cols, rows) + pixels.tobytes()


def map_yaml_text(image: str, resolution_m: float, origin_xy: Tuple[float, float],
                  inputs: str) -> str:
    """Return the nav2 map_server yaml; ``inputs`` names what the map was built from."""
    return (
        '# Demo costmap map: land, water shallower than the threshold and charted objects are\n'
        '# occupied,\n'
        '# the hull margin around them is grey (caution: scale mode, a cost not a wall).\n'
        '# %s\n'
        'image: %s\n'
        'mode: scale\n'
        'resolution: %r\n'
        'origin: [%r, %r, 0.0]\n'
        'negate: 0\n'
        'occupied_thresh: %r\n'
        'free_thresh: %r\n'
        % (inputs, image, float(resolution_m), float(origin_xy[0]), float(origin_xy[1]),
           OCCUPIED_THRESH, FREE_THRESH))


def _enc_identity(enc_dir: str, footprints: Sequence[str]) -> str:
    """Return what identifies the charted objects: each cell's path, size, mtime; overrides."""
    from asv_sim import charts
    cells = []
    for cell in charts.find_cells(enc_dir):
        st = os.stat(cell)
        cells.append('%s|%d|%d' % (os.path.abspath(cell), st.st_size, st.st_mtime_ns))
    return ';'.join(cells) + '; footprints ' + ','.join(sorted(footprints))


def charted_cells(primitives, project, projection: str, transform, shape: Tuple[int, int],
                  resolution_m: float, min_depth_m: float) -> np.ndarray:
    """
    Return the cells of the map covered by charted objects (piers, pontoons, piles, buoys, ...).

    ``primitives`` and ``project`` are what ``asv_sim.charts.load`` returns: segments and
    points with a half-width or radius, in the charts' own metre frame. Each end is taken back
    to lon/lat with the projection's inverse and forward into the map's frame (``projection``,
    the map's PROJ string), then the segment is drawn as a capsule (a disc for a point) over
    the cells whose centres are within the half-width. A half-width under half a cell's
    diagonal is widened to that, so a thin object still marks an unbroken run of cells; at
    2.5 m cells a 1 m pier becomes a line of cells, and the margin band is grown around it like
    around the land. A sounded object (a wreck, a rock with a charted depth) deeper than
    ``min_depth_m`` is left out: the planner may pass over it as the boats may.
    """
    from osgeo import osr
    mask = np.zeros(shape, dtype=bool)
    if not primitives:
        return mask
    wgs = osr.SpatialReference()
    wgs.ImportFromEPSG(4326)
    wgs.SetAxisMappingStrategy(osr.OAMS_TRADITIONAL_GIS_ORDER)      # (lon, lat)
    local = osr.SpatialReference()
    local.ImportFromProj4(projection)
    to_map = osr.CoordinateTransformation(wgs, local)
    x0, dx, _, y_top, _, dy = transform
    rows, cols = shape
    least = 0.5 * resolution_m * math.sqrt(2.0)

    def cell_xy(x: float, y: float) -> Tuple[float, float]:
        lon, lat = project.inverse_degrees(x, y)
        mx, my = to_map.TransformPoint(lon, lat)[:2]
        return (mx - x0) / dx, (y_top - my) / -dy     # continuous (col, row)

    for p in primitives:
        if p.depth is not None and math.isfinite(p.depth) and p.depth >= min_depth_m:
            continue
        c0, r0 = cell_xy(p.x0, p.y0)
        c1, r1 = cell_xy(p.x1, p.y1)
        radius = max(float(p.radius), least) / resolution_m
        lo_c = max(0, int(math.floor(min(c0, c1) - radius - 1.0)))
        hi_c = min(cols - 1, int(math.ceil(max(c0, c1) + radius + 1.0)))
        lo_r = max(0, int(math.floor(min(r0, r1) - radius - 1.0)))
        hi_r = min(rows - 1, int(math.ceil(max(r0, r1) + radius + 1.0)))
        if lo_c > hi_c or lo_r > hi_r:
            continue                                   # entirely off the map
        cc, rr = np.meshgrid(np.arange(lo_c, hi_c + 1) + 0.5, np.arange(lo_r, hi_r + 1) + 0.5)
        vx, vy = c1 - c0, r1 - r0
        length2 = vx * vx + vy * vy
        if length2 > 0.0:
            t = np.clip(((cc - c0) * vx + (rr - r0) * vy) / length2, 0.0, 1.0)
        else:
            t = 0.0
        dist2 = (cc - (c0 + t * vx)) ** 2 + (rr - (r0 + t * vy)) ** 2
        mask[lo_r:hi_r + 1, lo_c:hi_c + 1] |= dist2 <= radius * radius
    return mask


def _grid_identity(grid_file: str) -> str:
    """Return what identifies the grid's content without reading it: path, size, mtime."""
    st = os.stat(grid_file)
    return '%s|%d|%d' % (os.path.abspath(grid_file), st.st_size, st.st_mtime_ns)


def _resample(grid_file: str, projection: str, resolution_m: float):
    """
    Warp the GeoTIFF onto the local east/north grid; return ``(depth, valid, geotransform)``.

    ``depth`` is float32 rows north to south; ``valid`` marks cells with data.
    """
    from osgeo import gdal
    gdal.UseExceptions()
    source = gdal.Open(grid_file)
    if source is None:
        raise ValueError('cannot open the bathymetry grid %s' % grid_file)
    # A source cell with no data must come out occupied, and the minimum of a warp skips
    # nodata source cells (an output cell over one takes its valid neighbours' depth). So
    # the nodata cells are given a "depth" shallower than any threshold before the warp,
    # in a copy in memory, and the minimum carries them into every output cell they touch.
    band = source.GetRasterBand(1)
    nodata = band.GetNoDataValue()
    values = band.ReadAsArray().astype(np.float32)
    missing = ~np.isfinite(values)
    if nodata is not None:
        missing |= values == np.float32(nodata)
    values[missing] = NO_DATA_DEPTH
    marked = gdal.GetDriverByName('MEM').Create('', source.RasterXSize, source.RasterYSize, 1,
                                                gdal.GDT_Float32)
    marked.SetGeoTransform(source.GetGeoTransform())
    marked.SetProjection(source.GetProjection())
    marked.GetRasterBand(1).WriteArray(values)
    options = gdal.WarpOptions(
        format='MEM', dstSRS=projection, xRes=resolution_m, yRes=resolution_m,
        resampleAlg='min', dstNodata=OUTSIDE, outputType=gdal.GDT_Float32)
    warped = gdal.Warp('', marked, options=options)
    depth = warped.GetRasterBand(1).ReadAsArray().astype(np.float32)
    valid = np.isfinite(depth) & (depth != np.float32(OUTSIDE)) & (depth > NO_DATA_DEPTH)
    transform = warped.GetGeoTransform()
    return depth, valid, transform


def write_occupancy_map(grid_file: str, directory: str, origin_lat: float, origin_lon: float,
                        min_depth_m: float = DEFAULT_MIN_DEPTH_M,
                        margin_m: float = DEFAULT_MARGIN_M,
                        resolution_m: float = DEFAULT_RESOLUTION_M,
                        enc_dir: str = '', enc_footprints: Sequence[str] = ()) -> str:
    """
    Write the map for ``grid_file`` under ``directory`` and return the yaml's path.

    The files are ``costmap-<hash>.pgm`` / ``.yaml`` where the hash covers the grid (path,
    size, modification time), the origin, the parameters and, with ``enc_dir``, the S-57
    cells (path, size, mtime each) and footprint overrides the charted objects come from, so
    a start with the same inputs reuses them and a changed grid or threshold gets its own
    pair; nothing is overwritten in place. With ``enc_dir`` the charted objects the simulator
    collides with (``asv_sim.charts.load``, the same ``collision.enc_footprints`` overrides)
    are occupied too, with the margin band around them (``charted_cells``). Raises
    ``ValueError`` for a grid that cannot be read, parameters outside their ranges, or cells
    the charts module refuses.
    """
    check_parameters(min_depth_m, margin_m, resolution_m)
    if not (math.isfinite(origin_lat) and math.isfinite(origin_lon)
            and -90.0 <= origin_lat <= 90.0 and -180.0 <= origin_lon <= 180.0):
        raise ValueError('the map origin must be a finite lat/lon, got %r, %r'
                         % (origin_lat, origin_lon))
    if not os.path.isfile(grid_file):
        raise ValueError('the bathymetry grid %s is not a file' % grid_file)
    inputs = 'grid %s; origin %.8f %.8f; min_depth %r m; margin %r m; resolution %r m' % (
        _grid_identity(grid_file), origin_lat, origin_lon, float(min_depth_m),
        float(margin_m), float(resolution_m))
    if enc_dir:
        if not os.path.isdir(enc_dir):
            raise ValueError('the charted objects directory %s is not a directory' % enc_dir)
        inputs += '; charted %s' % _enc_identity(enc_dir, enc_footprints)
    digest = hashlib.sha256(inputs.encode()).hexdigest()[:12]
    os.makedirs(directory, exist_ok=True)
    base = os.path.join(directory, 'costmap-%s' % digest)
    yaml_path, pgm_path = base + '.yaml', base + '.pgm'
    if os.path.isfile(yaml_path) and os.path.isfile(pgm_path):
        return yaml_path

    depth, valid, transform = _resample(grid_file, local_projection(origin_lat, origin_lon),
                                        resolution_m)
    occupied = occupancy(depth, valid, min_depth_m)
    charted = ''
    if enc_dir:
        from asv_sim import charts
        primitives, project, counts = charts.load(enc_dir, enc_footprints)
        objects = charted_cells(primitives, project, local_projection(origin_lat, origin_lon),
                                transform, occupied.shape, resolution_m, min_depth_m)
        charted = '; charted objects: %d primitives (%s) on %d cells' % (
            len(primitives), ', '.join('%s %d' % kv for kv in sorted(counts.items())),
            int(np.count_nonzero(objects & ~occupied)))
        occupied = occupied | objects
    caution = dilate(occupied, int(math.ceil(margin_m / resolution_m))) & ~occupied
    rows = occupied.shape[0]
    # GDAL's transform gives the top-left corner and a negative row step (north down);
    # nav2 wants the lower-left corner of the image.
    x0, dx, _, y_top, _, dy = transform
    origin_xy = (x0, y_top + dy * rows)
    pgm = pgm_bytes(occupied, caution)
    text = map_yaml_text(os.path.basename(pgm_path), resolution_m, origin_xy, inputs + charted)
    for path, data in ((pgm_path, pgm), (yaml_path, text.encode())):
        tmp = '%s.%d.tmp' % (path, os.getpid())
        try:
            with open(tmp, 'wb') as f:
                f.write(data)
                f.flush()
                os.fsync(f.fileno())
            os.replace(tmp, path)
        except BaseException:
            try:
                os.unlink(tmp)
            except OSError:
                pass
            raise
    return yaml_path


# -- reading the map back: the clearance the survey planner weighs (and may clip) by ----------

DEFAULT_CLEARANCE_M = 20.0


def read_map(yaml_path: str):
    """
    Return ``(occupied, unknown, resolution_m, origin_xy)`` of a nav2 map_server map.

    ``occupied`` and ``unknown`` are boolean arrays, rows north to south, judged by the
    image's thresholds (``negate``, ``occupied_thresh``, ``free_thresh``): above the
    occupied threshold is occupied, between the two is ``unknown``, which is what nav2's
    trinary mode makes of it and, in the ``scale`` mode this module writes, the CAUTION
    band (a cost the planner may cross; the survey planner counts it as no surveyable water,
    so ``MapClearance`` blocks both). ``origin_xy`` is the lower-left corner in the map
    frame. Raises ``ValueError`` for a file that is not such a map.
    """
    try:
        with open(yaml_path) as f:
            lines = [ln for ln in f.read().splitlines() if ln and not ln.startswith('#')]
    except OSError as error:
        raise ValueError('cannot read the costmap map %s: %s' % (yaml_path, error)) from None
    fields = {}
    for line in lines:
        if ': ' not in line:
            raise ValueError('%s is not a nav2 map yaml: %r' % (yaml_path, line))
        key, value = line.split(': ', 1)
        fields[key.strip()] = value.strip()
    try:
        image = fields['image']
        resolution = float(fields['resolution'])
        origin = [float(v) for v in fields['origin'].strip('[]').split(',')]
        negate = int(fields.get('negate', '0'))
        occupied_thresh = float(fields.get('occupied_thresh', OCCUPIED_THRESH))
        free_thresh = float(fields.get('free_thresh', FREE_THRESH))
    except (KeyError, ValueError) as error:
        raise ValueError('%s is not a nav2 map yaml (%s)' % (yaml_path, error)) from None
    if not (resolution > 0.0 and len(origin) >= 2):
        raise ValueError('%s has no usable resolution and origin' % yaml_path)
    pgm_path = os.path.join(os.path.dirname(os.path.abspath(yaml_path)), image)
    try:
        with open(pgm_path, 'rb') as f:
            data = f.read()
    except OSError as error:
        raise ValueError('cannot read the costmap image %s: %s' % (pgm_path, error)) from None
    parts = data.split(b'\n', 3)
    if len(parts) < 4 or parts[0] != b'P5':
        raise ValueError('%s is not a binary PGM (P5) image' % pgm_path)
    try:
        cols, rows = (int(v) for v in parts[1].split())
        maxval = int(parts[2])
    except ValueError:
        raise ValueError('%s has a malformed PGM header' % pgm_path) from None
    pixels = np.frombuffer(parts[3], dtype=np.uint8)
    if pixels.size < rows * cols or maxval != 255:
        raise ValueError('%s does not hold %d x %d 8-bit pixels' % (pgm_path, cols, rows))
    pixels = pixels[:rows * cols].reshape(rows, cols)
    occupancy = pixels.astype(np.float32) / 255.0 if negate else (255.0 - pixels) / 255.0
    occupied = occupancy > occupied_thresh
    unknown = ~occupied & (occupancy >= free_thresh)
    return occupied, unknown, resolution, (origin[0], origin[1])


class MapClearance:
    """
    Where a boat may be on the costmap map nav2 plans on, with a clearance to spare.

    ``navigable_at(lat, lon)`` is True for a point whose cell is free and at least
    ``clearance_m`` (Euclidean, a disc) from every occupied or unknown cell; off the map is
    not navigable. Built once per map (the disc dilation of a four-million-cell map takes
    a few seconds), then a lookup per sample. Positions are projected with the map's own
    local projection (``local_projection`` at the origin the map was built at), so a line
    the planner clips here lands on the same cells the planner server reads.
    """

    def __init__(self, occupied: np.ndarray, unknown: np.ndarray, resolution_m: float,
                 origin_xy: Tuple[float, float], origin_lat: float, origin_lon: float,
                 clearance_m: float = DEFAULT_CLEARANCE_M):
        if not (math.isfinite(clearance_m) and clearance_m >= 0.0):
            raise ValueError('the map clearance must be finite and not negative, got %r'
                             % (clearance_m,))
        self.resolution_m = float(resolution_m)
        self.origin_xy = (float(origin_xy[0]), float(origin_xy[1]))
        self.origin_lat, self.origin_lon = float(origin_lat), float(origin_lon)
        self.clearance_m = float(clearance_m)
        blocked = occupied | unknown
        self.blocked = dilate(blocked, int(math.ceil(clearance_m / resolution_m)))
        self.rows, self.cols = self.blocked.shape
        self._transform = None

    @classmethod
    def from_yaml(cls, yaml_path: str, origin_lat: float, origin_lon: float,
                  clearance_m: float = DEFAULT_CLEARANCE_M) -> 'MapClearance':
        """Load a map_server map ``write_occupancy_map`` wrote at ``(origin_lat, origin_lon)``."""
        occupied, unknown, resolution, origin_xy = read_map(yaml_path)
        return cls(occupied, unknown, resolution, origin_xy, origin_lat, origin_lon,
                   clearance_m)

    def _xy(self, lat: float, lon: float) -> Tuple[float, float]:
        """Project a lat/lon (degrees) to map-frame metres with the map's projection."""
        if self._transform is None:
            from osgeo import osr
            source = osr.SpatialReference()
            source.ImportFromEPSG(4326)
            source.SetAxisMappingStrategy(osr.OAMS_TRADITIONAL_GIS_ORDER)
            target = osr.SpatialReference()
            target.ImportFromProj4(local_projection(self.origin_lat, self.origin_lon))
            target.SetAxisMappingStrategy(osr.OAMS_TRADITIONAL_GIS_ORDER)
            self._transform = osr.CoordinateTransformation(source, target)
        x, y, _ = self._transform.TransformPoint(float(lon), float(lat))
        return x, y

    def cell(self, lat: float, lon: float):
        """Return ``(row, col)`` of a point, or ``None`` off the map."""
        x, y = self._xy(lat, lon)
        col = int(math.floor((x - self.origin_xy[0]) / self.resolution_m))
        row = self.rows - 1 - int(math.floor((y - self.origin_xy[1]) / self.resolution_m))
        if 0 <= row < self.rows and 0 <= col < self.cols:
            return row, col
        return None

    def navigable_at(self, lat: float, lon: float) -> bool:
        """Return True where the map is free with the clearance to spare; False off the map."""
        where = self.cell(lat, lon)
        return where is not None and not bool(self.blocked[where])

    def distance_to_navigable(self, lat: float, lon: float,
                              search_m: float = 250.0) -> Optional[float]:
        """
        Return the distance in metres from a point's cell to the nearest navigable cell.

        0 on a navigable cell; ``None`` off the map or with none within ``search_m`` (a
        square window around the cell, so the lookup stays cheap enough for every tick).
        Centre to centre of the cells, so good to a cell: the watchdog's "x m to go".
        """
        where = self.cell(lat, lon)
        if where is None:
            return None
        if not self.blocked[where]:
            return 0.0
        n = max(1, int(math.ceil(search_m / self.resolution_m)))
        row, col = where
        top, left = max(0, row - n), max(0, col - n)
        window = self.blocked[top:row + n + 1, left:col + n + 1]
        free = np.argwhere(~window)
        if free.size == 0:
            return None
        d = np.hypot(free[:, 0] + top - row, free[:, 1] + left - col).min()
        return float(d * self.resolution_m)
