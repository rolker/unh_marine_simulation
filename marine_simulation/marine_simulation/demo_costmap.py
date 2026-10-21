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
``map_server`` map: every cell shallower than ``min_depth_m`` is occupied, grown by
``margin_m`` for the hull, the rest free. ``nav2_costmap_2d::StaticLayer`` folds it into
both costmaps (``demo_nav``), so NavFn routes through water.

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

The depth is MLLW depth with no tide: the demo's tide runs from about -0.35 m to +3.2 m
above MLLW, so the threshold is exact at low water and conservative by up to 3 m at high
water. The hull grounds at 0.4 m of water; ``min_depth_m`` 2.0 leaves the 1.96 sigma of
the grid's own noise and a boat's trim.

Plain Python (GDAL and numpy, both already dependencies through ``mbes_sim``); no ROS, so
it is unit tested directly.
"""

import hashlib
import math
import os
from typing import Tuple

import numpy as np

DEFAULT_MIN_DEPTH_M = 2.0
# Half the 35 m hull plus a little turn room; nav2's inflation layer (Ben's, 150 m at a
# gentle slope) adds the "keep away from the shore" cost on top of this hard margin.
DEFAULT_MARGIN_M = 30.0
# The global costmap's resolution (demo_nav.GLOBAL_COSTMAP_RESOLUTION_M): the static layer
# resamples the map to each costmap's own resolution, so the map need not be finer.
DEFAULT_RESOLUTION_M = 2.5

# What a source cell with no data is turned into before the warp (shallower than any
# threshold, so the minimum resample carries it), and what the warp writes outside the
# source's extent; both end up occupied.
NO_DATA_DEPTH = -10000.0
OUTSIDE = -99999.0

OCCUPIED = 0        # PGM value: black, occupancy 1.0 in nav2's trinary mode (negate 0)
FREE = 254          # white, occupancy (255 - 254) / 255 = 0.004, under free_thresh

# The nav2 map_server thresholds the yaml carries (map_saver's defaults).
OCCUPIED_THRESH = 0.65
FREE_THRESH = 0.25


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
            # out[y, x] |= mask[y - dy, x - dx] for every cell where that source exists
            ys = slice(max(0, dy), rows + min(0, dy))
            xs = slice(max(0, dx), cols + min(0, dx))
            src_ys = slice(max(0, -dy), rows + min(0, -dy))
            src_xs = slice(max(0, -dx), cols + min(0, -dx))
            out[ys, xs] |= mask[src_ys, src_xs]
    return out


def pgm_bytes(occupied: np.ndarray) -> bytes:
    """Return a binary PGM (P5) of the map: row 0 is the northern edge, as nav2 reads it."""
    rows, cols = occupied.shape
    pixels = np.where(occupied, OCCUPIED, FREE).astype(np.uint8)
    return b'P5\n%d %d\n255\n' % (cols, rows) + pixels.tobytes()


def map_yaml_text(image: str, resolution_m: float, origin_xy: Tuple[float, float],
                  inputs: str) -> str:
    """Return the nav2 map_server yaml; ``inputs`` names what the map was built from."""
    return (
        '# Demo costmap map: land and water shallower than the threshold are occupied.\n'
        '# %s\n'
        'image: %s\n'
        'mode: trinary\n'
        'resolution: %r\n'
        'origin: [%r, %r, 0.0]\n'
        'negate: 0\n'
        'occupied_thresh: %r\n'
        'free_thresh: %r\n'
        % (inputs, image, float(resolution_m), float(origin_xy[0]), float(origin_xy[1]),
           OCCUPIED_THRESH, FREE_THRESH))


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
                        resolution_m: float = DEFAULT_RESOLUTION_M) -> str:
    """
    Write the map for ``grid_file`` under ``directory`` and return the yaml's path.

    The files are ``costmap-<hash>.pgm`` / ``.yaml`` where the hash covers the grid (path,
    size, modification time), the origin and the parameters, so a start with the same
    inputs reuses them and a changed grid or threshold gets its own pair; nothing is
    overwritten in place. Raises ``ValueError`` for a grid that cannot be read or
    parameters outside their ranges.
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
    digest = hashlib.sha256(inputs.encode()).hexdigest()[:12]
    os.makedirs(directory, exist_ok=True)
    base = os.path.join(directory, 'costmap-%s' % digest)
    yaml_path, pgm_path = base + '.yaml', base + '.pgm'
    if os.path.isfile(yaml_path) and os.path.isfile(pgm_path):
        return yaml_path

    depth, valid, transform = _resample(grid_file, local_projection(origin_lat, origin_lon),
                                        resolution_m)
    occupied = dilate(occupancy(depth, valid, min_depth_m),
                      int(math.ceil(margin_m / resolution_m)))
    rows = occupied.shape[0]
    # GDAL's transform gives the top-left corner and a negative row step (north down);
    # nav2 wants the lower-left corner of the image.
    x0, dx, _, y_top, _, dy = transform
    origin_xy = (x0, y_top + dy * rows)
    pgm = pgm_bytes(occupied)
    text = map_yaml_text(os.path.basename(pgm_path), resolution_m, origin_xy, inputs)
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
