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
The static costmap map ``demo_costmap`` builds from the truth grid.

A synthetic GeoTIFF in the map's own local projection (so the warp is the identity up to
the resolution change): water, a land strip to the east, a shallow pocket, a nodata cell.
"""

import os
import pathlib

from marine_simulation import demo_costmap
import numpy as np
from osgeo import gdal
from osgeo import osr
import pytest

ORIGIN = (43.0737, -70.7050)
STEP = 2.0            # source cell, metres
NCOLS, NROWS = 120, 80            # 240 m east-west, 160 m north-south
LAND_FROM_M = 150.0   # east of this the strip is land (depth -1)
POCKET = (40.0, 60.0)              # a 1 m deep pocket (east, north from the SW corner)
NODATA_AT = (20.0, 20.0)
DEPTH_M = 10.0


def _write_grid(path, nodata=-9999.0):
    """Write the synthetic grid; its SW corner is at (-120, -80) m from the origin."""
    gdal.UseExceptions()
    depth = np.full((NROWS, NCOLS), DEPTH_M, dtype=np.float32)
    east = (np.arange(NCOLS) + 0.5) * STEP - 120.0
    north = 80.0 - (np.arange(NROWS) + 0.5) * STEP      # row 0 is the northern edge
    depth[:, east >= LAND_FROM_M - 120.0] = -1.0
    pocket_col = int((POCKET[0]) / STEP)
    pocket_row = NROWS - 1 - int(POCKET[1] / STEP)
    depth[pocket_row, pocket_col] = 1.0
    depth[NROWS - 1 - int(NODATA_AT[1] / STEP), int(NODATA_AT[0] / STEP)] = nodata
    dataset = gdal.GetDriverByName('GTiff').Create(str(path), NCOLS, NROWS, 1, gdal.GDT_Float32)
    dataset.SetGeoTransform((-120.0, STEP, 0.0, 80.0, 0.0, -STEP))
    srs = osr.SpatialReference()
    srs.ImportFromProj4(demo_costmap.local_projection(*ORIGIN))
    dataset.SetProjection(srs.ExportToWkt())
    band = dataset.GetRasterBand(1)
    band.SetNoDataValue(nodata)
    band.WriteArray(depth)
    band.FlushCache()
    dataset = None
    assert north[0] > north[-1]
    return str(path)


def _read_map(yaml_path):
    """Return ``(occupied array rows north to south, resolution, origin xy)``."""
    text = pathlib.Path(yaml_path).read_text()
    fields = dict(line.split(': ', 1) for line in text.splitlines()
                  if line and not line.startswith('#'))
    pgm = pathlib.Path(yaml_path).with_name(fields['image'])
    data = pgm.read_bytes()
    header = data.split(b'\n', 3)
    assert header[0] == b'P5' and header[2] == b'255'
    cols, rows = (int(v) for v in header[1].split())
    pixels = np.frombuffer(header[3], dtype=np.uint8).reshape(rows, cols)
    origin = [float(v) for v in fields['origin'].strip('[]').split(',')]
    return pixels == demo_costmap.OCCUPIED, float(fields['resolution']), tuple(origin[:2])


@pytest.fixture
def grid(tmp_path):
    return _write_grid(tmp_path / 'truth.tif')


def _cell(occupied, resolution, origin, east, north):
    """Return the map cell holding a point given in metres from the projection origin."""
    col = int((east - origin[0]) / resolution)
    row = occupied.shape[0] - 1 - int((north - origin[1]) / resolution)
    return occupied[row, col]


# -- the pieces ------------------------------------------------------------------------------

def test_dilate_grows_a_cell_into_a_disc_and_zero_is_a_copy():
    mask = np.zeros((21, 21), dtype=bool)
    mask[10, 10] = True
    grown = demo_costmap.dilate(mask, 3)
    yy, xx = np.nonzero(grown)
    assert grown.sum() == sum(1 for dy in range(-3, 4) for dx in range(-3, 4)
                              if dx * dx + dy * dy <= 9)
    assert (np.hypot(yy - 10, xx - 10) <= 3.0).all()
    assert grown[10, 13] and not grown[10, 14]
    same = demo_costmap.dilate(mask, 0)
    assert (same == mask).all() and same is not mask


def test_dilate_at_the_edge_does_not_wrap():
    mask = np.zeros((10, 10), dtype=bool)
    mask[0, 0] = True
    grown = demo_costmap.dilate(mask, 2)
    assert grown[0, 2] and grown[2, 0] and not grown[9, 9] and not grown[0, 9]


def test_occupancy_is_shallow_or_no_data():
    depth = np.array([[5.0, 1.9, 2.0, -3.0]], dtype=np.float32)
    valid = np.array([[True, True, True, False]])
    assert demo_costmap.occupancy(depth, valid, 2.0).tolist() == [[False, True, False, True]]


def test_pgm_rows_are_the_arrays_rows_and_values_are_nav2s_trinary_ends():
    occupied = np.array([[True, False], [False, False]])
    data = demo_costmap.pgm_bytes(occupied)
    assert data.startswith(b'P5\n2 2\n255\n')
    assert list(data[-4:]) == [demo_costmap.OCCUPIED, demo_costmap.FREE,
                               demo_costmap.FREE, demo_costmap.FREE]
    # nav2, negate 0: occupancy = (255 - value) / 255 against the thresholds
    assert (255 - demo_costmap.OCCUPIED) / 255.0 > demo_costmap.OCCUPIED_THRESH
    assert (255 - demo_costmap.FREE) / 255.0 < demo_costmap.FREE_THRESH


@pytest.mark.parametrize('min_depth, margin, resolution', [
    (float('nan'), 30.0, 2.5), (2.0, -1.0, 2.5), (2.0, float('inf'), 2.5), (2.0, 30.0, 0.0),
    (2.0, 30.0, -2.5)])
def test_bad_parameters_are_refused(min_depth, margin, resolution):
    with pytest.raises(ValueError):
        demo_costmap.check_parameters(min_depth, margin, resolution)


# -- the map ---------------------------------------------------------------------------------

def test_land_is_occupied_grown_by_the_margin_and_water_is_free(tmp_path, grid):
    yaml_path = demo_costmap.write_occupancy_map(grid, str(tmp_path / 'out'), *ORIGIN,
                                                 min_depth_m=2.0, margin_m=10.0,
                                                 resolution_m=2.5)
    occupied, resolution, origin = _read_map(yaml_path)
    assert resolution == 2.5
    # the raster's lower-left corner, in metres from the projection origin
    assert origin[0] == pytest.approx(-120.0, abs=2.5)
    assert origin[1] == pytest.approx(-80.0, abs=2.5)
    land_edge = LAND_FROM_M - 120.0            # east coordinate of the strip's edge
    assert _cell(occupied, resolution, origin, land_edge + 5.0, 0.0)       # the strip
    assert _cell(occupied, resolution, origin, land_edge - 5.0, 0.0)       # the margin
    assert not _cell(occupied, resolution, origin, land_edge - 15.0, 0.0)  # past it
    assert not _cell(occupied, resolution, origin, -100.0, 0.0)            # open water


def test_a_shallow_pocket_and_a_nodata_cell_are_obstacles_with_their_margin(tmp_path, grid):
    yaml_path = demo_costmap.write_occupancy_map(grid, str(tmp_path / 'out'), *ORIGIN,
                                                 min_depth_m=2.0, margin_m=5.0,
                                                 resolution_m=2.5)
    occupied, resolution, origin = _read_map(yaml_path)
    pocket = (POCKET[0] - 120.0, POCKET[1] - 80.0)
    assert _cell(occupied, resolution, origin, pocket[0] + 1.0, pocket[1] + 1.0)
    assert _cell(occupied, resolution, origin, pocket[0] + 5.0, pocket[1] + 1.0)
    assert not _cell(occupied, resolution, origin, pocket[0] + 12.0, pocket[1] + 1.0)
    nodata = (NODATA_AT[0] - 120.0, NODATA_AT[1] - 80.0)
    assert _cell(occupied, resolution, origin, nodata[0] + 1.0, nodata[1] + 1.0)


def test_the_threshold_decides_what_is_shallow(tmp_path, grid):
    deep = demo_costmap.write_occupancy_map(grid, str(tmp_path / 'a'), *ORIGIN,
                                            min_depth_m=0.5, margin_m=0.0, resolution_m=2.0)
    strict = demo_costmap.write_occupancy_map(grid, str(tmp_path / 'b'), *ORIGIN,
                                              min_depth_m=DEPTH_M + 1.0, margin_m=0.0,
                                              resolution_m=2.0)
    pocket = (POCKET[0] - 120.0 + 1.0, POCKET[1] - 80.0 + 1.0)
    occupied, resolution, origin = _read_map(deep)
    assert not _cell(occupied, resolution, origin, *pocket)      # 1 m is deeper than 0.5
    occupied, resolution, origin = _read_map(strict)
    assert occupied.all()                                        # nothing is 11 m deep


def test_the_map_is_cached_by_its_inputs_and_never_rewritten(tmp_path, grid):
    out = str(tmp_path / 'out')
    first = demo_costmap.write_occupancy_map(grid, out, *ORIGIN)
    stamp = os.stat(first).st_mtime_ns
    assert demo_costmap.write_occupancy_map(grid, out, *ORIGIN) == first
    assert os.stat(first).st_mtime_ns == stamp
    other = demo_costmap.write_occupancy_map(grid, out, *ORIGIN, margin_m=10.0)
    assert other != first and os.path.isfile(other)
    assert not [n for n in os.listdir(out) if n.endswith('.tmp')]
    # a changed grid (content, so size or mtime) is a new map
    os.utime(grid, ns=(stamp + 1, stamp + 1))
    assert demo_costmap.write_occupancy_map(grid, out, *ORIGIN) != first


def test_a_missing_grid_and_a_bad_origin_are_refused(tmp_path, grid):
    with pytest.raises(ValueError, match='not a file'):
        demo_costmap.write_occupancy_map(str(tmp_path / 'absent.tif'), str(tmp_path), *ORIGIN)
    with pytest.raises(ValueError, match='origin'):
        demo_costmap.write_occupancy_map(grid, str(tmp_path), 95.0, 0.0)
    assert not os.path.exists(str(tmp_path / 'nothing'))


def test_the_yaml_is_what_nav2s_map_server_reads(tmp_path, grid):
    yaml_path = demo_costmap.write_occupancy_map(grid, str(tmp_path / 'out'), *ORIGIN)
    text = pathlib.Path(yaml_path).read_text()
    assert 'mode: trinary' in text and 'negate: 0' in text
    assert 'occupied_thresh: 0.65' in text and 'free_thresh: 0.25' in text
    assert os.path.basename(yaml_path).startswith('costmap-')
    assert 'image: ' + os.path.basename(yaml_path)[:-5] + '.pgm' in text


@pytest.mark.skipif(not os.path.isfile(os.path.expanduser(
    '~/data/sim/mbes_truth/portsmouth_demo_utm19n.tif')), reason='the demo truth grid is absent')
def test_the_shipped_grid_keeps_the_starting_line_and_the_channel_free(tmp_path):
    from marine_simulation import demo_cube
    from marine_simulation import roster as roster_module
    package = pathlib.Path(__file__).resolve().parents[1]
    bounds = demo_cube.target_bounds(str(package / 'config' / 'demo_target_polygon_camp.json'))
    lat, lon = demo_cube.centre(bounds)
    grid = os.path.expanduser('~/data/sim/mbes_truth/portsmouth_demo_utm19n.tif')
    yaml_path = demo_costmap.write_occupancy_map(grid, str(tmp_path), lat, lon)
    occupied, resolution, origin = _read_map(yaml_path)
    src = osr.SpatialReference()
    src.ImportFromEPSG(4326)
    src.SetAxisMappingStrategy(osr.OAMS_TRADITIONAL_GIS_ORDER)
    dst = osr.SpatialReference()
    dst.ImportFromProj4(demo_costmap.local_projection(lat, lon))
    to_local = osr.CoordinateTransformation(src, dst)

    def at(lat_deg, lon_deg):
        east, north = to_local.TransformPoint(lon_deg, lat_deg)[:2]
        return _cell(occupied, resolution, origin, east, north)

    for boat in roster_module.load_roster(str(package / 'config' / 'demo_roster.yaml')):
        assert not at(boat.lat, boat.lon), boat.name
    assert not at(43.071413, -70.702483)     # the channel at the harbour mouth
    assert at(43.0805, -70.700)              # Kittery Point
    assert 0.5 < occupied.mean() < 0.9       # land, shallows and the margins; not everything
