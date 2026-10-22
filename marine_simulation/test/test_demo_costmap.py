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

import ast
import os
import pathlib

from marine_simulation import demo_costmap
import numpy as np
from osgeo import gdal
from osgeo import osr
import pytest
import yaml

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


def _read_levels(yaml_path):
    """Return ``(occupied, caution, resolution, origin)``: the three levels of the map."""
    text = pathlib.Path(yaml_path).read_text()
    fields = dict(line.split(': ', 1) for line in text.splitlines()
                  if line and not line.startswith('#'))
    pgm = pathlib.Path(yaml_path).with_name(fields['image'])
    header = pgm.read_bytes().split(b'\n', 3)
    cols, rows = (int(v) for v in header[1].split())
    pixels = np.frombuffer(header[3], dtype=np.uint8).reshape(rows, cols)
    origin = [float(v) for v in fields['origin'].strip('[]').split(',')]
    assert set(np.unique(pixels)) <= {demo_costmap.OCCUPIED, demo_costmap.CAUTION,
                                      demo_costmap.FREE}
    return (pixels == demo_costmap.OCCUPIED, pixels == demo_costmap.CAUTION,
            float(fields['resolution']), tuple(origin[:2]))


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


def test_dilate_with_a_radius_wider_than_the_array_fills_it_from_one_cell():
    # a 60 m clearance on a small test map (24 cells on a 20 x 20 array) used to break the
    # shifted-OR slicing; every cell within the disc of the one occupied cell is reached
    mask = np.zeros((5, 7), dtype=bool)
    mask[2, 3] = True
    assert demo_costmap.dilate(mask, 24).all()
    mask = np.zeros((5, 7), dtype=bool)
    mask[0, 0] = True
    grown = demo_costmap.dilate(mask, 6)
    assert grown[0, 6] and grown[4, 0] and not grown[4, 6]      # 4^2 + 6^2 > 6^2


def test_dilate_at_the_edge_does_not_wrap():
    mask = np.zeros((10, 10), dtype=bool)
    mask[0, 0] = True
    grown = demo_costmap.dilate(mask, 2)
    assert grown[0, 2] and grown[2, 0] and not grown[9, 9] and not grown[0, 9]


def test_occupancy_is_shallow_or_no_data():
    depth = np.array([[5.0, 1.9, 2.0, -3.0]], dtype=np.float32)
    valid = np.array([[True, True, True, False]])
    assert demo_costmap.occupancy(depth, valid, 2.0).tolist() == [[False, True, False, True]]


def test_pgm_rows_are_the_arrays_rows_and_values_are_the_three_levels():
    occupied = np.array([[True, False], [False, False]])
    data = demo_costmap.pgm_bytes(occupied)
    assert data.startswith(b'P5\n2 2\n255\n')
    assert list(data[-4:]) == [demo_costmap.OCCUPIED, demo_costmap.FREE,
                               demo_costmap.FREE, demo_costmap.FREE]
    caution = np.array([[True, True], [False, False]])      # an occupied cell stays so
    data = demo_costmap.pgm_bytes(occupied, caution)
    assert list(data[-4:]) == [demo_costmap.OCCUPIED, demo_costmap.CAUTION,
                               demo_costmap.FREE, demo_costmap.FREE]
    # nav2, negate 0: occupancy = (255 - value) / 255 against the thresholds
    assert (255 - demo_costmap.OCCUPIED) / 255.0 > demo_costmap.OCCUPIED_THRESH
    assert (255 - demo_costmap.FREE) / 255.0 < demo_costmap.FREE_THRESH
    assert demo_costmap.FREE_THRESH <= (255 - demo_costmap.CAUTION) / 255.0 \
        <= demo_costmap.OCCUPIED_THRESH


def test_the_three_levels_become_lethal_a_dear_cost_and_free_in_nav2():
    # map_server scale mode -> OccupancyGrid value; StaticLayer trinary_costmap false -> cost
    value = demo_costmap.grid_value
    cost = demo_costmap.static_layer_cost
    assert value(demo_costmap.OCCUPIED) == 100 and cost(100) == 254
    assert value(demo_costmap.FREE) == 0 and cost(0) == 0
    assert value(demo_costmap.CAUTION) == 59 and cost(59) == 149
    assert 120 <= cost(value(demo_costmap.CAUTION)) <= 180      # dear, not a wall


def _asv_sim_tide_floor_and_draft():
    """Return the lowest tide above MLLW and the demo draft, read from asv_sim's source."""
    repo = pathlib.Path(__file__).resolve().parents[2] / 'asv_sim'
    tree = ast.parse((repo / 'asv_sim' / 'environment.py').read_text())
    defaults = {t.id: ast.literal_eval(node.value) for node in tree.body
                if isinstance(node, ast.Assign) for t in node.targets
                if isinstance(t, ast.Name) and t.id.startswith('_DEFAULT_')}
    demo = yaml.safe_load((repo / 'config' / 'demo.yaml').read_text())
    demo = demo['asv_sim']['ros__parameters']
    # the demo leaves the tide's height to the node's defaults (demo.yaml and the launch only
    # set its speed), and environment.yaml carries the same numbers
    assert not [k for k in demo if k.startswith('environment.tide.')
                and k != 'environment.tide.speed_factor']
    env = yaml.safe_load((repo / 'config' / 'environment.yaml').read_text())
    env = env['asv_sim']['ros__parameters']
    assert env['environment.tide.constituents.amplitudes'] == defaults['_DEFAULT_TIDE_AMPLITUDES']
    assert env['environment.tide.msl_above_mllw'] == defaults['_DEFAULT_MSL_ABOVE_MLLW']
    # msl + sum(a cos(...)): the floor when every constituent is at its trough
    floor = defaults['_DEFAULT_MSL_ABOVE_MLLW'] - sum(defaults['_DEFAULT_TIDE_AMPLITUDES'])
    return floor, demo['models.demo.draft']


def test_the_depth_threshold_is_the_draft_at_the_lowest_tide_with_room_to_spare():
    floor, draft = _asv_sim_tide_floor_and_draft()
    assert demo_costmap.LOWEST_TIDE_M == pytest.approx(floor, abs=1e-9)
    assert demo_costmap.DEMO_DRAFT_M == draft
    # a cell at the threshold, at the lowest tide, under the deepest point of the hull
    under_keel = demo_costmap.DEFAULT_MIN_DEPTH_M + floor - draft
    assert under_keel == pytest.approx(demo_costmap.UNDER_KEEL_AT_LOWEST_TIDE_M)
    assert 0.2 <= under_keel <= 0.3
    # 1.0 m: the 0 to 2 m water a full-chord line crosses is no longer an obstacle (it was
    # 2.0 m until 2026-10-22, and every tide floats the hull over 1 m of MLLW water)
    assert demo_costmap.DEFAULT_MIN_DEPTH_M == 1.0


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
    assert not _cell(occupied, resolution, origin, land_edge - 5.0, 0.0)   # the margin: not
    assert not _cell(occupied, resolution, origin, land_edge - 15.0, 0.0)  # past it
    assert not _cell(occupied, resolution, origin, -100.0, 0.0)            # open water
    _, caution, _, _ = _read_levels(yaml_path)
    assert _cell(caution, resolution, origin, land_edge - 5.0, 0.0)        # ...it is caution
    assert not _cell(caution, resolution, origin, land_edge + 5.0, 0.0)    # the strip is not
    assert not _cell(caution, resolution, origin, land_edge - 15.0, 0.0)


def test_a_shallow_pocket_and_a_nodata_cell_are_obstacles_with_their_margin(tmp_path, grid):
    yaml_path = demo_costmap.write_occupancy_map(grid, str(tmp_path / 'out'), *ORIGIN,
                                                 min_depth_m=2.0, margin_m=5.0,
                                                 resolution_m=2.5)
    occupied, resolution, origin = _read_map(yaml_path)
    _, caution, _, _ = _read_levels(yaml_path)
    pocket = (POCKET[0] - 120.0, POCKET[1] - 80.0)
    assert _cell(occupied, resolution, origin, pocket[0] + 1.0, pocket[1] + 1.0)
    assert _cell(caution, resolution, origin, pocket[0] + 5.0, pocket[1] + 1.0)
    assert not _cell(occupied, resolution, origin, pocket[0] + 5.0, pocket[1] + 1.0)
    assert not _cell(occupied | caution, resolution, origin, pocket[0] + 12.0, pocket[1] + 1.0)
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
    assert 'mode: scale' in text and 'negate: 0' in text    # scale: the band is a cost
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
    land, caution, resolution, origin = _read_levels(yaml_path)
    occupied = land | caution                  # the band keeps the hull off the shore too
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
    assert _cell(land, resolution, origin, *to_local.TransformPoint(-70.700, 43.0805)[:2])
    assert 0.5 < occupied.mean() < 0.9       # land, shallows and the margins; not everything
    assert 0.02 < caution.mean() < 0.3       # the band is a rim, not the map


# -- the charted objects ---------------------------------------------------------------------

def _charted(monkeypatch, primitives):
    """Make ``charts.load`` answer with these primitives in a frame centred on ORIGIN."""
    from asv_sim import charts
    project = charts.make_projection(ORIGIN[1], ORIGIN[0])
    counts = {}
    for p in primitives:
        counts[p.klass] = counts.get(p.klass, 0) + 1
    monkeypatch.setattr(charts, 'load', lambda path, overrides=(): (primitives, project, counts))
    monkeypatch.setattr(demo_costmap, '_enc_identity', lambda d, f: 'stub cells; footprints')
    return charts.Primitive


def test_a_charted_pier_is_an_occupied_capsule_with_the_band_around_it(tmp_path, grid,
                                                                       monkeypatch):
    Primitive = _charted(monkeypatch, [])
    # a 60 m pier running north from (-100, -40), half-width 4 m, in open 10 m water
    _charted(monkeypatch, [Primitive('SLCONS', -100.0, -40.0, -100.0, 20.0, 4.0, None)])
    yaml_path = demo_costmap.write_occupancy_map(grid, str(tmp_path / 'out'), *ORIGIN,
                                                 min_depth_m=2.0, margin_m=10.0,
                                                 resolution_m=2.5, enc_dir=str(tmp_path))
    occupied, caution, resolution, origin = _read_levels(yaml_path)
    assert _cell(occupied, resolution, origin, -100.0, -10.0)        # on the pier
    assert _cell(occupied, resolution, origin, -97.0, 10.0)          # inside the half-width
    assert not _cell(occupied, resolution, origin, -108.0, -10.0)    # 8 m off its side: not
    assert _cell(caution, resolution, origin, -108.0, -10.0)         # ...but in the band
    assert not _cell(occupied | caution, resolution, origin, -118.0, -10.0)   # 18 m: clear
    assert _cell(caution, resolution, origin, -100.0, 26.0)          # the band past its end
    assert not _cell(occupied | caution, resolution, origin, -100.0, 35.0)
    assert 'charted objects: 1 primitives (SLCONS 1)' in pathlib.Path(yaml_path).read_text()


def test_a_thin_object_still_marks_an_unbroken_run_and_a_point_a_disc(
        tmp_path, grid, monkeypatch):
    Primitive = _charted(monkeypatch, [])
    _charted(monkeypatch, [
        Primitive('PONTON', -110.0, -60.0, -40.0, -60.0, 0.5, None),      # 70 m, 0.5 m wide
        Primitive('PILPNT', -60.0, 30.0, -60.0, 30.0, 0.5, None),         # a pile: a point
    ])
    yaml_path = demo_costmap.write_occupancy_map(grid, str(tmp_path / 'out'), *ORIGIN,
                                                 min_depth_m=2.0, margin_m=0.0,
                                                 resolution_m=2.5, enc_dir=str(tmp_path))
    occupied, caution, resolution, origin = _read_levels(yaml_path)
    along = [_cell(occupied, resolution, origin, east, -60.0)
             for east in np.arange(-109.0, -41.0, 2.5)]
    assert all(along)                                        # no gap along the pontoon
    assert not _cell(occupied, resolution, origin, -75.0, -66.0)   # two cells off: water
    assert _cell(occupied, resolution, origin, -60.0, 30.0)        # the pile's cell
    assert not _cell(occupied, resolution, origin, -60.0, 36.0)
    assert not caution.any()                                 # no margin asked for


def test_a_sounded_wreck_deeper_than_the_threshold_is_not_an_obstacle(
        tmp_path, grid, monkeypatch):
    Primitive = _charted(monkeypatch, [])
    _charted(monkeypatch, [
        Primitive('WRECKS', -100.0, 0.0, -100.0, 0.0, 3.0, 6.0),          # 6 m over it
        Primitive('WRECKS', -60.0, 0.0, -60.0, 0.0, 3.0, 1.0),            # 1 m: a hazard
        Primitive('UWTROC', -20.0, 0.0, -20.0, 0.0, 3.0, None),           # no sounding: solid
    ])
    yaml_path = demo_costmap.write_occupancy_map(grid, str(tmp_path / 'out'), *ORIGIN,
                                                 min_depth_m=2.0, margin_m=0.0,
                                                 resolution_m=2.5, enc_dir=str(tmp_path))
    occupied, _, resolution, origin = _read_levels(yaml_path)
    assert not _cell(occupied, resolution, origin, -100.0, 0.0)
    assert _cell(occupied, resolution, origin, -60.0, 0.0)
    assert _cell(occupied, resolution, origin, -20.0, 0.0)


def test_without_cells_the_map_is_the_bathymetry_alone_and_cached_apart(tmp_path, grid,
                                                                        monkeypatch):
    plain = demo_costmap.write_occupancy_map(grid, str(tmp_path / 'out'), *ORIGIN,
                                             margin_m=10.0, resolution_m=2.5)
    _charted(monkeypatch, [])
    with_cells = demo_costmap.write_occupancy_map(grid, str(tmp_path / 'out'), *ORIGIN,
                                                  margin_m=10.0, resolution_m=2.5,
                                                  enc_dir=str(tmp_path))
    assert with_cells != plain                      # the cells are part of the identity
    a, b = _read_levels(plain), _read_levels(with_cells)
    assert np.array_equal(a[0], b[0]) and np.array_equal(a[1], b[1])   # no objects: equal
    with pytest.raises(ValueError, match='not a directory'):
        demo_costmap.write_occupancy_map(grid, str(tmp_path / 'out'), *ORIGIN,
                                         enc_dir=str(tmp_path / 'absent'))


@pytest.mark.skipif(not os.path.isfile(os.path.expanduser(
    '~/data/sim/mbes_truth/portsmouth_demo_utm19n.tif')), reason='the demo truth grid is absent')
def test_the_shipped_cells_add_the_piers_and_keep_the_starts_free(tmp_path):
    from ament_index_python.packages import get_package_share_directory
    from marine_simulation import demo_cube
    from marine_simulation import roster as roster_module
    enc = os.path.join(get_package_share_directory('asv_sim'), 'enc')
    if not os.path.isdir(enc):
        pytest.skip('asv_sim ships no ENC cells here')
    package = pathlib.Path(__file__).resolve().parents[1]
    lat, lon = demo_cube.centre(demo_cube.target_bounds(
        str(package / 'config' / 'demo_target_polygon_camp.json')))
    grid = os.path.expanduser('~/data/sim/mbes_truth/portsmouth_demo_utm19n.tif')
    plain = _read_levels(demo_costmap.write_occupancy_map(grid, str(tmp_path), lat, lon))
    with_cells = _read_levels(demo_costmap.write_occupancy_map(grid, str(tmp_path), lat, lon,
                                                               enc_dir=enc))
    added = with_cells[0] & ~plain[0]
    assert 1000 < added.sum() < 50000       # the piers of the harbour, not the harbour
    src = osr.SpatialReference()
    src.ImportFromEPSG(4326)
    src.SetAxisMappingStrategy(osr.OAMS_TRADITIONAL_GIS_ORDER)
    dst = osr.SpatialReference()
    dst.ImportFromProj4(demo_costmap.local_projection(lat, lon))
    to_local = osr.CoordinateTransformation(src, dst)
    occupied, caution, resolution, origin = with_cells
    for boat in roster_module.load_roster(str(package / 'config' / 'demo_roster.yaml')):
        east, north = to_local.TransformPoint(boat.lon, boat.lat)[:2]
        assert not _cell(occupied | caution, resolution, origin, east, north), boat.name


# -- reading the map back: the clearance the survey planner clips its lines to ----------------

def _write_pgm_map(tmp_path, occupied, resolution=2.5, origin=(-10.0, -10.0), **fields):
    """Write a map_server pair from a boolean array (rows north to south); return the yaml."""
    pgm = tmp_path / 'map.pgm'
    pgm.write_bytes(demo_costmap.pgm_bytes(occupied))
    text = demo_costmap.map_yaml_text('map.pgm', resolution, origin, 'test')
    for key, value in fields.items():
        text = '\n'.join(('%s: %s' % (key, value)) if line.startswith(key + ': ') else line
                         for line in text.splitlines()) + '\n'
    yaml_path = tmp_path / 'map.yaml'
    yaml_path.write_text(text)
    return str(yaml_path)


def _corridor(rows=40, cols=60, free_from=10, free_to=30):
    """Occupied everywhere but a band of rows (north to south) ``free_from:free_to``."""
    occupied = np.ones((rows, cols), dtype=bool)
    occupied[free_from:free_to, :] = False
    return occupied


def test_read_map_reads_what_pgm_bytes_and_the_yaml_wrote(tmp_path):
    occupied = _corridor()
    yaml_path = _write_pgm_map(tmp_path, occupied, resolution=2.0, origin=(5.0, -3.0))
    got, unknown, resolution, origin = demo_costmap.read_map(yaml_path)
    assert np.array_equal(got, occupied) and not unknown.any()
    assert (resolution, origin) == (2.0, (5.0, -3.0))


def test_read_map_judges_the_image_as_nav2s_trinary_mode_does(tmp_path):
    # grey between the thresholds is unknown; negate flips the scale
    pixels = np.array([[0, 254, 128]], dtype=np.uint8)
    pgm = tmp_path / 'g.pgm'
    pgm.write_bytes(b'P5\n3 1\n255\n' + pixels.tobytes())
    (tmp_path / 'g.yaml').write_text(
        'image: g.pgm\nmode: trinary\nresolution: 1.0\norigin: [0.0, 0.0, 0.0]\nnegate: 0\n'
        'occupied_thresh: 0.65\nfree_thresh: 0.25\n')
    occupied, unknown, _, _ = demo_costmap.read_map(str(tmp_path / 'g.yaml'))
    assert occupied.tolist() == [[True, False, False]]
    assert unknown.tolist() == [[False, False, True]]
    (tmp_path / 'n.yaml').write_text(
        'image: g.pgm\nmode: trinary\nresolution: 1.0\norigin: [0.0, 0.0, 0.0]\nnegate: 1\n'
        'occupied_thresh: 0.65\nfree_thresh: 0.25\n')
    occupied, unknown, _, _ = demo_costmap.read_map(str(tmp_path / 'n.yaml'))
    assert occupied.tolist() == [[False, True, False]]


def test_read_map_blocks_the_caution_band_of_a_scale_mode_map(tmp_path):
    occupied = np.array([[True, False, False]])
    caution = np.array([[False, True, False]])
    (tmp_path / 'c.pgm').write_bytes(demo_costmap.pgm_bytes(occupied, caution))
    (tmp_path / 'c.yaml').write_text(
        demo_costmap.map_yaml_text('c.pgm', 1.0, (0.0, 0.0), 'test'))
    got, unknown, _, _ = demo_costmap.read_map(str(tmp_path / 'c.yaml'))
    assert got.tolist() == [[True, False, False]]
    assert unknown.tolist() == [[False, True, False]]       # the band: blocked for lines


@pytest.mark.parametrize('text', ['', 'image: x.pgm\n', 'resolution: 1.0\norigin: [0, 0, 0]\n',
                                  'image: x.pgm\nresolution: nope\norigin: [0, 0, 0]\n'])
def test_read_map_refuses_what_is_not_a_map(tmp_path, text):
    (tmp_path / 'x.pgm').write_bytes(b'P5\n1 1\n255\n\x00')
    (tmp_path / 'bad.yaml').write_text(text)
    with pytest.raises(ValueError):
        demo_costmap.read_map(str(tmp_path / 'bad.yaml'))
    with pytest.raises(ValueError, match='cannot read'):
        demo_costmap.read_map(str(tmp_path / 'absent.yaml'))


def _clearance_from_corridor(tmp_path, clearance_m):
    # a 60 x 40 cell map at 2.5 m, origin so that the map's SW corner is (-10, -10) m from
    # ORIGIN; free rows 10..29 (north to south) are north 15 m .. 65 m
    occupied = _corridor()
    yaml_path = _write_pgm_map(tmp_path, occupied)
    return demo_costmap.MapClearance.from_yaml(yaml_path, ORIGIN[0], ORIGIN[1], clearance_m)


def _latlon(east, north):
    from marine_simulation import demo_cube
    return demo_cube.local_to_lat_lon(ORIGIN[0], ORIGIN[1], east, north)[:2]


def test_the_clearance_keeps_a_point_this_far_from_the_maps_obstacles(tmp_path):
    clearance = _clearance_from_corridor(tmp_path, clearance_m=20.0)
    # the corridor is free for north in [15, 65): 20 m of clearance leaves [35, 45)
    assert clearance.navigable_at(*_latlon(50.0, 40.0))
    assert not clearance.navigable_at(*_latlon(50.0, 20.0))      # free cell, too close
    assert not clearance.navigable_at(*_latlon(50.0, 60.0))
    assert not clearance.navigable_at(*_latlon(50.0, 5.0))       # occupied
    assert not clearance.navigable_at(*_latlon(50.0, 500.0))     # off the map
    assert not clearance.navigable_at(*_latlon(-500.0, 40.0))
    none = _clearance_from_corridor(tmp_path, clearance_m=0.0)
    assert none.navigable_at(*_latlon(50.0, 16.0)) and not none.navigable_at(*_latlon(50.0, 14.0))


def test_the_distance_to_navigable_water_is_to_the_nearest_navigable_cell(tmp_path):
    none = _clearance_from_corridor(tmp_path, clearance_m=0.0)
    # the corridor's first free row is 15 to 17.5 m north, centre 16.25
    assert none.distance_to_navigable(*_latlon(50.0, 40.0)) == 0.0
    assert none.distance_to_navigable(*_latlon(50.0, 6.0)) == pytest.approx(10.0, abs=0.1)
    assert none.distance_to_navigable(*_latlon(50.0, 6.0), search_m=5.0) is None
    assert none.distance_to_navigable(*_latlon(50.0, 500.0)) is None         # off the map
    twenty = _clearance_from_corridor(tmp_path, clearance_m=20.0)
    # with 20 m to spare navigable starts at 35 m north (centre 36.25)
    assert twenty.distance_to_navigable(*_latlon(50.0, 21.0)) == pytest.approx(15.0, abs=0.1)


def test_unknown_cells_block_like_occupied_ones(tmp_path):
    occupied = _corridor()
    yaml_path = _write_pgm_map(tmp_path, occupied)
    # paint the corridor's middle row grey (unknown) by hand
    pgm = tmp_path / 'map.pgm'
    data = bytearray(pgm.read_bytes())
    header_end = len(data) - occupied.size
    row = 20
    for col in range(occupied.shape[1]):
        data[header_end + row * occupied.shape[1] + col] = 128
    pgm.write_bytes(bytes(data))
    clearance = demo_costmap.MapClearance.from_yaml(yaml_path, ORIGIN[0], ORIGIN[1], 0.0)
    # row 20 of 40 at 2.5 m from an origin of -10 m north spans 37.5 to 40 m north
    assert not clearance.navigable_at(*_latlon(50.0, 38.5))
    assert clearance.navigable_at(*_latlon(50.0, 26.0))


@pytest.mark.parametrize('bad', [-1.0, float('nan'), float('inf')])
def test_a_bad_clearance_is_refused(tmp_path, bad):
    yaml_path = _write_pgm_map(tmp_path, _corridor())
    with pytest.raises(ValueError, match='clearance'):
        demo_costmap.MapClearance.from_yaml(yaml_path, ORIGIN[0], ORIGIN[1], bad)


@pytest.mark.skipif(not os.path.isfile(os.path.expanduser(demo_costmap.DEMO_GRID)),
                    reason='the demo truth grid is not provisioned')
def test_every_boats_section_keeps_twenty_metres_from_the_shipped_maps_obstacles(tmp_path):
    """The planner clips to the map nav2 plans on, so no line end can sit on an obstacle."""
    import math
    from marine_simulation import demo_cube
    from marine_simulation import roster as roster_module
    from marine_simulation import survey_area
    from marine_simulation import survey_sections as ss
    from mbes_sim.bathy_grid import BathyGrid
    package = pathlib.Path(__file__).resolve().parents[1]
    target = str(package / 'config' / 'demo_target_polygon_camp.json')
    lat, lon = demo_cube.centre(demo_cube.target_bounds(target))
    grid = os.path.expanduser(demo_costmap.DEMO_GRID)
    yaml_path = demo_costmap.write_occupancy_map(grid, str(tmp_path), lat, lon)
    clearance = demo_costmap.MapClearance.from_yaml(yaml_path, lat, lon, 20.0)
    raw = demo_costmap.MapClearance.from_yaml(yaml_path, lat, lon, 0.0)
    area = survey_area.load_survey_areas(target)[0][1]
    boats = roster_module.load_roster(str(package / 'config' / 'demo_roster.yaml'))
    depth_at = BathyGrid(grid).getDepthAtLatLon
    plane = ss.LocalPlane(sum(p[0] for p in area) / len(area),
                          sum(p[1] for p in area) / len(area))
    for index, boat in enumerate(boats):
        section = ss.plan_section(area, index, len(boats), 60.0, 40.0, 30.0, None,
                                  (boat.lat, boat.lon), depth_at, 2.0, 50.0,
                                  clearance.navigable_at)
        assert section.segments(), boat.name
        for s, e in section.segments():
            (x0, y0), (x1, y1) = plane.to_xy(*s), plane.to_xy(*e)
            n = max(2, int(math.hypot(x1 - x0, y1 - y0) / 2.0) + 1)
            for k in range(n):
                point = plane.to_latlon(x0 + (x1 - x0) * k / (n - 1), y0 + (y1 - y0) * k / (n - 1))
                assert clearance.navigable_at(*point), (boat.name, point)
                # and on the raw map the cell is free and every cell within 20 m is too
                assert raw.navigable_at(*point)
