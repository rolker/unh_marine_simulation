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
Tests of the demo's depth contour core, ``marine_simulation.depth_contour`` (no ROS).

The level for a tide, the direction the line moves, the frame (a real UTM GeoTIFF read into
``demo_survey`` metres and checked back against UTM), the simplification, the LINE_LIST
points and the recompute thresholds. The node is ``test_demo_depth_contour.py``'s.
"""

import math
import pathlib

from marine_simulation import demo_cube
from marine_simulation import depth_contour as dc
import numpy as np
import pytest
import yaml

try:
    from osgeo import gdal, osr
    HAVE_GDAL = True
except ImportError:             # pragma: no cover
    HAVE_GDAL = False

needs_gdal = pytest.mark.skipif(not HAVE_GDAL, reason='GDAL is not installed')

PARAMS = pathlib.Path(__file__).resolve().parents[1] / 'config' / 'demo_params.yaml'


def _slope_grid(slope=0.1, offset=0.0, size=201, resolution=1.0):
    """Return a grid with the shore to the west: depth = offset + slope * east, from -100 m."""
    x = -100.0 + np.arange(size) * resolution
    depth = np.tile(offset + slope * x, (size, 1))
    return dc.DepthGrid(depth, -100.0, -100.0, resolution)


def _params(**values):
    return dc.params_from(values)


# -- the parameters ----------------------------------------------------------------------------

def test_the_defaults():
    p = dc.Params()
    assert (p.enabled, p.contour_depth_m, p.min_tide_change_m) == (True, 1.0, 0.05)
    assert len(p.color) == 4 and p.color[0] > p.color[2]     # a red/orange line
    p.validate()


@pytest.mark.parametrize('values', [
    {'contour_depth_m': float('nan')}, {'min_tide_change_m': -0.1}, {'max_period_s': 0.0},
    {'line_width': 0.0}, {'simplify_m': -1.0}, {'min_period_s': 5.0, 'max_period_s': 2.0},
    {'color': [1.0, 0.0, 0.0]}, {'color': [1.0, 0.0, 0.0, 2.0]}, {'enabled': 1},
    {'contour_depth_m': True}, {'nonsense': 1.0}])
def test_a_bad_parameter_is_refused(values):
    with pytest.raises(ValueError):
        dc.params_from(values)


def test_the_demo_params_file_holds_exactly_the_defaults():
    data = yaml.safe_load(PARAMS.read_text())
    params = dict(data['/**/demo_depth_contour']['ros__parameters'])
    # read once by the node (scripts/demo_depth_contour.py), not core parameters
    assert params.pop('crop_margin_m') == 300.0 and params.pop('resolution_m') == 2.0
    assert set(params) == set(dc.PARAM_NAMES)
    assert dc.params_from(params) == dc.Params()
    # floats only: an integer list would be another parameter type than the node declares
    assert all(isinstance(c, float) for c in params['color'])


def test_ints_become_floats_and_a_colour_list_a_tuple():
    p = dc.params_from({'contour_depth_m': 2, 'color': [1, 0, 0, 1]})
    assert p.contour_depth_m == 2.0 and isinstance(p.contour_depth_m, float)
    assert p.color == (1.0, 0.0, 0.0, 1.0)


def test_the_names_match_the_rest_of_the_demo():
    assert dc.FRAME == demo_cube.SURVEY_FRAME
    assert dc.TOPIC.startswith(dc.NODE_NAMESPACE + '/')
    assert dc.TIDE_TOPIC == '/asv_sim/environment/tide_level'


# -- the level ---------------------------------------------------------------------------------

@pytest.mark.parametrize('contour_depth, tide, level', [
    (1.0, 0.0, 1.0), (1.0, 1.43, -0.43), (1.0, -0.35, 1.35), (2.0, 3.0, -1.0)])
def test_the_level_is_the_grid_depth_that_holds_that_much_water(contour_depth, tide, level):
    assert dc.datum_depth(contour_depth, tide) == pytest.approx(level)
    # asv_sim's water depth is grid depth + tide (collision.py TerrainSource._depth)
    assert dc.datum_depth(contour_depth, tide) + tide == pytest.approx(contour_depth)


def test_the_line_is_where_grid_depth_plus_tide_is_the_contour_depth():
    grid = _slope_grid(slope=0.1)
    for tide in (-0.35, 0.0, 1.43, 3.2):
        contour = dc.compute(grid, tide, _params(simplify_m=0.0, min_length_m=0.0))
        assert contour.lines
        for line in contour.lines:
            water = 0.1 * line[:, 0] + tide
            assert np.allclose(water, 1.0, atol=1e-6)


def test_a_rising_tide_moves_the_line_toward_the_shore():
    grid = _slope_grid(slope=0.1)     # shallower to the west
    east = {}
    for tide in (-0.35, 0.0, 1.0, 2.0, 3.2):
        contour = dc.compute(grid, tide, _params(simplify_m=0.0))
        east[tide] = float(np.mean(np.concatenate(contour.lines)[:, 0]))
    tides = sorted(east)
    assert all(east[a] > east[b] for a, b in zip(tides, tides[1:]))
    assert east[0.0] == pytest.approx(10.0) and east[1.0] == pytest.approx(0.0)


def test_a_deeper_contour_lies_further_offshore():
    grid = _slope_grid(slope=0.1)
    one = dc.compute(grid, 0.0, _params(contour_depth_m=1.0, simplify_m=0.0)).lines[0]
    two = dc.compute(grid, 0.0, _params(contour_depth_m=2.0, simplify_m=0.0)).lines[0]
    assert np.mean(two[:, 0]) == pytest.approx(np.mean(one[:, 0]) + 10.0)


def test_no_data_cuts_the_line():
    grid = _slope_grid(slope=0.1)
    grid.depth[90:110, :] = np.nan            # a band without data across the line
    contour = dc.compute(grid, 0.0, _params(simplify_m=0.0, min_length_m=0.0))
    assert len(contour.lines) == 2
    for line in contour.lines:
        assert not np.any((line[:, 1] > -10.0 + 1.0) & (line[:, 1] < 10.0 - 1.0))


def test_a_level_outside_the_grid_gives_no_line():
    grid = _slope_grid(slope=0.1)           # depth -10 .. 10 m
    contour = dc.compute(grid, -20.0, _params())
    assert contour.lines == () and contour.points == 0 and contour.segments == 0


def test_a_short_piece_is_dropped():
    depth = np.full((101, 101), 5.0)
    depth[48:53, 48:53] = 0.0               # a 4 m shoal: a ring about 13 m round at 1 m
    grid = dc.DepthGrid(depth, 0.0, 0.0, 1.0)
    assert dc.compute(grid, 0.0, _params(min_length_m=0.0)).lines
    assert dc.compute(grid, 0.0, _params(min_length_m=20.0)).lines == ()


def test_a_bad_grid_is_refused():
    with pytest.raises(ValueError):
        dc.DepthGrid(np.zeros((1, 5)), 0.0, 0.0, 1.0)
    with pytest.raises(ValueError):
        dc.DepthGrid(np.zeros((5, 5)), 0.0, 0.0, 0.0)


# -- simplifying and the marker's points -------------------------------------------------------

def test_simplify_keeps_the_ends_of_a_straight_line_only():
    line = np.column_stack([np.linspace(0.0, 100.0, 101), np.zeros(101)])
    out = dc.simplify(line, 1.0)
    assert out.tolist() == [[0.0, 0.0], [100.0, 0.0]]
    assert len(dc.simplify(line, 0.0)) == 101


def test_simplify_moves_no_point_more_than_the_tolerance():
    t = np.linspace(0.0, 2.0 * math.pi, 400)
    line = np.column_stack([100.0 * np.cos(t), 100.0 * np.sin(t)])    # a closed ring
    line[-1] = line[0]
    out = dc.simplify(line, 2.0)
    assert 8 < len(out) < 60
    assert out[0].tolist() == out[-1].tolist()
    # every original point is within the tolerance of the simplified polyline
    a, b = out[:-1], out[1:]
    for p in line:
        ab = b - a
        t_ = np.clip(np.einsum('ij,ij->i', p - a, ab) / np.einsum('ij,ij->i', ab, ab), 0, 1)
        nearest = a + t_[:, None] * ab
        assert np.min(np.hypot(*(nearest - p).T)) <= 2.0 + 1e-9


def test_length():
    assert dc.length_m(np.array([[0.0, 0.0], [3.0, 4.0], [3.0, 10.0]])) == pytest.approx(11.0)
    assert dc.length_m(np.array([[1.0, 1.0]])) == 0.0


def test_line_list_pairs_every_segment_and_keeps_the_pieces_apart():
    a = np.array([[0.0, 0.0], [1.0, 0.0], [2.0, 0.0]])
    b = np.array([[10.0, 10.0], [10.0, 11.0]])
    points = dc.line_list([a, b])
    assert points.tolist() == [[0.0, 0.0], [1.0, 0.0], [1.0, 0.0], [2.0, 0.0],
                               [10.0, 10.0], [10.0, 11.0]]
    assert dc.line_list([]).shape == (0, 2)


def test_compute_reports_counts_and_time():
    ticks = iter([10.0, 10.25])
    contour = dc.compute(_slope_grid(), 0.0, _params(), clock=lambda: next(ticks))
    assert contour.seconds == pytest.approx(0.25)
    assert contour.raw_points == 201 and contour.points == 2 and contour.segments == 1
    assert (contour.tide_m, contour.contour_depth_m, contour.level_m) == (0.0, 1.0, 1.0)


# -- when to compute again ---------------------------------------------------------------------

def test_nothing_before_the_first_tide_then_at_once():
    policy = dc.RecomputePolicy(_params())
    assert policy.due(0.0, None) is None
    assert policy.due(0.0, float('nan')) is None
    assert policy.due(0.0, 1.0) == dc.REASON_FIRST


def test_the_tide_must_move_the_threshold():
    policy = dc.RecomputePolicy(_params(min_tide_change_m=0.05, min_period_s=1.0,
                                        max_period_s=30.0))
    policy.done(0.0, 1.0)
    assert policy.due(5.0, 1.04) is None
    assert policy.due(5.0, 1.05) == dc.REASON_TIDE
    assert policy.due(5.0, 0.95) == dc.REASON_TIDE        # a falling tide too


def test_not_sooner_than_the_minimum_period_but_a_jump_soon_after():
    policy = dc.RecomputePolicy(_params(min_period_s=1.0))
    policy.done(0.0, 1.0)
    assert policy.due(0.5, 3.0) is None                    # a reset's jump, too soon
    assert policy.due(1.0, 3.0) == dc.REASON_TIDE          # ... drawn as soon as allowed


def test_the_maximum_period_republishes_a_still_tide():
    policy = dc.RecomputePolicy(_params(max_period_s=30.0))
    policy.done(0.0, 1.0)
    assert policy.due(29.9, 1.0) is None
    assert policy.due(30.0, 1.0) == dc.REASON_PERIOD
    policy.done(30.0, 1.0)
    assert policy.due(31.0, 1.0) is None


def test_a_parameter_change_is_drawn_at_once_and_disabled_is_never():
    policy = dc.RecomputePolicy(_params())
    policy.done(0.0, 1.0)
    policy.invalidate()
    assert policy.due(0.1, 1.0) == dc.REASON_PARAMETERS
    policy.done(0.1, 1.0)
    assert policy.due(0.2, 1.0) is None
    policy.params = _params(enabled=False)
    assert policy.due(100.0, 3.0) is None


# -- the frame: a UTM GeoTIFF into demo_survey metres ------------------------------------------

def _utm_to_local(origin, easting, northing):
    """Return the demo_survey east/north of a UTM 19N point (through lat/lon and ENU)."""
    utm = osr.SpatialReference()
    utm.ImportFromEPSG(32619)
    wgs = osr.SpatialReference()
    wgs.SetWellKnownGeogCS('WGS84')
    wgs.SetAxisMappingStrategy(osr.OAMS_TRADITIONAL_GIS_ORDER)
    utm.SetAxisMappingStrategy(osr.OAMS_TRADITIONAL_GIS_ORDER)
    lon, lat, _ = osr.CoordinateTransformation(utm, wgs).TransformPoint(easting, northing)
    # invert demo_cube.local_to_lat_lon: ECEF difference rotated into the origin's ENU
    ox, oy, oz = demo_cube.to_ecef(origin[0], origin[1], 0.0)
    px, py, pz = demo_cube.to_ecef(lat, lon, 0.0)
    la, lo = math.radians(origin[0]), math.radians(origin[1])
    d = (px - ox, py - oy, pz - oz)
    east = -math.sin(lo) * d[0] + math.cos(lo) * d[1]
    north = (-math.sin(la) * math.cos(lo) * d[0] - math.sin(la) * math.sin(lo) * d[1]
             + math.cos(la) * d[2])
    return east, north


@needs_gdal
def test_a_utm_grid_lands_in_demo_survey_metres(tmp_path):
    # the demo's site: UTM 19N, about 1.2 degrees of grid convergence, so a north-south line
    # of the UTM grid is NOT north-south in demo_survey; a plain UTM offset would be ~20 m off
    gdal.UseExceptions()
    origin = (43.0737, -70.7050)
    e0, n0 = 359000.0, 4772500.0       # the north-west corner, about 2 km from the origin
    cols, rows, cell = 2000, 2000, 2.0
    path = str(tmp_path / 'utm.tif')
    ds = gdal.GetDriverByName('GTiff').Create(path, cols, rows, 1, gdal.GDT_Float32)
    ds.SetGeoTransform((e0, cell, 0.0, n0, 0.0, -cell))
    srs = osr.SpatialReference()
    srs.ImportFromEPSG(32619)
    ds.SetProjection(srs.ExportToWkt())
    # depth grows 1 m per 100 m of UTM easting; 1 m of water at easting e_line
    eastings = e0 + (np.arange(cols) + 0.5) * cell
    e_line = 361400.0                  # about 200 m east of the origin
    depth = np.tile(1.0 + (eastings - e_line) / 100.0, (rows, 1)).astype(np.float32)
    depth[:5, :5] = -9999.0
    band = ds.GetRasterBand(1)
    band.WriteArray(depth)
    band.SetNoDataValue(-9999.0)
    ds = None

    grid = dc.load_grid(path, origin[0], origin[1], 1000.0, 2.0)
    assert grid.depth.shape == (1000, 1000)
    # the cell centres are symmetric about the origin
    assert grid.x[0] == pytest.approx(-grid.x[-1]) and grid.y[0] == pytest.approx(-grid.y[-1])
    contour = dc.compute(grid, 0.0, _params(simplify_m=0.0, min_length_m=0.0))
    points = np.concatenate(contour.lines)
    assert len(points) > 100
    expected = [_utm_to_local(origin, e_line, n) for n in (n0 - 1300.0, n0 - 2000.0,
                                                           n0 - 2700.0)]
    assert all(abs(north) < 990.0 for _east, north in expected)
    # the contour is the UTM line e_line: compare at the norths of the expected points
    for east, north in expected:
        nearest = points[np.argmin(np.abs(points[:, 1] - north))]
        assert nearest[0] == pytest.approx(east, abs=0.5)
    # and it is tilted against demo_survey's north (the grid convergence)
    tilt = math.degrees(math.atan2(expected[0][0] - expected[2][0],
                                   expected[0][1] - expected[2][1]))
    assert abs(tilt) > 0.5


@needs_gdal
def test_a_grid_without_data_around_the_origin_is_refused(tmp_path):
    gdal.UseExceptions()
    path = str(tmp_path / 'far.tif')
    ds = gdal.GetDriverByName('GTiff').Create(path, 10, 10, 1, gdal.GDT_Float32)
    ds.SetGeoTransform((300000.0, 2.0, 0.0, 4700000.0, 0.0, -2.0))
    srs = osr.SpatialReference()
    srs.ImportFromEPSG(32619)
    ds.SetProjection(srs.ExportToWkt())
    ds.GetRasterBand(1).WriteArray(np.ones((10, 10), dtype=np.float32))
    ds = None
    with pytest.raises(ValueError, match='no data'):
        dc.load_grid(path, 43.0737, -70.7050, 500.0, 2.0)
    with pytest.raises(ValueError, match='cannot open'):
        dc.load_grid(str(tmp_path / 'missing.tif'), 43.0737, -70.7050, 500.0, 2.0)
