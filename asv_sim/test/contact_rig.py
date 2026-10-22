"""Shared rig of the bumper-boat and soft-grounding tests.

The demo model straight from ``config/demo.yaml`` (prop drive, Nomoto yaw,
sideslip, the 35 m by 15 m hull), boats stepped by hand with throttle and
rudder, charted objects around the rig origin, and synthetic shoals: a
GeoTIFF whose depth falls linearly with the distance east, from 10 m of
water to dry land, at a chosen slope.
"""

import math
import pathlib

from asv_sim import charts
from asv_sim import collision
from asv_sim import dynamics
from asv_sim import model
import numpy as np
from osgeo import gdal
from osgeo import osr
from rclpy.parameter import Parameter
from rclpy.time import Time
import synthetic_grid
import yaml

CONFIG = pathlib.Path(__file__).resolve().parents[1] / 'config'
DT = 1.0 / 30.0      # the demo's update_rate

# The shoal grids: the bottom is dry (depth 0) at SHOAL_EAST and deepens
# westwards at the slope, to at most 10 m; east of SHOAL_EAST it rises to
# land (-2 m at most).
SHOAL_EAST = 300.0
SHOAL_CELL = 1.0
SHOAL_HALF = 500.0


def demo_parameters():
    """Return the ``asv_sim`` parameters of ``config/demo.yaml``."""
    return yaml.safe_load(
        (CONFIG / 'demo.yaml').read_text())['asv_sim']['ros__parameters']


def demo_overrides(name='demo'):
    """Return ``Parameter`` overrides that give model ``name`` the demo's values."""
    prefix = 'models.demo.'
    return [Parameter('models.%s.%s' % (name, key[len(prefix):]), value=value)
            for key, value in demo_parameters().items()
            if key.startswith(prefix)]


def demo_collision_parameters():
    """Return the ``collision.*`` values of ``config/demo.yaml`` (no prefix)."""
    prefix = 'collision.'
    return {key[len(prefix):]: value
            for key, value in demo_parameters().items()
            if key.startswith(prefix)}


def ns(seconds):
    return Time(nanoseconds=int(round(seconds * 1e9)))


class Log:
    """Stand-in for a logger: keeps (level, message) pairs."""

    def __init__(self):
        self.records = []

    def info(self, message):
        self.records.append(('info', message))

    def warning(self, message):
        self.records.append(('warning', message))

    def error(self, message):
        self.records.append(('error', message))

    def at(self, level):
        return [m for lv, m in self.records if lv == level]


class Still:
    """Environment stand-in: a settable tide, no current, flat calm."""

    def __init__(self, level=0.0):
        self.level = level

    def getTide(self, timestamp):  # noqa: N802
        return self.level

    def getCurrent(self, lat, lon, apply_noise):  # noqa: N802
        return None

    def getWaves(self, timestamp):  # noqa: N802
        return {'heave': 0.0, 'roll': 0.0, 'pitch': 0.0}

    def getEllipsoidalAltitude(self, timestamp):  # noqa: N802
        return 0.0


class Rig:
    """Boats around an origin, stepped by hand at the demo's 30 Hz.

    :param origin: ``(lat, lon)`` in degrees.
    :param grid: A ``BathyGrid`` or ``None``.
    :param primitives: Charted-object primitives in metres east/north of the
        origin, or ``None``.
    :param settings: Attributes set on the ``Collisions`` after it is built
        (``boat_restitution`` and the like).
    """

    def __init__(self, models, origin, grid=None, primitives=None, tide=0.0,
                 boats=True, settings=None):
        self.models = models
        self.lat0, self.lon0 = origin
        self.log = Log()
        self.events = []
        objects = None
        if primitives is not None:
            project = charts.make_projection(self.lon0, self.lat0)
            objects = collision.ChartedObjectSource(primitives, project)
        self.collisions = collision.Collisions(
            grid=grid, boats=boats, emit=self.events.append, logger=self.log,
            objects=objects)
        for key, value in (settings or {}).items():
            if not hasattr(self.collisions, key):
                raise AttributeError(key)
            setattr(self.collisions, key, value)
        self.env = Still(tide)
        self.boats = {}
        self.t = 0.0

    def add(self, name, east, north, heading, mdl=None):
        d = dynamics.Dynamics(
            mdl or self.models, self.env, name=name, logger=self.log,
            contact=self.collisions)
        self.collisions.register(d)
        self.place(d, east, north, heading)
        self.boats[name] = d
        return d

    def place(self, d, east, north, heading):
        lat, lon = collision.move_en(
            math.radians(self.lat0), math.radians(self.lon0), east, north)
        d.set(math.degrees(lat), math.degrees(lon), heading)
        d.last_update = None
        # The first update only starts the clock; give it now.
        d.update(0.0, 0.0, ns(self.t), apply_noise=False)

    def en(self, d):
        return collision.offset_en(
            math.radians(self.lat0), math.radians(self.lon0),
            d.latitude, d.longitude)

    def step(self, commands, dt=DT):
        """One update of every boat; ``commands``: name -> (throttle, rudder)."""
        self.t += dt
        for name, d in self.boats.items():
            throttle, rudder = commands.get(name, (0.0, 0.0))
            d.update(throttle, rudder, ns(self.t), apply_noise=False)

    def run(self, seconds, commands, dt=DT, watch=None):
        for _ in range(int(round(seconds / dt))):
            self.step(commands, dt)
            if watch is not None:
                watch()


def launch(d, speed):
    """Give a boat a steady straight run at ``speed`` (surge, m/s)."""
    d.speed = speed
    d.sway = 0.0
    d.yaw_rate = 0.0
    d.nomoto_yaw_rate = 0.0


def world_velocity(d):
    """Return the boat's water-relative velocity (east, north), m/s."""
    s, c = math.sin(d.heading), math.cos(d.heading)
    return (d.speed * s + d.sway * c, d.speed * c - d.sway * s)


def hull_inertia(mdl):
    """Return the yaw moment of inertia the contact model uses (a hull rectangle)."""
    return mdl.mass * (mdl.length ** 2 + mdl.beam ** 2) / 12.0


def kinetic_energy(d, spin=True):
    vx, vy = world_velocity(d)
    energy = 0.5 * d.model.mass * (vx * vx + vy * vy)
    if spin:
        energy += 0.5 * hull_inertia(d.model) * d.nomoto_yaw_rate ** 2
    return energy


def overlap(a, b):
    """Return the capsule overlap in metres of two ``Dynamics`` (0: none)."""
    east, north = collision.offset_en(
        a.latitude, a.longitude, b.latitude, b.longitude)
    hit = collision.capsule_penetration(
        collision.capsule_axis((0.0, 0.0), a.heading, a.model.length,
                               a.model.beam),
        collision.capsule_axis((east, north), b.heading, b.model.length,
                               b.model.beam))
    return 0.0 if hit is None else hit[0]


def pier(x0, y0, x1, y1, radius=1.0, klass='SLCONS'):
    return charts.Primitive(klass, x0, y0, x1, y1, radius, None)


def write_shoal(path, slope):
    """Write a shoal grid (UTM 19N) to ``path``; return its origin (lat, lon)."""
    gdal.UseExceptions()
    geographic = osr.SpatialReference()
    geographic.SetWellKnownGeogCS('WGS84')
    geographic.SetAxisMappingStrategy(osr.OAMS_TRADITIONAL_GIS_ORDER)
    utm = osr.SpatialReference()
    utm.ImportFromEPSG(32619)
    utm.SetAxisMappingStrategy(osr.OAMS_TRADITIONAL_GIS_ORDER)
    forward = osr.CoordinateTransformation(geographic, utm)
    inverse = osr.CoordinateTransformation(utm, geographic)
    x0, y0 = forward.TransformPoint(synthetic_grid.LON0, synthetic_grid.LAT0)[:2]
    x0 = math.floor(x0 / SHOAL_CELL) * SHOAL_CELL
    y0 = math.floor(y0 / SHOAL_CELL) * SHOAL_CELL
    lon, lat = inverse.TransformPoint(x0, y0)[:2]

    count = int(2 * SHOAL_HALF / SHOAL_CELL)
    east = SHOAL_CELL * (np.arange(count) + 0.5) - SHOAL_HALF
    north = SHOAL_HALF - SHOAL_CELL * (np.arange(count) + 0.5)
    e, _ = np.meshgrid(east, north)
    data = np.clip(-slope * (e - SHOAL_EAST), -2.0, 10.0).astype(np.float32)

    dataset = gdal.GetDriverByName('GTiff').Create(
        path, count, count, 1, gdal.GDT_Float32)
    dataset.SetGeoTransform(
        (x0 - SHOAL_HALF, SHOAL_CELL, 0.0, y0 + SHOAL_HALF, 0.0, -SHOAL_CELL))
    dataset.SetProjection(utm.ExportToWkt())
    band = dataset.GetRasterBand(1)
    band.SetNoDataValue(-9999.0)
    band.WriteArray(data)
    dataset.FlushCache()
    return lat, lon


def make_model(node, name='demo'):
    return model.Model(name, node)
