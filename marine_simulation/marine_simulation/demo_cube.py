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
The demo's one fused CUBE grid: its frame, its window and the node that builds it.

Every boat's ``detections_to_pointcloud`` publishes its soundings on ONE topic
(``SOUNDINGS_TOPIC``) and one ``cube_bathymetry`` (``CUBE_NODE``, in ``CUBE_NAMESPACE``)
fuses them into one surface: CUBE transforms each cloud from its own frame to ``earth``
through TF, so clouds from four boats in four map frames land on one grid, and where their
swaths overlap the estimate improves instead of four surfaces sitting on each other. The
grid is expressed in, and its window centred on, a FIXED frame ``SURVEY_FRAME``
(``earth -> demo_survey``), a level east-north-up frame at the centre of the target
area's bounding box at ellipsoid altitude 0, the convention ``mru_transform`` anchors every
``<boat>/map`` with (``MapFrame``: altitude 0, so ``map`` z is the WGS84 ellipsoid height).
It is published by a ``tf2_ros`` ``static_transform_publisher`` from numbers computed here
(:func:`survey_frame_transform`).

CUBE's ``grid`` output is a window of ``ca_window_radius_m`` around ``window_frame``
(``cube_bathymetry``'s vessel-centred collision-avoidance view; with ``window_frame`` set
to a static frame the window is fixed). The radius is the half extent of the target area's
bounding box plus ``window_margin_m`` (:func:`window_radius_m`), so the whole area is
published every ``grid_publish_interval`` seconds, which is what CAMP draws (one
``GridMap`` layer, see ``demo_support``) and the scorer folds in.

Nothing here imports Qt. ``launch`` and ``launch_ros`` are imported for the actions only.
"""

import math
from typing import List, Tuple

from launch.actions import LogInfo
from launch_ros.actions import LifecycleNode
from launch_ros.actions import LifecycleTransition
from launch_ros.actions import Node
from lifecycle_msgs.msg import Transition

from marine_simulation import survey_area

# The fixed frame the fused grid lives in and its window is centred on (earth -> this).
SURVEY_FRAME = 'demo_survey'
# Where the one CUBE runs; every boat's detections_to_pointcloud publishes into it.
CUBE_NAMESPACE = '/demo/mbes'
CUBE_NODE = 'cube_bathymetry'
CUBE_NODE_NAME = CUBE_NAMESPACE + '/' + CUBE_NODE
SOUNDINGS_TOPIC = CUBE_NAMESPACE + '/soundings'
GRID_TOPIC = CUBE_NAMESPACE + '/grid'
# cube_bathymetry's other GridMap output (~/tiles) and the scorer's (coverage_grid in the root
# namespace): CAMP makes a layer of every GridMap topic it sees, so these are hidden.
TILES_TOPIC = CUBE_NAMESPACE + '/tiles'
COVERAGE_GRID_TOPIC = '/coverage_grid'
# The one live coverage source CAMP would still list (it makes a layer per coverage_catalog
# it discovers); the demo does not use the tile path, so it is seeded switched off.
LIVE_SOURCE_NAMESPACE = CUBE_NAMESPACE + '/' + CUBE_NODE

DEFAULT_CELL_SIZE = 2.0            # metres; 1 m is 4 million cells per publish at 2 km
DEFAULT_WINDOW_MARGIN_M = 100.0    # beyond the target's bounding box, every side
DEFAULT_PUBLISH_INTERVAL = 0.5     # seconds between grid publishes (ping to CAMP < 1 s)
STATIC_TF_NODE_NAME = 'demo_survey_frame'

# WGS84
_A = 6378137.0
_F = 1.0 / 298.257223563
_E2 = _F * (2.0 - _F)


def to_ecef(lat_deg: float, lon_deg: float, altitude: float = 0.0) -> Tuple[float, float, float]:
    """Return the ECEF metres of a WGS84 position (degrees, metres above the ellipsoid)."""
    lat = math.radians(lat_deg)
    lon = math.radians(lon_deg)
    n = _A / math.sqrt(1.0 - _E2 * math.sin(lat) ** 2)
    return ((n + altitude) * math.cos(lat) * math.cos(lon),
            (n + altitude) * math.cos(lat) * math.sin(lon),
            (n * (1.0 - _E2) + altitude) * math.sin(lat))


def from_ecef(x: float, y: float, z: float) -> Tuple[float, float, float]:
    """Return (lat, lon, altitude) in degrees and metres of ECEF metres (iterative)."""
    lon = math.atan2(y, x)
    p = math.hypot(x, y)
    lat = math.atan2(z, p * (1.0 - _E2))
    for _ in range(10):
        n = _A / math.sqrt(1.0 - _E2 * math.sin(lat) ** 2)
        altitude = p / math.cos(lat) - n
        lat = math.atan2(z, p * (1.0 - _E2 * n / (n + altitude)))
    n = _A / math.sqrt(1.0 - _E2 * math.sin(lat) ** 2)
    altitude = p / math.cos(lat) - n
    return math.degrees(lat), math.degrees(lon), altitude


def enu_quaternion(lat_deg: float, lon_deg: float) -> Tuple[float, float, float, float]:
    """
    Return (qx, qy, qz, qw) rotating ECEF into a level east-north-up frame at a position.

    The columns of the rotation (child axes in the parent, what a TF ``earth -> enu``
    transform carries) are east ``(-sin lon, cos lon, 0)``, north
    ``(-sin lat cos lon, -sin lat sin lon, cos lat)`` and up
    ``(cos lat cos lon, cos lat sin lon, sin lat)``.
    """
    lat = math.radians(lat_deg)
    lon = math.radians(lon_deg)
    east = (-math.sin(lon), math.cos(lon), 0.0)
    north = (-math.sin(lat) * math.cos(lon), -math.sin(lat) * math.sin(lon), math.cos(lat))
    up = (math.cos(lat) * math.cos(lon), math.cos(lat) * math.sin(lon), math.sin(lat))
    # rotation matrix with those columns, then the standard matrix -> quaternion
    m = [[east[0], north[0], up[0]],
         [east[1], north[1], up[1]],
         [east[2], north[2], up[2]]]
    trace = m[0][0] + m[1][1] + m[2][2]
    if trace > 0.0:
        s = math.sqrt(trace + 1.0) * 2.0
        qw = 0.25 * s
        qx = (m[2][1] - m[1][2]) / s
        qy = (m[0][2] - m[2][0]) / s
        qz = (m[1][0] - m[0][1]) / s
    elif m[0][0] > m[1][1] and m[0][0] > m[2][2]:
        s = math.sqrt(1.0 + m[0][0] - m[1][1] - m[2][2]) * 2.0
        qw = (m[2][1] - m[1][2]) / s
        qx = 0.25 * s
        qy = (m[0][1] + m[1][0]) / s
        qz = (m[0][2] + m[2][0]) / s
    elif m[1][1] > m[2][2]:
        s = math.sqrt(1.0 + m[1][1] - m[0][0] - m[2][2]) * 2.0
        qw = (m[0][2] - m[2][0]) / s
        qx = (m[0][1] + m[1][0]) / s
        qy = 0.25 * s
        qz = (m[1][2] + m[2][1]) / s
    else:
        s = math.sqrt(1.0 + m[2][2] - m[0][0] - m[1][1]) * 2.0
        qw = (m[1][0] - m[0][1]) / s
        qx = (m[0][2] + m[2][0]) / s
        qy = (m[1][2] + m[2][1]) / s
        qz = 0.25 * s
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    return (qx / norm, qy / norm, qz / norm, qw / norm)


def rotate(q: Tuple[float, float, float, float],
           v: Tuple[float, float, float]) -> Tuple[float, float, float]:
    """Return ``v`` rotated by the unit quaternion ``q`` (x, y, z, w)."""
    qx, qy, qz, qw = q
    vx, vy, vz = v
    # t = 2 * cross(q.xyz, v); v' = v + w * t + cross(q.xyz, t)
    tx = 2.0 * (qy * vz - qz * vy)
    ty = 2.0 * (qz * vx - qx * vz)
    tz = 2.0 * (qx * vy - qy * vx)
    return (vx + qw * tx + (qy * tz - qz * ty),
            vy + qw * ty + (qz * tx - qx * tz),
            vz + qw * tz + (qx * ty - qy * tx))


def survey_frame_transform(lat_deg: float, lon_deg: float) -> Tuple[float, ...]:
    """Return ``(x, y, z, qx, qy, qz, qw)`` of ``earth -> SURVEY_FRAME`` at a position."""
    return tuple(to_ecef(lat_deg, lon_deg, 0.0)) + enu_quaternion(lat_deg, lon_deg)


def local_to_lat_lon(lat_deg: float, lon_deg: float, east: float, north: float,
                     up: float = 0.0) -> Tuple[float, float, float]:
    """Return the WGS84 position of a point given in the ENU frame at ``lat``, ``lon``."""
    x, y, z = to_ecef(lat_deg, lon_deg, 0.0)
    dx, dy, dz = rotate(enu_quaternion(lat_deg, lon_deg), (east, north, up))
    return from_ecef(x + dx, y + dy, z + dz)


Bounds = Tuple[float, float, float, float]   # min_lat, min_lon, max_lat, max_lon


def target_bounds(target_file: str) -> Bounds:
    """
    Return the bounding box of every survey area in the CAMP target file.

    Raises ``ValueError`` (with the parser's reason) for a file that cannot be used.
    """
    try:
        areas = survey_area.load_survey_areas(target_file)
    except survey_area.SurveyAreaFileError as error:
        raise ValueError('the target area file cannot be used: %s' % error) from None
    points = [p for _label, polygon in areas for p in polygon]
    if not points:
        raise ValueError('the target area file %s holds no survey area' % target_file)
    lats = [p[0] for p in points]
    lons = [p[1] for p in points]
    return (min(lats), min(lons), max(lats), max(lons))


def centre(bounds: Bounds) -> Tuple[float, float]:
    """Return the (lat, lon) middle of a bounding box."""
    return ((bounds[0] + bounds[2]) / 2.0, (bounds[1] + bounds[3]) / 2.0)


def half_extents_m(bounds: Bounds) -> Tuple[float, float]:
    """Return the (north-south, east-west) half extents of a bounding box in metres."""
    lat_c = math.radians((bounds[0] + bounds[2]) / 2.0)
    metres_per_degree = 2.0 * math.pi * _A / 360.0
    ns = (bounds[2] - bounds[0]) * metres_per_degree / 2.0
    ew = (bounds[3] - bounds[1]) * metres_per_degree * math.cos(lat_c) / 2.0
    return (ns, ew)


def window_radius_m(bounds: Bounds, margin_m: float = DEFAULT_WINDOW_MARGIN_M) -> float:
    """
    Return the CUBE window half extent that covers the bounding box plus a margin.

    The window is square (``ca_window_radius_m`` on every side of the centre), so it is
    the larger half extent plus the margin, rounded up to a whole metre.
    """
    if not (math.isfinite(margin_m) and margin_m >= 0.0):
        raise ValueError('window_margin_m must be a finite number of metres >= 0, got %r'
                         % (margin_m,))
    return float(math.ceil(max(half_extents_m(bounds)) + margin_m))


def check_cell_size(cell_size: float) -> float:
    if not (math.isfinite(cell_size) and cell_size > 0.0):
        raise ValueError('cell_size must be a positive number of metres, got %r' % (cell_size,))
    return float(cell_size)


def check_publish_interval(seconds: float) -> float:
    if not (math.isfinite(seconds) and seconds > 0.0):
        raise ValueError('grid_publish_interval must be a positive number of seconds, got %r'
                         % (seconds,))
    return float(seconds)


def static_frame_arguments(lat_deg: float, lon_deg: float) -> List[str]:
    """Return the ``static_transform_publisher`` arguments of ``earth -> SURVEY_FRAME``."""
    x, y, z, qx, qy, qz, qw = survey_frame_transform(lat_deg, lon_deg)
    return ['--x', repr(x), '--y', repr(y), '--z', repr(z),
            '--qx', repr(qx), '--qy', repr(qy), '--qz', repr(qz), '--qw', repr(qw),
            '--frame-id', 'earth', '--child-frame-id', SURVEY_FRAME]


def static_frame_node(lat_deg: float, lon_deg: float) -> Node:
    """Return the static transform publisher of ``earth -> SURVEY_FRAME``."""
    return Node(package='tf2_ros', executable='static_transform_publisher',
                name=STATIC_TF_NODE_NAME, emulate_tty=True,
                arguments=static_frame_arguments(lat_deg, lon_deg))


def cube_parameters(radius_m: float, cell_size: float, publish_interval: float) -> dict:
    """Return the parameters of the one CUBE (the demo's own, beside the params file)."""
    return {
        'map_frame': SURVEY_FRAME,
        'window_frame': SURVEY_FRAME,
        # Only ever read to centre the window, which window_frame now does; set to the
        # same fixed frame so the fallback paths centre there too.
        'base_link_frame': SURVEY_FRAME,
        'ca_window_radius_m': float(radius_m),
        'cell_size': check_cell_size(cell_size),
        'grid_publish_interval': check_publish_interval(publish_interval),
    }


def cube_node(params_file: str, radius_m: float, cell_size: float,
              publish_interval: float) -> List:
    """
    Return the CUBE lifecycle node and its configure+activate transition.

    ``params_file`` is the demo's parameter file (``draft_dir`` and ``prior_store_dir``
    empty, which cannot be command line overrides); the demo's own values come after it.
    """
    node = LifecycleNode(
        package='cube_bathymetry', executable='cube_bathymetry_node', name=CUBE_NODE,
        namespace=CUBE_NAMESPACE, emulate_tty=True, respawn=True, respawn_delay=2,
        parameters=[params_file, cube_parameters(radius_m, cell_size, publish_interval)],
        remappings=[('soundings', SOUNDINGS_TOPIC), ('grid', GRID_TOPIC)])
    transition = LifecycleTransition(
        lifecycle_node_names=[CUBE_NODE_NAME],
        transition_ids=[Transition.TRANSITION_CONFIGURE, Transition.TRANSITION_ACTIVATE])
    return [node, transition]


def cube_actions(target_file: str, params_file: str, cell_size: float = DEFAULT_CELL_SIZE,
                 margin_m: float = DEFAULT_WINDOW_MARGIN_M,
                 publish_interval: float = DEFAULT_PUBLISH_INTERVAL) -> List:
    """
    Return the actions of the demo's CUBE group: the survey frame, then the CUBE.

    Raises ``ValueError`` when the target file cannot be used or a number is out of range.
    """
    bounds = target_bounds(target_file)
    lat, lon = centre(bounds)
    radius = window_radius_m(bounds, margin_m)
    cell = check_cell_size(cell_size)
    interval = check_publish_interval(publish_interval)
    cells = int(math.ceil(2.0 * radius / cell))
    return [LogInfo(msg='fused CUBE grid: frame %s at %.6f, %.6f; window %.0f m each way '
                        '(%d x %d cells of %g m, from %s plus %g m); a grid every %g s'
                        % (SURVEY_FRAME, lat, lon, radius, cells, cells, cell, target_file,
                           margin_m, interval)),
            static_frame_node(lat, lon),
            *cube_node(params_file, radius, cell, interval)]
