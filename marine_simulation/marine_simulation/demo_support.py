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
Shared helpers of the demo: CAMP's settings, the one-demo lock, the scorer's parameters.

The launch manager's starter (``scripts/demo_manager.py``) and the launch files its groups run
(``demo_camp_launch.py``, ``demo_target_area_launch.py``, ``demo_cube_launch.py``,
``demo_layout_launch.py``) import this module; nothing is loaded by file path. Everything that
can be checked without a launch context is a plain module-level function so it can be unit
tested.

The boat names come from the roster only (``marine_simulation.roster``); the scorer parameters
are generated from it at start, so no boat name is copied into a second file. CAMP shows the
one fused bathymetry grid (``marine_simulation.demo_cube``) as one ``GridMap`` layer seeded
from the profile; nothing per boat is seeded.
"""

import fcntl
import math
import os
import re
import shutil
import socket
import stat
import struct
import subprocess
import time
from typing import Dict, List, Optional, Sequence, Tuple

from ament_index_python.packages import get_package_prefix
from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
from launch.actions import ExecuteProcess
from launch.actions import LogInfo
from launch.actions import RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from marine_simulation import demo_cube
from marine_simulation import depth_contour
import yaml

# Where a launch keeps what it generates. It is rebuilt from nothing on every
# start so a previous session can never leave the next one in a different state.
STATE_PARTS = ('.local', 'state', 'marine_simulation_demo')
SETTINGS_ROOT_NAME = 'xdg_config'
CACHE_DIR_NAME = 'live_tile_cache'
# QSettings names CAMP sets in main.cpp: <root>/<organisation>/<application>.conf.
CAMP_ORGANISATION = 'UNH-CCOMJHC'
CAMP_APPLICATION = 'CCOMAutonomousMissionPlanner'
# Dropped into the settings root when this launch creates it. A directory that
# exists without it is somebody else's and is never deleted.
ROOT_MARKER = '.marine_simulation_demo'

# CAMP keys a live coverage layer by its source namespace (read from a real CAMP settings
# file: live:%2F<namespace>, see live_layer_key). The demo's one CUBE still publishes the
# tile topics CAMP makes such a layer from; that layer is seeded switched off and hidden.
LIVE_SOURCE_NAMESPACE = demo_cube.LIVE_SOURCE_NAMESPACE

# The target-area publisher (issue #93) is a script of this package.
TARGET_AREA_EXECUTABLE = 'publish_survey_area.py'
TARGET_AREA_NODE_NAME = 'survey_area_publisher'
BOAT_KEEPER_EXECUTABLE = 'demo_boat_keeper.py'
BOAT_KEEPER_NODE_NAME = 'demo_boat_keeper'
# The default of the keeper's margin_m, repeated here for the launch argument's help text.
BOAT_KEEPER_MARGIN_M = 400.0

_EARTH_RADIUS = 6378137.0  # camp_map/map_view/web_mercator.cpp: earth_radius_at_equator


# --- CAMP settings profile ----------------------------------------------------------

def web_mercator(lat: float, lon: float) -> Tuple[float, float]:
    """Return CAMP's map (scene) coordinates for a WGS84 point, as ``geoToMap`` does."""
    x = math.radians(lon) * _EARTH_RADIUS
    y = math.asinh(math.tan(math.radians(lat))) * _EARTH_RADIUS
    return x, y


_NAMED_ESCAPES = {7: '\\a', 8: '\\b', 9: '\\t', 10: '\\n', 11: '\\v', 12: '\\f', 13: '\\r'}
_HEX_DIGITS = frozenset(b'0123456789abcdefABCDEF')


def qt_point_variant(x: float, y: float) -> str:
    """
    Return the value text QSettings writes to an INI file for a ``QPointF``.

    ``@Variant(`` plus the type id (26) and two big-endian doubles, escaped the way
    Qt's INI writer escapes them. Checked byte for byte against Qt 5.15's own output
    (``test_demo_support.py`` pins samples; 5000 random points matched when this was
    written). CAMP reads ``MainWindow/mapCenter`` and ``MapView/mapView/center`` with
    ``toPointF()``.
    """
    raw = struct.pack('>I', 26) + struct.pack('>dd', x, y)
    out = []
    after_escape = False  # a hex digit right after \x.. or \0 would be read into it
    for byte in raw:
        if byte == 0x5c:
            out.append('\\\\')
            after_escape = False
        elif byte == 0:
            out.append('\\0')
            after_escape = True
        elif byte == 0x22:
            out.append('\\"')
            after_escape = False
        elif byte in _NAMED_ESCAPES:
            out.append(_NAMED_ESCAPES[byte])
            after_escape = False
        elif byte < 0x20 or byte > 0x7e or (after_escape and byte in _HEX_DIGITS):
            out.append('\\x%x' % byte)
            after_escape = True
        else:
            out.append(chr(byte))
            after_escape = False
    text = '@Variant(' + ''.join(out) + ')'
    if any(c in text for c in ',;='):
        text = '"' + text + '"'
    return text


def qt_ini_string(text: str) -> str:
    """Return ``text`` as QSettings writes a string value into an INI file."""
    escaped = text.replace('\\', '\\\\').replace('"', '\\"')
    if any(c in text for c in ',;=') or text != text.strip() or not text:
        return '"%s"' % escaped
    return escaped


def parse_profile(text: str) -> Dict[str, List[str]]:
    """Split a CAMP settings file into ``{section: [raw "key=value" lines]}``."""
    sections: Dict[str, List[str]] = {}
    current = None
    for number, line in enumerate(text.splitlines(), 1):
        stripped = line.strip()
        if not stripped or stripped.startswith(';'):
            continue
        if stripped.startswith('['):
            if not stripped.endswith(']') or len(stripped) < 3:
                raise ValueError('settings profile line %d: bad section %r' % (number, line))
            current = stripped[1:-1]
            sections.setdefault(current, [])
        elif current is None or '=' not in stripped:
            raise ValueError('settings profile line %d: expected key=value inside a '
                             'section, got %r' % (number, line))
        else:
            sections[current].append(stripped)
    return sections


def live_layer_key(namespace: str) -> str:
    """Return the ``MapItem`` group name of the live coverage layer of a CUBE namespace."""
    # CAMP: "live:" + percent-encoded namespace, then QSettings percent-encodes the
    # result again (':' becomes %3A and each '%' becomes %25).
    inner = 'live:' + namespace.replace('/', '%2F')
    return inner.replace('%', '%25').replace(':', '%3A')


def grid_layer_key(topic: str) -> str:
    """
    Return the ``MapItem`` group name of the layer CAMP makes of a ``GridMap`` topic.

    CAMP (``GridManager``) makes one ``GridMap`` layer per ``grid_map_msgs/GridMap`` topic it
    discovers, named by the topic under the top-level ``CAMP`` item's ``Layers`` list, and
    reads its settings under ``MapItem/<itemID>`` with ``itemID`` = ``CAMP/Layers/`` + the
    topic (``map_item.cpp``). QSettings treats ``/`` as a group separator and collapses the
    double slash of a topic's leading ``/``, so in the INI the key is ``CAMP``, ``Layers`` and
    the topic's path parts joined with backslashes.
    """
    if not topic.startswith('/'):
        raise ValueError('a GridMap topic must be fully qualified, got %r' % topic)
    return 'CAMP\\Layers' + topic.replace('/', '\\')


# The template section holding what the fused grid's layer is seeded with; it is not a CAMP
# section (it is removed from the profile and written into that layer's ``MapItem`` group).
GRID_LAYER_SECTION = 'BathymetryGridLayer'
# The keys CAMP's ``GridMap::readSettings`` reads that the demo seeds: the palette and the
# colormap range (``manual`` needs both bounds, else CAMP falls back to its data-driven auto
# range), and the bathymetry render mode's keys (``bathymetry_render.h``: the composite of
# the elevation and uncertainty layers, quality against the survey standard, hill shade).
COLOUR_LAYER_KEYS = ('colormap', 'range_mode', 'range_min', 'range_max',
                     'render_mode', 'colour_layer', 'quality_layer', 'water_surface',
                     'quality_ramp_kind', 'quality_a', 'quality_b', 'quality_multiple',
                     'quality_lo', 'quality_hi', 'grey_end', 'alpha_floor', 'hillshade',
                     'hillshade_azimuth', 'hillshade_altitude', 'hillshade_exaggeration',
                     'shade_min')
# Numeric render-mode keys and the range each must lie in (CAMP clamps or falls back on its
# side; a value outside is a mistake in the template, refused here where it is read).
_RENDER_NUMBERS = {'water_surface': (None, None), 'quality_a': (0.0, None),
                   'quality_b': (0.0, None), 'quality_multiple': (1.0, None),
                   'quality_lo': (0.0, None), 'quality_hi': (0.0, None),
                   'grey_end': (1.0, None), 'alpha_floor': (0.0, 1.0),
                   'hillshade_azimuth': (None, None), 'hillshade_altitude': (1.0, 90.0),
                   'hillshade_exaggeration': (0.0, None), 'shade_min': (0.0, 1.0)}
# GridMap topics CAMP would also make a layer of, hidden so one grid shows (demo_cube).
HIDDEN_GRID_TOPICS = (demo_cube.TILES_TOPIC, demo_cube.COVERAGE_GRID_TOPIC)
# CAMP's AIS layer (camp mainwindow.cpp: ``camp::map::Layer(topLevelLayers(), "AIS")``, not
# removable; every marine_ais_msgs/AISContact topic CAMP sees is drawn under it). Its settings
# group is its itemID, ``CAMP/Layers/AIS`` (map.cpp: the top-level item ``CAMP``, its
# ``Layers`` list), so in the INI the key is the three parts joined with backslashes; checked
# against what a private, offscreen CAMP writes when it quits (2026-10-22: ``opacity`` and
# ``visible`` under exactly this group, read back on the next start). The demo's simulated
# AIS (``demo_ais``) reports every boat to the others, which CAMP would draw as a second marker
# on top of each boat, moved every report: hidden by default, ``camp_hide_ais:=false`` on
# ``demo_camp_launch.py`` shows it again.
AIS_LAYER_KEY = 'CAMP\\Layers\\AIS'
CAMP_HIDE_AIS = True
# The depth contour's marker topic (scripts/demo_depth_contour.py): CAMP's MarkersManager makes
# one ``Markers`` layer per MarkerArray topic it discovers, named by the topic directly under
# the layer list (camp_map ros/markers), so its settings group is the same as a GridMap
# topic's (``grid_layer_key``). Written visible: the template's default_visible=false would
# hide it. Its namespace and marker are children of that layer and follow it.
SHOWN_MARKER_TOPICS = (depth_contour.TOPIC,)


def colour_layer_defaults(lines: Sequence[str], section: str = GRID_LAYER_SECTION) -> List[str]:
    """
    Return the validated ``key=value`` lines of the template's colour-layer section.

    Raises ``ValueError`` for a key CAMP does not read, a ``range_mode`` other than ``auto`` or
    ``manual``, a ``manual`` range without two finite bounds in order, or a repeated key.
    """
    values: Dict[str, str] = {}
    for line in lines:
        key, value = (part.strip() for part in line.split('=', 1))
        if key not in COLOUR_LAYER_KEYS:
            raise ValueError('[%s]: %r is not a layer colour key CAMP reads (%s)'
                             % (section, key, ', '.join(COLOUR_LAYER_KEYS)))
        if key in values:
            raise ValueError('[%s]: %s is set twice' % (section, key))
        values[key] = value
    mode = values.get('range_mode', 'auto')
    if mode not in ('auto', 'manual'):
        raise ValueError("[%s]: range_mode must be 'auto' or 'manual', got %r"
                         % (section, mode))
    if mode == 'manual':
        try:
            low, high = float(values['range_min']), float(values['range_max'])
        except (KeyError, ValueError):
            raise ValueError('[%s]: a manual range needs range_min and range_max numbers'
                             % section)
        if not (math.isfinite(low) and math.isfinite(high) and low < high):
            raise ValueError('[%s]: range_min %r must be below range_max %r, both finite'
                             % (section, low, high))
    _check_render_mode(values, section)
    if 'colormap' in values and not values['colormap']:
        raise ValueError('[%s]: colormap is empty' % section)
    return ['%s=%s' % (key, values[key]) for key in COLOUR_LAYER_KEYS if key in values]


# What CAMP writes about its own window and map when it closes (mainwindow.cpp, camp#90), and
# what the demo keeps from one start to the next. Everything else (layers, sources) comes
# from the template every start.
SAVED_WINDOW_KEYS = ('geometry', 'state')
SAVED_VIEW_KEYS = ('mapCenter', 'mapScale')
# A comment line in a profile whose view was generated, not saved by CAMP. QSettings drops
# comments when CAMP closes and rewrites the file, so the marker survives only if CAMP never
# got to save (killed, crashed): that generated view must not be read back as CAMP's own.
GENERATED_VIEW_MARKER = '; marine_simulation: the map view below was generated, not saved by CAMP.'


def _key_of(line: str) -> str:
    return line.split('=', 1)[0].strip()


def carry_over(saved_text: str) -> Dict[str, List[str]]:
    """
    Return the part of a settings file CAMP wrote that the next start keeps.

    ``{'MainWindow': [raw lines of geometry, state, mapCenter, mapScale that are present],
    'MapView': [every raw line of that section]}``, with the empty ones left out. The lines
    are kept exactly as CAMP wrote them (``geometry`` is a Qt-escaped byte array that must not
    be re-encoded). The view is kept only whole: a ``mapCenter`` without a ``mapScale``, or the
    reverse, is dropped (together with ``[MapView]``), so the start falls back to the fitted view.
    Raises ValueError when the text is not a settings file.
    """
    sections = parse_profile(saved_text)
    window = sections.get('MainWindow', [])
    kept: Dict[str, List[str]] = {}
    lines = [line for line in window if _key_of(line) in SAVED_WINDOW_KEYS]
    view = [line for line in window if _key_of(line) in SAVED_VIEW_KEYS]
    generated = GENERATED_VIEW_MARKER in saved_text.splitlines()
    if not generated and _usable_view(view):
        lines.extend(view)
        if sections.get('MapView'):
            kept['MapView'] = list(sections['MapView'])
    if lines:
        kept['MainWindow'] = lines
    return kept


def _usable_view(lines: Sequence[str]) -> bool:
    """Return True for a centre and a finite, positive scale (CAMP ignores a scale <= 0)."""
    values = {_key_of(line): line.split('=', 1)[1].strip() for line in lines}
    if set(values) != set(SAVED_VIEW_KEYS) or not values['mapCenter']:
        return False
    try:
        scale = float(values['mapScale'])
    except ValueError:
        return False
    return math.isfinite(scale) and scale > 0.0


def has_saved_view(saved: Optional[Dict[str, List[str]]]) -> bool:
    """Return True when ``saved`` (from ``carry_over``) holds a whole map view."""
    window = (saved or {}).get('MainWindow', [])
    return _usable_view([line for line in window if _key_of(line) in SAVED_VIEW_KEYS])


def _check_render_mode(values: Dict[str, str], section: str) -> None:
    """Refuse a render-mode key CAMP would clamp, ignore or fall back from."""
    mode = values.get('render_mode', 'plain')
    if mode not in ('plain', 'bathymetry'):
        raise ValueError("[%s]: render_mode must be 'plain' or 'bathymetry', got %r"
                         % (section, mode))
    kind = values.get('quality_ramp_kind', 'standard')
    if kind not in ('standard', 'manual'):
        raise ValueError("[%s]: quality_ramp_kind must be 'standard' or 'manual', got %r"
                         % (section, kind))
    numbers: Dict[str, float] = {}
    for key, (low, high) in _RENDER_NUMBERS.items():
        if key not in values:
            continue
        try:
            number = float(values[key])
        except ValueError:
            raise ValueError('[%s]: %s must be a number, got %r' % (section, key, values[key]))
        if not math.isfinite(number) or (low is not None and number < low) or \
                (high is not None and number > high):
            raise ValueError('[%s]: %s = %r is outside what CAMP accepts'
                             % (section, key, values[key]))
        numbers[key] = number
    if kind == 'manual':
        if 'quality_lo' not in numbers or 'quality_hi' not in numbers:
            raise ValueError('[%s]: a manual quality ramp needs quality_lo and quality_hi'
                             % section)
        if not numbers['quality_hi'] > numbers['quality_lo']:
            raise ValueError('[%s]: quality_hi must be above quality_lo' % section)
    elif numbers.get('quality_a', 0.5) == 0.0 and numbers.get('quality_b', 0.013) == 0.0:
        raise ValueError('[%s]: a standard with a = b = 0 allows no uncertainty at all'
                         % section)
    if values.get('hillshade', 'true') not in ('true', 'false'):
        raise ValueError("[%s]: hillshade must be 'true' or 'false', got %r"
                         % (section, values['hillshade']))
    for key in ('colour_layer', 'quality_layer'):
        if key in values and not values[key]:
            raise ValueError('[%s]: %s is empty' % (section, key))
    if mode == 'bathymetry' and values.get('range_mode', 'auto') != 'manual':
        raise ValueError('[%s]: the bathymetry render mode needs a manual range, or the '
                         'colours shift as the survey grows' % section)


def build_profile(template: str, boats: Sequence, view_lat: Optional[float] = None,
                  view_lon: Optional[float] = None, view_scale: Optional[float] = None,
                  tile_cache_dir: Optional[str] = None,
                  saved: Optional[Dict[str, List[str]]] = None,
                  hide_ais: bool = CAMP_HIDE_AIS) -> str:
    """
    Return the settings file CAMP starts from.

    ``template`` holds the fixed part (background maps) and, in its ``[BathymetryGridLayer]``
    section, the colormap and fixed range of the one fused grid's layer; this adds the map
    view, that layer (visible, seeded with those; CAMP makes the layer itself from the
    ``/demo/mbes/grid`` topic, the settings only wait for it), the other GridMap layers CAMP
    would make hidden (``HIDDEN_GRID_TOPICS``), the depth contour's marker layer visible
    (``SHOWN_MARKER_TOPICS``) and the CUBE's live coverage layer switched off
    and hidden (the demo does not use the tile path); the template's ``[RosLayers]``
    ``default_visible=false`` makes every OTHER discovered layer start hidden too, so what shows
    is predefined here, not by what happens to be published. Nothing is seeded per boat. Everything
    else CAMP would restore (chart lists, vector layers) is left out on purpose, so a fresh
    profile shows exactly these layers and nothing else.

    ``saved`` (``carry_over`` of the file CAMP wrote last time) is the exception: its window
    geometry and state, and its map view when it holds a whole one, are written back exactly as
    CAMP wrote them. Only without a saved view is the view generated from ``view_lat``,
    ``view_lon`` and ``view_scale`` (the first start on a computer).

    ``hide_ais`` writes CAMP's AIS layer (``AIS_LAYER_KEY``) hidden; False leaves it to CAMP's
    default, shown. The template must not set that layer's visibility itself (one place only).
    """
    saved = saved or {}
    keep_view = has_saved_view(saved)
    if not keep_view and not (view_scale is not None and view_scale > 0.0
                              and math.isfinite(view_scale)):
        raise ValueError('view_scale must be a positive number, got %r' % view_scale)
    sections = parse_profile(template)
    for forbidden in ('MainWindow', 'MapView', 'LiveTileCache'):
        if forbidden in sections:
            raise ValueError('the profile template must not set [%s]: the view is '
                             'generated from the view settings' % forbidden)
    if keep_view:
        sections['MainWindow'] = list(saved['MainWindow'])
        if saved.get('MapView'):
            sections['MapView'] = list(saved['MapView'])
    else:
        center = qt_point_variant(*web_mercator(view_lat, view_lon))
        scale = repr(float(view_scale))
        # MainWindow's deferred restore (mainwindow.cpp) runs after the map view's own
        # and wins; both are set to the same view so neither can disagree.
        sections['MainWindow'] = (list(saved.get('MainWindow', [])) +
                                  ['mapCenter=' + center, 'mapScale=' + scale])
        sections['MapView'] = [r'mapView\center=' + center, r'mapView\scale=' + scale]
    if tile_cache_dir:
        # Keep the live tile cache where the launch can empty it, so tiles from an
        # earlier session are not warm-loaded into this one.
        sections['LiveTileCache'] = ['cache_dir=' + qt_ini_string(tile_cache_dir)]
    colour = colour_layer_defaults(sections.pop(GRID_LAYER_SECTION, []))
    items = sections.setdefault('MapItem', [])
    ais_visible = AIS_LAYER_KEY + '\\visible'
    if any(_key_of(line) == ais_visible for line in items):
        raise ValueError('the profile template must not set %s: the demo writes it '
                         '(camp_hide_ais)' % ais_visible)
    if hide_ais:
        items.append(ais_visible + '=false')
    grid = grid_layer_key(demo_cube.GRID_TOPIC)
    items.append('%s\\visible=true' % grid)
    items.extend('%s\\%s' % (grid, line) for line in colour)
    for topic in HIDDEN_GRID_TOPICS:
        items.append('%s\\visible=false' % grid_layer_key(topic))
    for topic in SHOWN_MARKER_TOPICS:
        items.append('%s\\visible=true' % grid_layer_key(topic))
    live = live_layer_key(LIVE_SOURCE_NAMESPACE)
    items.append('%s\\live_enabled=false' % live)
    items.append('%s\\visible=false' % live)
    lines = ['; Generated by marine_simulation (the demo manager) on every start, except the',
             '; window and map view CAMP saved. Edit config/demo_camp_profile.conf, not this.']
    if not keep_view:
        lines.append(GENERATED_VIEW_MARKER)
    for section, entries in sections.items():
        lines.append('')
        lines.append('[%s]' % section)
        lines.extend(entries)
    return '\n'.join(lines) + '\n'


def view_center(boats: Sequence) -> Tuple[float, float]:
    """Return the mean start position of the boats (latitude, longitude)."""
    if not boats:
        raise ValueError('there are no boats to centre the map on')
    return (sum(b.lat for b in boats) / len(boats), sum(b.lon for b in boats) / len(boats))


def load_view(path: str) -> dict:
    """Read and validate the CAMP view override (``scale``, with ``lat``/``lon``); {} means fit."""
    with open(path) as f:
        data = yaml.safe_load(f)
    view = data.get('camp_view') if isinstance(data, dict) else None
    if not isinstance(view, dict):
        raise ValueError("%s: expected a 'camp_view' mapping" % path)
    unknown = set(view) - {'scale', 'lat', 'lon'}
    if unknown:
        raise ValueError('%s: unknown camp_view key(s) %s' % (path, ', '.join(sorted(unknown))))
    if ('lat' in view) != ('lon' in view):
        raise ValueError("%s: camp_view needs both 'lat' and 'lon' or neither" % path)
    if 'lat' in view and 'scale' not in view:
        raise ValueError("%s: camp_view 'lat' and 'lon' need a 'scale' too (leave all three "
                         'out to fit the view to the target area)' % path)

    def number(key, low, high):
        value = view[key]
        if isinstance(value, bool) or not isinstance(value, (int, float)) \
                or not math.isfinite(value):
            raise ValueError('%s: camp_view %s must be a finite number, got %r'
                             % (path, key, value))
        if value < low or value > high:
            raise ValueError('%s: camp_view %s = %s is outside [%s, %s]'
                             % (path, key, value, low, high))
        return float(value)

    if 'scale' in view:
        view['scale'] = number('scale', 0.0, 1e9)
        if view['scale'] <= 0.0:
            raise ValueError('%s: camp_view scale must be greater than zero' % path)
    if 'lat' in view:
        # Web Mercator stops being finite at the poles.
        view['lat'] = number('lat', -85.0, 85.0)
        view['lon'] = number('lon', -180.0, 180.0)
    return view


# --- fitting CAMP's starting view to the target area ---------------------------------

# CAMP's map scale (``MainWindow/mapScale``, the QGraphicsView transform's m11) is screen pixels
# per scene unit; a scene unit is one Web Mercator metre (camp_map/map_view/map_view.cpp,
# web_mercator.cpp), and the view is limited to 1/50000 .. 50.
MIN_CAMP_SCALE = 1 / 50000.0
MAX_CAMP_SCALE = 50.0
# The map widget is the window minus CAMP's panel on the left and the title bar, top bar,
# menu and tool bars above it. Overestimated on purpose: a smaller viewport only zooms out a
# little, a larger one cuts the polygon off. The target also gets this much empty margin on
# each side.
PANEL_WIDTH_FRACTION = 0.15
CHROME_HEIGHT_PIXELS = 200
FIT_MARGIN = 0.125
# Used when the monitor CAMP is placed on cannot be read (no layout, no xrandr).
FALLBACK_WINDOW = (1920, 1080)
# The scale when there is nothing to fit to (CAMP started without a target file): roughly
# 2.6 km of harbour across a 3840 pixel wide map.
UNFITTED_SCALE = 1.0
# Below this many map units (about a metre) the target is a point or a line, not an area.
MIN_TARGET_EXTENT = 1.0


def target_bounds(target_file: str, tool: str = None) -> Tuple[float, float, float, float]:
    """
    Return ``(min_lat, min_lon, max_lat, max_lon)`` of the vertices in the target file.

    Asks ``publish_survey_area.py --bounds`` so the file is read by the one parser the
    publisher uses (the file CAMP and the scorer get is the same one). Raises ValueError with
    the reason when the file cannot be used.
    """
    tool = tool or os.path.join(get_package_prefix('marine_simulation'), 'lib',
                                'marine_simulation', TARGET_AREA_EXECUTABLE)
    try:
        result = subprocess.run([tool, '--bounds', target_file], capture_output=True,
                                text=True, timeout=60)
    except (OSError, subprocess.SubprocessError) as error:
        raise ValueError('cannot run %s: %s' % (tool, error)) from None
    if result.returncode != 0:
        raise ValueError('the target area file cannot be used: %s' % (
            (result.stderr or result.stdout).strip().replace('publish_survey_area: ', '', 1)))
    try:
        lat0, lon0, lat1, lon1 = (float(v) for v in result.stdout.split())
    except ValueError:
        raise ValueError('unexpected answer of %s --bounds: %r' % (tool, result.stdout)) from None
    return lat0, lon0, lat1, lon1


def inverse_web_mercator(x: float, y: float) -> Tuple[float, float]:
    """Return the (latitude, longitude) of CAMP map coordinates (inverse of ``web_mercator``)."""
    return (math.degrees(math.atan(math.sinh(y / _EARTH_RADIUS))),
            math.degrees(x / _EARTH_RADIUS))


def fit_view(bounds: Tuple[float, float, float, float], window: Tuple[int, int],
             margin: float = FIT_MARGIN) -> Tuple[float, float, float]:
    """
    Return ``(lat, lon, scale)`` that shows all of ``bounds`` with ``margin`` on every side.

    ``window`` is the CAMP window in pixels (width, height); the map widget in it is smaller
    by CAMP's side panel and the bars above. The centre is the middle of the box in CAMP's own
    map coordinates. Raises ValueError for a target with no extent (one vertex, a line).
    """
    lat0, lon0, lat1, lon1 = bounds
    x0, y0 = web_mercator(lat0, lon0)
    x1, y1 = web_mercator(lat1, lon1)
    width, height = abs(x1 - x0), abs(y1 - y0)
    if not (width >= MIN_TARGET_EXTENT and height >= MIN_TARGET_EXTENT):
        raise ValueError('the target area has no extent to fit the map view to (%.1f x %.1f '
                         'map units); it needs at least three vertices that are not in a line'
                         % (width, height))
    view_width = window[0] * (1.0 - PANEL_WIDTH_FRACTION)
    view_height = window[1] - CHROME_HEIGHT_PIXELS
    if view_width <= 0 or view_height <= 0:
        raise ValueError('the CAMP window %dx%d is too small to fit a view into' % window)
    scale = min(view_width / (width * (1.0 + 2.0 * margin)),
                view_height / (height * (1.0 + 2.0 * margin)))
    scale = max(MIN_CAMP_SCALE, min(MAX_CAMP_SCALE, scale))
    lat, lon = inverse_web_mercator((x0 + x1) / 2.0, (y0 + y1) / 2.0)
    return lat, lon, scale


_MONITOR_LINE = re.compile(
    r'^\s*\d+:\s+[+*]*(\S+)\s+(\d+)/\d+x(\d+)/\d+\+(-?\d+)\+(-?\d+)\s*(.*)$')


def _camp_layout_entry(entries: Sequence[dict]) -> Optional[dict]:
    """
    Return the layout entry that places CAMP, or None.

    ``place_windows.py`` matches by substring of the window's class and title, so an entry
    whose ``wm_class`` is part of CAMP's executable name matches, as does one that holds it.
    A lone entry (for example one that matches by title only) is taken to be CAMP's.
    """
    for entry in entries:
        wm_class = (entry.get('match') or {}).get('wm_class') or ''
        if wm_class and (wm_class in CAMP_EXECUTABLE or CAMP_EXECUTABLE in wm_class):
            return entry
    return entries[0] if len(entries) == 1 else None


def camp_window_size(layout_config: str, runner=None) -> Tuple[Optional[Tuple[int, int]], str]:
    """
    Return ``((width, height) or None, note)``: the size CAMP's window will have.

    Read from the layout file's CAMP entry: its ``rect``, else (maximised or full screen) the
    monitor it names as ``xrandr --listmonitors`` reports it. None, with the reason in the
    note, when that cannot be found; the caller then uses ``FALLBACK_WINDOW``.
    """
    try:
        with open(layout_config) as f:
            data = yaml.safe_load(f)
    except (OSError, yaml.YAMLError) as error:
        return None, 'cannot read the layout file %s: %s' % (layout_config, error)
    entries = data.get('windows') if isinstance(data, dict) else None
    if not isinstance(entries, list) or not all(isinstance(e, dict) for e in entries):
        return None, 'the layout file %s has no list of windows' % layout_config
    entry = _camp_layout_entry(entries)
    if entry is None:
        return None, 'no CAMP window entry in the layout file %s' % layout_config
    rect = entry.get('rect')
    if isinstance(rect, dict) and all(isinstance(rect.get(k), int) for k in ('width', 'height')):
        return (rect['width'], rect['height']), "the layout's CAMP rect"
    try:
        output = (runner or (lambda c: subprocess.run(
            c, capture_output=True, text=True, timeout=20, check=True).stdout))(
                ['xrandr', '--listmonitors'])
    except (OSError, subprocess.SubprocessError) as error:
        return None, 'cannot ask xrandr for the monitors: %s' % error
    for line in output.splitlines():
        match = _MONITOR_LINE.match(line)
        if match and entry.get('monitor') in [match.group(1)] + match.group(6).split():
            return (int(match.group(2)), int(match.group(3))), 'monitor %s' % entry.get('monitor')
    return None, 'monitor %r of the layout is not connected' % entry.get('monitor')


def camp_start_view(boats: Sequence, view: dict, target_file: str, layout_config: str,
                    bounds_tool: str = None, runner=None) -> Tuple[float, float, float, str]:
    """
    Return ``(lat, lon, scale, how)`` for CAMP's starting view.

    ``view`` (``demo_camp_view.yaml``) with a ``scale`` is an explicit override and is used as
    written (centre: its lat/lon, else the middle of the boats). Without one the view is
    fitted to the target area in the window CAMP is placed on.
    """
    if 'scale' in view:
        lat, lon = (view['lat'], view['lon']) if 'lat' in view else view_center(boats)
        return lat, lon, view['scale'], 'the explicit view of the view config'
    if not target_file:
        # CAMP started on its own, with nothing to fit to: the boats, at a fixed scale.
        lat, lon = view_center(boats)
        return (lat, lon, UNFITTED_SCALE,
                'no target area file to fit to; the boats at a fixed scale')
    window, note = camp_window_size(layout_config, runner) if layout_config else (
        None, 'no layout file')
    if window is None:
        window = FALLBACK_WINDOW
        note = 'assuming a %dx%d window (%s)' % (window + (note,))
    lat, lon, scale = fit_view(target_bounds(target_file, bounds_tool), window)
    return lat, lon, scale, 'fitted to %s in a %dx%d window (%s)' % (
        os.path.basename(target_file), window[0], window[1], note)


def state_dir(home: Optional[str] = None) -> str:
    """Return the directory the launch keeps what it generates."""
    return os.path.join(home or os.path.expanduser('~'), *STATE_PARTS)


def settings_root(home: Optional[str] = None) -> str:
    """Return the directory the launch hands CAMP as ``XDG_CONFIG_HOME``."""
    return os.path.join(state_dir(home), SETTINGS_ROOT_NAME)


def reset_state_dir(root: str, name: str, home: Optional[str] = None) -> str:
    """
    Empty and re-create the demo's state directory ``name``; return it.

    Deleting is guarded: the path must be exactly ``<state dir>/<name>`` under the
    home directory, must not be a symlink, and an existing one must carry the
    marker this function leaves in it (an empty directory is also accepted).
    Anything else raises and nothing is removed.
    """
    expected = os.path.abspath(os.path.join(state_dir(home), name))
    if os.path.abspath(root) != expected:
        raise ValueError('refusing to reset %r: the demo directory is %r' % (root, expected))
    if os.path.islink(root):
        raise ValueError('refusing to reset %r: it is a symlink' % root)
    if os.path.exists(root):
        if not os.path.isdir(root):
            raise ValueError('refusing to reset %r: it is not a directory' % root)
        if os.listdir(root) and not os.path.isfile(os.path.join(root, ROOT_MARKER)):
            raise ValueError('refusing to reset %r: it has files in it that this launch '
                             'did not create (no %s marker)' % (root, ROOT_MARKER))
        shutil.rmtree(root)
    os.makedirs(root, mode=0o700)
    with open(os.path.join(root, ROOT_MARKER), 'w') as f:
        f.write('Recreated by the marine_simulation demo manager on every demo start.\n')
    return root


def reset_settings_root(root: str, home: Optional[str] = None) -> str:
    """Empty and re-create the settings directory CAMP gets as ``XDG_CONFIG_HOME``."""
    return reset_state_dir(root, SETTINGS_ROOT_NAME, home)


def cache_dir(home: Optional[str] = None) -> str:
    """Return the directory CAMP keeps its live coverage tile cache in during the demo."""
    return os.path.join(state_dir(home), CACHE_DIR_NAME)


def camp_settings_path(root: str) -> str:
    """Return where CAMP's QSettings keeps its file under the demo's settings root."""
    return os.path.join(root, CAMP_ORGANISATION, CAMP_APPLICATION + '.conf')


def read_saved_settings(root: str) -> Tuple[Dict[str, List[str]], str]:
    """
    Return ``(carry_over of the file CAMP wrote last time, note)``; empty when there is none.

    The note says why nothing was carried over (no file, unreadable, not a settings file) or
    what was. A file that cannot be used never stops the start: the start is then a first one.
    """
    path = camp_settings_path(root)
    try:
        with open(path, encoding='utf-8', errors='surrogateescape') as f:
            text = f.read()
    except FileNotFoundError:
        return {}, 'nothing saved yet'
    except OSError as error:
        return {}, 'cannot read %s: %s' % (path, error)
    try:
        saved = carry_over(text)
    except ValueError as error:
        return {}, 'not using %s: %s' % (path, error)
    if not saved:
        return {}, 'CAMP saved no window or view'
    return saved, 'saved: %s' % ', '.join(
        name for name, present in (
            ('window', any(_key_of(x) in SAVED_WINDOW_KEYS for x in saved.get('MainWindow', []))),
            ('view', has_saved_view(saved))) if present)


def _put_back(root: str, path: str, previous: Optional[bytes]) -> None:
    """Best effort: recreate the root (private, with the demo's marker) and the old file."""
    if previous is None:
        return
    try:
        os.makedirs(root, mode=0o700, exist_ok=True)
        os.makedirs(os.path.dirname(path), mode=0o700, exist_ok=True)
        marker = os.path.join(root, ROOT_MARKER)
        if not os.path.exists(marker):
            with open(marker, 'w') as f:
                f.write('Recreated by the marine_simulation demo manager on every demo start.\n')
        with open(path, 'wb') as f:
            f.write(previous)
    except OSError:
        pass


def seed_camp_settings(root: str, profile: str, home: Optional[str] = None) -> str:
    """
    Reset ``root`` and write ``profile`` where CAMP's QSettings will read it.

    The file CAMP saved last time is held in memory across the reset; when resetting or writing
    fails it is put back (best effort) before the error goes on, so a full disk or a bad
    permission does not cost the operator the saved window and view.
    """
    path = camp_settings_path(root)
    try:
        with open(path, 'rb') as f:
            previous = f.read()
    except OSError:
        previous = None
    try:
        reset_settings_root(root, home)
    except ValueError:
        raise                        # a refusal: nothing was touched, nothing to put back
    except Exception:
        _put_back(root, path, previous)
        raise
    try:
        os.makedirs(os.path.dirname(path))
        with open(path, 'w', encoding='utf-8', errors='surrogateescape') as f:
            f.write(profile)
    except Exception:
        _put_back(root, path, previous)
        raise
    return path


# --- one demo at a time -----------------------------------------------------------

_LOCKS: Dict[str, object] = {}
CAMP_EXECUTABLE = 'CCOMAutonomousMissionPlanner'


def acquire_demo_lock(directory: str) -> None:
    """
    Take the lock that keeps two demos from sharing the state directory.

    Held until this process exits. A second launch would otherwise delete the first
    one's CAMP settings from under it and overwrite its scorer parameters.
    """
    os.makedirs(directory, mode=0o700, exist_ok=True)
    path = os.path.join(directory, 'lock')
    handle = open(path, 'w')
    try:
        fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        handle.close()
        raise ValueError('another demo is already running on this computer (lock %s); '
                         'close its map window first' % path) from None
    _LOCKS[path] = handle


def release_demo_locks() -> None:
    """Release every lock this process holds (tests; a real launch exits instead)."""
    while _LOCKS:
        _LOCKS.popitem()[1].close()


def running_camp_pids(proc_root: str = '/proc') -> List[int]:
    """Return the process ids of CAMP instances already running on this computer."""
    found = []
    for entry in os.listdir(proc_root):
        if not entry.isdigit():
            continue
        try:
            with open(os.path.join(proc_root, entry, 'cmdline'), 'rb') as f:
                argv0 = f.read().split(b'\0')[0]
        except OSError:
            continue  # the process ended while we looked
        if os.path.basename(argv0.decode(errors='replace')) == CAMP_EXECUTABLE:
            found.append(int(entry))
    return sorted(found)


def refuse_running_camp(proc_root: str = '/proc') -> None:
    """Raise when a CAMP is already running: window placement could pick the wrong one."""
    pids = running_camp_pids(proc_root)
    if pids:
        raise ValueError('CAMP is already running (process %s); close it first so the demo '
                         'places its own CAMP window' % ', '.join(map(str, pids)))


# --- scorer -----------------------------------------------------------------------

# The demo scores coverage on a 2 m lattice, not the example's 1 m. The scorer refuses a target
# area whose bounding box has more than ``max_raster_cells`` lattice cells (1,000,000 in the
# example), and the demo's polygon (1.77 km2, a box of about 1408 x 1774 m) is 2.5 million cells
# at 1 m ("Rejecting SurveyArea ... polygon spans 2.49846e+06 lattice cells") and about 625,000
# at 2 m, the cell size the one CUBE maps at too (``demo_cube.DEFAULT_CELL_SIZE``, the cube
# launch's ``cell_size``), so the scorer never resamples. A test pins that the shipped polygon
# fits.
DEMO_SCORER_CELL_SIZE = 2.0
# The one source the scorer credits: every boat's soundings fused by the one CUBE.
SCORER_SOURCE_NAME = 'fleet'


def scorer_parameters(template: dict, boats: Sequence) -> dict:
    """
    Return the scorer's parameter file content for ``boats``.

    ``template`` is the example ``coverage_assessment.yaml`` of the scorer package; the grid
    topic, source name and map frame are the one fused CUBE grid's (``demo_cube``) instead of
    the per-boat names written in the example, and the water surface is read off the first
    boat's tide frames (every boat sees the same simulated tide).
    """
    try:
        params = template['/**/coverage_assessment']['ros__parameters']
    except (KeyError, TypeError):
        raise ValueError("the scorer example has no '/**/coverage_assessment: "
                         "ros__parameters' section") from None
    if not boats:
        raise ValueError('the scorer needs at least one boat')
    out = {'/**/coverage_assessment': {'ros__parameters': dict(params)}}
    p = out['/**/coverage_assessment']['ros__parameters']
    first = boats[0]
    # One fused grid from the one CUBE (demo_cube): one source, credited to the fleet.
    p['grid_topics'] = [demo_cube.GRID_TOPIC]
    p['source_names'] = [SCORER_SOURCE_NAME]
    p['map_frame'] = demo_cube.SURVEY_FRAME
    p['water_surface_frame'] = first.frame('map_tide')
    p['water_surface_boat_frame'] = first.frame('base_link')
    p['cell_size'] = DEMO_SCORER_CELL_SIZE
    return out


def demo_params_file() -> str:
    """Return the installed ``demo_params.yaml`` (the demo's node parameters, the CUBE's too)."""
    return os.path.join(get_package_share_directory('marine_simulation'), 'config',
                        'demo_params.yaml')


def write_scorer_parameters(template_path: str, boats: Sequence, out_dir: str) -> str:
    """Write the generated scorer parameter file into ``out_dir``; return its path."""
    with open(template_path) as f:
        template = yaml.safe_load(f)
    os.makedirs(out_dir, mode=0o700, exist_ok=True)
    path = os.path.join(out_dir, 'coverage_assessment.yaml')
    with open(path, 'w') as f:
        yaml.safe_dump(scorer_parameters(template, boats), f)
    return path


# --- CAMP and window placement ------------------------------------------------------

CAMP_HIDE_LEFT_PANEL = '--hide-left-panel'   # CAMP's only option (camp main.cpp)
# CAMP's node name (root namespace): its node-private services are /camp/..., e.g. the
# /camp/clear_tracks the automatic reset calls (scripts/demo_auto_reset.py).
CAMP_NODE_NAME = 'camp'


def camp_node(settings_home: str, project_file: str = '', hide_left_panel: bool = False) -> Node:
    """
    Return CAMP started like ``camp_launch.py`` does, on the demo settings.

    ``hide_left_panel`` starts CAMP with its left column (logo, ROS link, platforms, mission
    and layer trees) snapped shut, so the map has the window. CAMP keeps no splitter state
    (its ``MainWindow/state`` is toolbars and docks), so this is per start and never
    remembered: ``carry_over`` can copy nothing of it, and a start without the option opens
    the column as the operator last left it.
    """
    arguments = [os.path.join(get_package_share_directory('camp'), 'workspace') + '/']
    if hide_left_panel:
        arguments.append(CAMP_HIDE_LEFT_PANEL)
    if project_file:
        arguments.append(project_file)  # main.cpp opens an argument ending in .json
    return Node(package='camp', executable='CCOMAutonomousMissionPlanner', name=CAMP_NODE_NAME,
                arguments=arguments, emulate_tty=True,
                additional_env={'XDG_CONFIG_HOME': settings_home})


_FRESH_APPLIED: List[bool] = []   # set once --camp-fresh has been honoured in this process


def camp_actions(boats: Sequence, camp_profile: str, camp_view_config: str,
                 target_file: str = '', layout_config: str = '', fresh: bool = False,
                 hide_left_panel: bool = False, hide_ais: bool = CAMP_HIDE_AIS) -> list:
    """
    Return the actions that start CAMP on the demo's own settings and tile cache.

    Seeds the private ``XDG_CONFIG_HOME`` with the generated profile and empties the demo's
    live tile cache, so nothing of the operator's settings or of an earlier session's coverage
    shows. What CAMP saved of its own window (geometry, state) and map view when it last closed
    is carried over, unless ``fresh``; the view is generated (fitted to the target) only when
    none is saved. ``hide_left_panel`` is passed to :func:`camp_node` (per start, never
    remembered); ``hide_ais`` to :func:`build_profile` (CAMP's AIS layer starts hidden).
    Used by the launch manager's ``camp`` group (``demo_camp_launch.py``); the
    last action is the CAMP node.
    """
    require_file(camp_profile, 'camp_profile')
    root = settings_root()
    # --camp-fresh is for the first start of the session only: a restart of the camp group by
    # the manager must keep what CAMP saved since.
    fresh = fresh and not _FRESH_APPLIED
    if fresh:
        saved, why = {}, 'discarded (--camp-fresh)'
    else:
        saved, why = read_saved_settings(root)
    if has_saved_view(saved):
        lat = lon = scale = None
        how = 'the view CAMP saved'
    else:
        view = load_view(camp_view_config)
        lat, lon, scale, how = camp_start_view(boats, view, target_file, layout_config)
    with open(camp_profile) as f:
        profile = build_profile(f.read(), boats, lat, lon, scale, cache_dir(), saved,
                                hide_ais=hide_ais)
    seed_camp_settings(root, profile)
    if fresh:
        _FRESH_APPLIED.append(True)       # consumed only once the start has really happened
    reset_state_dir(cache_dir(), CACHE_DIR_NAME)
    camp = camp_node(root, target_file, hide_left_panel=hide_left_panel)
    view_text = ('CAMP map view: %s' % how if lat is None else
                 'CAMP map view: %.6f, %.6f at scale %.4f, %s' % (lat, lon, scale, how))
    return [LogInfo(msg='CAMP settings: %s' % root),
            LogInfo(msg='CAMP window and view from its last run: %s' % why),
            LogInfo(msg=view_text),
            camp]


def target_area_node(target_file: str = '') -> Node:
    """
    Return the node that publishes the target survey area to the scorer.

    ``target_file`` is a saved CAMP project; empty leaves the publisher on its own default,
    the installed ``config/demo_target_polygon_camp.json``. The publisher is the scorer's
    source of truth for what is to be surveyed, in the root namespace so the topic is
    ``/survey_area``.
    """
    parameters = [{'file': target_file}] if target_file else []
    return Node(package='marine_simulation', executable=TARGET_AREA_EXECUTABLE,
                name=TARGET_AREA_NODE_NAME, emulate_tty=True, output='screen',
                parameters=parameters)


def boat_keeper_node(boats: str = '', roster_file: str = '', target_file: str = '',
                     **numbers: float) -> Node:
    """
    Return the node that resets a boat straying off the audience's map to its start.

    ``boats`` is the comma separated list the manager passes (empty: the roster's boats),
    ``roster_file`` and ``target_file`` empty leave the keeper on its installed defaults.
    ``numbers`` are the keeper's ``margin_m``, ``grace_s``, ``cooldown_s`` and ``stale_s``
    (only the ones given are set).
    """
    unknown = set(numbers) - {'margin_m', 'grace_s', 'cooldown_s', 'stale_s'}
    if unknown:
        raise ValueError('boat_keeper_node: unknown keeper parameter(s) %s'
                         % ', '.join(sorted(unknown)))
    parameters = {}
    names = [b.strip() for b in boats.split(',') if b.strip()]
    if names:
        parameters['boats'] = names
    if roster_file:
        parameters['roster_file'] = roster_file
    if target_file:
        parameters['target_file'] = target_file
    parameters.update({name: float(value) for name, value in numbers.items()})
    return Node(package='marine_simulation', executable=BOAT_KEEPER_EXECUTABLE,
                name=BOAT_KEEPER_NODE_NAME, emulate_tty=True, output='screen',
                parameters=[parameters] if parameters else [])


def placement_process(layout_config: str) -> ExecuteProcess:
    """Return the process that moves the windows (``scripts/place_windows.py``)."""
    script = os.path.join(get_package_prefix('marine_simulation'), 'lib',
                          'marine_simulation', 'place_windows.py')
    return ExecuteProcess(cmd=[script, '--layout', layout_config], output='screen',
                          name='place_windows')


def placement_exit(event, context):
    """Return a conspicuous message when the window placement did not succeed."""
    if event.returncode == 0:
        return []
    return [LogInfo(msg='*** THE WINDOWS ARE NOT IN PLACE (place_windows exited with %s; see '
                        'above). Close the map window and start the demo again. ***'
                        % event.returncode)]


def placement_actions(layout_config: str) -> list:
    """Return the actions that run the window placement once and announce a failure of it."""
    placement = placement_process(layout_config)
    return [placement, RegisterEventHandler(
        OnProcessExit(target_action=placement, on_exit=placement_exit))]


def declared_launch_arguments(launch_file: str = None) -> List[str]:
    """
    Return the names of the launch arguments ``launch_file`` declares (the boats launch).

    Read from the launch description itself (what ``ros2 launch`` shows with ``-s``), so the
    list cannot drift from the launch file.
    """
    launch_file = launch_file or os.path.join(
        get_package_share_directory('marine_simulation'), 'launch', 'demo_boats_launch.py')
    description = PythonLaunchDescriptionSource(launch_file).get_launch_description(
        LaunchContext())
    return [e.name for e in description.entities if isinstance(e, DeclareLaunchArgument)]


_LAUNCH_ARGUMENT = re.compile(r'([A-Za-z_][A-Za-z0-9_]*):=(.*)', re.DOTALL)


def parse_launch_arguments(items: Sequence[str], declared: Sequence[str],
                           owned: Sequence[str]) -> Dict[str, str]:
    """
    Return ``{name: value}`` for extra ``name:=value`` arguments meant for the boats launch.

    A name the launch does not declare is refused (a typo would otherwise vanish silently),
    and so is one the manager sets itself from its own options (``owned``): the second
    value would fight the first. A name given twice keeps the last value, as ``ros2 launch``
    does.
    """
    result: Dict[str, str] = {}
    for item in items:
        match = _LAUNCH_ARGUMENT.fullmatch(item)
        if match is None:
            raise ValueError('%r is not a launch argument; the form is name:=value' % item)
        name, value = match.groups()
        if name in owned:
            raise ValueError("%s:= is set by the demo's own options, not as a launch "
                             'argument (%s are)' % (name, ', '.join(sorted(owned))))
        if name not in declared:
            known = sorted(set(declared) - set(owned))
            raise ValueError('%s:= is not an argument of the boats launch; it has %s'
                             % (name, ', '.join(known)))
        result[name] = value
    return result


def require_file(path: str, what: str) -> None:
    """Raise unless ``path`` is a file."""
    if not os.path.isfile(path):
        raise ValueError('%s %r is not a file' % (what, path))


# -- Fast DDS discovery server (issue 116) -------------------------------------------------

# The server listens on 11811 (Fast DDS's own default) plus the ROS domain id, so two demos on
# one host, each on its own domain, never ask for the same port.
DISCOVERY_SERVER_BASE_PORT = 11811
DISCOVERY_SERVER_HOST = '127.0.0.1'
DISCOVERY_SERVER_VARIABLE = 'ROS_DISCOVERY_SERVER'
SUPER_CLIENT_VARIABLE = 'ROS_SUPER_CLIENT'
MAX_DOMAIN_ID = 232


def domain_id(environ) -> int:
    """Return the ROS domain id of ``environ`` (0 when unset); refuse a bad one."""
    text = environ.get('ROS_DOMAIN_ID', '').strip()
    if not text:
        return 0
    if not text.isdigit() or int(text) > MAX_DOMAIN_ID:
        raise ValueError('ROS_DOMAIN_ID is %r; it must be a whole number from 0 to %d'
                         % (text, MAX_DOMAIN_ID))
    return int(text)


def discovery_server_port(domain: int) -> int:
    """Return the UDP port of the discovery server of this ROS domain."""
    return DISCOVERY_SERVER_BASE_PORT + domain


def discovery_server_address(domain: int) -> str:
    """Return the ``ROS_DISCOVERY_SERVER`` value of this ROS domain."""
    return '%s:%d' % (DISCOVERY_SERVER_HOST, discovery_server_port(domain))


def discovery_server_command(port: int) -> List[str]:
    """Return the command line of the server: first of the list (id 0), this host only."""
    return ['fastdds', 'discovery', '-i', '0', '-l', DISCOVERY_SERVER_HOST, '-p', str(port)]


SHM_DIR = '/dev/shm'
# A segment file this old and still empty was never initialised: its creator died in the
# middle (a SIGKILL during a start or a stop). A file being created right now is empty too,
# for milliseconds, so the age keeps a live start out of reach.
SHM_STALE_AGE_S = 30.0


def clean_shared_memory(shm_dir: str = SHM_DIR, run=subprocess.run, which=shutil.which,
                        now: float = None, stale_age: float = SHM_STALE_AGE_S) -> str:
    """
    Clean up what dead Fast DDS participants left in shared memory; return one line about it.

    Every ROS process is a Fast DDS participant, and the shared-memory transport keeps a
    segment file and a port file per participant under ``/dev/shm``. A process that dies
    leaves them; ``fastdds shm clean`` removes the ones it can tell are zombies. It cannot
    tell a port file that is still EMPTY: its creator was killed before writing the header,
    and every later participant on the host opens that port, finds no header and spins
    forever waiting for one (seen 2026-10-21: ``asv_sim`` never reached its node, the
    manager never exited, both stuck on ``fastrtps_port7011`` of 0 bytes). Those are removed
    here when they are older than ``stale_age``; the lock files (``_el``, ``_sl``) are empty
    by design and are left alone. Never raises: a missing tool or an unreadable directory
    is reported in the line, and the demo goes on.
    """
    parts = []
    tool = which('fastdds')
    if tool is None:
        parts.append('fastdds is not on the PATH, zombie segments not cleaned')
    else:
        try:
            result = run([tool, 'shm', 'clean'], capture_output=True, text=True, timeout=60)
        except (OSError, subprocess.SubprocessError) as error:
            parts.append('fastdds shm clean failed (%s)' % error)
        else:
            counts = {label: count for count, label in re.findall(
                r'(\d+) (zombie ports|zombie segments|segments in use)', result.stdout or '')}
            if result.returncode != 0:
                parts.append('fastdds shm clean exited %d' % result.returncode)
            else:
                parts.append('fastdds cleaned %s zombie ports and %s zombie segments, %s in use'
                             % (counts.get('zombie ports', '0'),
                                counts.get('zombie segments', '0'),
                                counts.get('segments in use', '0')))
    removed = 0
    now = time.time() if now is None else now
    try:
        names = os.listdir(shm_dir)
    except OSError as error:
        parts.append('cannot read %s (%s)' % (shm_dir, error))
        names = []
    for name in sorted(names):
        if not name.startswith('fastrtps_') or name.endswith(('_el', '_sl')):
            continue
        path = os.path.join(shm_dir, name)
        try:
            info = os.lstat(path)
            if not stat.S_ISREG(info.st_mode) or info.st_size != 0 \
                    or now - info.st_mtime < stale_age:
                continue
            os.unlink(path)
        except OSError:
            continue
        removed += 1
    parts.append('removed %d never-initialised segment file%s'
                 % (removed, '' if removed == 1 else 's'))
    return 'shared memory: ' + '; '.join(parts)


def check_discovery_tool() -> None:
    """Raise ``ValueError`` unless the ``fastdds`` tool (package ``fastrtps``) is on the PATH."""
    if shutil.which('fastdds') is None:
        raise ValueError('the fastdds tool is not on the PATH (ros-jazzy-fastrtps, with the '
                         'workspace sourced); it runs the discovery server')


def check_discovery_port_free(port: int) -> None:
    """
    Raise ``ValueError`` with the reason when something already holds the server's UDP port.

    Usually a server left over from an earlier run or another demo on the same domain; the
    server would exit at once, and the boats would then wait on a group that never comes up.
    """
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        try:
            sock.bind((DISCOVERY_SERVER_HOST, port))
        except OSError as error:
            raise ValueError(
                'the discovery server port %d (11811 + the ROS domain) is taken (%s): another '
                'demo or a server left over from an earlier run (pgrep -af "fastdds"); stop it '
                'or use another ROS domain' % (port, error.strerror or error)) from None
