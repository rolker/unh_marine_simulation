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
The target survey area(s) of a saved CAMP project file, as plain data.

CAMP saves a project (File > Save) as JSON: a tree of items, where a ``SurveyArea`` item
has ``Waypoint`` children carrying ``latitude`` and ``longitude``. ``load_survey_areas``
reads such a file and returns one ``(id, [(lat, lon), ...])`` per area; it is the one
parser of that file in the demo, shared by the scorer's publisher
(``scripts/publish_survey_area.py``) and the boat keeper (``scripts/demo_boat_keeper.py``),
so both read one file in one way. No ROS import: ``test/test_publish_survey_area.py`` tests
it without a graph.
"""
import json
import math
import os
from typing import Any, Dict, Iterator, List, Tuple

DEFAULT_FILE_NAME = 'demo_target_polygon_camp.json'
# transient_local, depth 100.
# More areas than the latched history holds would silently evict the oldest ones for a
# scorer that starts late. The vertex cap is the scorer's own max_area_vertices default.
MAX_AREAS = 100  # the publisher's latched depth (QOS_DEPTH in publish_survey_area.py)
MAX_VERTICES = 10000
# A CAMP project of a few areas is kilobytes; refuse anything that is plainly not one.
MAX_FILE_BYTES = 16 * 1024 * 1024


class SurveyAreaFileError(Exception):
    """The CAMP file, or a parameter derived from it, cannot be published."""


Area = Tuple[str, List[Tuple[float, float]]]


def _children(node: Dict[str, Any]) -> List[Any]:
    children = node.get('children')
    if children is None:
        return []
    if not isinstance(children, list):
        raise SurveyAreaFileError(
            'item %r has "children" of type %s, not a list' % (
                node.get('label'), type(children).__name__))
    return children


def _items(root: Any) -> Iterator[Dict[str, Any]]:
    """
    Yield every dict item of a CAMP tree, depth first in file order, parents first.

    Iterative, so a deeply nested file cannot overflow the stack.
    """
    stack = [root]
    while stack:
        node = stack.pop()
        if isinstance(node, dict):
            yield node
            stack.extend(reversed(_children(node)))


def _coordinate(value: Any, low: float, high: float, what: str, where: str) -> float:
    # bool is an int in Python; a JSON true is not a coordinate.
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise SurveyAreaFileError('%s: %s is %r, not a number' % (where, what, value))
    try:
        value = float(value)
    except OverflowError:
        raise SurveyAreaFileError('%s: %s has too many digits to be a coordinate' % (
            where, what))
    if not math.isfinite(value) or not low <= value <= high:
        raise SurveyAreaFileError(
            '%s: %s %r is outside [%g, %g]' % (where, what, value, low, high))
    return value


def parse_survey_areas(project: Any) -> List[Area]:
    """
    Return ``(label, [(lat, lon), ...])`` for every ``SurveyArea`` item of a CAMP project.

    ``project`` is the decoded JSON. A ``SurveyArea`` may sit inside nested groups; only
    its direct ``Waypoint`` children are its vertices, in order. Raises
    ``SurveyAreaFileError`` when there is no ``SurveyArea``, when one has fewer than
    three distinct vertices, more than ``MAX_VERTICES``, or a vertex without a finite
    latitude in [-90, 90] and longitude in [-180, 180], when two areas have the same label,
    or when there are more than ``MAX_AREAS`` areas.
    """
    areas: List[Area] = []
    seen = set()
    labels = {i.get('label') for i in _items(project)
              if i.get('type') == 'SurveyArea' and isinstance(i.get('label'), str)}
    for index, item in enumerate(i for i in _items(project) if i.get('type') == 'SurveyArea'):
        label = item.get('label')
        if not isinstance(label, str) or not label:
            label = 'area%04d' % index
            while label in labels:
                label += '_'
            labels.add(label)
        where = 'SurveyArea %r' % label
        if label in seen:
            raise SurveyAreaFileError('%s: the label appears more than once' % where)
        seen.add(label)
        vertices = []
        for child in _children(item):
            if not isinstance(child, dict) or child.get('type') != 'Waypoint':
                continue
            here = '%s waypoint %d (%r)' % (where, len(vertices), child.get('label'))
            for key in ('latitude', 'longitude'):
                if key not in child:
                    raise SurveyAreaFileError('%s has no %s' % (here, key))
            vertices.append((
                _coordinate(child['latitude'], -90.0, 90.0, 'latitude', here),
                _coordinate(child['longitude'], -180.0, 180.0, 'longitude', here)))
        distinct = len(set(vertices))
        if distinct < 3:
            raise SurveyAreaFileError(
                '%s has %d distinct vertices (%d listed); a polygon needs at least 3'
                % (where, distinct, len(vertices)))
        if len(vertices) > MAX_VERTICES:
            raise SurveyAreaFileError(
                '%s has %d vertices; the scorer accepts at most %d' % (
                    where, len(vertices), MAX_VERTICES))
        areas.append((label, vertices))
    if not areas:
        raise SurveyAreaFileError('no SurveyArea item in the file')
    if len(areas) > MAX_AREAS:
        raise SurveyAreaFileError(
            'the file holds %d areas; the latched history keeps %d, so a scorer that starts '
            'late would lose the rest' % (len(areas), MAX_AREAS))
    return areas


def load_survey_areas(path: str) -> List[Area]:
    """Read a CAMP project file and return its areas (see ``parse_survey_areas``)."""
    if not path:
        raise SurveyAreaFileError("the 'file' parameter is empty")
    path = os.path.expanduser(path)
    try:
        if os.path.getsize(path) > MAX_FILE_BYTES:
            raise SurveyAreaFileError(
                '%s is larger than %d bytes; not a CAMP project file' % (path, MAX_FILE_BYTES))
        with open(path, encoding='utf-8') as stream:
            project = json.load(stream)
    except FileNotFoundError:
        raise SurveyAreaFileError('file not found: %s' % path)
    except (OSError, UnicodeDecodeError) as error:
        raise SurveyAreaFileError('cannot read %s: %s' % (path, error))
    except RecursionError:
        raise SurveyAreaFileError('%s is nested too deeply to be a CAMP project file' % path)
    except ValueError as error:
        raise SurveyAreaFileError('%s is not valid JSON: %s' % (path, error))
    try:
        return parse_survey_areas(project)
    except SurveyAreaFileError as error:
        raise SurveyAreaFileError('%s: %s' % (path, error))


def default_file() -> str:
    """Return the installed demo polygon, or '' when the package is not installed."""
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(
            get_package_share_directory('marine_simulation'), 'config', DEFAULT_FILE_NAME)
    except Exception:  # noqa: B902 (package not found: the parameter is then required)
        return ''
