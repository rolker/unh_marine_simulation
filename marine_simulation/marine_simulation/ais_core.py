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
Simulated AIS between the demo boats: what each boat reports, without ROS.

``scripts/demo_ais.py`` (one node for every boat) feeds these functions the navigation each
boat's own stack sees (``/<boat>/sensors/nav/position``, ``orientation`` and ``velocity``, the
noisy fixes of ``asv_sim``, never its truth) and publishes every boat's report, as a
``marine_ais_msgs/AISContact``, on the ``/<boat>/ais/contacts`` of every OTHER boat, where
that boat's ``ais_layer::AISLayer`` costmap layers read it (``demo_nav.nav2_params``).

The contact is filled the way the real feed fills it (``marine_ais_tools``: ``ais_parser``
and ``ais_contact_tracker``), because that is what the layer was written against:

- ``header.stamp`` is the time of the position fix the report carries, so the layer's age,
  dead reckoning and expiry run from when the boat was there, not from when it was sent;
- ``position_message_id`` 1 (class A scheduled position report: the layer's class A expiry);
- ``pose.position`` latitude and longitude, altitude NaN (AIS carries none; the layer reads
  a non-finite altitude as 0);
- ``pose.orientation`` the true heading as an ENU yaw quaternion (yaw 0 east, counter-
  clockwise), ``covariance`` with the tracker's high-accuracy position sigma and heading
  sigma, and the tracker's unknown stand-in for what AIS does not report;
- ``twist.twist.linear`` SOG/COG as ENU metres per second (x east, y north): the layer adds
  it straight to the contact's position in the costmap's global frame, ``<boat>/map_tide``,
  whose axes are east and north (``mru_transform``); ``twist.covariance`` the tracker's
  speed sigma;
- ``navigational_status`` under way using engine (dead reckoned by the layer);
- ``footprint`` the hull in body axes (REP 103: x forward, y left) about the reported
  position, which is the hull's centre in ``asv_sim`` (its collision capsule is centred
  there): the 35 m x 15 m rectangle, and ``static_info`` the same size as AIS dimensions.

A boat whose last fix is older than ``max_fix_age`` is not reported, as a transponder that
lost its GPS would not be: the layer then dead-reckons the last report and expires it.
"""

import dataclasses
import math
from typing import Dict, List, Optional, Sequence, Tuple

# Fake MMSIs: DEMO_MMSI_BASE + 1 + the boat's position in the roster, so a boat keeps its
# number when a subset is run, and the numbers are fixed as long as the roster order (the
# pads' order) is. A ship station's MMSI starts with its flag's MID, 201 to 775, so a number
# starting with 9 can never be a real vessel: a log or a display can't confuse these with
# real traffic. (970, 972 and 974 are SART, MOB and EPIRB, and 98/99 are craft and aids to
# navigation; 9000000xx is none of them.)
DEMO_MMSI_BASE = 900000000
MAX_BOATS = 99

# The nav topics of the boats (demo_boats_launch.asv_sim_remappings) and the contacts topic
# each boat's AIS layer reads.
POSITION_TOPIC = '/%s/sensors/nav/position'
ORIENTATION_TOPIC = '/%s/sensors/nav/orientation'
VELOCITY_TOPIC = '/%s/sensors/nav/velocity'
CONTACTS_TOPIC = '/%s/ais/contacts'

# Report every 2 s. ITU-R M.1371 has a class A ship report every 2 s above 23 knots, and
# every 2 s from 14 knots while it changes course; the demo boats survey at 10 m/s (19 kn,
# turning at every line end) and are driven by hand up to 40 m/s (78 kn). The layer's dead
# reckoning covers the gap: at 2 s a 10 m/s boat is 20 m past its report, about half a hull.
REPORT_PERIOD_S = 2.0
# asv_sim publishes the nav topics at 10 Hz; a fix older than this means that boat's
# navigation stopped, and a transponder without a fix sends nothing.
MAX_FIX_AGE_S = 5.0

POSITION_MESSAGE_ID = 1                     # class A scheduled position report
NAVIGATIONAL_STATUS_UNDER_WAY_ENGINE = 0
# ais_contact_tracker's values: position_sigma_high (a DGNSS-grade fix; asv_sim's GPS noise
# is well inside it), speed_sigma, heading_sigma, rate_of_turn_sigma and unknown_variance.
POSITION_SIGMA_M = 5.0
SPEED_SIGMA_MPS = 0.5
HEADING_SIGMA_RAD = math.radians(5.0)
RATE_OF_TURN_SIGMA = 0.02
UNKNOWN_VARIANCE = 1.0e6
# Row-major diagonal indices of a 6x6 ROS covariance (x, y, z, rot x, rot y, rot z).
COV_XX, COV_YY, COV_ZZ, COV_RR, COV_PP, COV_AA = 0, 7, 14, 21, 28, 35
NAME_LENGTH = 20                            # AIS names are at most 20 characters


def mmsi(index: int) -> int:
    """Return the fake MMSI of the boat at ``index`` in the roster."""
    if isinstance(index, bool) or not isinstance(index, int) or not 0 <= index < MAX_BOATS:
        raise ValueError('a roster index for an MMSI is 0 to %d, got %r' % (MAX_BOATS - 1, index))
    return DEMO_MMSI_BASE + 1 + index


def mmsis(boats: Sequence) -> Dict[str, int]:
    """Return ``{name: MMSI}`` of these roster boats (``roster.Boat``, by roster index)."""
    found = {}
    for boat in boats:
        if boat.name in found:
            raise ValueError('boat %s is listed twice' % boat.name)
        found[boat.name] = mmsi(boat.index)
    if len(set(found.values())) != len(found):
        raise ValueError('two boats share a roster index: %s' % found)
    return found


def contacts_topic(name: str) -> str:
    """Return the topic boat ``name``'s AIS layer reads its contacts from."""
    return CONTACTS_TOPIC % name


def recipients(names: Sequence[str], target: str) -> List[str]:
    """Return the boats that receive ``target``'s report: every boat but itself."""
    return [n for n in names if n != target]


def body_footprint(length: float, beam: float) -> List[Tuple[float, float]]:
    """
    Return the hull rectangle in body axes (x forward, y left) about its centre.

    Bow port, stern port, stern starboard, bow starboard: the open ring the layer reads
    (it also accepts the tracker's closed one, with the first point repeated).
    """
    _check_hull(length, beam)
    x, y = length / 2.0, beam / 2.0
    return [(x, y), (-x, y), (-x, -y), (x, -y)]


def static_dimensions(length: float, beam: float) -> Tuple[int, int, int, int]:
    """
    Return the AIS dimensions A, B, C, D (bow, stern, port, starboard) of a centred hull.

    Whole metres, as AIS sends them, that add up to the rounded length and beam; the odd
    metre goes to the bow and to port. A and B are at most 511, C and D at most 63.
    """
    _check_hull(length, beam)
    total_length, total_beam = max(1, round(length)), max(1, round(beam))
    bow, port = math.ceil(total_length / 2.0), math.ceil(total_beam / 2.0)
    dims = (bow, total_length - bow, port, total_beam - port)
    if dims[0] > 511 or dims[1] > 511 or dims[2] > 63 or dims[3] > 63:
        raise ValueError('a hull of %g m x %g m does not fit AIS dimensions' % (length, beam))
    return dims


def _check_hull(length, beam):
    for value, what in ((length, 'length'), (beam, 'beam')):
        if isinstance(value, bool) or not isinstance(value, (int, float)) \
                or not math.isfinite(value) or value <= 0.0:
            raise ValueError('the hull %s must be a positive number of metres, got %r'
                             % (what, value))


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    """Return the yaw (rotation about z) of a quaternion, NaN when it is not a unit one."""
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if not math.isfinite(norm) or abs(norm - 1.0) > 1.0e-3:
        return math.nan
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def body_to_enu(x: float, y: float, z: float, w: float,
                forward: float, left: float) -> Tuple[float, float]:
    """
    Return the east and north parts of a body-axes velocity, rotated by attitude quaternion.

    The quaternion ``(x, y, z, w)`` is the boat's orientation, body to ENU. The boats' nav
    velocity is in body axes (REP 103: x forward, y left), as asv_sim and the real boats'
    sources report it, while an AIS contact carries SOG/COG over ground. A quaternion that
    is not a unit one gives NaN (unknown), as ``yaw_from_quaternion`` does.
    """
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if not math.isfinite(norm) or abs(norm - 1.0) > 1.0e-3:
        return math.nan, math.nan
    # first two rows of the rotation matrix of the quaternion, applied to (forward, left, 0)
    east = (1.0 - 2.0 * (y * y + z * z)) * forward + 2.0 * (x * y - w * z) * left
    north = 2.0 * (x * y + w * z) * forward + (1.0 - 2.0 * (x * x + z * z)) * left
    return east, north


def quaternion_from_yaw(yaw: float) -> Tuple[float, float, float, float]:
    """Return ``(x, y, z, w)`` of a rotation by ``yaw`` about z (heading only, as AIS has)."""
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


@dataclasses.dataclass(frozen=True)
class Report:
    """One boat's AIS report. NaN marks a quantity the report does not have."""

    mmsi: int
    name: str
    stamp_ns: int               # the time of the position fix
    latitude: float
    longitude: float
    east: float                 # m/s
    north: float                # m/s
    yaw: float                  # ENU, radians
    yaw_rate: float             # rad/s, counter-clockwise


def _fresh(sample, now_ns: int, max_age_ns: int) -> bool:
    return sample is not None and now_ns - sample[0] <= max_age_ns


def build_report(name: str, mmsi_value: int, now_ns: int,
                 fix: Optional[Tuple[int, float, float]],
                 velocity: Optional[Tuple[int, float, float]] = None,
                 heading: Optional[Tuple[int, float, float]] = None,
                 max_fix_age_s: float = MAX_FIX_AGE_S) -> Optional[Report]:
    """
    Return what boat ``name`` reports now, or None when it has no usable fix.

    ``fix`` is ``(stamp_ns, latitude, longitude)``, ``velocity`` ``(stamp_ns, east, north)``
    in m/s and ``heading`` ``(stamp_ns, ENU yaw, yaw rate)``, each the latest the boat
    published, or None when there is none yet. A sample older than ``max_fix_age_s`` (or a
    non-finite one) counts as missing: without a fix there is no report; without a velocity
    or a heading the report says so (NaN), which the layer reads as unknown.
    """
    max_age_ns = int(max_fix_age_s * 1e9)
    if not _fresh(fix, now_ns, max_age_ns):
        return None
    stamp_ns, latitude, longitude = fix
    if not (math.isfinite(latitude) and math.isfinite(longitude)) or stamp_ns <= 0:
        return None
    east = north = math.nan
    if _fresh(velocity, now_ns, max_age_ns) and all(math.isfinite(v) for v in velocity[1:]):
        east, north = velocity[1], velocity[2]
    yaw = yaw_rate = math.nan
    if _fresh(heading, now_ns, max_age_ns) and math.isfinite(heading[1]):
        yaw = heading[1]
        yaw_rate = heading[2] if math.isfinite(heading[2]) else math.nan
    return Report(mmsi_value, name, stamp_ns, latitude, longitude, east, north, yaw, yaw_rate)


def fill_contact(contact, report: Report, footprint: Sequence[Tuple[float, float]],
                 dimensions: Tuple[int, int, int, int], point_type=None) -> None:
    """
    Fill a ``marine_ais_msgs/AISContact`` (``contact``, a fresh message) from ``report``.

    ``footprint`` is ``body_footprint`` and ``dimensions`` ``static_dimensions`` of the hull;
    ``point_type`` builds one footprint vertex (``geometry_msgs/Point32``; the node passes
    it, so this module needs no ROS). The module docstring says what goes where and why.
    """
    contact.header.stamp.sec = report.stamp_ns // 1000000000
    contact.header.stamp.nanosec = report.stamp_ns % 1000000000
    contact.header.frame_id = ''
    contact.position_message_id = POSITION_MESSAGE_ID
    contact.id = report.mmsi
    contact.pose.position.latitude = report.latitude
    contact.pose.position.longitude = report.longitude
    contact.pose.position.altitude = math.nan

    covariance = [0.0] * 36
    covariance[COV_XX] = covariance[COV_YY] = POSITION_SIGMA_M ** 2
    covariance[COV_ZZ] = covariance[COV_RR] = covariance[COV_PP] = UNKNOWN_VARIANCE
    if math.isfinite(report.yaw):
        q = quaternion_from_yaw(report.yaw)
        covariance[COV_AA] = HEADING_SIGMA_RAD ** 2
    else:
        # ais_parser's convention for no heading: a null quaternion, not the identity
        # (which reads as a valid heading of due east) and the unknown variance
        q = (0.0, 0.0, 0.0, 0.0)
        covariance[COV_AA] = UNKNOWN_VARIANCE
    o = contact.pose.orientation
    o.x, o.y, o.z, o.w = q
    contact.covariance = covariance

    twist_covariance = [0.0] * 36
    linear = contact.twist.twist.linear
    linear.x, linear.y, linear.z = report.east, report.north, 0.0
    if math.isfinite(report.east) and math.isfinite(report.north):
        twist_covariance[COV_XX] = twist_covariance[COV_YY] = SPEED_SIGMA_MPS ** 2
    else:
        twist_covariance[COV_XX] = twist_covariance[COV_YY] = UNKNOWN_VARIANCE
    twist_covariance[COV_ZZ] = twist_covariance[COV_RR] = twist_covariance[COV_PP] = \
        UNKNOWN_VARIANCE
    contact.twist.twist.angular.z = report.yaw_rate
    twist_covariance[COV_AA] = (RATE_OF_TURN_SIGMA ** 2 if math.isfinite(report.yaw_rate)
                                else UNKNOWN_VARIANCE)
    contact.twist.covariance = twist_covariance

    contact.navigational_status.status = NAVIGATIONAL_STATUS_UNDER_WAY_ENGINE

    static = contact.static_info
    static.name = report.name.upper()[:NAME_LENGTH]
    (static.reference_to_bow_distance, static.reference_to_stern_distance,
     static.reference_to_port_distance, static.reference_to_starboard_distance) = dimensions
    if point_type is not None:
        contact.footprint.points = [point_type(x=float(x), y=float(y), z=0.0)
                                    for x, y in footprint]
