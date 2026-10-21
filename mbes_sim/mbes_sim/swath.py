"""
Swath geometry and pose handling for ``mbes_sim``, with no ROS in it.

Frames (REP-103 and the Ben URDF ``mbes`` joint, which is ``base_link`` rolled
180 degrees about x):

* body ``B``: x forward, y port, z up;
* sonar ``S``: x forward, y starboard, z down, so ``(x, y, z)_S = (x, -y, -z)_B``;
* ENU: east, north, up.  A pose quaternion ``q`` rotates body vectors into
  ENU (``v_enu = q v_body q*``), which is what asv_sim's IMU and the
  ``GeoPoseStamped`` truth feed publish and what ``mru_transform`` puts into
  TF as ``<base>_north_up <- <base>``.

A beam at steering angle ``a`` (radians, positive to starboard, zero at nadir)
points along ``(0, sin a, cos a)`` in ``S``.  The pose attitude tilts that ray
in ENU, and :func:`cast_swath` walks the ray down to the seabed.  The sounding
it reports is ``(0, r sin a, r cos a)`` in ``S`` with ``r`` the range along the
ray, and ``rx_angle = a``: the same quantities the flat swath produced, so a
downstream projector that rotates the sonar frame by the true attitude at the
ping stamp puts the sounding back on the seabed where the ray met it.
"""

import bisect
from dataclasses import dataclass
import math
from typing import Callable, List, Optional, Sequence, Tuple

import numpy as np

BEAM_SPACINGS = ('across', 'angle')

# A beam this close to the horizon never reaches the seabed.
MIN_DOWN = 1e-6


@dataclass(frozen=True)
class Pose:
    """One pose sample: time in seconds, position in radians, ENU quaternion."""

    t: float
    lat: float
    lon: float
    alt: float
    q: Tuple[float, float, float, float]    # (w, x, y, z), body -> ENU

    def heading(self) -> float:
        """Return the compass heading in degrees (clockwise from north)."""
        return heading_from_quat(self.q)


# -- quaternions (w, x, y, z) ------------------------------------------------

def quat_normalize(q):
    w, x, y, z = q
    n = math.sqrt(w * w + x * x + y * y + z * z)
    if n == 0.0:
        raise ValueError('a zero quaternion has no direction')
    return (w / n, x / n, y / n, z / n)


def quat_from_rpy(roll: float, pitch: float, yaw: float):
    """Return the ENU-from-body quaternion for REP-103 roll, pitch, yaw (radians, ZYX)."""
    cr, sr = math.cos(roll / 2.0), math.sin(roll / 2.0)
    cp, sp = math.cos(pitch / 2.0), math.sin(pitch / 2.0)
    cy, sy = math.cos(yaw / 2.0), math.sin(yaw / 2.0)
    return (cr * cp * cy + sr * sp * sy,
            sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy)


def rpy_from_quat(q):
    """Return (roll, pitch, yaw) in radians (REP-103, ZYX) of a unit quaternion."""
    w, x, y, z = q
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    s = 2.0 * (w * y - z * x)
    pitch = math.copysign(math.pi / 2.0, s) if abs(s) >= 1.0 else math.asin(s)
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return roll, pitch, yaw


def quat_rotate(q, v):
    """Rotate vector ``v`` by unit quaternion ``q``."""
    w, x, y, z = q
    vx, vy, vz = v
    # t = 2 * cross(q.xyz, v); v' = v + w * t + cross(q.xyz, t)
    tx = 2.0 * (y * vz - z * vy)
    ty = 2.0 * (z * vx - x * vz)
    tz = 2.0 * (x * vy - y * vx)
    return (vx + w * tx + (y * tz - z * ty),
            vy + w * ty + (z * tx - x * tz),
            vz + w * tz + (x * ty - y * tx))


def quat_slerp(q0, q1, f: float):
    """Spherical interpolation from ``q0`` (f = 0) to ``q1`` (f = 1), shortest arc."""
    d = sum(a * b for a, b in zip(q0, q1))
    if d < 0.0:
        q1 = tuple(-c for c in q1)
        d = -d
    if d > 0.9995:
        return quat_normalize(tuple(a + f * (b - a) for a, b in zip(q0, q1)))
    theta = math.acos(min(1.0, d))
    s0 = math.sin((1.0 - f) * theta) / math.sin(theta)
    s1 = math.sin(f * theta) / math.sin(theta)
    return tuple(s0 * a + s1 * b for a, b in zip(q0, q1))


def heading_from_quat(q) -> float:
    """Return the compass heading in degrees (NED, clockwise from north) of an ENU quaternion."""
    _, _, yaw = rpy_from_quat(q)
    return (90.0 - math.degrees(yaw)) % 360.0


# -- the pose buffer --------------------------------------------------------------

class PoseBuffer:
    """
    Recent poses, looked up at a time.

    ``at(t)`` interpolates between the two samples that bracket ``t`` (position and
    altitude linearly, attitude by slerp, so the heading takes the shortest arc).
    Before the oldest sample the oldest is returned and ``clamped`` is set; after the
    newest, the position is extrapolated at the last velocity for at most one sample
    interval and the attitude is held (``extrapolated`` set), beyond that the newest
    is returned (``clamped``).  ``latest()`` is the newest sample, the behaviour the
    odometry path has always had.
    """

    def __init__(self, keep_seconds: float = 2.0):
        self.keep_seconds = float(keep_seconds)
        self._t: List[float] = []
        self._poses: List[Pose] = []

    def __len__(self):
        return len(self._poses)

    def add(self, pose: Pose) -> None:
        if self._t and pose.t < self._t[-1]:
            i = bisect.bisect_left(self._t, pose.t)
            self._t.insert(i, pose.t)
            self._poses.insert(i, pose)
        else:
            self._t.append(pose.t)
            self._poses.append(pose)
        cutoff = self._t[-1] - self.keep_seconds
        while len(self._t) > 2 and self._t[0] < cutoff:
            self._t.pop(0)
            self._poses.pop(0)

    def latest(self) -> Optional[Pose]:
        return self._poses[-1] if self._poses else None

    def before(self, t: float) -> Tuple[Optional[Pose], bool]:
        """Return (the newest sample at or before ``t``, clamped) -- the oldest if none is."""
        if not self._poses:
            return None, True
        i = bisect.bisect_right(self._t, t)
        if i == 0:
            return self._poses[0], True
        return self._poses[i - 1], False

    def at(self, t: float) -> Tuple[Optional[Pose], str]:
        """Return (pose, how) with how in 'interpolated', 'exact', 'clamped', 'extrapolated'."""
        if not self._poses:
            return None, 'clamped'
        if t <= self._t[0]:
            return self._poses[0], 'exact' if t == self._t[0] else 'clamped'
        if t >= self._t[-1]:
            newest = self._poses[-1]
            if t == self._t[-1] or len(self._poses) < 2:
                return newest, 'exact' if t == self._t[-1] else 'clamped'
            previous = self._poses[-2]
            dt = newest.t - previous.t
            if dt <= 0.0 or t - newest.t > dt:
                return newest, 'clamped'
            f = (t - newest.t) / dt
            return Pose(t, newest.lat + f * (newest.lat - previous.lat),
                        newest.lon + f * _wrap(newest.lon - previous.lon),
                        newest.alt + f * (newest.alt - previous.alt),
                        newest.q), 'extrapolated'
        i = bisect.bisect_right(self._t, t)
        a, b = self._poses[i - 1], self._poses[i]
        f = (t - a.t) / (b.t - a.t)
        return Pose(t, a.lat + f * (b.lat - a.lat), a.lon + f * _wrap(b.lon - a.lon),
                    a.alt + f * (b.alt - a.alt), quat_slerp(a.q, b.q, f)), 'interpolated'


def _wrap(d: float) -> float:
    """Wrap a longitude difference into [-pi, pi)."""
    return (d + math.pi) % (2.0 * math.pi) - math.pi


# -- the beams ---------------------------------------------------------------------

def beam_angles(swath_angle_deg: float, beam_count: int, spacing: str = 'across') -> np.ndarray:
    """
    Return the steering angles (radians, starboard positive) of the beams.

    ``across``: the beams meet a flat seabed at even across-track spacing, which is
    the spacing the flat swath always had: ``beam_count`` points from the port edge
    at ``-W`` stepping ``2W / beam_count`` (so the last is one step short of the
    starboard edge), with ``W = tan(swath / 2)`` per metre of depth.  ``angle``: even
    in angle from ``-swath / 2`` to ``+swath / 2`` inclusive, what an equiangular
    multibeam does.
    """
    if spacing not in BEAM_SPACINGS:
        raise ValueError('beam_spacing must be one of %s, got %r' % (BEAM_SPACINGS, spacing))
    if beam_count < 1:
        raise ValueError('beam_count must be at least 1, got %r' % beam_count)
    half = math.radians(swath_angle_deg) / 2.0
    if spacing == 'angle':
        if beam_count == 1:
            return np.zeros(1)
        return np.linspace(-half, half, beam_count)
    w = math.tan(half)
    y = -w + np.arange(beam_count) * (2.0 * w / beam_count)
    return np.arctan2(y, 1.0)


@dataclass(frozen=True)
class Sounding:
    """One beam's return: steering angle (radians), range and footprint offset (metres)."""

    angle: float
    range_m: float
    east: float      # horizontal offset of the footprint from the sonar, metres
    north: float


def cast_swath(
        angles: Sequence[float], q, nadir_depth: float,
        water_depth: Callable[[float, float], Optional[float]],
        iterations: int = 4, max_range: float = 0.0,
        max_incidence: float = 0.0) -> Tuple[List[Sounding], int, int, int, int]:
    """
    Walk every beam down to the seabed and return the soundings.

    ``q`` is the pose quaternion (body to ENU); ``nadir_depth`` the water depth
    under the sonar, the first guess for every ray; ``water_depth(east, north)``
    the water depth at a horizontal offset from the sonar, or ``None`` where there
    is no water (no data, dry).

    The ray from the sonar along unit direction ``d`` meets the seabed where
    ``-d.up * r = W(d.east * r, d.north * r)``.  That is solved by fixed-point
    iteration from ``r0 = nadir_depth / -d.up``: ``r_k+1 = W(footprint of r_k) / -d.up``,
    ``iterations`` times (default 4; each is one grid lookup per beam).  On a seabed
    of slope ``s`` along the beam the error shrinks by ``s * tan(incidence)`` per
    iteration: a 10 % slope under a 70 degree beam leaves 0.3 % of the first-guess
    error after four (a few centimetres), and a 25 % slope under a 75 degree beam
    is the edge of convergence; the last value is kept either way, at worst a cell
    or two off on ground steeper than the chart grids here have.

    Two culls, both off at 0: ``max_incidence`` (radians) drops a beam whose
    angle from the vertical in ENU, after the attitude, is larger, before any
    lookup; ``max_range`` (metres) drops a beam whose range along the ray is
    larger, and the walk stops at the first iterate past it, so no lookup is
    spent on a beam that will be dropped (an iterate is the range the seabed
    sampled so far implies; on ground that shoals under the beam a later
    iterate could have come back under the limit, which is accepted: such a
    beam is a horizon-skimmer either way).  Either or both may be used.

    Returns ``(soundings, skipped_up, skipped_dry, skipped_far, skipped_oblique)``:
    beams that pointed at or above the horizon (the attitude rolled them out of
    the water), beams whose footprint has no water, beams past ``max_range``,
    and beams past ``max_incidence``.
    """
    soundings: List[Sounding] = []
    skipped_up = 0
    skipped_dry = 0
    skipped_far = 0
    skipped_oblique = 0
    cos_limit = math.cos(max_incidence) if max_incidence > 0.0 else None
    for a in angles:
        # Sonar frame (0, sin a, cos a) is body (0, -sin a, -cos a).
        d = quat_rotate(q, (0.0, -math.sin(a), -math.cos(a)))
        down = -d[2]
        if down <= MIN_DOWN:
            skipped_up += 1
            continue
        # d is a unit vector, so down is the cosine of the angle from the vertical.
        if cos_limit is not None and down < cos_limit:
            skipped_oblique += 1
            continue
        r = nadir_depth / down
        hit = None
        far = False
        for _ in range(iterations):
            if max_range > 0.0 and r > max_range:
                far = True
                break
            east, north = d[0] * r, d[1] * r
            w = water_depth(east, north)
            if w is None:
                hit = None
                break
            r = w / down
            hit = (east, north)
        if not far and max_range > 0.0 and r > max_range:
            far = True
        if far:
            skipped_far += 1
            continue
        if hit is None:
            skipped_dry += 1
            continue
        soundings.append(Sounding(float(a), float(r), d[0] * r, d[1] * r))
    return soundings, skipped_up, skipped_dry, skipped_far, skipped_oblique


def flat_swath(angles: Sequence[float], depth: float, heading_deg: float = 0.0) -> List[Sounding]:
    """
    Return the soundings of a flat seabed at ``depth`` with zero attitude: the old formula.

    Range ``depth / cos(a)``; the footprint ``depth * tan(a)`` to starboard of the
    track, starboard being the bearing ``heading + 90``.
    """
    bearing = math.radians(heading_deg + 90.0)
    out = []
    for a in angles:
        across = depth * math.tan(a)
        out.append(Sounding(float(a), depth / math.cos(a),
                            across * math.sin(bearing), across * math.cos(bearing)))
    return out
