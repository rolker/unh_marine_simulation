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

"""Shared values and pure logic of the reduced control-loop check (#120).

The one place that states what the check sets, sends and accepts, so a run
on another distro (Jazzy) reuses the same numbers: the zero-noise parameter
set, the helm sequence, the pass thresholds, the run-to-run tolerances, the
expected graph and transform edges, and the functions that judge a record
and compare two records. No ROS import: the launch file, the check and the
unit tests all read it.
"""

import math
import re

NAMESPACE = 'ben'

# --- What the launch sets ---------------------------------------------------

# noise:=zero. Every noise parameter asv_sim declares for ben and its cw4
# model, set to 0.0, and the steady current (not noise, but a 1.0 m/s drift by
# default that neither cw4.yaml nor ben.yaml sets) set to 0.0 with its jitter.
ZERO_NOISE_PARAMS = {
    'platforms.ben.sensor_noise.gps.horizontal': 0.0,
    'platforms.ben.sensor_noise.gps.vertical': 0.0,
    'platforms.ben.sensor_noise.imu.orientation': 0.0,
    'platforms.ben.sensor_noise.imu.angular_rate': 0.0,
    'platforms.ben.sensor_noise.velocity.speed': 0.0,
    'platforms.ben.sensor_noise.velocity.course': 0.0,
    'models.cw4.thrust_noise': 0.0,
    'models.cw4.yaw_rate_noise': 0.0,
    'models.cw4.drag_noise': 0.0,
    'environment.current.noise.speed': 0.0,
    'environment.current.noise.direction': 0.0,
    'environment.current.speed': 0.0,
}

# noise:=ben keeps asv_sim's and cw4's defaults (and the 1.0 m/s current).
NOISE_SETS = {
    'zero': ZERO_NOISE_PARAMS,
    'ben': {},
}

# --- What the check sends ---------------------------------------------------

# asv_sim zeroes throttle and rudder 0.5 s after the last command, so the
# helm goes out at 10 Hz throughout a leg.
HELM_RATE_HZ = 10.0

# (leg, piloting mode, seconds, throttle, rudder). The helm is published on
# piloting_mode/manual/helm in every leg; in the standby leg helm_manager must
# drop it. Positive rudder turns to starboard: ENU yaw decreases.
HELM_SEQUENCE = (
    ('standby', 'standby', 5.0, 0.5, 0.0),
    ('straight', 'manual', 20.0, 0.5, 0.0),
    ('turn', 'manual', 20.0, 0.5, 0.5),
)

# --- What the check accepts -------------------------------------------------

THRESHOLDS = {
    # Standby leg, from rest, current zero: helm_manager gates the helm.
    'standby_max_displacement_m': 0.5,
    # Straight leg: the boat moves and holds its heading.
    'straight_min_distance_m': 15.0,
    'straight_max_heading_change_deg': 3.0,
    # Turn leg: positive rudder is a starboard turn, ENU yaw decreasing.
    'turn_min_yaw_decrease_deg': 10.0,
    # Navigation rate: ben's update_rate 20 Hz / nav_update_divisor 4.
    'nav_rate_hz': 5.0,
    'rate_tolerance': 0.10,
}

# The motion is measured from stamped sources: mru_transform's /tf edges
# POSE_POSITION_EDGE (translation = the position, at the position's stamp)
# and POSE_ORIENTATION_EDGE (rotation = the attitude, at the orientation's
# stamp), not from /ben/odom, whose pose is the latest one mru_transform has
# processed when the velocity arrives, under the velocity's stamp (see
# odom_skew). The final pose is that pose this long after the turn leg's
# start (the stamp of its first helm), interpolated between the samples that
# bracket it.
POSE_POSITION_EDGE = ('ben/map', 'ben/base_link_north_up')
POSE_ORIENTATION_EDGE = ('ben/base_link_north_up', 'ben/base_link')
FINAL_POSE_ELAPSED_S = 19.0

# odom_skew: an odometry pose within this distance of the /tf pose at some
# stamp is taken to be that pose.
SKEW_MATCH_M = 0.01
NAV_PERIOD_S = 0.2

# Run-to-run tolerances for --compare and for repeat runs, from noise-zero
# Rolling runs on 2026-12-03 (the pose from /tf, above). With no noise the
# runs differ only in where each command lands against asv_sim's 20 Hz
# dynamics steps: a leg starts up to one step (d = 0.05 s) later in one run
# than in another.
#   final position: run 1 / run 2 difference 0.065 m. Worst case of the
#     step mechanism: a straight-leg start offset moves the pose by v*d, and
#     a turn-leg start offset moves the pose 19 s in along the arc by
#     v*d*2*sin(theta/2), theta the yaw turned (150 deg). At v = 2.34 m/s,
#     v*d*(1 + 2*sin(theta/2)) = 0.117 * 2.93 = 0.343 m; the tolerance is
#     that bound, rounded up.
#   final yaw: difference 0.000 deg; one step at 7.9 deg/s is 0.40 deg;
#     twice that.
#   turn rate: not compared (2026-12-04). The leg's rate comes from the
#     first and last 5 Hz /tf samples inside the leg, whose phase after the
#     helm command varies over a whole 0.2 s navigation period, not one
#     0.05 s step: five Jazzy runs of one build spread 0.053 deg/s. The final
#     yaw, interpolated at a fixed 19 s, already catches a real change in
#     turn rate (0.8 deg over 19 s is about 0.04 deg/s), so the rate is kept
#     in the record and printed as information only.
#   steady speed: difference 0.000 m/s. Step phase does not change a steady
#     speed (seven runs spread 0.0000004 m/s), so nothing derives this one:
#     0.024 m/s is a chosen margin, about 1 % of the speed.
# Twice the run 1 / run 2 difference alone would have been too tight: those
# two runs fell on the same step phase (yaw 0.000002 deg apart), and seven
# runs spread 0.092 m, 0.22 deg, 0.0000004 m/s and 0.019 deg/s.
TOLERANCES = {
    'final_position_m': 0.35,
    'final_yaw_deg': 0.8,
    'steady_speed_mps': 0.024,
}

# --- What the graph must hold -----------------------------------------------

EXPECTED_NODES = (
    '/asv_sim',
    '/ben/asv_helm',
    '/ben/helm_manager',
    '/ben/mru_transform',
)

LIFECYCLE_NODES = ('/ben/asv_helm', '/ben/helm_manager')

MRU_TRANSFORM_NODE = '/ben/mru_transform'

CHECK_NODE_NAME = 'loop_check'

# (parent, child) edges mru_transform publishes on /tf. Position-driven: the
# first three; orientation-driven: the last two.
POSITION_EDGES = (
    ('earth', 'ben/map'),
    ('ben/map', 'ben/odom'),
    ('ben/map', 'ben/base_link_north_up'),
)
ORIENTATION_EDGES = (
    ('ben/base_link_north_up', 'ben/base_link'),
    ('ben/base_link_north_up', 'ben/base_link_level'),
)
EXPECTED_EDGES = POSITION_EDGES + ORIENTATION_EDGES

# Edges whose rate is asserted at nav_rate_hz, and /ben/odom.
RATE_EDGES = (
    ('ben/map', 'ben/base_link_north_up'),
) + ORIENTATION_EDGES

# The control path downstream of helm_manager, (topic, publisher,
# subscriber), confirmed before the standby leg: without it "no motion in
# standby" could be a broken pipe rather than gating.
CONTROL_LINKS = (
    ('/ben/marine/control/helm', '/ben/helm_manager', '/ben/asv_helm'),
    ('/ben/control/throttle', '/ben/asv_helm', '/asv_sim'),
    ('/ben/control/rudder', '/ben/asv_helm', '/asv_sim'),
)


def link_name(topic, publisher, subscriber):
    """Return the record key of a control link."""
    return '{} -> {} -> {}'.format(publisher, topic, subscriber)


# Topics whose publisher counts are recorded (the check's own excluded).
COUNTED_TOPICS = (
    '/tf',
    '/ben/odom',
    '/ben/sensors/nav/position',
    '/ben/sensors/nav/orientation',
    '/ben/sensors/nav/velocity',
    '/ben/marine/control/helm',
    '/ben/control/throttle',
    '/ben/control/rudder',
    '/asv_sim/ben/have_commands',
)

_LAUNCH_ROS_NODE = re.compile(r'^/?launch_ros_\d+$')


def edge_name(parent, child):
    """Return the record key of a transform edge."""
    return parent + ' -> ' + child


def is_ignored_node(full_name):
    """Return True for nodes that are not part of the graph under test.

    The check's own node, launch_ros_<pid> (the node launch_ros creates for
    LifecycleTransition) and hidden nodes (a leading underscore, as
    ``ros2 node list`` hides them: the ros2cli daemon, for one).
    """
    name = full_name.rsplit('/', 1)[-1]
    return (name == CHECK_NODE_NAME or name.startswith('_')
            or bool(_LAUNCH_ROS_NODE.match(name)))


def is_check_node(full_name):
    """Return True for the check's own node only.

    For /tf endpoints and publisher counts: a hidden node there is a real
    publisher or listener and must be seen.
    """
    return full_name.rsplit('/', 1)[-1] == CHECK_NODE_NAME


def without_check_node(full_names):
    """Return the sorted endpoint nodes without the check's own."""
    return sorted(n for n in full_names if not is_check_node(n))


def normalize_nodes(full_names):
    """Return the sorted node names without the check's own nodes.

    Duplicates are kept: a second asv_sim or helm_manager on the domain must
    fail the node-list assertion, not merge into the first.
    """
    return sorted(n for n in full_names if not is_ignored_node(n))


def yaw_from_quaternion(x, y, z, w):
    """Return the ENU yaw, radians, of a quaternion."""
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def unwrap(angles):
    """Return the angles (radians) unwrapped into a continuous sequence."""
    out = []
    for a in angles:
        if out:
            prev = out[-1]
            a = prev + math.remainder(a - prev, 2.0 * math.pi)
        out.append(a)
    return out


def leg_metrics(samples):
    """Derive a leg's motion from its pose samples.

    samples: list of (t, x, y, yaw) with t in seconds (message stamp), x, y
    in the map frame (metres) and yaw ENU (radians), from /tf (join_pose). Speed and distance come
    from successive positions, not from the twist. The steady speed is taken
    over the second half of the leg.
    """
    if len(samples) < 2:
        return {
            'samples': len(samples),
            'duration_s': 0.0,
            'displacement_m': 0.0,
            'distance_m': 0.0,
            'yaw_change_deg': 0.0,
            'yaw_rate_dps': 0.0,
            'steady_speed_mps': 0.0,
        }
    t = [s[0] for s in samples]
    yaws = unwrap([s[3] for s in samples])
    distance = 0.0
    for a, b in zip(samples, samples[1:]):
        distance += math.hypot(b[1] - a[1], b[2] - a[2])
    duration = t[-1] - t[0]
    half = samples[len(samples) // 2:]
    half_distance = 0.0
    for a, b in zip(half, half[1:]):
        half_distance += math.hypot(b[1] - a[1], b[2] - a[2])
    half_duration = half[-1][0] - half[0][0]
    yaw_change = math.degrees(yaws[-1] - yaws[0])
    return {
        'samples': len(samples),
        'duration_s': duration,
        'displacement_m': math.hypot(samples[-1][1] - samples[0][1],
                                     samples[-1][2] - samples[0][2]),
        'distance_m': distance,
        'yaw_change_deg': yaw_change,
        'yaw_rate_dps': yaw_change / duration if duration > 0 else 0.0,
        'steady_speed_mps': (half_distance / half_duration
                             if half_duration > 0 else 0.0),
    }


def interpolate_pose(samples, t):
    """Return (x, y, yaw) at time t, interpolated between bracketing samples.

    samples: (t, x, y, yaw) sorted by t, t the message stamps in seconds.
    Yaw is interpolated along the shorter arc. None when t is outside the
    samples.
    """
    for a, b in zip(samples, samples[1:]):
        if a[0] <= t <= b[0]:
            span = b[0] - a[0]
            f = (t - a[0]) / span if span > 0 else 0.0
            dyaw = math.remainder(b[3] - a[3], 2.0 * math.pi)
            yaw = math.remainder(a[3] + f * dyaw, 2.0 * math.pi)
            return (a[1] + f * (b[1] - a[1]), a[2] + f * (b[2] - a[2]), yaw)
    return None


def join_pose(positions, orientations):
    """Join /tf position and orientation samples into (t, x, y, yaw).

    positions: (t, x, y); orientations: (t, yaw). One sample per position
    stamp; the yaw at that stamp is interpolated from the orientations when
    no orientation carries the same stamp. Positions outside the orientation
    samples are dropped.
    """
    yaws = sorted({o[0]: o for o in orientations}.values())
    by_stamp = {o[0]: o[1] for o in yaws}
    yaw_track = [(t, 0.0, 0.0, yaw) for t, yaw in yaws]
    out = []
    for t, x, y in sorted({p[0]: p for p in positions}.values()):
        if t in by_stamp:
            out.append((t, x, y, by_stamp[t]))
            continue
        pose = interpolate_pose(yaw_track, t)
        if pose is not None:
            out.append((t, x, y, pose[2]))
    return out


def between(samples, start, end):
    """Return the samples with start <= t <= end."""
    return [s for s in samples if start <= s[0] <= end]


def odom_skew(odom, poses, start, end, period=NAV_PERIOD_S,
              match=SKEW_MATCH_M):
    """Measure /ben/odom's pose against the /tf pose at the same stamp.

    odom, poses: (t, x, y, yaw), stamps in seconds. For each odometry sample
    stamped in [start, end] (the boat moving), its position is compared with
    the /tf pose interpolated at its own stamp, and one navigation period
    earlier and later. Reported, not asserted: a pose from another stamp is a
    defect in mru_transform, for its own issue.
    """
    counts = {'aligned': 0, 'one_period_late': 0, 'one_period_early': 0,
              'other': 0, 'unbracketed': 0}
    errors = []
    yaw_errors = []
    for t, x, y, yaw in between(odom, start, end):
        here = interpolate_pose(poses, t)
        if here is None:
            counts['unbracketed'] += 1
            continue
        error = math.hypot(x - here[0], y - here[1])
        errors.append(error)
        yaw_errors.append(abs(math.degrees(math.remainder(
            yaw - here[2], 2.0 * math.pi))))
        if error <= match:
            counts['aligned'] += 1
            continue
        late = interpolate_pose(poses, t - period)
        early = interpolate_pose(poses, t + period)
        if late is not None and math.hypot(x - late[0], y - late[1]) <= match:
            counts['one_period_late'] += 1
        elif (early is not None
              and math.hypot(x - early[0], y - early[1]) <= match):
            counts['one_period_early'] += 1
        else:
            counts['other'] += 1
    errors.sort()
    return {
        'samples': len(errors),
        'counts': counts,
        'position_error_m': {
            'median': errors[len(errors) // 2] if errors else 0.0,
            'max': errors[-1] if errors else 0.0,
        },
        'yaw_error_deg_max': max(yaw_errors) if yaw_errors else 0.0,
    }


def window_rate(stamps, start, end):
    """Return the rate (Hz) of the stamps inside [start, end).

    The count over the whole window, not first-to-last: two messages and a
    stall read as a low rate, not as the rate of those two.
    """
    span = end - start
    if span <= 0:
        return 0.0
    return sum(1 for t in set(stamps) if start <= t < end) / span


def _rate_ok(rate, expected, tolerance):
    return abs(rate - expected) <= tolerance * expected


def check_record(record, thresholds=None):
    """Judge one record.

    Returns a list of (name, passed, detail), one per assertion.
    """
    th = dict(THRESHOLDS)
    if thresholds:
        th.update(thresholds)
    results = []

    def add(name, passed, detail):
        results.append((name, bool(passed), detail))

    nodes = normalize_nodes(record.get('nodes', []))
    add('nodes', nodes == sorted(EXPECTED_NODES),
        'nodes {} (expected {})'.format(nodes, sorted(EXPECTED_NODES)))

    lifecycle = record.get('lifecycle', {})
    add('lifecycle_active',
        all(lifecycle.get(n) == 'active' for n in LIFECYCLE_NODES),
        'lifecycle {}'.format(lifecycle))

    tf = record.get('tf', {})
    pubs = without_check_node(tf.get('publishers', []))
    add('tf_one_publisher', pubs == [MRU_TRANSFORM_NODE],
        '/tf publishers {}'.format(pubs))
    subs = without_check_node(tf.get('subscribers', []))
    # A transform_listener_impl_* node, or any node but mru_transform.
    listeners = [s for s in subs if s != MRU_TRANSFORM_NODE]
    add('tf_no_listener_node', not listeners,
        '/tf subscribers other than the check {}'.format(subs))

    edges = set(tf.get('edges', []))
    expected = {edge_name(p, c) for p, c in EXPECTED_EDGES}
    add('tf_edges', edges == expected,
        'edges {} (expected {})'.format(sorted(edges), sorted(expected)))

    rates = tf.get('rates_hz', {})
    for p, c in RATE_EDGES:
        key = edge_name(p, c)
        rate = rates.get(key, 0.0)
        add('rate ' + key,
            _rate_ok(rate, th['nav_rate_hz'], th['rate_tolerance']),
            '{:.2f} Hz (expected {} Hz +/- {:.0%})'.format(
                rate, th['nav_rate_hz'], th['rate_tolerance']))
    odom_rate = record.get('odom', {}).get('rate_hz', 0.0)
    add('rate /ben/odom',
        _rate_ok(odom_rate, th['nav_rate_hz'], th['rate_tolerance']),
        '{:.2f} Hz (expected {} Hz +/- {:.0%})'.format(
            odom_rate, th['nav_rate_hz'], th['rate_tolerance']))

    legs = record.get('legs', {})
    standby = legs.get('standby', {})
    add('standby_mode_active', standby.get('mode_active') is True,
        'piloting_mode/standby/active read true before the leg: {}'.format(
            standby.get('mode_active')))
    add('standby_no_motion',
        standby.get('samples', 0) >= 2
        and standby.get('displacement_m', math.inf)
        < th['standby_max_displacement_m'],
        'displacement {:.3f} m (< {} m)'.format(
            standby.get('displacement_m', math.nan),
            th['standby_max_displacement_m']))
    add('standby_helm_matched', standby.get('helm_matched') is True,
        'helm publisher matched with helm_manager before the leg: {}'.format(
            standby.get('helm_matched')))
    links = standby.get('links', {})
    missing_links = [link_name(*k) for k in CONTROL_LINKS
                     if links.get(link_name(*k)) is not True]
    add('control_links', not missing_links,
        'downstream links before the leg; missing {}'.format(missing_links))
    hc_total = standby.get('have_commands_samples', 0)
    hc_true = standby.get('have_commands_true', 0)
    add('standby_no_commands', hc_total > 0 and hc_true == 0,
        'have_commands true {} of {} samples'.format(hc_true, hc_total))

    manual = {leg: legs.get(leg, {}).get('mode_active')
              for leg in ('straight', 'turn')}
    add('manual_mode_active', all(v is True for v in manual.values()),
        'piloting_mode/manual/active read true before the legs: {}'.format(
            manual))

    straight = legs.get('straight', {})
    add('straight_moves',
        straight.get('distance_m', 0.0) > th['straight_min_distance_m'],
        'distance {:.2f} m (> {} m)'.format(
            straight.get('distance_m', math.nan),
            th['straight_min_distance_m']))
    add('straight_holds_heading',
        straight.get('samples', 0) >= 2
        and abs(straight.get('yaw_change_deg', math.inf))
        < th['straight_max_heading_change_deg'],
        'heading change {:.2f} deg (< {} deg)'.format(
            straight.get('yaw_change_deg', math.nan),
            th['straight_max_heading_change_deg']))

    turn = legs.get('turn', {})
    add('turn_starboard',
        -turn.get('yaw_change_deg', 0.0) > th['turn_min_yaw_decrease_deg'],
        'yaw change {:.2f} deg (decrease > {} deg expected)'.format(
            turn.get('yaw_change_deg', math.nan),
            th['turn_min_yaw_decrease_deg']))
    final = record.get('final', {})
    add('final_pose',
        all(isinstance(final.get(k), (int, float)) and math.isfinite(final[k])
            for k in ('x_m', 'y_m', 'yaw_deg')),
        'pose {} s into the turn leg: {}'.format(FINAL_POSE_ELAPSED_S, final))
    return results


def compared_values(record):
    """Return the numeric items compared within tolerance."""
    final = record.get('final', {})
    legs = record.get('legs', {})
    return {
        'final_x_m': final.get('x_m'),
        'final_y_m': final.get('y_m'),
        'final_yaw_deg': final.get('yaw_deg'),
        'steady_speed_mps': legs.get('straight', {}).get('steady_speed_mps'),
        'turn_rate_dps': legs.get('turn', {}).get('yaw_rate_dps'),
    }


def exact_values(record):
    """Return the items that must match exactly."""
    return {
        'nodes': normalize_nodes(record.get('nodes', [])),
        'edges': sorted(record.get('tf', {}).get('edges', [])),
        'publisher_counts': dict(sorted(
            record.get('publisher_counts', {}).items())),
        'lifecycle': {n: record.get('lifecycle', {}).get(n)
                      for n in LIFECYCLE_NODES},
    }


def compare_records(a, b, tolerances=None):
    """Compare two records.

    Returns a list of (name, passed, detail): whether each record passes its
    own assertions, the exact items, the numeric items within tolerance, and
    the asserted rates within the rate tolerance.
    """
    tol = dict(TOLERANCES)
    if tolerances:
        tol.update(tolerances)
    results = []
    # Parity between two failed runs proves nothing: each record must pass
    # its own assertions, judged again here by this module's thresholds.
    for label, record in (('a', a), ('b', b)):
        failed = [n for n, passed, _ in check_record(record) if not passed]
        results.append(('record {} holds'.format(label), not failed,
                        'failed: {}'.format(failed) if failed else 'all hold'))
    ea, eb = exact_values(a), exact_values(b)
    for key in ea:
        results.append((key, ea[key] == eb[key],
                        '{} vs {}'.format(ea[key], eb[key])))

    va, vb = compared_values(a), compared_values(b)
    missing = [k for k in va if va[k] is None or vb[k] is None]
    if missing:
        results.append(('numeric', False, 'missing {}'.format(missing)))
        return results
    dpos = math.hypot(va['final_x_m'] - vb['final_x_m'],
                      va['final_y_m'] - vb['final_y_m'])
    results.append(('final_position', dpos <= tol['final_position_m'],
                    '{:.3f} m apart (<= {} m)'.format(
                        dpos, tol['final_position_m'])))
    dyaw = abs(math.degrees(math.remainder(
        math.radians(va['final_yaw_deg'] - vb['final_yaw_deg']),
        2.0 * math.pi)))
    results.append(('final_yaw', dyaw <= tol['final_yaw_deg'],
                    '{:.3f} deg apart (<= {} deg)'.format(
                        dyaw, tol['final_yaw_deg'])))
    d = abs(va['steady_speed_mps'] - vb['steady_speed_mps'])
    results.append(('steady_speed_mps', d <= tol['steady_speed_mps'],
                    '{:.4f} m/s apart (<= {} m/s)'.format(
                        d, tol['steady_speed_mps'])))
    # Information only: see the turn-rate note above TOLERANCES.
    d = abs(va['turn_rate_dps'] - vb['turn_rate_dps'])
    results.append(('turn_rate_dps', True,
                    '{:.4f} deg/s apart (information only, not compared)'
                    .format(d)))

    th = THRESHOLDS
    ra = dict(a.get('tf', {}).get('rates_hz', {}))
    rb = dict(b.get('tf', {}).get('rates_hz', {}))
    ra['/ben/odom'] = a.get('odom', {}).get('rate_hz', 0.0)
    rb['/ben/odom'] = b.get('odom', {}).get('rate_hz', 0.0)
    keys = [edge_name(p, c) for p, c in RATE_EDGES] + ['/ben/odom']
    for key in keys:
        x, y = ra.get(key, 0.0), rb.get(key, 0.0)
        results.append(('rate ' + key,
                        _rate_ok(x, th['nav_rate_hz'], th['rate_tolerance'])
                        and _rate_ok(y, th['nav_rate_hz'],
                                     th['rate_tolerance']),
                        '{:.2f} Hz vs {:.2f} Hz'.format(x, y)))
    return results
