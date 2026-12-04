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

"""The reduced control-loop check's assertion and compare logic (#120).

Pure: synthetic records through asv_sim.reduced_loop, no ROS graph and no
ROS import, so it runs under colcon test with the declared dependencies.
"""

import copy
import math

from asv_sim import reduced_loop as rl
import pytest


def _good_record():
    rates = {rl.edge_name(p, c): 5.0 for p, c in rl.EXPECTED_EDGES}
    return {
        'ros_distro': 'rolling',
        'noise': 'zero',
        'nodes': list(rl.EXPECTED_NODES) + ['/loop_check',
                                            '/launch_ros_12345'],
        'lifecycle': dict.fromkeys(rl.LIFECYCLE_NODES, 'active'),
        'publisher_counts': dict.fromkeys(rl.COUNTED_TOPICS, 1),
        'tf': {
            'publishers': [rl.MRU_TRANSFORM_NODE],
            'subscribers': [rl.MRU_TRANSFORM_NODE, '/loop_check'],
            'edges': sorted(rates),
            'rates_hz': rates,
        },
        'odom': {'rate_hz': 5.0},
        'legs': {
            'standby': {'samples': 25, 'displacement_m': 0.0,
                        'mode_active': True, 'helm_matched': True,
                        'links': dict.fromkeys(
                            (rl.link_name(*k) for k in rl.CONTROL_LINKS),
                            True),
                        'have_commands_samples': 100,
                        'have_commands_true': 0},
            'straight': {'samples': 100, 'distance_m': 44.0,
                         'mode_active': True,
                         'yaw_change_deg': 0.02, 'steady_speed_mps': 2.29},
            'turn': {'samples': 100, 'yaw_change_deg': -156.5,
                     'mode_active': True,
                     'yaw_rate_dps': -7.9},
        },
        'final': {'x_m': 61.0, 'y_m': -1.2, 'yaw_deg': -126.5},
    }


def _failed(record):
    return sorted(n for n, passed, _ in rl.check_record(record) if not passed)


def test_good_record_passes():
    assert _failed(_good_record()) == []


def test_check_node_and_launch_ros_ignored():
    assert rl.normalize_nodes(
        ['/asv_sim', '/loop_check', '/launch_ros_2053709',
         '/_ros2cli_daemon_78_abc']) == ['/asv_sim']


def test_wrong_turn_sign_fails():
    record = _good_record()
    record['legs']['turn']['yaw_change_deg'] = 150.0
    assert _failed(record) == ['turn_starboard']


def test_no_motion_fails():
    record = _good_record()
    record['legs']['straight']['distance_m'] = 0.1
    assert _failed(record) == ['straight_moves']


def test_heading_drift_on_straight_fails():
    record = _good_record()
    record['legs']['straight']['yaw_change_deg'] = -5.0
    assert _failed(record) == ['straight_holds_heading']


def test_standby_motion_fails():
    record = _good_record()
    record['legs']['standby']['displacement_m'] = 5.0
    assert _failed(record) == ['standby_no_motion']


def test_standby_commands_fail():
    record = _good_record()
    record['legs']['standby']['have_commands_true'] = 3
    assert _failed(record) == ['standby_no_commands']


def test_standby_mode_not_confirmed_fails():
    record = _good_record()
    record['legs']['standby']['mode_active'] = False
    assert _failed(record) == ['standby_mode_active']


def test_helm_not_matched_fails():
    record = _good_record()
    record['legs']['standby']['helm_matched'] = False
    assert _failed(record) == ['standby_helm_matched']


@pytest.mark.parametrize('leg', ['straight', 'turn'])
def test_manual_mode_not_confirmed_fails(leg):
    record = _good_record()
    record['legs'][leg]['mode_active'] = False
    assert _failed(record) == ['manual_mode_active']


def test_broken_control_link_fails():
    record = _good_record()
    key = rl.link_name(*rl.CONTROL_LINKS[1])
    record['legs']['standby']['links'][key] = False
    assert _failed(record) == ['control_links']


def test_two_tf_publishers_fail():
    record = _good_record()
    record['tf']['publishers'].append('/ben/robot_state_publisher')
    assert _failed(record) == ['tf_one_publisher']


def test_listener_node_fails():
    record = _good_record()
    record['tf']['subscribers'].append(
        '/transform_listener_impl_5a5a5a5a5a5a')
    assert _failed(record) == ['tf_no_listener_node']


def test_hidden_tf_publisher_fails():
    record = _good_record()
    record['tf']['publishers'].append('/_hidden_broadcaster')
    assert _failed(record) == ['tf_one_publisher']


def test_hidden_tf_listener_fails():
    record = _good_record()
    record['tf']['subscribers'].append('/_hidden_listener')
    assert _failed(record) == ['tf_no_listener_node']


def test_missing_edge_fails():
    record = _good_record()
    record['tf']['edges'].remove(rl.edge_name('ben/map', 'ben/odom'))
    assert _failed(record) == ['tf_edges']


def test_slow_rate_fails():
    record = _good_record()
    record['odom']['rate_hz'] = 4.0
    assert _failed(record) == ['rate /ben/odom']


def test_missing_node_fails():
    record = _good_record()
    record['nodes'].remove('/ben/helm_manager')
    assert _failed(record) == ['nodes']


def test_duplicate_node_fails():
    record = _good_record()
    record['nodes'].append('/ben/helm_manager')
    assert _failed(record) == ['nodes']


def test_inactive_lifecycle_fails():
    record = _good_record()
    record['lifecycle']['/ben/asv_helm'] = 'inactive'
    assert _failed(record) == ['lifecycle_active']


def test_compare_identical_passes():
    a = _good_record()
    assert all(p for _, p, _ in rl.compare_records(a, copy.deepcopy(a)))


def test_compare_ignores_check_nodes():
    a = _good_record()
    b = copy.deepcopy(a)
    b['nodes'] = list(rl.EXPECTED_NODES) + ['/launch_ros_999']
    assert all(p for _, p, _ in rl.compare_records(a, b))


@pytest.mark.parametrize('key, path, delta', [
    ('final_position', ('final', 'x_m'), 10.0),
    ('final_yaw', ('final', 'yaw_deg'), 10.0),
    ('steady_speed_mps', ('legs', 'straight', 'steady_speed_mps'), 1.0),
])
def test_compare_outside_tolerance_fails(key, path, delta):
    a = _good_record()
    b = copy.deepcopy(a)
    target = b
    for p in path[:-1]:
        target = target[p]
    target[path[-1]] += delta
    failed = [n for n, p, _ in rl.compare_records(a, b) if not p]
    assert failed == [key]


def test_compare_turn_rate_is_information_only():
    # The leg's turn rate depends on /tf sample phase (a whole 0.2 s period),
    # so --compare reports it but never fails on it; final_yaw guards the turn.
    a = _good_record()
    b = copy.deepcopy(a)
    b['legs']['turn']['yaw_rate_dps'] += 0.06
    results = {n: (p, d) for n, p, d in rl.compare_records(a, b)}
    assert all(p for p, _ in results.values())
    passed, detail = results['turn_rate_dps']
    assert passed and '0.0600 deg/s apart' in detail
    assert 'information only' in detail
    assert 'turn_rate_dps' not in rl.TOLERANCES


@pytest.mark.parametrize('which', ['a', 'b'])
def test_compare_fails_when_a_record_fails_its_checks(which):
    a = _good_record()
    b = copy.deepcopy(a)
    bad = a if which == 'a' else b
    bad['legs']['turn']['yaw_change_deg'] = 150.0
    failed = [n for n, p, _ in rl.compare_records(a, b) if not p]
    assert 'record {} holds'.format(which) in failed


def test_compare_exact_items_differ():
    a = _good_record()
    b = copy.deepcopy(a)
    b['publisher_counts']['/tf'] = 2
    failed = [n for n, p, _ in rl.compare_records(a, b) if not p]
    assert failed == ['publisher_counts']


def test_final_yaw_compared_across_wrap():
    a = _good_record()
    b = copy.deepcopy(a)
    a['final']['yaw_deg'] = 179.9
    b['final']['yaw_deg'] = -179.9
    failed = [n for n, p, _ in rl.compare_records(a, b) if not p]
    assert failed == []


def test_leg_metrics_from_positions():
    # 1 m/s east for 10 s, then a quarter turn to starboard (yaw decreasing).
    samples = [(t * 0.2, t * 0.2, 0.0, 0.0) for t in range(51)]
    m = rl.leg_metrics(samples)
    assert m['distance_m'] == pytest.approx(10.0)
    assert m['steady_speed_mps'] == pytest.approx(1.0)
    assert m['yaw_change_deg'] == pytest.approx(0.0)
    turn = [(t * 0.2, 0.0, 0.0, -math.radians(9.0) * t * 0.2)
            for t in range(51)]
    assert rl.leg_metrics(turn)['yaw_change_deg'] == pytest.approx(-90.0)
    assert rl.leg_metrics(turn)['yaw_rate_dps'] == pytest.approx(-9.0)


def test_leg_metrics_unwraps_yaw():
    yaws = [math.radians(a) for a in (170.0, 179.0, -172.0, -163.0)]
    samples = [(i * 1.0, 0.0, 0.0, y) for i, y in enumerate(yaws)]
    assert rl.leg_metrics(samples)['yaw_change_deg'] == pytest.approx(27.0)


def test_leg_metrics_too_few_samples():
    assert rl.leg_metrics([(0.0, 0.0, 0.0, 0.0)])['samples'] == 1


def test_yaw_from_quaternion():
    half = math.radians(30.0) / 2.0
    assert math.degrees(rl.yaw_from_quaternion(
        0.0, 0.0, math.sin(half), math.cos(half))) == pytest.approx(30.0)


def test_interpolate_pose_between_bracketing_samples():
    samples = [(10.0, 0.0, 0.0, math.radians(10.0)),
               (10.2, 1.0, 2.0, math.radians(20.0))]
    x, y, yaw = rl.interpolate_pose(samples, 10.05)
    assert (x, y) == pytest.approx((0.25, 0.5))
    assert math.degrees(yaw) == pytest.approx(12.5)
    assert rl.interpolate_pose(samples, 9.9) is None
    assert rl.interpolate_pose(samples, 10.3) is None


def test_interpolate_pose_yaw_across_wrap():
    samples = [(0.0, 0.0, 0.0, math.radians(175.0)),
               (1.0, 0.0, 0.0, math.radians(-175.0))]
    _, _, yaw = rl.interpolate_pose(samples, 0.75)
    assert math.degrees(yaw) == pytest.approx(-177.5)


def test_missing_final_pose_fails():
    record = _good_record()
    record['final']['x_m'] = float('nan')
    assert _failed(record) == ['final_pose']


def _track(stamps, speed=2.0):
    """Poses moving east at speed m/s, yaw 0, at the given stamps."""
    return [(t, speed * t, 0.0, 0.0) for t in stamps]


def test_join_pose_by_stamp_and_interpolated_yaw():
    positions = [(0.0, 0.0, 0.0), (0.2, 1.0, 0.0), (0.3, 2.0, 0.0)]
    orientations = [(0.0, 0.0), (0.2, math.radians(10.0)),
                    (0.4, math.radians(30.0))]
    joined = rl.join_pose(positions, orientations)
    assert [p[0] for p in joined] == [0.0, 0.2, 0.3]
    assert math.degrees(joined[1][3]) == pytest.approx(10.0)
    assert math.degrees(joined[2][3]) == pytest.approx(20.0)


def test_join_pose_drops_positions_outside_orientations():
    joined = rl.join_pose([(0.0, 0.0, 0.0), (5.0, 1.0, 0.0)],
                          [(0.0, 0.0), (1.0, 0.0)])
    assert [p[0] for p in joined] == [0.0]


def test_odom_skew_aligned():
    stamps = [i * 0.2 for i in range(50)]
    poses = _track(stamps)
    skew = rl.odom_skew(_track(stamps), poses, 1.0, 9.0)
    assert skew['counts']['aligned'] == skew['samples'] > 0
    assert skew['position_error_m']['max'] == pytest.approx(0.0)


def test_odom_skew_one_period_late():
    stamps = [i * 0.2 for i in range(50)]
    poses = _track(stamps)
    # The pose of the previous navigation step under the new stamp.
    odom = [(t, 2.0 * (t - 0.2), 0.0, 0.0) for t in stamps]
    skew = rl.odom_skew(odom, poses, 1.0, 9.0)
    assert skew['counts']['one_period_late'] == skew['samples'] > 0
    assert skew['position_error_m']['median'] == pytest.approx(0.4)


def test_odom_skew_other_and_unbracketed():
    stamps = [i * 0.2 for i in range(50)]
    poses = _track(stamps)
    odom = [(1.0, 0.0, 5.0, 0.0), (20.0, 0.0, 0.0, 0.0)]
    skew = rl.odom_skew(odom, poses, 0.0, 30.0)
    assert skew['counts']['other'] == 1
    assert skew['counts']['unbracketed'] == 1


def test_window_rate():
    stamps = [100.0 + i * 0.2 for i in range(100)]
    assert rl.window_rate(stamps, 100.0, 120.0) == pytest.approx(5.0)
    # Two messages, then a stall, is not 5 Hz.
    assert rl.window_rate(stamps[:2], 100.0, 120.0) == pytest.approx(0.1)
    assert rl.window_rate(stamps, 120.0, 120.0) == 0.0


def test_zero_noise_set_zeroes_current():
    assert rl.ZERO_NOISE_PARAMS['environment.current.speed'] == 0.0
    assert all(v == 0.0 for v in rl.ZERO_NOISE_PARAMS.values())
