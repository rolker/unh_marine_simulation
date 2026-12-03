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

"""Run the reduced simulator and check the control loop end to end (#120).

asv_sim_loop_check starts ``ros2 launch asv_sim reduced_sim_launch.py`` in
its own process group, waits for the graph, drives the helm sequence of
asv_sim.reduced_loop, records what the boat and the transform tree did,
judges the record, writes it as JSON and stops the launch.

asv_sim_loop_check --compare a.json b.json compares two records (a Rolling
and a Jazzy run, or two runs on one machine) within reduced_loop.TOLERANCES.

Exit status: 0 when every assertion (or comparison) holds, 1 otherwise, 2
when the graph did not come up, 3 when stopped by SIGINT, SIGTERM or
SIGHUP. The launch is stopped on every exit path.
"""

import argparse
import json
import math
import os
import shutil
import signal
import subprocess
import sys
import tempfile
import threading
import time

from asv_sim import reduced_loop as rl
from lifecycle_msgs.srv import GetState
from marine_interfaces.msg import Helm
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy
from rclpy.qos import QoSProfile
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Bool
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage

NS = '/' + rl.NAMESPACE


def _stamp(header):
    return header.stamp.sec + header.stamp.nanosec * 1e-9


class LaunchProcess:
    """ros2 launch in its own process group, stopped on exit."""

    def __init__(self, noise, workdir):
        self.log_path = os.path.join(workdir, 'launch.log')
        env = dict(os.environ)
        # launch_ros writes its parameter files to TMPDIR; keep them in the
        # check's own directory, removed at exit.
        env['TMPDIR'] = workdir
        self._log = open(self.log_path, 'w')
        self.proc = subprocess.Popen(
            ['ros2', 'launch', 'asv_sim', 'reduced_sim_launch.py',
             'noise:=' + noise],
            stdout=self._log, stderr=subprocess.STDOUT, env=env,
            start_new_session=True)

    def stop(self):
        if self.proc.poll() is None:
            for sig, wait in ((signal.SIGINT, 20.0), (signal.SIGTERM, 5.0),
                              (signal.SIGKILL, 5.0)):
                try:
                    os.killpg(self.proc.pid, sig)
                except ProcessLookupError:
                    break
                try:
                    self.proc.wait(timeout=wait)
                    break
                except subprocess.TimeoutExpired:
                    continue
        # Respawned or orphaned children stay in the group.
        try:
            os.killpg(self.proc.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        self._log.close()

    def tail(self, lines=40):
        with open(self.log_path) as f:
            return ''.join(f.readlines()[-lines:])


class LoopCheck(Node):
    """Publishes the helm and the piloting mode; records odom, /tf, have_commands."""

    def __init__(self):
        super().__init__(rl.CHECK_NODE_NAME)
        self.lock = threading.Lock()
        self.odom = []          # (monotonic, stamp, x, y, yaw)
        self.tf = []            # (monotonic, stamp, parent, child)
        self.tf_positions = []  # (stamp, x, y) of POSE_POSITION_EDGE
        self.tf_orientations = []  # (stamp, yaw) of POSE_ORIENTATION_EDGE
        self.have_commands = []  # (monotonic, bool)
        self.mode_active = {}
        self.command = None     # (throttle, rudder) or None

        self.create_subscription(Odometry, NS + '/odom', self._odom, 50)
        self.create_subscription(TFMessage, '/tf', self._tf, 100)
        self.create_subscription(
            Bool, '/asv_sim/' + rl.NAMESPACE + '/have_commands',
            self._have_commands, 10)
        latched = QoSProfile(depth=1,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for mode in ('standby', 'manual'):
            self.create_subscription(
                Bool, NS + '/piloting_mode/' + mode + '/active',
                lambda msg, m=mode: self._mode_active(m, msg), latched)
        self.mode_pub = self.create_publisher(
            String, NS + '/piloting_mode', 1)
        self.helm_pub = self.create_publisher(
            Helm, NS + '/piloting_mode/manual/helm', 10)
        self.create_timer(1.0 / rl.HELM_RATE_HZ, self._send_helm)
        self.state_clients = {
            n: self.create_client(GetState, n + '/get_state')
            for n in rl.LIFECYCLE_NODES}

    def _odom(self, msg):
        q = msg.pose.pose.orientation
        sample = (time.monotonic(), _stamp(msg.header),
                  msg.pose.pose.position.x, msg.pose.pose.position.y,
                  rl.yaw_from_quaternion(q.x, q.y, q.z, q.w))
        with self.lock:
            self.odom.append(sample)

    def _tf(self, msg):
        now = time.monotonic()
        with self.lock:
            for t in msg.transforms:
                edge = (t.header.frame_id, t.child_frame_id)
                stamp = _stamp(t.header)
                self.tf.append((now, stamp, edge[0], edge[1]))
                if edge == rl.POSE_POSITION_EDGE:
                    v = t.transform.translation
                    self.tf_positions.append((stamp, v.x, v.y))
                elif edge == rl.POSE_ORIENTATION_EDGE:
                    q = t.transform.rotation
                    self.tf_orientations.append(
                        (stamp, rl.yaw_from_quaternion(q.x, q.y, q.z, q.w)))

    def _have_commands(self, msg):
        with self.lock:
            self.have_commands.append((time.monotonic(), bool(msg.data)))

    def _mode_active(self, mode, msg):
        with self.lock:
            self.mode_active[mode] = bool(msg.data)

    def _send_helm(self):
        command = self.command
        if command is None:
            return None
        msg = Helm()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.throttle = float(command[0])
        msg.rudder = float(command[1])
        with self.lock:
            self.helm_pub.publish(msg)
        return _stamp(msg.header)

    def send_helm_now(self):
        return self._send_helm()

    def now_stamp(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # --- graph -------------------------------------------------------------

    def node_names(self):
        out = []
        for name, ns in self.get_node_names_and_namespaces():
            out.append(ns.rstrip('/') + '/' + name)
        return out

    def endpoint_nodes(self, infos):
        return sorted(i.node_namespace.rstrip('/') + '/' + i.node_name
                      for i in infos)

    def lifecycle_states(self, timeout=2.0):
        states = {}
        for name, client in self.state_clients.items():
            if not client.wait_for_service(timeout_sec=timeout):
                states[name] = None
                continue
            future = client.call_async(GetState.Request())
            deadline = time.monotonic() + timeout
            while not future.done() and time.monotonic() < deadline:
                time.sleep(0.02)
            result = future.result() if future.done() else None
            states[name] = result.current_state.label if result else None
        return states

    def snapshot(self):
        tf_pubs = self.endpoint_nodes(
            self.get_publishers_info_by_topic('/tf'))
        tf_subs = self.endpoint_nodes(
            self.get_subscriptions_info_by_topic('/tf'))
        counts = {}
        for topic in rl.COUNTED_TOPICS:
            pubs = self.endpoint_nodes(
                self.get_publishers_info_by_topic(topic))
            counts[topic] = len(rl.without_check_node(pubs))
        return {
            'nodes': rl.normalize_nodes(self.node_names()),
            'tf_publishers': rl.without_check_node(tf_pubs),
            'tf_subscribers': rl.without_check_node(tf_subs),
            'publisher_counts': counts,
        }

    def control_links(self):
        """Return {link: matched} for reduced_loop.CONTROL_LINKS."""
        out = {}
        for topic, publisher, subscriber in rl.CONTROL_LINKS:
            pubs = self.endpoint_nodes(self.get_publishers_info_by_topic(topic))
            subs = self.endpoint_nodes(
                self.get_subscriptions_info_by_topic(topic))
            out[rl.link_name(topic, publisher, subscriber)] = (
                publisher in pubs and subscriber in subs)
        return out

    # --- helpers for the main thread ---------------------------------------

    def set_mode(self, mode, timeout=10.0):
        """Publish mode until <mode>/active reads true; return whether it did."""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if self.mode_pub.get_subscription_count() > 0:
                self.mode_pub.publish(String(data=mode))
            time.sleep(0.5)
            with self.lock:
                if self.mode_active.get(mode):
                    return True
        return False

    def tf_poses(self):
        with self.lock:
            return rl.join_pose(list(self.tf_positions),
                                list(self.tf_orientations))

    def odom_all(self):
        with self.lock:
            return sorted((s[1], s[2], s[3], s[4]) for s in self.odom)

    def tf_stamps(self):
        edges = {}
        with self.lock:
            for _, stamp, parent, child in self.tf:
                edges.setdefault(rl.edge_name(parent, child), []).append(stamp)
        return edges

    def edges_seen(self):
        with self.lock:
            return sorted({rl.edge_name(p, c) for _, _, p, c in self.tf})

    def have_commands_between(self, start, end):
        with self.lock:
            return [v for t, v in self.have_commands if start <= t <= end]


def _wait_ready(node, launch, timeout):
    """Wait for both lifecycle nodes active, all nodes, odom and /tf."""
    deadline = time.monotonic() + timeout
    status = 'not started'
    while time.monotonic() < deadline:
        if launch.proc.poll() is not None:
            return False, 'the launch exited with {}'.format(
                launch.proc.returncode)
        nodes = rl.normalize_nodes(node.node_names())
        missing = sorted(set(rl.EXPECTED_NODES) - set(nodes))
        with node.lock:
            have_odom = bool(node.odom)
            have_tf = bool(node.tf)
        states = node.lifecycle_states(timeout=1.0) if not missing else {}
        inactive = [n for n in rl.LIFECYCLE_NODES
                    if states.get(n) != 'active']
        if not missing and not inactive and have_odom and have_tf:
            return True, 'ready'
        status = 'missing nodes {}, not active {}, odom {}, /tf {}'.format(
            missing, inactive, have_odom, have_tf)
        time.sleep(0.5)
    return False, status


def _leg(node, throttle, rudder, seconds):
    """Run one leg; return its wall window, its first helm's stamp, its end stamp."""
    node.command = (throttle, rudder)
    start = time.monotonic()
    # The leg starts with a helm sent now, not at the timer's next tick.
    start_stamp = node.send_helm_now()
    time.sleep(seconds)
    return start, time.monotonic(), start_stamp, node.now_stamp()


class _Stop(BaseException):
    """Raised in the main thread by SIGINT, SIGTERM or SIGHUP.

    A BaseException, like KeyboardInterrupt, so that no ``except Exception``
    on the way can swallow it.
    """


def _raise_stop(signum, frame):
    raise _Stop(signal.Signals(signum).name)


def _teardown(steps):
    """Run every teardown step, even when an earlier one raises."""
    for step in steps:
        try:
            step()
        except Exception as error:  # noqa: B902 - teardown must go on
            print('teardown: {}'.format(error), file=sys.stderr)


def run(args):
    # The launch runs in its own session, so a signal to this process does
    # not reach it: every exit path, signals included, must stop it here.
    previous = {sig: signal.signal(sig, _raise_stop)
                for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)}
    workdir = launch = node = executor = spinner = None
    record = None
    try:
        workdir = tempfile.mkdtemp(prefix='asv_sim_loop_check_')
        launch = LaunchProcess(args.noise, workdir)
        # rclpy's own handlers would only shut the context down; ours stop
        # the run and tear everything down.
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        node = LoopCheck()
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        spinner = threading.Thread(target=executor.spin, daemon=True)
        spinner.start()
        ok, status = _wait_ready(node, launch, args.ready_timeout)
        if not ok:
            print('graph not ready: ' + status, file=sys.stderr)
            print(launch.tail(), file=sys.stderr)
            return 2
        record = _drive(node, args)
    except _Stop as stop:
        print('stopped by {}'.format(stop), file=sys.stderr)
        return 3
    finally:
        # First: no signal may interrupt the teardown, nor raise _Stop here.
        for sig in previous:
            signal.signal(sig, signal.SIG_IGN)
        steps = []
        if node is not None:
            steps.append(lambda: setattr(node, 'command', None))
        if executor is not None:
            steps.append(executor.shutdown)
        if spinner is not None:
            steps.append(lambda: spinner.join(timeout=5.0))
        if node is not None:
            steps.append(node.destroy_node)
        steps.append(rclpy.try_shutdown)
        if launch is not None:
            steps.append(launch.stop)
        if workdir is not None:
            steps.append(lambda: shutil.rmtree(workdir, ignore_errors=True))
        _teardown(steps)
        for sig, handler in previous.items():
            signal.signal(sig, handler)

    checks = rl.check_record(record)
    record['checks'] = [{'name': n, 'passed': p, 'detail': d}
                        for n, p, d in checks]
    if args.out:
        with open(args.out, 'w') as f:
            json.dump(record, f, indent=2, sort_keys=True)
    skew = record['odom']['skew']
    print('INFO odom pose vs /tf at the same stamp (not asserted): '
          '{} samples, {}; position error median {:.3f} m, max {:.3f} m; '
          'yaw error max {:.2f} deg'.format(
              skew['samples'], skew['counts'],
              skew['position_error_m']['median'],
              skew['position_error_m']['max'], skew['yaw_error_deg_max']))
    return _report(checks)


def _drive(node, args):
    """Run the helm sequence on a ready graph and return the record."""
    lifecycle = node.lifecycle_states()
    graph = node.snapshot()

    legs = {}
    windows = {}
    mode_ok = False
    helm_matched = False
    links = {}
    current_mode = None
    for leg, mode, seconds, throttle, rudder in rl.HELM_SEQUENCE:
        if leg == 'turn':
            rudder = args.turn_rudder
        if mode != current_mode:
            # No helm while the mode changes: each leg starts from the
            # mode it names, confirmed on <mode>/active (transient_local).
            node.command = None
            mode_ok = node.set_mode(mode)
            current_mode = mode
            if mode == 'standby':
                # The helm publisher must be matched with helm_manager,
                # or the gating test would pass for the wrong reason.
                deadline = time.monotonic() + 10.0
                while (node.helm_pub.get_subscription_count() == 0
                       and time.monotonic() < deadline):
                    time.sleep(0.1)
                helm_matched = node.helm_pub.get_subscription_count() > 0
                if not helm_matched:
                    print('helm publisher not matched with helm_manager',
                          file=sys.stderr)
                # And the path downstream of helm_manager.
                while (not all(node.control_links().values())
                       and time.monotonic() < deadline):
                    time.sleep(0.1)
                links = node.control_links()
            if not mode_ok:
                print('piloting mode {} not confirmed active'.format(mode),
                      file=sys.stderr)
        start, end, start_stamp, end_stamp = _leg(
            node, throttle, rudder, seconds)
        windows[leg] = (start, end)
        metrics = {'mode': mode, 'mode_active': mode_ok,
                   'throttle': throttle, 'rudder': rudder,
                   'start_stamp': start_stamp,
                   'end_stamp': end_stamp}
        if leg == 'standby':
            metrics['helm_matched'] = helm_matched
            metrics['links'] = links
            hc = node.have_commands_between(*windows[leg])
            metrics['have_commands_samples'] = len(hc)
            metrics['have_commands_true'] = sum(1 for v in hc if v)
        legs[leg] = metrics
    node.command = None

    # Rates over the straight leg, by message stamp: the count inside the
    # window over the window's length.
    window = (legs['straight']['start_stamp'], legs['straight']['end_stamp'])
    rates = {k: rl.window_rate(v, *window)
             for k, v in node.tf_stamps().items()}
    odom_rate = rl.window_rate([s[0] for s in node.odom_all()], *window)
    # Motion from the stamped /tf pose, by each leg's stamp window.
    poses = node.tf_poses()
    for leg in legs.values():
        leg.update(rl.leg_metrics(
            rl.between(poses, leg['start_stamp'], leg['end_stamp'])))
    final_time = legs['turn']['start_stamp'] + rl.FINAL_POSE_ELAPSED_S
    final = rl.interpolate_pose(poses, final_time)
    if final is None:
        final = (math.nan, math.nan, math.nan)
    # Reported, not asserted: /ben/odom's pose against /tf at the same stamp
    # while the boat moves.
    skew = rl.odom_skew(node.odom_all(), poses,
                        legs['straight']['start_stamp'],
                        legs['turn']['end_stamp'])
    return {
        'ros_distro': os.environ.get('ROS_DISTRO', ''),
        'noise': args.noise,
        'noise_params': rl.NOISE_SETS[args.noise],
        'sequence': [list(s) for s in rl.HELM_SEQUENCE],
        'turn_rudder': args.turn_rudder,
        'nodes': graph['nodes'],
        'lifecycle': lifecycle,
        'publisher_counts': graph['publisher_counts'],
        'tf': {
            'publishers': graph['tf_publishers'],
            'subscribers': graph['tf_subscribers'],
            'edges': node.edges_seen(),
            'rates_hz': rates,
        },
        'odom': {'rate_hz': odom_rate, 'skew': skew},
        'legs': legs,
        'final': {'x_m': final[0], 'y_m': final[1],
                  'yaw_deg': math.degrees(final[2]),
                  'elapsed_s': rl.FINAL_POSE_ELAPSED_S},
    }


def _report(results):
    failed = 0
    for name, passed, detail in results:
        print('{} {}: {}'.format('PASS' if passed else 'FAIL', name, detail))
        failed += 0 if passed else 1
    print('{} of {} hold'.format(len(results) - failed, len(results)))
    return 0 if failed == 0 else 1


def compare(paths):
    with open(paths[0]) as f:
        a = json.load(f)
    with open(paths[1]) as f:
        b = json.load(f)
    print('{} ({}) vs {} ({})'.format(paths[0], a.get('ros_distro'),
                                      paths[1], b.get('ros_distro')))
    return _report(rl.compare_records(a, b))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--out', help='write the record to this JSON file')
    parser.add_argument('--noise', choices=sorted(rl.NOISE_SETS),
                        default='zero', help='noise:= of the launch')
    parser.add_argument(
        '--turn-rudder', type=float,
        default=[s for s in rl.HELM_SEQUENCE if s[0] == 'turn'][0][4],
        help='rudder of the turn leg (a negative value must fail the '
        'starboard assertion)')
    parser.add_argument('--ready-timeout', type=float, default=60.0,
                        help='seconds to wait for the graph')
    parser.add_argument('--compare', nargs=2, metavar=('A', 'B'),
                        help='compare two records instead of running')
    args = parser.parse_args(argv)
    if args.compare:
        return compare(args.compare)
    return run(args)


if __name__ == '__main__':
    sys.exit(main())
