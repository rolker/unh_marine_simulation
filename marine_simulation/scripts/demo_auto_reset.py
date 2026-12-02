#!/usr/bin/env python3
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
The demo's automatic reset: one plain node that resets the demo when nobody is playing.

When the survey is mostly done and every boat has been left to its watchdog for a while
(``marine_simulation.auto_reset_core`` decides: the covered fraction of the target area at
least ``coverage_threshold`` and every boat ``AUTONOMOUS`` for ``all_auto_hold_s``, at most
once every ``min_interval_s``), it does what the one-click Reset of the operator's
``rqt_sim_tide`` panel does, in the panel's order: ``std_msgs/Bool`` true on
``/asv_sim/sim_reset`` (every boat back to its start, at rest), then the CUBE's
``std_srvs/Trigger`` ``/demo/mbes/cube_bathymetry/reset`` (a fresh grid), then, once the CUBE
has answered (or failed), the scorer's ``/coverage_assessment/reset`` (the score starts over).
The names are ``marine_simulation.demo_perspective``'s, the ones the panel is configured with.
A due reset is not started while the simulator does not subscribe to the reset topic or a
reset service is not up: half a reset would trigger the next one.

Every whole-demo reset, this node's or one seen on ``/asv_sim/sim_reset`` (the panel's), also
clears the boats' tracks in CAMP: ``CAMP_CLEAR_DELAY_S`` after it (the boats are back at their
starts by then, so the jump there is cleared too) it calls CAMP's ``std_srvs/Trigger``
``/camp/clear_tracks``, without waiting and logging CAMP's answer. CAMP not running is not a
problem for the reset: it is logged once (and once when it is back), never waited for. A
boat's own ``/asv_sim/<boat>/sim_reset`` (the keeper's) clears nothing.

Topics:

- in: ``/<boat>/demo_watchdog/state`` (``std_msgs/String``, latched JSON, ``state``) of every
  boat in ``boats``; ``/coverage_assessment`` (``marine_interfaces/CoverageAssessment``,
  reliable and transient local, the latest per ``area.id``); ``/asv_sim/sim_reset``
  (``std_msgs/Bool``: a reset by somebody else, the operator's panel, also starts the minimum
  interval and forgets the assessments held).
- out: ``/asv_sim/sim_reset`` and the three ``Trigger`` calls above; ``demo_auto_reset/state``
  (``std_msgs/String``, latched JSON: the parameters, the coverage, each boat's state and
  how long it has been autonomous, the time since the last reset, the decision and its
  reason), every second and on a change of decision.

Parameters: ``boats`` (names, read only; the launch passes the boats that run) and the live
ones of ``auto_reset_core.Params``: ``enabled``, ``coverage_threshold``, ``all_auto_hold_s``,
``min_interval_s``, ``state_timeout_s`` (``ros2 param set /demo/demo_auto_reset ...``; a bad
value is refused with the reason and the old one kept). Every change of decision is logged,
and the current one again every ``LOG_REPEAT_S``.
"""

import time

from marine_interfaces.msg import CoverageAssessment
from marine_simulation import auto_reset_core as core_module
from marine_simulation import demo_perspective
from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult
import rclpy
from rclpy.exceptions import ParameterUninitializedException
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

TICK_S = 0.5
STATUS_S = 1.0
# The decision is logged when it changes and again this often while it stays the same.
LOG_REPEAT_S = 60.0
# A reset service that has not answered in this long counts as failed; the next step runs.
CALL_TIMEOUT_S = 10.0

SIM_RESET_TOPIC = demo_perspective.SIM_RESET_TOPIC
CUBE_RESET_SERVICE = demo_perspective.CUBE_RESET_SERVICE
SCORER_RESET_SERVICE = demo_perspective.SCORER_RESET_SERVICE
COVERAGE_TOPIC = '/' + demo_perspective.COVERAGE_TOPIC.lstrip('/')
# CAMP's node-private ~/clear_tracks (camp PlatformManager); the demo starts CAMP as node
# ``camp`` in the root namespace (demo_support.CAMP_NODE_NAME).
CAMP_CLEAR_TRACKS_SERVICE = '/camp/clear_tracks'
# CAMP's tracks are cleared this long after a whole-demo reset: the boats have been put back
# by then, so the line from where a boat was to its start goes with the rest of its track.
CAMP_CLEAR_DELAY_S = 2.0

# the panel's reset publisher (rqt_sim_tide tide_widget.RESET_QOS); asv_sim subscribes reliable
RESET_QOS = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                       history=HistoryPolicy.KEEP_LAST, depth=1)
LATCHED = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     history=HistoryPolicy.KEEP_LAST, depth=1)
# the scorer keeps its last 100 assessments latched (coverage_assessment README, rqt_coverage)
ASSESSMENT_QOS = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                            durability=DurabilityPolicy.TRANSIENT_LOCAL,
                            history=HistoryPolicy.KEEP_LAST, depth=100)


class DemoAutoReset(Node):
    """Reset the demo when the survey is mostly done and nobody is playing."""

    def __init__(self, clock=time.monotonic):
        super().__init__(core_module.NODE_NAME)
        self._monotonic = clock
        defaults = core_module.Params()
        self.declare_parameter('boats', [''], ParameterDescriptor(
            read_only=True, description='the boats that run (their watchdog states)'))
        for name in core_module.PARAM_NAMES:
            value = getattr(defaults, name)
            # numbers accept an int too (ros2 param set ... all_auto_hold_s 30)
            self.declare_parameter(name, value, ParameterDescriptor(
                dynamic_typing=not isinstance(value, bool)))
        try:
            boats = [b for b in self.get_parameter('boats').value if b]
        except ParameterUninitializedException:     # boats:=[] has no type: none given
            boats = []
        params = core_module.params_from(
            {name: self.get_parameter(name).value for name in core_module.PARAM_NAMES})
        self.core = core_module.AutoResetCore(boats, params,
                                              lambda text: self.get_logger().warning(text))
        self.add_on_set_parameters_callback(self._on_set_parameters)

        for boat in boats:
            self.create_subscription(
                String, core_module.WATCHDOG_STATE_TOPIC % boat,
                lambda msg, b=boat: self.core.on_state(b, msg.data, self._monotonic()), LATCHED)
        self.create_subscription(CoverageAssessment, COVERAGE_TOPIC, self.on_coverage,
                                 ASSESSMENT_QOS)
        self.reset_pub = self.create_publisher(Bool, SIM_RESET_TOPIC, RESET_QOS)
        self.create_subscription(Bool, SIM_RESET_TOPIC, self.on_sim_reset, RESET_QOS)
        self.cube_client = self.create_client(Trigger, CUBE_RESET_SERVICE)
        self.scorer_client = self.create_client(Trigger, SCORER_RESET_SERVICE)
        self.camp_client = self.create_client(Trigger, CAMP_CLEAR_TRACKS_SERVICE)
        self.status_pub = self.create_publisher(String, core_module.STATUS_TOPIC, LATCHED)

        self.decision = None
        self._logged_key = None
        self._logged_at = None
        self._generation = 0
        self._pending = None            # (generation, step, started) of the call under way
        self._steps = []
        self._own_reset_at = None
        self._camp_clear_at = None      # when CAMP's tracks are due to be cleared
        self._camp_missing = False      # CAMP's absence is logged once, not every reset
        self.create_timer(TICK_S, self.tick)
        self.create_timer(STATUS_S, self.publish_status)
        p = self.core.params
        self.get_logger().info(
            'automatic reset for %s: at %s coverage once every boat has been autonomous for '
            '%g s, at most every %g s%s'
            % (', '.join(boats), core_module.percent(p.coverage_threshold), p.all_auto_hold_s,
               p.min_interval_s, '' if p.enabled else ' (off: enabled false)'))

    # -- inputs ----------------------------------------------------------------------------------

    def on_coverage(self, msg):
        self.core.on_coverage(msg.area.id, msg.area_total, msg.area_covered)

    def on_sim_reset(self, msg):
        if not msg.data:
            return
        now = self._monotonic()
        self.schedule_camp_clear(now)   # ours or the panel's: either clears CAMP's tracks
        if self.core.in_progress or (self._own_reset_at is not None
                                     and now - self._own_reset_at < CALL_TIMEOUT_S):
            return                      # our own, already counted
        self.core.on_reset(now)
        self.get_logger().info('a reset on %s (the operator, or another node): the minimum '
                               'interval starts again' % SIM_RESET_TOPIC)

    def _on_set_parameters(self, parameters):
        values = {}
        for parameter in parameters:
            if parameter.name == 'boats':
                return SetParametersResult(successful=False, reason='boats is read only')
            if parameter.name in core_module.PARAM_NAMES:
                values[parameter.name] = parameter.value
        if not values:
            return SetParametersResult(successful=True)
        try:
            params = core_module.params_from(values, self.core.params)
        except (ValueError, TypeError) as error:
            return SetParametersResult(successful=False, reason=str(error))
        old = self.core.params
        self.core.set_params(params)
        for name in sorted(values):
            if getattr(old, name) != getattr(params, name):
                self.get_logger().info('%s: %r (was %r)'
                                       % (name, getattr(params, name), getattr(old, name)))
        return SetParametersResult(successful=True)

    # -- the decision ----------------------------------------------------------------------------

    def unavailable(self):
        """Return what a reset needs and cannot reach now (empty: everything is there)."""
        problems = []
        listeners = [i for i in self.get_subscriptions_info_by_topic(SIM_RESET_TOPIC)
                     if i.node_name == core_module.SIM_NODE_NAME]
        if not listeners:
            problems.append('%s has no %s subscribed' % (SIM_RESET_TOPIC,
                                                         core_module.SIM_NODE_NAME))
        for name, client in ((CUBE_RESET_SERVICE, self.cube_client),
                             (SCORER_RESET_SERVICE, self.scorer_client)):
            if not client.service_is_ready():
                problems.append('%s is not available' % name)
        return problems

    def tick(self):
        now = self._monotonic()
        if self._pending is not None and now - self._pending[2] > CALL_TIMEOUT_S:
            generation, step, _ = self._pending
            self._step_done(generation, step, False, 'no answer in %g s' % CALL_TIMEOUT_S)
        decision = self.core.evaluate(now)
        if decision.reset:
            problems = self.unavailable()
            if problems:
                decision = self.core.evaluate(now, problems)
        changed = self.decision is None or decision.key != self.decision.key
        self.decision = decision
        if decision.key != core_module.KEY_BUSY and (
                changed or self._logged_key != decision.key
                or now - self._logged_at >= LOG_REPEAT_S):
            self._logged_key, self._logged_at = decision.key, now
            # one severity per call site: rclpy refuses a call site that changes it
            if decision.key == core_module.KEY_UNAVAILABLE:
                self.get_logger().warning(decision.text)
            else:
                self.get_logger().info(decision.text)
        if decision.reset:
            self.start_reset(now)
        if self._camp_clear_at is not None and now >= self._camp_clear_at:
            self._camp_clear_at = None
            self.clear_camp_tracks()
        if changed:
            self.publish_status()

    def publish_status(self):
        snapshot = self.core.snapshot(self._monotonic(), self.decision)
        self.status_pub.publish(String(data=core_module.snapshot_json(snapshot)))

    # -- the reset: the rqt_sim_tide panel's steps, in its order -------------------------------

    def start_reset(self, now):
        """Boats first, then the grid, then the score, each logged as it answers."""
        self.core.begin_reset(now)
        self._own_reset_at = now
        self._generation += 1
        self._steps = []
        try:
            self.reset_pub.publish(Bool(data=True))
        except Exception as error:      # noqa: BLE001 - reported, and the steps go on
            self._steps.append((core_module.STEP_BOATS, False, repr(error)))
            self.get_logger().error('sim reset not sent: %r' % (error,))
        else:
            self._steps.append((core_module.STEP_BOATS, True, ''))
            self.get_logger().info('sim reset sent on %s: every boat back to its start'
                                   % SIM_RESET_TOPIC)
            self.schedule_camp_clear(now)   # not left to our own reset coming back to us
        # as the panel: the grid after the boats are back, the score after the grid
        self._call(core_module.STEP_GRID, self.cube_client, CUBE_RESET_SERVICE)

    def _call(self, step, client, service):
        generation = self._generation
        self._pending = (generation, step, self._monotonic())
        if not client.service_is_ready():
            self._step_done(generation, step, False, '%s is not available' % service)
            return
        try:
            future = client.call_async(Trigger.Request())
        except Exception as error:      # noqa: BLE001 - reported, and the steps go on
            self._step_done(generation, step, False, '%s call failed: %r' % (service, error))
            return
        future.add_done_callback(
            lambda f, g=generation, s=step, n=service: self._answered(g, s, n, f))

    def _answered(self, generation, step, service, future):
        try:
            response = future.result()
        except Exception as error:      # noqa: BLE001 - reported, not raised
            self._step_done(generation, step, False, '%s call failed: %r' % (service, error))
            return
        if response is None:
            self._step_done(generation, step, False, '%s returned nothing' % service)
            return
        self._step_done(generation, step, bool(response.success), str(response.message))

    def _step_done(self, generation, step, ok, message):
        if self._pending is None or self._pending[:2] != (generation, step):
            return                      # a late answer after its timeout, or an old reset's
        self._pending = None
        self._steps.append((step, ok, message))
        detail = ' (%s)' % message if message else ''
        if ok:
            self.get_logger().info('reset %s: ok%s' % (step, detail))
        else:
            self.get_logger().error('reset %s: FAILED%s' % (step, detail))
        if step == core_module.STEP_GRID:
            self._call(core_module.STEP_SCORE, self.scorer_client, SCORER_RESET_SERVICE)
            return
        self.core.end_reset()
        self.get_logger().info('automatic reset %d done: %s'
                               % (self.core.resets, core_module.report(self._steps)))
        self.publish_status()

    # -- CAMP's tracks: cleared after every whole-demo reset, never waited for -------------------

    def schedule_camp_clear(self, now):
        """Clear CAMP's tracks ``CAMP_CLEAR_DELAY_S`` from ``now`` (one clear per reset)."""
        self._camp_clear_at = now + CAMP_CLEAR_DELAY_S

    def clear_camp_tracks(self):
        """Ask CAMP to clear every boat's track; the answer is logged when it comes."""
        if not self.camp_client.service_is_ready():
            if not self._camp_missing:
                self._camp_missing = True
                self.get_logger().info(
                    'CAMP tracks not cleared: %s is not available (CAMP not running, or one '
                    'without the service); said once, until it is back'
                    % CAMP_CLEAR_TRACKS_SERVICE)
            return
        if self._camp_missing:
            self._camp_missing = False
            self.get_logger().info('%s is available again' % CAMP_CLEAR_TRACKS_SERVICE)
        try:
            future = self.camp_client.call_async(Trigger.Request())
        except Exception as error:      # noqa: BLE001 - reported, the reset is not affected
            self.get_logger().warning('CAMP tracks not cleared: %s call failed: %r'
                                      % (CAMP_CLEAR_TRACKS_SERVICE, error))
            return
        future.add_done_callback(self._camp_answered)

    def _camp_answered(self, future):
        try:
            response = future.result()
        except Exception as error:      # noqa: BLE001 - reported, not raised
            response, detail = None, 'call failed: %r' % (error,)
        else:
            detail = 'returned nothing' if response is None else str(response.message)
        if response is not None and response.success:
            self.get_logger().info('CAMP tracks: %s' % detail)
        else:
            self.get_logger().warning('CAMP tracks not cleared: %s %s'
                                      % (CAMP_CLEAR_TRACKS_SERVICE, detail))


def main(args=None):
    rclpy.init(args=args)
    try:
        node = DemoAutoReset()
    except ValueError as error:
        print('demo_auto_reset: %s' % error, flush=True)
        rclpy.try_shutdown()
        raise SystemExit(2)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass                    # SIGINT, or the SIGTERM launch sends on shutdown
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
