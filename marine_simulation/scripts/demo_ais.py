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
Simulated AIS of the demo: one plain node that lets every boat see the others as AIS targets.

For each boat in ``boats`` it keeps the latest message of the boat's own navigation (in:
``/<boat>/sensors/nav/position``, ``sensor_msgs/NavSatFix``; ``/<boat>/sensors/nav/orientation``,
``sensor_msgs/Imu``; ``/<boat>/sensors/nav/velocity``,
``geometry_msgs/TwistWithCovarianceStamped``, in body axes, which this node turns to east and
north with the latest orientation) and every ``report_period`` seconds publishes
each boat's report, a ``marine_ais_msgs/AISContact``, on ``/<other>/ais/contacts`` of every
other boat (out), never on its own. What a contact holds
and why is ``marine_simulation.ais_core``; this file only connects it to topics. The callbacks
only keep the message; the work is done once per report.

Parameters: ``boats`` (names) and ``mmsis`` (one per boat, the same order:
``ais_core.mmsis``), ``length`` and ``beam`` (the hull, metres), ``report_period`` (seconds,
default ``ais_core.REPORT_PERIOD_S``) and ``max_fix_age`` (seconds, default
``ais_core.MAX_FIX_AGE_S``: a boat whose fix is older is not reported). A bad value is refused
at start with the reason.
"""

import math

from geometry_msgs.msg import Point32, TwistWithCovarianceStamped
from marine_ais_msgs.msg import AISContact
from marine_simulation import ais_core
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, NavSatFix

# How often a boat that has no fresh fix is logged (seconds).
NO_FIX_LOG_PERIOD_S = 30.0


def _ns(stamp) -> int:
    return stamp.sec * 1000000000 + stamp.nanosec


def _positive(value, what: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)) \
            or not math.isfinite(value) or value <= 0.0:
        raise ValueError('%s must be a positive number of seconds, got %r' % (what, value))
    return float(value)


class DemoAis(Node):
    """Publish every boat's AIS report to every other boat."""

    def __init__(self):
        super().__init__('demo_ais')
        self.boats = list(self.declare_parameter('boats', ['']).value)
        self.mmsis = list(self.declare_parameter('mmsis', [0]).value)
        length = self.declare_parameter('length', 35.0).value
        beam = self.declare_parameter('beam', 15.0).value
        self.report_period = _positive(
            self.declare_parameter('report_period', ais_core.REPORT_PERIOD_S).value,
            'report_period')
        self.max_fix_age = _positive(
            self.declare_parameter('max_fix_age', ais_core.MAX_FIX_AGE_S).value, 'max_fix_age')
        if not self.boats or '' in self.boats or len(set(self.boats)) != len(self.boats):
            raise ValueError('boats must be distinct boat names, got %r' % self.boats)
        if len(self.mmsis) != len(self.boats) or len(set(self.mmsis)) != len(self.mmsis) \
                or not all(0 < m < 2 ** 32 for m in self.mmsis):
            raise ValueError('mmsis must be one distinct MMSI per boat, got %r for %r'
                             % (self.mmsis, self.boats))
        self.footprint = ais_core.body_footprint(length, beam)
        self.dimensions = ais_core.static_dimensions(length, beam)

        self.latest = {b: {} for b in self.boats}
        self.publishers_ = {}
        self._no_fix_logged = {}
        for boat in self.boats:
            for kind, msg_type, topic in (
                    ('position', NavSatFix, ais_core.POSITION_TOPIC),
                    ('orientation', Imu, ais_core.ORIENTATION_TOPIC),
                    ('velocity', TwistWithCovarianceStamped, ais_core.VELOCITY_TOPIC)):
                self.create_subscription(msg_type, topic % boat, self._keeper(boat, kind),
                                         qos_profile_sensor_data)
            self.publishers_[boat] = self.create_publisher(
                AISContact, ais_core.contacts_topic(boat), 10)
        self.timer = self.create_timer(self.report_period, self.tick)
        self.get_logger().info(
            'AIS of %s every %g s, MMSIs %s, hull %g m x %g m'
            % (', '.join(self.boats), self.report_period,
               ', '.join(map(str, self.mmsis)), length, beam))

    def _keeper(self, boat, kind):
        def keep(msg):
            self.latest[boat][kind] = msg
        return keep

    def samples(self, boat):
        """Return the latest ``(fix, velocity, heading)`` of a boat as ``build_report`` takes."""
        latest = self.latest[boat]
        fix = velocity = heading = None
        if 'position' in latest:
            m = latest['position']
            fix = (_ns(m.header.stamp), m.latitude, m.longitude)
        if 'orientation' in latest:
            m = latest['orientation']
            q = m.orientation
            heading = (_ns(m.header.stamp), ais_core.yaw_from_quaternion(q.x, q.y, q.z, q.w),
                       m.angular_velocity.z)
            if 'velocity' in latest:
                # body axes (x forward, y left) to east and north by the boat's attitude;
                # with no orientation yet the velocity stays unknown
                v = latest['velocity']
                east, north = ais_core.body_to_enu(
                    q.x, q.y, q.z, q.w, v.twist.twist.linear.x, v.twist.twist.linear.y)
                velocity = (_ns(v.header.stamp), east, north)
        return fix, velocity, heading

    def report(self, boat, mmsi, now_ns):
        """Return boat's contact message now, or None when it has no fresh fix."""
        report = ais_core.build_report(boat, mmsi, now_ns, *self.samples(boat),
                                       max_fix_age_s=self.max_fix_age)
        if report is None:
            return None
        contact = AISContact()
        ais_core.fill_contact(contact, report, self.footprint, self.dimensions, Point32)
        return contact

    def tick(self):
        now_ns = self.get_clock().now().nanoseconds
        for boat, mmsi in zip(self.boats, self.mmsis):
            contact = self.report(boat, mmsi, now_ns)
            if contact is None:
                last = self._no_fix_logged.get(boat)
                if last is None or now_ns - last > NO_FIX_LOG_PERIOD_S * 1e9:
                    self._no_fix_logged[boat] = now_ns
                    self.get_logger().warning(
                        'no fix from %s in the last %g s: not reported'
                        % (boat, self.max_fix_age))
                continue
            self._no_fix_logged.pop(boat, None)
            for other in ais_core.recipients(self.boats, boat):
                self.publishers_[other].publish(contact)


def main(args=None):
    rclpy.init(args=args)
    node = DemoAis()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass                    # SIGINT, or the SIGTERM launch sends on shutdown
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
