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
The demo's speed loop under nav, replayed: asv_helm's PID on the demo boat model.

``asv_helm`` turns nav2's commanded speed into a throttle with ``marine::PID``
(``marine_autonomy/include/marine_autonomy/pid.h``): on each command,
``error = set_point - odometry speed``; ``integral += error * dt`` clamped to
``+-windup_limit``, where ``dt`` is the time since the previous odometry stamp it was
updated with; a ``dt`` over ``max_dt`` resets the integral instead; ``effort = kp * error
+ ki * integral + kd * derivative`` clamped to ``[lower_limit, upper_limit]``; asv_helm
then clamps to ``[-1, 1]``. The plant is the demo model of ``asv_sim/config/demo.yaml``:
a prop whose thrust is ``c * (wash * |wash| - v * |v|)`` with the wash proportional to the
rpm (the rpm follows the throttle at ``max_rpm_change_rate``), linear hull drag
(``drag_exponent`` 1) balanced at ``max_speed``, ``max_power`` setting the force at that
speed. The gains in ``config/demo_params.yaml`` are pinned here against that replica.

Run 5 of 2026-10-21 drove a boat to 31 and 35 m/s on a 20 m/s command. One mechanism this
replica shows: pid.h folds the WHOLE gap since its last update into the integral as one
step, so a standby of a few seconds (an aground recovery) with the boat below the set
point adds error x gap to the integral in one go and the throttle stays at full until it
unwinds. ``max_dt`` under the recovery's length starts the loop clean instead.
"""

import math
import pathlib

import pytest
import yaml

PACKAGE = pathlib.Path(__file__).resolve().parents[1]
PARAMS = PACKAGE / 'config' / 'demo_params.yaml'
MODEL = PACKAGE.parent / 'asv_sim' / 'config' / 'demo.yaml'


def _model():
    values = yaml.safe_load(MODEL.read_text())['asv_sim']['ros__parameters']
    m = {k[len('models.demo.'):]: v for k, v in values.items() if k.startswith('models.demo.')}
    assert m['propulsion_type'] == 'prop' and m['drag_exponent'] == 1.0, 'the replica is for this'
    return m


def _gains():
    helm = yaml.safe_load(PARAMS.read_text())['/**/asv_helm']['ros__parameters']
    return helm['pid']


class Plant:
    """The demo boat: prop thrust, linear drag, the rpm slew; speed in m/s."""

    def __init__(self, m):
        self.vmax = m['max_speed']
        self.force = m['max_power'] / self.vmax              # thrust = drag at max_speed
        self.drag = self.force / self.vmax                   # linear: drag = k * v
        self.mass = m['mass']
        self.wash = m['max_rpm'] * m['gearbox_ratio'] / m['prop_pitch']
        self.c = self.force / (self.wash ** 2 - self.vmax ** 2)
        self.slew = m['max_rpm_change_rate'] / m['max_rpm']   # throttle units per second
        self.reverse = math.sqrt(m['bucket_efficiency'])
        self.v, self.rpm = 0.0, 0.0

    def step(self, throttle, dt):
        self.rpm += max(-self.slew * dt, min(self.slew * dt, abs(throttle) - self.rpm))
        wash = self.wash * self.rpm * (1.0 if throttle >= 0.0 else -self.reverse)
        thrust = self.c * (wash * abs(wash) - self.v * abs(self.v))
        self.v += dt * (thrust - self.drag * self.v) / self.mass


class PID:
    """pid.h's update(), with asv_helm's [-1, 1] clamp on the effort."""

    def __init__(self, kp, ki, kd=0.0, windup_limit=1000.0, max_dt=5.0):
        self.kp, self.ki, self.kd = kp, ki, kd
        self.windup_limit, self.max_dt = windup_limit, max_dt
        self.integral, self.last_error, self.last = 0.0, 0.0, None

    def update(self, set_point, measured, stamp):
        error = set_point - measured
        derivative = 0.0
        if self.last is not None and stamp > self.last:
            dt = stamp - self.last
            if dt > self.max_dt:
                self.integral, self.last_error = 0.0, 0.0
            else:
                self.integral = max(-self.windup_limit,
                                    min(self.windup_limit, self.integral + error * dt))
                derivative = (error - self.last_error) / dt
        self.last, self.last_error = stamp, error
        effort = self.kp * error + self.ki * self.integral + self.kd * derivative
        return max(-1.0, min(1.0, effort))


def replay(gains, v0, set_point, seconds=40.0, standby=0.0, dynamics_hz=30.0, command_hz=10.0):
    """
    Return ``[(t, v)]`` of the loop: commands at ``command_hz``, odometry at the same rate.

    With ``standby``, the loop first runs at the set point, then stands by (no commands,
    throttle 0, the boat coasting) for that long, then resumes: what an aground recovery
    does, the gap landing on the PID as one ``dt``.
    """
    plant = Plant(_model())
    pid = PID(gains['kp'], gains['ki'], gains.get('kd', 0.0), gains['windup_limit'],
              gains.get('max_dt', 5.0))
    dt = 1.0 / dynamics_hz
    t, throttle, due, out = 0.0, 0.0, 0.0, []
    plant.v = v0
    if standby:
        plant.rpm = 0.62                     # about the steady throttle at 20 m/s
        pid.update(set_point, v0, 0.0)
        pid.integral = min(pid.windup_limit, 0.62 / pid.ki) if pid.ki else 0.0
        while t < standby:
            plant.step(0.0, dt)
            t += dt
        due = t
    while t < seconds:
        if t >= due - 1e-9:
            throttle = pid.update(set_point, plant.v, t)
            due += 1.0 / command_hz
        plant.step(throttle, dt)
        t += dt
        out.append((t, plant.v))
    return out


def peak(trace):
    return max(v for _, v in trace)


def trough(trace):
    return min(v for _, v in trace)


def settled_at(trace, set_point, band=1.0):
    for i, (t, _v) in enumerate(trace):
        if all(abs(v - set_point) <= band for _, v in trace[i:]):
            return t
    return None


def test_the_replica_balances_where_the_model_says():
    plant = Plant(_model())
    for _ in range(3000):
        plant.step(1.0, 1 / 30.0)
    assert plant.v == pytest.approx(plant.vmax, rel=0.01)       # full throttle: max_speed


def test_a_launch_to_the_survey_speed_settles_without_overshoot():
    trace = replay(_gains(), 0.0, 20.0)
    assert peak(trace) <= 22.0                                  # under 10 % overshoot
    assert settled_at(trace, 20.0) < 15.0


def test_slowing_for_a_turn_never_goes_astern():
    trace = replay(_gains(), 20.0, 6.0)
    assert trough(trace) >= 0.0
    assert settled_at(trace, 6.0) is not None


@pytest.mark.parametrize('standby', [4.0, 6.0])
def test_a_standby_for_a_recovery_does_not_wind_the_loop_up(standby):
    trace = replay(_gains(), 20.0, 20.0, standby=standby)
    assert peak(trace) <= 22.0


def test_the_open_loop_fallback_divides_by_the_drives_real_top_speed():
    # asv_helm falls back to throttle = speed / max_speed while odometry is stale (older
    # than 1 s); with max_speed at the survey speed that was full throttle, the drive's
    # 40 m/s (run 6 of 2026-10-21: into the shore at 33 m/s after a dropped odom message)
    helm = yaml.safe_load(PARAMS.read_text())['/**/asv_helm']['ros__parameters']
    model = yaml.safe_load(MODEL.read_text())['asv_sim']['ros__parameters']
    assert helm['max_speed'] == model['models.demo.max_speed'] == 40.0
    assert 20.0 / helm['max_speed'] == pytest.approx(0.5)


def test_the_old_gains_did_wind_up_after_a_standby_which_is_why_max_dt_is_set():
    old = {'kp': 0.1, 'ki': 0.02, 'kd': 0.0, 'windup_limit': 50.0, 'max_dt': 5.0}
    assert peak(replay(old, 20.0, 20.0, standby=4.0)) > 22.0
    gains = _gains()
    assert gains['max_dt'] <= 4.0 < 5.0, 'a recovery standby must reset the loop'


def test_the_throttle_floor_fades_out_well_below_the_survey_speed():
    # half throttle at full rudder at any speed fed a 22-38 m/s runaway (2026-10-22); the
    # demo prop steers on its own speed above a couple of metres a second
    helm = yaml.safe_load(PARAMS.read_text())['/**/asv_helm']['ros__parameters']
    assert helm['min_throttle_rudder_factor'] == 0.5
    assert 0.0 < helm['steerage_speed'] <= 0.25 * 10.0      # well under the 10 m/s survey
