#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# Roland Arsenault
# Center for Coastal and Ocean Mapping
# University of New Hampshire
# Copyright 2017, All rights reserved.

import inspect
import logging
import math
import random
import time

import rclpy.constants
import rclpy.duration

from . import environment, geodesic, model


# Minimum seconds between two log lines of the same kind. The update loop
# runs 20 times a second, so a persistent problem would otherwise flood the
# log; the first occurrence is always logged.
_LOG_INTERVAL = 5.0


# Standard gravity, for the apparent-gravity angles of heel and trim.
G = 9.80665


class _Excursion(Exception):
    """A state value left the finite numbers (or an operation failed on it)."""

    def __init__(self, name, value):
        super().__init__('{} is {!r}'.format(name, value))
        self.name = name
        self.value = value


class Dynamics(object):
    """Simulate the dynamics of a boat.

    Using throttle and rudder inputs, calculate simplified forces acting
    on a boat changing its position, speed, and heading.
    """

    def __init__(self, mdl: model.Model,
                 env: environment.Environment = None, start=None,
                 name='', logger=None, contact=None):
        """Initialize the simulation with a model and optional environment.

        :param name: Platform name, used in log messages.
        :param logger: Object with ``warning`` and ``error`` methods (an
            rclpy logger or a ``logging.Logger``). Defaults to the
            ``asv_sim.dynamics`` Python logger.
        :param contact: Optional ``asv_sim.collision.Collisions``; after each
            integration sub-step it keeps the boat out of whatever it would
            otherwise have moved into. ``None``: nothing blocks the boat.
        """
        self.name = name
        self.contact = contact
        self.logger = logger or logging.getLogger('asv_sim.dynamics')
        self._last_logged = {}
        # Portsmouth, New Hampshire, cod rock
        self.start_lat = 43.073397415457535
        self.start_lon = -70.71054174878898
        self.start_heading = 60.0

        if start is not None:
            if 'lat' in start:
                self.start_lat = start['lat']
            if 'lon' in start:
                self.start_lon = start['lon']
            if 'heading' in start:
                self.start_heading = start['heading']

        self.model = mdl
        self.environment = env
        # The tidal current needs the time; a stand-in environment (the
        # tests') may still take the old (lat, lon, apply_noise) only.
        self._current_takes_time = False
        if env is not None:
            try:
                params = inspect.signature(env.getCurrent).parameters
            except (TypeError, ValueError):
                params = {}
            self._current_takes_time = (
                'timestamp' in params or any(
                    p.kind is inspect.Parameter.VAR_POSITIONAL
                    for p in params.values()))

        self.reset()
        self.last_update = None

        # jitters are used to add gaussian noise to components of the
        # model to simulate small disturbances that would be difficult
        # to model.
        self.jitters = {
            'thrust': 0.1, 'rudder': 0.25, 'drag': 0.1,
            'current_speed': 0.1, 'current_direction': 0.25
        }

    def set(self, lat, lon, heading):  # noqa: A003
        """Set the boat to idle at the provided position and heading."""
        self.rpm = 0.0
        self.rudder_angle = 0.0
        self.bucket_position = 0.0
        self.speed = 0.0
        # Sideslip (model max_lateral_acceleration > 0): the water-relative
        # velocity is (speed, sway) in the boat's own axes, speed the surge
        # along the bow and sway positive to STARBOARD; drift is the angle of
        # that velocity off the hull axis in radians and lateral_acceleration
        # the hull side force per unit mass (m/s^2, positive to starboard).
        # All three stay 0 while the model has no sideslip.
        self.sway = 0.0
        self.drift = 0.0
        self.lateral_acceleration = 0.0
        self.yaw_rate = 0.0
        # The prop drive's Nomoto yaw-rate state (model nomoto_length > 0),
        # rad/s, noise-free: the noise is added to the published and
        # integrated yaw_rate only, never fed back into this state.
        self.nomoto_yaw_rate = 0.0
        self.heel = 0.0
        self.trim = 0.0
        self.longitude = math.radians(lon)
        self.latitude = math.radians(lat)

        self.heading = math.radians(heading)
        # Attitude, REP-103 about the boat's own axes: roll positive lifts
        # the port side (starboard down), pitch positive is bow DOWN (a
        # right-handed rotation about +y, port). The IMU publishes them as
        # they are; cube_bathymetry's projector flips pitch to its bow-up
        # convention at its own boundary.
        self.pitch = 0.0
        self.roll = 0.0
        # The driving-induced parts of the attitude (heel in a turn, trim
        # under throttle), each a lagged state in radians; the waves add.
        self.heel = 0.0
        self.trim = 0.0
        self.altitude = 0.0

        self.sog = 0.0
        self.cog = 0.0
        self.a = 0.0

        self._last_good = (self.latitude, self.longitude, self.heading)
        # The time since the last update says nothing about a boat that was
        # just placed at rest: do not simulate that gap on the next update.
        self._discard_gap = True

    def reset(self):
        """Reset the simulation to starting location and idle state."""
        self.set(self.start_lat, self.start_lon, self.start_heading)

    def update(self, throttle, rudder, timestamp, apply_noise=True):
        """Update the simulation one step.

        The simulation does not impose an update rate or expect that
        updates are at regular intervals. It's the system using this
        model that is responsible for continuously calling this
        method at an adequate rate.

        A gap longer than the model's ``max_step`` since the last update
        is integrated as several equal sub-steps no longer than
        ``max_step``. At most ``max_substeps`` sub-steps are taken; the
        part of a longer gap beyond that is dropped (with a throttled
        warning) rather than simulated.

        This method does not raise on a numerical excursion: if a state
        value is not finite afterwards, the platform is logged, reset to
        rest where it is, and the simulation continues.

        :param throttle: Normalized throttle value in the -1 to 1 range.
        :param rudder: Normalized rudder value from -1 (left)  to 1
            (right).
        :param timestamp: Time in seconds for the current iteration. It
            only matters that the time reference is consistent, since
            it's only used to calculate elapsed time since the last
            update.
        :param  apply_noise: True if noise should be applied for
            simulating variability.
        """
        # collect useful debugging info
        diagnostics = {'rudder': rudder}

        # clamp throttle input
        throttle = min(1.0, max(-1.0, throttle))
        reverse = throttle < 0
        throttle = abs(throttle)
        diagnostics['throttle'] = throttle

        # Figure out the time interval since the last update
        if self.last_update is None:
            delta_t = None
        else:
            delta_t = (
                (timestamp - self.last_update).nanoseconds
                / float(rclpy.constants.S_TO_NS))
            if delta_t <= 0:
                delta_t = None
        previous_update = self.last_update
        self.last_update = timestamp
        if self._discard_gap:
            delta_t = None
            self._discard_gap = False

        try:
            # State written from outside (set_pose, a test, a bad restore)
            # must not reach the integrator unchecked.
            self._require_finite()
            # The time at the end of each sub-step, for the tidal current.
            self._step_time = (previous_update if previous_update is not None
                               else timestamp)
            for step_dt in self._substeps(delta_t):
                if step_dt is not None:
                    self._step_time = self._step_time + rclpy.duration.Duration(
                        seconds=float(step_dt))
                self._step(throttle, reverse, rudder, step_dt,
                           apply_noise, diagnostics)
            self._last_good = (self.latitude, self.longitude, self.heading)
        except _Excursion as e:
            self._recover(e.name, e.value)
        except (ArithmeticError, ValueError) as e:
            # OverflowError, ZeroDivisionError and math domain errors: the
            # state is garbage even though no value is NaN yet.
            self._recover('arithmetic failure', '{}: {}'.format(
                type(e).__name__, e))

        # Attitude from the boat's own driving: heel in a turn and trim under
        # throttle, each lagged toward its target (implicit first-order step,
        # so a long gap lands between the old value and the target, never
        # past it). Both are 0 while their factors are 0.
        self._update_heel_and_trim(delta_t, diagnostics)

        # Update altitude, roll, and pitch from environment
        if self.environment is not None:
            try:
                waves = self.environment.getWaves(timestamp)
                altitude = (self.environment.getEllipsoidalAltitude(
                    timestamp) + waves['heave'])
                tide = self.environment.getTide(timestamp)
            except (ArithmeticError, ValueError) as e:
                self._log(
                    'error', 'environment',
                    'asv_sim platform {!r}: environment failed ({}: {}); '
                    'keeping the last altitude, roll and pitch'.format(
                        self.name, type(e).__name__, e))
            else:
                self.altitude = altitude
                self.roll = waves['roll'] + self.heel
                self.pitch = waves['pitch'] + self.trim
                diagnostics['altitude'] = self.altitude
                diagnostics['tide'] = tide
                diagnostics['heave'] = waves['heave']
                diagnostics['wave_roll'] = math.degrees(waves['roll'])
                diagnostics['wave_pitch'] = math.degrees(waves['pitch'])
        else:
            self.roll = self.heel
            self.pitch = self.trim

        return diagnostics

    def _update_heel_and_trim(self, delta_t, diagnostics):
        """Advance the heel and trim states toward their targets.

        Heel: ``heel_sign * heel_factor * atan2(lateral, g)``, the
        apparent-gravity angle of the lateral acceleration, clamped to
        ``max_heel``. A positive yaw rate is a turn to starboard, and a
        positive roll is starboard side down, so ``heel_sign`` +1 leans the
        boat into the turn and -1 outward. ``lateral`` is ``speed *
        yaw_rate`` (a hull that never slips: the course turns with the
        heading) unless the model has sideslip, where it is the hull side
        force the boat actually developed (``lateral_acceleration``, at most
        ``max_lateral_acceleration``): a skidding boat turns its bow faster
        than its path, and only the path's curvature presses it sideways.

        Trim: ``-(trim_factor * atan2(a, g) + running_trim * (v/vmax)^2)``,
        clamped to ``max_trim``; the minus sign because pitch is positive
        bow DOWN here (REP-103) and both terms are bow-up quantities.
        """
        m = self.model
        heel_target = 0.0
        if m.heel_factor > 0.0:
            if m.max_lateral_acceleration > 0.0:
                lateral = self.lateral_acceleration
            else:
                lateral = self.speed * self.yaw_rate
            heel_target = (m.heel_sign * m.heel_factor
                           * math.atan2(lateral, G))
            cap = math.radians(m.max_heel)
            heel_target = max(-cap, min(cap, heel_target))
        trim_target = 0.0
        if m.trim_factor > 0.0 or m.running_trim_deg != 0.0:
            bow_up = m.trim_factor * math.atan2(self.a, G)
            if m.max_speed > 0.0:
                bow_up += (math.radians(m.running_trim_deg)
                           * (self.speed / m.max_speed) ** 2)
            cap = math.radians(m.max_trim)
            trim_target = -max(-cap, min(cap, bow_up))
        self.heel = self._lag(self.heel, heel_target, m.heel_time_constant,
                              delta_t)
        self.trim = self._lag(self.trim, trim_target, m.trim_time_constant,
                              delta_t)
        diagnostics['heel'] = math.degrees(self.heel)
        diagnostics['trim'] = -math.degrees(self.trim)    # bow up positive

    @staticmethod
    def _lag(value, target, tau, delta_t):
        """One implicit first-order step of ``value`` toward ``target``."""
        if delta_t is None or tau <= 0.0:
            return target
        return value + (target - value) * delta_t / (tau + delta_t)

    def _resolve_contact(self, last_lat, last_long, delta_t, last_heading):
        """Let the contact resolver correct the sub-step just taken.

        A failure in contact code must not look like a numerical excursion
        (which resets the boat to rest) or end the node: it is logged and
        the uncorrected step stands.
        """
        if self.contact is None:
            return
        try:
            self.contact.resolve(
                self, last_lat, last_long, self.last_update, delta_t,
                last_heading)
        except Exception as e:  # noqa: B902 - contact must never end the node
            self._log(
                'error', 'contact',
                'asv_sim platform {!r}: contact resolution failed ({}: {}); '
                'the step is kept as integrated'.format(
                    self.name, type(e).__name__, e))

    def _log(self, level, key, message):
        """Log at most once per ``_LOG_INTERVAL`` seconds for each key."""
        now = time.monotonic()
        last = self._last_logged.get(key)
        if last is not None and now - last < _LOG_INTERVAL:
            return
        self._last_logged[key] = now
        # One call site per severity: an rclpy logger raises when a single
        # call site is used at two severities.
        try:
            if level == 'error':
                self.logger.error(message)
            else:
                self.logger.warning(message)
        except Exception:  # noqa: B902 - logging must never end the node
            pass

    def _substeps(self, delta_t):
        """Split an elapsed time into the step lengths to integrate.

        :return: List of step lengths in seconds; ``[None]`` for the first
            update (no elapsed time known).
        """
        if delta_t is None:
            return [None]
        max_step = self.model.max_step
        # The small offset keeps float noise (1.0 / 0.1 and the like) from
        # adding a sub-step.
        count = max(1, math.ceil(delta_t / max_step - 1e-9))
        if count == 1:
            return [delta_t]
        ceiling = self.model.max_substeps
        if count > ceiling:
            simulated = ceiling * max_step
            self._log(
                'warning', 'fell_behind',
                'asv_sim platform {!r} fell behind: {:.3f} s since the '
                'last update, simulating only {:.3f} s (max_step {} s x '
                'max_substeps {}) and dropping the rest'.format(
                    self.name, delta_t, simulated, max_step, ceiling))
            return [max_step] * ceiling
        return [delta_t / count] * count

    def _require_finite(self):
        """Raise _Excursion for the first state value that is not finite."""
        for name in ('speed', 'sway', 'yaw_rate', 'nomoto_yaw_rate',
                     'latitude', 'longitude', 'heading', 'rpm',
                     'rudder_angle', 'a'):
            value = getattr(self, name)
            if not math.isfinite(value):
                raise _Excursion(name, value)

    def _recover(self, name, value):
        """Reset to rest after a numerical excursion, keeping the position."""
        self._log(
            'error', 'excursion',
            'asv_sim platform {!r}: {} became {!r}; resetting its motion '
            'to rest and continuing'.format(self.name, name, value))
        last_lat, last_lon, last_heading = self._last_good
        if not (math.isfinite(self.latitude)
                and math.isfinite(self.longitude)):
            self.latitude, self.longitude = last_lat, last_lon
        if not math.isfinite(self.heading):
            self.heading = last_heading
        if not math.isfinite(self.rpm):
            self.rpm = 0.0
        if not math.isfinite(self.rudder_angle):
            self.rudder_angle = 0.0
        self.speed = 0.0
        self.sway = 0.0
        self.drift = 0.0
        self.lateral_acceleration = 0.0
        self.yaw_rate = 0.0
        self.nomoto_yaw_rate = 0.0
        self.a = 0.0
        self.sog = 0.0
        if not math.isfinite(self.cog):
            self.cog = 0.0
        self._last_good = (self.latitude, self.longitude, self.heading)

    @staticmethod
    def _power(base, exponent):
        """Return base ** exponent for base >= 0, inf instead of raising on overflow.

        Float ``**`` raises OverflowError where a product would have given
        inf; the solver and the drag force want the inf, which their
        finiteness checks then handle.
        """
        try:
            return base**exponent
        except OverflowError:
            return math.inf

    @staticmethod
    def _implicit_drag_speed(rhs, beta, exponent=3.0):
        """Solve v + beta * |v|^n * sign(v) = rhs for v (beta >= 0, n >= 1).

        n == 1 has the closed form rhs / (1 + beta). Otherwise Newton's
        method from v = |rhs|: for v >= 0 and n >= 1 the function
        v + beta * v^n is increasing and convex, so the iterates fall
        monotonically onto the root and never undershoot it, whatever the
        exponent. The odd symmetry gives the sign.
        """
        magnitude = abs(rhs)
        if exponent == 1.0:
            return math.copysign(magnitude / (1.0 + beta), rhs)
        v = magnitude
        for _ in range(60):
            power = Dynamics._power(v, exponent - 1.0)
            f = v + beta * power * v - magnitude
            slope = 1.0 + exponent * beta * power
            if not (math.isfinite(f) and math.isfinite(slope)):
                # Overflow: a speed this far out is garbage anyway. Shrink
                # it with the frozen-coefficient form, which is finite (0
                # when even that overflows).
                v = magnitude / (
                    1.0 + beta * Dynamics._power(magnitude, exponent - 1.0))
                break
            step = f / slope
            v -= step
            if step <= 1e-15 * v:
                break
        return math.copysign(v, rhs)

    def _skid(self, turn, delta_t):
        """Advance the sway state over one sub-step (model with sideslip).

        The water-relative velocity is the vector (``speed``, ``sway``) in
        the boat's axes. Three parts, each exact or implicit, so no step
        length makes them unstable:

        1. Kinematics. The hull turned by ``turn`` radians under a velocity
           that, left alone, keeps its direction in the world: in the boat's
           axes the vector rotates by ``-turn``. A rotation, so the speed is
           unchanged.
        2. Hull side force. It rotates the velocity back toward the hull
           axis (the bow, or the stern for a boat going astern), by at most
           ``max_lateral_acceleration * dt / |V|``: the path can curve no
           tighter than that acceleration allows. Within the limit the
           velocity is put back on the axis exactly (no drift: the hull
           grips); beyond it the rest stays as drift, which the next steps
           take back at that same rate once the turn eases. A rotation too:
           the side force bends the path, it does not slow the boat.
        3. Drift drag. A hull moving at a drift angle pushes water
           sideways, which costs ``drift_drag_coefficient * |sin(drift)| *
           |V|`` (that is ``k * |sway|``) of deceleration along the
           velocity, on top of the surge drag (integrated implicitly: the
           velocity is divided by ``1 + dt * k * |sin(drift)|``, so it
           shrinks and never reverses).

        ``drift`` is the velocity's angle off the hull axis, positive to
        starboard (a turn to starboard skids to port: negative), and
        ``lateral_acceleration`` the side force per unit mass along the
        boat's y axis, never more than ``max_lateral_acceleration``.

        Thrust and the surge drag then act on ``speed`` along the bow as
        they always did (``_step``); with a drift, thrust along the bow also
        pulls the path toward the heading.
        """
        m = self.model
        u, v = self.speed, self.sway
        cos_t, sin_t = math.cos(turn), math.sin(turn)
        u, v = u * cos_t + v * sin_t, v * cos_t - u * sin_t
        magnitude = math.hypot(u, v)
        lateral = 0.0
        drift = 0.0
        if magnitude > 0.0:
            # Angle of the velocity off the bow, positive to starboard, and
            # off the nearer hull direction (bow or stern): |drift| <= pi/2.
            angle = math.atan2(v, u)
            axis = 0.0 if u >= 0.0 else math.copysign(math.pi, angle)
            drift = angle - axis
            limit = m.max_lateral_acceleration * delta_t / magnitude
            sway_before = v
            if abs(drift) <= limit:
                u = magnitude if axis == 0.0 else -magnitude
                v = 0.0
                drift = 0.0
            else:
                rotation = -math.copysign(limit, drift)
                cos_r, sin_r = math.cos(rotation), math.sin(rotation)
                u, v = u * cos_r - v * sin_r, u * sin_r + v * cos_r
                drift += rotation
            # The side force is what moved the sway (the boat's y axis).
            lateral = (v - sway_before) / delta_t
            k = m.drift_drag_coefficient
            if k > 0.0 and drift != 0.0:
                shrink = 1.0 + delta_t * k * abs(math.sin(drift))
                u, v = u / shrink, v / shrink
        self.speed, self.sway = u, v
        self.drift = drift
        self.lateral_acceleration = lateral

    def _nomoto(self, steady, rudder_speed, delta_t, diagnostics):
        """Advance the prop drive's Nomoto yaw-rate state; return the rate.

        First-order Nomoto model, ``T * dr/dt + r = steady``, with
        ``steady`` the rudder law's rate (``rudder_coefficient * rudder_speed
        * sin(rudder) / rudder_distance``, so a steady turn is the
        historical one) and the time constant ``T = nomoto_length /
        max(|rudder_speed|, nomoto_min_speed)``, capped at
        ``nomoto_max_time_constant`` when that is > 0. It is the L / U
        scaling of ship manoeuvring theory: a faster boat settles into its
        turn sooner.

        Integrated exactly for the sub-step (``steady`` and ``T`` held over
        it): ``r += (steady - r) * (1 - exp(-dt / T))``. The factor is in
        [0, 1) for any step length, so the rate moves toward ``steady`` and
        never past it. ``delta_t`` None (no time passes) leaves the state
        unchanged.

        Only the noise-free state is kept here; ``_step`` adds the yaw-rate
        noise to the returned rate afterwards, so the noise reaches the
        published rate and the heading but never accumulates in the state.
        """
        m = self.model
        speed = max(abs(rudder_speed), m.nomoto_min_speed)
        if not speed > 0.0:
            # A floor of 0 (or worse) slipped past the validation: no lag
            # rather than a division by zero.
            tau = 0.0
        else:
            tau = m.nomoto_length / speed
            cap = m.nomoto_max_time_constant
            if cap > 0.0:
                tau = min(tau, cap)
        if delta_t is not None:
            if tau > 0.0:
                self.nomoto_yaw_rate += (
                    (steady - self.nomoto_yaw_rate)
                    * -math.expm1(-delta_t / tau))
            else:
                self.nomoto_yaw_rate = steady
        diagnostics['yaw_rate_steady'] = steady
        diagnostics['nomoto_time_constant'] = tau
        return self.nomoto_yaw_rate

    def _step(self, throttle, reverse, rudder, delta_t, apply_noise,
              diagnostics):
        """Advance the simulation by delta_t seconds (None: no time passes).

        :raises _Excursion: when speed, yaw rate, heading or position stop
            being finite.
        """
        # This implements the inertia of the engine as it changes RPMs.
        target_rpm = (self.model.idle_rpm
                      + throttle
                      * (self.model.max_rpm - self.model.idle_rpm))
        diagnostics['target_rpm'] = target_rpm
        if (target_rpm != self.rpm):
            if delta_t is not None:
                rcr = (target_rpm - self.rpm) / delta_t
                max_rpm_change_rate = self.model.max_rpm_change_rate
                if abs(rcr) > max_rpm_change_rate:
                    if rcr < 0:
                        rcr = -max_rpm_change_rate
                    else:
                        rcr = max_rpm_change_rate
                self.rpm += rcr * delta_t

        diagnostics['rpm'] = self.rpm

        # Apply the gearbox and clutch.
        if self.rpm < self.model.clutch_engagement_rpm:
            prop_rpm = 0.0
        else:
            prop_rpm = self.model.gearbox_ratio * self.rpm

        diagnostics['prop_rpm'] = prop_rpm

        target_rudder_angle = rudder * self.model.max_rudder_angle
        diagnostics['target_rudder_angle'] = target_rudder_angle

        if (self.rudder_angle != target_rudder_angle
                and delta_t is not None):
            possible_rudder_change = (
                self.model.max_rudder_change_rate * delta_t)
            if (abs(target_rudder_angle - self.rudder_angle)
                    < possible_rudder_change):
                self.rudder_angle = target_rudder_angle
            else:
                if (target_rudder_angle < self.rudder_angle):
                    self.rudder_angle -= possible_rudder_change
                else:
                    self.rudder_angle += possible_rudder_change

        diagnostics['rudder_angle'] = self.rudder_angle
        rudder_rads = math.radians(self.rudder_angle)

        if self.model.propulsion_type == 'prop':
            # Calculate the speed of the water moved by the prop.
            # TODO: figure out why this seems to differ from the
            # definition of pitch as being inches of distance traveled
            # per revolution
            prop_speed = prop_rpm / self.model.prop_pitch

            # TODO: implement need to drop rpms to switch fwd and rev
            if reverse:
                # A reversed prop pushes water forward, less well than it
                # pulls it back: the wash is scaled so the thrust at rest
                # is bucket_efficiency times the forward thrust at rest
                # (the same meaning the jet gives that parameter).
                prop_speed = -prop_speed * math.sqrt(
                    max(0.0, self.model.bucket_efficiency))
            diagnostics['propwash_speed'] = prop_speed

            # Assuming the rudder is in the prop wash, determine the
            # speed of the water flowing by the rudder.
            if prop_speed > 0:
                rudder_speed = max(math.sqrt(prop_speed), self.speed)
            else:
                rudder_speed = self.speed

            # Calculate force created by the difference of the speed of
            # the water pushed by the prop and the speed of the boat
            # through water.
            #
            # From https://wright.nasa.gov/airplane/propth.html
            #
            # F = .5 * r * A * [Ve ^2 - V0 ^2]
            #
            # Replace .5 * r * A by prop_coefficient to get the
            # following. The squares are SIGNED (x * |x|): the NASA form
            # assumes wash and boat move the same way, and a plain square
            # threw the sign of a reversed wash away, so reverse pushed
            # the boat forward. With the sign kept: a stopped prop brakes
            # a moving boat (-c * v * |v|), a reversed prop brakes it
            # harder and then backs it up, and a boat coasting astern is
            # slowed, not pushed.
            thrust = self.model.prop_coefficient * (
                prop_speed * abs(prop_speed) - self.speed * abs(self.speed))
            diagnostics['prop_coefficient'] = (
                self.model.prop_coefficient)

        if self.model.propulsion_type == 'jet':

            # https://www.engineeringtoolbox.com/affinity-laws-d_408.html
            # flow is directly proportional to rpm

            # jet_speed = self.max_jet_speed*prop_rpm/self.max_prop_rpm
            # diagnostics['jet_speed'] = jet_speed

            # F = rho q (v2 - v1)
            # thrust = max(0.0,self.rho_q*(jet_speed-self.speed))

            thrust = (self.model.max_force * prop_rpm
                      / self.model.max_prop_rpm)

            # todo: model bucket movement
            if reverse:
                thrust = -thrust * self.model.bucket_efficiency

        if apply_noise:
            thrust = random.gauss(thrust, thrust * self.model.thrust_noise)
        diagnostics['thrust'] = thrust

        diagnostics['max_force'] = self.model.max_force

        # decompose the thrust into vectors that push the boat
        # forward and that rotates the boat
        thrust_fwd = thrust * math.cos(rudder_rads)
        diagnostics['thrust_fwd'] = thrust_fwd

        if self.model.propulsion_type == 'prop':
            rudder_speed_yaw = rudder_speed * math.sin(rudder_rads)
            # The distance between the center of mass and the rudder
            # affect how quickly the boat can turn.
            self.yaw_rate = (self.model.rudder_coefficient
                             * rudder_speed_yaw
                             / self.model.rudder_distance)
            if self.model.nomoto_length > 0.0:
                self.yaw_rate = self._nomoto(self.yaw_rate, rudder_speed,
                                             delta_t, diagnostics)
            else:
                # No lag: the rate is the rudder law's at once (the
                # historical model). The state follows it, so switching the
                # lag on live starts from the rate the boat has.
                self.nomoto_yaw_rate = self.yaw_rate

        if self.model.propulsion_type == 'jet':
            yaw_thrust = thrust * math.sin(rudder_rads)

            yaw_drag = (-(self.yaw_rate**1)
                        * self.model.go_straight_coefficient)

            diagnostics['yaw_thrust'] = yaw_thrust
            diagnostics['yaw_drag'] = yaw_drag

            # https://en.wikipedia.org/wiki/Moment_of_inertia
            # torque = I * angular acceleration

            # let's oversimplify the asv to a thin disc
            # I = 1/2 * m * r^2
            # The yaw_inertia_coefficient (default 1.0) scales this so
            # the rotational response can be tuned independently of the
            # forward mass; values below 1.0 shorten the yaw time
            # constant (faster, less laggy turning).

            moment_of_inertia = (
                self.model.yaw_inertia_coefficient
                * self.model.mass
                * pow(self.model.rudder_distance, 2) / 2.0)

            if delta_t is not None:
                # The damping torque is linear in the yaw rate, so it is
                # integrated implicitly (backward Euler):
                #   w' = w + dt * (T_thrust - k * w') / I
                # An explicit step overshoots through zero, and grows each
                # step, once dt * k / I exceeds 2 (a stalled update). The
                # implicit form can at most bring the yaw rate to the value
                # the thrust alone drives it to, never reverse it, and
                # matches the explicit step to O(dt^2) at normal step
                # lengths.
                thrust_torque = yaw_thrust * self.model.rudder_distance
                damping = (self.model.go_straight_coefficient
                           * self.model.rudder_distance)
                self.yaw_rate = (
                    (self.yaw_rate
                     + delta_t * thrust_torque / moment_of_inertia)
                    / (1.0 + delta_t * damping / moment_of_inertia))

        if apply_noise:
            # A per-step disturbance of the rate the heading integrates and
            # the IMU publishes. With the prop drive's Nomoto lag it is NOT
            # fed back into nomoto_yaw_rate (the next step starts from the
            # noise-free state): a lagged state would sum the noise into a
            # random walk of the rate itself.
            self.yaw_rate += random.gauss(
                0.0, self.model.yaw_rate_noise)

        diagnostics['yaw_rate'] = self.yaw_rate

        heading0 = self.heading
        speed_start = self.speed
        if delta_t is not None:
            turn = self.yaw_rate * delta_t
            self.heading += turn
            self.heading = math.fmod(self.heading, math.radians(360))
            if self.heading < 0:
                self.heading += math.radians(360)

        if not self.model.max_lateral_acceleration > 0.0:
            # No sideslip: the velocity is along the heading, as it always
            # was (also what a live switch-off leaves: the sway is dropped).
            self.sway = 0.0
            self.drift = 0.0
        else:
            if delta_t is not None:
                self._skid(turn, delta_t)
            # Only for a model with sideslip: no new diagnostics topics for
            # the others.
            diagnostics['sway'] = self.sway
            diagnostics['drift_angle'] = math.degrees(self.drift)
            diagnostics['lateral_acceleration'] = self.lateral_acceleration

        # Drag increases with a power of the speed (drag_exponent, 3 by
        # default: cubic), and keeps the sign of the speed (a boat moving
        # backwards is pushed forwards).
        #
        # The drag is integrated implicitly (backward Euler) so a step of
        # any length is stable:
        #   v1 = v0 + dt * (F_thrust - c * |v1|^n * sign(v1)) / m
        # which is solved for v1 below. The left side is strictly
        # increasing in v1 for any n >= 1, so there is exactly one root,
        # and the drag can at most bring the speed to what the thrust
        # alone gives, never past it. An explicit step overshoots through
        # zero, and each overshoot is larger than the last, once
        # dt * c * v0^(n-1) / m exceeds 2 (for the cubic law always after a
        # multi-second stall; issue #84). The steady state (thrust ==
        # c * v^n) is identical to the explicit scheme, and at the normal
        # 0.05 s step the transient differs by well under 1 %.
        #
        # The noise multiplies the coefficient. That is the distribution
        # gauss(drag, abs(drag) * noise) without a sign problem, and it is
        # kept from going negative (drag must not push the boat along).
        speed0 = self.speed
        drag_scale = 1.0
        if apply_noise:
            drag_scale = max(0.0, random.gauss(
                1.0, abs(self.model.drag_noise)))
        drag_coefficient = self.model.drag_coefficient * drag_scale
        exponent = self.model.drag_exponent
        drag = math.copysign(
            drag_coefficient * self._power(abs(speed0), exponent), speed0)

        diagnostics['drag'] = drag
        diagnostics['net_force'] = thrust_fwd - drag

        if delta_t is None:
            # calculate acceleration from f=ma.
            self.a = (thrust_fwd - drag) / self.model.mass
        else:
            self.speed = self._implicit_drag_speed(
                speed0 + delta_t * thrust_fwd / self.model.mass,
                delta_t * drag_coefficient / self.model.mass, exponent)
            # The surge change of the whole sub-step, the skid's included
            # (speed_start is speed0 when the model has no sideslip).
            self.a = (self.speed - speed_start) / delta_t

        self._require_finite()

        # update position based on speed
        if delta_t is not None:
            last_lat = self.latitude
            last_long = self.longitude
            if self.sway == 0.0:
                delta = self.speed * delta_t
                self.longitude, self.latitude = geodesic.direct(
                    self.longitude, self.latitude, self.heading, delta)
            else:
                # Skidding: the boat moves along its velocity, which points
                # atan2(sway, speed) to starboard of the bow.
                self.longitude, self.latitude = geodesic.direct(
                    self.longitude, self.latitude,
                    self.heading + math.atan2(self.sway, self.speed),
                    math.hypot(self.speed, self.sway) * delta_t)
            # apply currents if applicable
            if self.environment is not None:
                if self._current_takes_time:
                    c = self.environment.getCurrent(
                        self.latitude, self.longitude, apply_noise,
                        timestamp=self._step_time)
                else:
                    c = self.environment.getCurrent(
                        self.latitude, self.longitude, apply_noise)
                if c is not None:
                    diagnostics['current_speed'] = c['speed']
                    diagnostics['current_direction'] = c['direction']
                    if 'tide_signal' in c:
                        diagnostics['tide_signal'] = c['tide_signal']
                    current_speed = c['speed']
                    current_direction = math.radians(c['direction'])
                    # geodesic.direct() never returns for a NaN input.
                    for name, value in (('current speed', current_speed),
                                        ('current direction',
                                         current_direction)):
                        if not math.isfinite(value):
                            raise _Excursion(name, value)

                    self.longitude, self.latitude = geodesic.direct(
                        self.longitude, self.latitude,
                        current_direction, current_speed * delta_t)
            self._require_finite()
            self._resolve_contact(last_lat, last_long, delta_t, heading0)
            self.cog, self.sog = geodesic.inverse(
                last_long, last_lat, self.longitude, self.latitude)
            self.sog /= delta_t
