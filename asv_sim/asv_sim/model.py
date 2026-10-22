#!/usr/bin/env python3

import math
from typing import List

from rcl_interfaces.msg import FloatingPointRange
from rcl_interfaces.msg import IntegerRange
from rcl_interfaces.msg import Parameter
from rcl_interfaces.msg import ParameterDescriptor
from rcl_interfaces.msg import SetParametersResult
import rclpy.node


# Hull defaults: the C-Worker 4 (4 m long, 1.7 m wide, 0.4 m draft; cw4.yaml).
DEFAULT_LENGTH = 4.0
DEFAULT_BEAM = 1.7
DEFAULT_DRAFT = 0.4


class Model:

    def __init__(self, name: str, node: rclpy.node.Node):
        self.name = name
        self.parameters_ready = False

        node.add_on_set_parameters_callback(self.validateParameters)
        node.add_post_set_parameters_callback(self.updateParameters)

        node.declare_parameter(
            self.ns('max_rpm'), 3200.0,
            ParameterDescriptor(
                description='The maximum engine speed achieved using '
                'full throttle'))
        node.declare_parameter(
            self.ns('max_power'), 21300.0,
            ParameterDescriptor(
                description='Power in watts produced at max_rpm'))
        node.declare_parameter(
            self.ns('idle_rpm'), 750.0,
            ParameterDescriptor(
                description='Lowest rpm reached when throttle is at 0'))
        node.declare_parameter(
            self.ns('clutch_engagement_rpm'), 0.0,
            ParameterDescriptor(
                description='RPM at which the clutch engages. '
                'Should be set to 0 if always engaged.'))
        node.declare_parameter(
            self.ns('gearbox_ratio'), 1.0,
            ParameterDescriptor(
                description='Ratio of prop rpm relative to engine rpm'))
        node.declare_parameter(
            self.ns('propulsion_type'), 'jet',
            ParameterDescriptor(description='"jet" or "prop"'))
        node.declare_parameter(
            self.ns('prop_pitch'), 20.0,
            ParameterDescriptor(
                description='Inches traveled assuming no slip for each '
                'revolution'))
        node.declare_parameter(
            self.ns('bucket_efficiency'), 0.2,
            ParameterDescriptor(
                description='Reverse thrust as a fraction of forward: '
                'the jet bucket, or for a prop the reversed wash is '
                'scaled so the thrust at rest is this fraction'))
        node.declare_parameter(
            self.ns('bucket_change_rate'), 0.5,
            ParameterDescriptor(
                description='How fast the bucket can move in full '
                'deflections per second.'))
        node.declare_parameter(
            self.ns('max_rpm_change_rate'), 1000.0,
            ParameterDescriptor(
                description='Represents engine inertia by limiting how '
                'much rpms can change per second.'))
        node.declare_parameter(
            self.ns('max_speed'), 2.75,
            ParameterDescriptor(
                description='Maximum speed of the boat in m/s.'))
        node.declare_parameter(
            self.ns('mass'), 2000.0,
            ParameterDescriptor(
                description='Mass of the boat in kilograms'))
        node.declare_parameter(
            self.ns('max_rudder_angle'), 33.0,
            ParameterDescriptor(
                description='Maximum deflection of the rudder in '
                'degrees'))
        node.declare_parameter(
            self.ns('max_rudder_change_rate'), 30.0,
            ParameterDescriptor(
                description='How fast in degrees per second the rudder '
                'can turn'))
        node.declare_parameter(
            self.ns('max_turn_rate'), 25.0,
            ParameterDescriptor(
                description='Maximum rate the boat can turn in degrees '
                'per second'))
        node.declare_parameter(
            self.ns('rudder_distance'), 2.0,
            ParameterDescriptor(
                description='Distance between the rudder and the '
                "boat's center of mass in meters"))
        node.declare_parameter(
            self.ns('rudder_coefficient'), 0.25,
            ParameterDescriptor(
                description='Expresses rudder efficiency'))
        # Attitude from the boat's own driving (issue #87 arcade feel, but
        # physics-shaped): heel in a turn from the apparent-gravity angle of
        # the lateral acceleration, trim from the surge acceleration and the
        # speed. All default to 0 = off, so every existing model is unchanged.
        node.declare_parameter(
            self.ns('heel_factor'), 0.0,
            ParameterDescriptor(
                description='Roll in a turn as a fraction of the apparent-'
                'gravity angle atan2(speed * yaw_rate, g); 0 = no heel (the '
                'historical behaviour), 1 = the boat banks like a level '
                'turn. Added to the wave roll.',
                floating_point_range=[FloatingPointRange(
                    from_value=0.0, to_value=10.0, step=0.0)]))
        node.declare_parameter(
            self.ns('heel_sign'), 1.0,
            ParameterDescriptor(
                description='+1: the boat leans INTO the turn (a planing '
                'hull, starboard side down in a turn to starboard); -1: '
                'it leans outward (a displacement hull). Only +1 and -1 '
                'are accepted.'))
        node.declare_parameter(
            self.ns('heel_time_constant'), 0.5,
            ParameterDescriptor(
                description='Seconds the heel takes to follow its target '
                '(first-order lag, integrated implicitly; 0 = at once).',
                floating_point_range=[FloatingPointRange(
                    from_value=0.0, to_value=60.0, step=0.0)]))
        node.declare_parameter(
            self.ns('max_heel'), 45.0,
            ParameterDescriptor(
                description='Largest heel in degrees, either way, the '
                'target is clamped to.',
                floating_point_range=[FloatingPointRange(
                    from_value=0.0, to_value=90.0, step=0.0)]))
        node.declare_parameter(
            self.ns('trim_factor'), 0.0,
            ParameterDescriptor(
                description='Pitch under throttle as a fraction of '
                'atan2(surge acceleration, g): bow up while accelerating, '
                'bow down while braking; 0 = none. Added to the wave '
                'pitch.',
                floating_point_range=[FloatingPointRange(
                    from_value=0.0, to_value=10.0, step=0.0)]))
        node.declare_parameter(
            self.ns('running_trim_deg'), 0.0,
            ParameterDescriptor(
                description='Bow-up trim in degrees at max_speed, scaled '
                'by (speed / max_speed)^2; negative trims the bow down.',
                floating_point_range=[FloatingPointRange(
                    from_value=-45.0, to_value=45.0, step=0.0)]))
        node.declare_parameter(
            self.ns('trim_time_constant'), 0.5,
            ParameterDescriptor(
                description='Seconds the trim takes to follow its target '
                '(first-order lag, integrated implicitly; 0 = at once).',
                floating_point_range=[FloatingPointRange(
                    from_value=0.0, to_value=60.0, step=0.0)]))
        node.declare_parameter(
            self.ns('max_trim'), 20.0,
            ParameterDescriptor(
                description='Largest trim in degrees, either way, the '
                'target is clamped to.',
                floating_point_range=[FloatingPointRange(
                    from_value=0.0, to_value=60.0, step=0.0)]))
        # Sideslip: a hull turns by running at a drift angle, and its side
        # force is limited, so a turn harder than that limit skids (the bow
        # turns, the path cannot follow, the drift costs speed). Both 0 = off:
        # the velocity stays on the heading, every existing model unchanged.
        node.declare_parameter(
            self.ns('max_lateral_acceleration'), 0.0,
            ParameterDescriptor(
                description='Largest hull side force per unit mass in m/s^2: '
                'the path curves at most this / speed radians per second. A '
                'turn of the bow faster than that becomes drift (sway), which '
                'the hull takes back at the same rate when the turn eases. '
                '0 = no sideslip (the velocity is always along the heading, '
                'the historical behaviour).',
                floating_point_range=[FloatingPointRange(
                    from_value=0.0, to_value=1000.0, step=0.0)]))
        node.declare_parameter(
            self.ns('drift_drag_coefficient'), 0.0,
            ParameterDescriptor(
                description='Drag of a drifting hull, in 1/s: an extra '
                'deceleration of drift_drag_coefficient * |sin(drift)| * '
                'speed along the velocity, so a skid sheds speed. 0 = none. '
                'Only acts while max_lateral_acceleration > 0.',
                floating_point_range=[FloatingPointRange(
                    from_value=0.0, to_value=100.0, step=0.0)]))
        # Yaw of the prop drive: a first-order Nomoto model, T * dr/dt + r =
        # the rudder law's rate, with T = nomoto_length / max(water speed over
        # the rudder, nomoto_min_speed), capped at nomoto_max_time_constant.
        # nomoto_length 0 = off: the rate is the rudder law's at once, every
        # existing model unchanged. The jet drive has its own moment model.
        node.declare_parameter(
            self.ns('nomoto_length'), 0.0,
            ParameterDescriptor(
                description='Prop drive yaw lag (Nomoto model) in metres: the '
                'yaw rate follows the rudder law with the time constant T = '
                'nomoto_length / max(water speed over the rudder, '
                'nomoto_min_speed), so it settles faster the faster the boat '
                'goes; the steady turn is unchanged. 0 = no lag (the '
                'historical behaviour: the rate is reached as soon as the '
                'rudder is). Ignored by the jet drive.',
                floating_point_range=[FloatingPointRange(
                    from_value=0.0, to_value=1000.0, step=0.0)]))
        node.declare_parameter(
            self.ns('nomoto_min_speed'), 1.0,
            ParameterDescriptor(
                description='Floor in m/s on the speed in the Nomoto time '
                'constant, so T stays bounded (nomoto_length / this) at '
                'rest. Must be > 0.',
                floating_point_range=[FloatingPointRange(
                    from_value=0.01, to_value=1000.0, step=0.0)]))
        node.declare_parameter(
            self.ns('nomoto_max_time_constant'), 0.0,
            ParameterDescriptor(
                description='Longest Nomoto time constant in seconds; 0 = '
                'no cap (nomoto_length / nomoto_min_speed is the longest).',
                floating_point_range=[FloatingPointRange(
                    from_value=0.0, to_value=600.0, step=0.0)]))
        node.declare_parameter(
            self.ns('yaw_inertia_coefficient'), 1.0,
            ParameterDescriptor(
                description='Multiplier on the rotational moment of '
                'inertia (jet model), decoupling yaw responsiveness '
                'from forward mass. 1.0 keeps the thin-disc default; '
                'values below 1.0 shorten the yaw time constant so the '
                'boat reaches its commanded turn rate faster.'))

        node.declare_parameter(
            self.ns('thrust_noise'), 0.1,
            ParameterDescriptor(
                description='Noise applied to calculated thrust '
                'values, gauss(thrust*noise)'))
        node.declare_parameter(
            self.ns('yaw_rate_noise'), 0.1,
            ParameterDescriptor(
                description='Noise applied to calculated yaw rate, '
                'gauss(yaw_rate*noise)'))
        node.declare_parameter(
            self.ns('drag_noise'), 0.1,
            ParameterDescriptor(
                description='Noise applied to calculated drag, '
                'gauss(drag*noise)'))
        node.declare_parameter(
            self.ns('drag_exponent'), 3.0,
            ParameterDescriptor(
                description='Hull drag is drag_coefficient * |v|^n with '
                'this n, sign-preserving; the coefficient is derived so '
                'thrust and drag balance at max_speed whatever n is. 3 '
                'is the historical cubic law; 1 (linear) gives one time '
                'constant, max_speed * mass / max_force, to both the '
                'launch and the coast-down, for an arcade boat that '
                'slows when the stick is released. 1 to 4: below 1 the '
                'drag force is not increasing in the speed and the '
                'implicit step has no unique root; above 4 the coast '
                'is slower than the cubic law already makes it and '
                'v^n overflows sooner.',
                floating_point_range=[FloatingPointRange(
                    from_value=1.0, to_value=4.0, step=0.0)]))

        node.declare_parameter(
            self.ns('max_step'), 0.1,
            ParameterDescriptor(
                description='Longest time step in seconds the dynamics '
                'integrate in one go. A longer gap since the last update '
                '(a stalled or descheduled node) is split into equal '
                'sub-steps no longer than this.',
                floating_point_range=[FloatingPointRange(
                    from_value=0.001, to_value=10.0, step=0.0)]))
        node.declare_parameter(
            self.ns('max_substeps'), 100,
            ParameterDescriptor(
                description='Most sub-steps taken for one update. A gap '
                'needing more than this is cut off at max_substeps * '
                'max_step seconds and the rest is dropped, with a '
                'throttled warning that the simulation fell behind.',
                integer_range=[IntegerRange(
                    from_value=1, to_value=10000, step=1)]))

        for key, default, text in (
                ('length', DEFAULT_LENGTH, 'Hull length in metres; with '
                 'beam it sets the contact footprint (a capsule)'),
                ('beam', DEFAULT_BEAM, 'Hull width in metres'),
                ('draft', DEFAULT_DRAFT, 'Depth of the keel below the '
                 'water line in metres; the boat grounds where the water '
                 'is shallower')):
            node.declare_parameter(
                self.ns(key), default,
                ParameterDescriptor(
                    description=text,
                    floating_point_range=[FloatingPointRange(
                        from_value=0.01, to_value=1000.0, step=0.0)]))

        if self.length < self.beam:
            raise ValueError(
                'models.{}: length {} is shorter than beam {}'.format(
                    name, self.length, self.beam))

        self.parameters_ready = True
        self.update_coefficients()

    def ns(self, key: str) -> str:
        return 'models.' + self.name + '.' + key

    def validateParameters(self, parameters: List[Parameter]):
        """Refuse a hull shorter than it is wide.

        Not while the parameters are being declared one after another (the
        pair is checked once at the end of ``__init__``): an override of a
        short boat sets ``length`` while ``beam`` still has its default.
        """
        if not self.parameters_ready:
            return SetParametersResult(successful=True)
        values = {p.name: p.value for p in parameters}
        sign = values.get(self.ns('heel_sign'), 1.0)
        if not (isinstance(sign, (int, float)) and not isinstance(sign, bool)
                and sign in (1.0, -1.0)):
            return SetParametersResult(
                successful=False,
                reason='models.{}: heel_sign must be 1.0 (into the turn) '
                'or -1.0 (outward), got {!r}'.format(self.name, sign))
        for key in ('heel_factor', 'heel_time_constant', 'max_heel',
                    'trim_factor', 'running_trim_deg', 'trim_time_constant',
                    'max_trim'):
            v = values.get(self.ns(key))
            if v is not None and not (
                    isinstance(v, (int, float)) and not isinstance(v, bool)
                    and math.isfinite(v)):
                return SetParametersResult(
                    successful=False,
                    reason='models.{}: {} must be a finite number, got '
                    '{!r}'.format(self.name, key, v))
        for key in ('max_lateral_acceleration', 'drift_drag_coefficient',
                    'nomoto_length', 'nomoto_max_time_constant'):
            v = values.get(self.ns(key))
            if v is not None and not (
                    isinstance(v, (int, float)) and not isinstance(v, bool)
                    and math.isfinite(v) and v >= 0.0):
                return SetParametersResult(
                    successful=False,
                    reason='models.{}: {} must be a finite number >= 0, got '
                    '{!r}'.format(self.name, key, v))
        v = values.get(self.ns('nomoto_min_speed'))
        if v is not None and not (
                isinstance(v, (int, float)) and not isinstance(v, bool)
                and math.isfinite(v) and v > 0.0):
            return SetParametersResult(
                successful=False,
                reason='models.{}: nomoto_min_speed must be a finite number '
                '> 0, got {!r}'.format(self.name, v))
        n = values.get(self.ns('drag_exponent'), 3.0)
        if not (isinstance(n, (int, float)) and not isinstance(n, bool)
                and math.isfinite(n) and 1.0 <= n <= 4.0):
            return SetParametersResult(
                successful=False,
                reason='models.{}: drag_exponent must be a finite number '
                'from 1 to 4, got {!r}'.format(self.name, n))
        length = values.get(self.ns('length'), self.length)
        beam = values.get(self.ns('beam'), self.beam)
        if length < beam:
            return SetParametersResult(
                successful=False,
                reason='models.{}: length {} is shorter than beam {}'.format(
                    self.name, length, beam))
        return SetParametersResult(successful=True)

    def updateParameters(self, parameters: List[Parameter]):
        need_update = False
        for param in parameters:
            if param.name == self.ns('max_rpm'):
                self.max_rpm = param.value
                need_update = True
            if param.name == self.ns('max_power'):
                self.max_power = param.value
                need_update = True
            if param.name == self.ns('idle_rpm'):
                self.idle_rpm = param.value
            if param.name == self.ns('clutch_engagement_rpm'):
                self.clutch_engagement_rpm = param.value
                need_update = True
            if param.name == self.ns('gearbox_ratio'):
                self.gearbox_ratio = param.value
                need_update = True
            if param.name == self.ns('propulsion_type'):
                self.propulsion_type = param.value
                need_update = True
            if param.name == self.ns('prop_pitch'):
                self.prop_pitch = param.value
                need_update = True
            if param.name == self.ns('bucket_efficiency'):
                self.bucket_efficiency = param.value
                need_update = True
            if param.name == self.ns('bucket_change_rate'):
                self.max_bucket_change_rate = param.value
                need_update = True
            if param.name == self.ns('max_rpm_change_rate'):
                self.max_rpm_change_rate = param.value
                need_update = True
            if param.name == self.ns('max_speed'):
                self.max_speed = param.value
                need_update = True
            if param.name == self.ns('mass'):
                self.mass = param.value
                need_update = True
            if param.name == self.ns('max_rudder_angle'):
                self.max_rudder_angle = param.value
                need_update = True
            if param.name == self.ns('max_rudder_change_rate'):
                self.max_rudder_change_rate = param.value
                need_update = True
            if param.name == self.ns('max_turn_rate'):
                self.max_turn_rate = param.value
                need_update = True
            if param.name == self.ns('rudder_distance'):
                self.rudder_distance = param.value
                need_update = True
            if param.name == self.ns('rudder_coefficient'):
                self.rudder_coefficient = param.value
                need_update = True
            if param.name == self.ns('yaw_inertia_coefficient'):
                self.yaw_inertia_coefficient = param.value
            for key in ('heel_factor', 'heel_sign', 'heel_time_constant',
                        'max_heel', 'trim_factor', 'running_trim_deg',
                        'trim_time_constant', 'max_trim',
                        'max_lateral_acceleration', 'drift_drag_coefficient',
                        'nomoto_length', 'nomoto_min_speed',
                        'nomoto_max_time_constant'):
                if param.name == self.ns(key):
                    setattr(self, key, float(param.value))
            if param.name == self.ns('thrust_noise'):
                self.thrust_noise = param.value
                need_update = True
            if param.name == self.ns('yaw_rate_noise'):
                self.yaw_rate_noise = param.value
                need_update = True
            if param.name == self.ns('drag_noise'):
                self.drag_noise = param.value
            if param.name == self.ns('drag_exponent'):
                self.drag_exponent = param.value
                need_update = True
                need_update = True
            if param.name == self.ns('length'):
                self.length = param.value
            if param.name == self.ns('beam'):
                self.beam = param.value
            if param.name == self.ns('draft'):
                self.draft = param.value
            if param.name == self.ns('max_step'):
                self.max_step = param.value
            if param.name == self.ns('max_substeps'):
                self.max_substeps = param.value
        if need_update:
            self.update_coefficients()

    def update_coefficients(self) -> None:
        """Calculate coefficients that balance out the various limits.

        The engine max power and the boat's top speed are used to
        calculate a maximum force. This maximum force is used to
        calculate a drag coefficient that results in forces being in
        equilibrium at top speed and rpm.
        """
        if not self.parameters_ready:
            return

        self.max_force = self.max_power / self.max_speed

        # Balance at top speed for whatever exponent the drag law has.
        self.drag_coefficient = self.max_force / (
            self.max_speed**self.drag_exponent)
        self.max_prop_rpm = self.max_rpm * self.gearbox_ratio

        if self.propulsion_type == 'prop':
            max_prop_speed = self.max_prop_rpm / self.prop_pitch

            self.prop_coefficient = (
                self.max_force
                / (max_prop_speed**2 - self.max_speed**2))

        if self.propulsion_type == 'jet':
            # power = a*rpm^3
            # a = power/rpm^3
            # self.jet_coefficient = (
            #     self.model['max_power']/pow(self.max_prop_rpm,3))

            # https://www.engineeringtoolbox.com/
            #     jet-discharge-propulsion-force-d_1868.html
            # The propulsive force or thrust induced by the jet can
            # be expressed as
            # F = rho q (v2 - v1)
            # where v1 = jet velocity (m/s), v2 = velocity out of the
            # jet (m/s), rho is density and q is volume

            max_turn_force = self.max_force * math.sin(
                math.radians(self.max_rudder_angle))

            # analogous to straight line drag coefficient, but to
            # resist turning
            # linear works better than cubic, thus the **1
            self.go_straight_coefficient = (
                max_turn_force
                / (math.radians(self.max_turn_rate)**1))
