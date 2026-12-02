#!/usr/bin/env python3

# Roland Arsenault
# Center for Coastal and Ocean Mapping
# University of New Hampshire
# Copyright 2017, All rights reserved.

import math
from typing import List

import asv_sim.collision
import asv_sim.dynamics
import asv_sim.environment
import asv_sim.model
import asv_sim.sim_platform
from asv_sim_msgs.msg import Collision
from rcl_interfaces.msg import FloatingPointRange
from rcl_interfaces.msg import IntegerRange
from rcl_interfaces.msg import ParameterDescriptor
from rcl_interfaces.msg import SetParametersResult
import rclpy
import rclpy.node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from std_msgs.msg import Bool
from std_msgs.msg import Float64


# The dynamics step once per tick of update_rate. The upper bound is a 5 ms
# period: the Python dynamics plus contact resolution for a handful of boats
# take on the order of a millisecond per tick, and above a few hundred Hz the
# ticks pile up, the node falls behind its own clock and max_step/max_substeps
# start dropping simulated time, which a rate parameter must not invite.
DEFAULT_UPDATE_RATE = 20.0
MIN_UPDATE_RATE = 0.1
MAX_UPDATE_RATE = 200.0
# nav rate = update_rate / nav_update_divisor; the defaults give 20 Hz / 5 Hz,
# what the node did with its two fixed timers (0.05 s and 0.2 s).
DEFAULT_NAV_UPDATE_DIVISOR = 4
MAX_NAV_UPDATE_DIVISOR = 1000

# The descriptions of the live contact settings (asv_sim.collision.SETTINGS),
# declared as collision.<name>.
COLLISION_DESCRIPTIONS = {
    'boat_restitution': 'Coefficient of restitution of a boat-to-boat '
    'contact, 0 to 1. 0: the historical blocking (the other boat is not '
    'moved, the speed into the contact is removed). Above 0: bumper boats, '
    'an impulse along the contact normal between the two hulls (their '
    'masses, a yaw kick from an off-centre contact point); 1 is elastic.',
    'object_restitution': 'Coefficient of restitution against a charted '
    'object (immovable), 0 to 1. 0: the historical sliding.',
    'max_spin_rate': 'Most yaw rate in deg/s one impact may add to a hull '
    '(jet drive, or the prop drive with nomoto_length > 0); 0: impacts '
    'never spin a hull.',
    'bounce_min_speed': 'Closing speed in m/s under which a contact with a '
    'restitution above 0 is inelastic: a boat held against a hull or a '
    'pier by its thrust rests there instead of bouncing on every step.',
    'soft_grounding': 'A keel in the bottom (grid depth + tide shallower '
    'than the draft, but not dry) is let through with a drag instead of '
    'stopping the boat. Dry ground, no data and a keel deeper than '
    'grounding_stop_depth stay a wall. False: the historical blocking.',
    'grounding_drag': 'Soft grounding: deceleration per metre of keel in '
    'the bottom and per m/s of speed (1/(m s)), against the motion.',
    'grounding_backing_factor': 'Soft grounding: the share (0 to 1) of the '
    'grounding drag on a boat moving toward deeper water (backing out along '
    'the furrow its keel ploughed).',
    'grounding_stop_depth': 'Soft grounding: keel depth in the bottom (m) '
    'at which the bottom is a wall again (at most the draft).',
    'grounding_crawl_speed': 'Soft grounding: speed in m/s under which a '
    'boat moving into shallower water stops (it can only creep further in).',
}


class AsvSim(rclpy.node.Node):

    def __init__(self):
        super().__init__('asv_sim')

        self.models = {}

        self.platforms_param = self.declare_parameter(
            'platforms', ['default'],
            ParameterDescriptor(description='List of platforms to enable'))

        self.environment = asv_sim.environment.Environment(self)

        self.collisions = self._createCollisions()

        self.platforms = []
        for platform_name in self.platforms_param.value:
            self.platforms.append(
                asv_sim.sim_platform.Platform(platform_name, self))

        self.reset_subscriber = self.create_subscription(
            Bool, '~/sim_reset', self.reset_callback, 1)

        self.tide_publisher = self.create_publisher(
            Float64, '~/environment/tide_level', 5)

        # One timer drives everything. The dynamics step on every tick; the
        # navigation outputs (position, orientation, velocity, tide) go out
        # on every nav_update_divisor-th tick, right after that tick's
        # dynamics, so nav never outruns the physics and the two cannot
        # drift in phase the way two independent timers do.
        self.update_rate = self.declare_parameter(
            'update_rate', DEFAULT_UPDATE_RATE,
            ParameterDescriptor(
                description='Dynamics update rate in Hz (one dynamics step '
                'per tick). The navigation outputs are published every '
                'nav_update_divisor-th tick.',
                floating_point_range=[FloatingPointRange(
                    from_value=MIN_UPDATE_RATE, to_value=MAX_UPDATE_RATE,
                    step=0.0)])).value
        self.nav_update_divisor = self.declare_parameter(
            'nav_update_divisor', DEFAULT_NAV_UPDATE_DIVISOR,
            ParameterDescriptor(
                description='Publish position, orientation, velocity and '
                'tide on every N-th dynamics update: nav rate = update_rate '
                '/ N. 1 publishes on every update.',
                integer_range=[IntegerRange(
                    from_value=1, to_value=MAX_NAV_UPDATE_DIVISOR,
                    step=1)])).value
        self.add_on_set_parameters_callback(self._validateRateParameters)
        self.add_post_set_parameters_callback(self._applyRateParameters)

        self._updates_since_nav = 0
        self.update_timer = self.create_timer(
            1.0 / self.update_rate, self.update)

    def _createCollisions(self) -> asv_sim.collision.Collisions:
        """Read the ``collision.*`` parameters and build the resolver.

        An unreadable ``collision.grid_file`` raises: a simulation that
        silently ran without its terrain would be the worse failure.
        """
        boats = self.declare_parameter(
            'collision.boats', True,
            ParameterDescriptor(
                description='Boats block each other (no interpenetration, '
                'sliding allowed). False lets them pass through.')).value
        stop_on_terrain = self.declare_parameter(
            'collision.stop_on_terrain', False,
            ParameterDescriptor(
                description='A boat that touches the bottom or the shore '
                'stops dead, whatever the angle (it can back off or turn '
                'away next step). False: it keeps the part of its speed '
                'along the shore and slides. Boats and charted objects '
                'slide unless their restitution is above 0. With '
                'collision.soft_grounding it applies to the walls only '
                '(dry ground, no data, the keel deeper than '
                'collision.grounding_stop_depth). Read once at start.')).value
        settings = {}
        for name, (default, kind, low, high) in (
                asv_sim.collision.SETTINGS.items()):
            descriptor = ParameterDescriptor(
                description=COLLISION_DESCRIPTIONS[name] + ' Live.')
            if kind is float:
                descriptor.floating_point_range = [FloatingPointRange(
                    from_value=low, to_value=high, step=0.0)]
            settings[name] = self.declare_parameter(
                'collision.' + name, default, descriptor).value
        grid_file = self.declare_parameter(
            'collision.grid_file', '',
            ParameterDescriptor(
                description='Bathymetry GeoTIFF (band 1, positive depth, '
                'as read by mbes_sim.bathy_grid). Empty: no terrain '
                'collision. Read once at start.')).value
        enc_dir = self.declare_parameter(
            'collision.enc_dir', '',
            ParameterDescriptor(
                description='S-57 ENC cell (.000) or a directory of cells; '
                'charted piers, pontoons, piles, buoys, beacons, rocks and '
                'wrecks block boats. Empty: no charted objects. Read once '
                'at start; an unreadable path stops the node. Point it at '
                'the cells of the area only.')).value
        enc_footprints = self.declare_parameter(
            'collision.enc_footprints', [''],
            ParameterDescriptor(
                description='Overrides of the footprint of a charted class '
                'as CLASS=metres (radius of a point, half width of a line); '
                '0 leaves the class out. Example: BOYLAT=1.5, SLCONS=0.')).value
        objects = None
        if enc_dir:
            from asv_sim import charts
            primitives, project, counts = charts.load(
                enc_dir, [e for e in enc_footprints if e])
            objects = asv_sim.collision.ChartedObjectSource(
                primitives, project)
            self.get_logger().info(
                'charted objects on: {} primitives from {} ({})'.format(
                    len(primitives), enc_dir, ', '.join(
                        '{} {}'.format(k, v)
                        for k, v in sorted(counts.items())) or 'none'))
            if not primitives:
                self.get_logger().warning(
                    'collision.enc_dir {} gave no charted objects: wrong '
                    'cells, or every class set to 0 in collision.enc_footprints'
                    .format(enc_dir))
        else:
            self.get_logger().info(
                'charted objects off: collision.enc_dir is not set')
        grid = None
        if grid_file:
            from mbes_sim.bathy_grid import BathyGrid
            grid = BathyGrid(grid_file)
            self.get_logger().info(
                'terrain collision on: {}'.format(grid_file))
            # The tidal current's depth attenuation reads the same grid.
            self.environment.depth_at = grid.getDepthAtLatLon
        else:
            self.get_logger().info(
                'terrain collision off: collision.grid_file is not set')
        self.collision_publisher = self.create_publisher(
            Collision, '~/collisions',
            QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))
        collisions = asv_sim.collision.Collisions(
            grid=grid, boats=boats, emit=self._publishCollision,
            logger=self.get_logger(), objects=objects,
            stop_on_terrain=stop_on_terrain, **settings)
        self.add_on_set_parameters_callback(self._validateCollisionParameters)
        self.add_post_set_parameters_callback(self._applyCollisionParameters)
        return collisions

    @staticmethod
    def _collisionSetting(name: str) -> str:
        """Return the contact setting a parameter name sets, or ''."""
        if name.startswith('collision.'):
            key = name[len('collision.'):]
            if key in asv_sim.collision.SETTINGS:
                return key
        return ''

    def _validateCollisionParameters(self, parameters: List[Parameter]):
        """Refuse a restitution, spin bound or grounding value out of range."""
        for param in parameters:
            key = self._collisionSetting(param.name)
            if key:
                problem = asv_sim.collision.setting_problem(key, param.value)
                if problem:
                    return SetParametersResult(successful=False,
                                               reason=problem)
        return SetParametersResult(successful=True)

    def _applyCollisionParameters(self, parameters: List[Parameter]):
        """Hand changed contact settings to the resolver (live)."""
        changed = {}
        for param in parameters:
            key = self._collisionSetting(param.name)
            if key:
                changed[key] = param.value
        if changed:
            self.collisions.configure(**changed)
            self.get_logger().info('contact: {}'.format(', '.join(
                'collision.{} = {}'.format(k, v)
                for k, v in sorted(changed.items()))))

    def _publishCollision(self, event: dict) -> None:
        msg = Collision()
        msg.header.stamp = event['stamp'].to_msg()
        msg.platform = event['platform']
        msg.kind = event['kind']
        msg.other = event['other']
        msg.latitude = event['latitude']
        msg.longitude = event['longitude']
        msg.closing_speed = float(event['closing_speed'])
        msg.water_depth = float(event['water_depth'])
        self.collision_publisher.publish(msg)

    def getModel(self, model_name: str) -> asv_sim.model.Model:
        if model_name not in self.models:
            self.models[model_name] = asv_sim.model.Model(model_name, self)
        return self.models[model_name]

    def reset_callback(self, data):
        for p in self.platforms:
            p.reset_callback(data)

    @staticmethod
    def _rateProblem(name: str, value) -> str:
        """Return why ``value`` is not acceptable for ``name``, or ''."""
        if name == 'update_rate':
            if not isinstance(value, float):
                return 'update_rate must be a double (Hz), got %r' % (value,)
            if not math.isfinite(value):
                return 'update_rate must be finite, got %r' % (value,)
            if not MIN_UPDATE_RATE <= value <= MAX_UPDATE_RATE:
                return 'update_rate must be between %g and %g Hz, got %r' % (
                    MIN_UPDATE_RATE, MAX_UPDATE_RATE, value)
        if name == 'nav_update_divisor':
            if not isinstance(value, int) or isinstance(value, bool):
                return 'nav_update_divisor must be an integer, got %r' % (
                    value,)
            if not 1 <= value <= MAX_NAV_UPDATE_DIVISOR:
                return 'nav_update_divisor must be between 1 and %d, got %r' % (
                    MAX_NAV_UPDATE_DIVISOR, value)
        return ''

    def _validateRateParameters(self, parameters: List[Parameter]):
        """Refuse an update_rate or nav_update_divisor the node cannot run.

        The declared ranges already stop out-of-range values; this names
        the reason, and catches a type the range check would not (an
        integer sent for update_rate is a type mismatch, not a range one).
        """
        for param in parameters:
            problem = self._rateProblem(param.name, param.value)
            if problem:
                return SetParametersResult(successful=False, reason=problem)
        return SetParametersResult(successful=True)

    def _applyRateParameters(self, parameters: List[Parameter]):
        """Apply a changed update_rate (new timer) or nav_update_divisor."""
        for param in parameters:
            if param.name == 'update_rate' and param.value != self.update_rate:
                self.update_rate = param.value
                old = self.update_timer
                self.update_timer = self.create_timer(
                    1.0 / self.update_rate, self.update)
                self.destroy_timer(old)
                self.get_logger().info(
                    'update_rate is now %g Hz (nav every %d updates)' % (
                        self.update_rate, self.nav_update_divisor))
            if param.name == 'nav_update_divisor':
                self.nav_update_divisor = param.value

    def update(self):
        for p in self.platforms:
            p.update()
        self._updates_since_nav += 1
        if self._updates_since_nav >= self.nav_update_divisor:
            self._updates_since_nav = 0
            self.updateNav()

    def updateNav(self):
        now = self.get_clock().now()
        tide = self.environment.getTide(now)
        self.tide_publisher.publish(Float64(data=tide))

        for p in self.platforms:
            p.updateNav()


def main(args=None):
    rclpy.init(args=args)
    sim = AsvSim()
    rclpy.spin(sim)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
