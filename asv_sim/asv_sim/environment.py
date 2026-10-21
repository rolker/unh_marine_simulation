#!/usr/bin/env python3

# Roland Arsenault
# Center for Coastal and Ocean Mapping
# University of New Hampshire
# Copyright 2017, All rights reserved.

import math
import random
from typing import Callable, List, Optional

from rcl_interfaces.msg import FloatingPointRange
from rcl_interfaces.msg import Parameter
from rcl_interfaces.msg import ParameterDescriptor
from rcl_interfaces.msg import SetParametersResult
import rclpy.node
import rclpy.time


# Portsmouth Harbor (NOAA Station 8423898) top-3 tidal constituents
_DEFAULT_TIDE_AMPLITUDES = [1.295, 0.289, 0.197]  # meters (M2, N2, S2)
_DEFAULT_TIDE_SPEEDS = [28.984, 28.440, 30.000]   # degrees/hour
_DEFAULT_TIDE_PHASES = [105.6, 73.4, 142.1]        # degrees GMT

# WGS84 ellipsoid to MLLW at Portsmouth Harbor from VDatum
_DEFAULT_ELLIPSOID_TO_MLLW = -28.104  # meters

# Mean sea level above MLLW (Z0) at Portsmouth Harbor
# Harmonic constituents oscillate around MSL, so this offset makes
# getTide() return height above MLLW rather than above MSL.
_DEFAULT_MSL_ABOVE_MLLW = 1.43  # meters (NOAA Station 8423898)

# Default wave components — mild sea state
# Each axis gets parallel arrays of amplitude, period (seconds), phase (radians)
_DEFAULT_HEAVE_AMPLITUDES = [0.15, 0.10, 0.05]  # meters
_DEFAULT_HEAVE_PERIODS = [4.0, 5.5, 7.0]        # seconds
_DEFAULT_HEAVE_PHASES = [0.0, 1.2, 2.5]         # radians

_DEFAULT_ROLL_AMPLITUDES = [2.0, 1.5, 0.8]      # degrees
_DEFAULT_ROLL_PERIODS = [4.5, 6.0, 8.0]         # seconds
_DEFAULT_ROLL_PHASES = [0.5, 1.8, 3.1]          # radians

_DEFAULT_PITCH_AMPLITUDES = [1.0, 0.7, 0.4]     # degrees
_DEFAULT_PITCH_PERIODS = [3.5, 5.0, 7.5]        # seconds
_DEFAULT_PITCH_PHASES = [0.3, 2.0, 0.9]         # radians

# Tidal current: a station closer than this is treated as this far away, so
# the inverse-square weights stay finite and a boat on a station gets that
# station (its weight is 1e4 times a station 1 km away).
_STATION_MIN_DISTANCE_M = 10.0
# The tidal part fades linearly to zero over this share of ``influence_m``
# (from 80 % of it to all of it), so the field is continuous at the edge.
_INFLUENCE_TAPER = 0.2
_METRES_PER_DEGREE = 111320.0
_TIDAL_PREFIX = 'environment.current.tidal.'
_STATION_KEYS = ('latitudes', 'longitudes', 'flood_directions', 'peak_speeds')


class Environment(object):
    """The water around the boats: current, tide and waves.

    ``depth_at`` is an optional ``depth_at(lat_deg, lon_deg) -> float | None``
    (metres, positive down) the node wires to the collision bathymetry grid;
    the tidal current's depth attenuation reads it. Without one, or where it
    answers ``None``, the current is not attenuated (and says so once).
    """

    def __init__(self, node: rclpy.node.Node):
        self.node = node
        self.depth_at: Optional[Callable[[float, float], Optional[float]]] = None
        self._warned_no_depth = False
        self.parameters_ready = False
        node.add_on_set_parameters_callback(self.validateParameters)
        node.add_post_set_parameters_callback(self.updateParameters)

        # Current parameters
        node.declare_parameter(
            'environment.current.speed', 1.0,
            ParameterDescriptor(
                description='Speed of current, in m/s'))
        node.declare_parameter(
            'environment.current.direction', 90.0,
            ParameterDescriptor(
                description='Direction current is flowing, in degrees'))

        node.declare_parameter(
            'environment.current.noise.speed', 0.1,
            ParameterDescriptor(
                description='Jitter for current speed, '
                'gauss(speed*jitter)'))
        node.declare_parameter(
            'environment.current.noise.direction', 0.25,
            ParameterDescriptor(
                description='Jitter added to current direction, '
                'gauss(jitter)'))

        # Tidal current (git-bug 4f8744a, spatial form): a few stations on the
        # channel axis, each a flood direction and a peak speed, blended by
        # inverse distance squared, driven by d(tide)/dt, attenuated by depth.
        node.declare_parameter(
            _TIDAL_PREFIX + 'enabled', False,
            ParameterDescriptor(
                description='Add a tide-driven current from the stations '
                'below to the steady current. Off: the steady current only.'))
        for key, what in (
                ('latitudes', 'Station latitudes in degrees'),
                ('longitudes', 'Station longitudes in degrees'),
                ('flood_directions', 'Direction the water flows on the '
                 'flood at each station, degrees; the ebb is the reverse'),
                ('peak_speeds', 'Current speed at each station at peak '
                 'flood, m/s')):
            # dynamic_typing: an empty list declares as a byte array, which
            # a typed double array could never replace.
            node.declare_parameter(
                _TIDAL_PREFIX + 'stations.' + key, [],
                ParameterDescriptor(description=what + ' (parallel arrays)',
                                    dynamic_typing=True))
        node.declare_parameter(
            _TIDAL_PREFIX + 'influence_m', 1500.0,
            ParameterDescriptor(
                description='Beyond this distance from the nearest station '
                'the tidal part is zero; it fades linearly over the last '
                '20 % of it.'))
        node.declare_parameter(
            _TIDAL_PREFIX + 'ebb_factor', 1.0,
            ParameterDescriptor(
                description='Peak ebb speed as a fraction of the peak flood '
                'speed.'))
        node.declare_parameter(
            _TIDAL_PREFIX + 'channel_depth', 0.0,
            ParameterDescriptor(
                description='Depth in metres at which the tidal current has '
                'its full speed; shallower water scales it by '
                'depth / channel_depth, no lower than shallow_floor. 0: no '
                'depth attenuation.'))
        node.declare_parameter(
            _TIDAL_PREFIX + 'shallow_floor', 0.2,
            ParameterDescriptor(
                description='Least depth attenuation factor (0 to 1).'))

        # Tide parameters — parallel arrays defining harmonic constituents
        node.declare_parameter(
            'environment.tide.constituents.amplitudes',
            _DEFAULT_TIDE_AMPLITUDES,
            ParameterDescriptor(
                description='Tidal constituent amplitudes in meters'))
        node.declare_parameter(
            'environment.tide.constituents.speeds',
            _DEFAULT_TIDE_SPEEDS,
            ParameterDescriptor(
                description='Tidal constituent speeds in degrees/hour'))
        node.declare_parameter(
            'environment.tide.constituents.phases',
            _DEFAULT_TIDE_PHASES,
            ParameterDescriptor(
                description='Tidal constituent phases in degrees GMT'))
        node.declare_parameter(
            'environment.tide.ellipsoid_to_mllw',
            _DEFAULT_ELLIPSOID_TO_MLLW,
            ParameterDescriptor(
                description='Static offset from WGS84 ellipsoid to MLLW '
                'in meters (negative means MLLW is below ellipsoid)'))
        node.declare_parameter(
            'environment.tide.msl_above_mllw',
            _DEFAULT_MSL_ABOVE_MLLW,
            ParameterDescriptor(
                description='Mean sea level above MLLW in meters (Z0). '
                'Harmonic constituents oscillate around this value.'))
        node.declare_parameter(
            'environment.tide.speed_factor', 1.0,
            ParameterDescriptor(
                description='Multiplier for constituent speeds — set >1 '
                'to accelerate tide for testing'))

        # Wave parameters — each axis has parallel arrays of components
        for axis, amp_def, per_def, pha_def in [
            ('heave', _DEFAULT_HEAVE_AMPLITUDES,
             _DEFAULT_HEAVE_PERIODS, _DEFAULT_HEAVE_PHASES),
            ('roll', _DEFAULT_ROLL_AMPLITUDES,
             _DEFAULT_ROLL_PERIODS, _DEFAULT_ROLL_PHASES),
            ('pitch', _DEFAULT_PITCH_AMPLITUDES,
             _DEFAULT_PITCH_PERIODS, _DEFAULT_PITCH_PHASES),
        ]:
            node.declare_parameter(
                f'environment.waves.{axis}.amplitudes', amp_def,
                ParameterDescriptor(
                    description=f'Wave {axis} amplitudes '
                    f'({"meters" if axis == "heave" else "degrees"})'))
            node.declare_parameter(
                f'environment.waves.{axis}.periods', per_def,
                ParameterDescriptor(
                    description=f'Wave {axis} periods in seconds'))
            node.declare_parameter(
                f'environment.waves.{axis}.phases', pha_def,
                ParameterDescriptor(
                    description=f'Wave {axis} phases in radians'))

        node.declare_parameter(
            'environment.waves.scale', 1.0,
            ParameterDescriptor(
                description='Sea state: multiplies every wave amplitude '
                '(heave, roll and pitch) when the waves are evaluated; '
                '1 = the amplitudes as listed, 0 = flat calm.',
                floating_point_range=[FloatingPointRange(
                    from_value=0.0, to_value=100.0, step=0.0)]))

        self.parameters_ready = True
        # The file's set is checked as a whole once, with the enabled flag
        # the file gave (an inconsistent station set must not start a node).
        problem = self._tidalProblem(
            {_TIDAL_PREFIX + 'enabled': self.tidal_enabled})
        if problem:
            raise ValueError(problem)

    # -- tidal current parameters ------------------------------------------

    def validateParameters(self, parameters: List[Parameter]):
        """Refuse a tidal current set that cannot be evaluated.

        Every value is checked on its own at any time. The stations are
        checked as a set (same length, at least one) at start-up and whenever
        ``enabled`` is set true: ``ros2 param set`` and a parameters file both
        apply one parameter at a time, so a live change to the station arrays
        passes through one array at a time; until the set agrees again the
        stations are read up to the shortest array.
        """
        for p in parameters:
            if p.name == 'environment.waves.scale' and not (
                    isinstance(p.value, (int, float))
                    and not isinstance(p.value, bool)
                    and math.isfinite(p.value) and p.value >= 0.0):
                return SetParametersResult(
                    successful=False,
                    reason='environment.waves.scale must be a finite number, '
                    '0 or more, got %r' % (p.value,))
        values = {p.name: p.value for p in parameters
                  if p.name.startswith(_TIDAL_PREFIX)}
        if not values:
            return SetParametersResult(successful=True)
        problem = self._tidalProblem(values)
        if problem:
            return SetParametersResult(successful=False, reason=problem)
        return SetParametersResult(successful=True)

    def _tidalValue(self, key: str, values: dict):
        name = _TIDAL_PREFIX + key
        if name in values:
            return values[name]
        if self.node.has_parameter(name):
            return self.node.get_parameter(name).value
        return None

    def _tidalProblem(self, values: dict) -> str:
        """Return why the tidal parameters (with ``values`` applied) are bad, or ''."""
        def number(key, low=None, high=None):
            v = self._tidalValue(key, values)
            if v is None:
                return None
            if (isinstance(v, bool) or not isinstance(v, (int, float))
                    or not math.isfinite(v)):
                raise ValueError('%s%s must be a finite number, got %r'
                                 % (_TIDAL_PREFIX, key, v))
            if (low is not None and v < low) or (high is not None and v > high):
                raise ValueError('%s%s = %s is outside [%s, %s]'
                                 % (_TIDAL_PREFIX, key, v, low, high))
            return float(v)

        def array(key, low, high):
            v = self._tidalValue('stations.' + key, values)
            if v is None:
                return None
            try:
                items = list(v)
            except TypeError:
                raise ValueError('%sstations.%s must be a list of numbers'
                                 % (_TIDAL_PREFIX, key)) from None
            out = []
            for item in items:
                if (isinstance(item, bool) or not isinstance(item, (int, float))
                        or not math.isfinite(item) or item < low or item > high):
                    raise ValueError(
                        '%sstations.%s: every entry must be a finite number '
                        'in [%s, %s], got %r' % (_TIDAL_PREFIX, key, low, high, item))
                out.append(float(item))
            return out

        try:
            enabled = self._tidalValue('enabled', values)
            if enabled is not None and not isinstance(enabled, bool):
                raise ValueError('%senabled must be true or false, got %r'
                                 % (_TIDAL_PREFIX, enabled))
            number('influence_m', low=1e-9)
            number('ebb_factor', low=0.0)
            number('channel_depth', low=0.0)
            number('shallow_floor', low=0.0, high=1.0)
            arrays = {
                'latitudes': array('latitudes', -90.0, 90.0),
                'longitudes': array('longitudes', -180.0, 180.0),
                'flood_directions': array('flood_directions', -360.0, 360.0),
                'peak_speeds': array('peak_speeds', 0.0, math.inf),
            }
        except ValueError as e:
            return str(e)
        if not self.parameters_ready:
            return ''
        if not (_TIDAL_PREFIX + 'enabled' in values and enabled):
            return ''
        lengths = {k: len(v) for k, v in arrays.items() if v is not None}
        if len(set(lengths.values())) > 1:
            return ('%sstations.* must be parallel arrays of one length, got %s'
                    % (_TIDAL_PREFIX, ', '.join(
                        '%s: %d' % kv for kv in sorted(lengths.items()))))
        if enabled and lengths and next(iter(lengths.values())) == 0:
            return '%senabled is true but there are no stations' % _TIDAL_PREFIX
        return ''

    def updateParameters(self, parameters: List[Parameter]):
        for param in parameters:
            if param.name == 'environment.current.speed':
                self.current_speed = param.value
            if param.name == 'environment.current.direction':
                self.current_direction = param.value

            if param.name == 'environment.current.noise.speed':
                self.current_speed_noise = param.value
            if param.name == 'environment.current.noise.direction':
                self.current_direction_noise = param.value
            if param.name == _TIDAL_PREFIX + 'enabled':
                self.tidal_enabled = param.value
            for key in _STATION_KEYS:
                if param.name == _TIDAL_PREFIX + 'stations.' + key:
                    setattr(self, 'station_' + key,
                            [float(v) for v in param.value])
            if param.name == _TIDAL_PREFIX + 'influence_m':
                self.tidal_influence_m = param.value
            if param.name == _TIDAL_PREFIX + 'ebb_factor':
                self.tidal_ebb_factor = param.value
            if param.name == _TIDAL_PREFIX + 'channel_depth':
                self.tidal_channel_depth = param.value
            if param.name == _TIDAL_PREFIX + 'shallow_floor':
                self.tidal_shallow_floor = param.value

            if param.name == 'environment.tide.constituents.amplitudes':
                self.tide_amplitudes = param.value
            if param.name == 'environment.tide.constituents.speeds':
                self.tide_speeds = param.value
            if param.name == 'environment.tide.constituents.phases':
                self.tide_phases = param.value
            if param.name == 'environment.tide.ellipsoid_to_mllw':
                self.ellipsoid_to_mllw = param.value
            if param.name == 'environment.tide.msl_above_mllw':
                self.msl_above_mllw = param.value
            if param.name == 'environment.tide.speed_factor':
                self.tide_speed_factor = param.value

            # Wave parameters
            if param.name == 'environment.waves.scale':
                self.wave_scale = float(param.value)
            for axis in ('heave', 'roll', 'pitch'):
                prefix = f'environment.waves.{axis}'
                if param.name == f'{prefix}.amplitudes':
                    setattr(self, f'wave_{axis}_amplitudes', param.value)
                if param.name == f'{prefix}.periods':
                    setattr(self, f'wave_{axis}_periods', param.value)
                if param.name == f'{prefix}.phases':
                    setattr(self, f'wave_{axis}_phases', param.value)

    # -- tidal current -----------------------------------------------------

    def tideSignal(self, timestamp: rclpy.time.Time) -> float:
        """Return d(tide)/dt normalised to about [-1, 1], positive while rising.

        The derivative of :meth:`getTide` (in simulated tide time, so the
        ``speed_factor`` compresses the cycle without changing the peak),
        divided by the sum of amplitude x angular speed over the
        constituents, which is the exact bound of that derivative. A tide
        with no constituents, or held still (``speed_factor`` 0), gives 0.
        """
        hours = timestamp.nanoseconds / 3.6e12
        n = min(len(self.tide_amplitudes), len(self.tide_speeds),
                len(self.tide_phases))
        slope = 0.0
        bound = 0.0
        for i in range(n):
            omega = math.radians(self.tide_speeds[i] * self.tide_speed_factor)
            phase = math.radians(self.tide_phases[i])
            slope -= self.tide_amplitudes[i] * omega * math.sin(
                omega * hours - phase)
            bound += abs(self.tide_amplitudes[i] * omega)
        if bound <= 0.0:
            return 0.0
        return max(-1.0, min(1.0, slope / bound))

    def stationBlend(self, lat_deg: float, lon_deg: float):
        """Return ``(peak_speed, flood_direction, taper)`` at a position.

        Speed and direction are interpolated SEPARATELY over the stations
        with inverse-distance-squared weights (distances no shorter than
        10 m): the speed is the weighted mean of the peak speeds, the
        direction the weighted circular mean of the flood directions, so a
        bend between two stations keeps its speed where a blend of vectors
        would shrink it. ``taper`` is 1 within 80 % of ``influence_m`` of
        the nearest station, falls linearly to 0 at ``influence_m``, and is
        0 beyond. Distances are equirectangular about each station (under
        0.1 % off over a few kilometres). No stations: ``(0, 0, 0)``.
        """
        lats, lons = self.station_latitudes, self.station_longitudes
        speeds, dirs = self.station_peak_speeds, self.station_flood_directions
        n = min(len(lats), len(lons), len(speeds), len(dirs))
        if n == 0:
            return 0.0, 0.0, 0.0
        weight_sum = speed_sum = sin_sum = cos_sum = 0.0
        nearest = math.inf
        for i in range(n):
            east = (lon_deg - lons[i]) * _METRES_PER_DEGREE * math.cos(
                math.radians(lats[i]))
            north = (lat_deg - lats[i]) * _METRES_PER_DEGREE
            distance = math.hypot(east, north)
            nearest = min(nearest, distance)
            w = 1.0 / max(distance, _STATION_MIN_DISTANCE_M) ** 2
            weight_sum += w
            speed_sum += w * speeds[i]
            sin_sum += w * math.sin(math.radians(dirs[i]))
            cos_sum += w * math.cos(math.radians(dirs[i]))
        speed = speed_sum / weight_sum
        direction = math.degrees(math.atan2(sin_sum, cos_sum)) % 360.0
        reach = self.tidal_influence_m
        full = reach * (1.0 - _INFLUENCE_TAPER)
        if nearest <= full:
            taper = 1.0
        elif nearest >= reach:
            taper = 0.0
        else:
            taper = (reach - nearest) / (reach - full)
        return speed, direction, taper

    def depthFactor(self, lat_deg: float, lon_deg: float) -> float:
        """Return the depth attenuation of the tidal current at a position."""
        if self.tidal_channel_depth <= 0.0:
            return 1.0
        depth = self.depth_at(lat_deg, lon_deg) if self.depth_at else None
        if depth is None or not math.isfinite(depth):
            if not self._warned_no_depth:
                self._warned_no_depth = True
                self.node.get_logger().warning(
                    'tidal current: channel_depth is set but no depth is '
                    'known here (no collision.grid_file, or off the grid); '
                    'the current is not attenuated there')
            return 1.0
        return max(self.tidal_shallow_floor,
                   min(1.0, depth / self.tidal_channel_depth))

    def tidalCurrent(self, lat_deg: float, lon_deg: float,
                     timestamp: rclpy.time.Time):
        """Return ``(speed, direction_deg, signal)`` of the tidal part.

        speed = station peak speed x |signal| x ebb_factor on the ebb x
        taper x depth factor; direction = the flood direction on the flood,
        its reverse on the ebb.
        """
        signal = self.tideSignal(timestamp)
        peak, direction, taper = self.stationBlend(lat_deg, lon_deg)
        if taper <= 0.0 or peak <= 0.0 or signal == 0.0:
            return 0.0, direction, signal
        speed = peak * abs(signal) * taper * self.depthFactor(lat_deg, lon_deg)
        if signal < 0.0:
            speed *= self.tidal_ebb_factor
            direction = (direction + 180.0) % 360.0
        return speed, direction, signal

    def getCurrent(self, lat, long, apply_noise: bool,
                   timestamp: Optional[rclpy.time.Time] = None):
        """Return the current at a position as ``{'speed', 'direction'}``.

        ``lat``/``long`` in radians (as the dynamics keep them). With the
        tidal current enabled and a ``timestamp``, its vector at this
        position and time is added to the steady current and the result
        carries ``'tide_signal'`` too; the noise applies to the sum.
        """
        current_speed = self.current_speed
        current_direction = self.current_direction
        tide_signal = None

        if self.tidal_enabled and timestamp is not None:
            tidal_speed, tidal_direction, tide_signal = self.tidalCurrent(
                math.degrees(lat), math.degrees(long), timestamp)
            if tidal_speed > 0.0:
                east = (current_speed * math.sin(math.radians(current_direction))
                        + tidal_speed * math.sin(math.radians(tidal_direction)))
                north = (current_speed * math.cos(math.radians(current_direction))
                         + tidal_speed * math.cos(math.radians(tidal_direction)))
                current_speed = math.hypot(east, north)
                current_direction = math.degrees(math.atan2(east, north)) % 360.0

        if apply_noise:
            current_speed = random.gauss(
                current_speed, current_speed * self.current_speed_noise)
            current_direction += random.gauss(
                0.0, self.current_direction_noise)

        result = {'speed': current_speed, 'direction': current_direction}
        if tide_signal is not None:
            result['tide_signal'] = tide_signal
        return result

    def getTide(self, timestamp: rclpy.time.Time) -> float:
        """Compute tide height above MLLW using harmonic constituents.

        :param timestamp: ROS time (used to derive hours since epoch)
        :returns: Tide height above MLLW in meters
        """
        nanoseconds = timestamp.nanoseconds
        hours = nanoseconds / 3.6e12

        # Z0 (mean sea level above MLLW) + harmonic variation
        tide = self.msl_above_mllw
        n = min(len(self.tide_amplitudes),
                len(self.tide_speeds),
                len(self.tide_phases))
        for i in range(n):
            speed_deg_per_hour = self.tide_speeds[i] * self.tide_speed_factor
            phase_rad = math.radians(self.tide_phases[i])
            speed_rad_per_hour = math.radians(speed_deg_per_hour)
            tide += self.tide_amplitudes[i] * math.cos(
                speed_rad_per_hour * hours - phase_rad)
        return tide

    def _wave_sum(self, amplitudes, periods, phases, t_sec: float) -> float:
        """Sum sinusoidal wave components at time t_sec."""
        value = 0.0
        n = min(len(amplitudes), len(periods), len(phases))
        for i in range(n):
            if periods[i] > 0:
                value += amplitudes[i] * math.sin(
                    2.0 * math.pi * t_sec / periods[i] + phases[i])
        return value

    def getWaves(self, timestamp: rclpy.time.Time) -> dict:
        """Compute wave-driven heave, roll, and pitch.

        :param timestamp: ROS time
        :returns: dict with 'heave' (meters), 'roll' (radians),
            'pitch' (radians)
        """
        t_sec = timestamp.nanoseconds / 1e9

        heave = self._wave_sum(
            self.wave_heave_amplitudes,
            self.wave_heave_periods,
            self.wave_heave_phases, t_sec)
        roll_deg = self._wave_sum(
            self.wave_roll_amplitudes,
            self.wave_roll_periods,
            self.wave_roll_phases, t_sec)
        pitch_deg = self._wave_sum(
            self.wave_pitch_amplitudes,
            self.wave_pitch_periods,
            self.wave_pitch_phases, t_sec)

        scale = self.wave_scale
        return {
            'heave': heave * scale,
            'roll': math.radians(roll_deg * scale),
            'pitch': math.radians(pitch_deg * scale),
        }

    def getEllipsoidalAltitude(self, timestamp: rclpy.time.Time) -> float:
        """Compute WGS84 ellipsoidal altitude for a surface vessel.

        :param timestamp: ROS time
        :returns: Ellipsoidal altitude in meters
        """
        return self.ellipsoid_to_mllw + self.getTide(timestamp)
