"""In-process test: several asv_sim platforms share one node.

Builds one ``AsvSim`` node with several platforms (synthetic names, not the
demo roster) from parameter files, and drives it from a second node in the
same process with bounded ``spin_once`` loops. Checks that

- every platform keeps its own start pose, ``mru_frame`` and model (one
  platform uses a second model so a mix-up shows),
- ``set_pose``, throttle and ``sim_reset`` act on one platform only,
- ``set_pose`` refuses a pose that is not on Earth instead of freezing the node,
- every key in ``config/demo.yaml`` is a declared ``Model`` parameter
  (``asv_sim`` silently ignores an override it did not declare).

Runs under plain pytest (``colcon test``); no launch_test runner needed.
"""

import math
import pathlib
import time

from asv_sim import collision
from asv_sim.asv_sim_node import AsvSim
from asv_sim_msgs.msg import Collision
from asv_sim_msgs.srv import SetPose
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import Bool
from std_msgs.msg import Float32
import synthetic_grid
import yaml

DEMO_CONFIG = pathlib.Path(__file__).resolve().parents[1] / 'config' / 'demo.yaml'

# name -> (lat, lon, heading); deliberately not the demo boat names.
PLATFORMS = {
    'alpha': (43.0700, -70.7100, 60.0),
    'bravo': (43.0710, -70.7090, 120.0),
    'charlie': (43.0720, -70.7080, 200.0),
}


# Platform -> model. The demo model is the shipped one; the second is a copy
# with a different top speed, so a platform bound to the wrong model fails.
MODELS = {'alpha': 'demo', 'bravo': 'demo', 'charlie': 'demo_fast'}
FAST_MAX_SPEED = 4.0


def _write_platform_file(path, extra=None):
    # asv_sim defaults to a 1 m/s current; drift would swamp the isolation
    # checks, so switch it off.
    params = {'platforms': list(PLATFORMS), 'environment.current.speed': 0.0}
    demo = yaml.safe_load(DEMO_CONFIG.read_text())['asv_sim']['ros__parameters']
    for key, value in demo.items():
        params[key.replace('models.demo.', 'models.demo_fast.', 1)] = value
    # The geometry below (boats 14 m apart bow to bow, a shore 50 m off) assumes the
    # C-Worker 4 hull; the demo's own hull is a 35 m ship for the CAMP display and
    # is not what these node mechanics are about.
    for m in ('demo', 'demo_fast'):
        params['models.%s.length' % m] = 4.0
        params['models.%s.beam' % m] = 1.7
    # The demo's tidal current (environment.current.tidal.*) would drift these
    # boats a metre or two per second; the isolation checks want still water.
    params['environment.current.tidal.enabled'] = False
    # ``extra`` overrides everything, the demo file's node-level keys included.
    params.update(extra or {})
    params['models.demo_fast.max_speed'] = FAST_MAX_SPEED
    for name, (lat, lon, heading) in PLATFORMS.items():
        params['platforms.%s.model' % name] = MODELS[name]
        params['platforms.%s.start_lat' % name] = lat
        params['platforms.%s.start_lon' % name] = lon
        params['platforms.%s.start_heading' % name] = heading
        params['platforms.%s.mru_frame' % name] = '%s/motion_sensor' % name
    path.write_text(yaml.safe_dump({'asv_sim': {'ros__parameters': params}}))


def _metres(a, b):
    """Approximate distance in metres between two (lat, lon) pairs."""
    dlat = (b[0] - a[0]) * 111320.0
    dlon = (b[1] - a[1]) * 111320.0 * math.cos(math.radians(a[0]))
    return math.hypot(dlat, dlon)


class Rig:
    """The node under test, a driver node and the spin helper."""

    def __init__(self, tmp_path, extra=None):
        platform_file = tmp_path / 'platforms.yaml'
        _write_platform_file(platform_file, extra)
        rclpy.init(args=[
            '--ros-args',
            '--params-file', str(DEMO_CONFIG),
            '--params-file', str(platform_file),
        ])
        try:
            self._build()
        except BaseException:
            # A failed constructor must not leave rclpy initialised for the
            # next test.
            rclpy.shutdown()
            raise

    def _build(self):
        self.sim = AsvSim()
        self.driver = rclpy.create_node('test_multi_platform_driver')
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.sim)
        self.executor.add_node(self.driver)

        self.fixes = {}
        self.collisions = []
        self.driver.create_subscription(
            Collision, '/asv_sim/collisions', self.collisions.append, 10)
        self.throttle_pubs = {}
        self.reset_pubs = {}
        self.pose_clients = {}
        for name in PLATFORMS:
            self.driver.create_subscription(
                NavSatFix, '/%s/position' % name,
                lambda msg, n=name: self.fixes.__setitem__(
                    n, (msg.latitude, msg.longitude)), 10)
            self.throttle_pubs[name] = self.driver.create_publisher(
                Float32, '/%s/throttle' % name, 10)
            self.reset_pubs[name] = self.driver.create_publisher(
                Bool, '/asv_sim/%s/sim_reset' % name, 10)
            self.pose_clients[name] = self.driver.create_client(
                SetPose, '/asv_sim/%s/set_pose' % name)

    def spin(self, seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            self.executor.spin_once(timeout_sec=0.02)

    def wait_for_fixes(self, timeout=10.0):
        deadline = time.monotonic() + timeout
        while len(self.fixes) < len(PLATFORMS):
            assert time.monotonic() < deadline, 'no position from %s' % (
                set(PLATFORMS) - set(self.fixes))
            self.executor.spin_once(timeout_sec=0.05)

    def fresh_fix(self, name, settle=0.6):
        """Return the next position message for a platform."""
        self.fixes.pop(name, None)
        deadline = time.monotonic() + settle + 5.0
        while name not in self.fixes:
            assert time.monotonic() < deadline, 'no fix for %s' % name
            self.executor.spin_once(timeout_sec=0.05)
        return self.fixes[name]

    def drive(self, name, throttle, seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            self.throttle_pubs[name].publish(Float32(data=throttle))
            self.executor.spin_once(timeout_sec=0.05)

    def call_set_pose(self, name, lat, lon, heading=0.0, quaternion=None):
        """Call set_pose and return the response (success or refusal)."""
        client = self.pose_clients[name]
        deadline = time.monotonic() + 5.0
        while not client.service_is_ready():
            assert time.monotonic() < deadline, 'set_pose not available'
            self.executor.spin_once(timeout_sec=0.05)
        request = SetPose.Request()
        request.pose.pose.position.latitude = lat
        request.pose.pose.position.longitude = lon
        if quaternion is None:
            yaw = math.radians(90.0 - heading)
            quaternion = (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))
        (request.pose.pose.orientation.x, request.pose.pose.orientation.y,
         request.pose.pose.orientation.z, request.pose.pose.orientation.w) = quaternion
        future = client.call_async(request)
        while not future.done():
            assert time.monotonic() < deadline, 'set_pose timed out'
            self.executor.spin_once(timeout_sec=0.05)
        return future.result()

    def set_pose(self, name, lat, lon, heading):
        assert self.call_set_pose(name, lat, lon, heading).success
        self.spin(0.5)

    def close(self):
        self.executor.shutdown()
        self.driver.destroy_node()
        self.sim.destroy_node()
        rclpy.shutdown()


@pytest.fixture
def rig(tmp_path):
    r = None
    try:
        r = Rig(tmp_path)
        r.wait_for_fixes()
        yield r
    finally:
        if r is not None:
            r.close()


def test_each_platform_has_its_own_start_pose_and_frame(rig):
    assert [p.name for p in rig.sim.platforms] == list(PLATFORMS)
    for platform in rig.sim.platforms:
        lat, lon, _ = PLATFORMS[platform.name]
        assert platform.mru_frame == '%s/motion_sensor' % platform.name
        assert platform.model is rig.sim.models[MODELS[platform.name]]
        fix = rig.fresh_fix(platform.name)
        assert _metres((lat, lon), fix) < 1.0, platform.name


def test_platforms_use_their_own_model(rig):
    assert rig.sim.models['demo'] is not rig.sim.models['demo_fast']
    assert rig.sim.models['demo'].max_speed != FAST_MAX_SPEED
    assert rig.sim.models['demo_fast'].max_speed == FAST_MAX_SPEED
    speeds = {p.name: p.model.max_speed for p in rig.sim.platforms}
    assert speeds == {'alpha': rig.sim.models['demo'].max_speed,
                      'bravo': rig.sim.models['demo'].max_speed,
                      'charlie': FAST_MAX_SPEED}


def test_set_pose_moves_only_that_platform(rig):
    before = {n: rig.fresh_fix(n) for n in PLATFORMS}
    target = (43.0800, -70.7000)
    rig.set_pose('bravo', target[0], target[1], 90.0)
    assert _metres(target, rig.fresh_fix('bravo')) < 1.0
    for name in ('alpha', 'charlie'):
        assert _metres(before[name], rig.fresh_fix(name)) < 1.0, name


def test_set_pose_heading_is_a_compass_heading(quiet_rig):
    # Heading 0 is north. A yaw sign error (heading 180) or a missing 90 degree
    # offset (heading 90, due east) both fail one of the two bounds. Dynamics
    # noise is off: the yaw noise is a random walk of the heading (measured:
    # median 12.6 degrees, 95th percentile 36 degrees after 5 s, 12 % of runs
    # beyond the 26.6 degrees the east/north bound allows), so with it on this
    # check failed in a few percent of runs for no reason of its own.
    rig = quiet_rig
    start = (43.0800, -70.7000)
    rig.set_pose('charlie', start[0], start[1], 0.0)
    rig.drive('charlie', 1.0, 5.0)
    end = rig.fresh_fix('charlie')
    east = (end[1] - start[1]) * 111320.0 * math.cos(math.radians(start[0]))
    north = (end[0] - start[0]) * 111320.0
    assert north > 2.0
    assert abs(east) < north / 10.0


def test_set_pose_stores_a_heading_in_zero_to_360(rig):
    platform = next(p for p in rig.sim.platforms if p.name == 'charlie')
    for heading in (200.0, 359.0, 10.0):
        request = SetPose.Request()
        yaw = math.radians(90.0 - heading)
        request.pose.pose.orientation.z = math.sin(yaw / 2.0)
        request.pose.pose.orientation.w = math.cos(yaw / 2.0)
        assert platform.set_pose(request, SetPose.Response()).success
        assert math.degrees(platform.dynamics.heading) == pytest.approx(heading)


@pytest.mark.parametrize('quaternion, heading', [
    ((0.0, 0.0, 1.0, 1.0), 0.0),            # not unit length: yaw 90 degrees = north
    ((0.0, 0.0, 1e5, 1e5), 0.0),           # large, still a direction
    ((0.0, 0.0, 1e-5, 1e-5), 0.0),          # small, still a direction
    ((0.0, 0.0, 2.0, 0.0), 270.0),          # yaw 180 degrees = west
], ids=['non-unit', 'large', 'small', 'z-only'])
def test_set_pose_normalises_the_quaternion(rig, quaternion, heading):
    platform = next(p for p in rig.sim.platforms if p.name == 'charlie')
    request = SetPose.Request()
    (request.pose.pose.orientation.x, request.pose.pose.orientation.y,
     request.pose.pose.orientation.z, request.pose.pose.orientation.w) = quaternion
    assert platform.set_pose(request, SetPose.Response()).success
    assert math.degrees(platform.dynamics.heading) == pytest.approx(heading)


NAN, INF = float('nan'), float('inf')


@pytest.mark.parametrize('lat, lon, quaternion', [
    (NAN, -70.7, None),
    (43.0, NAN, None),
    (INF, -70.7, None),
    (43.0, -INF, None),
    (91.0, -70.7, None),
    (-90.5, -70.7, None),
    (43.0, 180.5, None),
    (43.0, -70.7, (0.0, 0.0, 0.0, 0.0)),
    (43.0, -70.7, (0.0, 0.0, NAN, 1.0)),
    (43.0, -70.7, (INF, 0.0, 0.0, 1.0)),
    (43.0, -70.7, (1e308, 1e308, 1e308, -1e308)),
    (43.0, -70.7, (0.0, 0.0, 1e7, 1e7)),
], ids=['nan-lat', 'nan-lon', 'inf-lat', 'inf-lon', 'lat-high', 'lat-low',
        'lon-high', 'zero-quaternion', 'nan-quaternion', 'inf-quaternion',
        'huge-quaternion', 'implausible-quaternion'])
def test_set_pose_refuses_a_pose_that_is_not_on_earth(rig, lat, lon, quaternion):
    before = {n: rig.fresh_fix(n) for n in PLATFORMS}
    assert not rig.call_set_pose('bravo', lat, lon, quaternion=quaternion).success
    rig.spin(1.0)
    # The refusal changed nothing, and the node still runs (a NaN position
    # would hang its update timer, so no fix would arrive).
    for name in PLATFORMS:
        assert _metres(before[name], rig.fresh_fix(name)) < 1.0, name


def test_throttle_moves_only_that_platform(rig):
    before = {n: rig.fresh_fix(n) for n in PLATFORMS}
    rig.drive('bravo', 1.0, 5.0)
    assert _metres(before['bravo'], rig.fresh_fix('bravo')) > 2.0
    for name in ('alpha', 'charlie'):
        assert _metres(before[name], rig.fresh_fix(name)) < 1.0, name


def test_sim_reset_returns_each_platform_to_its_own_start(rig):
    rig.drive('alpha', 1.0, 3.0)
    rig.drive('charlie', 1.0, 3.0)
    for name in ('alpha', 'charlie'):
        lat, lon, _ = PLATFORMS[name]
        assert _metres((lat, lon), rig.fresh_fix(name)) > 1.0, (
            '%s never left its start, so the reset proves nothing' % name)
    for name in PLATFORMS:
        rig.reset_pubs[name].publish(Bool(data=True))
    rig.spin(1.0)
    for name, (lat, lon, _) in PLATFORMS.items():
        assert _metres((lat, lon), rig.fresh_fix(name)) < 1.0, name


def test_sim_reset_with_false_does_nothing(rig):
    rig.drive('alpha', 1.0, 3.0)
    rig.reset_pubs['alpha'].publish(Bool(data=False))
    rig.spin(1.0)
    lat, lon, _ = PLATFORMS['alpha']
    assert _metres((lat, lon), rig.fresh_fix('alpha')) > 1.0


@pytest.mark.parametrize('how', ['sim_reset', 'set_pose'])
def test_reset_and_set_pose_drop_the_last_command(rig, how):
    # Called directly: within 0.5 s of a command, update() would apply it
    # again unless the reset forgot it.
    platform = next(p for p in rig.sim.platforms if p.name == 'alpha')
    platform.throttle_callback(Float32(data=1.0))
    platform.rudder_callback(Float32(data=0.5))
    if how == 'sim_reset':
        platform.reset_callback(Bool(data=True))
    else:
        request = SetPose.Request()
        request.pose.pose.position.latitude = PLATFORMS['alpha'][0]
        request.pose.pose.position.longitude = PLATFORMS['alpha'][1]
        request.pose.pose.orientation.w = 1.0
        assert platform.set_pose(request, SetPose.Response()).success
    assert platform.last_command_timestamp is None
    platform.update()
    assert platform.throttle == 0.0
    assert platform.rudder == 0.0


def test_demo_config_keys_are_declared_model_parameters(rig):
    config = yaml.safe_load(DEMO_CONFIG.read_text())
    keys = list(config['asv_sim']['ros__parameters'])
    assert keys
    undeclared = [k for k in keys if not rig.sim.has_parameter(k)]
    assert undeclared == []


# contact (issue #111) -------------------------------------------------------

# Dynamics noise would turn a head-on meeting into a glancing one that slides
# past; the contact tests want it exact.
NO_NOISE = {'models.%s.%s_noise' % (m, k): 0.0
            for m in ('demo', 'demo_fast')
            for k in ('thrust', 'yaw_rate', 'drag')}


# The demo's boats bounce (collision.boat_restitution); the blocking tests pin
# the historical rule, restitution 0, which every other configuration keeps.
BLOCKING = dict(NO_NOISE, **{'collision.boat_restitution': 0.0})


@pytest.fixture
def quiet_rig(tmp_path):
    r = None
    try:
        r = Rig(tmp_path, BLOCKING)
        r.wait_for_fixes()
        yield r
    finally:
        if r is not None:
            r.close()


@pytest.fixture
def bumper_rig(tmp_path):
    """Run the node with the demo's contact settings as they are (bumpers)."""
    r = None
    try:
        r = Rig(tmp_path, NO_NOISE)
        r.wait_for_fixes()
        yield r
    finally:
        if r is not None:
            r.close()


def _east_of(lat, lon, metres):
    return lat, lon + metres / (111320.0 * math.cos(math.radians(lat)))


def _drive_both(rig, seconds, a_throttle, b_throttle):
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        rig.throttle_pubs['alpha'].publish(Float32(data=a_throttle))
        rig.throttle_pubs['bravo'].publish(Float32(data=b_throttle))
        rig.executor.spin_once(timeout_sec=0.05)


def test_boats_block_each_other_through_the_node_and_report_it(quiet_rig):
    rig = quiet_rig
    lat, lon = 43.0700, -70.7100
    rig.set_pose('alpha', lat, lon, 90.0)
    rig.set_pose('bravo', *_east_of(lat, lon, 14.0), 270.0)
    _drive_both(rig, 8.0, 1.0, 1.0)
    rig.spin(0.5)
    alpha = rig.fresh_fix('alpha')
    bravo = rig.fresh_fix('bravo')
    gap = _metres(alpha, bravo)
    # bow to bow: the hulls are 4 m long, so the centres stay 4 m apart
    assert 3.6 < gap < 4.6, gap
    events = [(e.platform, e.other) for e in rig.collisions]
    assert events and set(events) <= {('alpha', 'bravo'), ('bravo', 'alpha')}
    assert all(e.kind == Collision.KIND_BOAT for e in rig.collisions)
    assert len(rig.collisions) <= 4, 'one event per contact, not per step'


def test_a_boat_can_back_out_through_the_node(quiet_rig):
    rig = quiet_rig
    lat, lon = 43.0700, -70.7100
    rig.set_pose('alpha', lat, lon, 90.0)
    rig.set_pose('bravo', *_east_of(lat, lon, 14.0), 270.0)
    _drive_both(rig, 8.0, 1.0, 1.0)
    before = _metres(rig.fresh_fix('alpha'), rig.fresh_fix('bravo'))
    _drive_both(rig, 6.0, -1.0, -1.0)
    after = _metres(rig.fresh_fix('alpha'), rig.fresh_fix('bravo'))
    assert after > before + 3.0


def test_the_demo_boats_bounce_apart_through_the_node(bumper_rig):
    rig = bumper_rig
    assert rig.sim.collisions.boat_restitution == pytest.approx(0.7)
    lat, lon = 43.0700, -70.7100
    rig.set_pose('alpha', lat, lon, 90.0)
    rig.set_pose('bravo', *_east_of(lat, lon, 14.0), 270.0)
    # A short burst at each other, then both sticks released: they meet at
    # several m/s and the hit throws them apart.
    _drive_both(rig, 1.2, 1.0, 1.0)
    _drive_both(rig, 2.0, 0.0, 0.0)
    gap = _metres(rig.fresh_fix('alpha'), rig.fresh_fix('bravo'))
    assert gap > 4.0 + 1.0, gap
    assert rig.sim.collisions.bounces >= 1
    events = {(e.platform, e.other) for e in rig.collisions}
    assert events and events <= {('alpha', 'bravo'), ('bravo', 'alpha')}
    assert all(e.closing_speed > 1.0 for e in rig.collisions)


def _set(rig, name, value):
    return rig.sim.set_parameters([Parameter(name, value=value)])[0]


def test_the_demo_contact_settings_reach_the_resolver(bumper_rig):
    demo = yaml.safe_load(DEMO_CONFIG.read_text())['asv_sim']['ros__parameters']
    for key in collision.SETTINGS:
        assert getattr(bumper_rig.sim.collisions, key) == demo['collision.' + key], key


def test_the_bounce_settings_are_declared_live_and_validated(tmp_path):
    r = Rig(tmp_path, {'collision.boat_restitution': 0.5,
                       'collision.object_restitution': 0.2})
    try:
        collisions = r.sim.collisions
        for key in ('boat_restitution', 'object_restitution', 'max_spin_rate',
                    'bounce_min_speed'):
            assert r.sim.has_parameter('collision.' + key), key
        assert (collisions.boat_restitution, collisions.object_restitution) == (0.5, 0.2)
        assert _set(r, 'collision.boat_restitution', 0.25).successful
        assert collisions.boat_restitution == 0.25
        assert _set(r, 'collision.max_spin_rate', 30.0).successful
        assert collisions.max_spin_rate == 30.0
        for name, value in (('collision.boat_restitution', 1.5),
                            ('collision.boat_restitution', -0.1),
                            ('collision.object_restitution', float('nan')),
                            ('collision.boat_restitution', 'high'),
                            ('collision.max_spin_rate', -1.0),
                            ('collision.bounce_min_speed', float('inf'))):
            assert not _set(r, name, value).successful, (name, value)
        # a refused value leaves the resolver as it was
        assert collisions.boat_restitution == 0.25
        assert collisions.object_restitution == 0.2
        assert collisions.max_spin_rate == 30.0
    finally:
        r.close()


def test_the_grounding_settings_are_declared_live_and_validated(tmp_path):
    r = Rig(tmp_path, {'collision.soft_grounding': True,
                       'collision.grounding_drag': 4.0})
    try:
        collisions = r.sim.collisions
        for key in ('soft_grounding', 'grounding_drag', 'grounding_backing_factor',
                    'grounding_stop_depth', 'grounding_crawl_speed'):
            assert r.sim.has_parameter('collision.' + key), key
        assert collisions.soft_grounding is True
        assert collisions.grounding_drag == 4.0
        assert _set(r, 'collision.soft_grounding', False).successful
        assert collisions.soft_grounding is False
        assert _set(r, 'collision.grounding_stop_depth', 0.2).successful
        assert collisions.grounding_stop_depth == 0.2
        for name, value in (('collision.grounding_stop_depth', 0.0),
                            ('collision.grounding_drag', float('inf')),
                            ('collision.grounding_drag', -1.0),
                            ('collision.grounding_backing_factor', 1.5),
                            ('collision.grounding_crawl_speed', -0.5),
                            ('collision.soft_grounding', 1.0)):
            assert not _set(r, name, value).successful, (name, value)
        assert collisions.grounding_stop_depth == 0.2
        assert collisions.grounding_drag == 4.0
        assert collisions.soft_grounding is False
    finally:
        r.close()


def test_the_contact_settings_default_to_the_historical_contact():
    rclpy.init()
    try:
        sim = AsvSim()
        try:
            for key in collision.SETTINGS:
                assert sim.has_parameter('collision.' + key), key
            assert sim.collisions.boat_restitution == 0.0
            assert sim.collisions.object_restitution == 0.0
            assert sim.collisions.soft_grounding is False
        finally:
            sim.destroy_node()
    finally:
        rclpy.shutdown()


def test_collision_boats_false_lets_boats_pass(tmp_path):
    r = Rig(tmp_path, dict(NO_NOISE, **{'collision.boats': False}))
    try:
        r.wait_for_fixes()
        lat, lon = 43.0700, -70.7100
        r.set_pose('alpha', lat, lon, 90.0)
        r.set_pose('bravo', *_east_of(lat, lon, 14.0), 270.0)
        _drive_both(r, 8.0, 1.0, 1.0)
        r.spin(0.5)
        alpha = r.fresh_fix('alpha')
        bravo = r.fresh_fix('bravo')
        assert alpha[1] > bravo[1], 'they passed through each other'
        assert r.collisions == []
    finally:
        r.close()


@pytest.mark.parametrize('value', [False, True])
def test_collision_stop_on_terrain_is_declared_and_reaches_the_resolver(
        tmp_path, value):
    r = Rig(tmp_path, {'collision.stop_on_terrain': value})
    try:
        assert r.sim.has_parameter('collision.stop_on_terrain')
        assert r.sim.collisions.stop_on_terrain is value
    finally:
        r.close()


def test_an_unreadable_collision_grid_refuses_to_start(tmp_path):
    with pytest.raises(Exception):  # noqa: B017 - the GDAL error type
        Rig(tmp_path, {'collision.grid_file': str(tmp_path / 'absent.tif')})
    assert not rclpy.ok()


def test_the_grid_stops_a_boat_at_the_shore_through_the_node(tmp_path):
    grid = str(tmp_path / 'truth.tif')
    lat, lon = synthetic_grid.write_grid(grid)
    # The node reads the clock for its tide, and the synthetic land (-2 m) is
    # flooded by a tide above 2.4 m: pin the tide at 0 so the test does not
    # depend on the time of day.
    flat_tide = {'environment.tide.constituents.amplitudes': [0.0],
                 'environment.tide.constituents.speeds': [0.0],
                 'environment.tide.constituents.phases': [0.0],
                 'environment.tide.msl_above_mllw': 0.0}
    r = Rig(tmp_path, dict(NO_NOISE, **flat_tide,
                           **{'collision.grid_file': grid}))
    try:
        r.wait_for_fixes()
        r.set_pose('alpha', *_east_of(lat, lon, 20.0), 90.0)
        r.drive('alpha', 1.0, 18.0)
        r.spin(0.5)
        east = r.fresh_fix('alpha')
        distance = _metres((lat, lon), east)
        # the shore is 50 m east of the origin; the bow is 2 m ahead of the
        # reference point, the grid is a degree off true east
        assert 40.0 < distance < 51.5, distance  # 20 m start + run
        kinds = {e.kind for e in r.collisions}
        assert kinds == {Collision.KIND_TERRAIN}
    finally:
        r.close()


ENC_DIR = pathlib.Path(__file__).resolve().parents[1] / 'enc'


def test_the_node_reads_charted_objects_from_a_cell_directory(tmp_path):
    r = Rig(tmp_path, {'collision.enc_dir': str(ENC_DIR),
                       'collision.enc_footprints': ['BOYLAT=2.0', 'UWTROC=0']})
    try:
        r.wait_for_fixes()
        sources = r.sim.collisions.sources
        objects = [s for s in sources
                   if type(s).__name__ == 'ChartedObjectSource']
        assert len(objects) == 1
        klasses = {p.klass for p in objects[0].primitives}
        assert 'SLCONS' in klasses and 'UWTROC' not in klasses
        assert {p.radius for p in objects[0].primitives
                if p.klass == 'BOYLAT'} == {2.0}
    finally:
        r.close()


@pytest.mark.parametrize('extra', [
    {'collision.enc_dir': '/no/such/enc'},
    {'collision.enc_dir': str(ENC_DIR),
     'collision.enc_footprints': ['LNDARE=1']},
])
def test_unusable_charted_object_settings_refuse_to_start(tmp_path, extra):
    with pytest.raises((FileNotFoundError, ValueError)):
        Rig(tmp_path, extra)
    assert not rclpy.ok()
