"""Soft grounding: a keel in the bottom ploughs to a stop instead of a wall.

With ``soft_grounding`` a boat whose keel touches (grid depth + tide less
than the draft) is let on with a drag of ``grounding_drag * penetration *
|V|`` against its motion; moving up the slope slower than
``grounding_crawl_speed`` it stops, and a keel deeper than
``grounding_stop_depth`` (or dry ground, or no data) is a wall as before.
Checked with the demo model (``config/demo.yaml``, draft 0.4 m) on linear
shoals (``contact_rig.write_shoal``) and on the collision tests' synthetic
shore (a cliff to land).

Runs under plain pytest (``colcon test``); no launch_test runner needed.
"""

import math

from asv_sim import collision
from asv_sim import model
import contact_rig
from contact_rig import launch
from contact_rig import SHOAL_EAST
import pytest
import rclpy
import rclpy.node
import synthetic_grid

SOFT = {'soft_grounding': True, 'grounding_drag': 6.0,
        'grounding_backing_factor': 0.25, 'grounding_stop_depth': 0.3,
        'grounding_crawl_speed': 0.5}
HALF = 17.5            # half the demo hull's length


@pytest.fixture
def demo():
    rclpy.init()
    node = rclpy.node.Node('soft_grounding_test',
                           parameter_overrides=contact_rig.demo_overrides())
    try:
        yield model.Model('demo', node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


def shoal_fixture(slope):
    @pytest.fixture(scope='module')
    def shoal(tmp_path_factory):
        from mbes_sim.bathy_grid import BathyGrid
        path = str(tmp_path_factory.mktemp('shoal') / 'shoal.tif')
        origin = contact_rig.write_shoal(path, slope)
        return origin, BathyGrid(path), slope
    return shoal


gradual = shoal_fixture(0.01)
steep = shoal_fixture(0.1)


def water_at(shoal, east):
    """Return the water depth (tide 0) at ``east`` m of a shoal."""
    return min(10.0, max(-2.0, -shoal[2] * (east - SHOAL_EAST)))


def boat_on(shoal, demo, speed, settings=SOFT, gap=3.0):
    """Return a rig and a boat heading east, its bow ``gap`` m short of the mud."""
    origin, grid, slope = shoal
    rig = contact_rig.Rig(demo, origin, grid=grid, settings=settings)
    rig.collisions.stop_on_terrain = True
    touch = SHOAL_EAST - demo.draft / slope       # where the water is the draft
    a = rig.add('a', touch - HALF - gap, 0.0, 90.0)
    launch(a, speed)
    return rig, a


def bow(rig, a):
    return rig.en(a)[0] + HALF


def keel(shoal, demo, rig, a):
    """Return how deep the bow's keel is in the bottom (m, < 0: afloat)."""
    return demo.draft - water_at(shoal, bow(rig, a))


class Stop:
    """Watch a boat from its first contact to where it stops."""

    def __init__(self, rig, a):
        self.rig, self.a = rig, a
        self.start = None
        self.stop = None
        self.deepest = -math.inf

    def __call__(self):
        rig, a = self.rig, self.a
        if self.start is None and rig.events:
            self.start = (rig.t, rig.en(a)[0])
        if self.start is not None and self.stop is None and a.speed == 0.0:
            self.stop = (rig.t - self.start[0], rig.en(a)[0] - self.start[1])


# a slide to a stop -----------------------------------------------------------

@pytest.mark.parametrize('speed, most', [(10.0, 20.0), (30.0, 35.0)])
def test_a_boat_crunches_to_a_stop_on_a_gradual_shoal(demo, gradual, speed, most):
    rig, a = boat_on(gradual, demo, speed)
    stop = Stop(rig, a)
    rig.run(10.0, {}, watch=stop)
    assert stop.start is not None, 'it never touched'
    assert stop.stop is not None, 'it never stopped'
    seconds, metres = stop.stop
    # a slide, not a wall: some metres and some time, within a hull length
    assert 5.0 < metres < most
    assert 1.0 < seconds < 5.0
    # it stopped in the mud, short of the wall
    assert 0.0 < keel(gradual, demo, rig, a) < SOFT['grounding_stop_depth']
    assert a.speed == 0.0


def test_a_faster_boat_slides_further(demo, gradual):
    distances = []
    for speed in (5.0, 10.0, 20.0):
        rig, a = boat_on(gradual, demo, speed)
        stop = Stop(rig, a)
        rig.run(10.0, {}, watch=stop)
        distances.append(stop.stop[1])
    assert distances == sorted(distances)
    assert distances[0] > 1.0


@pytest.mark.parametrize('speed', [10.0, 30.0])
def test_a_steep_shoal_is_nearly_a_wall(demo, steep, speed):
    rig, a = boat_on(steep, demo, speed)
    stop = Stop(rig, a)
    rig.run(5.0, {}, watch=stop)
    assert stop.stop is not None
    # the mud is 3 m wide at 10 %: the wall at the stop depth stops it
    assert stop.stop[1] < 4.0
    assert keel(steep, demo, rig, a) <= SOFT['grounding_stop_depth'] + 0.1 + 1e-9


def test_the_keel_never_goes_deeper_than_the_stop_depth(demo, gradual):
    """Full throttle held into the shoal: the wall holds it."""
    rig, a = boat_on(gradual, demo, 30.0)
    deepest = [-1.0]

    def watch():
        deepest[0] = max(deepest[0], keel(gradual, demo, rig, a))

    rig.run(15.0, {'a': (1.0, 0.0)}, watch=watch)
    # a cell of the grid (1 m at 1 %) beyond the depth at most
    assert deepest[0] <= SOFT['grounding_stop_depth'] + 0.01 + 1e-6
    assert abs(a.speed) < 0.5


# backing off -----------------------------------------------------------------

@pytest.mark.parametrize('throttle', [0.0, 1.0])
def test_full_reverse_frees_a_grounded_boat(demo, gradual, throttle):
    """Stick released or held forward into the wall, then full reverse."""
    rig, a = boat_on(gradual, demo, 30.0)
    rig.run(8.0, {'a': (throttle, 0.0)})
    held = rig.en(a)[0]
    assert keel(gradual, demo, rig, a) > 0.2
    rig.run(4.0, {'a': (-1.0, 0.0)})
    assert keel(gradual, demo, rig, a) < 0.0
    assert rig.en(a)[0] < held - 20.0
    assert a.speed < -10.0


def test_the_watchdogs_recovery_backs_a_grounded_boat_off(demo, gradual):
    """marine_simulation's demo_watchdog: half reverse helm for 4 s."""
    rig, a = boat_on(gradual, demo, 30.0)
    rig.run(8.0, {'a': (1.0, 0.0)})
    held = rig.en(a)[0]
    rig.run(4.0, {'a': (-0.5, 0.0)})
    assert rig.en(a)[0] < held - 10.0
    assert a.speed < -2.0
    rig.run(4.0, {'a': (-0.5, 0.0)})
    assert keel(gradual, demo, rig, a) < 0.0


def test_gentle_reverse_is_not_trapped(demo, gradual):
    rig, a = boat_on(gradual, demo, 30.0)
    rig.run(8.0, {})
    held = rig.en(a)[0]
    # a fifth of the stick: slow (the drag is strongest where the keel is
    # deepest), but it never stops backing, and it gets out
    trace = []
    rig.run(45.0, {'a': (-0.2, 0.0)}, watch=lambda: trace.append(a.speed))
    assert max(trace[30:]) < 0.0
    assert rig.en(a)[0] < held - 5.0
    # afloat again: nothing slows it but its own drag
    assert keel(gradual, demo, rig, a) < 0.0


def test_the_drag_opposes_the_motion_both_ways_and_never_reverses_it(
        demo, gradual):
    for speed in (6.0, -6.0):
        rig, a = boat_on(gradual, demo, 10.0)
        rig.run(8.0, {})
        assert keel(gradual, demo, rig, a) > 0.05
        before = rig.en(a)[0]
        launch(a, speed)
        rig.collisions.resolve(a, a.latitude, a.longitude,
                               contact_rig.ns(rig.t + 0.1), 0.1)
        # the same direction, slower: against the motion, never past rest
        assert 0.0 < a.speed / speed < 1.0
        assert rig.en(a)[0] == pytest.approx(before, abs=1e-6)


@pytest.mark.parametrize('speed, share', [
    (4.0, 1.0), (-4.0, SOFT['grounding_backing_factor'])])
def test_the_drag_is_the_implicit_step_of_k_p_v(demo, gradual, speed, share):
    """Up the slope the full drag, backing down it the backing share."""
    rig, a = boat_on(gradual, demo, 10.0)
    rig.run(8.0, {})
    lat, lon = a.latitude, a.longitude
    # the penetration the resolver sees is the bow's (the deepest point)
    penetration = keel(gradual, demo, rig, a)
    launch(a, speed)
    dt = 0.05
    rig.collisions.resolve(a, lat, lon, contact_rig.ns(rig.t + dt), dt)
    expected = speed / (1.0 + dt * share * SOFT['grounding_drag'] * penetration)
    assert a.speed == pytest.approx(expected, rel=0.01)


def test_a_slow_boat_backing_out_is_not_stopped_by_the_crawl_rule(
        demo, gradual):
    rig, a = boat_on(gradual, demo, 10.0)
    rig.run(8.0, {})
    lat, lon = a.latitude, a.longitude
    launch(a, -0.2)                   # under the crawl speed, down the slope
    rig.collisions.resolve(a, lat, lon, contact_rig.ns(rig.t + 0.033), 0.033)
    assert a.speed < 0.0
    launch(a, 0.2)                    # the same speed up the slope: stops
    rig.collisions.resolve(a, lat, lon, contact_rig.ns(rig.t + 0.066), 0.033)
    assert a.speed == 0.0


# what stays as it was ----------------------------------------------------------

def test_dry_land_is_still_a_wall(demo, world):
    """The synthetic shore: 1 m shelf (afloat at 0.4 m), then land."""
    lat0, lon0, grid = world
    rig = contact_rig.Rig(demo, (lat0, lon0), grid=grid, settings=SOFT)
    rig.collisions.stop_on_terrain = True
    a = rig.add('a', 0.0, 0.0, 90.0)
    launch(a, 20.0)
    speeds = []
    rig.run(4.0, {'a': (1.0, 0.0)},
            watch=lambda: speeds.append(a.speed) if rig.events else None)
    assert rig.events, 'it never reached the shore'
    # stopped dead where it touched, as before soft grounding
    assert speeds[0] == 0.0
    assert bow(rig, a) <= synthetic_grid.SHORE_EAST + 3.0
    assert abs(a.speed) < 0.5


def test_soft_grounding_off_is_the_dead_stop(demo, gradual):
    rig, a = boat_on(gradual, demo, 20.0, settings={})
    stop = Stop(rig, a)
    rig.run(3.0, {}, watch=stop)
    # the keel touches and the boat stops at once, where it touched
    assert stop.stop is not None and stop.stop[1] < 1.0
    assert keel(gradual, demo, rig, a) < 0.05


def test_soft_grounding_can_be_switched_off_live(demo, gradual):
    rig, a = boat_on(gradual, demo, 20.0)
    rig.run(0.3, {})
    assert rig.events and a.speed > 5.0          # in the mud, still going
    rig.collisions.configure(soft_grounding=False)
    rig.run(0.2, {})
    assert a.speed == 0.0


def test_a_rising_tide_floats_the_boat(demo, gradual):
    rig, a = boat_on(gradual, demo, 10.0)
    rig.run(8.0, {})
    assert keel(gradual, demo, rig, a) > 0.0
    rig.env.level = 1.0
    rig.run(4.0, {'a': (1.0, 0.0)})
    # the old mud is a metre deeper: it drives on, far past where it stopped
    assert a.speed > 5.0


# events ------------------------------------------------------------------

def test_one_aground_event_per_grounding_with_the_depth(demo, gradual):
    rig, a = boat_on(gradual, demo, 20.0)
    rig.run(10.0, {'a': (0.5, 0.0)})
    assert len(rig.events) == 1
    event = rig.events[0]
    assert event['kind'] == collision.KIND_TERRAIN and event['other'] == ''
    assert event['closing_speed'] == pytest.approx(20.0, rel=0.1)
    assert event['water_depth'] < demo.draft + 0.4
    infos = rig.log.at('info')
    assert len(infos) == 1 and 'touched the bottom or shore' in infos[0]


def test_a_second_grounding_after_backing_off_is_a_second_event(demo, gradual):
    rig, a = boat_on(gradual, demo, 20.0)
    rig.run(6.0, {})
    rig.run(4.0, {'a': (-1.0, 0.0)})
    rig.run(6.0, {'a': (1.0, 0.0)})
    assert len(rig.events) == 2


# robustness --------------------------------------------------------------

def test_a_long_stalled_step_does_not_tunnel_past_the_wall(demo, gradual):
    rig, a = boat_on(gradual, demo, 30.0, gap=30.0)
    demo.max_step = 1.0
    rig.step({}, dt=4.0)
    assert keel(gradual, demo, rig, a) <= SOFT['grounding_stop_depth'] + 0.02
    assert all(math.isfinite(v) for v in (a.speed, a.latitude, a.longitude))
    assert 0.0 <= a.speed < 30.0


def test_a_huge_drag_still_never_reverses_a_boat(demo, gradual):
    rig, a = boat_on(gradual, demo, 30.0,
                     settings=dict(SOFT, grounding_drag=1000.0))
    rig.run(3.0, {})
    assert a.speed >= 0.0
    rig.run(4.0, {'a': (-1.0, 0.0)})
    assert a.speed < 0.0      # even so, reverse moves it
