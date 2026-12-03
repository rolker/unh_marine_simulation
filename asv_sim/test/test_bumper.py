"""Bumper boats: restitution impulses between hulls and off charted objects.

With ``boat_restitution`` (``object_restitution``) above 0 a closing contact
is an impulse along the contact normal: the hulls' masses, the lever of the
contact point and a hull-rectangle yaw inertia, written back into each
boat's ``(speed, sway)`` and its yaw state. Checked here with the demo model
(``config/demo.yaml``: prop drive, Nomoto, sideslip, 35 m by 15 m), with a
heavier copy of it, and with the variants that have no sideslip or no spin
state; the impulse function itself on many random configurations.

Runs under plain pytest (``colcon test``); no launch_test runner needed.
"""

import math
import random
import types

from asv_sim import collision
from asv_sim import model
import contact_rig
from contact_rig import DT
from contact_rig import launch
from contact_rig import overlap
from contact_rig import world_velocity
import pytest
import rclpy
import rclpy.node
from rclpy.parameter import Parameter

ORIGIN = (43.0743, -70.7108)
BOUNCY = {'boat_restitution': 0.7, 'object_restitution': 0.4,
          'max_spin_rate': 90.0, 'bounce_min_speed': 1.0}


@pytest.fixture
def models():
    overrides = (contact_rig.demo_overrides('demo')
                 + contact_rig.demo_overrides('heavy')
                 + [Parameter('models.heavy.mass', value=6000.0)]
                 + contact_rig.demo_overrides('rigid')
                 + [Parameter('models.rigid.max_lateral_acceleration', value=0.0),
                    Parameter('models.rigid.drift_drag_coefficient', value=0.0),
                    Parameter('models.rigid.nomoto_length', value=0.0)])
    rclpy.init()
    node = rclpy.node.Node('bumper_test', parameter_overrides=overrides)
    try:
        yield {name: model.Model(name, node)
               for name in ('demo', 'heavy', 'rigid', 'jet')}
    finally:
        node.destroy_node()
        rclpy.shutdown()


@pytest.fixture
def demo(models):
    return models['demo']


class Spy:
    """Record the bodies' velocities around every applied impulse."""

    def __init__(self, monkeypatch):
        self.calls = []
        real = collision.impulse

        def spy(bodies, normal, e, min_speed, max_spin):
            before = [snapshot(b.dyn) for b in bodies]
            vn = sum(b.sign * b.normal_velocity(normal) for b in bodies)
            bounced = real(bodies, normal, e, min_speed, max_spin)
            # each body's contact point, from its own centre
            self.calls.append({
                'names': [b.dyn.name for b in bodies], 'normal': normal,
                'points': [b.point for b in bodies],
                'vn': vn, 'bounced': bounced, 'before': before,
                'after': [snapshot(b.dyn) for b in bodies]})
            return bounced

        monkeypatch.setattr(collision, 'impulse', spy)

    @staticmethod
    def of(call, name, when='after'):
        """Return the snapshot of boat ``name`` in a call."""
        return call[when][call['names'].index(name)]

    def applied(self):
        return [c for c in self.calls if c['vn'] < 0.0]

    def bounces(self):
        return [c for c in self.calls if c['bounced']]


def snapshot(d):
    vx, vy = world_velocity(d)
    return types.SimpleNamespace(vx=vx, vy=vy, speed=d.speed, sway=d.sway,
                                 nomoto=d.nomoto_yaw_rate, yaw=d.yaw_rate,
                                 mass=d.model.mass,
                                 inertia=collision.hull_inertia(d.model))


def approach(rig, name, target, heading, aim, gap=0.3, mdl=None):
    """Add boat ``name`` heading at ``aim`` with its hull ``gap`` m short of ``target``."""
    h = math.radians(heading)
    fx, fy = math.sin(h), math.cos(h)
    lo, hi = 0.0, 200.0
    d = rig.add(name, aim[0] - fx * hi, aim[1] - fy * hi, heading, mdl)
    for _ in range(60):
        mid = (lo + hi) / 2.0
        rig.place(d, aim[0] - fx * mid, aim[1] - fy * mid, heading)
        if overlap(d, target) > 0.0:
            lo = mid
        else:
            hi = mid
    rig.place(d, aim[0] - fx * (hi + gap), aim[1] - fy * (hi + gap), heading)
    return d


def ram(models, speed, target_heading=90.0, heading=90.0, aim=(0.0, 0.0),
        rammer='demo', target='demo', settings=None):
    rig = contact_rig.Rig(models[rammer], ORIGIN,
                          settings=dict(BOUNCY, **(settings or {})))
    b = rig.add('b', 0.0, 0.0, target_heading, models[target])
    a = approach(rig, 'a', b, heading, aim, mdl=models[rammer])
    launch(a, speed)
    return rig, a, b


# settings ------------------------------------------------------------------

def test_every_new_setting_defaults_to_the_historical_contact():
    c = collision.Collisions()
    assert c.boat_restitution == 0.0 and c.object_restitution == 0.0
    assert c.soft_grounding is False


@pytest.mark.parametrize('name, value', [
    ('boat_restitution', 1.01), ('boat_restitution', -0.01),
    ('object_restitution', math.nan), ('boat_restitution', math.inf),
    ('boat_restitution', '0.5'), ('boat_restitution', True),
    ('max_spin_rate', -1.0), ('bounce_min_speed', -0.1),
    ('grounding_drag', -1.0), ('grounding_stop_depth', 0.0),
    ('grounding_crawl_speed', -1.0), ('soft_grounding', 1),
    ('no_such_setting', 1.0)])
def test_a_bad_setting_is_refused_and_nothing_is_set(name, value):
    c = collision.Collisions()
    assert collision.setting_problem(name, value)
    good = 'boat_restitution' if name != 'boat_restitution' \
        else 'object_restitution'
    with pytest.raises(ValueError):
        c.configure(**{good: 0.3, name: value})
    assert getattr(c, good) == 0.0


def test_restitution_one_is_allowed_and_integers_are_taken():
    c = collision.Collisions(boat_restitution=1, object_restitution=0.5)
    assert c.boat_restitution == 1.0 and isinstance(c.boat_restitution, float)
    assert c.object_restitution == 0.5


# boat to boat --------------------------------------------------------------

def test_an_in_line_ram_conserves_momentum_and_loses_energy_by_e_squared(
        models, monkeypatch):
    spy = Spy(monkeypatch)
    rig, a, b = ram(models, 10.0, rammer='demo', target='heavy')
    rig.run(1.0, {})
    calls = spy.applied()
    assert len(calls) == 1
    call = calls[0]
    a0, b0 = spy.of(call, 'a', 'before'), spy.of(call, 'b', 'before')
    a1, b1 = spy.of(call, 'a'), spy.of(call, 'b')
    e = BOUNCY['boat_restitution']
    for axis in ('vx', 'vy'):
        p0 = a0.mass * getattr(a0, axis) + b0.mass * getattr(b0, axis)
        p1 = a1.mass * getattr(a1, axis) + b1.mass * getattr(b1, axis)
        assert p1 == pytest.approx(p0, abs=1e-9 * a0.mass * 10.0)
    # the relative velocity along the normal reverses, times e
    n = call['normal']

    def along(s0, s1):
        return (s0.vx - s1.vx) * n[0] + (s0.vy - s1.vy) * n[1]

    assert along(a1, b1) == pytest.approx(-e * along(a0, b0), abs=1e-6)
    # the energy lost is (1 - e^2) mu vn^2 / 2
    mu = a0.mass * b0.mass / (a0.mass + b0.mass)
    lost = 0.5 * mu * (1.0 - e * e) * along(a0, b0) ** 2

    def energy(s):
        return 0.5 * s.mass * (s.vx ** 2 + s.vy ** 2)

    assert energy(a0) + energy(b0) - energy(a1) - energy(b1) == pytest.approx(
        lost, rel=1e-6)
    # a centred hit does not spin either boat
    # (to the local frame's noise: a lever of a fraction of a millimetre)
    assert a1.nomoto == pytest.approx(0.0, abs=1e-3)
    assert b1.nomoto == pytest.approx(0.0, abs=1e-3)
    # the heavier target takes less of the speed: 1.7 * 2000 / 8000 = 0.425
    assert b1.vx == pytest.approx((1.0 + e) * a0.mass / (a0.mass + b0.mass)
                                  * a0.vx, rel=1e-9)


def test_equal_boats_head_on_swap_most_of_the_speed(models):
    rig, a, b = ram(models, 10.0)
    rig.run(3 * DT, {})
    e = BOUNCY['boat_restitution']
    v = rig.events[0]['closing_speed']
    assert b.speed == pytest.approx((1.0 + e) / 2.0 * v, rel=0.05)
    assert a.speed == pytest.approx((1.0 - e) / 2.0 * v, abs=0.3)
    assert rig.collisions.bounces == 1


def test_an_off_centre_hit_spins_both_boats_and_the_spin_decays(
        models, monkeypatch):
    spy = Spy(monkeypatch)
    # a, heading north-east, hits the port bow of b (heading north) about 9 m
    # ahead of its centre: b is pushed east at a point north of its centre,
    # so it spins clockwise (compass positive)
    rig, a, b = ram(models, 20.0, target_heading=0.0, heading=45.0,
                    aim=(0.0, 24.0))
    rig.run(0.5, {})
    call = spy.bounces()[0]
    point = call['points'][call['names'].index('b')]
    assert point[0] < -7.0 and point[1] > 5.0, point
    assert spy.of(call, 'b').nomoto > math.radians(5.0)
    # and a, pushed back at its bow's port side, the other way
    assert spy.of(call, 'a').nomoto < -math.radians(5.0)
    peak = max(abs(b.nomoto_yaw_rate), abs(a.nomoto_yaw_rate))
    rig.run(8.0, {})
    # the Nomoto lag (at most 2 s) takes it back to the rudder's rate (0)
    assert abs(b.nomoto_yaw_rate) < 0.05 * peak
    assert abs(a.nomoto_yaw_rate) < 0.05 * peak


def test_the_spin_of_one_impact_is_bounded(models, monkeypatch):
    spy = Spy(monkeypatch)
    rig, a, b = ram(models, 30.0, target_heading=0.0, heading=45.0,
                    aim=(0.0, 10.0), settings={'max_spin_rate': 5.0})
    rig.run(0.3, {})
    calls = spy.applied()
    assert calls
    bound = math.radians(5.0)
    for call in calls:
        for s0, s1 in zip(call['before'], call['after']):
            assert abs(s1.nomoto - s0.nomoto) <= bound * (1.0 + 1e-9)
    # the bound takes spin away, it does not take the bounce: b still flies
    assert spy.bounces()
    assert math.hypot(b.speed, b.sway) > 5.0


def test_no_spin_with_max_spin_rate_zero(models, monkeypatch):
    spy = Spy(monkeypatch)
    rig, a, b = ram(models, 20.0, target_heading=0.0, heading=45.0,
                    aim=(0.0, 10.0), settings={'max_spin_rate': 0.0})
    rig.run(0.3, {})
    for call in spy.applied():
        for s0, s1 in zip(call['before'], call['after']):
            assert s1.nomoto == s0.nomoto


def test_a_hull_without_sideslip_keeps_only_its_surge(models, monkeypatch):
    """A T-bone of a boat without sideslip: it cannot be shoved sideways.

    The impulse is that of a free hull; the target keeps only its surge
    share (none: it is pushed square to its bow), so the shove is lost to
    its keel and the rammer is left with what a free target leaves it.
    """
    spy = Spy(monkeypatch)
    rig, a, b = ram(models, 10.0, target_heading=0.0, target='rigid')
    rig.run(0.2, {})
    call = spy.bounces()[0]
    b0, b1 = spy.of(call, 'b', 'before'), spy.of(call, 'b')
    assert b1.sway == 0.0
    assert abs(b1.speed) < 1e-6 and b1.yaw == b0.yaw
    a0, a1 = spy.of(call, 'a', 'before'), spy.of(call, 'a')
    e = BOUNCY['boat_restitution']
    assert a1.vx == pytest.approx((1.0 - e) / 2.0 * a0.vx, rel=1e-6)
    assert contact_rig.kinetic_energy(a) < 0.5 * a0.mass * a0.vx ** 2


def test_a_hull_without_sideslip_projects_the_impulse_onto_its_surge(
        models, monkeypatch):
    """Rammed from astern at 45 deg, a rigid hull takes the surge share."""
    spy = Spy(monkeypatch)
    rig, a, b = ram(models, 10.0, target_heading=45.0, heading=90.0,
                    target='rigid')
    rig.run(0.2, {})
    call = spy.bounces()[0]
    b0, b1 = spy.of(call, 'b', 'before'), spy.of(call, 'b')
    assert b1.sway == 0.0
    assert b1.speed > 0.5
    # what it took is the free-body velocity change along its bow
    n = call['normal']
    if call['names'][0] == 'b':
        n = (-n[0], -n[1])
    m = b0.mass
    forward = (math.sin(math.radians(45.0)), math.cos(math.radians(45.0)))
    a0, a1 = spy.of(call, 'a', 'before'), spy.of(call, 'a')
    j = m * (a1.vx - a0.vx) / n[0]     # the impulse on a, along n
    assert b1.speed == pytest.approx(
        -j / m * (n[0] * forward[0] + n[1] * forward[1]), rel=1e-6)


def test_the_prop_drive_without_nomoto_is_not_spun(models, monkeypatch):
    spy = Spy(monkeypatch)
    rig, a, b = ram(models, 20.0, target_heading=0.0, heading=45.0,
                    aim=(0.0, 10.0), rammer='rigid', target='rigid')
    rig.run(0.3, {})
    assert spy.bounces()
    for call in spy.applied():
        for s0, s1 in zip(call['before'], call['after']):
            assert s1.yaw == s0.yaw


def test_the_jet_drive_takes_the_spin_on_its_yaw_rate(models, monkeypatch):
    spy = Spy(monkeypatch)
    jet = models['jet']
    rig = contact_rig.Rig(jet, ORIGIN, settings=BOUNCY)
    b = rig.add('b', 0.0, 0.0, 0.0)
    a = approach(rig, 'a', b, 45.0, (0.0, 2.5))
    launch(a, 2.5)
    rig.run(0.5, {})
    call = spy.bounces()[0]
    assert spy.of(call, 'b').yaw > spy.of(call, 'b', 'before').yaw
    peak = abs(b.yaw_rate)
    rig.run(20.0, {})
    assert abs(b.yaw_rate) < 0.1 * peak


def test_no_repeated_impulse_while_the_hulls_stay_in_contact(models):
    """A boat pushing another with its stick held: it rests on it and pushes.

    It may bounce off a few times first (each comeback a new contact at
    more than bounce_min_speed); once it rests on b the contact goes on and
    no impulse with the restitution is applied.
    """
    rig, a, b = ram(models, 5.0)
    rig.run(12.0, {'a': (0.3, 0.0)})
    first = rig.collisions.bounces
    events = len(rig.events)
    assert first >= 1
    gap_trace = []
    rig.run(5.0, {'a': (0.3, 0.0)},
            watch=lambda: gap_trace.append(overlap(a, b)))
    # pushing: no more bounces, the same contact all along, no overlap, and
    # b pushed along at a's speed
    assert rig.collisions.bounces == first
    assert len(rig.events) == events
    assert max(gap_trace) < 0.05
    assert b.speed > 1.0 and b.speed == pytest.approx(a.speed, abs=0.3)


def test_boats_at_rest_in_contact_are_not_kicked(models, monkeypatch):
    spy = Spy(monkeypatch)
    rig = contact_rig.Rig(models['demo'], ORIGIN, settings=BOUNCY)
    b = rig.add('b', 0.0, 0.0, 0.0)
    a = rig.add('a', 14.9, 0.0, 0.0)     # side by side, 0.1 m of overlap
    rig.run(2.0, {})
    assert rig.collisions.bounces == 0
    assert all(c['vn'] >= 0.0 for c in spy.calls)
    assert overlap(a, b) < 1e-6
    assert math.hypot(a.speed, a.sway) < 0.1 and math.hypot(b.speed, b.sway) < 0.1


def test_separating_hulls_get_no_impulse(models, monkeypatch):
    spy = Spy(monkeypatch)
    rig = contact_rig.Rig(models['demo'], ORIGIN, settings=BOUNCY)
    rig.add('b', 0.0, 0.0, 90.0)
    a = rig.add('a', -34.5, 0.0, 90.0)     # touching b's stern
    launch(a, -5.0)                         # backing away
    rig.run(0.5, {})
    assert not spy.applied()
    assert a.speed < -4.0


@pytest.mark.parametrize('heading', [90.0, 45.0])
def test_no_tunnelling_at_forty_metres_a_second(models, heading):
    rig = contact_rig.Rig(models['demo'], ORIGIN, settings=BOUNCY)
    b = rig.add('b', 0.0, 0.0, 270.0)
    a = approach(rig, 'a', b, heading, (0.0, 0.0), gap=20.0)
    launch(a, 40.0)
    launch(b, 40.0)
    rig.boats['b'].heading = math.radians(270.0)
    worst = [0.0]
    rig.run(2.0, {'a': (1.0, 0.0), 'b': (1.0, 0.0)},
            watch=lambda: worst.__setitem__(0, max(worst[0], overlap(a, b))))
    assert worst[0] < 0.5
    assert rig.collisions.bounces >= 1
    if heading == 90.0:
        # head on: a stays on its own side of b
        assert rig.en(a)[0] < rig.en(b)[0]


def test_one_event_per_contact_with_the_closing_speed(models):
    rig, a, b = ram(models, 12.0)
    rig.run(3.0, {})
    boat = [e for e in rig.events if e['kind'] == collision.KIND_BOAT]
    assert len(boat) == 1
    assert boat[0]['platform'] == 'a' and boat[0]['other'] == 'b'
    assert boat[0]['closing_speed'] == pytest.approx(12.0, rel=0.05)
    assert len([m for m in rig.log.at('info') if 'touched boat b' in m]) == 1


def test_a_long_stalled_step_neither_tunnels_nor_gains_energy(models):
    demo = models['demo']
    rig = contact_rig.Rig(demo, ORIGIN, settings=BOUNCY)
    b = rig.add('b', 0.0, 0.0, 90.0)
    a = approach(rig, 'a', b, 90.0, (0.0, 0.0), gap=30.0)
    launch(a, 30.0)
    energy = contact_rig.kinetic_energy(a)
    demo.max_step = 1.0
    # one 3 s gap: three 1 s sub-steps, each checked in hops
    rig.step({}, dt=3.0)
    assert overlap(a, b) < 0.5
    assert rig.en(a)[0] < rig.en(b)[0]
    after = contact_rig.kinetic_energy(a) + contact_rig.kinetic_energy(b)
    assert after <= energy
    for d in (a, b):
        assert all(math.isfinite(v) for v in (
            d.speed, d.sway, d.nomoto_yaw_rate, d.latitude, d.longitude))


def test_restitution_zero_is_the_blocking_rule(models):
    """Restitution 0 is the old rule exactly: the other boat is not moved."""
    rig, a, b = ram(models, 10.0, settings={'boat_restitution': 0.0})
    rig.run(1.0, {})
    assert b.speed == 0.0 and b.sway == 0.0
    assert rig.collisions.bounces == 0


# charted objects -----------------------------------------------------------

def pier_rig(models, settings=None, name='demo'):
    rig = contact_rig.Rig(models[name], ORIGIN,
                          primitives=[contact_rig.pier(0.0, -300.0, 0.0, 300.0)],
                          settings=dict(BOUNCY, **(settings or {})))
    return rig


def test_a_boat_bounces_off_a_pier_with_the_object_restitution(
        models, monkeypatch):
    spy = Spy(monkeypatch)
    rig = pier_rig(models)
    a = rig.add('a', -40.0, 0.0, 90.0)
    # bow 1 m from the pier's face (half axis 10 + radius 7.5 + pier 1)
    rig.place(a, -19.5, 0.0, 90.0)
    launch(a, 10.0)
    rig.run(1.0, {})
    call = spy.bounces()[0]
    a0, a1 = call['before'][0], call['after'][0]
    assert a1.vx == pytest.approx(-BOUNCY['object_restitution'] * a0.vx,
                                  rel=1e-9)
    assert a1.vy == pytest.approx(a0.vy, abs=1e-9)
    assert a.speed < -2.0
    assert [e['other'] for e in rig.events] == ['SLCONS']
    assert rig.collisions.bounces == 1


def test_a_hull_glancing_along_a_pier_keeps_its_way_along_it(
        models, monkeypatch):
    spy = Spy(monkeypatch)
    rig = pier_rig(models)
    # 20 deg off the pier's line, its hull 0.2 m from the pier's face
    reach = 10.0 * math.sin(math.radians(20.0)) + 7.5 + 1.0
    a = rig.add('a', -40.0, -100.0, 20.0)
    rig.place(a, -reach - 0.2, -100.0, 20.0)
    launch(a, 15.0)
    pier = ((0.0, -300.0), (0.0, 300.0), 1.0)
    worst = [0.0]

    def watch():
        hit = collision.capsule_penetration(collision.capsule_axis(
            rig.en(a), a.heading, a.model.length, a.model.beam), pier)
        worst[0] = max(worst[0], 0.0 if hit is None else hit[0])

    rig.run(2.0, {'a': (0.5, 0.0)}, watch=watch)
    call = spy.bounces()[0]
    a0, a1 = call['before'][0], call['after'][0]
    n = call['normal']
    # frictionless: the centre's velocity along the pier does not change
    assert a1.vx * -n[1] + a1.vy * n[0] == pytest.approx(
        a0.vx * -n[1] + a0.vy * n[0], abs=1e-9)
    # and it goes on north along the pier, never into it
    assert worst[0] < 0.1
    assert rig.en(a)[1] > -100.0 + 15.0
    assert math.hypot(a.speed, a.sway) > 5.0


def test_a_boat_held_against_a_pier_rests_there(models):
    rig = pier_rig(models)
    a = rig.add('a', -40.0, 0.0, 90.0)
    rig.place(a, -19.5, 0.0, 90.0)
    launch(a, 4.0)
    rig.run(1.0, {'a': (1.0, 0.0)})
    first = rig.collisions.bounces
    rig.run(4.0, {'a': (1.0, 0.0)})
    assert rig.collisions.bounces == first
    assert rig.en(a)[0] + 17.5 + 1.0 <= 0.05
    assert len(rig.events) == 1


def test_object_restitution_zero_slides_as_before(models):
    rig = pier_rig(models, {'object_restitution': 0.0})
    a = rig.add('a', -40.0, 0.0, 90.0)
    rig.place(a, -19.5, 0.0, 90.0)
    launch(a, 10.0)
    rig.run(1.0, {})
    assert rig.collisions.bounces == 0
    assert abs(a.speed) < 0.3


# the impulse itself --------------------------------------------------------

def fake(mass, length, beam, heading, speed, sway, rate, sideslip, drive):
    m = types.SimpleNamespace(
        mass=mass, length=length, beam=beam,
        max_lateral_acceleration=1.0 if sideslip else 0.0,
        propulsion_type='jet' if drive == 'jet' else 'prop',
        nomoto_length=10.0 if drive == 'nomoto' else 0.0)
    return types.SimpleNamespace(
        name='x', model=m, heading=heading, speed=speed,
        sway=sway if sideslip else 0.0, yaw_rate=rate, nomoto_yaw_rate=rate)


def energy(d):
    """Return the kinetic energy of the motion a contact can change."""
    vx, vy = world_velocity(d)
    e = 0.5 * d.model.mass * (vx * vx + vy * vy)
    if d.model.propulsion_type == 'jet':
        e += 0.5 * collision.hull_inertia(d.model) * d.yaw_rate ** 2
    elif d.model.nomoto_length > 0.0:
        e += 0.5 * collision.hull_inertia(d.model) * d.nomoto_yaw_rate ** 2
    return e


@pytest.mark.parametrize('seed', range(40))
def test_an_impulse_never_adds_energy(seed):
    rng = random.Random(seed)
    for _ in range(50):
        bodies = []
        angle = rng.uniform(0.0, 2.0 * math.pi)
        normal = (math.cos(angle), math.sin(angle))
        max_spin = rng.choice([0.0, 0.05, 0.5, math.radians(90.0), 100.0])
        count = rng.choice([1, 2])
        for sign in (1.0, -1.0)[:count]:
            d = fake(rng.uniform(100.0, 10000.0), rng.uniform(4.0, 40.0),
                     rng.uniform(1.0, 4.0), rng.uniform(0.0, 2.0 * math.pi),
                     rng.uniform(-40.0, 40.0), rng.uniform(-10.0, 10.0),
                     rng.uniform(-1.0, 1.0), rng.random() < 0.5,
                     rng.choice(['jet', 'nomoto', 'plain']))
            point = (rng.uniform(-20.0, 20.0), rng.uniform(-20.0, 20.0))
            bodies.append(collision._Body(d, point, sign, normal, max_spin))
        e = rng.choice([0.0, 0.3, 0.7, 1.0])
        before = sum(energy(b.dyn) for b in bodies)
        vn = sum(b.sign * b.normal_velocity(normal) for b in bodies)
        rates = [(b.dyn.nomoto_yaw_rate, b.dyn.yaw_rate) for b in bodies]
        collision.impulse(bodies, normal, e, rng.choice([0.0, 1.0]), max_spin)
        after = sum(energy(b.dyn) for b in bodies)
        assert after <= before * (1.0 + 1e-12) + 1e-9
        for b, (nomoto, rate) in zip(bodies, rates):
            assert abs(b.dyn.nomoto_yaw_rate - nomoto) <= max_spin * (1 + 1e-9)
            assert abs(b.dyn.yaw_rate - rate) <= max_spin * (1 + 1e-9)
        if vn >= 0.0:
            assert after == before


def test_an_elastic_impulse_between_free_bodies_keeps_the_energy():
    rng = random.Random(7)
    for _ in range(200):
        angle = rng.uniform(0.0, 2.0 * math.pi)
        normal = (math.cos(angle), math.sin(angle))
        bodies = []
        for sign in (1.0, -1.0):
            d = fake(rng.uniform(500.0, 5000.0), 20.0, 5.0,
                     rng.uniform(0.0, 6.28), rng.uniform(-10.0, 10.0),
                     rng.uniform(-3.0, 3.0), rng.uniform(-0.2, 0.2), True,
                     'nomoto')
            bodies.append(collision._Body(
                d, (rng.uniform(-10, 10), rng.uniform(-10, 10)), sign,
                normal, 1000.0))
        vn = sum(b.sign * b.normal_velocity(normal) for b in bodies)
        before = sum(energy(b.dyn) for b in bodies)
        collision.impulse(bodies, normal, 1.0, 0.0, 1000.0)
        after = sum(energy(b.dyn) for b in bodies)
        if vn < 0.0:
            assert after == pytest.approx(before, rel=1e-9)


def test_the_hull_inertia_is_the_rectangle_of_the_hull(demo):
    assert collision.hull_inertia(demo) == pytest.approx(
        2000.0 * (35.0 ** 2 + 15.0 ** 2) / 12.0)


def test_a_massless_boat_does_not_bounce_and_is_reported():
    log = contact_rig.Log()
    c = collision.Collisions(logger=log, boat_restitution=0.7)
    a = fake(0.0, 35.0, 15.0, math.pi / 2.0, 5.0, 0.0, 0.0, True, 'nomoto')
    b = fake(2000.0, 35.0, 15.0, math.pi / 2.0, 0.0, 0.0, 0.0, True, 'nomoto')
    a.name, b.name = 'a', 'b'
    a.latitude = b.latitude = math.radians(43.0)
    a.longitude, b.longitude = math.radians(-70.0), math.radians(-70.0001)
    c.register(a)
    c.register(b)
    contact = collision.Contact(collision.KIND_BOAT, 'b', (-1.0, 0.0),
                                (0.0, 0.0), math.nan, (-17.5, 0.0))
    c._bounce(a, contact)
    assert (a.speed, b.speed) == (5.0, 0.0)
    assert c.bounces == 0
    assert any('cannot take a contact impulse' in m for m in log.at('warning'))
