"""Contact with every new option off is bit-for-bit what it was.

The bumper-boat restitution (``boat_restitution``, ``object_restitution``)
and the soft grounding (``soft_grounding``) are opt-in. With all of them at
0 or off, a scenario with boat, charted-object and terrain contacts must give
exactly the states and events it gave before they existed. ``PINS`` was
recorded with the resolver as it was (jazzy at d6d7a76), for the demo model
(prop drive, Nomoto, sideslip, 35 m by 15 m hull) and for the node defaults
(a jet, the C-Worker 4 hull), with ``stop_on_terrain`` off and on.

``float.hex`` is exact; the pins are this machine's IEEE doubles. A libm
that rounds a transcendental differently would show here too, and the pins
would then be recorded again with the old resolver, not edited.

Run with ``ASV_SIM_PRINT_PINS=1`` (and ``-s``) to print the values.

Runs under plain pytest (``colcon test``); no launch_test runner needed.
"""

import os
import pprint

from asv_sim import charts
from asv_sim import model
import contact_rig
import pytest
import rclpy
import rclpy.node

FIELDS = ('latitude', 'longitude', 'heading', 'speed', 'sway', 'yaw_rate',
          'nomoto_yaw_rate', 'a')

# Boats in metres from the origin for a 35 m hull (scaled with the length):
# a and b meet head on with b turning, c runs onto the shore at an angle,
# d hits a pier and e a pile.
LAYOUT = (
    ('a', (-150.0, 0.0), 90.0, (1.0, 0.0)),
    ('b', (-90.0, 5.0), 270.0, (0.5, 0.3)),
    ('c', (-150.0, -80.0), 60.0, (1.0, 0.0)),
    ('d', (-250.0, -200.0), 90.0, (1.0, 0.1)),
    ('e', (-250.0, 200.0), 100.0, (1.0, 0.0)),
)


def objects(scale):
    return [
        charts.Primitive('SLCONS', -180.0 * scale, -230.0 * scale,
                         -180.0 * scale, -170.0 * scale, 1.0, None),
        charts.Primitive('PILPNT', -120.0 * scale, 195.0 * scale,
                         -120.0 * scale, 195.0 * scale, 1.5, None),
    ]


def scenario(mdl, world, stop, settings=None):
    lat0, lon0, grid = world
    scale = mdl.length / 35.0
    # The synthetic shore is 50 m east of the origin whatever the hull:
    # shift the layout so every boat meets what it is aimed at.
    shift = 50.0 - 100.0 * scale
    rig = contact_rig.Rig(mdl, (lat0, lon0), grid=grid,
                          primitives=[p._replace(x0=p.x0 + shift,
                                                 x1=p.x1 + shift)
                                      for p in objects(scale)],
                          settings=settings)
    rig.collisions.stop_on_terrain = stop
    commands = {}
    for name, (east, north), heading, command in LAYOUT:
        rig.add(name, east * scale + shift, north * scale, heading)
        commands[name] = command
    states = []
    for _ in range(3):
        rig.run(10.0, commands)
        states.append({name: tuple(float.hex(float(getattr(d, f)))
                                   for f in FIELDS)
                       for name, d in rig.boats.items()})
    events = [(e['platform'], e['kind'], e['other'],
               float.hex(float(e['closing_speed']))) for e in rig.events]
    return {'states': states, 'events': events}


@pytest.fixture
def models():
    rclpy.init()
    node = rclpy.node.Node('contact_pin_test',
                           parameter_overrides=contact_rig.demo_overrides())
    try:
        yield {'demo': model.Model('demo', node),
               'jet': model.Model('jet', node)}
    finally:
        node.destroy_node()
        rclpy.shutdown()


CASES = [(name, stop) for name in ('demo', 'jet') for stop in (False, True)]


def test_print_pins(models, world):
    if not os.environ.get('ASV_SIM_PRINT_PINS'):
        pytest.skip('set ASV_SIM_PRINT_PINS=1 to print the pins')
    pprint.pprint({case: scenario(models[case[0]], world, case[1])
                   for case in CASES}, width=100)


@pytest.mark.parametrize('case', CASES)
def test_every_option_off_is_bit_for_bit_the_old_contact(models, world, case):
    pinned = PINS[case]
    got = scenario(models[case[0]], world, case[1])
    # every contact kind is in the scenario (else the pin proves little)
    kinds = {e[1] for e in pinned['events']}
    assert kinds == {0, 1, 2}, kinds
    assert got == pinned


PINS = {
    ('demo', False): {
        'events': [
            ('a', 0, 'b', '0x1.a0ab2012a48c1p+4'),
            ('b', 0, 'a', '0x1.18da29a1bb935p+3'),
            ('d', 2, 'SLCONS', '0x1.e245f6fef120ep+4'),
            ('b', 0, 'a', '0x1.9b177ccd5e37cp-1'),
            ('c', 1, '', '0x1.13a0880a8c4e3p+5'),
            ('e', 1, '', '0x0.0p+0'),
            ('a', 1, '', '0x1.3b26d6c006e7dp+5'),
            ('d', 1, '', '0x1.081c5efcb8de6p+5'),
        ],
        'states': [
            {
                'a': (
                    '0x1.80ea579fd9191p-1', '-0x1.3bf24fda5ecb2p+0', '0x1.921fb54442d18p+0',
                    '0x1.b77ddebc2b3a6p+4', '0x0.0p+0', '0x0.0p+0',
                    '0x0.0p+0', '0x1.db64e323df7ddp+2',
                ),
                'b': (
                    '0x1.80eb270b88794p-1', '-0x1.3bf2dc7bc4298p+0', '0x1.7933ea8338ac8p+2',
                    '0x1.818119e58c41dp+3', '0x0.0p+0', '0x1.e98412e09e521p-3',
                    '0x1.e98412e09e521p-3', '0x1.6b17f6874df27p-1',
                ),
                'c': (
                    '0x1.80eb8c390df55p-1', '-0x1.3befe31180ca8p+0', '0x1.0c152382d7365p+0',
                    '0x1.5dc48cbabd765p-5', '0x0.0p+0', '0x0.0p+0',
                    '0x0.0p+0', '-0x1.1d38180000000p-25',
                ),
                'd': (
                    '0x1.80e61267f96c0p-1', '-0x1.3bf3ccd584861p+0', '0x1.361dd80038a98p+1',
                    '0x1.854b070ce05efp-1', '0x0.0p+0', '0x1.ceaef9ed78efbp-5',
                    '0x1.ceaef9ed78efbp-5', '0x1.5a65bf4765d80p-3',
                ),
                'e': (
                    '0x1.80ed655b9bb97p-1', '-0x1.3bf0385c4ff0cp+0', '0x1.becde5da115a9p+0',
                    '0x1.3f272427803c2p+5', '0x0.0p+0', '0x0.0p+0',
                    '0x0.0p+0', '0x1.1d7a9f3f77bacp-4',
                ),
            },
            {
                'a': (
                    '0x1.80ea579fd3d9ep-1', '-0x1.3befe68e37a9bp+0', '0x1.921fb54442d18p+0',
                    '0x1.2e21b623b3419p-1', '0x0.0p+0', '0x0.0p+0',
                    '0x0.0p+0', '-0x1.44bbab8000000p-23',
                ),
                'b': (
                    '0x1.80ec276b680a6p-1', '-0x1.3bf1bea79c006p+0', '0x1.39ffbf33bfa06p+1',
                    '0x1.bc090a82830c5p+3', '0x0.0p+0', '0x1.31054944c8781p-2',
                    '0x1.31054944c8781p-2', '0x1.ffcb0664b0584p-7',
                ),
                'c': (
                    '0x1.80eb8c390df55p-1', '-0x1.3befe31180ca8p+0', '0x1.0c152382d7365p+0',
                    '0x1.5dc48cbabd765p-5', '0x0.0p+0', '0x0.0p+0',
                    '0x0.0p+0', '-0x1.1d38180000000p-25',
                ),
                'd': (
                    '0x1.80e47aa602e63p-1', '-0x1.3bf3942417d7fp+0', '0x1.aacece0ae01f9p+1',
                    '0x1.3c8e9e1163605p+0', '0x0.0p+0', '0x1.18079e08f5925p-3',
                    '0x1.18079e08f5925p-3', '0x1.65788e87c0c60p-1',
                ),
                'e': (
                    '0x1.80ecccee2463ep-1', '-0x1.3bedeac0fb926p+0', '0x1.becde5da115a9p+0',
                    '0x1.3fffadd448ee4p+5', '0x0.0p+0', '0x0.0p+0',
                    '0x0.0p+0', '0x1.b10e3219a7971p-14',
                ),
            },
            {
                'a': (
                    '0x1.80ea579fd3d9ep-1', '-0x1.3befe68e37a9bp+0', '0x1.921fb54442d18p+0',
                    '0x1.2e21b623b3419p-1', '0x0.0p+0', '0x0.0p+0',
                    '0x0.0p+0', '-0x1.44bbab8000000p-23',
                ),
                'b': (
                    '0x1.80ead62095cf7p-1', '-0x1.3bf2b05c80a62p+0', '0x1.5c36f1da0ca0dp+2',
                    '0x1.bd4b5494091bcp+3', '0x0.0p+0', '0x1.323a967faf2e8p-2',
                    '0x1.323a967faf2e8p-2', '0x1.58213a053c431p-12',
                ),
                'c': (
                    '0x1.80eb8c390df55p-1', '-0x1.3befe31180ca8p+0', '0x1.0c152382d7365p+0',
                    '0x1.5dc48cbabd765p-5', '0x0.0p+0', '0x0.0p+0',
                    '0x0.0p+0', '-0x1.1d38180000000p-25',
                ),
                'd': (
                    '0x1.80e45adaf693dp-1', '-0x1.3bf3b79be006fp+0', '0x1.ff5b65fba4636p+1',
                    '0x1.b9371cda07533p+1', '0x0.0p+0', '0x1.c8e0f633def29p-5',
                    '0x1.c8e0f633def29p-5', '0x1.1111ed5b0c024p+4',
                ),
                'e': (
                    '0x1.80ecccee2463ep-1', '-0x1.3bedeac0fb926p+0', '0x1.becde5da115a9p+0',
                    '0x1.3fffffe0e3e56p+5', '0x0.0p+0', '0x0.0p+0',
                    '0x0.0p+0', '0x1.47e8ce370399fp-23',
                ),
            },
        ],
    },
    ('demo', True): {
        'events': [
            ('a', 0, 'b', '0x1.a0ab2012a48c1p+4'),
            ('b', 0, 'a', '0x1.18da29a1bb935p+3'),
            ('d', 2, 'SLCONS', '0x1.e245f6fef120ep+4'),
            ('b', 0, 'a', '0x1.9b177ccd5e37cp-1'),
            ('c', 1, '', '0x1.13a0880a8c4e3p+5'),
            ('e', 1, '', '0x0.0p+0'),
            ('a', 1, '', '0x1.3b26d6c006e7dp+5'),
            ('d', 1, '', '0x1.081c5efcb8de6p+5'),
        ],
        'states': [
            {
                'a': (
                    '0x1.80ea579fd9191p-1', '-0x1.3bf24fda5ecb2p+0', '0x1.921fb54442d18p+0',
                    '0x1.b77ddebc2b3a6p+4', '0x0.0p+0', '0x0.0p+0',
                    '0x0.0p+0', '0x1.db64e323df7ddp+2',
                ),
                'b': (
                    '0x1.80eb270b88794p-1', '-0x1.3bf2dc7bc4298p+0', '0x1.7933ea8338ac8p+2',
                    '0x1.818119e58c41dp+3', '0x0.0p+0', '0x1.e98412e09e521p-3',
                    '0x1.e98412e09e521p-3', '0x1.6b17f6874df27p-1',
                ),
                'c': (
                    '0x1.80eb8bce143aep-1', '-0x1.3befe31070cbap+0', '0x1.0c152382d7365p+0',
                    '0x0.0p+0', '0x0.0p+0', '0x0.0p+0',
                    '0x0.0p+0', '0x0.0p+0',
                ),
                'd': (
                    '0x1.80e61267f96c0p-1', '-0x1.3bf3ccd584861p+0', '0x1.361dd80038a98p+1',
                    '0x1.854b070ce05efp-1', '0x0.0p+0', '0x1.ceaef9ed78efbp-5',
                    '0x1.ceaef9ed78efbp-5', '0x1.5a65bf4765d80p-3',
                ),
                'e': (
                    '0x1.80ed655b9bb97p-1', '-0x1.3bf0385c4ff0cp+0', '0x1.becde5da115a9p+0',
                    '0x1.3f272427803c2p+5', '0x0.0p+0', '0x0.0p+0',
                    '0x0.0p+0', '0x1.1d7a9f3f77bacp-4',
                ),
            },
            {
                'a': (
                    '0x1.80ea579fd3d9ep-1', '-0x1.3befe68e37a9bp+0', '0x1.921fb54442d18p+0',
                    '0x0.0p+0', '0x0.0p+0', '0x0.0p+0',
                    '0x0.0p+0', '0x0.0p+0',
                ),
                'b': (
                    '0x1.80ec276b680a6p-1', '-0x1.3bf1bea79c006p+0', '0x1.39ffbf33bfa06p+1',
                    '0x1.bc090a82830c5p+3', '0x0.0p+0', '0x1.31054944c8781p-2',
                    '0x1.31054944c8781p-2', '0x1.ffcb0664b0584p-7',
                ),
                'c': (
                    '0x1.80eb8bce143aep-1', '-0x1.3befe31070cbap+0', '0x1.0c152382d7365p+0',
                    '0x0.0p+0', '0x0.0p+0', '0x0.0p+0',
                    '0x0.0p+0', '0x0.0p+0',
                ),
                'd': (
                    '0x1.80e47c9411bb3p-1', '-0x1.3bf393c54d01dp+0', '0x1.957ce28b31422p+1',
                    '0x0.0p+0', '0x0.0p+0', '0x1.746cde434d566p-10',
                    '0x0.0p+0', '0x0.0p+0',
                ),
                'e': (
                    '0x1.80eccbe730025p-1', '-0x1.3bede6c7d8d2ap+0', '0x1.becde5da115a9p+0',
                    '0x0.0p+0', '0x0.0p+0', '0x0.0p+0',
                    '0x0.0p+0', '0x0.0p+0',
                ),
            },
            {
                'a': (
                    '0x1.80ea579fd3d9ep-1', '-0x1.3befe68e37a9bp+0', '0x1.921fb54442d18p+0',
                    '0x0.0p+0', '0x0.0p+0', '0x0.0p+0',
                    '0x0.0p+0', '0x0.0p+0',
                ),
                'b': (
                    '0x1.80ead62095cf7p-1', '-0x1.3bf2b05c80a62p+0', '0x1.5c36f1da0ca0dp+2',
                    '0x1.bd4b5494091bcp+3', '0x0.0p+0', '0x1.323a967faf2e8p-2',
                    '0x1.323a967faf2e8p-2', '0x1.58213a053c431p-12',
                ),
                'c': (
                    '0x1.80eb8bce143aep-1', '-0x1.3befe31070cbap+0', '0x1.0c152382d7365p+0',
                    '0x0.0p+0', '0x0.0p+0', '0x0.0p+0',
                    '0x0.0p+0', '0x0.0p+0',
                ),
                'd': (
                    '0x1.80e47c78719efp-1', '-0x1.3bf393d824428p+0', '0x1.974e6aa1527aap+1',
                    '0x0.0p+0', '0x0.0p+0', '0x1.746cde434d566p-10',
                    '0x0.0p+0', '0x0.0p+0',
                ),
                'e': (
                    '0x1.80eccbe730025p-1', '-0x1.3bede6c7d8d2ap+0', '0x1.becde5da115a9p+0',
                    '0x0.0p+0', '0x0.0p+0', '0x0.0p+0',
                    '0x0.0p+0', '0x0.0p+0',
                ),
            },
        ],
    },
    ('jet', False): {
        'events': [
            ('b', 0, 'a', '0x1.b543844ae7054p+1'),
            ('a', 0, 'b', '0x1.13ed0fc9fc8f9p+1'),
            ('d', 2, 'SLCONS', '0x1.5acdaf5a03424p+1'),
            ('e', 2, 'PILPNT', '0x1.5de72f4162eedp+0'),
            ('c', 1, '', '0x1.540181c9dc6d4p+1'),
            ('a', 1, '', '0x1.5fffffc91dea0p+1'),
            ('e', 1, '', '0x1.93cc3d52f98aep+0'),
        ],
        'states': [
            {
                'a': (
                    '0x1.80ea63f2b5bf0p-1', '-0x1.3befdde5a5cafp+0', '0x1.921fb54442d18p+0',
                    '0x1.5ffffdc8198ebp+1', '0x0.0p+0', '0x0.0p+0',
                    '0x0.0p+0', '0x1.2be8570250eebp-20',
                ),
                'b': (
                    '0x1.80ea8aa6d61b0p-1', '-0x1.3bf020725bf86p+0', '0x1.5d8aee8e78559p+2',
                    '0x1.2a338f0d4442ep+1', '0x0.0p+0', '0x1.5c347e7e07e0ep-4',
                    '0x0.0p+0', '0x1.6d20a185421afp-19',
                ),
                'c': (
                    '0x1.80ea73a7e0a57p-1', '-0x1.3befc6d8658d3p+0', '0x1.0c152382d7365p+0',
                    '0x1.5fffffffffe55p+1', '0x0.0p+0', '0x0.0p+0',
                    '0x0.0p+0', '0x1.c980004cc179cp-41',
                ),
                'd': (
                    '0x1.80e9ec732918dp-1', '-0x1.3bf02576a106ep+0', '0x1.f30a76acf3e6cp+0',
                    '0x1.4d8fd045ab656p-6', '0x0.0p+0', '0x1.79ca138bbdceap-5',
                    '0x0.0p+0', '0x1.64f88cab0ba00p-8',
                ),
                'e': (
                    '0x1.80eaca3c010dbp-1', '-0x1.3befec1bb2c48p+0', '0x1.becde5da115a9p+0',
                    '0x1.5fffad74692f0p+1', '0x0.0p+0', '0x0.0p+0',
                    '0x0.0p+0', '0x1.5cbc474fa2130p-15',
                ),
            },
            {
                'a': (
                    '0x1.80ea63f2b5bf2p-1', '-0x1.3befaf011f892p+0', '0x1.921fb54442d18p+0',
                    '0x1.0828f21cf9704p-3', '0x0.0p+0', '0x0.0p+0',
                    '0x0.0p+0', '-0x1.1cc1298000000p-25',
                ),
                'b': (
                    '0x1.80eaf89e2ec76p-1', '-0x1.3bf03fb9ab1b0p+0', '0x1.d36d0de6bddcap-6',
                    '0x1.2a33969403a04p+1', '0x0.0p+0', '0x1.5c347e7e07e0ep-4',
                    '0x0.0p+0', '0x0.0p+0',
                ),
                'c': (
                    '0x1.80ea87f76a94ap-1', '-0x1.3befae9c38b10p+0', '0x1.0c152382d7365p+0',
                    '0x1.2faa52b00f202p-7', '0x0.0p+0', '0x0.0p+0',
                    '0x0.0p+0', '-0x1.f2eb1c0000000p-28',
                ),
                'd': (
                    '0x1.80e9e64131c3fp-1', '-0x1.3bf02461cbc08p+0', '0x1.348cce644f9e6p+1',
                    '0x1.45565bfe4f3ddp-3', '0x0.0p+0', '0x1.79ca138bbdd00p-5',
                    '0x0.0p+0', '0x1.dcc36b81c1d80p-6',
                ),
                'e': (
                    '0x1.80eaba52a41fdp-1', '-0x1.3befb010b53cfp+0', '0x1.becde5da115a9p+0',
                    '0x1.0cd6587d36f8ap-2', '0x0.0p+0', '0x0.0p+0',
                    '0x0.0p+0', '-0x1.3a8c860000000p-25',
                ),
            },
            {
                'a': (
                    '0x1.80ea63f2b5bf2p-1', '-0x1.3befaf011f892p+0', '0x1.921fb54442d18p+0',
                    '0x1.0828f21cf9704p-3', '0x0.0p+0', '0x0.0p+0',
                    '0x0.0p+0', '-0x1.1cc1298000000p-25',
                ),
                'b': (
                    '0x1.80eb63a45232cp-1', '-0x1.3bf01c0368318p+0', '0x1.c1dd068cbfc92p-1',
                    '0x1.2a33969403a04p+1', '0x0.0p+0', '0x1.5c347e7e07e0ep-4',
                    '0x0.0p+0', '0x0.0p+0',
                ),
                'c': (
                    '0x1.80ea87f76a94ap-1', '-0x1.3befae9c38b10p+0', '0x1.0c152382d7365p+0',
                    '0x1.2faa52b00f202p-7', '0x0.0p+0', '0x0.0p+0',
                    '0x0.0p+0', '-0x1.f2eb1c0000000p-28',
                ),
                'd': (
                    '0x1.80e9942990c18p-1', '-0x1.3bf00e21ae5e4p+0', '0x1.6f94617225496p+1',
                    '0x1.5fce2a3efdc95p+1', '0x0.0p+0', '0x1.79ca138bbdd00p-5',
                    '0x0.0p+0', '0x1.ec61b0529ba0fp-30',
                ),
                'e': (
                    '0x1.80eaba52a41fdp-1', '-0x1.3befb010b53cfp+0', '0x1.becde5da115a9p+0',
                    '0x1.0cd6587d36f8ap-2', '0x0.0p+0', '0x0.0p+0',
                    '0x0.0p+0', '-0x1.3a8c860000000p-25',
                ),
            },
        ],
    },
    ('jet', True): {
        'events': [
            ('b', 0, 'a', '0x1.b543844ae7054p+1'),
            ('a', 0, 'b', '0x1.13ed0fc9fc8f9p+1'),
            ('d', 2, 'SLCONS', '0x1.5acdaf5a03424p+1'),
            ('e', 2, 'PILPNT', '0x1.5de72f4162eedp+0'),
            ('c', 1, '', '0x1.540181c9dc6d4p+1'),
            ('a', 1, '', '0x1.5fffffc91dea0p+1'),
            ('e', 1, '', '0x1.93cc3d52f98aep+0'),
        ],
        'states': [
            {
                'a': (
                    '0x1.80ea63f2b5bf0p-1', '-0x1.3befdde5a5cafp+0', '0x1.921fb54442d18p+0',
                    '0x1.5ffffdc8198ebp+1', '0x0.0p+0', '0x0.0p+0',
                    '0x0.0p+0', '0x1.2be8570250eebp-20',
                ),
                'b': (
                    '0x1.80ea8aa6d61b0p-1', '-0x1.3bf020725bf86p+0', '0x1.5d8aee8e78559p+2',
                    '0x1.2a338f0d4442ep+1', '0x0.0p+0', '0x1.5c347e7e07e0ep-4',
                    '0x0.0p+0', '0x1.6d20a185421afp-19',
                ),
                'c': (
                    '0x1.80ea73a7e0a57p-1', '-0x1.3befc6d8658d3p+0', '0x1.0c152382d7365p+0',
                    '0x1.5fffffffffe55p+1', '0x0.0p+0', '0x0.0p+0',
                    '0x0.0p+0', '0x1.c980004cc179cp-41',
                ),
                'd': (
                    '0x1.80e9ec732918dp-1', '-0x1.3bf02576a106ep+0', '0x1.f30a76acf3e6cp+0',
                    '0x1.4d8fd045ab656p-6', '0x0.0p+0', '0x1.79ca138bbdceap-5',
                    '0x0.0p+0', '0x1.64f88cab0ba00p-8',
                ),
                'e': (
                    '0x1.80eaca3c010dbp-1', '-0x1.3befec1bb2c48p+0', '0x1.becde5da115a9p+0',
                    '0x1.5fffad74692f0p+1', '0x0.0p+0', '0x0.0p+0',
                    '0x0.0p+0', '0x1.5cbc474fa2130p-15',
                ),
            },
            {
                'a': (
                    '0x1.80ea63f2b5bf2p-1', '-0x1.3befaf011f892p+0', '0x1.921fb54442d18p+0',
                    '0x0.0p+0', '0x0.0p+0', '0x0.0p+0',
                    '0x0.0p+0', '0x0.0p+0',
                ),
                'b': (
                    '0x1.80eaf89e2ec76p-1', '-0x1.3bf03fb9ab1b0p+0', '0x1.d36d0de6bddcap-6',
                    '0x1.2a33969403a04p+1', '0x0.0p+0', '0x1.5c347e7e07e0ep-4',
                    '0x0.0p+0', '0x0.0p+0',
                ),
                'c': (
                    '0x1.80ea87f902e99p-1', '-0x1.3befae9c32c77p+0', '0x1.0c152382d7365p+0',
                    '0x0.0p+0', '0x0.0p+0', '0x0.0p+0',
                    '0x0.0p+0', '0x0.0p+0',
                ),
                'd': (
                    '0x1.80e9e64131c3fp-1', '-0x1.3bf02461cbc08p+0', '0x1.348cce644f9e6p+1',
                    '0x1.45565bfe4f3ddp-3', '0x0.0p+0', '0x1.79ca138bbdd00p-5',
                    '0x0.0p+0', '0x1.dcc36b81c1d80p-6',
                ),
                'e': (
                    '0x1.80eaba705aa66p-1', '-0x1.3befb011b66eap+0', '0x1.becde5da115a9p+0',
                    '0x0.0p+0', '0x0.0p+0', '0x0.0p+0',
                    '0x0.0p+0', '0x0.0p+0',
                ),
            },
            {
                'a': (
                    '0x1.80ea63f2b5bf2p-1', '-0x1.3befaf011f892p+0', '0x1.921fb54442d18p+0',
                    '0x0.0p+0', '0x0.0p+0', '0x0.0p+0',
                    '0x0.0p+0', '0x0.0p+0',
                ),
                'b': (
                    '0x1.80eb63a45232cp-1', '-0x1.3bf01c0368318p+0', '0x1.c1dd068cbfc92p-1',
                    '0x1.2a33969403a04p+1', '0x0.0p+0', '0x1.5c347e7e07e0ep-4',
                    '0x0.0p+0', '0x0.0p+0',
                ),
                'c': (
                    '0x1.80ea87f902e99p-1', '-0x1.3befae9c32c77p+0', '0x1.0c152382d7365p+0',
                    '0x0.0p+0', '0x0.0p+0', '0x0.0p+0',
                    '0x0.0p+0', '0x0.0p+0',
                ),
                'd': (
                    '0x1.80e9942990c18p-1', '-0x1.3bf00e21ae5e4p+0', '0x1.6f94617225496p+1',
                    '0x1.5fce2a3efdc95p+1', '0x0.0p+0', '0x1.79ca138bbdd00p-5',
                    '0x0.0p+0', '0x1.ec61b0529ba0fp-30',
                ),
                'e': (
                    '0x1.80eaba705aa66p-1', '-0x1.3befb011b66eap+0', '0x1.becde5da115a9p+0',
                    '0x0.0p+0', '0x0.0p+0', '0x0.0p+0',
                    '0x0.0p+0', '0x0.0p+0',
                ),
            },
        ],
    },
}
