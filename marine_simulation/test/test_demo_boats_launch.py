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
Unit tests for the fail-fast checks in launch/demo_boats_launch.py.

The launch file is loaded by path (it is not an importable package). The tests
read the boat names from the shipped roster instead of quoting them, so renaming
a boat there does not break anything here.
"""

import importlib.util
import os
import pathlib

from launch import LaunchContext, LaunchDescription, LaunchService
from launch.actions import DeclareLaunchArgument, ExecuteProcess, GroupAction, OpaqueFunction
from launch.utilities import perform_substitutions
from launch_ros.actions import SetParameter, SetParametersFromFile, SetRemap
import numpy as np
from osgeo import gdal
from osgeo import osr
import pytest
import yaml

PACKAGE = pathlib.Path(__file__).resolve().parents[1]
LAUNCH = PACKAGE / 'launch' / 'demo_boats_launch.py'
_spec = importlib.util.spec_from_file_location('demo_boats_launch', LAUNCH)
demo = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(demo)

ROSTER = PACKAGE / 'config' / 'demo_roster.yaml'
JOYSTICKS = PACKAGE / 'config' / 'demo_joysticks.yaml'
PLUG_ORDER_JOYSTICKS = PACKAGE / 'config' / 'demo_joysticks_plug_order.yaml'
PARAMS = PACKAGE / 'config' / 'demo_params.yaml'
TARGET = PACKAGE / 'config' / 'demo_target_polygon_camp.json'


def _boat(**overrides):
    entry = {'name': 'alpha', 'pad': 'red', 'color': {'red': 1.0, 'green': 0.0, 'blue': 0.0},
             'start': {'lat': 43.0, 'lon': -70.7, 'heading': 60.0}}
    entry.update(overrides)
    return entry


def _write_roster(tmp_path, *entries):
    path = tmp_path / 'roster.yaml'
    path.write_text(yaml.safe_dump({'boats': list(entries)}))
    return str(path)


@pytest.fixture
def roster():
    return demo.load_roster(str(ROSTER))


def _config(roster, devices=None):
    return {'devices': devices or ['/dev/input/by-path/pad%d-joystick' % b.index
                                   for b in roster]}


def _js(path):
    """Resolve ``padN-joystick`` links to ``/dev/input/jsN`` like udev would."""
    return '/dev/input/js%s' % path.rsplit('/pad', 1)[1].split('-')[0]


def _assign(roster, boats, config, exists=lambda p: True, resolve=_js, warn=None):
    return demo.assign_joysticks(roster, boats, config, exists=exists, resolve=resolve,
                                 warn=warn or (lambda message: None))


# --- roster ------------------------------------------------------------------------

def test_shipped_roster_loads_with_valid_unique_names(roster):
    names = [b.name for b in roster]
    assert len(names) == len(set(names)) >= 1
    assert [b.index for b in roster] == list(range(len(roster)))


def test_roster_boats_start_at_distinct_places(roster):
    assert len({(b.lat, b.lon) for b in roster}) == len(roster)


@pytest.mark.parametrize('bad', [
    _boat(name='Bad-Name'),
    _boat(name='asv_sim'),
    _boat(name='1alpha'),
    _boat(color={'red': 1.5, 'green': 0.0, 'blue': 0.0}),
    _boat(color={'red': 1.0, 'green': 0.0}),
    _boat(start={'lat': 95.0, 'lon': -70.7, 'heading': 60.0}),
    _boat(start={'lat': 43.0, 'lon': -70.7}),
    _boat(name='alpha\n'),
    _boat(start={'lat': float('nan'), 'lon': -70.7, 'heading': 60.0}),
    _boat(start={'lat': 43.0, 'lon': float('nan'), 'heading': 60.0}),
    _boat(start={'lat': 43.0, 'lon': -70.7, 'heading': float('nan')}),
    _boat(start={'lat': float('inf'), 'lon': -70.7, 'heading': 60.0}),
    _boat(color={'red': float('nan'), 'green': 0.0, 'blue': 0.0}),
], ids=['name-case', 'reserved-name', 'name-digit', 'colour-range', 'colour-missing',
        'lat-range', 'start-missing', 'name-newline', 'lat-nan', 'lon-nan', 'heading-nan',
        'lat-inf', 'colour-nan'])
def test_roster_rejects_a_malformed_boat(tmp_path, bad):
    with pytest.raises(ValueError):
        demo.load_roster(_write_roster(tmp_path, bad))


def test_roster_nan_in_the_yaml_text_is_rejected(tmp_path):
    # The roster file spells it `.nan`; yaml.safe_dump above writes the same.
    path = tmp_path / 'roster.yaml'
    path.write_text(
        'boats:\n  - name: alpha\n    color: {red: 1.0, green: 0.0, blue: 0.0}\n'
        '    start: {lat: .nan, lon: -70.7, heading: 60.0}\n')
    with pytest.raises(ValueError, match='finite'):
        demo.load_roster(str(path))


def test_roster_rejects_duplicate_names(tmp_path):
    with pytest.raises(ValueError, match='duplicate'):
        demo.load_roster(_write_roster(tmp_path, _boat(), _boat()))


# --- selecting boats ---------------------------------------------------------------

def test_empty_selection_is_every_boat_and_a_subset_keeps_roster_positions(roster):
    assert demo.select_boats(roster, '') == roster
    last = roster[-1]
    chosen = demo.select_boats(roster, ' %s ' % last.name)
    assert chosen == [last] and chosen[0].index == len(roster) - 1


def test_unknown_or_repeated_boat_is_refused(roster):
    with pytest.raises(ValueError, match='unknown'):
        demo.select_boats(roster, roster[0].name + ',nosuchboat')
    with pytest.raises(ValueError, match='more than once'):
        demo.select_boats(roster, '%s,%s' % (roster[0].name, roster[0].name))


# --- joysticks ---------------------------------------------------------------------

def test_joysticks_pair_with_the_roster_by_position(roster):
    config = _config(roster)
    assignment = _assign(roster, roster, config)
    assert [assignment[b.name] for b in roster] == config['devices']


def test_a_subset_keeps_its_boats_own_pad(roster):
    config = _config(roster)
    last = roster[-1]
    assignment = _assign(roster, [last], config)
    assert assignment == {last.name: config['devices'][-1]}


def test_wrong_number_of_devices_is_refused(roster):
    devices = _config(roster)['devices'][:-1]
    with pytest.raises(ValueError, match='pair by position'):
        _assign(roster, roster, {'devices': devices})


def test_the_same_device_twice_is_refused(roster):
    devices = _config(roster)['devices']
    devices[-1] = devices[0]
    with pytest.raises(ValueError, match='more than once'):
        _assign(roster, roster, {'devices': devices})


def test_missing_device_names_the_boat_pad_and_path(roster):
    config = _config(roster)
    missing = config['devices'][1]
    with pytest.raises(ValueError) as error:
        _assign(roster, roster, config, exists=lambda p: p != missing)
    message = str(error.value)
    assert roster[1].name in message and missing in message
    assert roster[0].name not in message


def test_an_event_joystick_link_is_refused(roster):
    config = _config(roster)

    def resolve(path):
        return '/dev/input/event5' if path == config['devices'][1] else _js(path)

    with pytest.raises(ValueError, match='-event-joystick') as error:
        _assign(roster, roster, config, resolve=resolve)
    assert roster[1].name in str(error.value) and 'event5' in str(error.value)
    assert roster[0].name not in str(error.value)


def test_two_links_to_one_device_are_refused(roster):
    config = _config(roster)
    with pytest.raises(ValueError, match='same device'):
        _assign(roster, roster, config, resolve=lambda p: '/dev/input/js0')


def test_two_links_to_one_device_only_matter_for_the_boats_launched(roster):
    config = _config(roster)

    def resolve(path):
        return '/dev/input/js9' if path == config['devices'][-1] else _js(path)

    # The last pad shares js9 with nobody; a subset without it is fine either way.
    assert _assign(roster, roster[:1], config, resolve=resolve)


def test_shipped_joystick_config_pairs_with_the_shipped_roster(roster):
    config = demo.load_joystick_config(str(JOYSTICKS))
    assert len(config['devices']) == len(roster)
    assert all(d.endswith('-joystick') and not d.endswith('-event-joystick')
               for d in config['devices'])
    assert 0.0 <= config['deadzone'] < 0.5


# --- plug-order mode: when_missing: wait ------------------------------------------

def _wait(roster, devices=None):
    config = _config(roster, devices)
    config['when_missing'] = 'wait'
    return config


def test_a_missing_pad_is_kept_and_announced_when_the_file_says_wait(roster):
    config = _wait(roster)
    missing = config['devices'][1]
    notes = []
    assignment = _assign(roster, roster, config, exists=lambda p: p != missing, warn=notes.append)
    assert [assignment[b.name] for b in roster] == config['devices']
    assert len(notes) == 1
    assert roster[1].name in notes[0] and missing in notes[0] and 'not plugged in' in notes[0]
    assert roster[0].name not in notes[0]


def test_no_pad_at_all_still_starts_every_boat_in_wait_mode(roster):
    notes = []
    assignment = _assign(roster, roster, _wait(roster), exists=lambda p: False, warn=notes.append)
    assert set(assignment) == {b.name for b in roster}
    assert len(notes) == len(roster)


def test_wait_mode_says_nothing_when_every_pad_is_there(roster):
    notes = []
    _assign(roster, roster, _wait(roster), warn=notes.append)
    assert notes == []


def test_refuse_is_the_default_and_wait_must_be_spelled_out(roster):
    config = _config(roster)
    missing = config['devices'][1]
    with pytest.raises(ValueError, match='not found'):
        _assign(roster, roster, config, exists=lambda p: p != missing)
    config['when_missing'] = 'refuse'
    with pytest.raises(ValueError, match='not found'):
        _assign(roster, roster, config, exists=lambda p: p != missing)


@pytest.mark.parametrize('policy', ['Wait', 'skip', True, None, 1])
def test_an_unknown_when_missing_value_is_refused_by_name(roster, policy):
    config = _config(roster)
    config['when_missing'] = policy
    with pytest.raises(ValueError, match='when_missing'):
        _assign(roster, roster, config)


def test_wait_mode_still_checks_the_pads_that_are_there(roster):
    config = _wait(roster)
    missing = config['devices'][0]

    def resolve(path):
        return '/dev/input/event5' if path == config['devices'][1] else _js(path)

    with pytest.raises(ValueError, match='-event-joystick') as error:
        _assign(roster, roster, config, exists=lambda p: p != missing, resolve=resolve)
    assert roster[1].name in str(error.value) and roster[0].name not in str(error.value)

    with pytest.raises(ValueError, match='same device'):
        _assign(roster, roster, config, exists=lambda p: p != missing,
                resolve=lambda p: '/dev/input/js0')


def test_wait_mode_refuses_a_missing_event_link_by_its_name(roster):
    config = _wait(roster)
    config['devices'][2] = '/dev/input/by-path/pci-usb-0:3:1.0-event-joystick'
    with pytest.raises(ValueError, match='not plugged in') as error:
        _assign(roster, roster, config, exists=lambda p: False)
    assert roster[2].name in str(error.value)


def test_wait_mode_keeps_the_shape_checks(roster):
    with pytest.raises(ValueError, match='pair by position'):
        _assign(roster, roster, _wait(roster, _config(roster)['devices'][:-1]),
                exists=lambda p: False)
    devices = _config(roster)['devices']
    devices[-1] = devices[0]
    with pytest.raises(ValueError, match='more than once'):
        _assign(roster, roster, _wait(roster, devices), exists=lambda p: False)


def test_the_default_warning_goes_to_stderr_with_the_launch_prefix(roster, capsys):
    config = _wait(roster)
    demo.assign_joysticks(roster, roster[:1], config, exists=lambda p: False, resolve=_js)
    err = capsys.readouterr().err
    assert err.startswith('[demo_boats_launch] ') and roster[0].name in err


def test_the_shipped_plug_order_file_waits_on_js_numbers_in_roster_order(roster):
    config = demo.load_joystick_config(str(PLUG_ORDER_JOYSTICKS))
    assert config['when_missing'] == 'wait'
    assert config['devices'] == ['/dev/input/js%d' % b.index for b in roster]
    # The kernel nodes are their own real path, so the js<N> check passes on them as is.
    notes = []
    assignment = demo.assign_joysticks(roster, roster, config, exists=lambda p: p.endswith('0'),
                                       resolve=lambda p: p, warn=notes.append)
    assert assignment[roster[0].name] == '/dev/input/js0'
    assert len(notes) == len(roster) - 1
    demo.check_joystick_settings(config['deadzone'], config['autorepeat_rate'])
    assert config['deadzone'] == demo.load_joystick_config(str(JOYSTICKS))['deadzone']


# --- nav stack ---------------------------------------------------------------------

def test_enable_nav_is_no_longer_refused_and_defaults_to_off():
    description = demo.generate_launch_description()
    declared = {e.name: e for e in description.entities if hasattr(e, 'default_value')}
    assert 'enable_nav' in declared
    assert not hasattr(demo, 'refuse_enable_nav')
    assert ''.join(t.text for t in declared['enable_nav'].default_value) == 'false'


@pytest.mark.parametrize('value', ['ture', '', 'maybe', '2'])
def test_enable_nav_garbage_is_an_error_not_off(tmp_path, no_host_checks, value):
    with pytest.raises(ValueError, match='enable_nav'):
        demo.launch_setup(_setup_context(tmp_path, enable_nav=value))


@pytest.fixture
def nav_state(tmp_path, monkeypatch):
    """Keep the generated nav2 parameter file out of the real state directory."""
    monkeypatch.setattr(demo.demo_support, 'state_dir', lambda home=None: str(tmp_path / 'state'))
    return tmp_path / 'state' / 'nav'


@pytest.fixture
def included(monkeypatch):
    """Record every ``_include`` of the launch: (package, file, launch arguments)."""
    calls = []

    def record(package, *path, launch_arguments=None):
        calls.append((package, path[-1], dict(launch_arguments or {})))
        return OpaqueFunction(function=lambda context: None)

    monkeypatch.setattr(demo, '_include', record)
    return calls


def test_without_nav_no_boat_gets_mission_manager_or_nav2(tmp_path, no_host_checks, included):
    demo.launch_setup(_setup_context(tmp_path))
    files = [f for _, f, _ in included]
    assert 'mission_manager_launch.py' not in files
    assert 'nav2_bringup_launch.py' not in files


def test_with_nav_every_boat_gets_mission_manager_and_nav2_in_its_own_namespace(
        tmp_path, no_host_checks, nav_state, roster, included):
    actions = demo.launch_setup(_setup_context(tmp_path, enable_nav='true',
                                               nav_composition='false'))
    managers = [(p, a) for p, f, a in included if f == 'mission_manager_launch.py']
    navs = [(p, a) for p, f, a in included if f == 'nav2_bringup_launch.py']
    assert [a['map_frame'] for _, a in managers] == ['%s/map' % b.name for b in roster]
    assert {p for p, _ in managers} == {'mission_manager'}
    assert {p for p, _ in navs} == {'ben_project11'}
    assert [a['namespace'] for _, a in navs] == [b.name for b in roster]
    for _, arguments in navs:
        assert arguments['use_namespace'] == 'true'
        assert arguments['use_composition'] == 'False'
        assert arguments['use_respawn'] == 'False'
        assert arguments['params_file'].startswith(str(nav_state))
    # one top-level group per boat for nav2, after the boats' own groups
    assert sum(isinstance(a, GroupAction) for a in actions) == 2 * len(roster)


def test_each_boat_gets_its_own_zeromq_port_offset_and_it_ends_with_the_group(
        monkeypatch, roster):
    monkeypatch.setenv('LD_PRELOAD', '/lib/other.so')
    inside = []

    def record(package, *path, launch_arguments=None):
        def run(context):
            inside.append((context.environment.get('LD_PRELOAD'),
                           context.environment.get('DEMO_ZMQ_PORT_OFFSET')))
        return OpaqueFunction(function=run)

    monkeypatch.setattr(demo, '_include', record)
    after = []
    shim = '/x/libdemo_zmq_ports.so'
    groups = [demo.nav_actions(b, '/p.yaml', i, shim) for i, b in enumerate(roster[:3])]
    _run([*groups, OpaqueFunction(function=lambda c: after.append(
        (c.environment.get('LD_PRELOAD'), c.environment.get('DEMO_ZMQ_PORT_OFFSET'))))])
    assert [offset for _, offset in inside] == ['0', '10', '20']
    assert all(p == shim + ' /lib/other.so' for p, _ in inside)
    assert after == [('/lib/other.so', None)]          # nothing leaks past the groups


def test_without_the_shim_the_environment_is_untouched(included):
    group = demo.nav_actions(demo.Boat('a', '', (0, 0, 0), 43.0, -70.0, 0.0, 0), '/p.yaml')
    from launch.actions import SetEnvironmentVariable
    assert not any(isinstance(e, SetEnvironmentVariable) for e in group.get_sub_entities())


def test_a_missing_shim_is_refused_with_the_reason(
        tmp_path, no_host_checks, nav_state, monkeypatch, included):
    monkeypatch.setattr(demo, 'get_package_prefix', lambda package: '/nonexistent/' + package)
    with pytest.raises(RuntimeError, match='only one boat can run a navigation goal'):
        demo.launch_setup(_setup_context(tmp_path, enable_nav='true'))


def test_nav2_sits_outside_the_boats_namespace_with_a_longer_bond_timeout(included):
    from launch_ros.actions import PushROSNamespace
    group = demo.nav_actions(demo.Boat('a', '', (0, 0, 0), 43.0, -70.0, 0.0, 0), '/p.yaml')
    entities = group.get_sub_entities()
    assert not any(isinstance(e, PushROSNamespace) for e in entities)
    (setting,) = [e for e in entities if isinstance(e, demo.ScopedSetParameter)]
    context = LaunchContext()
    setting.execute(context)
    assert dict(context.launch_configurations['global_params']) == {
        'bond_timeout': demo.demo_nav.BOND_TIMEOUT_S}
    (package, name, arguments), = included
    assert (package, name) == ('ben_project11', 'nav2_bringup_launch.py')
    assert arguments['namespace'] == 'a' and arguments['params_file'] == '/p.yaml'


def test_the_nav2_parameter_file_is_written_with_the_demo_delta(
        tmp_path, no_host_checks, nav_state, included):
    # without AIS one file serves every boat (with it, one per boat: the AIS tests below)
    demo.launch_setup(_setup_context(tmp_path, enable_nav='true', enable_ais='false'))
    written = sorted(nav_state.glob('nav2_params-*.yaml'))
    assert len(written) == 1
    params = yaml.safe_load(written[0].read_text())
    for costmap in ('local_costmap', 'global_costmap'):
        node = params[costmap][costmap]['ros__parameters']
        assert 'chart_layer' not in node['plugins'] and 'chart_layer' not in node
    # the placeholders stay: nav2_bringup_launch.py fills them in per boat
    assert params['bt_task_navigator']['ros__parameters']['global_frame'] == '<tf_prefix>/map'


def test_a_missing_nav_package_is_a_plain_message(
        tmp_path, no_host_checks, nav_state, included, monkeypatch):
    import ament_index_python.packages as packages
    real = packages.get_package_prefix

    def find(package):
        if package == 'mission_manager':
            raise packages.PackageNotFoundError(package)
        return real(package)

    monkeypatch.setattr(packages, 'get_package_prefix', find)
    with pytest.raises(RuntimeError, match='mission_manager package is not installed'):
        demo.launch_setup(_setup_context(tmp_path, enable_nav='true'))


# --- strict argument parsing -------------------------------------------------------

@pytest.mark.parametrize('text, expected', [
    ('true', True), ('True', True), (' 1 ', True), ('yes', True), ('on', True),
    ('false', False), ('FALSE', False), ('0', False), ('no', False), ('off', False)])
def test_parse_bool_accepts_the_documented_words(text, expected):
    assert demo.parse_bool(text, 'x') is expected


@pytest.mark.parametrize('text', ['ture', '', 'y', 'tru', '2', 'none'])
def test_parse_bool_refuses_anything_else(text):
    with pytest.raises(ValueError, match='enable_joysticks'):
        demo.parse_bool(text, 'enable_joysticks')


@pytest.mark.parametrize('text', ['nan', 'inf', '-inf', 'abc', '', '0', '-1'])
def test_parse_float_positive_refuses_bad_values(text):
    with pytest.raises(ValueError):
        demo.parse_float(text, 'cell_size', positive=True)


def test_parse_float_accepts_a_plain_number_and_checks_the_range():
    assert demo.parse_float('0.2', 'ping_interval', positive=True) == 0.2
    assert demo.parse_float('0', 'current_speed', low=0.0) == 0.0
    with pytest.raises(ValueError):
        demo.parse_float('-0.5', 'current_speed', low=0.0)


@pytest.mark.parametrize('text', ['0', '-10', '180', '181', 'nan', 'inf', 'wide'])
def test_swath_angle_must_be_between_0_and_180_exclusive(text):
    with pytest.raises(ValueError, match='swath_angle'):
        demo.parse_swath_angle(text)


def test_swath_angle_accepts_the_demo_default_and_a_narrow_one():
    assert demo.parse_swath_angle('150') == 150.0
    assert demo.parse_swath_angle('120') == 120.0
    assert demo.parse_swath_angle('179.9') == 179.9


def test_tide_speed_factor_zero_is_a_frozen_tide_and_negative_is_refused():
    assert demo.parse_tide_speed_factor('0') == 0.0
    assert demo.parse_tide_speed_factor('10') == 10.0
    for bad in ('-1', 'nan', 'inf', 'fast'):
        with pytest.raises(ValueError, match='tide_speed_factor'):
            demo.parse_tide_speed_factor(bad)


@pytest.mark.parametrize('text', ['0', '-3', '1.5', 'many', ''])
def test_parse_positive_int_refuses_bad_values(text):
    with pytest.raises(ValueError, match='beam_count'):
        demo.parse_positive_int(text, 'beam_count')


def test_parse_positive_int_accepts_a_count():
    assert demo.parse_positive_int('120', 'beam_count') == 120


# --- joystick settings, packages, datum grids ---------------------------------------

@pytest.mark.parametrize('deadzone, rate', [(0.0, 10.0), (0.1, 2.5), (0.99, 50.0)])
def test_joystick_settings_in_range_are_accepted(deadzone, rate):
    demo.check_joystick_settings(deadzone, rate)


@pytest.mark.parametrize('deadzone, rate', [
    (-0.1, 10.0), (1.0, 10.0), (1.5, 10.0), (0.1, 2.0), (0.1, 0.0), (0.1, -5.0)])
def test_joystick_settings_out_of_range_are_refused(deadzone, rate):
    with pytest.raises(ValueError):
        demo.check_joystick_settings(deadzone, rate)


def test_shipped_joystick_settings_pass_the_checks():
    config = demo.load_joystick_config(str(JOYSTICKS))
    demo.check_joystick_settings(config['deadzone'], config['autorepeat_rate'])


def test_a_missing_joy_linux_is_a_plain_message():
    def find(package):
        raise LookupError(package)

    with pytest.raises(RuntimeError, match='joy_linux package is not installed'):
        demo.require_package('joy_linux', 'install it', find=find)
    demo.require_package('joy_linux', 'install it', find=lambda package: '/opt')


def test_datum_grids_present_pass(tmp_path):
    (tmp_path / 'geoid').mkdir()
    (tmp_path / 'geoid' / 'us_noaa_g2018u0.tif').write_text('')
    (tmp_path / 'vdatum').mkdir()
    (tmp_path / 'vdatum' / 'AREA_mllw.gtx').write_text('')
    demo.check_datum_grids(str(tmp_path))


def test_datum_grids_missing_are_named(tmp_path):
    with pytest.raises(RuntimeError) as error:
        demo.check_datum_grids(str(tmp_path))
    assert 'us_noaa_g2018u0.tif' in str(error.value) and '_mllw.gtx' in str(error.value)


def test_datum_grids_with_only_the_geoid_are_refused(tmp_path):
    (tmp_path / 'geoid').mkdir()
    (tmp_path / 'geoid' / 'us_noaa_g2018u0.tif').write_text('')
    (tmp_path / 'vdatum').mkdir()
    (tmp_path / 'vdatum' / 'AREA_mhhw.gtx').write_text('')
    with pytest.raises(RuntimeError, match='_mllw.gtx'):
        demo.check_datum_grids(str(tmp_path))


# --- scoped actions keep group values inside their group ---------------------------

def _probe(seen, key):
    def run(context):
        seen.append((key, list(context.launch_configurations.get('global_params', [])),
                     list(context.launch_configurations.get('ros_remaps', []))))
    return OpaqueFunction(function=run)


def _run(actions):
    service = LaunchService()
    service.include_launch_description(LaunchDescription(actions))
    assert service.run() == 0


def test_scoped_actions_do_not_leak_into_the_next_group():
    seen = []
    # The outer, unscoped actions create the lists the stock classes then extend
    # in place; that is the situation the real launches are in.
    _run([
        SetParameter(name='outer', value=1),
        SetRemap(src='outer_in', dst='outer_out'),
        GroupAction([
            demo.ScopedSetParameter(name='boat', value='first'),
            demo.ScopedSetRemap(src='a', dst='first/a'),
            _probe(seen, 'first'),
        ]),
        GroupAction([_probe(seen, 'second')]),
        _probe(seen, 'outside'),
    ])
    by_key = {key: (params, remaps) for key, params, remaps in seen}
    first_params, first_remaps = by_key['first']
    assert ('boat', 'first') in [(k, v) for k, v in first_params]
    assert ('a', 'first/a') in first_remaps
    for key in ('second', 'outside'):
        params, remaps = by_key[key]
        assert [k for k, _ in params] == ['outer'], key
        assert remaps == [('outer_in', 'outer_out')], key


def test_the_stock_actions_do_leak_which_is_why_the_scoped_ones_exist():
    seen = []
    _run([
        SetParameter(name='outer', value=1),
        SetRemap(src='outer_in', dst='outer_out'),
        GroupAction([
            SetParameter(name='boat', value='first'),
            SetRemap(src='a', dst='first/a'),
        ]),
        _probe(seen, 'after'),
    ])
    _, params, remaps = seen[0]
    # This is a canary, not a regression test. If it fails, launch_ros has started
    # scoping SetParameter / SetRemap inside a GroupAction itself: that is good news.
    # Delete ScopedSetParameter, ScopedSetRemap and test_scoped_actions_do_not_leak_
    # into_the_next_group, use the stock actions in demo_boats_launch.py, and drop the
    # matching pitfall bullet in .agents/README.md.
    fixed = ('launch_ros now scopes SetParameter/SetRemap inside a GroupAction: delete '
             'the Scoped* subclasses and this test (see the comment above)')
    assert 'boat' in [k for k, _ in params], fixed
    assert ('a', 'first/a') in remaps, fixed


# --- names and frames come from the roster -----------------------------------------

def test_asv_sim_parameters_are_derived_from_the_roster(roster):
    params = demo.asv_sim_parameters(roster, 10.0, 0.0)
    assert params['platforms'] == [b.name for b in roster]
    assert params['environment.current.speed'] == 0.0
    for b in roster:
        assert params['platforms.%s.mru_frame' % b.name] == '%s/motion_sensor' % b.name
        assert params['platforms.%s.start_lat' % b.name] == b.lat
        assert params['platforms.%s.model' % b.name] == 'demo'


def test_asv_sim_grounds_the_boats_on_the_sonar_grid_when_there_is_one(roster):
    params = demo.asv_sim_parameters(roster, 10.0, 0.0, '/data/truth.tif')
    assert params['collision.grid_file'] == '/data/truth.tif'
    # no grid: the key is left out (asv_sim then keeps terrain collision off)
    assert 'collision.grid_file' not in demo.asv_sim_parameters(roster, 10.0, 0.0)


def test_asv_sim_gets_the_charted_objects_when_a_cell_directory_is_given(roster):
    params = demo.asv_sim_parameters(roster, 10.0, 0.0, '', '/share/asv_sim/enc')
    assert params['collision.enc_dir'] == '/share/asv_sim/enc'
    assert params['collision.enc_footprints'] == list(demo.demo_costmap.ENC_FOOTPRINTS)
    assert 'collision.enc_dir' not in demo.asv_sim_parameters(roster, 10.0, 0.0)


def test_the_demo_leaves_every_buoy_class_out_and_keeps_the_fixed_objects():
    from asv_sim import charts
    table = charts.parse_footprints(demo.demo_costmap.ENC_FOOTPRINTS)
    buoys = [k for k in charts.DEFAULT_FOOTPRINTS if k.startswith('BOY')]
    assert buoys and all(table[k] == 0.0 for k in buoys)
    assert all(table[k] == charts.DEFAULT_FOOTPRINTS[k]
               for k in charts.DEFAULT_FOOTPRINTS if k not in buoys)


def test_the_launch_hands_asv_sim_the_grid_the_sonars_use():
    text = LAUNCH.read_text()
    call = ('asv_sim_parameters(\n                    boats, tide_speed_factor, current_speed, '
            'mbes_grid_file, enc_dir)')
    assert call in text


def _model_file(tmp_path, length=35.0, beam=15.0, drop=()):
    params = {'models.demo.length': length, 'models.demo.beam': beam,
              'models.demo.max_speed': 100.0}
    for key in drop:
        del params[key]
    tmp_path.mkdir(parents=True, exist_ok=True)
    path = tmp_path / 'demo.yaml'
    path.write_text(yaml.safe_dump({'asv_sim': {'ros__parameters': params}}))
    return str(path)


def test_the_hull_is_read_from_the_asv_sim_demo_model(tmp_path):
    assert demo.read_hull(_model_file(tmp_path)) == (35.0, 15.0)


@pytest.mark.parametrize('drop', [('models.demo.length',), ('models.demo.beam',)])
def test_a_demo_model_without_a_hull_is_refused(tmp_path, drop):
    with pytest.raises(ValueError, match='models.demo.length'):
        demo.read_hull(_model_file(tmp_path, drop=drop))


@pytest.mark.parametrize('length, beam', [(0.0, 15.0), (35.0, -1.0), ('35', 15.0)])
def test_a_hull_that_is_not_a_positive_size_is_refused(tmp_path, length, beam):
    with pytest.raises(ValueError):
        demo.read_hull(_model_file(tmp_path, length=length, beam=beam))


def test_a_missing_demo_model_file_is_refused(tmp_path):
    with pytest.raises(RuntimeError, match='demo model file'):
        demo.read_hull(str(tmp_path / 'absent.yaml'))


def test_the_shipped_demo_model_holds_a_hull():
    length, beam = demo.read_hull(demo.demo_model_file())
    assert length > 0.0 and beam > 0.0


def test_camp_draws_each_boat_at_the_hull_asv_sim_collides(tmp_path, no_host_checks,
                                                           included, monkeypatch):
    monkeypatch.setattr(demo, 'demo_model_file', lambda: _model_file(tmp_path, 35.0, 15.0))
    actions = demo.launch_setup(_setup_context(tmp_path))
    senders = [(p, n, a) for p, n, a in included if n == 'platform_sender_launch.py']
    assert len(senders) == 4

    def groups(entities):
        for e in entities:
            if isinstance(e, GroupAction):
                yield e
                yield from groups(e.get_sub_entities())

    sizes = []
    for group in groups(actions):
        context = LaunchContext()
        for e in group.get_sub_entities():
            if isinstance(e, demo.ScopedSetParameter):
                e.execute(context)
        settings = dict(context.launch_configurations.get('global_params', []))
        if 'length' in settings:
            sizes.append((settings['length'], settings['width'],
                          settings['reference_x'], settings['reference_y']))
    assert sizes == [(35.0, 15.0, 0.0, 0.0)] * 4


def _boat_group_settings(actions):
    """Every nested group's ScopedSetParameter values, evaluated, one dict per group."""
    def groups(entities):
        for e in entities:
            if isinstance(e, GroupAction):
                yield e
                yield from groups(e.get_sub_entities())

    out = []
    for group in groups(actions):
        context = LaunchContext()
        for e in group.get_sub_entities():
            if isinstance(e, demo.ScopedSetParameter):
                e.execute(context)
        out.append(dict(context.launch_configurations.get('global_params', [])))
    return out


def test_the_sonar_is_laid_from_the_true_pose_with_a_latency(
        tmp_path, no_host_checks, included, roster):
    actions = demo.launch_setup(_setup_context(tmp_path, attitude_latency='0.25'))
    sonars = [s for s in _boat_group_settings(actions) if 'truth_pose_topic' in s]
    assert sorted(s['truth_pose_topic'] for s in sonars) == sorted(
        '/%s/sim/truth_pose' % b.name for b in roster)
    assert [s['attitude_latency'] for s in sonars] == [0.25] * 4


def test_the_sonar_culls_its_outer_beams_and_the_projector_the_same_range(
        tmp_path, no_host_checks, included, roster):
    actions = demo.launch_setup(_setup_context(tmp_path, sonar_max_range='90',
                                               sonar_max_incidence='80'))
    settings = _boat_group_settings(actions)
    sonars = [s for s in settings if 'truth_pose_topic' in s]
    assert [(s['max_range'], s['max_incidence_deg']) for s in sonars] == [(90.0, 80.0)] * 4
    projectors = [s for s in settings if 'maximum_range' in s]
    assert [s['maximum_range'] for s in projectors] == [90.0] * 4
    assert all('minimum_range' not in s for s in projectors)


def test_sonar_cull_defaults_and_refusals():
    declared = {a.name: a for a in demo.generate_launch_description().entities
                if isinstance(a, DeclareLaunchArgument)}
    assert declared['sonar_max_range'].default_value[0].text == '120.0'
    assert declared['sonar_max_incidence'].default_value[0].text == '85.0'
    for text in ('0', '-1', 'nan', 'far'):
        with pytest.raises(ValueError, match='sonar_max_range'):
            demo.parse_float(text, 'sonar_max_range', positive=True)
    for text in ('0', '91', 'inf'):
        with pytest.raises(ValueError, match='sonar_max_incidence'):
            demo.parse_float(text, 'sonar_max_incidence', positive=True, high=90.0)
    assert demo.parse_float('90', 'sonar_max_incidence', positive=True, high=90.0) == 90.0


def test_attitude_latency_defaults_to_a_tenth_of_a_second_and_refuses_negative():
    declared = {a.name: a for a in demo.generate_launch_description().entities
                if isinstance(a, DeclareLaunchArgument)}
    assert declared['attitude_latency'].default_value[0].text == '0.1'
    with pytest.raises(ValueError, match='attitude_latency'):
        demo.parse_float('-0.1', 'attitude_latency', low=0.0)


def test_asv_sim_remappings_are_five_per_boat_and_stay_in_the_boats_namespace(roster):
    remaps = demo.asv_sim_remappings(roster)
    assert len(remaps) == 5 * len(roster)
    for src, dst in remaps:
        assert src.split('/')[0] == dst.split('/')[0]


def test_no_boat_name_is_hard_coded_in_the_launch_or_params(roster):
    text = LAUNCH.read_text() + PARAMS.read_text()
    for b in roster:
        assert b.name not in text


def test_cube_never_reloads_from_disk():
    params = yaml.safe_load(PARAMS.read_text())['/**/cube_bathymetry']['ros__parameters']
    assert params['draft_dir'] == '' and params['prior_store_dir'] == ''
    assert 'bizzyboat' not in LAUNCH.read_text()


def test_the_cube_takes_every_boats_soundings_without_dropping_them():
    # a 5-deep queue on the thread that also serialised the 5 MB grid lost pings (2026-10-22)
    params = yaml.safe_load(PARAMS.read_text())['/**/cube_bathymetry']['ros__parameters']
    assert params['soundings_queue_depth'] >= 4 * 10 * 5      # 4 boats x 10 Hz x 5 s
    assert params['publish_thread'] is True
    assert params['ingest_report_interval'] > 0.0


def test_every_boat_feeds_the_one_cube_and_runs_no_cube_of_its_own(
        tmp_path, no_host_checks, included, roster):
    actions = demo.launch_setup(_setup_context(tmp_path))
    files = [f for _, f, _ in included]
    assert files.count('detections_to_pointcloud_launch.py') == len(roster)
    assert 'cube_bathymetry_launch.py' not in files

    def remaps(entities):
        for e in entities:
            if isinstance(e, GroupAction):
                yield from remaps(e.get_sub_entities())
            elif isinstance(e, demo.ScopedSetRemap):
                context = LaunchContext()
                e.execute(context)
                yield from context.launch_configurations.get('ros_remaps', [])

    soundings = [dst for src, dst in remaps(actions) if src == 'soundings']
    # mbes_sim's own 'soundings' goes to original_soundings per boat; the point cloud
    # of every boat goes to the one CUBE's topic
    assert soundings.count(demo.demo_cube.SOUNDINGS_TOPIC) == len(roster)
    assert all(d == demo.demo_cube.SOUNDINGS_TOPIC or d.endswith('/original_soundings')
               for d in soundings)


def test_the_demo_defaults_pin_the_tide_and_the_beam_count():
    declared = {a.name: a for a in demo.generate_launch_description().entities
                if isinstance(a, DeclareLaunchArgument)}
    # 248: one M2 cycle (745.24 min at 28.984 degrees per hour) every 3.0 minutes
    assert declared['tide_speed_factor'].default_value[0].text == '248'
    assert 745.24 / 248 == pytest.approx(3.0, abs=0.01)
    # 60 beams over a 150 degree swath: 1.6 m across-track in 13 m of water, under the 2 m cell
    assert declared['beam_count'].default_value[0].text == '60'
    assert 'cell_size' not in declared          # the cube launch's, not this one's


# -- the lifecycle guard (issue 96) ----------------------------------------------------------


def _setup_context(tmp_path, **overrides):
    grid = tmp_path / 'grid.tiff'
    grid.write_bytes(b'x')
    values = {
        'boats': '', 'roster_file': str(ROSTER), 'joystick_config': str(JOYSTICKS),
        'enable_joysticks': 'false', 'enable_nav': 'false', 'nav_composition': 'true',
        'tide_speed_factor': '10',
        'current_speed': '0.0', 'mbes_grid_file': str(grid),
        'ping_interval': '0.2', 'beam_count': '120', 'swath_angle': '150',
        'sonar_max_range': '120.0', 'sonar_max_incidence': '85.0',
        'attitude_latency': '0.1',
        'lifecycle_guard': 'true',
        'enable_watchdog': 'true', 'idle_timeout': '', 'missing_pad_grace': '',
        'enable_ais': 'true',
        'enable_auto_reset': 'true', 'auto_reset_coverage_threshold': '',
        'auto_reset_hold_s': '', 'auto_reset_min_interval_s': '',
        'line_spacing': '',
        'enable_depth_contour': 'true',
        'charted_objects': 'false',
        'target_file': str(TARGET), 'costmap_min_depth': '1.0', 'costmap_margin': '30.0',
    }
    values.update(overrides)
    context = LaunchContext()
    context.launch_configurations.update(values)
    return context


# the shared map origin of every boat: the target area's bounding box centre
TARGET_ORIGIN = demo.demo_cube.centre(demo.demo_cube.target_bounds(str(TARGET)))


def _processes(actions):
    return [a for a in actions if type(a) is ExecuteProcess]    # not the Node subclass


@pytest.fixture
def no_host_checks(monkeypatch, tmp_path_factory):
    prefix = tmp_path_factory.mktemp('prefix')
    shim = pathlib.Path(demo.demo_nav.zmq_shim_path(str(prefix)))
    shim.parent.mkdir(parents=True)
    shim.write_bytes(b'x')              # the shim only has to exist here
    monkeypatch.setattr(demo, 'check_datum_grids', lambda *a, **k: None)
    monkeypatch.setattr(demo, 'check_mbes_grid', lambda *a, **k: [])    # the grid is a stub
    monkeypatch.setattr(demo, 'get_package_prefix',
                        lambda package: str(prefix) if package == 'marine_simulation'
                        else '/opt/' + package)
    # The hull CAMP draws comes from asv_sim's demo.yaml; a stub keeps these hermetic.
    monkeypatch.setattr(demo, 'demo_model_file',
                        lambda: _model_file(tmp_path_factory.mktemp('model')))
    # The static costmap map is built from the (stub) grid with GDAL; record the call.
    maps = []

    def write_map(grid_file, directory, origin_lat, origin_lon, **kw):
        maps.append((grid_file, directory, origin_lat, origin_lon, kw))
        return os.path.join(directory, 'costmap-stub.yaml')

    monkeypatch.setattr(demo.demo_costmap, 'write_occupancy_map', write_map)
    return maps


def _mru_parameters(actions):
    """Return ``{boat: parameters}`` of every mru_transform node the launch starts."""
    from launch_ros.utilities import evaluate_parameters
    found = {}
    for group in [a for a in actions if isinstance(a, GroupAction)]:
        boat = None
        for entity in group.get_sub_entities():
            if type(entity).__name__ == 'PushROSNamespace':
                boat = entity.namespace[0].text
            if isinstance(entity, demo.Node) and entity.node_executable == 'mru_transform_node':
                (params,) = evaluate_parameters(LaunchContext(), entity._Node__parameters)
                found[boat] = dict(params)
    return found


def test_every_boats_map_frame_is_anchored_at_the_targets_centre(tmp_path, no_host_checks):
    actions = demo.launch_setup(_setup_context(tmp_path))
    params = _mru_parameters(actions)
    assert sorted(params) == sorted(b['name'] for b in yaml.safe_load(ROSTER.read_text())['boats'])
    for boat, values in params.items():
        assert (values['map_origin_latitude'], values['map_origin_longitude']) == TARGET_ORIGIN
        assert values['map_frame'] == boat + '/map'
    assert 43.06 < TARGET_ORIGIN[0] < 43.09 and -70.72 < TARGET_ORIGIN[1] < -70.69


def test_with_nav_the_costmap_map_is_built_once_from_the_grid_at_the_shared_origin(
        tmp_path, no_host_checks, nav_state, monkeypatch, included, roster):
    written = []
    real = demo.demo_nav.write_params

    def record(directory, source_file=None, map_yaml='', **kw):
        written.append(map_yaml)
        return real(directory, source_file, map_yaml, **kw)

    monkeypatch.setattr(demo.demo_nav, 'write_params', record)
    monkeypatch.setattr(demo, 'require_package', lambda *a, **k: None)
    demo.launch_setup(_setup_context(tmp_path, enable_nav='true', costmap_min_depth='1.5',
                                     costmap_margin='12.0'))
    (call,) = no_host_checks
    grid_file, directory, lat, lon, kw = call
    assert grid_file == str(tmp_path / 'grid.tiff')
    assert directory == str(nav_state)
    assert (lat, lon) == TARGET_ORIGIN
    assert kw == {'min_depth_m': 1.5, 'margin_m': 12.0,
                  'resolution_m': demo.demo_nav.GLOBAL_COSTMAP_RESOLUTION_M,
                  'enc_dir': '',                 # charted_objects is off in this context
                  'enc_footprints': demo.demo_costmap.ENC_FOOTPRINTS}
    # one map, in the parameter file of every boat (one file each: AIS is on by default)
    assert written == [os.path.join(str(nav_state), 'costmap-stub.yaml')] * len(roster)


def test_with_nav_the_costmap_map_gets_the_charted_objects_the_boats_get(
        tmp_path, no_host_checks, nav_state, monkeypatch, included):
    share = tmp_path / 'share'
    (share / 'enc').mkdir(parents=True)
    monkeypatch.setattr(demo, 'get_package_share_directory', lambda package: str(share))
    monkeypatch.setattr(demo, 'require_package', lambda *a, **k: None)
    calls = _recorded_asv_sim_arguments(monkeypatch)
    demo.launch_setup(_setup_context(tmp_path, enable_nav='true', charted_objects='true'))
    (call,) = no_host_checks
    assert call[4]['enc_dir'] == str(share / 'enc') == calls[0][-1]
    assert call[4]['enc_footprints'] == demo.demo_costmap.ENC_FOOTPRINTS


def test_without_nav_no_costmap_map_is_built(tmp_path, no_host_checks):
    demo.launch_setup(_setup_context(tmp_path))
    assert no_host_checks == []


@pytest.mark.parametrize('overrides', [{'costmap_margin': '-1'}, {'costmap_min_depth': 'nan'},
                                       {'costmap_margin': 'wide'}])
def test_bad_costmap_arguments_are_refused(tmp_path, no_host_checks, overrides):
    with pytest.raises(ValueError, match='costmap'):
        demo.launch_setup(_setup_context(tmp_path, **overrides))


def test_neither_bringup_starts_a_map_server_of_its_own(included, monkeypatch):
    # one shared map server serves every boat (the manager's nav_map group, run 5)
    started = []
    real_node = demo.Node

    def recording_node(**kwargs):
        started.append(kwargs)
        return real_node(**kwargs)

    monkeypatch.setattr(demo, 'Node', recording_node)
    boat = demo.Boat('a', '', (0, 0, 0), 43.0, -70.0, 0.0, 0)
    demo.nav_actions(boat, '/p.yaml', map_yaml='/m.yaml')
    demo.nav_actions(boat, '/p.yaml', composition=True, map_yaml='/m.yaml')
    demo.nav_actions(boat, '/p.yaml')
    assert started == []          # the composed stack carries its own; no map, no server


def test_the_guard_runs_by_default_after_the_boats(tmp_path, no_host_checks):
    actions = demo.launch_setup(_setup_context(tmp_path))
    guards = _processes(actions)
    assert len(guards) == 1 and actions[-1] is guards[0]


def test_the_guard_can_be_turned_off_for_the_launch_manager(tmp_path, no_host_checks):
    actions = demo.launch_setup(_setup_context(tmp_path, lifecycle_guard='false'))
    assert _processes(actions) == []


def test_a_bad_guard_value_is_refused(tmp_path, no_host_checks):
    with pytest.raises(ValueError, match='lifecycle_guard'):
        demo.launch_setup(_setup_context(tmp_path, lifecycle_guard='ture'))


def _recorded_asv_sim_arguments(monkeypatch):
    calls = []

    def record(*args, **kwargs):
        calls.append(args)
        return {}

    monkeypatch.setattr(demo, 'asv_sim_parameters', record)
    return calls


def test_charted_objects_on_hands_asv_sim_the_installed_cell_directory(
        tmp_path, no_host_checks, monkeypatch):
    share = tmp_path / 'share'
    (share / 'enc').mkdir(parents=True)
    monkeypatch.setattr(demo, 'get_package_share_directory', lambda package: str(share))
    calls = _recorded_asv_sim_arguments(monkeypatch)
    demo.launch_setup(_setup_context(tmp_path, charted_objects='true'))
    assert calls[0][-1] == str(share / 'enc')


def test_charted_objects_off_hands_asv_sim_no_cells(tmp_path, no_host_checks, monkeypatch):
    calls = _recorded_asv_sim_arguments(monkeypatch)
    demo.launch_setup(_setup_context(tmp_path, charted_objects='false'))
    assert calls[0][-1] == ''


def test_charted_objects_on_without_the_installed_cells_is_refused(
        tmp_path, no_host_checks, monkeypatch):
    monkeypatch.setattr(demo, 'get_package_share_directory', lambda package: str(tmp_path))
    with pytest.raises(RuntimeError, match='charted_objects'):
        demo.launch_setup(_setup_context(tmp_path, charted_objects='true'))


def test_a_bad_charted_objects_value_is_refused(tmp_path, no_host_checks):
    with pytest.raises(ValueError, match='charted_objects'):
        demo.launch_setup(_setup_context(tmp_path, charted_objects='ture'))


def test_the_guard_waits_for_exactly_the_selected_boats(roster):
    names = [b.name for b in roster][:2]
    command = demo.lifecycle_guard_command(demo.select_boats(roster, ','.join(names)), '/x/guard')
    assert command[:2] == ['/x/guard', 'converge']
    match = command[command.index('--match') + 1]
    assert match == '^/(%s)/' % '|'.join(names)
    assert command[command.index('--expect') + 1] == str(demo.LIFECYCLE_NODES_PER_BOAT * 2)
    assert float(command[command.index('--settle') + 1]) == demo.GUARD_SETTLE_SECONDS
    assert float(command[command.index('--quiet-period') + 1]) == demo.GUARD_QUIET_SECONDS


def test_the_guard_with_nav_expects_mission_manager_and_leaves_nav2_to_nav2(roster):
    boats = demo.select_boats(roster, ','.join(b.name for b in roster[:2]))
    command = demo.lifecycle_guard_command(boats, '/x/guard', True)
    assert command[command.index('--expect') + 1] == str(
        (demo.LIFECYCLE_NODES_PER_BOAT + demo.demo_nav.NAV_MANAGED_NODES_PER_BOAT) * 2)
    exclude = command[command.index('--exclude') + 1]
    assert exclude == demo.demo_nav.nav_exclude_regex([b.name for b in boats])
    assert '--exclude' not in demo.lifecycle_guard_command(boats, '/x/guard')


# -- the joystick watchdog --------------------------------------------------------------------

watchdog_maps = []
watchdog_depths = []
watchdog_axes = []


@pytest.fixture
def watchdogs(monkeypatch):
    watchdog_maps.clear()
    watchdog_depths.clear()
    watchdog_axes.clear()
    """Record the watchdog parameters the launch asks for: (boat, index, count, overrides)."""
    calls = []
    calls_maps = watchdog_maps
    real = demo.watchdog_parameters

    def record(boat, index, count, overrides, grid_file='', costmap_yaml='', map_origin=None,
               costmap_min_depth=None, activity_axes=()):
        calls.append((boat.name, index, count, dict(overrides), grid_file))
        calls_maps.append((boat.name, costmap_yaml, map_origin))
        watchdog_depths.append(costmap_min_depth)
        watchdog_axes.append(list(activity_axes))
        return real(boat, index, count, overrides, grid_file, costmap_yaml, map_origin,
                    costmap_min_depth, activity_axes)

    monkeypatch.setattr(demo, 'watchdog_parameters', record)
    return calls


def test_with_nav_each_boat_gets_a_watchdog_that_knows_its_section(
        tmp_path, no_host_checks, nav_state, included, watchdogs, roster):
    names = [b.name for b in roster][:3]
    demo.launch_setup(_setup_context(tmp_path, enable_nav='true', boats=','.join(names)))
    assert [(n, i, c) for n, i, c, _, _ in watchdogs] == [(n, i, 3) for i, n in enumerate(names)]


def test_a_subset_of_boats_is_split_among_the_boats_that_run(
        tmp_path, no_host_checks, nav_state, included, watchdogs, roster):
    # the second and fourth boats: sections 0 and 1 of 2, not their roster positions
    names = [roster[1].name, roster[3].name]
    demo.launch_setup(_setup_context(tmp_path, enable_nav='true', boats=','.join(names)))
    assert [(n, i, c) for n, i, c, _, _ in watchdogs] == [(names[0], 0, 2), (names[1], 1, 2)]


def test_no_watchdog_without_nav_or_when_turned_off(
        tmp_path, no_host_checks, nav_state, included, watchdogs):
    demo.launch_setup(_setup_context(tmp_path))
    demo.launch_setup(_setup_context(tmp_path, enable_nav='true', enable_watchdog='false'))
    assert watchdogs == []


def test_the_timing_arguments_reach_the_watchdog_only_when_given(
        tmp_path, no_host_checks, nav_state, included, watchdogs):
    demo.launch_setup(_setup_context(tmp_path, enable_nav='true'))
    assert set(watchdogs[0][3].values()) == {None}
    watchdogs.clear()
    demo.launch_setup(_setup_context(tmp_path, enable_nav='true', idle_timeout='5',
                                     missing_pad_grace='8', line_spacing='60'))
    assert watchdogs[0][3] == {'idle_timeout': 5.0, 'missing_pad_grace': 8.0,
                               'line_spacing': 60.0}


@pytest.mark.parametrize('name, value', [('idle_timeout', '0'), ('missing_pad_grace', '-1'),
                                         ('line_spacing', 'abc'), ('enable_watchdog', 'ture')])
def test_bad_watchdog_arguments_are_refused(tmp_path, no_host_checks, name, value):
    with pytest.raises(ValueError, match=name):
        demo.launch_setup(_setup_context(tmp_path, **{name: value}))


def test_the_watchdog_parameters_name_the_boat_its_frame_and_its_place(roster):
    boat = roster[2]
    params = demo.watchdog_parameters(boat, 1, 3, {'idle_timeout': 5.0, 'line_spacing': None})
    assert params == {'boat': boat.name, 'map_frame': boat.name + '/map', 'section_index': 1,
                      'section_count': 3, 'idle_timeout': 5.0}
    with_grid = demo.watchdog_parameters(boat, 1, 3, {}, '/data/truth.tif')
    assert with_grid['grid_file'] == '/data/truth.tif'
    with_map = demo.watchdog_parameters(boat, 1, 3, {}, '', '/s/nav/costmap-a.yaml',
                                        (43.07, -70.7))
    assert (with_map['costmap_yaml'], with_map['costmap_origin_latitude'],
            with_map['costmap_origin_longitude']) == ('/s/nav/costmap-a.yaml', 43.07, -70.7)
    assert 'grid_file' not in with_map and 'min_depth_m' not in with_map
    with pytest.raises(ValueError, match='origin'):
        demo.watchdog_parameters(boat, 1, 3, {}, '', '/s/nav/costmap-a.yaml')
    # the map's depth threshold becomes the watchdog's: the cuts weigh the water it calls free
    with_depth = demo.watchdog_parameters(boat, 1, 3, {}, '', '/s/nav/costmap-a.yaml',
                                          (43.07, -70.7), 1)
    assert with_depth['min_depth_m'] == 1.0 and isinstance(with_depth['min_depth_m'], float)


def test_the_watchdog_weighs_by_the_depth_the_costmap_map_was_built_with(
        tmp_path, no_host_checks, nav_state, included, watchdogs):
    demo.launch_setup(_setup_context(tmp_path, enable_nav='true'))
    assert set(watchdog_depths) == {1.0}
    watchdog_depths.clear()
    demo.launch_setup(_setup_context(tmp_path, enable_nav='true', costmap_min_depth='1.5'))
    assert set(watchdog_depths) == {1.5}


def test_the_costmaps_depth_threshold_defaults_to_the_draft_at_the_lowest_tide():
    # 1.0 m (demo_costmap derives it); the map server launch declares the same default
    declared = {e.name: e for e in demo.generate_launch_description().entities
                if hasattr(e, 'default_value')}
    assert declared['costmap_min_depth'].default_value[0].text == '1.0'


def test_the_watchdog_clips_its_lines_to_the_sonars_grid(
        tmp_path, no_host_checks, nav_state, included, watchdogs):
    # the polygon's edges lie on the shore: the watchdog gets the resolved mbes_grid_file
    demo.launch_setup(_setup_context(tmp_path, enable_nav='true'))
    assert {g for _, _, _, _, g in watchdogs} == {str(tmp_path / 'grid.tiff')}


def test_the_watchdog_clips_its_lines_to_the_costmap_map_too(
        tmp_path, no_host_checks, nav_state, included, watchdogs):
    # ... and to the map nav2 plans on, built at the shared origin (run 5: the 1-D depth
    # clip let a line end sit on an occupied cell)
    demo.launch_setup(_setup_context(tmp_path, enable_nav='true'))
    assert {(y, o) for _, y, o in watchdog_maps} == {
        (os.path.join(str(nav_state), 'costmap-stub.yaml'), TARGET_ORIGIN)}
    watchdog_maps.clear()
    demo.launch_setup(_setup_context(tmp_path, enable_nav='true', enable_watchdog='false'))
    assert watchdog_maps == []


def test_the_watchdog_counts_only_the_axes_joy_to_helm_drives_with(
        tmp_path, no_host_checks, nav_state, included, watchdogs, roster):
    # an xpad trigger reads 0.0 until first pressed and rests at +1.0 after: counted, it held
    # beluga in manual for good (2026-10-22). The launch derives the axes from the same file
    # it loads into every boat, so joy_to_helm and the watchdog cannot disagree.
    assert pathlib.Path(demo.PARAMS_FILE) == PARAMS
    joy = yaml.safe_load(PARAMS.read_text())['/**/joy_to_helm']['ros__parameters']
    expected = sorted(set(joy['throttle_axes']) | set(joy['rudder_axes']))
    assert joy['slow_mode_axis'] == -1
    assert demo.joy_to_helm_axes(str(PARAMS)) == expected == [0, 1, 3, 4]
    demo.launch_setup(_setup_context(tmp_path, enable_nav='true'))
    assert watchdog_axes == [expected] * len(roster)
    params = demo.watchdog_parameters(roster[0], 0, 1, {}, activity_axes=expected)
    assert params['activity_axes'] == [0, 1, 3, 4]
    assert 'activity_axes' not in demo.watchdog_parameters(roster[0], 0, 1, {})


def test_every_boat_loads_the_parameter_file_the_axes_come_from(tmp_path, no_host_checks):
    actions = demo.launch_setup(_setup_context(tmp_path))
    files = [a for a in actions if isinstance(a, SetParametersFromFile)]
    assert len(files) == 1
    assert perform_substitutions(LaunchContext(), files[0]._input_file) == demo.PARAMS_FILE


@pytest.mark.parametrize('values, expected', [
    ({'throttle_axes': [1, 4], 'rudder_axes': [3, 0], 'slow_mode_axis': -1}, [0, 1, 3, 4]),
    ({'throttle_axes': [1], 'rudder_axes': [3]}, [1, 2, 3]),        # slow mode defaults to 2
    ({'slow_mode_axis': -1}, [1, 3]),                               # the single-axis fallback
    ({'throttle_axis': 4, 'rudder_axis': 0, 'slow_mode_axis': 5}, [0, 4, 5]),
    ({'throttle_axes': [], 'rudder_axis': 2, 'slow_mode_axis': 2}, [1, 2]),
    ({'slow_mode_axes': [5, 2], 'slow_mode_axis': -1}, [1, 2, 3, 5]),
    ({'slow_mode_axis': -1, 'allow_differential_drive': True}, [1, 3, 4]),
])
def test_joy_to_helm_axes_follows_the_nodes_fallbacks(tmp_path, values, expected):
    path = tmp_path / 'params.yaml'
    path.write_text(yaml.safe_dump({'/**/joy_to_helm': {'ros__parameters': values}}))
    assert demo.joy_to_helm_axes(str(path)) == expected


def test_the_demo_values_of_the_watchdog_are_in_the_params_file():
    from marine_simulation import watchdog_core
    params = yaml.safe_load(PARAMS.read_text())['/**/demo_watchdog']['ros__parameters']
    # 10 s: a pad left alone that long hands its boat to the survey (the watchdog's own
    # default, for a real pad-less boat, stays 30 s in watchdog_core.Params)
    assert params['idle_timeout'] == 10.0 and params['missing_pad_grace'] == 10.0
    assert watchdog_core.Params().idle_timeout == 30.0
    known = set(watchdog_core.Params.__dataclass_fields__) | {
        'line_spacing', 'edge_margin', 'min_line_length', 'survey_speed_knots',
        'line_heading_deg', 'min_depth_m', 'shore_margin_m', 'map_clearance_m',
        'section_layout', 'grid_cells', 'grid_extend_east', 'grid_extend_west',
        'grid_extend_north', 'grid_extend_south', 'clip_lines_to_water', 'clip_lines_to_map',
        'weight_cells_by_water', 'trim_line_ends_to_map', 'line_end_clearance_m',
        'free_water_clearance_m'}
    # the costmap map's threshold (the launch passes its costmap_min_depth; this is the value
    # a watchdog started by hand gets): 2.0 until 2026-10-22
    from marine_simulation import demo_costmap
    assert params['min_depth_m'] == demo_costmap.DEFAULT_MIN_DEPTH_M == 1.0
    assert params['shore_margin_m'] == 50.0
    assert params['map_clearance_m'] == 120.0      # a 20 m/s boat plus current coasts ~100 m
    # the lines run edge to edge (the navigator avoids the land they cross); the grid's
    # cuts still share out surveyable water
    assert params['edge_margin'] == 0.0
    assert params['clip_lines_to_water'] is False and params['clip_lines_to_map'] is False
    assert params['weight_cells_by_water'] is True
    # ... but their ends come off the map's obstacles, one hull length plus clear: the
    # avoidance controller cannot move a line's ends (2026-10-22)
    assert params['trim_line_ends_to_map'] is True and params['line_end_clearance_m'] == 10.0
    # six tries of full reverse until the boat is on free water of the map (3 s at least, 20 s
    # at most, then 3 s of zero helm): a fixed 6 s of half reverse left soft-grounded boats
    # inside the map's obstacles, where the planner refuses to plan (bluefin, 2026-10-22)
    assert params['recover_reverse_s'] == 3.0 and params['recover_max'] == 6
    assert params['recover_max_reverse_s'] == 20.0 and params['recover_hold_s'] == 3.0
    assert params['recover_throttle'] == -1.0 and params['free_water_clearance_m'] == 0.0
    assert params['contact_window_s'] == 10.0        # a failed line reverses only after a hit
    assert params['teleport_when_stuck'] is True   # then back to the start, not the beach
    assert set(params) <= known, set(params) - known
    watchdog_core.Params(**{k: v for k, v in params.items()
                            if k in watchdog_core.Params.__dataclass_fields__}).validate()


def test_the_guard_declares_its_launch_argument():
    description = demo.generate_launch_description()
    declared = {e.name: e for e in description.entities if hasattr(e, 'default_value')}
    assert 'lifecycle_guard' in declared


# --- mbes grid resolution ---------------------------------------------------------------

def _grids(tmp_path):
    demo_grid, chart, other, unraised = (tmp_path / n for n in (
        'demo.tif', 'chart.tif', 'other.tif', 'unraised.tif'))
    for path in (demo_grid, chart, other, unraised):
        path.write_bytes(b'x')
    return str(demo_grid), str(chart), str(other), str(unraised)


def test_an_explicit_grid_argument_wins_over_everything(tmp_path):
    demo_grid, chart, other, unraised = _grids(tmp_path)
    path, message = demo.resolve_mbes_grid(other, {'MBES_DEMO_GRID': demo_grid}, demo_grid, chart,
                                           unraised)
    assert path == other and 'argument' in message


def test_an_explicit_grid_that_is_not_a_file_is_refused(tmp_path):
    demo_grid, chart, _, unraised = _grids(tmp_path)
    with pytest.raises(ValueError, match='is not a file'):
        demo.resolve_mbes_grid(str(tmp_path / 'missing.tif'), {}, demo_grid, chart, unraised)


def test_the_environment_grid_is_next_and_must_exist(tmp_path):
    demo_grid, chart, other, unraised = _grids(tmp_path)
    path, message = demo.resolve_mbes_grid('', {'MBES_DEMO_GRID': other}, demo_grid, chart,
                                           unraised)
    assert path == other and 'MBES_DEMO_GRID' in message
    with pytest.raises(ValueError, match='MBES_DEMO_GRID'):
        gone = {'MBES_DEMO_GRID': str(tmp_path / 'gone.tif')}
        demo.resolve_mbes_grid('', gone, demo_grid, chart, unraised)


def test_the_demo_grid_is_used_when_it_exists(tmp_path):
    demo_grid, chart, _, unraised = _grids(tmp_path)
    path, message = demo.resolve_mbes_grid('', {}, demo_grid, chart, unraised)
    assert path == demo_grid and 'demo truth grid' in message
    assert 'WARNING' not in message


def test_without_the_raised_grid_the_grid_as_built_is_used_with_a_warning(tmp_path):
    _, chart, _, unraised = _grids(tmp_path)
    absent = str(tmp_path / 'absent.tif')
    path, message = demo.resolve_mbes_grid('', {}, absent, chart, unraised)
    assert path == unraised
    assert message.startswith('WARNING') and absent in message and 'floods' in message
    assert 'raise_demo_land' in message and '--out ' + absent in message


def test_without_a_demo_grid_the_chart_grid_is_used_and_the_command_is_named(tmp_path):
    _, chart, _, _ = _grids(tmp_path)
    absent = str(tmp_path / 'absent.tif')
    path, message = demo.resolve_mbes_grid('', {}, absent, chart, str(tmp_path / 'gone.tif'))
    assert path == chart
    assert 'not found' in message and 'falling back' in message
    assert 'build_demo_bathy' in message and absent in message
    assert '--land-elevation 20' in message


def test_the_shipped_default_is_the_raised_grid_and_the_launch_argument_is_empty():
    assert demo.DEMO_GRID == '~/data/sim/mbes_truth/portsmouth_demo_utm19n_land20.tif'
    assert demo.DEMO_GRID_UNRAISED == '~/data/sim/mbes_truth/portsmouth_demo_utm19n.tif'
    assert demo.DEMO_GRID == demo.demo_costmap.DEMO_GRID
    declared = {a.name: a for a in demo.generate_launch_description().entities
                if hasattr(a, 'name')}
    default = declared['mbes_grid_file'].default_value
    assert default is not None and ''.join(s.text for s in default) == ''


def test_the_map_server_launch_resolves_with_the_same_defaults():
    """``demo_nav_map_launch`` calls ``demo_costmap.resolve_grid`` with its defaults."""
    import inspect
    params = inspect.signature(demo.demo_costmap.resolve_grid).parameters
    assert params['demo_grid'].default == demo.DEMO_GRID
    assert params['unraised_grid'].default == demo.DEMO_GRID_UNRAISED


# --- mbes grid sanity ---------------------------------------------------------------------

def _utm_grid(tmp_path, name, epsg=32619, values=None):
    """Write a grid around 43.07 N 70.7 W; the west half is water (5 m), the east half land."""
    gdal.UseExceptions()
    wgs84 = osr.SpatialReference()
    wgs84.ImportFromEPSG(4326)
    wgs84.SetAxisMappingStrategy(osr.OAMS_TRADITIONAL_GIS_ORDER)
    target = osr.SpatialReference()
    target.ImportFromEPSG(epsg)
    target.SetAxisMappingStrategy(osr.OAMS_TRADITIONAL_GIS_ORDER)
    x, y, _ = osr.CoordinateTransformation(wgs84, target).TransformPoint(-70.7, 43.07)
    if epsg == 4326:
        origin, step = (-70.8, 43.2), 0.001
        ncols, nrows = 200, 260
    else:
        origin, step = (x - 500.0, y + 500.0), 10.0
        ncols, nrows = 100, 100
    data = np.full((nrows, ncols), 5.0, dtype=np.float32)
    data[:, ncols // 2:] = -3.0 if values is None else values
    path = str(tmp_path / name)
    dataset = gdal.GetDriverByName('GTiff').Create(path, ncols, nrows, 1, gdal.GDT_Float32)
    dataset.SetGeoTransform((origin[0], step, 0, origin[1], 0, -step))
    dataset.SetProjection(target.ExportToWkt())
    dataset.GetRasterBand(1).WriteArray(data)
    dataset = None
    return path


def _roster_boat(name, lon):
    return demo.Boat(name=name, pad='red', color=(1.0, 0.0, 0.0), lat=43.07, lon=lon,
                     heading=0.0, index=0)


def test_a_usable_grid_with_boats_on_water_gives_no_warnings(tmp_path):
    path = _utm_grid(tmp_path, 'ok.tif')
    assert demo.check_mbes_grid(path, [_roster_boat('a', -70.7005)]) == []


def test_a_boat_starting_on_land_or_off_the_grid_is_named_in_a_warning(tmp_path):
    path = _utm_grid(tmp_path, 'ok.tif')
    warnings = demo.check_mbes_grid(
        path, [_roster_boat('wet', -70.7005), _roster_boat('dry', -70.6990),
               _roster_boat('lost', -71.5)])
    assert len(warnings) == 2
    assert 'dry' in warnings[0] and 'depth -3.00' in warnings[0]
    assert 'lost' in warnings[1] and 'off the grid' in warnings[1]
    assert all(w.startswith('WARNING') for w in warnings)


def test_a_grid_in_degrees_is_refused(tmp_path):
    path = _utm_grid(tmp_path, 'deg.tif', epsg=4326)
    with pytest.raises(ValueError, match='projected CRS'):
        demo.check_mbes_grid(path, [])


def test_an_unreadable_grid_is_refused_with_its_path(tmp_path):
    bad = tmp_path / 'bad.tif'
    bad.write_bytes(b'not a tiff')
    with pytest.raises(ValueError, match='cannot be read'):
        demo.check_mbes_grid(str(bad), [])


def test_the_shipped_chart_grid_passes_the_check_for_the_roster_boats(roster):
    from ament_index_python.packages import get_package_share_directory
    chart = os.path.join(get_package_share_directory('mbes_sim'), 'data', 'US5NH02M.tiff')
    assert demo.check_mbes_grid(chart, roster) == []


# -- launch_setup really runs the grid check -----------------------------------------------------

def test_in_wait_mode_every_boat_gets_a_joy_driver_whether_its_pad_is_there_or_not(
        tmp_path, no_host_checks, monkeypatch, capsys):
    monkeypatch.setattr(demo, 'require_package', lambda *a, **k: None)
    started = []
    real_node = demo.Node

    def recording_node(**kwargs):
        started.append(kwargs)
        return real_node(**kwargs)

    monkeypatch.setattr(demo, 'Node', recording_node)
    devices = [str(tmp_path / ('js%d' % i)) for i in range(4)]
    for device in devices[:2]:                       # two pads plugged in, two not
        pathlib.Path(device).write_bytes(b'')
    config = tmp_path / 'joysticks.yaml'
    config.write_text(yaml.safe_dump({'when_missing': 'wait', 'devices': devices,
                                      'deadzone': 0.1, 'autorepeat_rate': 10.0}))
    demo.launch_setup(_setup_context(tmp_path, enable_joysticks='true',
                                     joystick_config=str(config)))
    joy = [n for n in started if n.get('name') == 'joy_node']
    assert [n['parameters'][0]['dev'] for n in joy] == devices
    err = capsys.readouterr().err
    assert err.count('not plugged in') == 2 and devices[2] in err and devices[3] in err


def test_launch_setup_propagates_a_refused_grid(tmp_path, no_host_checks, monkeypatch):
    def refuse(path, boats):
        raise ValueError('mbes grid is in degrees')
    monkeypatch.setattr(demo, 'check_mbes_grid', refuse)
    with pytest.raises(ValueError, match='in degrees'):
        demo.launch_setup(_setup_context(tmp_path))


def test_launch_setup_prints_the_grid_warnings_to_stderr(tmp_path, no_host_checks,
                                                         monkeypatch, capsys):
    monkeypatch.setattr(demo, 'check_mbes_grid',
                        lambda path, boats: ['WARNING boat dry starts on land'])
    demo.launch_setup(_setup_context(tmp_path))
    assert 'WARNING boat dry starts on land' in capsys.readouterr().err


# --- nav2 composition (issue 116) ---------------------------------------------------------

def test_composition_is_declared_on_by_default_for_the_demo():
    description = demo.generate_launch_description()
    declared = {e.name: e for e in description.entities if hasattr(e, 'default_value')}
    assert ''.join(t.text for t in declared['nav_composition'].default_value) == 'true'


@pytest.mark.parametrize('value', ['ture', '', '2'])
def test_nav_composition_garbage_is_an_error_not_off(tmp_path, no_host_checks, value):
    with pytest.raises(ValueError, match='nav_composition'):
        demo.launch_setup(_setup_context(tmp_path, nav_composition=value))


def test_by_default_every_boat_gets_the_composed_nav2_and_never_bens_bringup(
        tmp_path, no_host_checks, nav_state, roster, included):
    demo.launch_setup(_setup_context(tmp_path, enable_nav='true'))
    navs = [(p, f, a) for p, f, a in included
            if f in ('nav2_bringup_launch.py', 'demo_nav2_composed_launch.py')]
    assert [(p, f) for p, f, _ in navs] == [
        ('marine_simulation', 'demo_nav2_composed_launch.py')] * len(roster)
    assert [a['namespace'] for _, _, a in navs] == [b.name for b in roster]
    assert all(a['params_file'].startswith(str(nav_state)) for _, _, a in navs)


def test_composition_off_is_the_boats_own_noncomposed_bringup(
        tmp_path, no_host_checks, nav_state, roster, included):
    demo.launch_setup(_setup_context(tmp_path, enable_nav='true', nav_composition='false'))
    navs = [(p, f, a) for p, f, a in included
            if f in ('nav2_bringup_launch.py', 'demo_nav2_composed_launch.py')]
    assert {(p, f) for p, f, _ in navs} == {('ben_project11', 'nav2_bringup_launch.py')}
    assert {a['use_composition'] for _, _, a in navs} == {'False'}


def test_composition_without_nav_changes_nothing(tmp_path, no_host_checks, included):
    demo.launch_setup(_setup_context(tmp_path, nav_composition='true'))
    assert not [f for _, f, _ in included if 'nav2' in f]


def test_the_composed_nav2_keeps_the_boats_namespace_push_and_bond_timeout_scope(included):
    """The composed stack is included inside the same group, so its scope is the group's."""
    from launch_ros.actions import PushROSNamespace
    group = demo.nav_actions(demo.Boat('a', '', (0, 0, 0), 43.0, -70.0, 0.0, 0), '/p.yaml',
                             composition=True)
    entities = group.get_sub_entities()
    assert not any(isinstance(e, PushROSNamespace) for e in entities)
    assert any(isinstance(e, demo.ScopedSetParameter) for e in entities)
    (package, name, arguments), = included
    assert (package, name) == ('marine_simulation', 'demo_nav2_composed_launch.py')
    assert arguments == {'namespace': 'a', 'params_file': '/p.yaml'}


def test_the_composed_nav2_needs_manda_coverage_and_the_container_packages(
        tmp_path, no_host_checks, nav_state, monkeypatch):
    seen = []
    monkeypatch.setattr(demo, 'require_package', lambda package, hint: seen.append(package))
    demo.launch_setup(_setup_context(tmp_path, enable_nav='true'))
    assert {'manda_coverage', 'rclcpp_components'} <= set(seen)


# -- the simulated AIS (scripts/demo_ais.py, marine_simulation.ais_core) --------------------


def _ais_nodes(actions):
    return [a for a in actions if isinstance(a, demo.Node) and a.node_executable == 'demo_ais.py']


def _node_parameters(node):
    from launch_ros.utilities import evaluate_parameters
    (params,) = evaluate_parameters(LaunchContext(), node._Node__parameters)
    return dict(params)


def test_enable_ais_is_declared_and_on_by_default():
    description = demo.generate_launch_description()
    declared = {e.name: e for e in description.entities if hasattr(e, 'default_value')}
    assert ''.join(t.text for t in declared['enable_ais'].default_value) == 'true'


def test_with_nav_one_ais_node_reports_every_boat_by_its_roster_mmsi(
        tmp_path, no_host_checks, nav_state, roster, included):
    actions = demo.launch_setup(_setup_context(tmp_path, enable_nav='true'))
    (node,) = _ais_nodes(actions)
    assert node.node_package == 'marine_simulation' and node._Node__node_name == 'demo_ais'
    params = _node_parameters(node)
    assert list(params['boats']) == [b.name for b in roster]
    assert list(params['mmsis']) == [demo.ais_core.mmsi(b.index) for b in roster]
    assert (params['length'], params['beam']) == (35.0, 15.0)      # the stub model's hull


def test_the_ais_node_sits_outside_every_boats_namespace():
    boats = [demo.Boat('a', '', (0, 0, 0), 43.0, -70.0, 0.0, 0),
             demo.Boat('b', '', (0, 0, 0), 43.0, -70.0, 0.0, 3)]
    node = demo.ais_node(boats, (35.0, 15.0))
    assert node._Node__node_namespace == '/demo'
    assert list(_node_parameters(node)['mmsis']) == [900000001, 900000004]


def test_a_subset_keeps_its_boats_roster_mmsis(
        tmp_path, no_host_checks, nav_state, roster, included):
    last = roster[-1]
    actions = demo.launch_setup(_setup_context(tmp_path, enable_nav='true', boats=last.name))
    params = _node_parameters(_ais_nodes(actions)[0])
    assert (list(params['boats']), list(params['mmsis'])) == (
        [last.name], [demo.ais_core.mmsi(last.index)])


def test_no_ais_node_without_nav_or_with_the_flag_off(tmp_path, no_host_checks, nav_state,
                                                      included):
    assert _ais_nodes(demo.launch_setup(_setup_context(tmp_path))) == []
    assert _ais_nodes(demo.launch_setup(_setup_context(
        tmp_path, enable_nav='true', enable_ais='false'))) == []


@pytest.mark.parametrize('value', ['ture', '', 'maybe'])
def test_enable_ais_garbage_is_an_error_not_off(tmp_path, no_host_checks, value):
    with pytest.raises(ValueError, match='enable_ais'):
        demo.launch_setup(_setup_context(tmp_path, enable_ais=value))


def test_with_ais_each_boat_runs_nav2_on_its_own_file_with_its_topic_and_mmsi(
        tmp_path, no_host_checks, nav_state, roster, included):
    demo.launch_setup(_setup_context(tmp_path, enable_nav='true', nav_composition='true'))
    stacks = [a for _, f, a in included if f == 'demo_nav2_composed_launch.py']
    assert [a['namespace'] for a in stacks] == [b.name for b in roster]
    files = [a['params_file'] for a in stacks]
    assert len(set(files)) == len(roster)
    for boat, path in zip(roster, files):
        assert pathlib.Path(path).name.startswith('nav2_params-%s-' % boat.name)
        params = yaml.safe_load(open(path))
        for costmap in ('local_costmap', 'global_costmap'):
            node = params[costmap][costmap]['ros__parameters']
            assert node['plugins'] == ['static_layer', 'ais_layer', 'inflation_layer']
            assert node['ais_layer']['topic'] == '/%s/ais/contacts' % boat.name
            assert node['ais_layer']['ignore_mmsis'] == [demo.ais_core.mmsi(boat.index)]


def test_the_nodes_topics_and_the_layers_agree(tmp_path, no_host_checks, nav_state, roster,
                                               included):
    actions = demo.launch_setup(_setup_context(tmp_path, enable_nav='true'))
    params = _node_parameters(_ais_nodes(actions)[0])
    published = {demo.ais_core.contacts_topic(b) for b in params['boats']}
    read = set()
    for _, f, a in included:
        if f == 'demo_nav2_composed_launch.py':
            p = yaml.safe_load(open(a['params_file']))
            read.add(p['global_costmap']['global_costmap']['ros__parameters'][
                'ais_layer']['topic'])
    assert published == read


def test_the_sonars_ping_at_10_hz_by_default():
    # along-track spacing is speed x interval: 0.1 s is a ping per 2 m cell up to 20 m/s,
    # and flat out (40 m/s) leaves gaps on purpose (was 0.2 s: gaps from 10 m/s up)
    description = demo.generate_launch_description()
    declared = {e.name: e for e in description.entities if hasattr(e, 'default_value')}
    default = declared['ping_interval'].default_value[0].text
    assert float(default) == 0.1
    assert 20.0 * float(default) <= 2.0 < 40.0 * float(default)


# -- the automatic reset ----------------------------------------------------------------------

def _auto_reset_nodes(actions):
    return [a for a in actions
            if isinstance(a, demo.Node) and a.node_executable == 'demo_auto_reset.py']


def test_enable_auto_reset_is_declared_on_and_its_thresholds_empty_by_default():
    description = demo.generate_launch_description()
    declared = {e.name: e for e in description.entities if hasattr(e, 'default_value')}
    assert ''.join(t.text for t in declared['enable_auto_reset'].default_value) == 'true'
    for name in ('auto_reset_coverage_threshold', 'auto_reset_hold_s',
                 'auto_reset_min_interval_s'):
        assert ''.join(t.text for t in declared[name].default_value) == ''   # the yaml's


def test_with_nav_and_the_watchdogs_one_auto_reset_node_reads_every_boat(
        tmp_path, no_host_checks, nav_state, roster, included):
    actions = demo.launch_setup(_setup_context(tmp_path, enable_nav='true'))
    (node,) = _auto_reset_nodes(actions)
    assert node.node_package == 'marine_simulation'
    assert node._Node__node_name == 'demo_auto_reset'
    assert node._Node__node_namespace == '/demo'
    params = _node_parameters(node)
    # only the boats: the thresholds are config/demo_params.yaml's
    assert set(params) == {'boats'}
    assert list(params['boats']) == [b.name for b in roster]


def test_a_subset_gives_the_auto_reset_only_its_boats(
        tmp_path, no_host_checks, nav_state, roster, included):
    last = roster[-1]
    actions = demo.launch_setup(_setup_context(tmp_path, enable_nav='true', boats=last.name))
    assert list(_node_parameters(_auto_reset_nodes(actions)[0])['boats']) == [last.name]


def test_the_auto_reset_threshold_arguments_reach_the_node(
        tmp_path, no_host_checks, nav_state, included):
    actions = demo.launch_setup(_setup_context(
        tmp_path, enable_nav='true', auto_reset_coverage_threshold='0.6',
        auto_reset_hold_s='45', auto_reset_min_interval_s='0'))
    params = _node_parameters(_auto_reset_nodes(actions)[0])
    assert (params['coverage_threshold'], params['all_auto_hold_s'],
            params['min_interval_s']) == (0.6, 45.0, 0.0)


@pytest.mark.parametrize('name, value', [
    ('auto_reset_coverage_threshold', '50'), ('auto_reset_coverage_threshold', '0'),
    ('auto_reset_coverage_threshold', 'half'), ('auto_reset_hold_s', '-1'),
    ('auto_reset_min_interval_s', 'nan')])
def test_a_bad_auto_reset_threshold_refuses_the_start(tmp_path, no_host_checks, nav_state,
                                                      included, name, value):
    with pytest.raises(ValueError):
        demo.launch_setup(_setup_context(tmp_path, enable_nav='true', **{name: value}))


def test_no_auto_reset_without_nav_without_the_watchdogs_or_with_the_flag_off(
        tmp_path, no_host_checks, nav_state, included):
    assert _auto_reset_nodes(demo.launch_setup(_setup_context(tmp_path))) == []
    assert _auto_reset_nodes(demo.launch_setup(_setup_context(
        tmp_path, enable_nav='true', enable_watchdog='false'))) == []
    assert _auto_reset_nodes(demo.launch_setup(_setup_context(
        tmp_path, enable_nav='true', enable_auto_reset='false'))) == []
    # the AIS switch is another one
    assert len(_auto_reset_nodes(demo.launch_setup(_setup_context(
        tmp_path, enable_nav='true', enable_ais='false')))) == 1


@pytest.mark.parametrize('value', ['ture', '', 'maybe'])
def test_enable_auto_reset_garbage_is_an_error_not_off(tmp_path, no_host_checks, value):
    with pytest.raises(ValueError, match='enable_auto_reset'):
        demo.launch_setup(_setup_context(tmp_path, enable_auto_reset=value))


# -- the depth contour ------------------------------------------------------------------------

def _depth_contour_nodes(actions):
    return [a for a in actions
            if isinstance(a, demo.Node) and a.node_executable == 'demo_depth_contour.py']


def test_enable_depth_contour_is_declared_on():
    description = demo.generate_launch_description()
    declared = {e.name: e for e in description.entities if hasattr(e, 'default_value')}
    assert ''.join(t.text for t in declared['enable_depth_contour'].default_value) == 'true'


def test_one_depth_contour_node_reads_the_resolved_grid_and_the_target(
        tmp_path, no_host_checks):
    context = _setup_context(tmp_path)
    (node,) = _depth_contour_nodes(demo.launch_setup(context))
    assert node.node_package == 'marine_simulation'
    assert node._Node__node_name == 'demo_depth_contour'
    assert node._Node__node_namespace == '/demo'
    params = _node_parameters(node)
    # only the two files: the contour's values are config/demo_params.yaml's
    assert params == {'grid_file': context.launch_configurations['mbes_grid_file'],
                      'target_file': str(TARGET)}


def test_the_depth_contour_runs_with_nav_too_and_not_with_the_flag_off(
        tmp_path, no_host_checks, nav_state, included):
    assert len(_depth_contour_nodes(demo.launch_setup(_setup_context(
        tmp_path, enable_nav='true')))) == 1
    assert _depth_contour_nodes(demo.launch_setup(_setup_context(
        tmp_path, enable_depth_contour='false'))) == []


@pytest.mark.parametrize('value', ['ture', '', 'maybe'])
def test_enable_depth_contour_garbage_is_an_error_not_off(tmp_path, no_host_checks, value):
    with pytest.raises(ValueError, match='enable_depth_contour'):
        demo.launch_setup(_setup_context(tmp_path, enable_depth_contour=value))
