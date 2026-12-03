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
Unit tests for ``marine_simulation.demo_perspective`` and the shipped ``demo.perspective``.

The perspective file is checked against the roster, so a boat added or renamed there fails here
until ``python3 -m marine_simulation.demo_perspective`` regenerates the file. Boat names come
from the shipped roster, never quoted. The window-arrangement carry-over is checked against ini
files Qt itself wrote (``QSettings``), and those tests skip where Qt is not importable.
"""

import json
import os
import pathlib
import re

from marine_simulation import demo_perspective as dp
from marine_simulation import demo_perspective_seed as seed
from marine_simulation import roster
import pytest
import yaml

QT = dp._qt_core()
needs_qt = pytest.mark.skipif(QT is None, reason='Qt (QSettings) is not importable')

PACKAGE = pathlib.Path(__file__).resolve().parents[1]
SHIPPED = PACKAGE / 'config' / 'demo.perspective'
ROSTER = PACKAGE / 'config' / 'demo_roster.yaml'

# What qt_gui writes after it imported the shipped file once (the live check, 2026-10-20): the
# name list is a binary @Variant, so the keys of the [perspective] section are the sign.
STORED = ('[General]\nperspectives=@Variant(\\0\\0\\0\\t\\0\\0\\0\\x1)\n\n[perspective]\n'
          '%40demo.perspective\\pluginmanager\\running-plugins=x\n')


def boat_names():
    return [boat.name for boat in roster.load_roster(str(ROSTER))]


def _value(entry):
    """Decode a value the way ``PerspectiveManager._import_value`` does."""
    if entry['type'] == 'repr(QByteArray.hex)':
        hexed = eval(entry['repr(QByteArray.hex)'].split('(', 1)[1][:-1])    # noqa: S307
        return bytes.fromhex(hexed.decode('ascii'))
    assert entry['type'] == 'repr'
    return eval(entry['repr'])      # noqa: S307 - qt_gui does exactly this with the same data


def _absent(tmp_path):
    """Return a settings file that does not exist: a first start, nothing to carry over."""
    return str(tmp_path / 'no-such-rqt_gui.ini')


def _instances(data):
    return data['groups']['pluginmanager']['groups']


# --- the shipped file against the roster ---------------------------------------------------

def test_the_shipped_file_is_what_the_generator_writes_for_the_roster():
    assert SHIPPED.read_text() == dp.shipped_text(boat_names()), (
        'regenerate: python3 -m marine_simulation.demo_perspective '
        'config/demo_roster.yaml config/demo.perspective')


def test_one_ping_profile_per_boat_with_its_name_and_full_topic():
    groups = _instances(json.loads(SHIPPED.read_text()))
    configs = {}
    for name, group in groups.items():
        if name.startswith('plugin__rqt_ping_profile__'):
            configs[name] = yaml.safe_load(
                _value(group['groups']['plugin']['keys']['config_yaml']))
    assert len(configs) == len(boat_names())
    by_title = {c['title']: c for c in configs.values()}
    assert sorted(by_title) == sorted(boat_names())
    for boat, config in by_title.items():
        assert config['topic'] == '/%s/sensors/mbes/detections' % boat
        assert (config['depth_mode'], config['depth_min'], config['depth_max']) == \
            ('fixed', 0.0, 30.0)
        # the 150 degree swath must fit the narrow dock, and the readout carries the number
        assert (config['fit_swath'], config['depth_readout'], config['shallow_alarm_m']) == \
            (True, True, 1.0)


def test_the_coverage_plugin_is_there_on_the_scorers_topic():
    groups = _instances(json.loads(SHIPPED.read_text()))
    (coverage,) = [g for n, g in groups.items() if n.startswith('plugin__rqt_coverage__')]
    config = yaml.safe_load(_value(coverage['groups']['plugin']['keys']['config_yaml']))
    assert config['topic'] == 'coverage_assessment'


def test_the_tide_panel_resets_boats_grid_and_score_on_one_click():
    groups = _instances(json.loads(SHIPPED.read_text()))
    (tide,) = [g for n, g in groups.items() if n.startswith('plugin__rqt_sim_tide__')]
    assert _value(tide['groups']['dock_widget__']['keys']['dock_widget_title']) == \
        dp.SIM_TIDE_TITLE
    config = yaml.safe_load(_value(tide['groups']['plugin']['keys']['config_yaml']))
    assert config == {'reset_topic': '/asv_sim/sim_reset',
                      'cube_reset_service': '/demo/mbes/cube_bathymetry/reset',
                      'scorer_reset_service': '/coverage_assessment/reset',
                      'confirm_seconds': 0.0,
                      'history_minutes': 7.0, 'lookahead_cycles': 1.0}
    # the node and the tide topic stay on the plugin's defaults
    assert 'node_name' not in config and 'tide_topic' not in config


def test_the_reset_services_name_the_demo_cube_and_the_scorer():
    # the single CUBE of demo_cube_launch.py and the scorer group of the manager
    cube = (PACKAGE / 'launch' / 'demo_cube_launch.py').read_text() + \
        (PACKAGE / 'marine_simulation' / 'demo_cube.py').read_text()
    assert "'/demo/mbes'" in cube or '/demo/mbes' in cube
    manager = (PACKAGE / 'config' / 'demo_manager.yaml').read_text()
    assert '/coverage_assessment' in manager


def test_running_plugins_list_every_instance_exactly_once():
    data = json.loads(SHIPPED.read_text())
    running = _value(data['groups']['pluginmanager']['keys']['running-plugins'])
    assert running[dp.COVERAGE_PLUGIN_ID] == [1]
    assert running[dp.SIM_TIDE_PLUGIN_ID] == [1]
    assert running[dp.PING_PROFILE_PLUGIN_ID] == list(range(1, len(boat_names()) + 1))
    expected = {dp.instance_name(plugin, serial)
                for plugin, serials in running.items() for serial in serials}
    assert expected == set(_instances(data))


def test_the_shipped_file_carries_the_seed_arrangement_and_nothing_else_of_the_window():
    data = json.loads(SHIPPED.read_text())
    assert data['groups']['mainwindow'] == dp.seed_mainwindow()
    assert 'geometry' not in json.dumps(data['groups']['pluginmanager'])
    assert _value(data['groups']['mainwindow']['keys']['state']) == bytes.fromhex(seed.STATE_HEX)
    assert _value(data['groups']['mainwindow']['keys']['geometry']) == \
        bytes.fromhex(seed.GEOMETRY_HEX)
    areas = data['groups']['mainwindow']['groups']['toolbar_areas']['keys']
    assert {k: _value(v) for k, v in areas.items()} == seed.TOOLBAR_AREAS


def test_the_seed_is_a_real_saved_window_and_names_its_toolbar():
    assert len(bytes.fromhex(seed.GEOMETRY_HEX)) > 0 and len(bytes.fromhex(seed.STATE_HEX)) > 0
    assert 'MinimizedDockWidgetsToolbar' in seed.TOOLBAR_AREAS
    assert all(int(v) for v in seed.TOOLBAR_AREAS.values())


def test_a_byte_array_is_written_the_way_rqt_exports_and_imports_one():
    blob = b'\x00\xff\x00S\x00u\x00r\x00v\x00e\x00y\x01\x7f'
    entry = dp._hex_repr(blob)
    assert entry['type'] == 'repr(QByteArray.hex)'
    assert entry['repr(QByteArray.hex)'] == "QtCore.QByteArray(b'%s')" % blob.hex()
    assert entry['pretty-print'] == ' Survey '          # every second byte, printable or blank
    assert _value(entry) == blob
    if QT is not None:
        # exactly what PerspectiveManager._import_value evaluates, QtCore bound as rqt binds it
        QtCore = QT    # noqa: N806
        restored = QtCore.QByteArray.fromHex(eval(entry['repr(QByteArray.hex)']))   # noqa: S307
        assert bytes(restored) == blob


def test_the_plugin_ids_are_the_ones_the_plugin_packages_declare():
    ui = pathlib.Path(__file__).resolve()
    for part in ui.parents:
        candidate = part / 'ui_ws' / 'src' / 'rqt_operator_tools'
        if candidate.is_dir():
            break
    else:
        pytest.skip('rqt_operator_tools is not in this workspace')
    for plugin_id in (dp.COVERAGE_PLUGIN_ID, dp.PING_PROFILE_PLUGIN_ID, dp.SIM_TIDE_PLUGIN_ID):
        package, _, klass = plugin_id.partition('/')
        text = (candidate / package / 'plugin.xml').read_text()
        assert 'class name="%s"' % klass in text


def test_the_generator_follows_the_roster_order_and_names(tmp_path):
    out = tmp_path / 'p.perspective'
    assert dp.main([str(ROSTER), str(out)]) == 0
    assert out.read_text() == SHIPPED.read_text()
    assert dp.main([]) == 2
    text = dp.perspective_text(['alpha', 'beta'])
    assert '/alpha/sensors/mbes/detections' in text and '/beta/sensors/mbes/detections' in text
    assert re.search(r'PingProfilePlugin__2', text) and 'PingProfilePlugin__3' not in text


# --- how rqt is started ---------------------------------------------------------------------

def test_the_imported_name_is_the_one_qt_gui_gives_a_file():
    # qt_gui/main.py: HIDDEN_PREFIX + os.path.basename(perspective_file)
    assert dp.imported_name('/a/b/demo.perspective') == '@demo.perspective'


def test_the_settings_file_follows_xdg_config_home_then_home():
    assert dp.rqt_settings_file({'XDG_CONFIG_HOME': '/x', 'HOME': '/h'}) == \
        '/x/ros.org/rqt_gui.ini'
    assert dp.rqt_settings_file({'HOME': '/h'}) == '/h/.config/ros.org/rqt_gui.ini'
    assert dp.rqt_settings_file({'XDG_CONFIG_HOME': '', 'HOME': '/h'}) == \
        '/h/.config/ros.org/rqt_gui.ini'


def _settings(tmp_path, text=None):
    path = tmp_path / 'rqt_gui.ini'
    if text is not None:
        path.write_text(text)
    return str(path)


def test_no_settings_file_is_a_first_start(tmp_path):
    arguments, why = dp.rqt_arguments(str(SHIPPED), False, _settings(tmp_path))
    assert arguments == ['--perspective-file', str(SHIPPED)] and 'first start' in why


def test_the_stored_perspective_is_started_by_name(tmp_path):
    arguments, why = dp.rqt_arguments(str(SHIPPED), False, _settings(tmp_path, STORED))
    assert arguments == ['--perspective', '@demo.perspective'] and 'stored' in why


def test_a_plain_name_list_is_read_too(tmp_path):
    text = '[General]\nperspectives=Default, @@demo.perspective, "a, b"\n'
    assert dp.has_perspective(_settings(tmp_path, text), '@demo.perspective')
    assert dp.has_perspective(_settings(tmp_path, text), 'a, b')
    assert dp.has_perspective(_settings(tmp_path, text), 'Default')
    assert not dp.has_perspective(_settings(tmp_path, text), 'demo')


def test_the_operators_old_demo_perspective_does_not_count(tmp_path):
    old = '[General]\nperspectives=Default, demo\n\n[perspective]\ndemo\\mainwindow\\state=1\n'
    arguments, _ = dp.rqt_arguments(str(SHIPPED), False, _settings(tmp_path, old))
    assert arguments[0] == '--perspective-file'


def test_a_name_that_only_starts_like_ours_does_not_count(tmp_path):
    other = '[perspective]\n%40demo.perspective2\\mainwindow\\state=1\n'
    assert not dp.has_perspective(_settings(tmp_path, other), '@demo.perspective')


def test_fresh_imports_again_but_only_the_first_time_in_a_process(tmp_path):
    settings = _settings(tmp_path, STORED)
    first, why = dp.rqt_arguments(str(SHIPPED), True, settings)
    assert first[0] == '--perspective-file' and '--rqt-fresh' in why
    second, _ = dp.rqt_arguments(str(SHIPPED), True, settings)
    assert second[0] == '--perspective'


def test_fresh_is_not_used_up_by_a_start_that_failed(tmp_path):
    with pytest.raises(ValueError, match='does not exist'):
        dp.rqt_arguments(str(tmp_path / 'missing.perspective'), True, _settings(tmp_path))
    assert dp.rqt_arguments(str(SHIPPED), True, _settings(tmp_path, STORED))[0][0] == \
        '--perspective-file'


def test_an_unreadable_settings_file_is_named_not_treated_as_a_first_start(tmp_path):
    with pytest.raises(ValueError, match='cannot read the rqt settings'):
        dp.rqt_arguments(str(SHIPPED), False, str(tmp_path))      # a directory


# --- the file generated for the boats that are run --------------------------------------------

def test_the_generated_file_is_named_by_its_content_and_rewritten_only_when_missing(tmp_path):
    names = boat_names()
    first = dp.generated_file(names, str(tmp_path / 'rqt'), _absent(tmp_path))
    assert re.fullmatch(r'demo-[0-9a-f]{8}\.perspective', pathlib.Path(first).name)
    assert pathlib.Path(first).read_text() == SHIPPED.read_text()
    stamp = pathlib.Path(first).stat().st_mtime_ns
    assert dp.generated_file(names, str(tmp_path / 'rqt'), _absent(tmp_path)) == first
    assert pathlib.Path(first).stat().st_mtime_ns == stamp
    assert list((tmp_path / 'rqt').iterdir()) == [pathlib.Path(first)]    # no temporary left


def test_another_set_of_boats_or_a_damaged_file_gets_the_right_content(tmp_path):
    names = boat_names()
    whole = dp.generated_file(names, str(tmp_path), _absent(tmp_path))
    part = dp.generated_file(names[:2], str(tmp_path), _absent(tmp_path))
    assert part != whole
    pathlib.Path(whole).write_text('damaged')
    assert dp.generated_file(names, str(tmp_path), _absent(tmp_path)) == whole
    assert pathlib.Path(whole).read_text() == dp.shipped_text(names)


def test_a_binary_name_list_with_no_perspective_keys_reads_as_a_first_start(tmp_path):
    path = tmp_path / 'rqt_gui.ini'
    path.write_text('[General]\nperspectives=@Variant(\\0\\0\\0\\t)\n')
    assert not dp.has_perspective(str(path), '@demo.perspective')
    path.write_text('[perspective]\r\n%40demo.perspective\\a=1\r\n')
    assert dp.has_perspective(str(path), '@demo.perspective')


# --- the window arrangement carried across content versions ---------------------------------

GEOMETRY = bytes.fromhex('01d9d0cb00030000000000000c87')
STATE = bytes.fromhex('000000ff00000000fd000000010000000300000269')


def _write_entry(path, name, geometry=GEOMETRY, state=STATE, areas=None, raw=None):
    """Store a demo perspective's mainwindow group with QSettings, the way rqt writes it."""
    settings = QT.QSettings(str(path), QT.QSettings.Format.IniFormat)
    base = 'perspective/%s/mainwindow/' % name
    if raw is not None:
        settings.setValue(base + 'geometry', raw)
    else:
        settings.setValue(base + 'geometry', QT.QByteArray(geometry))
    settings.setValue(base + 'state', QT.QByteArray(state))
    for key, area in (areas or {'MinimizedDockWidgetsToolbar': 8}).items():
        settings.setValue(base + 'toolbar_areas/' + key, area)
    settings.sync()
    del settings
    return str(path)


def _mainwindow(path):
    return json.loads(pathlib.Path(path).read_text())['groups']['mainwindow']


@needs_qt
def test_a_first_start_for_new_content_carries_the_stored_arrangement(tmp_path):
    ini = _write_entry(tmp_path / 'rqt_gui.ini', '@demo-aaaaaaaa.perspective')
    path = dp.generated_file(boat_names(), str(tmp_path / 'rqt'), ini)
    assert _mainwindow(path) == dp.mainwindow_group(
        GEOMETRY, STATE, {'MinimizedDockWidgetsToolbar': '8'})
    assert _value(_mainwindow(path)['keys']['geometry']) == GEOMETRY


@needs_qt
def test_the_file_name_does_not_depend_on_the_arrangement(tmp_path):
    ini = _write_entry(tmp_path / 'rqt_gui.ini', '@demo-aaaaaaaa.perspective')
    carried = dp.generated_file(boat_names(), str(tmp_path / 'a'), ini)
    seeded = dp.generated_file(boat_names(), str(tmp_path / 'b'), _absent(tmp_path))
    assert pathlib.Path(carried).name == pathlib.Path(seeded).name
    assert pathlib.Path(carried).name == 'demo-%s.perspective' % dp.content_digest(boat_names())
    assert pathlib.Path(carried).read_text() != pathlib.Path(seeded).read_text()


@needs_qt
def test_the_newest_generated_content_version_is_the_one_carried(tmp_path):
    directory = tmp_path / 'rqt'
    directory.mkdir()
    ini = _write_entry(tmp_path / 'rqt_gui.ini', '@demo-11111111.perspective', state=b'\x01old')
    _write_entry(ini, '@demo-22222222.perspective', state=b'\x02new')
    _write_entry(ini, '@demo-33333333.perspective', state=b'\x03gone')      # no file left
    (directory / 'demo-11111111.perspective').write_text('x')
    (directory / 'demo-22222222.perspective').write_text('x')
    os.utime(directory / 'demo-11111111.perspective', ns=(1_000_000_000, 1_000_000_000))
    os.utime(directory / 'demo-22222222.perspective', ns=(2_000_000_000, 2_000_000_000))
    path = dp.generated_file(boat_names(), str(directory), ini)
    assert _value(_mainwindow(path)['keys']['state']) == b'\x02new'


def test_newest_first_orders_by_file_time_then_name_and_files_before_none(tmp_path):
    names = ['@demo-aaaaaaaa.perspective', '@demo-bbbbbbbb.perspective',
             '@demo-cccccccc.perspective']
    for name, stamp in (('demo-aaaaaaaa.perspective', 5), ('demo-bbbbbbbb.perspective', 9)):
        (tmp_path / name).write_text('x')
        os.utime(tmp_path / name, ns=(stamp * 10**9, stamp * 10**9))
    assert dp.newest_first(names, str(tmp_path)) == [
        '@demo-bbbbbbbb.perspective', '@demo-aaaaaaaa.perspective', '@demo-cccccccc.perspective']
    assert dp.newest_first(names, str(tmp_path / 'absent')) == sorted(names, reverse=True)


@needs_qt
def test_only_demo_perspectives_are_carried_else_the_seed(tmp_path):
    ini = _write_entry(tmp_path / 'rqt_gui.ini', 'Default')
    _write_entry(ini, '@other.perspective')
    _write_entry(ini, 'demo')
    path = dp.generated_file(boat_names(), str(tmp_path / 'rqt'), ini)
    assert _mainwindow(path) == dp.seed_mainwindow()


@needs_qt
def test_a_malformed_entry_is_named_and_the_next_one_is_used(tmp_path, capsys):
    directory = tmp_path / 'rqt'
    directory.mkdir()
    ini = _write_entry(tmp_path / 'rqt_gui.ini', '@demo-22222222.perspective', raw='not bytes')
    _write_entry(ini, '@demo-11111111.perspective', state=b'\x01ok')
    (directory / 'demo-22222222.perspective').write_text('x')     # the newest, and broken
    path = dp.generated_file(boat_names(), str(directory), ini)
    assert _value(_mainwindow(path)['keys']['state']) == b'\x01ok'
    err = capsys.readouterr().err
    assert '@demo-22222222.perspective' in err and 'geometry' in err and 'not carried' in err


@needs_qt
def test_a_malformed_only_entry_falls_back_to_the_seed_not_an_error(tmp_path, capsys):
    ini = _write_entry(tmp_path / 'rqt_gui.ini', '@demo-aaaaaaaa.perspective', raw='x')
    path = dp.generated_file(boat_names(), str(tmp_path / 'rqt'), ini)
    assert _mainwindow(path) == dp.seed_mainwindow()
    assert 'not carried' in capsys.readouterr().err


@needs_qt
def test_a_toolbar_area_that_is_not_a_number_is_left_out_not_fatal(tmp_path, capsys):
    ini = _write_entry(tmp_path / 'rqt_gui.ini', '@demo-aaaaaaaa.perspective',
                       areas={'MinimizedDockWidgetsToolbar': 8, 'Odd': 'top'})
    path = dp.generated_file(boat_names(), str(tmp_path / 'rqt'), ini)
    areas = _mainwindow(path)['groups']['toolbar_areas']['keys']
    assert {k: _value(v) for k, v in areas.items()} == {'MinimizedDockWidgetsToolbar': '8'}
    assert 'Odd' in capsys.readouterr().err


@needs_qt
def test_qts_own_ini_escaping_is_decoded(tmp_path):
    # the first bytes of a real saveGeometry blob as rqt_gui.ini holds them (2026-10-21)
    text = ('[perspective]\n'
            '%40demo-aaaaaaaa.perspective\\mainwindow\\geometry='
            '@ByteArray(\\x1\\xd9\\xd0\\xcb\\0\\x3\\0\\0\\0\\0\\f\\x87)\n'
            '%40demo-aaaaaaaa.perspective\\mainwindow\\state=@ByteArray(\\0\\0\\0\\xff)\n'
            '%40demo-aaaaaaaa.perspective\\mainwindow\\toolbar_areas\\'
            'MinimizedDockWidgetsToolbar=8\n')
    ini = tmp_path / 'rqt_gui.ini'
    ini.write_text(text)
    group = dp.carried_mainwindow(str(ini), str(tmp_path))
    assert _value(group['keys']['geometry']) == bytes.fromhex('01d9d0cb0003000000000c87')
    assert _value(group['keys']['state']) == bytes.fromhex('000000ff')
    assert _value(group['groups']['toolbar_areas']['keys']['MinimizedDockWidgetsToolbar']) == '8'


@needs_qt
def test_reading_the_settings_never_touches_the_operators_file(tmp_path):
    ini = _write_entry(tmp_path / 'rqt_gui.ini', '@demo-aaaaaaaa.perspective')
    before = pathlib.Path(ini).read_bytes()
    stamp = pathlib.Path(ini).stat().st_mtime_ns
    dp.generated_file(boat_names(), str(tmp_path / 'rqt'), ini)
    assert pathlib.Path(ini).read_bytes() == before
    assert pathlib.Path(ini).stat().st_mtime_ns == stamp
    assert not list(tmp_path.glob('*.lock'))


def test_without_qt_the_seed_is_used_with_a_note_never_an_error(tmp_path, monkeypatch, capsys):
    ini = tmp_path / 'rqt_gui.ini'
    ini.write_text('[perspective]\n%40demo-aaaaaaaa.perspective\\mainwindow\\state=1\n')
    monkeypatch.setattr(dp, '_qt_core', lambda: None)
    path = dp.generated_file(boat_names(), str(tmp_path / 'rqt'), str(ini))
    assert _mainwindow(path) == dp.seed_mainwindow()
    assert 'Qt (QSettings) is not importable' in capsys.readouterr().err


def test_an_unreadable_settings_file_is_noted_and_the_seed_used(tmp_path, capsys):
    ini = tmp_path / 'dir.ini'
    ini.mkdir()
    assert dp.carried_mainwindow(str(ini), str(tmp_path)) is None


@needs_qt
def test_the_seed_module_is_regenerated_from_a_settings_file(tmp_path, capsys):
    ini = _write_entry(tmp_path / 'rqt_gui.ini', '@demo-aaaaaaaa.perspective')
    assert dp.main(['--seed-from', ini, '@demo-aaaaaaaa.perspective']) == 0
    text = capsys.readouterr().out
    namespace = {}
    exec(compile(text, 'seed', 'exec'), namespace)       # noqa: S102 - our own generated text
    assert bytes.fromhex(namespace['GEOMETRY_HEX']) == GEOMETRY
    assert bytes.fromhex(namespace['STATE_HEX']) == STATE
    assert namespace['TOOLBAR_AREAS'] == {'MinimizedDockWidgetsToolbar': '8'}
    assert text.startswith('# Copyright') and seed.__doc__ in text
    assert dp.main(['--seed-from', ini, '@demo-bbbbbbbb.perspective']) == 1
    assert 'byte array' in capsys.readouterr().err


@needs_qt
def test_the_shipped_seed_is_what_the_generator_prints_for_its_source_entry(tmp_path):
    ini = _write_entry(tmp_path / 'rqt_gui.ini', '@demo-5a8b03a2.perspective',
                       geometry=bytes.fromhex(seed.GEOMETRY_HEX),
                       state=bytes.fromhex(seed.STATE_HEX),
                       areas={k: int(v) for k, v in seed.TOOLBAR_AREAS.items()})
    assert dp.seed_module_text(ini, '@demo-5a8b03a2.perspective') == \
        pathlib.Path(seed.__file__).read_text()
