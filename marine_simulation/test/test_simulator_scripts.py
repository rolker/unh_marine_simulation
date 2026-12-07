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
Tests for scripts/simulator.bash and scripts/simulator_env.bash.

Moved from ben_project11's test/test_launch_and_config.py with the scripts
(rolker/unh_marine_simulation#133). No ROS process starts: a stub ros2 on
PATH stands in for the real one. The scripts are read from the source tree.

What is checked:
- both scripts are installed by CMakeLists.txt, parse (bash -n), and
  simulator_env.bash refuses to run unsourced and, sourced, sets the RMW and
  replaces an inherited CYCLONEDDS_URI with the sim's (loopback only,
  ParticipantIndex none), naming both; both scripts carry the same
  CYCLONEDDS_URI; both set ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET and unset
  ROS_STATIC_PEERS, naming an inherited OFF, LOCALHOST or peer list, and not
  an unset, empty or SUBNET one;
- simulator.bash against a stub ros2: a missing package exits 2 before any
  launch; the launch gets RMW_IMPLEMENTATION=rmw_cyclonedds_cpp, the sim's
  CYCLONEDDS_URI, an inherited one replaced and named, and SUBNET with no
  static peers whatever was inherited; it prints the line other shells
  source to join; signals are forwarded to the launch (HUP as TERM) and its
  status returned; the launch is exactly `ros2 launch marine_simulation
  simulator_launch.py` with the script's arguments unchanged; a signal
  during the package checks ends the script (130, 143, 129) with no launch;
  a signal held while the launch is being started is written to the marker
  file and forwarded by the held-signal line, and
  the job exits on the marker (130, 143) without running launch; INT is
  forwarded as TERM while the job is still the script's bash and as INT
  once it has exec'ed; the marker directory is gone after every exit; the
  launch inherits INT and QUIT not ignored;
- the sim's CYCLONEDDS_URI parses, names lo with multicast as its one
  interface and sets ParticipantIndex none; simulator_env.bash stops the
  ros2 daemon.
"""

import os
import pathlib
import re
import signal
import subprocess
import time
import xml.etree.ElementTree as ET

import pytest

PACKAGE_DIR = pathlib.Path(__file__).resolve().parents[1]
SCRIPTS_DIR = PACKAGE_DIR / 'scripts'

# The sim's scripts (ben_project11#35)

SCRIPTS = ['simulator.bash', 'simulator_env.bash']


@pytest.mark.parametrize('name', SCRIPTS)
def test_script_is_installed_and_parses(name):
    path = SCRIPTS_DIR / name
    assert path.is_file() and os.access(path, os.X_OK), path
    subprocess.run(['bash', '-n', str(path)], check=True)


@pytest.mark.parametrize('name', SCRIPTS)
def test_script_is_installed_by_cmake(name):
    # So `ros2 run marine_simulation <name>` finds it.
    cmake = (PACKAGE_DIR / 'CMakeLists.txt').read_text()
    blocks = re.findall(r'install\(PROGRAMS(.*?)DESTINATION lib/\$\{PROJECT_NAME\}\)', cmake,
                        re.DOTALL)
    assert any(f'scripts/{name}' in block.split() for block in blocks), name


def test_simulator_env_refuses_to_run_unsourced():
    path = SCRIPTS_DIR / 'simulator_env.bash'
    result = subprocess.run(['bash', str(path)], capture_output=True, text=True)
    assert result.returncode == 1
    assert 'source this file' in result.stderr


SIM_URI = ('<CycloneDDS><Domain><General><Interfaces>'
           '<NetworkInterface name="lo" multicast="true"/></Interfaces></General>'
           '<Discovery><ParticipantIndex>none</ParticipantIndex></Discovery>'
           '</Domain></CycloneDDS>')


def test_both_scripts_carry_the_same_cyclonedds_uri():
    for name in SCRIPTS:
        text = (SCRIPTS_DIR / name).read_text()
        assert SIM_URI in text, name


def test_sim_uri_keeps_cyclone_on_loopback_without_a_participant_cap():
    domain = ET.fromstring(SIM_URI).find('Domain')
    [interface] = domain.findall('General/Interfaces/NetworkInterface')
    assert interface.attrib == {'name': 'lo', 'multicast': 'true'}
    assert domain.find('Discovery/ParticipantIndex').text == 'none'


def test_simulator_env_stops_the_ros2_daemon(tmp_path):
    path = SCRIPTS_DIR / 'simulator_env.bash'
    stub = tmp_path / 'ros2'
    stub.write_text(f'#!/bin/sh\necho "$*" >> "{tmp_path}/calls"\n')
    stub.chmod(0o755)
    environment = dict(os.environ, PATH=f"{tmp_path}{os.pathsep}{os.environ['PATH']}")
    subprocess.run(['bash', '-c', f'source "{path}"'], capture_output=True, text=True,
                   env=environment, check=True)
    assert (tmp_path / 'calls').read_text().splitlines() == ['daemon stop']


def test_simulator_env_sets_the_rmw_when_sourced(tmp_path):
    path = SCRIPTS_DIR / 'simulator_env.bash'
    # A stub ros2 first on PATH: the daemon stop must not reach a real daemon.
    stub = tmp_path / 'ros2'
    stub.write_text('#!/bin/sh\nexit 0\n')
    stub.chmod(0o755)
    environment = dict(os.environ, PATH=f"{tmp_path}{os.pathsep}{os.environ['PATH']}",
                       RMW_IMPLEMENTATION='rmw_fastrtps_cpp', CYCLONEDDS_URI='/stub/uri.xml')
    result = subprocess.run(
        ['bash', '-c', f'source "{path}" && echo "rmw=$RMW_IMPLEMENTATION" && '
                       'echo "uri=$CYCLONEDDS_URI"'],
        capture_output=True, text=True, env=environment, check=True)
    assert 'rmw=rmw_cyclonedds_cpp' in result.stdout
    assert f'uri={SIM_URI}' in result.stdout
    assert 'replacing inherited CYCLONEDDS_URI=/stub/uri.xml' in result.stderr
    assert ('simulator_env: replacing inherited RMW_IMPLEMENTATION=rmw_fastrtps_cpp'
            in result.stderr)


# Inherited discovery settings: rmw_cyclonedds_cpp applies them before
# CYCLONEDDS_URI, and OFF or LOCALHOST break discovery with the sim's URI
# (ben_project11#36). Each script sets SUBNET and drops static peers, naming
# what it replaces. (range, peers, named range, named peers)
DISCOVERY_CASES = [
    (None, None, False, False),
    ('', '', False, False),
    ('SUBNET', None, False, False),
    ('OFF', None, True, False),
    ('LOCALHOST', '192.0.2.1;192.0.2.2', True, True),
    (None, '192.0.2.1', False, True),
]


def discovery_environment(environment, discovery_range, peers):
    environment = dict(environment)
    for name, value in (('ROS_AUTOMATIC_DISCOVERY_RANGE', discovery_range),
                        ('ROS_STATIC_PEERS', peers)):
        environment.pop(name, None)
        if value is not None:
            environment[name] = value
    return environment


def assert_discovery_named(stderr, discovery_range, peers, named_range, named_peers):
    # Named: the line with the inherited value. Not named: no such line at all,
    # whatever the value (an unset one has no value to look for).
    for prefix, value, named in (
            ('replacing inherited ROS_AUTOMATIC_DISCOVERY_RANGE=', discovery_range, named_range),
            ('unsetting inherited ROS_STATIC_PEERS=', peers, named_peers)):
        if named:
            assert f'{prefix}{value}' in stderr, stderr
        else:
            assert prefix not in stderr, stderr


@pytest.mark.parametrize('discovery_range, peers, named_range, named_peers', DISCOVERY_CASES)
def test_simulator_env_sets_the_discovery_range(tmp_path, discovery_range, peers,
                                                named_range, named_peers):
    path = SCRIPTS_DIR / 'simulator_env.bash'
    stub = tmp_path / 'ros2'
    stub.write_text('#!/bin/sh\nexit 0\n')
    stub.chmod(0o755)
    environment = discovery_environment(
        dict(os.environ, PATH=f"{tmp_path}{os.pathsep}{os.environ['PATH']}"),
        discovery_range, peers)
    result = subprocess.run(
        ['bash', '-c', f'source "{path}" && echo "range=$ROS_AUTOMATIC_DISCOVERY_RANGE" && '
                       'echo "peers=${ROS_STATIC_PEERS-unset}"'],
        capture_output=True, text=True, env=environment, check=True)
    assert 'range=SUBNET' in result.stdout
    assert 'peers=unset' in result.stdout
    assert_discovery_named(result.stderr, discovery_range, peers, named_range, named_peers)


# simulator.bash against a stub ros2 on PATH (ben_project11#35,
# ben_project11#36): no ROS process starts. The stub launch records its
# environment and its ignored signals.

STUB_ROS2 = """#!/bin/bash
case "$1" in
  pkg)
    [ "$3" = "${STUB_MISSING:-}" ] && exit 1
    if [ -n "${STUB_PKG_WAITS:-}" ] && [ "$3" = rmw_cyclonedds_cpp ]; then
      # Hold the first package check until the test has sent its signal, so
      # the signal arrives before the launch.
      echo $$ > "$STUB_DIR/pkg_ready"
      for _ in $(seq 200); do
        [ -e "$STUB_DIR/pkg_go" ] && break
        sleep 0.05
      done
    fi
    echo "$STUB_DIR/prefix" ;;
  launch)
    printf '%s\n' "$@" > "$STUB_DIR/launch_args"
    grep SigIgn /proc/self/status > "$STUB_DIR/launch_sigign"
    echo "rmw=$RMW_IMPLEMENTATION" > "$STUB_DIR/launch_env"
    echo "uri=$CYCLONEDDS_URI" >> "$STUB_DIR/launch_env"
    echo "range=${ROS_AUTOMATIC_DISCOVERY_RANGE-unset}" >> "$STUB_DIR/launch_env"
    echo "peers=${ROS_STATIC_PEERS-unset}" >> "$STUB_DIR/launch_env"
    if [ -n "${STUB_LAUNCH_WAITS:-}" ]; then
      # Record the first signal and exit 7, as launch exits on its own.
      trap 'echo INT > "$STUB_DIR/launch_got"; exit 7' INT
      trap 'echo TERM > "$STUB_DIR/launch_got"; exit 7' TERM
      echo $$ > "$STUB_DIR/launch_ready"
      while :; do sleep 0.1; done
    fi
    exit "${STUB_LAUNCH_STATUS:-0}" ;;
esac
"""


def write_stub(path, text):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text)
    path.chmod(0o755)


def stub_environment(tmp_path, **extra):
    bin_dir = tmp_path / 'bin'
    write_stub(bin_dir / 'ros2', STUB_ROS2)
    # The script's private marker directory goes in TMPDIR: see temp_dirs_left.
    (tmp_path / 'tmpdir').mkdir(exist_ok=True)
    environment = dict(os.environ, PATH=f"{bin_dir}{os.pathsep}{os.environ['PATH']}",
                       STUB_DIR=str(tmp_path), TMPDIR=str(tmp_path / 'tmpdir'))
    for name in ('CYCLONEDDS_URI', 'ROS_AUTOMATIC_DISCOVERY_RANGE', 'ROS_STATIC_PEERS'):
        environment.pop(name, None)
    environment.update(extra)
    return environment


def start_simulator(environment, args=()):
    # SIGINT and SIGQUIT at their defaults, whatever the test runner set.
    def defaults():
        signal.signal(signal.SIGINT, signal.SIG_DFL)
        signal.signal(signal.SIGQUIT, signal.SIG_DFL)
    return subprocess.Popen(
        ['bash', str(SCRIPTS_DIR / 'simulator.bash'), *args],
        env=environment, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
        text=True, preexec_fn=defaults)


def temp_dirs_left(tmp_path):
    # What simulator.bash left of its marker directory: nothing, on every exit.
    return sorted(p.name for p in (tmp_path / 'tmpdir').iterdir())


def wait_for(path, timeout=10.0):
    deadline = time.monotonic() + timeout
    while not path.exists() or not path.read_text().strip():
        assert time.monotonic() < deadline, f'{path} not written'
        time.sleep(0.05)
    return path.read_text().strip()


@pytest.mark.parametrize('package', ['rmw_cyclonedds_cpp', 'marine_simulation'])
def test_simulator_needs_its_packages(tmp_path, package):
    process = start_simulator(stub_environment(tmp_path, STUB_MISSING=package))
    _, stderr = process.communicate(timeout=30)
    assert process.returncode == 2, stderr
    assert f'package {package} not found' in stderr
    assert not (tmp_path / 'launch_env').exists()
    assert temp_dirs_left(tmp_path) == []


@pytest.mark.parametrize('inherited', [None, '/stub/uri.xml'])
def test_simulator_runs_the_launch_on_cyclone(tmp_path, inherited):
    extra = {'RMW_IMPLEMENTATION': 'rmw_fastrtps_cpp'}
    if inherited:
        extra['CYCLONEDDS_URI'] = inherited
    process = start_simulator(stub_environment(tmp_path, **extra))
    stdout, stderr = process.communicate(timeout=30)
    assert process.returncode == 0, stdout + stderr
    lines = (tmp_path / 'launch_env').read_text().splitlines()
    assert lines == ['rmw=rmw_cyclonedds_cpp', f'uri={SIM_URI}',
                     'range=SUBNET', 'peers=unset']
    assert 'simulator: RMW_IMPLEMENTATION=rmw_cyclonedds_cpp (was rmw_fastrtps_cpp)' in stdout
    # The stub answers `ros2 pkg prefix` with $STUB_DIR/prefix.
    join = (f'other shells join with: source '
            f'"{tmp_path}/prefix/lib/marine_simulation/simulator_env.bash"')
    assert join in stdout, stdout
    assert ('replacing inherited CYCLONEDDS_URI' in stderr) == bool(inherited)
    assert temp_dirs_left(tmp_path) == []


@pytest.mark.parametrize('discovery_range, peers, named_range, named_peers', DISCOVERY_CASES)
def test_simulator_sets_the_discovery_range(tmp_path, discovery_range, peers,
                                            named_range, named_peers):
    environment = discovery_environment(stub_environment(tmp_path), discovery_range, peers)
    process = start_simulator(environment)
    stdout, stderr = process.communicate(timeout=30)
    assert process.returncode == 0, stdout + stderr
    lines = (tmp_path / 'launch_env').read_text().splitlines()
    assert lines[2:] == ['range=SUBNET', 'peers=unset']
    assert_discovery_named(stderr, discovery_range, peers, named_range, named_peers)


@pytest.mark.parametrize('args', [[], ['use_sim_time:=true', 'name:=a b', '', '--debug']])
def test_simulator_launches_simulator_launch_py_with_its_arguments(tmp_path, args):
    # Exactly `ros2 launch marine_simulation simulator_launch.py "$@"`: the
    # arguments unchanged, one per line (spaces and an empty one kept).
    process = start_simulator(stub_environment(tmp_path), args)
    stdout, stderr = process.communicate(timeout=30)
    assert process.returncode == 0, stdout + stderr
    recorded = (tmp_path / 'launch_args').read_text().split('\n')[:-1]
    assert recorded == ['launch', 'marine_simulation', 'simulator_launch.py', *args]


def test_simulator_returns_the_launch_status(tmp_path):
    process = start_simulator(stub_environment(tmp_path, STUB_LAUNCH_STATUS='5'))
    _, stderr = process.communicate(timeout=30)
    assert process.returncode == 5, stderr


@pytest.mark.parametrize('signum, forwarded', [
    (signal.SIGINT, 'INT'), (signal.SIGTERM, 'TERM'), (signal.SIGHUP, 'TERM')])
def test_simulator_forwards_signals_to_the_launch(tmp_path, signum, forwarded):
    process = start_simulator(stub_environment(tmp_path, STUB_LAUNCH_WAITS='1'))
    wait_for(tmp_path / 'launch_ready')
    process.send_signal(signum)
    _, stderr = process.communicate(timeout=20)
    assert (tmp_path / 'launch_got').read_text().strip() == forwarded
    assert process.returncode == 7, stderr   # the launch's own status
    assert temp_dirs_left(tmp_path) == []


@pytest.mark.parametrize('signum, status', [
    (signal.SIGINT, 130), (signal.SIGTERM, 143), (signal.SIGHUP, 129)])
def test_simulator_ends_on_a_signal_before_the_launch(tmp_path, signum, status):
    process = start_simulator(stub_environment(tmp_path, STUB_PKG_WAITS='1'))
    wait_for(tmp_path / 'pkg_ready')
    process.send_signal(signum)
    # bash takes the signal now and runs its trap once the package check
    # returns, which the stub holds until this file exists.
    (tmp_path / 'pkg_go').write_text('go\n')
    _, stderr = process.communicate(timeout=20)
    assert process.returncode == status, stderr
    assert not (tmp_path / 'launch_env').exists()
    assert temp_dirs_left(tmp_path) == []


SIGNAL_FUNCTIONS = ['end', 'job_is_this_script', 'forward', 'on_signal']


def script_functions():
    # Shell code that defines the script's own signal functions, as it has them.
    script = SCRIPTS_DIR / 'simulator.bash'
    return ''.join(f'eval "$(sed -n \'/^{name}() {{/,/^}}/p\' "{script}")"\n'
                   for name in SIGNAL_FUNCTIONS)


def test_simulator_forwards_int_as_term_until_the_job_execs(tmp_path):
    # While the job is still the script's bash (a subshell, the same command
    # line), INT goes as TERM; once it has exec'ed, INT goes as INT. kill only
    # records here; both jobs are then killed.
    program = (
        script_functions()
        + f'kill() {{ echo "$*" >> "{tmp_path}/kills"; }}\n'
        '( while :; do sleep 0.1; done ) &\n'
        'launch_pid=$! && subshell=$!\n'
        'forward INT && forward TERM\n'
        'sleep 30 &\n'
        'launch_pid=$! && execed=$!\n'
        'for _ in $(seq 200); do\n'
        '  read -r -d "" arg0 < "/proc/$execed/cmdline" && [ "$arg0" = sleep ] && break\n'
        '  sleep 0.05\n'
        'done\n'
        'forward INT\n'
        'builtin kill -KILL "$subshell" "$execed"; wait\n'
        'echo "$subshell $execed"\n')
    result = subprocess.run(['bash', '-c', program], capture_output=True, text=True,
                            timeout=30)
    subshell, execed = result.stdout.split()
    assert (tmp_path / 'kills').read_text().splitlines() == [
        f'-TERM {subshell}', f'-TERM {subshell}', f'-INT {execed}']


def launch_block_with_a_held_signal(tmp_path, received):
    # Runs the script's own signal functions and its own launch block (from
    # `launching=1` to the forward of a held signal) with a stub ros2, as if
    # `received` arrived after `launching=1` and before the job's pid was
    # known: on_signal holds it and writes the marker, the job reads the
    # marker and exits without running launch, and the held-signal line
    # forwards it. forward is wrapped to record what that line passes it.
    script = SCRIPTS_DIR / 'simulator.bash'
    environment = stub_environment(tmp_path)
    (tmp_path / 'signal_dir').mkdir()
    program = (
        script_functions()
        + f'block="$(sed -n \'/^launching=1$/,/^\\[ -n "\\$pending" \\]/p\' "{script}")"\n'
        'case "$block" in *\'&& forward "$pending"\'*) ;; *) exit 99 ;; esac\n'
        f'signal_dir="{tmp_path}/signal_dir"\n'
        'eval "real_$(declare -f forward)"\n'
        f'forward() {{ echo "forward $* $launch_pid" >> "{tmp_path}/forwards"; '
        'real_forward "$@"; }\n'
        'launch_pid="" launching=1 pending=""\n'
        f'on_signal {received} 130\n'
        'eval "$block"\n'
        'wait "$launch_pid"\n'
        'echo "status=$? pid=$launch_pid pending=$pending"\n')
    result = subprocess.run(['bash', '-c', program], capture_output=True, text=True,
                            env=environment, timeout=30)
    assert result.returncode == 0, result.stdout + result.stderr
    return dict(f.split('=', 1) for f in result.stdout.split())


# A held INT is forwarded as TERM to the job's bash, which can end it (143)
# between its trap reset and its marker check.
@pytest.mark.parametrize('received, statuses', [('INT', {'130', '143'}), ('TERM', {'143'})])
def test_simulator_ends_the_job_on_a_signal_held_during_the_start(tmp_path, received,
                                                                  statuses):
    fields = launch_block_with_a_held_signal(tmp_path, received)
    assert fields['pending'] == received
    assert (tmp_path / 'signal_dir' / 'signal').read_text().strip() == received
    # The held-signal line forwarded it to the job's pid...
    assert (tmp_path / 'forwards').read_text().splitlines() == [
        f'forward {received} {fields["pid"]}']
    # ...and the job, having read the marker, never ran launch.
    assert fields['status'] in statuses
    assert not (tmp_path / 'launch_env').exists()


def ignored_signals(path):
    # The SigIgn line of /proc/<pid>/status: a hex mask, bit n-1 for signal n.
    # The stub reads grep's own (/proc/self), not its own: bash ignores
    # QUIT in itself and restores it in what it execs, so the stub's $$ would
    # show QUIT ignored whatever it was given; grep shows what it inherited,
    # as ros2 launch would.
    mask = int(path.read_text().split()[1], 16)
    return {signum for signum in (signal.SIGINT, signal.SIGQUIT)
            if mask & (1 << (signum - 1))}


def test_simulator_launch_keeps_int_and_quit(tmp_path):
    process = start_simulator(stub_environment(tmp_path))
    stdout, stderr = process.communicate(timeout=30)
    assert process.returncode == 0, stdout + stderr
    assert ignored_signals(tmp_path / 'launch_sigign') == set()
