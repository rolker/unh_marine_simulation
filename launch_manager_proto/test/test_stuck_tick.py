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
A manager whose tick blocks forever still ends, and takes its groups with it.

Seen 2026-10-22 (pid 100686): the tick sat in rclpy ``destroy_client`` inside Fast DDS during
the stop, and neither ctrl-c, nor closing the terminal, nor SIGTERM ended the manager; only
SIGKILL did. ``fixtures/stuck_manager.py`` blocks the tick on cue, holding the GIL as that C
call does (``gil``) or not (``nogil``), with the watchdog limits shortened to seconds.
"""

import os
import pty
import signal
import subprocess
import sys
import time

import pytest
from test_launch_manager import FIXTURES, Harness, ros, Watcher  # noqa: F401  ros: autouse

STALL_S = 3.0
FREEZE_S = 4.0
# what any end may take here: the freeze or the stall, then TEARDOWN_GRACE_S at the most
BOUND_S = 60.0
FREEZE_STATUS = 1          # faulthandler's own exit status
GUARD_STATUS = 3


class StuckHarness(Harness):
    """The harness of test_launch_manager, running the manager with a tick that blocks."""

    def __init__(self, tmp_path, token, mode, where='trigger', **kwargs):
        super().__init__(tmp_path, token, **kwargs)
        self.trigger = tmp_path / 'block-now'
        self.command = [sys.executable, os.path.join(FIXTURES, 'stuck_manager.py'), mode,
                        'forget' if where == 'forget' else str(self.trigger),
                        str(self.config)]
        self.env['LMP_TICK_STALL_S'] = str(STALL_S)
        self.env['LMP_FREEZE_LIMIT_S'] = str(FREEZE_S)

    def start(self, stdout=None):
        self.proc = subprocess.Popen(
            self.command, env=self.env, stdout=stdout or open(self.log, 'w'),
            stderr=subprocess.STDOUT, start_new_session=True)

    def wait_for_text(self, text, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if text in self.text():
                return True
            time.sleep(0.2)
        return False

    def ended_within(self, seconds):
        try:
            self.proc.wait(timeout=seconds)
            return True
        except subprocess.TimeoutExpired:
            return False

    def no_leftovers_within(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if not self.leftovers():
                return True
            time.sleep(0.2)
        return False


def _ready(harness, watcher):
    return watcher.wait(lambda s: watcher.group('closer')['state'] == 'READY', 90)


@pytest.mark.parametrize('mode', ['gil', 'nogil'])
def test_a_tick_stuck_during_the_stop_still_ends_the_manager(tmp_path, mode):
    """The 2026-10-22 hang: the map window closes, the tick blocks forgetting the clients."""
    token = 'st' + mode[0]
    harness = StuckHarness(tmp_path, token, mode, where='forget', closer_seconds=6)
    watcher = Watcher('lmp_' + token)
    try:
        harness.start()
        assert _ready(harness, watcher), harness.text()
        assert harness.wait_for_text('the tick blocks now', 60), harness.text()
        assert harness.ended_within(BOUND_S), harness.text()
        text = harness.text()
        if mode == 'gil':
            # no Python ran: faulthandler's thread printed the stacks and ended it
            assert harness.proc.returncode == FREEZE_STATUS, text
            assert 'Timeout (0:00:04)!' in text and 'stuck_manager.py' in text
        else:
            assert harness.proc.returncode == GUARD_STATUS, text
            assert 'it is stuck' in text and 'shutting the launch down' in text
        assert harness.no_leftovers_within(20), text
    finally:
        watcher.close()
        harness.cleanup()


@pytest.mark.parametrize('signum', [signal.SIGINT, signal.SIGTERM, signal.SIGHUP],
                         ids=['SIGINT', 'SIGTERM', 'SIGHUP'])
@pytest.mark.parametrize('mode', ['gil', 'nogil'])
def test_each_signal_ends_a_manager_whose_tick_is_stuck_while_the_demo_runs(
        tmp_path, mode, signum):
    token = 'ss%s%d' % (mode[0], signum)
    harness = StuckHarness(tmp_path, token, mode, closer_seconds=600)
    watcher = Watcher('lmp_' + token)
    try:
        harness.start()
        assert _ready(harness, watcher), harness.text()
        assert len(harness.leftovers()) == 3
        harness.trigger.touch()
        assert harness.wait_for_text('the tick blocks now', 20), harness.text()
        if mode == 'nogil':
            # a stall while the demo runs ends nothing: it is reported and the groups stay
            assert harness.wait_for_text('keep running', 20), harness.text()
            time.sleep(2.0)
            assert harness.proc.poll() is None and len(harness.leftovers()) == 3
        sent = time.monotonic()
        os.kill(harness.proc.pid, signum)
        assert harness.ended_within(BOUND_S), harness.text()
        assert time.monotonic() - sent < BOUND_S
        assert harness.proc.returncode == (FREEZE_STATUS if mode == 'gil' else GUARD_STATUS), \
            harness.text()
        assert harness.no_leftovers_within(20), harness.text()
    finally:
        watcher.close()
        harness.cleanup()


@pytest.mark.parametrize('mode', ['gil', 'nogil'])
def test_a_closed_terminal_does_not_keep_a_stuck_manager_alive(tmp_path, mode):
    """Its stdout and stderr are a pty whose terminal is gone: every write answers EIO."""
    token = 'sc' + mode[0]
    harness = StuckHarness(tmp_path, token, mode, closer_seconds=600)
    watcher = Watcher('lmp_' + token)
    master, slave = pty.openpty()
    try:
        harness.start(stdout=slave)
        os.close(slave)
        slave = None
        assert _ready(harness, watcher)
        os.close(master)                        # the terminal window is closed
        master = None
        harness.trigger.touch()
        time.sleep(1.0)
        time.sleep(1.5)
        assert harness.proc.poll() is None      # stuck, not ended by the closed terminal
        os.kill(harness.proc.pid, signal.SIGHUP)
        assert harness.ended_within(BOUND_S)
        assert harness.proc.returncode == (FREEZE_STATUS if mode == 'gil' else GUARD_STATUS)
        assert harness.no_leftovers_within(20)
    finally:
        for fd in (master, slave):
            if fd is not None:
                os.close(fd)
        watcher.close()
        harness.cleanup()


def test_a_manager_killed_outright_takes_its_groups_with_it(tmp_path):
    """SIGKILL leaves no stack and runs no handler: the reaper still stops the groups."""
    harness = Harness(tmp_path, 'sk', closer_seconds=600)
    watcher = Watcher('lmp_sk')
    try:
        harness.start()
        assert _ready(harness, watcher), harness.text()
        assert len(harness.leftovers()) == 3
        os.kill(harness.proc.pid, signal.SIGKILL)
        harness.proc.wait(timeout=10)
        end = time.monotonic() + 20
        while harness.leftovers() and time.monotonic() < end:
            time.sleep(0.2)
        assert harness.leftovers() == [], harness.text()
    finally:
        watcher.close()
        harness.cleanup()
