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

"""The reaper: what a manager's groups leave running is stopped once the manager is gone."""

import os
import secrets
import signal
import subprocess
import sys
import time

from launch_manager_proto import manager
from launch_manager_proto import reaper

IGNORES_INT = ('import signal, time; signal.signal(signal.SIGINT, signal.SIG_IGN); '
               'time.sleep(600)')


def _tag():
    return '%s=test-%s' % (manager.INSTANCE_ENV, secrets.token_hex(4))


def _spawn(code, tag=None):
    env = dict(os.environ)
    if tag:
        name, value = tag.split('=', 1)
        env[name] = value
    return subprocess.Popen([sys.executable, '-c', code], env=env)


def _gone(proc, timeout):
    try:
        proc.wait(timeout=timeout)
        return True
    except subprocess.TimeoutExpired:
        return False


def _reaper(tag):
    return subprocess.Popen([sys.executable, '-I', reaper.__file__, tag],
                            stdin=subprocess.PIPE, stderr=subprocess.PIPE, text=True)


def test_tagged_matches_the_whole_assignment_only():
    tag = _tag()
    mine = _spawn('import time; time.sleep(600)', tag)
    longer = _spawn('import time; time.sleep(600)', tag + '0')
    try:
        end = time.monotonic() + 10
        while mine.pid not in reaper.tagged(tag.encode()) and time.monotonic() < end:
            time.sleep(0.05)
        assert reaper.tagged(tag.encode()) == [mine.pid]
    finally:
        for proc in (mine, longer):
            proc.kill()
            proc.wait()


def test_the_end_of_the_manager_stops_its_leftovers_and_nothing_else():
    tag = _tag()
    plain = _spawn('import time; time.sleep(600)', tag)
    stubborn = _spawn(IGNORES_INT, tag)
    other = _spawn('import time; time.sleep(600)', _tag())     # another manager's process
    stranger = _spawn('import time; time.sleep(600)')
    watcher = _reaper(tag)
    try:
        time.sleep(0.5)
        assert watcher.poll() is None
        watcher.stdin.close()                    # the manager is gone
        assert _gone(plain, 10) and _gone(stubborn, 15)
        assert stubborn.returncode == -signal.SIGTERM
        assert watcher.wait(timeout=20) == 0
        assert 'stopped 2 process(es)' in watcher.stderr.read()
        assert other.poll() is None and stranger.poll() is None
    finally:
        for proc in (plain, stubborn, other, stranger, watcher):
            if proc.poll() is None:
                proc.kill()
            proc.wait()


def test_the_signals_that_end_the_manager_do_not_end_the_reaper():
    tag = _tag()
    leftover = _spawn('import time; time.sleep(600)', tag)
    watcher = _reaper(tag)
    try:
        time.sleep(0.5)
        for signum in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            watcher.send_signal(signum)
        time.sleep(0.5)
        assert watcher.poll() is None
        watcher.stdin.close()
        assert _gone(leftover, 10)
        assert watcher.wait(timeout=20) == 0
    finally:
        for proc in (leftover, watcher):
            if proc.poll() is None:
                proc.kill()
            proc.wait()


def test_reap_escalates_in_launchs_order_and_stops_when_nothing_is_left():
    sent = []
    alive = {7: 2}                               # pid 7 survives two signals

    def find(tag):
        return [p for p, lives in alive.items() if lives > 0]

    def kill(pid, sig):
        sent.append(sig)
        alive[pid] -= 1

    original = reaper.os.kill
    reaper.os.kill = kill
    try:
        assert reaper.reap(b'X=1', find=find, sleep=lambda s: None,
                           patience=((signal.SIGINT, 0.05), (signal.SIGTERM, 0.05),
                                     (signal.SIGKILL, 0.05))) == [7]
    finally:
        reaper.os.kill = original
    assert sent == [signal.SIGINT, signal.SIGTERM]


def test_a_bad_command_line_is_refused():
    assert reaper.main(['reaper.py']) == 2
    assert reaper.main(['reaper.py', 'no-equals']) == 2


def test_the_groups_carry_the_instance_tag(monkeypatch):
    from launch_manager_proto.config import GroupSpec
    monkeypatch.setattr(manager, 'launch_file_path', lambda package, file: '/x.py')
    description = manager.group_description(GroupSpec(name='g', package='p', file='f'), 'i-1')
    group = description.entities[0]
    names = [(a.name, a.value) for a in group._GroupAction__actions
             if type(a).__name__ == 'SetEnvironmentVariable']
    assert names and all(len(n) == 1 and len(v) == 1 for n, v in names)
    texts = {n[0].text: v[0].text for n, v in names}
    assert texts == {manager.GROUP_ENV: 'g', manager.INSTANCE_ENV: 'i-1'}
