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

"""The exit guard and the second-signal hard exit of ``launch_manager_proto.manager``."""

import threading
import time

from launch_manager_proto import manager


class _Fake:
    """Record hard exits, stack dumps and log lines."""

    def __init__(self):
        self.exits = []
        self.dumps = 0
        self.logs = []
        self.exited = threading.Event()

    def hard_exit(self, code):
        self.exits.append(code)
        self.exited.set()

    def dump(self):
        self.dumps += 1


def _guard(fake):
    return manager.ExitGuard(hard_exit=fake.hard_exit, dump=fake.dump, log=fake.logs.append)


def test_an_armed_guard_ends_the_process_after_the_grace_with_the_stacks():
    fake = _Fake()
    guard = _guard(fake)
    guard.arm(0.2, 'within 0.2 s of the test')
    assert guard.armed
    assert fake.exited.wait(5.0)
    assert fake.exits == [manager.EXIT_GUARD_STATUS]
    assert fake.dumps == 1
    assert fake.logs and 'within 0.2 s of the test' in fake.logs[0]
    assert not guard.armed


def test_a_disarmed_guard_does_nothing():
    fake = _Fake()
    guard = _guard(fake)
    guard.arm(0.2, 'never')
    guard.disarm()
    assert not guard.armed
    assert not fake.exited.wait(0.5)
    assert fake.exits == []


def test_re_arming_restarts_the_deadline_with_the_new_reason():
    fake = _Fake()
    guard = _guard(fake)
    guard.arm(0.3, 'first')
    time.sleep(0.15)
    guard.arm(0.3, 'second')
    time.sleep(0.2)
    assert fake.exits == []                      # the first deadline no longer counts
    assert fake.exited.wait(5.0)
    assert 'second' in fake.logs[0]


def test_arming_from_a_signal_handler_while_the_lock_is_held_does_not_deadlock():
    """A signal handler runs on the main thread, which may be inside arm() or disarm()."""
    fake = _Fake()
    guard = _guard(fake)
    done = threading.Event()

    def interrupted_disarm():
        with guard._lock:                        # the main thread, inside disarm()
            guard.arm(30.0, 'within 30 s of SIGTERM')   # the handler re-enters
        done.set()

    worker = threading.Thread(target=interrupted_disarm, daemon=True)
    worker.start()
    assert done.wait(5.0)
    assert guard.armed
    guard.disarm()


def test_a_failing_dump_still_ends_the_process():
    fake = _Fake()

    def bad_dump():
        raise RuntimeError('no stderr')

    guard = manager.ExitGuard(hard_exit=fake.hard_exit, dump=bad_dump, log=fake.logs.append)
    guard.arm(0.1, 'x')
    assert fake.exited.wait(5.0)
    assert fake.exits == [manager.EXIT_GUARD_STATUS]


def test_a_closed_terminal_does_not_keep_the_guard_from_ending_the_process(monkeypatch):
    """The log, the dump and the flush all fail, as on a pty that is gone (EIO)."""
    fake = _Fake()

    class _GoneTerminal:

        def write(self, text):
            raise OSError(5, 'Input/output error')

        def flush(self):
            raise OSError(5, 'Input/output error')

    def broken(*args):
        raise OSError(5, 'Input/output error')

    monkeypatch.setattr(manager.sys, 'stderr', _GoneTerminal())
    guard = manager.ExitGuard(hard_exit=fake.hard_exit, dump=broken, log=broken)
    guard.arm(0.1, 'x')
    assert fake.exited.wait(5.0)
    assert fake.exits == [manager.EXIT_GUARD_STATUS]


class _Context:

    def __init__(self):
        self.events = []
        self.asyncio_loop = None

    def emit_event_sync(self, event):
        self.events.append(event)


class _Service:

    def __init__(self):
        self.context = _Context()


def test_the_first_signal_stops_and_arms_the_guard_the_second_ends_the_process():
    import signal
    fake = _Fake()
    guard = _guard(fake)
    service = _Service()
    handler = manager.make_signal_handler(service, guard, hard_exit=fake.hard_exit)
    handler(signal.SIGTERM, None)
    assert len(service.context.events) == 1
    assert 'SIGTERM' in service.context.events[0].reason
    assert guard.armed
    guard.disarm()
    assert fake.exits == []
    handler(signal.SIGTERM, None)
    assert fake.exits == [manager.EXIT_GUARD_STATUS]
    assert len(service.context.events) == 1       # not queued twice


def test_ctrl_c_arms_the_guard_and_queues_the_stop_only_before_the_loop_runs():
    import signal
    fake = _Fake()
    guard = _guard(fake)
    service = _Service()
    handler = manager.make_interrupt_handler(service, guard)
    handler(signal.SIGINT, None)
    assert guard.armed
    assert len(service.context.events) == 1 and 'SIGINT' in service.context.events[0].reason
    handler(signal.SIGINT, None)                # a second ctrl-c: nothing more, no hard exit
    assert len(service.context.events) == 1 and fake.exits == []
    guard.disarm()


def test_ctrl_c_while_the_loop_runs_leaves_the_stop_to_launch():
    import signal
    fake = _Fake()
    guard = _guard(fake)
    service = _Service()
    service.context.asyncio_loop = object()     # launch reads SIGINT from its wakeup fd
    manager.make_interrupt_handler(service, guard)(signal.SIGINT, None)
    assert guard.armed and service.context.events == []
    guard.disarm()


def test_the_guard_grace_covers_the_longest_orderly_teardown():
    # thread joins 5 s + leftover escalation 8 + 4 + 2 s + executor 5 s + spinner 5 s
    assert manager.TEARDOWN_GRACE_S > 5 + 8 + 4 + 2 + 5 + 5
