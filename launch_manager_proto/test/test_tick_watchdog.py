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

"""The tick watchdog of ``launch_manager_proto.manager`` on a fake clock, and ``core.ending``."""

import threading
import time

from fakes import FakeClock
from launch_manager_proto import manager
from launch_manager_proto import manager_core as mc
from test_manager_core import World


class _Guard:

    def __init__(self):
        self.armed = []

    def arm(self, grace, reason):
        self.armed.append((grace, reason))


class _Watch:
    """A watchdog on a fake clock, with everything it does recorded."""

    def __init__(self, ending=False, stall_limit=30.0):
        self.clock = FakeClock()
        self.guard = _Guard()
        self.logs = []
        self.dumps = 0
        self.stops = threading.Event()
        self.freezes = []
        self.cancels = 0
        self.ending = ending
        self.watchdog = manager.TickWatchdog(
            self.guard, self.stops.set, lambda: self.ending, stall_limit=stall_limit,
            freeze_limit=30.0, clock=self.clock, dump=self._dump, log=self.logs.append,
            freeze_arm=self.freezes.append, freeze_cancel=self._cancel)

    def _dump(self):
        self.dumps += 1

    def _cancel(self):
        self.cancels += 1

    def advance(self, seconds, check_every=1.0):
        """Let fake time pass, the watchdog looking every ``check_every`` seconds."""
        end = self.clock.now + seconds
        while self.clock.now < end:
            self.clock.now += check_every
            self.watchdog.check()


def test_hours_of_normal_ticks_never_fire_it():
    watch = _Watch()
    dog = watch.watchdog
    checks = 0
    for tick in range(10 * 3600 * 10):         # ten hours at 10 Hz
        dog.busy()
        watch.clock.now += 0.004
        dog.idle()
        watch.clock.now += 0.096
        if tick % 10 == 0:
            dog.check()
            checks += 1
    assert watch.logs == [] and watch.dumps == 0 and watch.guard.armed == []
    assert not watch.stops.is_set() and dog.stalls == 0
    assert len(watch.freezes) == checks          # the freeze deadline is kept pushed forward


def test_a_slow_tick_under_the_limit_is_not_a_stall():
    watch = _Watch(ending=True)
    watch.watchdog.busy()
    watch.advance(29.0)
    watch.watchdog.idle()
    watch.advance(5.0)
    assert watch.logs == [] and watch.dumps == 0 and not watch.stops.is_set()


def test_a_stuck_tick_while_the_demo_runs_is_reported_once_and_the_groups_keep_running():
    watch = _Watch(ending=False)
    watch.watchdog.busy()
    watch.advance(31.0)
    assert watch.dumps == 1 and watch.watchdog.stalls == 1
    assert 'stuck' in watch.logs[0] and 'keep running' in watch.logs[1]
    watch.advance(600.0)                          # ten more minutes of the same stall
    assert watch.dumps == 1 and len(watch.logs) == 2
    assert not watch.stops.is_set() and watch.guard.armed == []
    watch.watchdog.idle()
    watch.advance(1.0)
    assert 'returned' in watch.logs[-1]


def test_a_stop_that_becomes_due_during_a_stall_is_carried_out_by_the_watchdog():
    watch = _Watch(ending=False)
    watch.watchdog.busy()
    watch.advance(40.0)
    assert not watch.stops.is_set()
    watch.ending = True                           # the operator closed the map window
    watch.advance(1.0)
    assert watch.stops.wait(2.0)
    assert watch.guard.armed == [(manager.TEARDOWN_GRACE_S, watch.guard.armed[0][1])]
    assert watch.dumps == 1                       # the same stall, not reported again


def test_a_stuck_tick_during_the_stop_requests_the_shutdown_and_arms_the_guard():
    watch = _Watch(ending=True)
    watch.watchdog.busy()
    watch.advance(31.0)
    assert watch.stops.wait(2.0)
    assert watch.dumps == 1 and watch.watchdog.stopped_a_stuck_tick
    assert [grace for grace, _ in watch.guard.armed] == [manager.TEARDOWN_GRACE_S]
    watch.advance(60.0)
    assert len(watch.guard.armed) == 1            # asked once


def test_a_second_stall_after_a_recovery_is_reported_again():
    watch = _Watch(ending=False)
    watch.watchdog.busy()
    watch.advance(31.0)
    watch.watchdog.idle()
    watch.advance(2.0)
    watch.watchdog.busy()
    watch.advance(31.0)
    assert watch.dumps == 2 and watch.watchdog.stalls == 2


def test_an_ending_that_cannot_be_read_counts_as_not_ending():
    watch = _Watch()

    def broken():
        raise RuntimeError('changed under us')

    watch.watchdog._ending = broken
    watch.watchdog.busy()
    watch.advance(31.0)
    assert watch.dumps == 1 and not watch.stops.is_set()


def test_a_failing_log_or_dump_does_not_stop_the_watchdog():
    watch = _Watch(ending=True)

    def broken(*args):
        raise OSError(5, 'Input/output error')

    watch.watchdog._log = broken
    watch.watchdog._dump = broken
    watch.watchdog.busy()
    watch.advance(31.0)
    assert watch.stops.wait(2.0)


def test_start_arms_the_freeze_deadline_and_stop_drops_it():
    watch = _Watch()
    watch.watchdog.start()
    assert watch.freezes == [30.0]
    watch.watchdog.stop()
    assert watch.cancels == 1
    watch.watchdog.check()                        # a check after the stop arms nothing
    assert watch.freezes == [30.0]


def test_the_watchdog_thread_acts_on_a_real_stuck_callback():
    stops = threading.Event()
    guard = _Guard()
    dog = manager.TickWatchdog(guard, stops.set, lambda: True, stall_limit=0.3,
                               period=0.05, dump=lambda: None, log=lambda text: None,
                               freeze_arm=lambda s: None, freeze_cancel=lambda: None)
    dog.start()
    try:
        dog.busy()
        started = time.monotonic()
        assert stops.wait(5.0)
        assert 0.3 <= time.monotonic() - started < 3.0
    finally:
        dog.stop()


def test_the_stall_limit_is_far_above_a_tick_and_the_bounds_are_minutes_not_hours():
    assert manager.TICK_STALL_S >= 100 * manager.TICK_PERIOD
    assert manager.TICK_STALL_S + manager.TEARDOWN_GRACE_S <= 120
    assert manager.FREEZE_LIMIT_S <= manager.TEARDOWN_GRACE_S


def test_core_ending_is_true_once_every_group_is_to_stop_before_they_have():
    world = World()
    world.core.begin()
    world.run(1.0)
    assert not world.core.ending and world.state('boats') != mc.STOPPED
    world.core.handle_command({'request_id': 'r', 'type': 'SET_PROFILE', 'profile': 'none'})
    assert world.core.ending and not world.core.finished


def test_core_ending_follows_the_launch_shutting_down():
    world = World()
    world.core.begin()
    assert not world.core.ending
    world.core.on_shutdown()
    assert world.core.ending


def test_core_ending_is_false_when_the_manager_is_not_set_to_exit_or_is_held_open():
    import copy
    from test_manager_core import DATA
    data = copy.deepcopy(DATA)
    data['manager']['exit_when_all_stopped'] = False
    world = World(data=data)
    world.core.begin()
    world.core.handle_command({'request_id': 'r', 'type': 'SET_PROFILE', 'profile': 'none'})
    assert not world.core.ending
