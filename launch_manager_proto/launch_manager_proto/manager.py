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
The running manager: the core on an rclpy node, its groups on one shared LaunchService.

Threads: the main thread runs the single ``LaunchService`` (``asserts main thread``, one per
process, ``shutdown_when_idle=False`` so an idle manager is not shut down from under itself).
One rclpy executor thread runs everything else, single threaded, so the core needs no locks.
Process start/exit events arrive on the launch thread and cross to the executor thread through
a queue.

Each group is injected into the shared service with ``LaunchSession.from_service``. That is a
context manager whose exit shuts the whole shared service down, so the context of each group is
held open by a dedicated thread until the manager itself exits.
"""

from collections import deque
import faulthandler
import json
import os
import secrets
import signal
import subprocess
import sys
import threading
import time
from typing import Callable, Deque, Dict, List, Optional, Set, Tuple

from ament_index_python.packages import get_package_share_directory
import launch
from launch.actions import (GroupAction, IncludeLaunchDescription, RegisterEventHandler,
                            SetEnvironmentVariable)
from launch.event_handlers import OnProcessExit, OnProcessStart, OnShutdown
from launch.events.process import ShutdownProcess
from launch.events.process.process_matchers import matches_pid
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch_manager_proto import manager_core as mc
from launch_manager_proto.config import GroupSpec, launch_argument_text, ManagerSpec
from launch_manager_proto.lifecycle_core import LifecycleConverger
from launch_manager_proto.lifecycle_rclpy import discover_lifecycle_nodes, RclpyBackend
from launch_ros.events.lifecycle import ChangeState
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from ros2launch_session import LaunchSession
from std_msgs.msg import String

LOG = launch.logging.get_logger('launch_manager_proto')
GROUP_ENV = 'LAUNCH_MANAGER_GROUP'
# Unique to one manager process: what its reaper stops once it is gone (another manager on the
# same host, a test's for example, is never touched).
INSTANCE_ENV = 'LAUNCH_MANAGER_INSTANCE'
TICK_PERIOD = 0.1


class _GroupSession(LaunchSession):
    """
    ``LaunchSession.from_service`` without the output and process collectors.

    ``ros2launch_session`` wraps every injected description in handlers that keep every line
    of output of every process, and every process event, in lists that are never trimmed.
    That is right for a test that lives for minutes; a manager runs for days, and each start
    of each group would add another unbounded copy. The manager tracks what it needs itself.
    (A ``capture_output=False`` option belongs in ros2launch_session.)
    """

    def _wrap_launch_description(self, launch_description):
        return launch.LaunchDescription([
            IncludeLaunchDescription(
                launch.LaunchDescriptionSource(launch_description=launch_description))])


# How long the exit guard gives the rest of the manager once an exit is due: the launch
# loop's own end after every group has stopped (STOP_GRACE_S), and the teardown after the
# loop has ended (TEARDOWN_GRACE_S: thread joins of 5 s, the leftover escalation of up to
# 14 s, the executor and spinner of 5 s each, with margin).
STOP_GRACE_S = 20.0
TEARDOWN_GRACE_S = 45.0
EXIT_GUARD_STATUS = 3


class ExitGuard:
    """
    A deadline on the way out: the process ends within the grace, hung or not.

    Seen 2026-10-21: after every group had stopped (the nav2 containers had to be killed,
    launch logged the last SIGKILL) the manager neither logged "every group is stopped" nor
    exited, answered no SIGINT or SIGTERM for 11 minutes, and held the demo lock, so nothing
    could be restarted. A thread of the manager was spinning in Fast DDS on a shared-memory
    port file an earlier kill had left empty, and the main thread sat in a join behind it. A
    Python signal handler runs on the main thread only, so no signal could have ended it. The
    guard is a thread of its own: armed when the exit is due, it waits the grace, then prints
    every thread's stack (where it hung is the one thing worth knowing) and ends the process
    with ``os._exit``, which no lock or join can hold. Disarmed when the exit completes on its
    own, which is every run that is not stuck.
    """

    def __init__(self, hard_exit: Callable[[int], None] = os._exit,
                 dump: Callable[[], None] = None, log: Callable[[str], None] = None):
        self._hard_exit = hard_exit
        self._dump = dump or (lambda: faulthandler.dump_traceback(all_threads=True))
        self._log = log or LOG.error
        # reentrant: the signal handlers arm the guard on the main thread, which also arms
        # and disarms it at teardown, so a signal can arrive while this thread holds the lock
        self._lock = threading.RLock()
        self._timer: Optional[threading.Timer] = None
        self._reason = ''

    def arm(self, grace: float, reason: str) -> None:
        """Start (or restart) the deadline: ``grace`` seconds from now, named by ``reason``."""
        with self._lock:
            if self._timer is not None:
                self._timer.cancel()
            self._reason = reason
            self._timer = threading.Timer(grace, self._expire)
            self._timer.daemon = True
            self._timer.start()

    def disarm(self) -> None:
        with self._lock:
            if self._timer is not None:
                self._timer.cancel()
                self._timer = None

    @property
    def armed(self) -> bool:
        with self._lock:
            return self._timer is not None and self._timer.is_alive()

    def _expire(self) -> None:
        # Nothing before the exit may stop it: the log and the dump write to stderr, which
        # can be a terminal that was closed (a pty that is gone answers EIO).
        try:
            for step in (lambda: self._log('the manager did not exit %s; ending it now '
                                           "(every thread's stack follows)" % self._reason),
                         self._dump, sys.stderr.flush):
                try:
                    step()
                except BaseException:  # noqa: B902  the exit is what matters
                    pass
        finally:
            self._hard_exit(EXIT_GUARD_STATUS)


# The tick watchdog. A tick does only non-blocking work and takes milliseconds; the longest
# legitimate one (a group with dozens of lifecycle nodes starting: one client created per
# service, graph queries over ~100 processes) stays well under a second even under load.
# TICK_STALL_S is 300 tick periods: no real tick comes near it, and it is shorter than an
# operator waits before giving up on a stop. FREEZE_LIMIT_S bounds a process in which no
# Python runs at all (a thread holding the GIL inside a C call); a running interpreter
# switches threads every few milliseconds, so this never happens to a working manager.
TICK_STALL_S = 30.0
FREEZE_LIMIT_S = 30.0
WATCH_PERIOD_S = 1.0


class TickWatchdog:
    """
    Watch the manager's executor callbacks (the tick) from a thread of its own.

    Seen 2026-10-22: the tick sat in Fast DDS (``destroy_client``) for over 28 minutes while
    every group was being stopped. The main thread waited for a shutdown that only the tick
    requests, nothing armed the exit guard, and no signal ended the process. Two layers:

    * A callback running longer than ``stall_limit`` is reported once, with every thread's
      stack. If the manager is ending (``ending()``: every group is to be stopped, or the
      launch is shutting down), the launch shutdown the tick would have requested is
      requested from here and the exit guard is armed, so the process ends within
      ``TEARDOWN_GRACE_S``. If it is not, the groups keep running: they are launch's, not
      the tick's, and a demo with a stuck manager is better than no demo. ctrl-c, closing
      the terminal or a ``kill`` still stops everything (the signal path needs no tick), and
      a stop that becomes due later in the same stall is acted on then.
    * A C call that holds the GIL stops every Python thread: this one, the exit guard's
      timer and every signal handler. rclpy's ``destroy_client`` most likely does (its
      binding releases nothing), which is why the process of 2026-10-22 answered neither
      ctrl-c, nor a closed terminal, nor SIGTERM, and its guard never fired.
      Only C keeps running then, so this thread keeps a ``faulthandler`` deadline of
      ``freeze_limit`` pushed forward on every check: when no Python has run for that
      long, faulthandler's own thread prints every stack and ends the process (status 1)
      without the GIL. The reaper (``reaper.py``) then stops what the groups left running.
    """

    def __init__(self, guard: Optional[ExitGuard], request_stop: Callable[[], None],
                 ending: Callable[[], bool], stall_limit: Optional[float] = None,
                 freeze_limit: Optional[float] = None, period: Optional[float] = None,
                 clock: Callable[[], float] = time.monotonic,
                 dump: Optional[Callable[[], None]] = None,
                 log: Optional[Callable[[str], None]] = None,
                 freeze_arm: Optional[Callable[[float], None]] = None,
                 freeze_cancel: Optional[Callable[[], None]] = None):
        self._guard = guard
        self._request_stop = request_stop
        self._ending = ending
        self.stall_limit = TICK_STALL_S if stall_limit is None else stall_limit
        self.freeze_limit = FREEZE_LIMIT_S if freeze_limit is None else freeze_limit
        self._period = WATCH_PERIOD_S if period is None else period
        self._clock = clock
        self._dump = dump or (lambda: faulthandler.dump_traceback(all_threads=True))
        self._log = log or LOG.error
        self._freeze_arm = freeze_arm or (
            lambda seconds: faulthandler.dump_traceback_later(seconds, exit=True))
        self._freeze_cancel = freeze_cancel or faulthandler.cancel_dump_traceback_later
        self._busy_since: Optional[float] = None
        self._reported: Optional[float] = None     # _busy_since of the stall reported
        self.stalls = 0
        self.stopped_a_stuck_tick = False
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None

    # called on the executor thread, around every callback: two assignments, no lock
    def busy(self) -> None:
        self._busy_since = self._clock()

    def idle(self) -> None:
        self._busy_since = None

    def start(self) -> None:
        self._freeze_arm(self.freeze_limit)
        self._thread = threading.Thread(target=self._run, name='tick-watchdog', daemon=True)
        self._thread.start()

    def stop(self) -> None:
        """Stop watching (the exit is complete) and drop the freeze deadline."""
        self._stop.set()
        if self._thread is not None and self._thread is not threading.current_thread():
            self._thread.join(timeout=2.0)
        self._freeze_cancel()

    def _run(self) -> None:
        while not self._stop.wait(self._period):
            try:
                self.check()
            except Exception:  # noqa: B902  the watchdog must outlive anything it reports
                pass

    def _say(self, text: str) -> None:
        try:
            self._log(text)
        except Exception:  # noqa: B902  stderr may be a closed terminal
            pass

    def _is_ending(self) -> bool:
        try:
            return bool(self._ending())
        except Exception:  # noqa: B902  read across threads; unknown means "not ending"
            return False

    def check(self) -> None:
        """One look at the tick (the thread calls this every period)."""
        if self._stop.is_set():
            return
        self._freeze_arm(self.freeze_limit)
        since = self._busy_since
        now = self._clock()
        if self._reported is not None and since != self._reported:
            self._say('the stuck manager callback returned (it ran for at least %.0f s)'
                      % (now - self._reported - self._period))
            self._reported = None
        if since is None or now - since < self.stall_limit:
            return
        ending = self._is_ending()
        if self._reported != since:
            self._reported = since
            self.stalls += 1
            self._say("the manager's tick has been running for %.0f s (limit %.0f s): it is "
                      "stuck; every thread's stack follows" % (now - since, self.stall_limit))
            try:
                self._dump()
            except Exception:  # noqa: B902
                pass
            if not ending:
                self._say('no stop is due, so the groups keep running without their manager '
                          '(no status, no commands); ctrl-c or closing this window still '
                          'stops everything')
        if ending and not self.stopped_a_stuck_tick:
            self.stopped_a_stuck_tick = True
            self._say('a stop is due and the tick that would finish it is stuck: shutting '
                      'the launch down from the watchdog; the process ends within %.0f s'
                      % TEARDOWN_GRACE_S)
            if self._guard is not None:
                self._guard.arm(TEARDOWN_GRACE_S, 'within %.0f s of a stuck tick during the '
                                'stop' % TEARDOWN_GRACE_S)
            threading.Thread(target=self._request_stop, name='stuck-tick-stop',
                             daemon=True).start()


def shutdown_if_running(service: launch.LaunchService) -> bool:
    """
    Shut the launch service down; return False (and do nothing) if its loop is not running yet.

    ``LaunchService.shutdown()`` silently does nothing before ``run()`` has started its loop,
    so a caller that needs the shutdown to have taken effect has to ask.
    """
    if service.context.asyncio_loop is None:
        return False
    service.shutdown()
    return True


def _has_group_tag(pid: int, group: str) -> bool:
    """Return whether ``pid`` still carries exactly the tag of the group it was attributed to."""
    wanted = ('%s=%s' % (GROUP_ENV, group)).encode()
    try:
        with open('/proc/%d/environ' % pid, 'rb') as f:
            return wanted in f.read().split(b'\0')
    except OSError:
        return False


def make_signal_handler(service: launch.LaunchService, guard: Optional[ExitGuard] = None,
                        hard_exit: Callable[[int], None] = os._exit):
    """
    Return a signal handler that asks the launch service to shut down, without taking a lock.

    The first signal queues the ``Shutdown`` and arms ``guard`` (the orderly stop then has
    ``TEARDOWN_GRACE_S``); a second one ends the process at once, as a second ctrl-c does in
    launch. Both only run when the main thread gets to run Python again, which is why the
    guard, a thread, is what a stuck main thread is ended by.

    It runs on the main thread, which is also the launch loop's thread. ``shutdown()`` holds a
    lock while it waits for that loop, so a handler that called it could deadlock against the
    manager thread doing the same; queueing the ``Shutdown`` event directly cannot. It also
    works before the loop has started: the event waits in the queue and ends the run at once.
    """
    seen = []

    def handler(signum, frame):
        name = signal.Signals(signum).name
        if seen:
            LOG.error('second signal (%s) during the stop: ending the manager now' % name)
            hard_exit(EXIT_GUARD_STATUS)
            return
        seen.append(name)
        if guard is not None:
            guard.arm(TEARDOWN_GRACE_S, 'within %.0f s of %s' % (TEARDOWN_GRACE_S, name))
        service.context.emit_event_sync(launch.events.Shutdown(
            reason='signal %s' % name, due_to_sigint=False))
    return handler


def make_interrupt_handler(service: launch.LaunchService, guard: Optional[ExitGuard] = None):
    """
    Return the SIGINT handler: ctrl-c arms ``guard``; launch's own handler does the stop.

    launch reads SIGINT from the signal wakeup fd on its loop, whatever the Python-level
    handler is, and shuts down (a second ctrl-c it ignores; so does this handler, so a
    second ctrl-c does not orphan the groups the first one is stopping). Without this
    handler ctrl-c never armed the guard: Python's default raises ``KeyboardInterrupt``,
    which ``LaunchService.run`` swallows. Before the loop runs nobody reads the wakeup fd,
    so then the ``Shutdown`` is queued here, as ``make_signal_handler`` does, and ends the
    run as soon as it starts.
    """
    seen = []

    def handler(signum, frame):
        if seen:
            return
        seen.append(signum)
        if guard is not None:
            guard.arm(TEARDOWN_GRACE_S, 'within %.0f s of SIGINT' % TEARDOWN_GRACE_S)
        if service.context.asyncio_loop is None:
            service.context.emit_event_sync(launch.events.Shutdown(
                reason='signal SIGINT', due_to_sigint=False))
    return handler


def _is_running(pid: int) -> bool:
    """Return whether ``pid`` is still a live process (a child that exited is reaped)."""
    try:
        done, _ = os.waitpid(pid, os.WNOHANG)
        return done == 0
    except ChildProcessError:
        pass            # not our child, or already reaped
    try:
        os.kill(pid, 0)
    except ProcessLookupError:
        return False
    except PermissionError:
        return True
    return True


def will_respawn(action) -> bool:
    """
    Return whether ``launch`` is about to restart the process of this action.

    ``respawn=True`` processes come back as new processes of the same
    node name, in ``unconfigured``; that is a repair for the convergence loop, not a failure
    of the group. launch exposes no public way to ask, so the private fields are read, and
    an action that lacks them is treated as not respawning (the safe, loud direction).
    """
    try:
        respawn = getattr(action, '_ExecuteLocal__respawn')
        limit = getattr(action, '_ExecuteLocal__respawn_max_retries')
        retries = getattr(action, '_ExecuteLocal__respawn_retries')
    except AttributeError:
        return False
    return respawn is True and (limit < 0 or retries < limit)


def launch_file_path(package: str, file: str) -> str:
    """Return the installed path of ``<package>/launch/<file>``; raise if it is not there."""
    path = os.path.join(get_package_share_directory(package), 'launch', file)
    if not os.path.isfile(path):
        raise FileNotFoundError('%s has no launch file %s' % (package, file))
    return path


def group_description(spec: GroupSpec, instance: str = '') -> launch.LaunchDescription:
    """
    Build the description injected for a group.

    The group's own environment tag is set in a scoped group, so every process the included
    launch file starts carries ``LAUNCH_MANAGER_GROUP=<name>`` and its start/exit events can be
    attributed without guessing from pids or names. ``instance`` (``LAUNCH_MANAGER_INSTANCE``)
    names the manager process, for its reaper.
    """
    arguments = {name: launch_argument_text(a.default) for name, a in spec.arguments.items()}
    include = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(
            launch_file_path(spec.package, spec.file) if spec.package else spec.file),
        launch_arguments=arguments.items())
    tags = [SetEnvironmentVariable(GROUP_ENV, spec.name)]
    if instance:
        tags.append(SetEnvironmentVariable(INSTANCE_ENV, instance))
    return launch.LaunchDescription([GroupAction(tags + [include], scoped=True)])


class LaunchRunner(mc.Runner):
    """Runs groups on a shared ``LaunchService`` and reports process events as a queue."""

    def __init__(self, service: launch.LaunchService, instance: Optional[str] = None):
        self._service = service
        self.instance = instance or '%d-%s' % (os.getpid(), secrets.token_hex(4))
        self.events: Deque[Tuple[str, str, int, str, Optional[int], bool]] = deque()
        self._releases: Dict[str, List[threading.Event]] = {}
        self._threads: List[threading.Thread] = []
        self._lock = threading.Lock()
        self._pids: Dict[str, Set[int]] = {}
        self._targeted: Set[int] = set()
        self._handlers: Dict[str, List] = {}
        self._sole_writer: Set[str] = set()
        self.suppressed = 0
        self.supports_scoped_stop = True
        self._record_handlers()

    def _record_handlers(self) -> None:
        """
        Watch the event handlers each group's launch description registers.

        Two things are done with them, both because an ``rclpy`` lifecycle node dies on a
        transition request that is invalid for its state (``Transition is not registered``
        escapes the service callback), so a node must never have two writers:

        * In a group with a ``lifecycle`` section the manager is the only writer: launch_ros's
          handler for ``ChangeState`` events is not registered, so the per-package launch
          files' autostart chains still emit their events and nobody acts on them. Left in,
          a chain that was merely slow raced the convergence loop and killed nodes.
        * Every other handler registered while a group is visited carries the group's
          environment tag, and is unregistered when the group has stopped. launch keeps a
          handler until told otherwise and launch_ros subscribes by node name, so a group
          started a second time would have its old chains answer the new processes too
          (found live: a restarted group lost its Python lifecycle nodes).
        """
        context = self._service.context
        original = context.register_event_handler
        probe = ChangeState(lifecycle_node_matcher=lambda action: True, transition_id=1)

        def is_change_state_handler(event_handler) -> bool:
            try:
                return bool(event_handler.matches(probe))
            except Exception:  # noqa: B902  an exotic handler is simply not one of ours
                return False

        def register(event_handler, append=False):
            group = context.environment.get(GROUP_ENV)
            if not group:
                return original(event_handler, append)
            if group in self._sole_writer and is_change_state_handler(event_handler):
                # The manager is the only writer of lifecycle transitions in a group that
                # has a ``lifecycle`` section. launch_ros's own handler for ChangeState
                # events is what turns the per-package launch files' autostart chains into
                # requests; rclpy lifecycle nodes die on a request that is invalid for their
                # state, so a slow chain racing the convergence loop killed them. With the
                # handler gone the chains still emit their events, and nobody acts on them.
                self.suppressed += 1
                return None
            # An OnShutdown handler outlives the group: launch_ros registers the one that
            # stops its ROS adapter thread from whichever group first needs the adapter, and
            # without it the process cannot exit.
            if not isinstance(event_handler, OnShutdown):
                with self._lock:
                    self._handlers.setdefault(group, []).append(event_handler)
            return original(event_handler, append)

        context.register_event_handler = register

    def group_stopped(self, name: str) -> None:
        """Unregister the group's event handlers (on the launch loop) now that it has stopped."""
        with self._lock:
            handlers = self._handlers.pop(name, [])
            releases = self._releases.pop(name, [])
        for event in releases:
            event.set()             # the holder thread leaves its context and ends
        context = self._service.context

        def unregister() -> None:
            for handler in handlers:
                try:
                    context.unregister_event_handler(handler)
                except ValueError:
                    pass            # already gone

        loop = context.asyncio_loop
        if loop is None:
            unregister()            # the service is not running: nothing else touches it
            return
        try:
            loop.call_soon_threadsafe(unregister)
        except RuntimeError as error:   # the loop closed under us: the service is ending
            LOG.warning('could not unregister the handlers of group %s: %s' % (name, error))

    def _on_started(self, event, context) -> None:
        group = (event.env or {}).get(GROUP_ENV)
        if group:
            with self._lock:
                self._pids.setdefault(group, set()).add(event.pid)
            self.events.append(('started', group, event.pid, event.process_name, None, False))

    def _on_exited(self, event, context) -> None:
        group = (event.env or {}).get(GROUP_ENV)
        if group:
            with self._lock:
                self._pids.get(group, set()).discard(event.pid)
                self._targeted.discard(event.pid)
            self.events.append(('exited', group, event.pid, event.process_name, event.returncode,
                                will_respawn(event.action)))

    def _on_shutdown(self, event, context) -> None:
        self.events.append(('shutdown', '', 0, '', None, False))

    def base_description(self) -> launch.LaunchDescription:
        """Return the handlers that watch every process of every group."""
        return launch.LaunchDescription([
            RegisterEventHandler(OnProcessStart(on_start=self._on_started)),
            RegisterEventHandler(OnProcessExit(on_exit=self._on_exited)),
            RegisterEventHandler(OnShutdown(on_shutdown=self._on_shutdown)),
        ])

    def start(self, spec: GroupSpec) -> None:
        description = group_description(spec, self.instance)
        if spec.lifecycle is not None:
            self._sole_writer.add(spec.name)

        release = threading.Event()
        with self._lock:
            self._releases.setdefault(spec.name, []).append(release)

        def hold() -> None:
            # The context stays open until the group has stopped (or the manager exits):
            # leaving it earlier would make from_service shut the shared service down.
            with _GroupSession.from_service(self._service, description):
                release.wait()

        thread = threading.Thread(target=hold, name='group-%s' % spec.name, daemon=True)
        thread.start()
        self._threads = [t for t in self._threads if t.is_alive()] + [thread]

    def stop(self, name: str) -> None:
        """
        Stop only this group: one ``ShutdownProcess`` per attributed pid, once each.

        ``launch`` escalates SIGINT, SIGTERM, SIGKILL per process by itself. The core calls
        this every tick while the group is stopping, so a process that was still starting up
        when the stop was first requested is caught on a later call.
        """
        with self._lock:
            pids = [p for p in sorted(self._pids.get(name, ())) if p not in self._targeted]
            self._targeted.update(pids)
        for pid in pids:
            try:
                self._service.emit_event(ShutdownProcess(process_matcher=matches_pid(pid)))
            except Exception as error:  # noqa: B902  the loop may be closing; try again next tick
                LOG.warning('could not ask launch to stop pid %d: %s' % (pid, error))
                with self._lock:
                    self._targeted.discard(pid)

    def stop_all(self) -> None:
        self._service.shutdown()

    def close(self) -> None:
        """Let the group threads leave their contexts and make sure no process outlives us."""
        with self._lock:
            events = [e for group in self._releases.values() for e in group]
        for event in events:
            event.set()
        deadline = time.monotonic() + 5.0       # one budget for all, not five seconds each
        for thread in self._threads:
            thread.join(timeout=max(0.0, deadline - time.monotonic()))
        self.terminate_leftovers()

    def terminate_leftovers(self, patience=((signal.SIGINT, 8.0), (signal.SIGTERM, 4.0),
                                            (signal.SIGKILL, 2.0))) -> List[int]:
        """
        Stop any group process still running; return the pids that needed a signal.

        ``launch`` answers SIGTERM by cancelling its run and orphaning every process ("using
        SIGTERM can result in orphaned processes"), and systemd stops a unit with SIGTERM. The
        runner knows which pids it attributed to groups, so it finishes the job itself, in
        launch's own order: SIGINT, then SIGTERM, then SIGKILL.
        """
        with self._lock:
            owner = {pid: group for group, pids in self._pids.items() for pid in pids}

        def ours(pid: int) -> bool:
            return _is_running(pid) and _has_group_tag(pid, owner[pid])

        remaining = [p for p in sorted(owner) if ours(p)]
        signalled = list(remaining)
        for sig, wait in patience:
            for pid in remaining:
                try:
                    os.kill(pid, sig)
                except ProcessLookupError:
                    pass
            end = time.monotonic() + wait
            while remaining and time.monotonic() < end:
                time.sleep(0.1)
                remaining = [p for p in remaining if ours(p)]
            if not remaining:
                break
        return signalled


class RclpyServices(mc.Services):
    """Graph access for the core, on the manager's node."""

    def __init__(self, node: Node, backend: RclpyBackend, spec: ManagerSpec,
                 log: Callable[[str], None]):
        self._node = node
        self._backend = backend
        self._spec = spec
        self._log = log

    def discover(self, pattern: str, exclude: Optional[str] = None) -> List[str]:
        return discover_lifecycle_nodes(self._node, pattern, exclude)

    def node_visible(self, name: str) -> bool:
        for node_name, namespace in self._node.get_node_names_and_namespaces():
            full = namespace.rstrip('/') + '/' + node_name
            if full == name:
                return True
        return False

    def make_converger(self, target: str) -> LifecycleConverger:
        return LifecycleConverger(self._backend, time.monotonic, self._spec.converge,
                                  target=target, log=self._log)

    def pump(self) -> None:
        self._backend.expire()

    def forget(self, names: List[str]) -> None:
        for name in names:
            self._backend.forget(name)


class ManagerNode(Node):
    """Publishes ``~/status``, takes ``~/command`` and ticks the core."""

    def __init__(self, spec: ManagerSpec, runner: LaunchRunner,
                 on_finished: Callable[[], bool], guard: Optional[ExitGuard] = None):
        super().__init__(spec.name)
        self.spec = spec
        self._runner = runner
        self._on_finished = on_finished
        self._guard = guard
        self.backend = RclpyBackend(self, query_timeout=spec.converge.query_timeout)
        self.core = mc.ManagerCore(
            spec, runner, RclpyServices(self, self.backend, spec, self._log), time.monotonic,
            self._log)
        self._status_pub = self.create_publisher(String, '~/status', 10)
        self.create_subscription(String, '~/command', self._on_command, 10)
        self._last_published = ''
        self._last_publish_time = 0.0
        self._finished = False
        self.watchdog: Optional[TickWatchdog] = None
        self.core.begin()
        self.create_timer(TICK_PERIOD, self._tick)

    def _log(self, text: str) -> None:
        # Two call sites: rclpy keys a logging context by the calling instruction and refuses
        # a second severity from the same one (one shared call raises on Python 3.14).
        if 'FAILED' in text:
            self.get_logger().error(text)
        else:
            self.get_logger().info(text)

    def _on_command(self, message: String) -> None:
        watchdog = self.watchdog
        if watchdog is not None:
            watchdog.busy()
        try:
            self._handle_command(message)
        finally:
            if watchdog is not None:
                watchdog.idle()

    def _handle_command(self, message: String) -> None:
        try:
            try:
                parsed = json.loads(message.data)
            except (ValueError, RecursionError):
                parsed = None
            ack = self.core.handle_command(parsed)
            if not ack['request_id']:
                self.get_logger().warning('ignored a command without a usable request_id')
            self._publish(force=True)
        except Exception as error:  # noqa: B902  one bad message must not end the executor
            self.get_logger().error('command handling failed: %r' % (error,))

    def _drain(self) -> None:
        events = self._runner.events
        while events:
            kind, group, pid, name, code, respawning = events.popleft()
            if kind == 'shutdown':
                self.core.on_shutdown()
            elif kind == 'started':
                self.core.on_process_started(group, pid, name)
            else:
                self.core.on_process_exited(group, pid, name, code, respawning)

    def _tick(self) -> None:
        watchdog = self.watchdog
        if watchdog is not None:
            watchdog.busy()
        try:
            self._tick_once()
        finally:
            if watchdog is not None:
                watchdog.idle()

    def _tick_once(self) -> None:
        try:
            self._drain()
            self.core.tick()
            self._publish()
        except Exception as error:  # noqa: B902  the next tick may succeed; never end the thread
            self.get_logger().error('tick failed: %r' % (error,))
            return
        if self.core.finished and not self._finished:
            # The launch loop may not be running yet; keep asking until the shutdown is taken.
            if self._on_finished():
                self._finished = True
                self.get_logger().info('every group is stopped: the manager is done')
                if self._guard is not None:
                    self._guard.arm(STOP_GRACE_S, 'within %.0f s of every group being stopped'
                                    % STOP_GRACE_S)

    def _publish(self, force: bool = False) -> None:
        snapshot = self.core.status()
        stable = json.dumps(
            {k: ([{kk: vv for kk, vv in g.items() if kk != 'state_since'}
                  for g in v] if k == 'groups' else v) for k, v in snapshot.items()},
            sort_keys=True)
        now = time.monotonic()
        if not force and stable == self._last_published and \
                now - self._last_publish_time < self.spec.status_period:
            return
        self._last_published = stable
        self._last_publish_time = now
        message = String()
        message.data = json.dumps(snapshot, sort_keys=True)
        self._status_pub.publish(message)


def start_reaper(instance: str) -> Optional[subprocess.Popen]:
    """
    Start the reaper of this manager's leftovers (``reaper.py``); None if it cannot start.

    It holds the read end of a pipe whose write end only this process has (the pipe is not
    inherited by the groups' processes), so it learns of the manager's end however it comes.
    The script is found beside this file's real path and never imported: a symlink install
    that predates it lacks it, and that must cost the reaper, not the demo.
    """
    path = os.path.join(os.path.dirname(os.path.realpath(__file__)), 'reaper.py')
    try:
        if not os.path.isfile(path):
            raise OSError('%s is missing (rebuild the package)' % path)
        return subprocess.Popen([sys.executable, '-I', path, '%s=%s' % (INSTANCE_ENV, instance)],
                                stdin=subprocess.PIPE, close_fds=True)
    except OSError as error:
        LOG.warning('the reaper did not start (%s): a manager that is ended hard would '
                    'leave its groups running' % error)
        return None


def run_manager(spec: ManagerSpec, node_environment: Optional[Dict[str, str]] = None) -> int:
    """
    Run the manager until every group has stopped or it is interrupted; return an exit code.

    ``node_environment`` is set only while the manager's own rclpy context and node are created
    and is restored before any group starts, so it shapes the manager's participant (for
    example ``ROS_SUPER_CLIENT=TRUE``, which reads the whole graph through a Fast DDS
    discovery server) and never reaches the processes of the groups.
    """
    service = launch.LaunchService(noninteractive=True)
    runner = LaunchRunner(service)
    guard = ExitGuard()
    service.include_launch_description(runner.base_description())
    # rclpy's own SIGINT handler would replace launch's, and ctrl-c would then stop nothing.
    saved = {name: os.environ.get(name) for name in (node_environment or {})}
    os.environ.update(node_environment or {})
    try:
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        node = ManagerNode(spec, runner, on_finished=lambda: shutdown_if_running(service),
                           guard=guard)
    finally:
        for name, value in saved.items():
            if value is None:
                os.environ.pop(name, None)
            else:
                os.environ[name] = value
    executor = SingleThreadedExecutor()
    executor.add_node(node)

    def spin() -> None:
        try:
            executor.spin()
        except Exception as error:  # noqa: B902  a dead executor means nothing is managed
            LOG.error('the manager thread died (%r): shutting down' % (error,))
            shutdown_if_running(service)

    spinner = threading.Thread(target=spin, name='rclpy', daemon=True)
    spinner.start()
    reaper_process = start_reaper(runner.instance)   # noqa: F841  held for its pipe
    # `kill -USR1 <pid>` prints every thread's stack to stderr (a hung shutdown is diagnosable).
    faulthandler.register(signal.SIGUSR1, all_threads=True)

    def request_stop() -> None:     # from the watchdog: retried until the loop takes it
        end = time.monotonic() + TEARDOWN_GRACE_S
        while not shutdown_if_running(service) and time.monotonic() < end:
            time.sleep(0.2)

    watchdog = TickWatchdog(guard, request_stop, lambda: node.core.ending)
    node.watchdog = watchdog
    watchdog.start()
    # launch records a SIGTERM handler but leaves the OS disposition at its default, so a
    # plain `kill` (what systemd sends) ends the process at once and orphans every group, and
    # a closed terminal (SIGHUP) does the same. A Python-level handler makes the signal
    # arrive and queues a Shutdown event, like ctrl-c. launch's own SIGTERM handler also runs
    # and cancels the run task, so on SIGTERM the orderly stop can be cut short: whatever is
    # still running afterwards is stopped by pid in close() below. SIGINT gets its own
    # handler (make_interrupt_handler): launch reads it from the wakeup fd regardless.
    handler = make_signal_handler(service, guard)
    for signum in (signal.SIGTERM, signal.SIGHUP):
        signal.signal(signum, handler)
    signal.signal(signal.SIGINT, make_interrupt_handler(service, guard))
    code = 1
    try:
        code = service.run(shutdown_when_idle=False)
    finally:
        # the loop has ended: whatever the teardown below waits on, the process ends in time
        guard.arm(TEARDOWN_GRACE_S, 'within %.0f s of the launch loop ending' % TEARDOWN_GRACE_S)
        runner.events.append(('shutdown', '', 0, '', None, False))   # the core must know
        runner.close()
        # a tick that is blocked (seen: in Fast DDS) must not block the exit with it
        if not executor.shutdown(timeout_sec=5.0):
            LOG.warning('the manager thread is still inside a callback; not waiting for it')
        spinner.join(timeout=5.0)
        if spinner.is_alive():
            # Interpreter finalization would destroy the rclpy objects the stuck thread holds
            # (Fast DDS again, and nothing bounds it once the guard's timer can no longer
            # run): leave now, with the guard's status. The caller's own cleanup is skipped.
            LOG.error('the manager thread is stuck in a callback: ending the process now')
            for stream in (sys.stdout, sys.stderr):
                try:
                    stream.flush()
                except Exception:  # noqa: B902  a closed terminal
                    pass
            os._exit(EXIT_GUARD_STATUS)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        watchdog.stop()
        guard.disarm()
    if watchdog.stopped_a_stuck_tick and code == 0:
        code = EXIT_GUARD_STATUS        # a run the watchdog had to end did not end cleanly
    return code
