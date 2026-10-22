#!/usr/bin/env python3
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
Record the demo's small topics into this run's directory: the manager's ``record`` group.

    demo_record.py --run-dir DIR --roster FILE [--boats a,b] [--config FILE]

Runs ``ros2 bag record`` (MCAP, zstd chunks, split every ``split_seconds``) on the topics of
``config/demo_record.yaml`` for the boats of the run, into ``DIR/bag`` (``bag-2``, ``bag-3`` ...
when that name is taken: nothing is ever written into an existing directory), and keeps it
running for the whole demo. What it guards against:

* A bag must be closed by the recorder itself to be complete. The recorder runs in a session
  of its own, so ctrl-c and a closed terminal (SIGINT, SIGHUP to the foreground process group)
  never reach it directly: rosbag2 finalizes on SIGINT and SIGTERM but dies on SIGHUP, leaving
  a file with no index and no ``metadata.yaml``. This script turns SIGINT, SIGTERM and SIGHUP
  into one SIGINT to the recorder (a later SIGTERM is passed on as SIGTERM) and waits for it,
  and the recorder gets SIGINT from the kernel if this script dies (``PR_SET_PDEATHSIG``).
* A recorder that ends by itself (a crash) is started again into a new bag directory after
  ``RESTART_DELAY`` seconds, up to ``MAX_RESTARTS`` times; then this script exits 1, which the
  manager shows as a FAILED ``record`` group. Nothing else follows the group: the demo runs on.
* Less than ``min_free_gb`` free on the disk: no recording is started, or the running one is
  stopped (checked every ``DISK_CHECK_PERIOD`` seconds), and this script exits 0.

A file cut short (power loss, SIGKILL) is still readable after ``ros2 bag reindex <bag dir>``
(see the README); only what was not yet written is lost (about 3 s, measured).
"""

import argparse
import ctypes
import os
import signal
import subprocess
import sys
import time
from typing import List, Optional

from marine_simulation import demo_record
from marine_simulation import roster

MAX_RESTARTS = 5
RESTART_DELAY = 5.0
DISK_CHECK_PERIOD = 30.0
POLL = 0.2
PR_SET_PDEATHSIG = 1


def say(text: str) -> None:
    """Print one line of this script's own, flushed (the console log reads it)."""
    try:
        print('[demo_record] %s' % text, file=sys.stderr, flush=True)
    except (OSError, RuntimeError, ValueError):
        pass    # a closed terminal, or a signal handler's line inside another print


def _recorder_setup(parent: int) -> None:
    """Run in the recorder's process before exec: own session, SIGINT if the parent dies."""
    os.setsid()
    signal.signal(signal.SIGHUP, signal.SIG_IGN)
    try:
        libc = ctypes.CDLL(None, use_errno=True)
        libc.prctl(PR_SET_PDEATHSIG, int(signal.SIGINT), 0, 0, 0)
    except (OSError, AttributeError):
        pass
    if os.getppid() != parent:          # the parent died before prctl took effect
        os.kill(os.getpid(), signal.SIGINT)


class Supervisor:
    """Run one recorder at a time; stop it with SIGINT; start a new one after a crash."""

    def __init__(self, run_dir: str, config: dict, names: List[str], ros2: str = 'ros2',
                 min_free_gb: Optional[float] = None, popen=subprocess.Popen,
                 clock=time.monotonic, sleep=time.sleep, check_free=None,
                 max_restarts: int = MAX_RESTARTS, restart_delay: float = RESTART_DELAY,
                 disk_check_period: float = DISK_CHECK_PERIOD):
        self.run_dir = run_dir
        self.config = config
        self.names = names
        self.ros2 = ros2
        self.min_free_gb = config['min_free_gb'] if min_free_gb is None else min_free_gb
        self._popen = popen
        self._clock = clock
        self._sleep = sleep
        self._check_free = check_free or demo_record.check_free_space
        self.max_restarts = max_restarts
        self.restart_delay = restart_delay
        self.disk_check_period = disk_check_period
        self.stop_requested = 0         # signals seen
        self.process = None
        self._forwarded = False
        self.bags: List[str] = []

    def request_stop(self, signum, frame=None) -> None:
        """Signal handler: the first signal stops the recorder with SIGINT, a later SIGTERM."""
        self.stop_requested += 1
        if self.stop_requested > 1 and signum == signal.SIGTERM and self._forwarded:
            self._signal(signal.SIGTERM, 'a second stop (SIGTERM): passing it on to the '
                                         'recorder')
        else:
            self._forward_stop()

    def _forward_stop(self) -> None:
        """Send the recorder its one SIGINT, once there is a recorder and a stop was asked."""
        if self.stop_requested and not self._forwarded and self.process is not None:
            self._forwarded = True
            self._signal(signal.SIGINT, 'stopping the recorder (SIGINT); it closes the bag')

    def _signal(self, signum, text: str) -> None:
        process = self.process
        if process is None or process.poll() is not None:
            return
        say(text)
        try:
            process.send_signal(signum)
        except ProcessLookupError:
            pass

    def _room(self) -> bool:
        ok, line = self._check_free(self.run_dir, self.min_free_gb)
        say(line)
        return ok

    def _start(self) -> None:
        bag = demo_record.next_bag_dir(self.run_dir)
        command = demo_record.record_command(bag, self.config, self.names, ros2=self.ros2)
        say('recording %d patterns for %s into %s' % (
            len(demo_record.topic_patterns(self.config, self.names)), ', '.join(self.names),
            bag))
        self.bags.append(bag)
        parent = os.getpid()
        self._forwarded = False
        self.process = self._popen(command, preexec_fn=lambda: _recorder_setup(parent))
        # a stop that arrived while the process was being made is passed on now
        self._forward_stop()

    def run(self) -> int:
        """Record until stopped; return this script's exit status."""
        if not os.path.isdir(self.run_dir):
            say('NOT RECORDING: the run directory %s does not exist' % self.run_dir)
            return 1
        if not self._room():
            return 0
        restarts = 0
        while True:
            if self.stop_requested:
                return 0
            try:
                self._start()
            except OSError as error:
                say('NOT RECORDING: cannot start the recorder: %s' % error)
                return 1
            status = self._wait()
            if self.stop_requested or status is None:
                return 0 if status in (0, None) else status
            restarts += 1
            say('the recorder ended by itself (status %d)' % status)
            if restarts > self.max_restarts:
                say('NOT RECORDING any more: the recorder ended %d times' % restarts)
                return 1
            end = self._clock() + self.restart_delay
            while self._clock() < end and not self.stop_requested:
                self._sleep(POLL)
            if self.stop_requested or not self._room():
                return 0
            say('starting it again (%d of %d), into a new bag directory'
                % (restarts, self.max_restarts))

    def _wait(self) -> Optional[int]:
        """
        Return the recorder's exit status, or ``None`` when it was stopped for lack of space.

        While it runs, the disk is checked every ``disk_check_period`` seconds; below the
        threshold the recorder is stopped with SIGINT and waited for.
        """
        next_check = self._clock() + self.disk_check_period
        out_of_room = False
        while True:
            self._forward_stop()
            status = self.process.poll()
            if status is not None:
                return None if out_of_room and not self.stop_requested else status
            if not out_of_room and not self.stop_requested and self._clock() >= next_check:
                next_check = self._clock() + self.disk_check_period
                ok, line = self._check_free(self.run_dir, self.min_free_gb)
                if not ok:
                    say(line)
                    out_of_room = True
                    self._forwarded = True
                    self._signal(signal.SIGINT, 'stopping the recorder (SIGINT): no room')
            self._sleep(POLL)


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--run-dir', required=True,
                        help="this run's directory (the bag goes into DIR/bag)")
    parser.add_argument('--roster', required=True, help='the boat roster')
    parser.add_argument('--boats', default='',
                        help='comma separated boat names (default: the whole roster)')
    parser.add_argument('--config', help='what to record (default: the installed '
                        'config/demo_record.yaml)')
    parser.add_argument('--min-free-gb', type=float,
                        help='free disk space below which nothing is recorded (default: the '
                             "configuration's min_free_gb)")
    return parser


def main(argv: List[str] = None) -> int:
    args = build_parser().parse_args(argv)
    config_path = args.config
    if not config_path:
        from ament_index_python.packages import get_package_share_directory
        config_path = os.path.join(get_package_share_directory('marine_simulation'),
                                   'config', 'demo_record.yaml')
    try:
        config = demo_record.load_config(config_path)
        boats = roster.select_boats(roster.load_roster(args.roster), args.boats)
    except (OSError, ValueError) as error:
        say('NOT RECORDING: %s' % error)
        return 1
    supervisor = Supervisor(os.path.abspath(os.path.expanduser(args.run_dir)), config,
                            [b.name for b in boats], min_free_gb=args.min_free_gb)
    for signum in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(signum, supervisor.request_stop)
    status = supervisor.run()
    if supervisor.bags:
        say('recording ended (status %d): %s' % (status, ' '.join(supervisor.bags)))
    return status


if __name__ == '__main__':
    sys.exit(main())
