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
Stop whatever a manager's groups leave running once the manager is gone, however it went.

Run by the manager as a child, standard library only (it is started by path)::

    python3 reaper.py LAUNCH_MANAGER_INSTANCE=<tag>

Its stdin is a pipe whose write end only the manager holds, so end-of-file means the manager
has ended: an orderly exit, the exit guard's ``os._exit``, the freeze deadline of
faulthandler, or a SIGKILL. Every process whose environment carries the manager's instance
tag (each group sets it, so every process a group starts inherits it) is then stopped in
launch's order: SIGINT, SIGTERM, SIGKILL. After an orderly exit there is normally nothing
left. Without this, a manager that had to be ended hard orphaned the whole demo: the boats,
nav2 and CAMP kept running, and the next start found the map window still open.

The reaper ignores SIGINT, SIGTERM and SIGHUP: ctrl-c and a closed terminal reach the whole
foreground process group, and it must outlive the manager they end. It ends by itself once
the leftovers are stopped.
"""

import os
import signal
import sys
import time
from typing import Callable, Iterable, List

PATIENCE = ((signal.SIGINT, 5.0), (signal.SIGTERM, 3.0), (signal.SIGKILL, 2.0))


def tagged(tag: bytes, skip: Iterable[int] = ()) -> List[int]:
    """Return the live pids whose environment holds exactly ``tag`` (``NAME=value``)."""
    skip = set(skip) | {os.getpid()}
    found = []
    for entry in os.listdir('/proc'):
        if not entry.isdigit() or int(entry) in skip:
            continue
        try:
            with open('/proc/%s/environ' % entry, 'rb') as f:
                if tag in f.read().split(b'\0'):
                    found.append(int(entry))
        except OSError:
            continue            # gone, a zombie, or not ours to read
    return sorted(found)


def reap(tag: bytes, patience=PATIENCE, find: Callable[[bytes], List[int]] = tagged,
         sleep: Callable[[float], None] = time.sleep) -> List[int]:
    """Stop every process carrying ``tag``; return the pids that needed a signal."""
    remaining = find(tag)
    signalled = list(remaining)
    for sig, wait in patience:
        for pid in remaining:
            try:
                os.kill(pid, sig)
            except (ProcessLookupError, PermissionError):
                pass
        end = time.monotonic() + wait
        while remaining and time.monotonic() < end:
            sleep(0.1)
            remaining = [p for p in find(tag) if p in remaining]
        if not remaining:
            break
    return signalled


def _say(text: str) -> None:
    try:
        sys.stderr.write('[launch_manager_proto reaper] %s\n' % text)
        sys.stderr.flush()
    except Exception:  # noqa: B902  the terminal may be gone; the reaping is what matters
        pass


def wait_for_end_of_file(fd: int = 0) -> None:
    """Return once the other end of ``fd`` is closed (or ``fd`` cannot be read at all)."""
    while True:
        try:
            if not os.read(fd, 4096):
                return
        except InterruptedError:
            continue
        except OSError:
            return


def main(argv: List[str]) -> int:
    if len(argv) != 2 or '=' not in argv[1]:
        _say('usage: reaper.py NAME=VALUE')
        return 2
    for signum in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(signum, signal.SIG_IGN)
    wait_for_end_of_file()
    signalled = reap(argv[1].encode())
    if signalled:
        _say('the manager is gone; stopped %d process(es) it left running: %s'
             % (len(signalled), ' '.join(str(p) for p in signalled)))
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv))
