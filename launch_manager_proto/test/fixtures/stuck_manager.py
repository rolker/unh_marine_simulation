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
The manager of the process tests, with a tick that blocks forever on cue.

    stuck_manager.py <gil|nogil> <forget|FILE> <config>

``forget``: the tick blocks where the 2026-10-22 one did, forgetting a stopped group's clients.
``FILE``: the tick blocks once that file exists. ``gil`` blocks inside a C call that keeps the
GIL (as rclpy's ``destroy_client`` does), so no other Python thread or signal handler runs;
``nogil`` blocks with the GIL released. The watchdog limits come from ``LMP_TICK_STALL_S``
and ``LMP_FREEZE_LIMIT_S``, so the tests take seconds, not minutes.
"""

import ctypes
import os
import sys
import threading

from launch_manager_proto import cli
from launch_manager_proto import manager
from launch_manager_proto import manager_core


def block(mode):
    try:
        sys.stderr.write('stuck_manager: the tick blocks now (%s)\n' % mode)
        sys.stderr.flush()
    except OSError:
        pass                                # a closed terminal: block all the same
    if mode == 'gil':
        ctypes.PyDLL(None).sleep(3600)      # PyDLL: the GIL is held for the whole call
    else:
        threading.Event().wait()


def main():
    mode, where, config = sys.argv[1:4]
    manager.TICK_STALL_S = float(os.environ.get('LMP_TICK_STALL_S', manager.TICK_STALL_S))
    manager.FREEZE_LIMIT_S = float(os.environ.get('LMP_FREEZE_LIMIT_S',
                                                  manager.FREEZE_LIMIT_S))
    if where == 'forget':
        def forget(self, names):
            block(mode)
        manager.RclpyServices.forget = forget
    else:
        tick = manager_core.ManagerCore.tick

        def stuck_tick(self):
            if os.path.exists(where):
                block(mode)
            tick(self)
        manager_core.ManagerCore.tick = stuck_tick
    return cli.main(['manager', '--config', config])


if __name__ == '__main__':
    sys.exit(main())
