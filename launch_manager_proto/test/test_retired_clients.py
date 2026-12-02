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
A stopped group's lifecycle clients are retired, never destroyed on the manager's tick.

Seen 2026-10-22: after nav2's containers were killed, the tick sat in ``destroy_client``
(Fast DDS deleting the endpoints of peers that had just died) for more than 28 minutes and the
manager never exited. These tests run the real ``RclpyBackend`` and the real core on a fake
rclpy node whose ``destroy_client`` blocks, so a tick that still destroyed would hang here.
"""

import threading

from fakes import FakeClock
from launch_manager_proto import config
from launch_manager_proto import lifecycle_core as core
from launch_manager_proto import manager_core as mc
from launch_manager_proto.lifecycle_rclpy import RclpyBackend
from lifecycle_msgs.msg import State, Transition
from lifecycle_msgs.srv import ChangeState, GetState
from rclpy.task import Future

_NEXT = {Transition.TRANSITION_CONFIGURE: (State.PRIMARY_STATE_UNCONFIGURED,
                                           State.PRIMARY_STATE_INACTIVE),
         Transition.TRANSITION_ACTIVATE: (State.PRIMARY_STATE_INACTIVE,
                                          State.PRIMARY_STATE_ACTIVE)}


class FakeClient:
    """A lifecycle service client of the fake node; replies when the node delivers."""

    def __init__(self, node, srv_type, name):
        self.node = node
        self.srv_type = srv_type
        self.name = name
        self.base = name.rsplit('/', 1)[0]
        self.pending = []
        self.removed = []

    def service_is_ready(self):
        return self.base in self.node.states

    def call_async(self, request):
        future = Future()
        self.pending.append((future, request))
        return future

    def remove_pending_request(self, future):
        self.removed.append(future)
        self.pending = [(f, r) for f, r in self.pending if f is not future]


class FakeRclpyNode:
    """
    Enough of ``rclpy.node.Node`` for ``RclpyBackend``: clients and a lifecycle graph.

    With ``block``, ``destroy_client`` blocks until ``release`` is set, like the Fast DDS
    hang; every call is recorded with the thread it ran on.
    """

    def __init__(self, states=None, block=False):
        self.block = block
        self.states = dict(states or {})
        self.clients = []
        self.destroyed = []
        self.release = threading.Event()

    def create_client(self, srv_type, name):
        client = FakeClient(self, srv_type, name)
        self.clients.append(client)
        return client

    def destroy_client(self, client):
        self.destroyed.append((client, threading.current_thread()))
        if self.block:
            self.release.wait()

    def deliver(self):
        """Answer every pending request of every client, as the executor would."""
        for client in list(self.clients):
            pending, client.pending = client.pending, []
            for future, request in pending:
                if client.base not in self.states:
                    continue            # the node is gone: no answer, the call times out
                if client.srv_type is GetState:
                    response = GetState.Response()
                    response.current_state.id = self.states[client.base]
                else:
                    response = ChangeState.Response()
                    before, after = _NEXT.get(request.transition.id, (None, None))
                    response.success = self.states[client.base] == before
                    if response.success:
                        self.states[client.base] = after
                future.set_result(response)


def test_forget_retires_the_clients_without_destroying_them():
    node = FakeRclpyNode({'/b/x': State.PRIMARY_STATE_ACTIVE})
    backend = RclpyBackend(node)
    seen = []
    backend.get_state('/b/x', seen.append)
    backend.change_state('/b/x', core.CONFIGURE, 1.0, seen.append)
    assert len(node.clients) == 2
    backend.forget('/b/x')
    assert node.destroyed == []
    # the calls in flight are dropped from the clients too: a late reply reaches nobody
    assert all(c.pending == [] and len(c.removed) == 1 for c in node.clients)
    node.deliver()
    backend.expire()
    assert seen == []


def test_a_forgotten_node_that_comes_back_gets_its_old_client_back():
    node = FakeRclpyNode({'/b/x': State.PRIMARY_STATE_ACTIVE})
    backend = RclpyBackend(node)
    backend.get_state('/b/x', lambda state: None)
    backend.forget('/b/x')
    seen = []
    backend.get_state('/b/x', seen.append)
    node.deliver()
    assert seen == [core.ACTIVE]
    assert len(node.clients) == 1           # no second client beside the retired one
    backend.forget('/b/x')
    backend.forget('/b/x')                  # forgetting twice is harmless
    assert node.destroyed == []


def test_close_destroys_the_clients_in_use_and_the_retired_ones():
    node = FakeRclpyNode({'/b/x': State.PRIMARY_STATE_ACTIVE, '/b/y': 1})
    backend = RclpyBackend(node)
    backend.get_state('/b/x', lambda state: None)
    backend.get_state('/b/y', lambda state: None)
    backend.forget('/b/x')
    backend.close()
    assert sorted(c.name for c, _ in node.destroyed) == ['/b/x/get_state', '/b/y/get_state']
    backend.close()                         # nothing left to destroy twice
    assert len(node.destroyed) == 2


DATA = {
    'manager': {'name': 'm', 'default_profile': 'demo', 'exit_when_all_stopped': True,
                'converge': {'settle': 0.0, 'backoff': [0.2], 'max_attempts': 3,
                             'reply_timeout': 1.0, 'poll_period': 0.1}},
    'groups': {'boats': {'launch': {'package': 'p', 'file': 'b.py'},
                         'lifecycle': {'nodes': ['/b/x', '/b/y']}}},
    'profiles': {'demo': ['boats'], 'none': []},
}


class Runner(mc.Runner):
    """The test plays the launch: one process per start, which dies on a stop."""

    supports_scoped_stop = True

    def __init__(self, node):
        self.node = node
        self.core = None
        self.pid = 100
        self.starts = 0

    def start(self, spec):
        self.starts += 1
        self.pid += 1
        self.core.on_process_started(spec.name, self.pid, 'proc')
        self.node.states.update({'/b/x': State.PRIMARY_STATE_UNCONFIGURED,
                                 '/b/y': State.PRIMARY_STATE_UNCONFIGURED})

    def stop(self, name):
        # the processes are killed uncleanly: the services vanish with them
        self.node.states.clear()
        self.core.on_process_exited(name, self.pid, 'proc', -9)


class Services(mc.Services):

    def __init__(self, backend, clock):
        self.backend = backend
        self.clock = clock

    def make_converger(self, target):
        return core.LifecycleConverger(
            self.backend, self.clock, core.ConvergeConfig(settle=0.0, poll_period=0.1),
            target=target)

    def pump(self):
        self.backend.expire()

    def forget(self, names):
        for name in names:
            self.backend.forget(name)


class World:

    def __init__(self):
        self.clock = FakeClock()
        self.node = FakeRclpyNode(block=True)
        self.backend = RclpyBackend(self.node, monotonic=self.clock)
        self.runner = Runner(self.node)
        self.core = mc.ManagerCore(config.parse_config(DATA), self.runner,
                                   Services(self.backend, self.clock), self.clock)
        self.runner.core = self.core

    def run(self, until, seconds=30.0):
        end = self.clock.now + seconds
        while self.clock.now < end:
            self.clock.now += 0.1
            self.node.deliver()
            self.core.tick()
            if until():
                return True
        return False


def _ticks_in_a_thread(world, until):
    """Tick on a thread of its own, as the executor does; return whether it got there."""
    result = []
    thread = threading.Thread(target=lambda: result.append(world.run(until)), daemon=True)
    thread.start()
    thread.join(timeout=10.0)
    return not thread.is_alive() and result == [True]


def test_a_destroy_that_would_block_forever_does_not_stop_the_manager_finishing():
    world = World()
    try:
        world.core.begin()
        assert world.run(lambda: world.core.group_state('boats') == mc.READY)
        world.core.handle_command({'request_id': 'r1', 'type': 'SET_PROFILE',
                                   'profile': 'none'})
        assert _ticks_in_a_thread(world, lambda: world.core.finished)
        assert world.node.destroyed == []
    finally:
        world.node.release.set()


def test_a_group_started_again_after_a_stop_converges_on_its_old_clients():
    world = World()
    try:
        world.core.begin()
        assert world.run(lambda: world.core.group_state('boats') == mc.READY)
        clients = list(world.node.clients)
        assert len(clients) == 4            # get_state and change_state of two nodes
        world.core.handle_command({'request_id': 'r1', 'type': 'STOP', 'groups': ['boats']})
        assert _ticks_in_a_thread(world, lambda: world.core.group_state('boats') == mc.STOPPED)
        world.core.handle_command({'request_id': 'r2', 'type': 'START', 'groups': ['boats']})
        assert _ticks_in_a_thread(world, lambda: world.core.group_state('boats') == mc.READY)
        assert world.runner.starts == 2
        assert world.node.states == {'/b/x': State.PRIMARY_STATE_ACTIVE,
                                     '/b/y': State.PRIMARY_STATE_ACTIVE}
        assert world.node.clients == clients and world.node.destroyed == []
    finally:
        world.node.release.set()
