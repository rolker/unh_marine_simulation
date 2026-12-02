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
Record the demo's small topics into this run's directory, for the manager's ``record`` group.

Runs ``scripts/demo_record.py``, which runs and supervises ``ros2 bag record``. The group
requires nothing (it starts with the first groups, so the boats' start-up is recorded),
follows CAMP and is ``restart: never``: a recorder that fails is a FAILED group and nothing
else stops. A stop is SIGINT, which the script passes on to the recorder so it closes its
bag; launch waits ``SIGTERM_TIMEOUT`` seconds for that (not launch's default 5) before
SIGTERM, and ``SIGKILL_TIMEOUT`` more before SIGKILL. A recorder closes its bag in well under
a second (measured: 0.1-0.2 s); the margin is for a loaded computer at the end of a day.
"""

import os

from ament_index_python.packages import get_package_prefix
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import ExecuteProcess
from launch.actions import OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch.substitutions import TextSubstitution
from marine_simulation import demo_support

# The manager's exit guard ends a ctrl-c'd manager TEARDOWN_GRACE_S (45 s) after the signal;
# the two together stay inside it.
SIGTERM_TIMEOUT = 30
SIGKILL_TIMEOUT = 10


def record_process(run_dir: str, roster_file: str, boats: str = '', config: str = '',
                   min_free_gb: str = '') -> ExecuteProcess:
    """Return the recorder process (``scripts/demo_record.py``) of one run directory."""
    script = os.path.join(get_package_prefix('marine_simulation'), 'lib',
                          'marine_simulation', 'demo_record.py')
    cmd = [script, '--run-dir', run_dir, '--roster', roster_file]
    if boats:
        cmd += ['--boats', boats]
    if config:
        cmd += ['--config', config]
    if min_free_gb:
        cmd += ['--min-free-gb', min_free_gb]
    return ExecuteProcess(cmd=cmd, output='screen', name='demo_record',
                          sigterm_timeout=str(SIGTERM_TIMEOUT),
                          sigkill_timeout=str(SIGKILL_TIMEOUT))


def launch_setup(context, *args, **kwargs):
    """Return the recorder; refuse a run directory or a file that is not there."""
    def arg(name: str) -> str:
        return LaunchConfiguration(name).perform(context)

    run_dir = arg('run_dir')
    if not run_dir:
        raise ValueError('run_dir is required: the directory of this run (the bag goes into '
                         'run_dir/bag)')
    run_dir = os.path.abspath(os.path.expanduser(run_dir))
    if not os.path.isdir(run_dir):
        raise ValueError('run_dir %s is not a directory' % run_dir)
    roster_file = os.path.abspath(os.path.expanduser(arg('roster_file')))
    demo_support.require_file(roster_file, 'roster_file')
    config = arg('record_config')
    if config:
        config = os.path.abspath(os.path.expanduser(config))
        demo_support.require_file(config, 'record_config')
    return [record_process(run_dir, roster_file, arg('boats'), config, arg('min_free_gb'))]


def generate_launch_description():
    def declare(name, text, default=''):
        return DeclareLaunchArgument(name, default_value=TextSubstitution(text=default),
                                     description=text)

    share = os.path.join(get_package_prefix('marine_simulation'), 'share', 'marine_simulation')
    return LaunchDescription([
        declare('run_dir', "This run's directory under ~/data/logs/demo (required)."),
        declare('boats', 'Comma separated boat names to record (default: the whole roster).'),
        declare('roster_file', 'Boat roster the boats come from.',
                os.path.join(share, 'config', 'demo_roster.yaml')),
        declare('record_config', 'What to record (default: the installed demo_record.yaml).'),
        declare('min_free_gb', 'Free disk space below which nothing is recorded (default: '
                               'the configuration).'),
        OpaqueFunction(function=launch_setup),
    ])
