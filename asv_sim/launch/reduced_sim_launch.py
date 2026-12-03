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

"""Reduced simulator: only the control and transform path for ben (#120).

Four nodes: asv_sim (cw4 model, ben's start), mru_transform (namespace ben),
asv_helm and helm_manager (lifecycle, activated by their own launch files).
No robot description, bathymetry, datum grids, MBES or joy_to_helm.

The launch arguments:
  noise:=zero (default) sets asv_sim.reduced_loop.ZERO_NOISE_PARAMS: every
      sensor, model and current-jitter noise at 0 and the steady current at 0.
  noise:=ben keeps asv_sim's defaults, including the 1.0 m/s current.

Values copied from repositories this one does not depend on, each with its
source (rolling branches, 2026-12-03):

  helm_manager
    output_type: helm, max_speed: 2.75, max_yaw_speed: 0.5
        ben_project11/config/ben.yaml (/**/helm_manager)
    initial_piloting_mode: manual
        rolker/unh_marine_simulation#120 (the issue's reduced graph)
    out/helm -> marine/control/helm, out/cmd_vel -> marine/control/cmd_vel,
    heartbeat -> marine/heartbeat, status/helm -> marine/status/helm
        unh_marine_autonomy marine_autonomy/launch/robot_core_launch.py
  mru_transform
    sensor_names: [nav], sensors.nav.topics.{position,orientation,velocity}:
    sensors/nav/{position,orientation,velocity}
        ben_project11/config/ben_sim.yaml (/**/mru_transform)
    base_frame: ben/base_link, map_frame: ben/map, odom_frame: ben/odom
        ben_project11/launch/ben_core_launch.py (tf_prefix ben)
  asv_sim
    platforms.ben.mru_frame: ben/base_link (overrides ben.yaml's
        ben/motion_sensor: this graph publishes no ben/base_link ->
        ben/motion_sensor transform, so the sensors are stamped in the body
        frame mru_transform uses)
        rolker/unh_marine_simulation#120
    position/orientation/velocity -> sensors/nav/*, throttle/rudder ->
    control/*
        marine_simulation/launch/sim_robot_launch.py
  asv_helm
    helm -> marine/control/helm, cmd_vel -> marine/control/cmd_vel,
    throttle/rudder -> control/*, have_commands -> /asv_sim/ben/have_commands
        marine_simulation/launch/sim_robot_launch.py
    ben's asv_helm PID block (Kp 0.36 ...) is not copied: it is used only on
    the cmd_vel path, which the check's helm sequence never runs.

Not taken: the demo's tide speed factor and demo.yaml rates, bizzy and drix,
mbes_sim and cube_bathymetry. asv_sim's rates stay at ben's defaults (20 Hz
dynamics, nav every 4th tick: 5 Hz).
"""

import os

from ament_index_python.packages import get_package_share_directory
from asv_sim.reduced_loop import NAMESPACE
from asv_sim.reduced_loop import NOISE_SETS
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import GroupAction
from launch.actions import IncludeLaunchDescription
from launch.actions import OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.actions import PushROSNamespace
from launch_ros.actions import SetParameter
from launch_ros.actions import SetRemap
from launch_ros.substitutions import FindPackageShare


def _include(package, launch_file):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare(package), 'launch', launch_file])))


def _asv_sim(context, *args, **kwargs):
    noise = LaunchConfiguration('noise').perform(context)
    if noise not in NOISE_SETS:
        raise RuntimeError(
            'noise:={} is not one of {}'.format(noise, sorted(NOISE_SETS)))
    ns = '/' + NAMESPACE
    config = os.path.join(get_package_share_directory('asv_sim'), 'config')
    # The overrides go in as node-scoped -p arguments after the two files.
    # ben.yaml names the node (asv_sim:), and a node-named value wins over a
    # launch parameters dict (written under /**) and over a plain -p whatever
    # their order, so mru_frame stayed ben/motion_sensor. A node-scoped -p
    # given after the file wins.
    overrides = {'platforms.ben.mru_frame': NAMESPACE + '/base_link'}
    overrides.update(NOISE_SETS[noise])
    ros_arguments = [
        '--params-file', os.path.join(config, 'cw4.yaml'),
        '--params-file', os.path.join(config, 'ben.yaml'),
    ]
    for name, value in overrides.items():
        ros_arguments += ['-p', 'asv_sim:{}:={}'.format(name, value)]
    return [Node(
        package='asv_sim',
        executable='asv_sim',
        name='asv_sim',
        emulate_tty=True,
        parameters=[{'platforms': [NAMESPACE]}],
        ros_arguments=ros_arguments,
        remappings=[
            (ns + '/position', ns + '/sensors/nav/position'),
            (ns + '/orientation', ns + '/sensors/nav/orientation'),
            (ns + '/velocity', ns + '/sensors/nav/velocity'),
            (ns + '/throttle', ns + '/control/throttle'),
            (ns + '/rudder', ns + '/control/rudder'),
        ],
    )]


def generate_launch_description():
    noise_arg = DeclareLaunchArgument(
        'noise', default_value='zero',
        description="'zero': no sensor, model or current noise and no "
        "steady current (the check's setting); 'ben': asv_sim's defaults.")

    mru_transform = GroupAction(actions=[
        PushROSNamespace(NAMESPACE),
        Node(
            package='mru_transform',
            executable='mru_transform_node',
            name='mru_transform',
            emulate_tty=True,
            parameters=[{
                'base_frame': NAMESPACE + '/base_link',
                'map_frame': NAMESPACE + '/map',
                'odom_frame': NAMESPACE + '/odom',
                'sensor_names': ['nav'],
                'sensors.nav.topics.position': 'sensors/nav/position',
                'sensors.nav.topics.orientation': 'sensors/nav/orientation',
                'sensors.nav.topics.velocity': 'sensors/nav/velocity',
            }],
        ),
    ])

    asv_helm = GroupAction(actions=[
        PushROSNamespace(NAMESPACE),
        SetRemap(src='helm', dst='marine/control/helm'),
        SetRemap(src='cmd_vel', dst='marine/control/cmd_vel'),
        SetRemap(src='throttle', dst='control/throttle'),
        SetRemap(src='rudder', dst='control/rudder'),
        SetRemap(src='have_commands',
                 dst='/asv_sim/' + NAMESPACE + '/have_commands'),
        _include('asv_helm', 'asv_helm_launch.py'),
    ])

    helm_manager = GroupAction(actions=[
        PushROSNamespace(NAMESPACE),
        SetRemap(src='out/helm', dst='marine/control/helm'),
        SetRemap(src='out/cmd_vel', dst='marine/control/cmd_vel'),
        SetRemap(src='heartbeat', dst='marine/heartbeat'),
        SetRemap(src='status/helm', dst='marine/status/helm'),
        SetParameter(name='output_type', value='helm'),
        SetParameter(name='max_speed', value=2.75),
        SetParameter(name='max_yaw_speed', value=0.5),
        SetParameter(name='initial_piloting_mode', value='manual'),
        _include('helm_manager', 'helm_manager_launch.py'),
    ])

    return LaunchDescription([
        noise_arg,
        SetParameter(name='use_sim_time', value=False),
        OpaqueFunction(function=_asv_sim),
        mru_transform,
        asv_helm,
        helm_manager,
    ])
