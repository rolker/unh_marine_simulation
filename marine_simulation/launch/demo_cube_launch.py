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
Start the demo's one fused CUBE grid, for the launch manager's ``cube`` group.

A static ``earth -> demo_survey`` frame at the centre of the target area, then one
``cube_bathymetry`` (``/demo/mbes/cube_bathymetry``) that fuses every boat's soundings
(all on ``/demo/mbes/soundings``) into one surface and publishes it as one ``GridMap``
(``/demo/mbes/grid``) covering the whole target area every ``grid_publish_interval``
seconds. See ``marine_simulation.demo_cube`` for the frame, the window and the parameters.
The CUBE's parameter file is the demo's ``demo_params.yaml`` (``draft_dir`` and
``prior_store_dir`` empty: nothing is reloaded from disk, a lifecycle cleanup and configure
of the node starts from nothing).
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch.substitutions import TextSubstitution

from marine_simulation import demo_cube
from marine_simulation import demo_support
from marine_simulation import survey_area


def _number(context, name: str) -> float:
    text = LaunchConfiguration(name).perform(context).strip()
    try:
        return float(text)
    except ValueError:
        raise ValueError('%s must be a number, got %r' % (name, text)) from None


def launch_setup(context, *args, **kwargs):
    """Return the frame publisher and the CUBE; refuse a target file that is not there."""
    target_file = LaunchConfiguration('target_area_file').perform(context).strip()
    if target_file:
        target_file = os.path.abspath(os.path.expanduser(target_file))
    else:
        target_file = survey_area.default_file()
    demo_support.require_file(target_file, 'target_area_file')
    params_file = LaunchConfiguration('params_file').perform(context).strip()
    if params_file:
        params_file = os.path.abspath(os.path.expanduser(params_file))
    else:
        params_file = demo_support.demo_params_file()
    demo_support.require_file(params_file, 'params_file')
    return demo_cube.cube_actions(
        target_file, params_file, cell_size=_number(context, 'cell_size'),
        margin_m=_number(context, 'window_margin_m'),
        publish_interval=_number(context, 'grid_publish_interval'))


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'target_area_file', default_value=TextSubstitution(text=''),
            description='Saved CAMP .json holding the target survey area the grid window is '
                        'sized and centred on (default: the installed demo polygon).'),
        DeclareLaunchArgument(
            'params_file', default_value=TextSubstitution(text=''),
            description="cube_bathymetry's parameter file (default: the installed "
                        'demo_params.yaml, no draft_dir and no prior_store_dir).'),
        DeclareLaunchArgument(
            'cell_size', default_value=TextSubstitution(text=repr(demo_cube.DEFAULT_CELL_SIZE)),
            description='CUBE cell size in metres. 2 m keeps a window over the 1.8 km target '
                        'at about a million cells (8 MB) per publish; 1 m would be four '
                        'million.'),
        DeclareLaunchArgument(
            'window_margin_m',
            default_value=TextSubstitution(text=repr(demo_cube.DEFAULT_WINDOW_MARGIN_M)),
            description='Metres of grid beyond the target area bounding box on every side.'),
        DeclareLaunchArgument(
            'grid_publish_interval',
            default_value=TextSubstitution(text=repr(demo_cube.DEFAULT_PUBLISH_INTERVAL)),
            description='Seconds between two publishes of the fused grid (the next ping after '
                        'the interval triggers one, so a ping shows in CAMP within this plus '
                        'the render).'),
        OpaqueFunction(function=launch_setup),
    ])
