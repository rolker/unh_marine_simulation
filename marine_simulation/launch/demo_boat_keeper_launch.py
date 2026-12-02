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
Keep the demo boats on the audience's map, for the launch manager's ``keeper`` group.

``demo_boat_keeper.py`` resets a boat to its roster start when it has been outside the
target survey area (grown by a margin) for a few seconds. The group ``requires`` the boats
and follows CAMP like the scorer does.
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch.substitutions import TextSubstitution
from marine_simulation import demo_support


def launch_setup(context, *args, **kwargs):
    """Return the keeper node; refuse a target or roster file that is not there."""
    def arg(name: str) -> str:
        return LaunchConfiguration(name).perform(context)

    target_file = arg('target_area_file')
    if target_file:
        target_file = os.path.abspath(os.path.expanduser(target_file))
        demo_support.require_file(target_file, 'target_area_file')
    roster_file = arg('roster_file')
    if roster_file:
        roster_file = os.path.abspath(os.path.expanduser(roster_file))
        demo_support.require_file(roster_file, 'roster_file')
    numbers = {}
    for name in ('margin_m', 'grace_s', 'cooldown_s', 'stale_s'):
        text = arg(name)
        if text:
            try:
                numbers[name] = float(text)
            except ValueError:
                raise ValueError('%s must be a number, got %r' % (name, text)) from None
    return [demo_support.boat_keeper_node(arg('boats'), roster_file, target_file, **numbers)]


def generate_launch_description():
    def declare(name, text):
        return DeclareLaunchArgument(name, default_value=TextSubstitution(text=''),
                                     description=text)

    return LaunchDescription([
        declare('boats', 'Comma separated boat names to keep (default: the whole roster).'),
        declare('roster_file', 'Boat roster the default boats come from (default: the '
                               'installed roster).'),
        declare('target_area_file', 'Saved CAMP .json holding the target survey area '
                                    '(default: the installed demo polygon).'),
        declare('margin_m', 'Metres around the survey area a boat may wander (default: the '
                            "keeper's %g)." % demo_support.BOAT_KEEPER_MARGIN_M),
        declare('grace_s', 'Seconds a boat must be outside before it is reset.'),
        declare('cooldown_s', 'Seconds after a reset during which the boat is left alone.'),
        declare('stale_s', 'A fix older than this is no evidence of where the boat is.'),
        OpaqueFunction(function=launch_setup),
    ])
