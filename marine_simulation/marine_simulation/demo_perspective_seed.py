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
The seed arrangement of the demo's rqt window: the operator's vertical column.

``demo_perspective`` embeds this ``mainwindow`` group (geometry, dock state, toolbar areas) in
the shipped ``config/demo.perspective`` and in a generated perspective on a computer whose
``rqt_gui.ini`` holds no earlier demo perspective to carry the arrangement from, so a first
start comes up as the operator left it on 2026-10-21: Survey Coverage above the four Ping
Profiles, in one column down the right of the 3840 x 2160 screen. Both blobs are what
``QMainWindow.saveGeometry()`` / ``saveState()`` wrote, copied from
``~/.config/ros.org/rqt_gui.ini`` entry ``@demo-5a8b03a2.perspective`` on pickerel with
``QSettings`` (never hand-typed). ``restoreState`` tolerates docks the blob does not know (they
take a default place) and docks it names that do not exist, so the arrangement stays usable as
plugins come and go; ``restoreGeometry`` keeps the window on the available screen.

Regenerate from a host's settings (redirect the output over this file)::

    python3 -m marine_simulation.demo_perspective --seed-from <rqt_gui.ini> <@demo-....perspective>
"""

GEOMETRY_HEX = (
    '01d9d0cb0003000000000c870000002900000eef0000086400000c870000004e00000eef0000086400000000'
    '000000000f0000000c870000004e00000eef00000864'
)

STATE_HEX = (
    '000000ff00000000fd000000010000000300000269000007e7fc0100000001fc0000000000000269000000f9'
    '00fffffffc0200000005fb0000005e007200710074005f0063006f007600650072006100670065005f005f00'
    '7200710074005f0063006f007600650072006100670065005f005f0043006f00760065007200610067006500'
    '50006c007500670069006e005f005f0031005f005f0100000018000000e80000008200fffffffb0000007400'
    '7200710074005f00700069006e0067005f00700072006f00660069006c0065005f005f007200710074005f00'
    '700069006e0067005f00700072006f00660069006c0065005f005f00500069006e006700500072006f006600'
    '69006c00650050006c007500670069006e005f005f0032005f005f01000001060000019a0000008f00ffffff'
    'fb00000074007200710074005f00700069006e0067005f00700072006f00660069006c0065005f005f007200'
    '710074005f00700069006e0067005f00700072006f00660069006c0065005f005f00500069006e0067005000'
    '72006f00660069006c00650050006c007500670069006e005f005f0031005f005f01000002a6000001c30000'
    '008f00fffffffb00000074007200710074005f00700069006e0067005f00700072006f00660069006c006500'
    '5f005f007200710074005f00700069006e0067005f00700072006f00660069006c0065005f005f0050006900'
    '6e006700500072006f00660069006c00650050006c007500670069006e005f005f0033005f005f010000046f'
    '000001b40000008f00fffffffb00000074007200710074005f00700069006e0067005f00700072006f006600'
    '69006c0065005f005f007200710074005f00700069006e0067005f00700072006f00660069006c0065005f00'
    '5f00500069006e006700500072006f00660069006c00650050006c007500670069006e005f005f0034005f00'
    '5f0100000629000001d60000008f00ffffff000002690000000000000004000000040000000800000008fc00'
    '000001000000030000000100000036004d0069006e0069006d0069007a006500640044006f0063006b005700'
    '69006400670065007400730054006f006f006c0062006100720000000000ffffffff0000000000000000'
)

# Qt.ToolBarArea values as QSettings reads them back from the ini (strings).
TOOLBAR_AREAS = {'MinimizedDockWidgetsToolbar': '8'}
