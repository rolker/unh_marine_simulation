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

"""Make the tests import the source package, not an installed copy."""

import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))


import pytest  # noqa: E402


@pytest.fixture(autouse=True)
def _never_the_real_data_logs(monkeypatch, tmp_path_factory):
    """
    Point every test's demo log root at a temporary directory.

    ``~/data/logs`` is data of record: no test may write there, whatever HOME it runs with.
    A test that needs another root sets ``DEMO_LOG_ROOT`` itself; ``DEMO_RUN_DIR`` from the
    caller's shell is never inherited.
    """
    monkeypatch.setenv('DEMO_LOG_ROOT', str(tmp_path_factory.mktemp('demo_logs')))
    monkeypatch.delenv('DEMO_RUN_DIR', raising=False)


@pytest.fixture(autouse=True)
def _each_test_is_a_first_start():
    """Forget that --camp-fresh and --rqt-fresh were honoured, so tests do not see each other."""
    try:
        from marine_simulation import demo_perspective, demo_support
    except ImportError:
        yield
        return
    demo_support._FRESH_APPLIED.clear()
    demo_perspective._FRESH_APPLIED.clear()
    yield
    demo_support._FRESH_APPLIED.clear()
    demo_perspective._FRESH_APPLIED.clear()
