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
The demo's always-on recording: what is recorded, where, and the rules of the data directory.

Every run of the demo gets one new directory, ``~/data/logs/demo/<YYYYMMDD-HHMMSS>/`` (or
under ``$DEMO_LOG_ROOT``), holding the console log ``run_demo.sh`` writes (``console.log``) and
the bag (``bag/``, a rosbag2 MCAP recording, zstd-compressed chunks, split every
``split_seconds``). ``~/data/logs`` is data of record: nothing here ever deletes, prunes or
overwrites anything under it. A run directory is created, never reused (a name that exists
gets a ``-2``, ``-3`` ... suffix); a bag directory that exists is never written into (the next
free ``bag-2``, ``bag-3`` ... is used, which is also where a restarted recorder goes); and when
the disk has less than ``min_free_gb`` free the demo runs without recording.

What is recorded is ``config/demo_record.yaml``: regular expressions per boat (with ``{boat}``
for the boat's name, so no name is copied into the file) and for the whole demo, each matched
against a whole topic name, plus an exclude expression that keeps the big topics out even if
an include pattern were widened by mistake. ``include_regex`` turns them into the one
anchored expression ``ros2 bag record --regex`` takes for the boats of a run.
"""

import datetime
import math
import os
import re
import shutil
from typing import Iterable, List, Optional, Sequence, Tuple

import yaml

LOG_ROOT_VARIABLE = 'DEMO_LOG_ROOT'
RUN_DIR_VARIABLE = 'DEMO_RUN_DIR'
DEFAULT_LOG_PARTS = ('data', 'logs', 'demo')
STAMP_FORMAT = '%Y%m%d-%H%M%S'
BAG_NAME = 'bag'
CONSOLE_LOG_NAME = 'console.log'
# a second start within the same second, or a clock set back: suffixes, never a reuse
MAX_SUFFIX = 99
BOAT_PLACEHOLDER = '{boat}'
CONFIG_KEYS = ('split_seconds', 'min_free_gb', 'storage_preset', 'per_boat', 'global',
               'exclude')
GIB = 1024 ** 3


def log_root(environ=None, home: Optional[str] = None) -> str:
    """Return the root of the demo's run directories: ``$DEMO_LOG_ROOT`` or ~/data/logs/demo."""
    environ = os.environ if environ is None else environ
    given = environ.get(LOG_ROOT_VARIABLE, '')
    if given:
        return os.path.abspath(os.path.expanduser(given))
    home = home or environ.get('HOME') or os.path.expanduser('~')
    return os.path.join(home, *DEFAULT_LOG_PARTS)


def new_run_dir(root: str, now: Optional[datetime.datetime] = None) -> str:
    """
    Create and return a new, empty run directory under ``root``, named by the time.

    ``root`` and its parents are created as needed (``exist_ok``: they are shared by every
    run); the run directory itself is created with ``os.mkdir``, which fails on an existing
    name, so an earlier run's directory is never reused: a taken name gets the next free
    ``-2``, ``-3`` ... suffix. Raises ``OSError`` when no directory could be made.
    """
    os.makedirs(root, exist_ok=True)
    stamp = (now or datetime.datetime.now()).strftime(STAMP_FORMAT)
    for n in range(1, MAX_SUFFIX + 1):
        path = os.path.join(root, stamp if n == 1 else '%s-%d' % (stamp, n))
        try:
            os.mkdir(path)
        except FileExistsError:
            continue
        return path
    raise OSError('every run directory name for %s is taken under %s' % (stamp, root))


def next_bag_dir(run_dir: str) -> str:
    """
    Return the first bag directory name in ``run_dir`` that does not exist yet.

    ``bag``, then ``bag-2``, ``bag-3`` ... (a recorder restarted after a crash). rosbag2
    creates it and refuses an existing one itself; this only picks a name it will accept.
    Raises ``OSError`` when all are taken.
    """
    for n in range(1, MAX_SUFFIX + 1):
        path = os.path.join(run_dir, BAG_NAME if n == 1 else '%s-%d' % (BAG_NAME, n))
        if not os.path.lexists(path):
            return path
    raise OSError('every bag directory name is taken in %s' % run_dir)


def existing_ancestor(path: str) -> str:
    """Return ``path`` or its nearest parent that exists (where the disk is measured)."""
    path = os.path.abspath(path)
    while not os.path.exists(path):
        parent = os.path.dirname(path)
        if parent == path:
            break
        path = parent
    return path


def free_bytes(path: str, usage=shutil.disk_usage) -> int:
    """Return the bytes free to this user on the file system that holds (or will hold) path."""
    return usage(existing_ancestor(path)).free


def describe_free(free: int) -> str:
    """Return ``free`` bytes in words: GB with one decimal (GiB, as df -h counts)."""
    return '%.1f GB' % (free / GIB)


def check_free_space(path: str, min_free_gb: float,
                     usage=shutil.disk_usage) -> Tuple[bool, str]:
    """
    Return whether there is room to record under ``path``, and the line that says so.

    The demo is never stopped for this: below ``min_free_gb`` it runs without recording.
    """
    free = free_bytes(path, usage)
    where = existing_ancestor(path)
    if free < min_free_gb * GIB:
        return False, ('only %s free on the disk of %s, less than the %g GB the recording '
                       'needs: NOT RECORDING (the demo runs)'
                       % (describe_free(free), where, min_free_gb))
    return True, 'free disk space for the recording: %s on the disk of %s' % (
        describe_free(free), where)


# -- what is recorded ---------------------------------------------------------------------------

def _string_list(raw, key: str, problems: List[str]) -> List[str]:
    value = raw.get(key)
    if not isinstance(value, list) or not value or \
            not all(isinstance(v, str) and v.strip() for v in value):
        problems.append('%s must be a non-empty list of regular expressions' % key)
        return []
    return value


def load_config(path: str) -> dict:
    """
    Return the recording configuration of ``path`` (the ``record`` mapping), checked.

    Raises ``ValueError`` naming every problem: an unknown key, a pattern that is not a
    regular expression, a per-boat pattern without ``{boat}`` or a global one with it.
    """
    with open(path) as f:
        data = yaml.safe_load(f)
    raw = data.get('record') if isinstance(data, dict) else None
    if not isinstance(raw, dict):
        raise ValueError('%s: needs a top-level "record" mapping' % path)
    problems = ['unknown key %r' % k for k in raw if k not in CONFIG_KEYS]
    per_boat = _string_list(raw, 'per_boat', problems)
    shared = _string_list(raw, 'global', problems)
    exclude = _string_list(raw, 'exclude', problems)
    for p in per_boat:
        if BOAT_PLACEHOLDER not in p:
            problems.append('per_boat pattern %r has no %s' % (p, BOAT_PLACEHOLDER))
    for p in shared:
        if BOAT_PLACEHOLDER in p:
            problems.append('global pattern %r names %s; it belongs in per_boat'
                            % (p, BOAT_PLACEHOLDER))
    for p in per_boat + shared + exclude:
        try:
            re.compile(p.replace(BOAT_PLACEHOLDER, 'boat'))
        except re.error as error:
            problems.append('pattern %r is not a regular expression: %s' % (p, error))
    numbers = {}
    for key, default, low in (('split_seconds', 600, 60), ('min_free_gb', 5.0, 0.0)):
        value = raw.get(key, default)
        # .nan and .inf are floats too: a NaN min_free_gb would turn the free-space stop off
        if isinstance(value, bool) or not isinstance(value, (int, float)) or \
                not math.isfinite(value) or value < low:
            problems.append('%s must be a number of at least %g' % (key, low))
            value = default
        numbers[key] = value
    preset = raw.get('storage_preset', 'zstd_fast')
    if preset not in ('none', 'fastwrite', 'zstd_fast', 'zstd_small'):
        problems.append('storage_preset must be one of none, fastwrite, zstd_fast, zstd_small')
    if problems:
        raise ValueError('%s: %s' % (path, '; '.join(problems)))
    return {'per_boat': per_boat, 'global': shared, 'exclude': exclude,
            'split_seconds': int(numbers['split_seconds']),
            'min_free_gb': float(numbers['min_free_gb']), 'storage_preset': preset}


def topic_patterns(config: dict, names: Sequence[str]) -> List[str]:
    """Return the anchored pattern of every recorded topic for the boats ``names``, in order."""
    if not names:
        raise ValueError('no boats to record')
    patterns = []
    for name in names:
        for p in config['per_boat']:
            # str.replace, not format: a regular expression has braces of its own
            patterns.append('^%s$' % p.replace(BOAT_PLACEHOLDER, re.escape(name)))
    patterns.extend('^%s$' % p for p in config['global'])
    return patterns


def include_regex(config: dict, names: Sequence[str]) -> str:
    """
    Return the one expression ``ros2 bag record --regex`` takes for these boats.

    rosbag2 searches a topic name for the expression (``std::regex_search``), so every
    alternative is anchored at both ends. Written in the subset Python and ECMAScript
    (``std::regex``) read alike: groups, ``|``, ``?``, ``*``, ``+``, classes, escapes.
    """
    return '|'.join('(?:%s)' % p for p in topic_patterns(config, names))


def exclude_regex(config: dict) -> str:
    """Return the ``--exclude-regex`` expression: any of the exclude patterns, searched."""
    return '|'.join('(?:%s)' % p for p in config['exclude'])


def selected_topics(topics: Iterable[str], config: dict, names: Sequence[str]) -> List[str]:
    """Return the ``topics`` rosbag2 would record, as it decides (search, then exclude)."""
    include = re.compile(include_regex(config, names))
    exclude = re.compile(exclude_regex(config))
    return sorted(t for t in topics if include.search(t) and not exclude.search(t))


def record_command(bag_dir: str, config: dict, names: Sequence[str],
                   ros2: str = 'ros2', node_name: str = 'demo_recorder') -> List[str]:
    """Return the ``ros2 bag record`` command line of one recording into ``bag_dir``."""
    return [ros2, 'bag', 'record',
            '--output', bag_dir,
            '--storage', 'mcap',
            # zstd inside the MCAP chunks: every file is readable as it is, and one cut
            # short (a crash) loses only what was not yet written; no compression pass at the stop
            '--storage-preset-profile', config['storage_preset'],
            '--max-bag-duration', str(config['split_seconds']),
            '--regex', include_regex(config, names),
            '--exclude-regex', exclude_regex(config),
            '--node-name', node_name,
            # no terminal is read: the recorder runs in a session of its own
            '--disable-keyboard-controls']
