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
The demo's automatic reset, without ROS: when is the demo reset because nobody is playing.

The demo is reset, exactly as the operator's one-click Reset of the ``rqt_sim_tide`` panel
does it (``scripts/demo_auto_reset.py`` runs the steps), when all of these hold:

- the reset is ``enabled``;
- every boat that runs has a watchdog state (``/<boat>/demo_watchdog/state``, latched JSON,
  published every second) no older than ``state_timeout_s``, and every one of them is
  ``AUTONOMOUS`` (a ``MANUAL`` or ``BOOT`` boat, or one with no state, blocks the reset);
- every boat has been ``AUTONOMOUS`` without a break for at least ``all_auto_hold_s``: a touch
  of a pad makes that boat ``MANUAL`` at once, which restarts its clock, and a state that goes
  stale restarts it too (the clock starts when ``AUTONOMOUS`` is first RECEIVED: a latched
  state found at start says nothing about since when);
- the scorer has published an assessment since the last reset, and the covered fraction of
  the target area, pooled over the areas (the latest assessment of each ``area.id``; the sum
  of ``area_covered`` over the sum of ``area_total``, sanitised as the coverage panel
  ``rqt_coverage`` does it, so it is the number the panel shows as covered), is at least
  ``coverage_threshold``;
- at least ``min_interval_s`` have passed since the last reset (this node's, or one seen on
  ``/asv_sim/sim_reset``: the operator's);
- no reset is under way.

A reset forgets every assessment held: a decision needs one published after it (the scorer
publishes its emptied result when it is reset), so neither an old assessment nor a scorer that
failed to reset can trigger the next one at once. Every reason the demo is not reset is a
``Decision`` with a stable ``key``, so the node logs a change of reason, not every tick.
"""

from dataclasses import asdict, dataclass, fields, replace
import json
import math
from typing import Callable, Dict, List, Optional, Sequence, Tuple

from marine_simulation import watchdog_core

AUTONOMOUS = watchdog_core.AUTONOMOUS
# The node: one for the demo, outside every boat's namespace (like demo_ais).
NODE_NAMESPACE = '/demo'
NODE_NAME = 'demo_auto_reset'
# Its latched JSON status (relative to the node's namespace: /demo/demo_auto_reset/state).
STATUS_TOPIC = NODE_NAME + '/state'
# What it reads: each boat's watchdog state and the scorer's assessment.
WATCHDOG_STATE_TOPIC = '/%s/demo_watchdog/state'
# The simulator node that must hear the reset (demo_boats_launch.py names it so, at /).
SIM_NODE_NAME = 'asv_sim'

# Decision keys, the reason the demo is (not) reset now.
KEY_DISABLED = 'disabled'
KEY_BUSY = 'busy'
KEY_NO_STATE = 'no_state'
KEY_NOT_AUTONOMOUS = 'not_autonomous'
KEY_NO_COVERAGE = 'no_coverage'
KEY_COVERAGE_LOW = 'coverage_low'
KEY_HOLD = 'hold'
KEY_INTERVAL = 'min_interval'
KEY_UNAVAILABLE = 'unavailable'
KEY_RESET = 'reset'


@dataclass(frozen=True)
class Params:
    """The automatic reset's live parameters (the demo values: ``config/demo_params.yaml``)."""

    enabled: bool = True
    coverage_threshold: float = 0.7     # covered fraction of the target area (0, 1]
    all_auto_hold_s: float = 30.0       # s every boat must have been AUTONOMOUS without a break
    min_interval_s: float = 120.0       # s at least between two resets
    state_timeout_s: float = 5.0        # s after which a boat's watchdog state counts as missing

    def validate(self) -> None:
        """Raise ``ValueError`` for a value the reset cannot work with."""
        if not isinstance(self.enabled, bool):
            raise ValueError('enabled must be true or false, got %r' % (self.enabled,))
        for name in ('coverage_threshold', 'all_auto_hold_s', 'min_interval_s',
                     'state_timeout_s'):
            value = getattr(self, name)
            if isinstance(value, bool) or not isinstance(value, (int, float)) \
                    or not math.isfinite(value):
                raise ValueError('%s must be a finite number, got %r' % (name, value))
        if not 0.0 < self.coverage_threshold <= 1.0:
            raise ValueError('coverage_threshold must be above 0 and at most 1 (a fraction of '
                             'the target area, not a percentage), got %r'
                             % self.coverage_threshold)
        for name in ('all_auto_hold_s', 'min_interval_s'):
            if getattr(self, name) < 0.0:
                raise ValueError('%s must not be negative, got %r' % (name, getattr(self, name)))
        if not self.state_timeout_s > 0.0:
            raise ValueError('state_timeout_s must be greater than zero, got %r'
                             % self.state_timeout_s)


PARAM_NAMES = tuple(f.name for f in fields(Params))


def params_from(values: Dict[str, object], base: Params = Params()) -> Params:
    """Return ``base`` with ``values`` (name: value) applied and validated; ints become floats."""
    unknown = set(values) - set(PARAM_NAMES)
    if unknown:
        raise ValueError('unknown parameter(s): %s' % ', '.join(sorted(unknown)))
    clean = {}
    for name, value in values.items():
        if name != 'enabled' and isinstance(value, int) and not isinstance(value, bool):
            value = float(value)
        clean[name] = value
    params = replace(base, **clean)
    params.validate()
    return params


@dataclass(frozen=True)
class Decision:
    """Whether to reset now, why (a stable ``key``), and the line to log."""

    reset: bool
    key: str
    text: str


def percent(fraction: float) -> str:
    """Return ``fraction`` as a whole percentage, ``'52 %'``."""
    return '%d %%' % math.floor(fraction * 100.0 + 1e-9)


def _clean_area(value) -> float:
    """Return a m^2 value, 0 for one that is not finite or negative (as ``rqt_coverage``)."""
    try:
        v = float(value)
    except (TypeError, ValueError, OverflowError):
        return 0.0
    return v if math.isfinite(v) and v >= 0.0 else 0.0


def _seconds(value: float) -> str:
    return '%d s' % math.floor(value + 1e-9)


class AutoResetCore:
    """Decide when the demo is reset; the node feeds it and runs the reset."""

    def __init__(self, boats: Sequence[str], params: Params = Params(),
                 log: Callable[[str], None] = None):
        boats = list(boats)
        if not boats:
            raise ValueError('the automatic reset needs the boats that run, got none')
        if len(set(boats)) != len(boats):
            raise ValueError('a boat is named twice: %s' % ', '.join(boats))
        for name in boats:
            if not isinstance(name, str) or not name:
                raise ValueError('a boat name must be a non-empty string, got %r' % (name,))
        params.validate()
        self.boats = boats
        self.params = params
        self.log = log or (lambda text: None)
        self._state: Dict[str, Optional[str]] = dict.fromkeys(boats, None)
        self._received: Dict[str, Optional[float]] = dict.fromkeys(boats, None)
        self._since: Dict[str, Optional[float]] = dict.fromkeys(boats, None)
        self._bad_logged: Dict[str, bool] = dict.fromkeys(boats, False)
        self._areas: Dict[str, Tuple[float, float]] = {}
        self.last_reset: Optional[float] = None
        self.in_progress = False
        self.resets = 0

    # -- inputs ----------------------------------------------------------------------------------

    def set_params(self, params: Params) -> None:
        """Take new (validated) parameters; raises ``ValueError`` and keeps the old ones."""
        params.validate()
        self.params = params

    def on_state(self, boat: str, text: str, now: float) -> None:
        """Take one watchdog state message (JSON text) of ``boat``; another boat's is ignored."""
        if boat not in self._state:
            return
        state = None
        try:
            data = json.loads(text)
        except (TypeError, ValueError):
            data = None
        if isinstance(data, dict) and isinstance(data.get('state'), str) and data['state']:
            state = data['state']
            self._bad_logged[boat] = False
        elif not self._bad_logged[boat]:
            self._bad_logged[boat] = True
            self.log('%s: a watchdog state without a state, counted as missing: %.80r'
                     % (boat, text))
        if state == AUTONOMOUS:
            if self._since[boat] is None or not self._fresh(boat, now):
                self._since[boat] = now
        else:
            self._since[boat] = None
        self._state[boat] = state
        self._received[boat] = now

    def on_coverage(self, area_id: str, area_total, area_covered) -> None:
        """Hold one assessment as the latest of its area."""
        total = _clean_area(area_total)
        covered = min(_clean_area(area_covered), total)
        self._areas[str(area_id)] = (total, covered)

    def on_reset(self, now: float) -> None:
        """Note a reset at ``now`` (this node's or another's): forget the assessments held."""
        self.last_reset = now
        self._areas.clear()

    def begin_reset(self, now: float) -> None:
        """Note that the node starts a reset now."""
        self.in_progress = True
        self.resets += 1
        self.on_reset(now)

    def end_reset(self) -> None:
        """Note that the node's reset has run all its steps."""
        self.in_progress = False

    # -- what is known ---------------------------------------------------------------------------

    def coverage(self) -> Optional[float]:
        """Return the pooled covered fraction since the last reset, or None (none, or no area)."""
        total = sum(t for t, _ in self._areas.values())
        if not (math.isfinite(total) and total > 0.0):
            return None
        return sum(c for _, c in self._areas.values()) / total

    def _fresh(self, boat: str, now: float) -> bool:
        received = self._received[boat]
        return received is not None and now - received <= self.params.state_timeout_s

    def boat_state(self, boat: str, now: float) -> Optional[str]:
        """Return the boat's watchdog state, or None when it has none or it is stale."""
        return self._state[boat] if self._fresh(boat, now) else None

    def autonomous_for(self, boat: str, now: float) -> Optional[float]:
        """Return how long the boat has been AUTONOMOUS without a break, or None."""
        if self.boat_state(boat, now) != AUTONOMOUS or self._since[boat] is None:
            return None
        return max(0.0, now - self._since[boat])

    # -- the decision ----------------------------------------------------------------------------

    def evaluate(self, now: float, unavailable: Sequence[str] = ()) -> Decision:
        """
        Return whether to reset the demo now, and why (not).

        ``unavailable`` names what the reset needs and the node cannot reach (the simulator's
        reset topic with no subscriber, a reset service that is not up): with any, a reset
        that is due is not started (half a reset, the boats back but the grid or the score not
        cleared, would come back at once).
        """
        p = self.params
        if not p.enabled:
            return Decision(False, KEY_DISABLED, 'automatic reset is off (enabled false)')
        if self.in_progress:
            return Decision(False, KEY_BUSY, 'a reset is under way')
        missing = [b for b in self.boats if self.boat_state(b, now) is None]
        if missing:
            return Decision(False, KEY_NO_STATE, 'not resetting: no watchdog state from %s'
                            % ', '.join(missing))
        others = ['%s %s' % (b, self.boat_state(b, now)) for b in self.boats
                  if self.boat_state(b, now) != AUTONOMOUS]
        if others:
            return Decision(False, KEY_NOT_AUTONOMOUS, 'not resetting: %s'
                            % ', '.join(others))
        covered = self.coverage()
        if covered is None:
            return Decision(False, KEY_NO_COVERAGE, 'not resetting: no coverage assessment %s'
                            % ('since the last reset' if self.last_reset is not None
                               else 'yet'))
        n = len(self.boats)
        boats = 'the boat' if n == 1 else 'all %d boats' % n
        if covered < p.coverage_threshold:
            return Decision(False, KEY_COVERAGE_LOW, 'not resetting: coverage %s, below %s'
                            % (percent(covered), percent(p.coverage_threshold)))
        held = min(self.autonomous_for(b, now) for b in self.boats)
        if held < p.all_auto_hold_s:
            return Decision(False, KEY_HOLD, 'not resetting yet: coverage %s, %s autonomous '
                            'for %s of %s' % (percent(covered), boats, _seconds(held),
                                              _seconds(p.all_auto_hold_s)))
        if self.last_reset is not None and now - self.last_reset < p.min_interval_s:
            return Decision(False, KEY_INTERVAL, 'not resetting yet: coverage %s and %s '
                            'autonomous, but the last reset was %s ago (minimum %s)'
                            % (percent(covered), boats, _seconds(now - self.last_reset),
                               _seconds(p.min_interval_s)))
        due = 'coverage %s and %s autonomous for %s' % (percent(covered), boats, _seconds(held))
        if unavailable:
            return Decision(False, KEY_UNAVAILABLE, '%s, but not resetting: %s'
                            % (due, '; '.join(unavailable)))
        return Decision(True, KEY_RESET, '%s: resetting the demo' % due)

    def snapshot(self, now: float, decision: Optional[Decision] = None) -> dict:
        """Return the state as a plain dict (the node publishes it as JSON)."""
        covered = self.coverage()

        def rounded(value):
            return None if value is None else round(value, 1)
        return {
            'params': asdict(self.params),
            'coverage': None if covered is None else round(covered, 4),
            'boats': {b: {'state': self.boat_state(b, now),
                          'autonomous_s': rounded(self.autonomous_for(b, now))}
                      for b in self.boats},
            'since_reset_s': rounded(None if self.last_reset is None
                                     else now - self.last_reset),
            'resets': self.resets,
            'in_progress': self.in_progress,
            'decision': None if decision is None else decision.key,
            'reason': None if decision is None else decision.text,
        }


def snapshot_json(snapshot: dict) -> str:
    """Return a snapshot as JSON text."""
    return json.dumps(snapshot, sort_keys=True)


# -- the reset: the steps of the rqt_sim_tide panel's Reset, in its order ----------------------

STEP_BOATS = 'boats'
STEP_GRID = 'grid'
STEP_SCORE = 'score'
STEP_WORDS = {STEP_BOATS: ('boats reset', 'boats NOT reset'),
              STEP_GRID: ('grid cleared', 'grid NOT cleared'),
              STEP_SCORE: ('score cleared', 'score NOT cleared')}


def report(steps: List[Tuple[str, bool, str]]) -> str:
    """Return the outcome of a reset, one clause per step (the panel's words)."""
    parts = []
    for step, ok, message in steps:
        text = STEP_WORDS[step][0 if ok else 1]
        if not ok and message:
            text += ' (%s)' % message
        parts.append(text)
    return '; '.join(parts)
