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
The joystick watchdog's decisions: who drives a demo boat, and what it does on its own.

A boat is driven by its pad while somebody touches it. When nobody has for ``idle_timeout``
seconds, or there is no pad, the boat switches to ``autonomous`` and runs the survey of its
section; the first touch of the pad hands it back to ``manual`` at once and stops the survey.
Handing it over again restarts the whole section from its first line (a deliberate
simplification: nothing is paused or resumed).

This module is a state machine with no ROS in it. Time is passed in (seconds, any epoch), inputs
arrive through the ``on_*`` methods, and every method returns the actions the caller must
perform, as a list of ``(kind, text)``: ``('mode', 'manual' | 'autonomous' | 'standby')`` is a
String for ``<boat>/piloting_mode``, ``('command', text)`` one for
``<boat>/marine/mission_manager/command``, ``('helm', '<throttle> <rudder>')`` a Helm the
boat is to be given directly (the aground recovery, below), and ``('reset', '')`` the
simulator's per-boat reset (the boat reappears at its start, at rest). Nothing here reads a
clock or a topic, so the tests drive it with fake Joy messages.

A boat that runs aground while surveying (``on_aground``: a terrain or charted-object contact
from the simulator, or a line the navigator recorded failed within ``contact_window_s`` of
one) is recovered: the helm is put in ``standby`` (so neither the pad nor nav2 drives), the
mission is cleared, the boat is given reverse helm (``recover_throttle``) until it is back on
free water of the costmap map (``on_water``: the caller's map lookup of the boat's position),
for at least ``recover_reverse_s`` and at most ``recover_max_reverse_s``, then zero helm for
``recover_hold_s`` so it settles astern of what it hit, then it is
``autonomous`` again and the REMAINING lines of the section are sent (``resume``): the
lines not yet done, less the one the boat hit something on, which counts as failed. Sending
the whole section again sent the boat back to its first line after every contact, and
re-running the line it hit sent it back onto the same shore. A line the navigator recorded
failed with nothing hit is only logged: the behaviour tree records it failed itself
(``SetTaskFailed``) and goes on to the next line, the follower's stall monitor ends a line
that makes no progress, and a resend of the section on every such failure restarted the
section over and over (clownfish ended a five-minute run at 0 of 12 lines, 2026-10-22). A
blind reverse with nothing hit is not wanted either: it put a boat into the piers astern of
its line (run 10 of 2026-10-21). At most ``recover_max`` recoveries per hand-over; after
that, with ``teleport_when_stuck``, the boat is sent back to its start (``('reset', '')``,
the simulator's per-boat reset) and handed over again after the usual idle time, as it is
when a section ends with every line failed; without it the boat is left to the navigator's
own failure handling (and the boat keeper, which resets a boat that strays).

Why free water and not a fixed time: the map marks water shallower than 1 m at MLLW as
occupied, and nav2's planner refuses to plan from an occupied cell, so a boat that touched
bottom (always inside the map's obstacles) and backed off for a fixed 6 s, not far enough
after the simulator's soft grounding ploughed it 13 to 30 m into the shoal, failed every
lead-in transit at the planner until the section ended all failed (bluefin, 2026-10-22).
Without a free-water answer (no map, no recent position) the reverse is the fixed
``recover_reverse_s`` as before. A reverse that reaches ``recover_max_reverse_s`` without free
water spends one more recovery (none left: the teleport). The same check runs before ANY
send (a hand-over, a resume, a repeat): a boat known to be off free water is backed out first,
as a recovery, since its lines would only fail at the planner (beluga, 2026-10-22: a visitor
drove it into the mud, and at the hand-over every transit failed).

The lines are counted per SECTION (``lines_total``, ``lines_done``, ``lines_failed`` in the
state): a resumed mission carries some of the section's lines under new task ids, and its
lines are mapped back to their place in the section, so "every line of the section failed"
and the totals mean the section, not the last send.
"""

import dataclasses
import json
from typing import Callable, List, Optional, Sequence, Tuple

Action = Tuple[str, str]

# controller states
BOOT = 'BOOT'                  # no pad seen yet, not yet past the missing-pad grace
MANUAL = 'MANUAL'              # a pad is there; the boat is the pad's
AUTONOMOUS = 'AUTONOMOUS'      # the boat surveys its section

# mission states (only while AUTONOMOUS)
NOT_LOADED = 'NOT_LOADED'
LOADING = 'LOADING'            # sent, waiting for mission_manager to report the tasks
RUNNING = 'RUNNING'
COMPLETE = 'COMPLETE'
NO_AREA = 'NO_AREA'            # nothing to survey: no area has arrived (or it cannot be split)
RECOVERING = 'RECOVERING'      # aground: backing off before the section is sent again

RECOVER_HELM = '-0.5 0.0'      # the Helm of a recovery at the default throttle: half reverse
HOLD_HELM = '0.0 0.0'          # the Helm of the hold after it: no thrust, rudder amidships
WATER_STALE_S = 2.0            # a free-water answer older than this is no answer
RECOVER_LOG_S = 5.0            # s between the "backing off" progress lines of a reverse

BASELINE_KEEP_SECONDS = 60.0   # a pad back within this keeps the rest state it had
STARTUP_CLEAR_DELAY = 1.0      # s after start before the clear_tasks that empties a predecessor's
CLEAR_REPEATS = 2              # extra clear_tasks after the first (the topic is volatile)

REASON_IDLE = 'idle'
REASON_PAD_MISSING = 'pad_missing'


@dataclasses.dataclass
class Params:
    """The watchdog's parameters (the demo values are in ``config/demo_params.yaml``)."""

    idle_timeout: float = 30.0          # s without activity before the boat surveys
    missing_pad_grace: float = 10.0     # s after start without any Joy message
    pad_lost_timeout: float = 3.0       # s of Joy silence that mean the pad is gone
    activity_threshold: float = 0.05    # axis distance from the pad's rest that counts
    activity_axes: Tuple[int, ...] = ()  # the axes that count as activity (empty: every axis)
    rest_relearn_s: float = 3.0         # s the counted axes must be still to become the rest
    rest_relearn_bound: float = 0.2     # ... and only an axis this close to 0 is relearned
    tf_settle: float = 3.0              # s the boat's map frame must have been there
    command_gap: float = 2.0            # s between commands (mission_manager reads depth 1)
    resend_period: float = 15.0         # s without an acknowledgement before sending again
    unavailable_after: float = 120.0    # s without one before the state says so
    tasks_silence: float = 60.0         # s of silence from a running mission before a re-send
    reconcile_after: float = 2.0        # s the heartbeat may disagree before a re-publish
    reconcile_period: float = 1.0       # s between re-publishes
    on_complete: str = 'repeat'         # 'repeat' sends the section again, 'hold' stays
    repeat_delay: float = 10.0          # s between the end of a section and its repeat
    failed_repeat_delay: float = 120.0  # s before repeating a section whose every line failed
    recover_reverse_s: float = 4.0      # s of reverse at least after running aground (0: none)
    recover_max_reverse_s: float = 20.0  # s of reverse at most, waiting for free water
    recover_throttle: float = -0.5      # the reverse's throttle (-1.0: full astern)
    recover_hold_s: float = 0.0         # s of zero helm after the reverse, before the resend
    recover_max: int = 3                # recoveries per hand-over before the boat is left alone
    contact_window_s: float = 10.0      # a failed line this soon after a contact backs off first
    teleport_when_stuck: bool = False   # no recovery left, or every line failed: restart

    def validate(self) -> None:
        """Raise ``ValueError`` for a value the machine cannot work with."""
        positive = ('idle_timeout', 'missing_pad_grace', 'pad_lost_timeout', 'command_gap',
                    'resend_period', 'unavailable_after', 'tasks_silence', 'reconcile_after',
                    'reconcile_period')
        for name in positive:
            if not getattr(self, name) > 0.0:
                raise ValueError('%s must be greater than zero' % name)
        for name in ('activity_threshold', 'rest_relearn_s', 'rest_relearn_bound', 'tf_settle',
                     'repeat_delay', 'failed_repeat_delay',
                     'recover_reverse_s', 'recover_max_reverse_s', 'recover_hold_s',
                     'recover_max', 'contact_window_s'):
            if not getattr(self, name) >= 0.0:
                raise ValueError('%s must not be negative' % name)
        if any(int(axis) != axis or axis < 0 for axis in self.activity_axes):
            raise ValueError('activity_axes must be axis numbers (0 or more), got %r'
                             % (self.activity_axes,))
        if not -1.0 <= self.recover_throttle < 0.0:
            raise ValueError('recover_throttle must be a reverse throttle, -1.0 to below 0, '
                             'got %r' % (self.recover_throttle,))
        if self.on_complete not in ('repeat', 'hold'):
            raise ValueError("on_complete must be 'repeat' or 'hold'")


def is_active(axes: Sequence[float], buttons: Sequence[int], baseline_axes: Sequence[float],
              previous_axes: Sequence[float], previous_buttons: Sequence[int],
              threshold: float, counted: Sequence[int] = ()) -> bool:
    """
    Return whether a Joy message shows somebody touching the pad.

    Any button that is pressed or that differs from the previous message (a button counts
    whatever the learned rest state is: one held when the pad appeared is still input), any
    counted axis farther than ``threshold`` from its rest value, or any counted axis that moved
    more than ``threshold`` since the previous message. ``counted`` are the axis numbers that
    count (empty: every axis; a number the pad does not have is ignored): the demo counts only
    the sticks joy_to_helm drives with, since an xpad trigger reads 0.0 until it is first
    pressed and rests at +1.0 after, so a rest learned before that press is wrong for good.
    Rest is the first message after the pad appeared (and is relearned by ``WatchdogCore``
    when the pad is still); a held stick is far from rest, and the autorepeat copies of an
    untouched pad never differ from either.
    """
    if any(buttons) or list(buttons) != list(previous_buttons):
        return True
    if len(axes) != len(baseline_axes) or len(axes) != len(previous_axes):
        return True
    for i in (counted or range(len(axes))):
        if i >= len(axes):
            continue
        if abs(axes[i] - baseline_axes[i]) > threshold or \
                abs(axes[i] - previous_axes[i]) > threshold:
            return True
    return False


class WatchdogCore:
    """
    The state machine of one boat.

    ``mission`` is called as ``mission(generation, nonce, lines)`` when a section is to be sent
    and returns ``(command text, set task id, [line task ids])``, or raises ``ValueError`` when
    the area cannot be surveyed (the state then says ``NO_AREA``). ``lines`` is ``None`` for
    the whole section, planned afresh (its line ids, in running order, number the section's
    lines from 0), or a list of those numbers: only those lines of the section last planned,
    in that order, with one line id each (a resume after a recovery). A resume the caller
    cannot make (``ValueError``) is replaced by the whole section. ``generation`` and ``nonce``
    make the task ids of every send unique, so feedback of an earlier send is never taken for
    the current one. ``nonce`` is the instance's (a process that is restarted starts again at
    generation 1, and mission_manager may still report the ids of the instance before it), so
    the caller must put it into the ids. A new instance also assumes its predecessor left a
    mission loaded: it sends ``clear_tasks`` shortly after it starts, or at the first touch of
    the pad, whichever comes first.
    """

    def __init__(self, params: Params, start: float,
                 mission: Callable[[int, str], Tuple[str, str, List[str]]],
                 log: Callable[[str], None] = lambda text: None, nonce: str = ''):
        params.validate()
        self.p = params
        self.mission = mission
        self.log = log
        self.nonce = nonce
        self.start = start
        self.state = BOOT
        self.reason = ''
        self.mission_state = NOT_LOADED
        self.generation = 0
        self.has_area = False
        self.area_error = ''
        self._set_id = ''
        self._line_ids: List[str] = []
        self._done = set()
        self._failed = set()
        # the section the current mission belongs to: how many lines it has, which of them
        # are done and failed (numbers in the section, across resumes), the section number
        # of each line of the current mission, and the lines a resume is to send (None: the
        # whole section)
        self._section_size = 0
        self._section_done = set()
        self._section_failed = set()
        self._lines_of: List[int] = []
        self._resume: Optional[List[int]] = None
        self._seen_at = 0.0
        self._sent_at: Optional[float] = None
        self._first_sent_at: Optional[float] = None
        self._last_command = -1e9
        self._completed_at: Optional[float] = None
        # the pad
        self._last_joy: Optional[float] = None
        self._baseline: Optional[tuple] = None
        self._previous: Optional[tuple] = None
        self._still_ref: Optional[tuple] = None     # the axes the pad has been still at ...
        self._still_since: Optional[float] = None   # ... since this time
        self._last_activity: Optional[float] = None
        # the helm and the frame
        self._heartbeat_mode: Optional[str] = None
        self._mismatch_since: Optional[float] = None
        self._last_publish = -1e9
        self._yielded = False
        self._tf_since: Optional[float] = None
        self._announce = False
        # a command went out that mission_manager may still hold; a restarted watchdog cannot
        # know what its predecessor left there
        self._may_be_loaded = True
        self._startup_clear = True        # the clear_tasks of the start has not gone out yet
        self._clears_left = 0             # repeats of a clear_tasks still to send
        self._next_clear = 0.0
        self._unavailable_logged = False
        # the aground recovery: attempts this hand-over, and the phases of the current one
        # (_reset_recovery)
        self._recoveries = 0
        self._recover_started: Optional[float] = None
        self._recover_until: Optional[float] = None      # the minimum reverse ends
        self._recover_cap_at: Optional[float] = None     # the reverse gives up
        self._hold_until: Optional[float] = None         # set: reversed, holding still
        self._recover_logged_at = 0.0
        # the last free-water answer (on_water): (time, free, metres to go)
        self._water: Optional[Tuple[float, Optional[bool], Optional[float]]] = None
        self._recovery_exhausted_logged = False
        self._last_contact_at: Optional[float] = None
        self._teleports = 0
        self.changes = 0            # bumped on every change a state message should carry

    # -- inputs ------------------------------------------------------------------------------

    def on_joy(self, now: float, axes: Sequence[float], buttons: Sequence[int]) -> List[Action]:
        """Take a Joy message; hand the boat back to the pad when it shows activity."""
        axes, buttons = tuple(axes), tuple(buttons)
        present = self.pad_present(now)
        gap = None if self._last_joy is None else now - self._last_joy
        self._last_joy = now
        appeared = not present
        # The first message after the pad appeared is its rest state, but a pad that came back
        # after a short gap keeps the rest state it had: a stick held through a dropout is
        # input, not a new rest.
        keep = (self._baseline is not None and gap is not None and gap < BASELINE_KEEP_SECONDS
                and len(axes) == len(self._baseline[0]))
        fresh = self._baseline is None or (appeared and not keep)
        if fresh:
            self._baseline = (axes, buttons)
            self._previous = (axes, buttons)
            self._still_ref, self._still_since = axes, now
        else:
            self._relearn_rest(now, axes, buttons)
        if appeared:
            self._last_activity = now           # the pad was seen just now, touched or not
        if fresh:
            active = any(buttons)               # axes have no rest value to compare with yet
        else:
            active = is_active(axes, buttons, self._baseline[0], self._previous[0],
                               self._previous[1], self.p.activity_threshold,
                               self.p.activity_axes)
        self._previous = (axes, buttons)
        if not active:
            if self.state == BOOT:
                self._to(MANUAL, '', now)
            return []
        self._last_activity = now
        self._yielded = False
        if self.state == AUTONOMOUS:
            return self._take_over(now)
        actions: List[Action] = []
        if self.state == BOOT:
            self._to(MANUAL, '', now)
            if self._startup_clear:
                actions = self._clear(now)
        return actions

    def _relearn_rest(self, now: float, axes: tuple, buttons: tuple) -> None:
        """
        Adopt the pad's current axes as its rest once it has been still for long enough.

        Still means no button pressed and no counted axis more than ``activity_threshold`` from
        where it was when the stillness began, for ``rest_relearn_s``. Only an axis within
        ``rest_relearn_bound`` of 0 (a stick's centre) is relearned: a worn stick that rests at
        0.08, or a rest learned while a stick was held, heals in seconds, while a stick held
        still at a deflection stays far from its rest, so it stays activity and the boat stays
        the pad's for as long as it is held.
        """
        threshold = self.p.activity_threshold
        counted = [i for i in (self.p.activity_axes or range(len(axes))) if i < len(axes)]
        ref = self._still_ref
        if any(buttons) or ref is None or len(ref) != len(axes) or \
                any(abs(axes[i] - ref[i]) > threshold for i in counted):
            self._still_ref, self._still_since = axes, now
            return
        if self.p.rest_relearn_s <= 0.0 or now - self._still_since < self.p.rest_relearn_s:
            return
        rest = list(self._baseline[0])
        if len(rest) != len(axes):
            return
        healed = []
        for i in counted:
            if abs(axes[i]) < self.p.rest_relearn_bound:
                if abs(axes[i] - rest[i]) > threshold:
                    healed.append('%d: %.2f -> %.2f' % (i, rest[i], axes[i]))
                rest[i] = axes[i]
        self._baseline = (tuple(rest), self._baseline[1])
        if healed:
            self.log('pad still for %.0f s: new rest for axis %s'
                     % (now - self._still_since, ', '.join(healed)))

    def on_heartbeat(self, now: float, mode: str) -> List[Action]:
        """Take the helm's reported piloting mode."""
        if mode == 'standby' and self._heartbeat_mode != 'standby' and not self._expects(mode):
            self._yielded = True
            self.log('helm_manager reports standby; staying out until the pad is touched')
        elif mode != 'standby':
            self._yielded = False
        self._heartbeat_mode = mode
        return []

    def on_tasks(self, now: float, tasks: Sequence[Tuple[str, bool, str]]) -> List[Action]:
        """Take the mission tasks mission_manager reports: ``(id, done, status)`` each."""
        if not tasks or self.state != AUTONOMOUS or self.mission_state in (NOT_LOADED, NO_AREA):
            return []
        by_id = {t[0]: t for t in tasks}
        wanted = [self._set_id] + self._line_ids
        if not all(i in by_id for i in wanted):
            return []
        self._seen_at = now
        newly_failed = []
        for position, line in enumerate(self._line_ids):
            _, done, status = by_id[line]
            if done:
                self._done.add(line)               # monotonic: a stale list never undoes it
                self._section_done.add(self._lines_of[position])
                if 'fail' in (status or '').lower() and line not in self._failed:
                    self._failed.add(line)
                    self._section_failed.add(self._lines_of[position])
                    newly_failed.append(self._lines_of[position])
        if self.mission_state == LOADING:
            self._first_sent_at = None      # taken: the next wait for the navigator starts anew
            self._mission_state(RUNNING)
            self.log('mission %s is running (%d lines)' % (self._set_id, len(self._line_ids)))
        if self.mission_state == RUNNING and len(self._done) == len(self._line_ids):
            return self._finish_section(now)
        if newly_failed and self.mission_state == RUNNING:
            return self.on_line_failed(now, newly_failed)
        return []

    def on_line_failed(self, now: float, lines: Sequence[int] = ()) -> List[Action]:
        """
        Take a line the navigator gave up: back off after a recent contact, else carry on.

        ``lines`` are the section numbers of the lines that failed (for the log). A failed
        line right after a contact means the boat is held by what it hit, so the aground
        recovery runs and then the remaining lines are sent. With no contact in
        ``contact_window_s`` (a planner refusal, a follower stall) nothing holds the boat:
        the behaviour tree has recorded the line failed and goes on with the next one, so
        the mission is left alone and the failure only logged. That spends no recovery.
        """
        if self._last_contact_at is not None \
                and now - self._last_contact_at <= self.p.contact_window_s:
            return self.on_aground(now, 'a line failed after a contact', contact=False)
        if self.state != AUTONOMOUS or self.mission_state not in (LOADING, RUNNING):
            return []
        left = len(self._line_ids) - len(self._done)
        self.log('line %s of %s failed, nothing hit: the mission goes on (%d of its lines '
                 'left; section: %d of %d done, %d failed)'
                 % (', '.join(str(n + 1) for n in lines) or '?', self._set_id, left,
                    len(self._section_done), self._section_size, len(self._section_failed)))
        return []

    def _section_all_failed(self) -> bool:
        return self._section_size > 0 and len(self._section_failed) >= self._section_size

    def _finish_section(self, now: float) -> List[Action]:
        """Mark the section complete (every line done or failed); teleport if all failed."""
        self._mission_state(COMPLETE)
        self._completed_at = now
        self._recoveries = 0
        self.log('section %s complete (%d lines, %d failed)'
                 % (self._set_id or 'resume', self._section_size, len(self._section_failed)))
        if self.p.teleport_when_stuck and self._section_all_failed():
            return self._teleport(now, 'every line of the section failed')
        return []

    def _remaining(self, skip_current: bool) -> Optional[List[int]]:
        """
        Return the section numbers of the current mission's lines not done yet, in order.

        ``skip_current`` drops the first of them, the line under way, and counts it failed:
        a contact ended it, and running it again would send the boat back onto what it hit.
        Without a mission (none sent yet) there is nothing to resume from: the whole section.
        """
        if not self._line_ids:
            return None
        left = [self._lines_of[i] for i, line in enumerate(self._line_ids)
                if line not in self._done]
        if skip_current and left:
            self._section_done.add(left[0])
            self._section_failed.add(left[0])
            left = left[1:]
        return left

    def _spend_recovery(self, now: float, what: str) -> Optional[List[Action]]:
        """
        Use one recovery attempt; return the actions to take INSTEAD when none is left.

        ``None`` means an attempt was taken and the caller goes on with its recovery.
        """
        if self._recoveries >= self.p.recover_max:
            if self.p.teleport_when_stuck:
                return self._teleport(now, '%s, no recovery left (%d of %d used)'
                                      % (what, self._recoveries, self.p.recover_max))
            if not self._recovery_exhausted_logged:
                self._recovery_exhausted_logged = True
                self.log('%s: no recovery left (%d of %d used); leaving the boat to the '
                         'navigator' % (what, self._recoveries, self.p.recover_max))
            return []
        self._recoveries += 1
        return None

    def on_aground(self, now: float, what: str = 'aground', contact: bool = True) -> List[Action]:
        """
        Take a contact that stopped the boat (terrain, a charted object): back it off.

        While the boat surveys, start a recovery (``_start_recovery``): ``standby`` (nothing
        drives), the mission cleared, reverse helm until the boat is back on free water (or
        for ``recover_reverse_s`` without a free-water answer), a hold, then the remaining
        lines. A recovery already running, a boat not surveying, or the attempts spent:
        nothing. ``contact`` is False when ``on_line_failed`` comes here on the strength of an
        earlier contact, which is not to be counted as a new one.
        """
        if contact:
            self._last_contact_at = now
        if self.state != AUTONOMOUS or self.mission_state not in (LOADING, RUNNING):
            return []
        if self.p.recover_reverse_s <= 0.0:
            return []
        spent = self._spend_recovery(now, what)
        if spent is not None:
            return spent
        # a direct contact ends the line under way; a failed line after one is already done
        remaining = self._remaining(skip_current=contact)
        if remaining is not None:
            self._resume = remaining
        return self._start_recovery(now, what)

    def on_water(self, now: float, free: Optional[bool], to_go_m: Optional[float] = None) -> None:
        """
        Take whether the boat is on free water of the costmap map now.

        ``free`` is ``None`` when it cannot be told (no map, no recent position, a lookup
        that failed): the recovery then reverses for the fixed ``recover_reverse_s`` and the
        lines are sent wherever the boat is, as before there was a map. ``to_go_m`` is the
        distance to the nearest free cell, for the log only (``None``: not known). An answer
        older than ``WATER_STALE_S`` counts as ``None``.
        """
        self._water = (now, free, to_go_m)

    def _water_now(self, now: float) -> Tuple[Optional[bool], Optional[float]]:
        if self._water is None or now - self._water[0] > WATER_STALE_S:
            return None, None
        return self._water[1], self._water[2]

    def _reverse_helm(self) -> str:
        return '%g 0.0' % self.p.recover_throttle

    def _cap_s(self) -> float:
        return max(self.p.recover_max_reverse_s, self.p.recover_reverse_s)

    def _start_recovery(self, now: float, what: str) -> List[Action]:
        """
        Back the boat out: ``standby``, the mission cleared, reverse helm (a recovery is spent).

        The reverse lasts at least ``recover_reverse_s`` (a short push even when the boat is
        free already, so a keel in the mud comes unstuck), then until the boat is on free
        water of the map (``on_water``), at most ``recover_max_reverse_s``; without a
        free-water answer it ends at ``recover_reverse_s``, as it did before there was a map.
        Then ``recover_hold_s`` of zero helm, then the lines (``_recovery_tick``).
        """
        self._recover_started = now
        self._recover_until = now + self.p.recover_reverse_s
        self._recover_cap_at = now + self._cap_s()
        self._hold_until = None
        self._recover_logged_at = now
        self._mission_state(RECOVERING)
        self._reset_mission()
        self._mismatch_since = None
        self._last_publish = now
        free, to_go = self._water_now(now)
        if free is None:
            how = 'for %g s (no free-water answer: a fixed time)' % self.p.recover_reverse_s
        else:
            how = 'until free water (%s to go; %g to %g s)' % (
                self._to_go_text(free, to_go), self.p.recover_reverse_s, self._cap_s())
        self.log('%s: backing off %s at throttle %g, then %s (recovery %d of %d)'
                 % (what, how, self.p.recover_throttle, self._resume_text(), self._recoveries,
                    self.p.recover_max))
        return [('mode', 'standby')] + self._clear(now) + [('helm', self._reverse_helm())]

    @staticmethod
    def _to_go_text(free: Optional[bool], to_go: Optional[float]) -> str:
        if free:
            return '0 m'
        return '?' if to_go is None else '%.0f m' % to_go

    def _recovery_tick(self, now: float) -> Optional[List[Action]]:
        """
        Run the reverse and the hold of a recovery; ``None`` once it is over.

        Returns the actions of this tick while the recovery goes on (the helm every tick: the
        simulator forgets a helm after half a second). When it ends the mission state is
        ``NOT_LOADED`` (or the section is finished, or the boat teleported) and ``None`` says
        the caller goes on with the same tick.
        """
        if self._hold_until is None:
            elapsed = now - self._recover_started
            free, to_go = self._water_now(now)
            if now < self._recover_until:
                return [('helm', self._reverse_helm())]
            if free is None:
                self.log('reversed for %.1f s (no free-water answer: the fixed time)' % elapsed)
            elif free:
                self.log('back on free water after %.1f s of reverse' % elapsed)
            elif now >= self._recover_cap_at:
                self.log('not on free water after %.1f s of reverse (%s to go): giving up the '
                         'reverse' % (elapsed, self._to_go_text(free, to_go)))
                spent = self._spend_recovery(now, 'still not on free water after the reverse')
                if spent:
                    return spent                # no recovery left: the teleport
            else:
                if now - self._recover_logged_at >= RECOVER_LOG_S:
                    self._recover_logged_at = now
                    self.log('backing off until free water (%s to go, %.0f s so far)'
                             % (self._to_go_text(free, to_go), elapsed))
                return [('helm', self._reverse_helm())]
            self._hold_until = now + self.p.recover_hold_s
        if now < self._hold_until:
            return [('helm', HOLD_HELM)]
        self._reset_recovery()
        self.log('recovery done: %s' % self._resume_text())
        self._mission_state(NOT_LOADED)
        if self._resume is not None and not self._resume:
            return self._finish_section(now)        # nothing was left to run
        return None

    def _reset_recovery(self) -> None:
        self._recover_started = self._recover_until = None
        self._recover_cap_at = self._hold_until = None

    def _resume_text(self) -> str:
        if self._resume is None:
            return 'the section again'
        return 'the remaining %d of %d lines' % (len(self._resume), self._section_size)

    def _teleport(self, now: float, why: str) -> List[Action]:
        """
        Send a stuck boat back to its start: manual, the mission cleared, the simulator's reset.

        The boat is then the pad's (at rest on the starting line) and the usual idle time
        hands it over again, with a fresh recovery budget; the pad can also just take it.
        """
        self._teleports += 1
        self.log('%s: stuck, back to the start (teleport %d)' % (why, self._teleports))
        actions: List[Action] = [('mode', 'manual')] + self._clear(now) + [('reset', '')]
        self._to(MANUAL, '', now)
        self._mission_state(NOT_LOADED)
        self._reset_mission()
        self._reset_section()
        self._mismatch_since = None
        self._last_publish = now
        self._last_activity = now          # the idle time runs from the reset
        self._recoveries = 0
        self._reset_recovery()
        self._recovery_exhausted_logged = False
        return actions

    def on_world_reset(self, now: float) -> List[Action]:
        """
        Note that the whole demo was reset: every boat is at its start, the grid cleared.

        The reset is ``/asv_sim/sim_reset``, the operator's or the automatic one. A surveying
        boat drops what was left of its section, which the reset wiped, and sends the whole
        section again from its start (the next tick, as a hand-over does); a recovery
        under way is abandoned, since the boat is no longer where it grounded. A boat the pad
        drives is left to the pad; its next hand-over sends the whole section. This is not a
        teleport: none is counted and nothing goes to the simulator, which already reset.
        """
        self._reset_section()
        if self.state != AUTONOMOUS:
            self.log('the demo was reset: the next hand-over surveys the whole section')
            return []
        self.log('the demo was reset: surveying the whole section again from the start')
        self._reset_mission()
        self._recoveries = 0
        self._reset_recovery()
        self._recovery_exhausted_logged = False
        self._mismatch_since = None
        self._mission_state(NOT_LOADED if self.has_area else NO_AREA)
        return []

    def on_area(self, now: float) -> List[Action]:
        """Note that the area to survey changed: a section already sent is replaced."""
        if self.state == AUTONOMOUS and self.mission_state not in (NOT_LOADED, NO_AREA):
            self.log('the target area changed; sending the section again')
        self.has_area = True
        self.area_error = ''
        self._reset_section()           # a new area is a new section: no resume of the old one
        if self.mission_state in (NO_AREA, LOADING, RUNNING, COMPLETE):
            self._mission_state(NOT_LOADED)
        return []

    def on_tf(self, now: float, ready: bool) -> None:
        """Note whether the boat's map frame exists (mission_manager needs it to place a plan)."""
        if not ready:
            self._tf_since = None
        elif self._tf_since is None:
            self._tf_since = now

    # -- the clock ----------------------------------------------------------------------------

    def tick(self, now: float) -> List[Action]:
        """Decide what time alone causes; call it a few times a second."""
        actions: List[Action] = []
        if self.state == BOOT and now - self.start >= self.p.missing_pad_grace:
            self._to(AUTONOMOUS, REASON_PAD_MISSING, now)
            self.log('no pad after %g s: the boat surveys by itself' % self.p.missing_pad_grace)
        elif self.state == MANUAL:
            if not self.pad_present(now):
                self._to(AUTONOMOUS, REASON_PAD_MISSING, now)
                self.log('the pad stopped sending: the boat surveys by itself')
            elif now - (now if self._last_activity is None else self._last_activity) \
                    >= self.p.idle_timeout:
                self._to(AUTONOMOUS, REASON_IDLE, now)
                self.log('nobody touched the pad for %g s: the boat surveys by itself'
                         % self.p.idle_timeout)
        actions += self._clear_tick(now)
        sent: List[Action] = []
        if self.state == AUTONOMOUS:
            sent = self._autonomous_tick(now)
        if self._announce:
            # a decision of the clock is told to the helm at once, not after the reconcile wait
            # (unless the helm is in standby: that is respected until the pad is touched). The
            # section is planned first, so an area that cannot be split is never announced as
            # autonomous.
            self._announce = False
            if not self._yielded and self.desired_mode() is not None:
                self._last_publish = now
                actions.append(('mode', self.desired_mode()))
        actions += sent
        actions += self._reconcile(now)
        unavailable = self.navigator_unavailable(now)
        if unavailable != self._unavailable_logged:
            self._unavailable_logged = unavailable
            self.changes += 1
            self.log('the navigator has not taken the section for %g s; still trying'
                     % self.p.unavailable_after if unavailable else
                     'the navigator is answering again')
        return actions

    # -- queries ------------------------------------------------------------------------------

    def pad_present(self, now: float) -> bool:
        """Return whether Joy messages are arriving (the driver repeats an untouched pad)."""
        return self._last_joy is not None and now - self._last_joy < self.p.pad_lost_timeout

    def desired_mode(self) -> Optional[str]:
        """
        Return the piloting mode the watchdog wants, or ``None`` before it has decided.

        With nothing to survey (``NO_AREA``) the boat stays ``manual`` even in the autonomous
        state: ``autonomous`` is announced when there is a section to run.
        """
        if self.state == AUTONOMOUS and self.mission_state == NO_AREA:
            return 'manual'
        if self.state == AUTONOMOUS and self.mission_state == RECOVERING:
            return 'standby'
        return {MANUAL: 'manual', AUTONOMOUS: 'autonomous'}.get(self.state)

    def snapshot(self, now: float) -> dict:
        """Return the state as a plain dict (the node publishes it as JSON)."""
        return {
            'state': self.state, 'reason': self.reason, 'mission': self.mission_state,
            'generation': self.generation, 'set': self._set_id,
            'lines_total': self._section_size, 'lines_done': len(self._section_done),
            'lines_failed': len(self._section_failed),
            'lines_in_mission': len(self._line_ids),
            'pad_present': self.pad_present(now),
            'idle_s': round(now - self._last_activity, 1) if self._last_activity is not None
            and self.pad_present(now) else None,
            'helm_mode': self._heartbeat_mode,
            'navigator_unavailable': self.navigator_unavailable(now),
            'has_area': self.has_area, 'area_error': self.area_error,
            'recoveries': self._recoveries, 'teleports': self._teleports,
            'free_water': self._water_now(now)[0],
        }

    def navigator_unavailable(self, now: float) -> bool:
        """Return whether a section has been sent for too long without being taken."""
        return (self.mission_state == LOADING and self._first_sent_at is not None
                and now - self._first_sent_at >= self.p.unavailable_after)

    def snapshot_json(self, now: float) -> str:
        """Return ``snapshot`` as JSON text."""
        return json.dumps(self.snapshot(now), sort_keys=True)

    # -- internals ----------------------------------------------------------------------------

    def _expects(self, mode: str) -> bool:
        return self.desired_mode() == mode

    def _to(self, state: str, reason: str, now: float) -> None:
        if (state, reason) != (self.state, self.reason):
            self.state, self.reason = state, reason
            self.changes += 1
        if state == AUTONOMOUS:
            self._mission_state(NOT_LOADED if self.has_area else NO_AREA)
            self._mismatch_since = None
            self._announce = not self._yielded
            self._clears_left = 0       # no repeat may clear a section the boat is about to send
            self._reset_section()       # a hand-over starts the section from its first line
            self._recoveries = 0
            self._reset_recovery()
            self._recovery_exhausted_logged = False

    def _mission_state(self, state: str) -> None:
        if state != self.mission_state:
            special = (NO_AREA, RECOVERING)
            if self.state == AUTONOMOUS and (state in special or self.mission_state in special):
                self._announce = True       # the mode the helm should have just changed
            self.mission_state = state
            self.changes += 1

    def _take_over(self, now: float) -> List[Action]:
        """Hand back after a touch while autonomous: manual first, then stop the survey."""
        actions: List[Action] = [('mode', 'manual')]
        if self._may_be_loaded or self.mission_state in (LOADING, RUNNING, COMPLETE):
            actions += self._clear(now)
        self._to(MANUAL, '', now)
        self._mission_state(NOT_LOADED)
        self._reset_mission()
        self._reset_section()
        self._mismatch_since = None
        self._last_publish = now
        self.log('the pad was touched: the boat is back in manual and the survey is cleared')
        return actions

    def _clear(self, now: float) -> List[Action]:
        """Return a ``clear_tasks`` and schedule its repeats (the topic is volatile)."""
        self._last_command = now
        self._may_be_loaded = False
        self._startup_clear = False
        self._clears_left = CLEAR_REPEATS
        self._next_clear = now + self.p.command_gap
        return [('command', 'clear_tasks')]

    def _clear_tick(self, now: float) -> List[Action]:
        """Send the start-up clear, and the repeats of a clear, while the boat is not surveying."""
        if self.state == AUTONOMOUS:
            return []
        if self._startup_clear and now - self.start >= min(
                STARTUP_CLEAR_DELAY, self.p.missing_pad_grace / 2.0):
            self.log('clearing what an earlier instance may have left in mission_manager')
            return self._clear(now)
        if self._clears_left > 0 and now >= self._next_clear:
            self._clears_left -= 1
            self._next_clear = now + self.p.command_gap
            self._last_command = now
            return [('command', 'clear_tasks')]
        return []

    def _reset_mission(self) -> None:
        self._line_ids, self._set_id = [], ''
        self._done, self._failed = set(), set()
        self._lines_of = []
        self._sent_at = self._first_sent_at = self._completed_at = None

    def _reset_section(self) -> None:
        """Forget the section's tallies: the next send is the whole section, planned afresh."""
        self._section_size = 0
        self._section_done, self._section_failed = set(), set()
        self._resume = None

    def _autonomous_tick(self, now: float) -> List[Action]:
        actions: List[Action] = []
        if self.mission_state == NO_AREA:
            return actions      # waits for on_area: an area that cannot be split is not retried
        if self._yielded:
            return actions      # the helm is in standby: nothing to send until the pad is touched
        if self.mission_state == RECOVERING:
            if self._recover_started is None:     # cannot be; never reverse without an end
                self._mission_state(NOT_LOADED)
            else:
                going = self._recovery_tick(now)
                if going is not None:
                    return actions + going
        if self.mission_state == COMPLETE:
            delay = self.p.failed_repeat_delay if self._section_all_failed() \
                else self.p.repeat_delay
            completed = now if self._completed_at is None else self._completed_at
            if self.p.on_complete == 'repeat' and now - completed >= delay:
                self.log('repeating the section')
                self._reset_section()
                self._mission_state(NOT_LOADED)
            return actions
        if self.mission_state == RUNNING and now - self._seen_at >= self.p.tasks_silence:
            # what it last reported done stays done: the lines not done yet are sent again
            remaining = self._remaining(skip_current=False)
            if remaining:
                self._resume = remaining
            self.log('mission_manager has been silent for %g s; sending %s again'
                     % (self.p.tasks_silence, self._resume_text()))
            self._mission_state(NOT_LOADED)
        if self.mission_state == LOADING and self._sent_at is not None \
                and now - self._sent_at >= self.p.resend_period:
            self._mission_state(NOT_LOADED)
        if self.mission_state == NOT_LOADED:
            actions += self._send(now)
        return actions

    def _send(self, now: float) -> List[Action]:
        if self.p.recover_reverse_s > 0.0 and self._water_now(now)[0] is False:
            # the planner cannot plan from the map's obstacles (a pad drove the boat into the
            # shallows, a recovery gave up): back out first, then send (2026-10-22, beluga)
            spent = self._spend_recovery(now, 'not on free water before the lines')
            if spent is None:
                return self._start_recovery(now, 'not on free water before the lines')
            if spent:
                return spent                    # no recovery left: the teleport
        if self._tf_since is None or now - self._tf_since < self.p.tf_settle:
            return []           # mission_manager dies on a plan sent before the map frame exists
        if now - self._last_command < self.p.command_gap:
            return []
        subset = None if self._resume is None else list(self._resume)
        try:
            if subset is not None:
                try:
                    command, set_id, lines = self.mission(self.generation + 1, self.nonce,
                                                          subset)
                    if len(lines) != len(subset):
                        raise ValueError('%d line ids for %d lines' % (len(lines), len(subset)))
                except ValueError as error:
                    self.log('cannot resume the section (%s): the whole section instead'
                             % error)
                    self._reset_section()
                    subset = None
            if subset is None:
                command, set_id, lines = self.mission(self.generation + 1, self.nonce, None)
        except ValueError as error:
            self.area_error = str(error)
            self._mission_state(NO_AREA)
            self._reset_mission()
            self._reset_section()
            self.log('cannot plan the section: %s' % error)
            # an earlier section may still be loaded: the new area replaced it
            return self._clear(now) if self._may_be_loaded else []
        self.generation += 1
        self._set_id, self._line_ids = set_id, list(lines)
        self._done, self._failed = set(), set()
        if subset is None:
            self._section_size = len(lines)
            self._section_done, self._section_failed = set(), set()
            self._lines_of = list(range(len(lines)))
        else:
            self._lines_of = subset
        if self._first_sent_at is None:
            self._first_sent_at = now
        self._sent_at = now
        self._last_command = now
        self._may_be_loaded = True
        self._mission_state(LOADING)
        if subset is None:
            self.log('sending section %s (%d lines)' % (set_id, len(lines)))
        else:
            self.log('sending the remaining %d of %d lines of the section as %s (lines %s)'
                     % (len(lines), self._section_size, set_id,
                        ', '.join(str(n + 1) for n in subset)))
        return [('command', command)]

    def _reconcile(self, now: float) -> List[Action]:
        want = self.desired_mode()
        if want is None or self._yielded:
            return []
        if self._heartbeat_mode == want:
            self._mismatch_since = None
            return []
        if self._mismatch_since is None:
            self._mismatch_since = now
        waited = now - self._mismatch_since
        # before the first heartbeat the helm may simply not be up yet: ask now and then
        period = self.p.reconcile_period if self._heartbeat_mode is not None \
            else max(self.p.reconcile_period, 5.0)
        if waited >= self.p.reconcile_after and now - self._last_publish >= period:
            self._last_publish = now
            return [('mode', want)]
        return []
