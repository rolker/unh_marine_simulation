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

"""Tests of the joystick watchdog's state machine, driven with fake Joy messages."""

import json

from marine_simulation import watchdog_core as wc
import pytest

REST = ([0.0, 0.0, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0], [0] * 11)     # an Xbox pad, triggers at rest 1.0


def touched(throttle=0.8):
    axes = list(REST[0])
    axes[1] = throttle
    return axes, list(REST[1])


class Boat:
    """A watchdog core with a fake clock, a recorded output log and a fake mission."""

    def __init__(self, **params):
        self.now = 1000.0
        self.out = []
        self.log = []
        self.sent = []
        self.subsets = []           # the ``lines`` of every send (None: the whole section)
        self.counts = {}            # generation -> lines in that send
        self.water = None           # now -> (free, metres to go), fed before every tick
        self.timeline = []          # (time, action) of everything done
        self.core = wc.WatchdogCore(wc.Params(**params), self.now, self.mission, self.log.append)
        self.core.on_area(self.now)
        self.core.on_tf(self.now, True)

    def mission(self, generation, nonce='', lines=None):
        """Return a section of three lines; ``lines`` (section numbers) resumes some."""
        prefix = 'b_%ss%d' % (nonce, generation)
        count = 3 if lines is None else len(lines)
        ids = ['%s/%s_l%03d' % (prefix, prefix, n) for n in range(count)]
        text = 'replace_task mission_plan %s' % prefix
        self.sent.append(text)
        self.subsets.append(None if lines is None else list(lines))
        self.counts[generation] = count
        return text, prefix, ids

    def do(self, actions):
        self.out += actions
        self.timeline += [(self.now, a) for a in actions]
        return actions

    def run(self, seconds, joy=REST, step=0.1, heartbeat='follow'):
        """Advance time; send ``joy`` every step (None: no pad) and a heartbeat each second."""
        end = self.now + seconds
        while self.now < end - 1e-9:
            self.now += step
            if joy is not None:
                self.do(self.core.on_joy(self.now, *joy))
            if heartbeat == 'follow' and int(self.now * 10) % 10 == 0 and \
                    self.core.desired_mode() is not None:
                self.core.on_heartbeat(self.now, self.core.desired_mode())
            if self.water is not None:
                self.core.on_water(self.now, *self.water(self.now))
            self.do(self.core.tick(self.now))

    def take(self):
        out, self.out = self.out, []
        return out

    def tasks(self, gen, done=(), failed=()):
        """Feed mission_manager's report of generation ``gen``: every line, ``done`` finished."""
        rows = [('b_s%d' % gen, False, '')]
        for n in range(self.counts.get(gen, 3)):
            tid = 'b_s%d/b_s%d_l%03d' % (gen, gen, n)
            status = 'outcome: failed' if n in failed else ''
            rows.append((tid, n in done or n in failed, status))
        self.do(self.core.on_tasks(self.now, rows))


def test_an_idle_pad_hands_the_boat_to_autonomy_after_the_timeout():
    b = Boat(idle_timeout=30.0)
    b.run(29.0)
    assert b.core.state == wc.MANUAL
    assert b.take() == [('command', 'clear_tasks')] * 3     # only the start-up clear and repeats
    b.run(2.0)
    assert b.core.state == wc.AUTONOMOUS and b.core.reason == wc.REASON_IDLE
    out = b.take()
    assert out[0] == ('mode', 'autonomous')
    assert [k for k, _ in out].count('command') == 1
    assert b.sent == ['replace_task mission_plan b_s1']


def test_the_first_active_message_hands_back_in_that_callback_manual_first():
    b = Boat(idle_timeout=5.0)
    b.run(8.0)
    b.tasks(1)
    b.take()
    assert b.core.state == wc.AUTONOMOUS and b.core.mission_state == wc.RUNNING
    b.now += 0.1
    actions = b.core.on_joy(b.now, *touched())
    assert actions == [('mode', 'manual'), ('command', 'clear_tasks')]
    assert b.core.state == wc.MANUAL and b.core.mission_state == wc.NOT_LOADED


def test_handing_over_again_sends_the_whole_section_from_the_first_line():
    b = Boat(idle_timeout=5.0)
    b.run(8.0)
    b.tasks(1, done=(0, 1))
    b.now += 0.1
    b.core.on_joy(b.now, *touched())
    b.take()
    b.run(7.0)
    assert b.core.state == wc.AUTONOMOUS
    assert b.sent == ['replace_task mission_plan b_s1',
                      'replace_task mission_plan b_s2']
    b.tasks(2)
    assert b.core.snapshot(b.now)['lines_done'] == 0       # nothing is carried over


def test_a_boat_without_a_pad_surveys_after_the_grace():
    b = Boat(missing_pad_grace=10.0)
    b.run(9.0, joy=None)
    assert b.core.state == wc.BOOT
    b.run(2.0, joy=None)
    assert b.core.state == wc.AUTONOMOUS and b.core.reason == wc.REASON_PAD_MISSING
    assert [a for a in b.take() if a != ('command', 'clear_tasks')][0] == ('mode', 'autonomous')


def test_a_pad_that_stops_sending_hands_the_boat_to_autonomy():
    b = Boat(pad_lost_timeout=3.0, idle_timeout=100.0)
    b.run(5.0)
    assert b.core.state == wc.MANUAL
    b.run(3.5, joy=None)
    assert b.core.state == wc.AUTONOMOUS and b.core.reason == wc.REASON_PAD_MISSING


def test_a_pad_plugged_in_later_does_not_take_a_boat_that_surveys():
    b = Boat(missing_pad_grace=2.0)
    b.run(5.0, joy=None)
    assert b.core.state == wc.AUTONOMOUS
    b.take()
    b.run(5.0, joy=REST)            # appears, untouched, triggers at rest 1.0
    assert b.core.state == wc.AUTONOMOUS


def test_touching_a_late_pad_takes_the_boat():
    b = Boat(missing_pad_grace=2.0)
    b.run(5.0, joy=None)
    b.run(1.0, joy=REST)
    b.take()
    b.now += 0.1
    assert ('mode', 'manual') in b.core.on_joy(b.now, *touched())
    assert b.core.state == wc.MANUAL


def test_autorepeat_copies_of_an_untouched_pad_are_never_activity():
    b = Boat(idle_timeout=10.0)
    b.run(9.0, joy=([0.0, 0.0, -1.0, 0.0, 0.0, -1.0, 0.0, 0.0], [0] * 11))   # other rest values
    assert b.core.snapshot(b.now)['idle_s'] >= 8.9


@pytest.mark.parametrize('axes, buttons', [
    ([0.0, 0.06, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0], [0] * 11),             # a stick just past 0.05
    ([0.0, 0.0, 1.0, 0.0, 0.0, 0.5, 0.0, 0.0], [0] * 11),              # a trigger pulled
    ([0.0, 0.0, 1.0, 0.0, 0.0, 1.0, 1.0, 0.0], [0] * 11),              # the d-pad
    ([0.0] * 2 + [1.0] + [0.0] * 5, [1] + [0] * 10),                   # a button
])
def test_anything_beyond_the_threshold_or_any_button_is_activity(axes, buttons):
    b = Boat(idle_timeout=5.0)
    b.run(8.0)
    b.take()
    b.now += 0.1
    assert ('mode', 'manual') in b.core.on_joy(b.now, axes, buttons)


def test_a_small_wobble_below_the_threshold_is_not_activity():
    b = Boat(idle_timeout=5.0)
    b.run(1.0)
    b.now += 0.1
    b.core.on_joy(b.now, [0.0, 0.04, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0], [0] * 11)
    assert b.core.snapshot(b.now)['idle_s'] >= 1.0      # the clock was not reset


def test_a_held_stick_keeps_the_boat_manual():
    b = Boat(idle_timeout=5.0)
    b.run(1.0)
    b.run(20.0, joy=touched(0.7))          # constant, never moving: far from rest
    assert b.core.state == wc.MANUAL


def test_the_mission_waits_for_the_map_frame_and_then_for_the_command_gap():
    b = Boat(missing_pad_grace=1.0, tf_settle=3.0)
    b.core.on_tf(b.now, False)
    b.run(6.0, joy=None)
    assert b.core.state == wc.AUTONOMOUS and b.sent == []      # no frame: no plan
    b.core.on_tf(b.now, True)
    b.run(2.0, joy=None)
    assert b.sent == []                                        # not settled yet
    b.run(2.0, joy=None)
    assert len(b.sent) == 1


def test_no_area_is_a_state_and_the_boat_stays_manual_until_there_is_one():
    b = Boat(missing_pad_grace=1.0)
    b.core.has_area = False
    b.core.mission_state = wc.NO_AREA
    b.run(3.0, joy=None)
    assert b.core.snapshot(b.now)['mission'] == wc.NO_AREA and b.sent == []
    assert ('mode', 'autonomous') not in b.take()
    assert b.core.desired_mode() == 'manual'
    b.core.on_area(b.now)
    b.run(1.0, joy=None)
    assert len(b.sent) == 1
    assert b.core.desired_mode() == 'autonomous'
    assert ('mode', 'autonomous') in b.take()       # told when there is a section to run


def test_a_plan_that_cannot_be_made_says_so_and_does_not_spin():
    b = Boat(missing_pad_grace=1.0)

    def refuse(generation, nonce='', lines=None):
        raise ValueError('too small')

    b.core.mission = refuse
    b.run(5.0, joy=None)
    snap = b.core.snapshot(b.now)
    assert snap['mission'] == wc.NO_AREA and snap['area_error'] == 'too small'


def test_an_unacknowledged_section_is_resent_with_a_new_generation_and_flagged():
    b = Boat(missing_pad_grace=1.0, resend_period=30.0, unavailable_after=70.0)
    b.run(95.0, joy=None)
    assert len(b.sent) >= 3 and b.sent[1] == 'replace_task mission_plan b_s2'
    assert b.core.snapshot(b.now)['navigator_unavailable'] is True
    b.tasks(len(b.sent))
    assert b.core.mission_state == wc.RUNNING
    assert b.core.snapshot(b.now)['navigator_unavailable'] is False


def test_feedback_of_an_earlier_send_is_not_taken_for_the_current_one():
    b = Boat(missing_pad_grace=1.0, resend_period=30.0)
    b.run(35.0, joy=None)
    assert len(b.sent) == 2
    b.tasks(1, done=(0, 1, 2))            # the first send's ids, all done
    assert b.core.mission_state == wc.LOADING


def test_done_lines_are_latched_and_an_empty_or_partial_report_changes_nothing():
    b = Boat(missing_pad_grace=1.0)
    b.run(3.0, joy=None)
    b.tasks(1, done=(0,))
    b.do(b.core.on_tasks(b.now, []))
    b.do(b.core.on_tasks(b.now, [('b_s1', False, '')]))
    b.tasks(1)                            # a stale list that forgot line 0
    assert b.core.snapshot(b.now)['lines_done'] == 1
    assert b.core.mission_state == wc.RUNNING


def test_a_complete_section_repeats_after_the_delay():
    b = Boat(missing_pad_grace=1.0, repeat_delay=10.0)
    b.run(3.0, joy=None)
    b.tasks(1, done=(0, 1), failed=(2,))
    assert b.core.mission_state == wc.COMPLETE
    assert b.core.snapshot(b.now)['lines_failed'] == 1
    b.run(8.0, joy=None)
    assert len(b.sent) == 1
    b.run(5.0, joy=None)
    assert len(b.sent) == 2 and b.core.mission_state == wc.LOADING


def test_hold_leaves_a_complete_section_alone():
    b = Boat(missing_pad_grace=1.0, on_complete='hold', repeat_delay=1.0)
    b.run(3.0, joy=None)
    b.tasks(1, done=(0, 1, 2))
    b.run(60.0, joy=None)
    assert len(b.sent) == 1 and b.core.mission_state == wc.COMPLETE


def test_a_silent_mission_manager_gets_the_section_again():
    b = Boat(missing_pad_grace=1.0, tasks_silence=20.0)
    b.run(3.0, joy=None)
    b.tasks(1)
    b.run(25.0, joy=None)
    assert len(b.sent) == 2


def test_a_helm_that_comes_back_in_manual_is_told_again():
    b = Boat(missing_pad_grace=1.0)
    b.run(3.0, joy=None)
    b.take()
    b.core.on_heartbeat(b.now, 'manual')          # helm_manager respawned, initial mode manual
    b.run(3.0, joy=None, heartbeat=None)
    assert ('mode', 'autonomous') in b.take()


def test_a_standby_helm_is_respected_until_the_pad_is_touched():
    b = Boat(missing_pad_grace=1.0)
    b.run(3.0, joy=None)
    b.take()
    b.core.on_heartbeat(b.now, 'standby')
    b.run(10.0, joy=None, heartbeat=None)
    assert ('mode', 'autonomous') not in b.take()


def test_the_state_is_json_with_the_numbers_the_self_test_reads():
    b = Boat(missing_pad_grace=1.0)
    b.run(3.0, joy=None)
    b.tasks(1, done=(1,))
    data = json.loads(b.core.snapshot_json(b.now))
    assert data['state'] == wc.AUTONOMOUS and data['reason'] == wc.REASON_PAD_MISSING
    assert (data['lines_total'], data['lines_done'], data['generation']) == (3, 1, 1)


@pytest.mark.parametrize('name, value', [
    ('idle_timeout', 0.0), ('missing_pad_grace', -1.0), ('on_complete', 'maybe'),
    ('activity_threshold', -0.1), ('repeat_delay', -1.0)])
def test_bad_parameters_are_refused(name, value):
    with pytest.raises(ValueError, match=name):
        wc.Params(**{name: value}).validate()


def test_an_area_that_cannot_be_split_is_asked_once_not_every_tick():
    b = Boat(missing_pad_grace=1.0)
    calls = []

    def refuse(generation, nonce='', lines=None):
        calls.append(generation)
        raise ValueError('too small')

    b.core.mission = refuse
    b.run(10.0, joy=None)                           # a hundred ticks
    assert len(calls) == 1
    b.core.on_area(b.now)                           # a new area is tried again
    b.run(2.0, joy=None)
    assert len(calls) == 2


def test_takeover_clears_a_plan_mission_manager_may_still_hold():
    b = Boat(idle_timeout=5.0)
    b.run(8.0)                                      # the section is sent, unacknowledged
    assert len(b.sent) == 1
    b.core.on_area(b.now)                           # the area changed: NOT_LOADED again
    assert b.core.mission_state == wc.NOT_LOADED
    b.now += 0.1
    actions = b.core.on_joy(b.now, *touched())
    assert actions == [('mode', 'manual'), ('command', 'clear_tasks')]
    b.now += 0.1
    b.core.on_joy(b.now, *REST)
    b.run(7.0)                                      # autonomous again, sent again
    b.take()
    b.now += 0.1
    assert ('command', 'clear_tasks') in b.core.on_joy(b.now, *touched())


def test_takeover_of_a_boat_that_never_sent_anything_clears_nothing():
    b = Boat(missing_pad_grace=1.0)
    b.core.has_area = False
    b.run(3.0, joy=None)
    b.now += 0.1
    b.core.on_joy(b.now, *REST)
    b.now += 0.1
    assert b.core.on_joy(b.now, *touched()) == [('mode', 'manual')]


def test_a_standby_helm_is_not_overridden_by_the_idle_timeout():
    b = Boat(idle_timeout=5.0)
    b.run(1.0)
    b.core.on_heartbeat(b.now, 'standby')
    b.run(15.0, heartbeat=None)
    assert b.core.state == wc.AUTONOMOUS
    out = b.take()
    assert ('mode', 'autonomous') not in out and b.sent == []
    b.now += 0.1
    assert ('mode', 'manual') in b.core.on_joy(b.now, *touched())


@pytest.mark.parametrize('held', [0, 3, 10])
def test_a_button_held_as_the_pad_appears_takes_the_boat(held):
    b = Boat(missing_pad_grace=2.0)
    b.run(5.0, joy=None)
    b.take()
    buttons = [0] * 11
    buttons[held] = 1
    b.now += 0.1
    assert ('mode', 'manual') in b.core.on_joy(b.now, list(REST[0]), buttons)
    assert b.core.state == wc.MANUAL


def test_a_button_held_on_a_pad_that_was_already_there_stays_activity():
    b = Boat(idle_timeout=5.0)
    b.run(1.0)
    buttons = [1] + [0] * 10
    b.run(20.0, joy=(REST[0], buttons))
    assert b.core.state == wc.MANUAL                # held: never idle


def test_a_stick_held_through_a_short_joy_gap_is_not_the_new_rest():
    b = Boat(idle_timeout=100.0, pad_lost_timeout=3.0, missing_pad_grace=100.0)
    b.run(1.0)
    b.run(6.0, joy=None)                            # the pad dropped out: autonomous
    assert b.core.state == wc.AUTONOMOUS
    b.take()
    b.now += 0.1
    assert ('mode', 'manual') in b.core.on_joy(b.now, *touched(0.7))


def test_a_pad_gone_for_long_gets_a_new_rest_state():
    b = Boat(idle_timeout=100.0, pad_lost_timeout=3.0, missing_pad_grace=100.0)
    b.run(1.0)
    b.run(wc.BASELINE_KEEP_SECONDS + 5.0, joy=None)
    b.take()
    b.run(2.0, joy=touched(0.7))                    # a different pad, resting off-centre
    assert b.core.state == wc.AUTONOMOUS


# -- which inputs count, and a rest that heals (2026-10-22: a pad's triggers kept beluga manual) --

DEMO_AXES = (0, 1, 3, 4)           # the sticks joy_to_helm drives with (config/demo_params.yaml)
UNPRESSED = ([0.0] * 8, [0] * 11)  # an xpad under joy_linux before its triggers were ever pressed


def _xpad(left_trigger, right_trigger, throttle=0.0):
    axes = [0.0] * 8
    axes[1], axes[2], axes[5] = throttle, left_trigger, right_trigger
    return axes, [0] * 11


def _squeeze_the_triggers(b):
    """Press both triggers fully (-1.0) for a second, then let them go to their +1.0 rest."""
    for value in (0.5, 0.0, -0.5, -1.0):
        b.run(0.1, joy=_xpad(value, value))
    b.run(1.0, joy=_xpad(-1.0, -1.0))
    for value in (-0.5, 0.0, 0.5, 1.0):
        b.run(0.1, joy=_xpad(value, value))


@pytest.mark.parametrize('relearn', [3.0, 0.0])
def test_triggers_resting_at_one_after_a_press_do_not_hold_the_boat_in_manual(relearn):
    # the live pattern: the rest is learned with the triggers at 0.0, a visitor squeezes and
    # releases them, and they sit at +1.0 from then on, 1.0 from that rest; with only the
    # driving axes counted the pad is idle again (and that needs no relearn of the rest)
    b = Boat(idle_timeout=10.0, activity_axes=DEMO_AXES, rest_relearn_s=relearn)
    b.run(1.0, joy=UNPRESSED)
    b.run(1.0, joy=_xpad(0.0, 0.0, throttle=0.8))           # driven, then let go ...
    b.run(0.1, joy=UNPRESSED)
    let_go = b.now
    _squeeze_the_triggers(b)                                # ... and the triggers squeezed
    b.run(let_go + 9.5 - b.now, joy=_xpad(1.0, 1.0))
    assert b.core.state == wc.MANUAL
    b.run(1.0, joy=_xpad(1.0, 1.0))                         # 10 s after the stick let go
    assert b.core.state == wc.AUTONOMOUS and b.core.reason == wc.REASON_IDLE


def test_with_every_axis_counted_the_same_triggers_keep_the_boat_manual():
    # empty activity_axes is the behaviour before: every axis counts, and a +1.0 trigger is
    # beyond the relearn bound (it could be a held stick), so it stays activity
    b = Boat(idle_timeout=10.0)
    b.run(1.0, joy=UNPRESSED)
    _squeeze_the_triggers(b)
    b.run(30.0, joy=_xpad(1.0, 1.0))
    assert b.core.state == wc.MANUAL and b.core.snapshot(b.now)['idle_s'] < 0.2


def test_a_trigger_press_alone_does_not_take_a_surveying_boat_back():
    # the triggers drive nothing in the demo: taking the boat for them would only stop it,
    # with a pad that cannot move it (the sticks can, and do take it back, below)
    b = Boat(idle_timeout=5.0, activity_axes=DEMO_AXES)
    b.run(8.0, joy=UNPRESSED)
    b.tasks(1)
    assert b.core.state == wc.AUTONOMOUS
    b.take()
    _squeeze_the_triggers(b)
    assert b.core.state == wc.AUTONOMOUS and ('mode', 'manual') not in b.take()


@pytest.mark.parametrize('axis', DEMO_AXES)
def test_a_stick_moved_takes_a_surveying_boat_back(axis):
    b = Boat(idle_timeout=5.0, activity_axes=DEMO_AXES)
    b.run(1.0, joy=UNPRESSED)
    _squeeze_the_triggers(b)
    b.run(8.0, joy=_xpad(1.0, 1.0))
    assert b.core.state == wc.AUTONOMOUS
    b.take()
    axes = [0.0, 0.0, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0]
    axes[axis] = -0.6
    b.now += 0.1
    assert ('mode', 'manual') in b.core.on_joy(b.now, axes, [0] * 11)


def test_buttons_still_count_with_only_some_axes_counted():
    b = Boat(idle_timeout=5.0, activity_axes=DEMO_AXES)
    b.run(8.0, joy=UNPRESSED)
    b.take()
    b.now += 0.1
    assert ('mode', 'manual') in b.core.on_joy(b.now, [0.0] * 8, [1] + [0] * 10)


@pytest.mark.parametrize('value', [1.0, -1.0, 0.7, 0.3])
def test_a_stick_held_still_off_centre_past_the_relearn_time_stays_manual(value):
    # a held stick is not a new rest: only an axis within rest_relearn_bound of 0 is relearned
    b = Boat(idle_timeout=10.0, activity_axes=DEMO_AXES, rest_relearn_s=3.0)
    b.run(1.0, joy=UNPRESSED)
    b.run(60.0, joy=_xpad(0.0, 0.0, throttle=value))
    assert b.core.state == wc.MANUAL and b.core.snapshot(b.now)['idle_s'] < 0.2


def test_a_stick_held_full_while_the_other_axes_rest_stays_manual():
    b = Boat(idle_timeout=10.0, activity_axes=DEMO_AXES)
    b.run(1.0, joy=UNPRESSED)
    held = [0.0, 0.0, 0.0, -1.0, 0.0, 0.0, 0.0, 0.0]            # full rudder, right stick
    b.run(60.0, joy=(held, [0] * 11))
    assert b.core.state == wc.MANUAL


def test_a_drifted_rest_heals_and_the_boat_hands_over():
    # a worn stick that comes back to 0.08, not 0.0: once still for rest_relearn_s that is
    # its rest, and the idle time runs from there
    b = Boat(idle_timeout=10.0, activity_axes=DEMO_AXES, rest_relearn_s=3.0)
    b.run(1.0, joy=UNPRESSED)
    b.run(1.0, joy=_xpad(0.0, 0.0, throttle=0.8))                # driven ...
    b.run(2.5, joy=_xpad(0.0, 0.0, throttle=0.08))               # ... and let go, off by 0.08
    assert b.core.snapshot(b.now)['idle_s'] < 0.2
    b.run(1.0, joy=_xpad(0.0, 0.0, throttle=0.08))
    assert any('new rest for axis 1: 0.00 -> 0.08' in line for line in b.log)
    b.run(9.0, joy=_xpad(0.0, 0.0, throttle=0.08))      # idle from the relearn on
    assert b.core.state == wc.MANUAL
    b.run(1.0, joy=_xpad(0.0, 0.0, throttle=0.08))
    assert b.core.state == wc.AUTONOMOUS and b.core.reason == wc.REASON_IDLE
    b.take()
    b.now += 0.1                                                 # and the stick still works
    assert ('mode', 'manual') in b.core.on_joy(b.now, *_xpad(0.0, 0.0, throttle=0.6))


def test_without_relearning_a_drifted_rest_stays_activity():
    b = Boat(idle_timeout=10.0, activity_axes=DEMO_AXES, rest_relearn_s=0.0)
    b.run(1.0, joy=UNPRESSED)
    b.run(30.0, joy=_xpad(0.0, 0.0, throttle=0.08))
    assert b.core.state == wc.MANUAL


def test_a_rest_learned_with_a_stick_held_heals_when_it_is_let_go():
    # a pad that reappears after a long gap with a stick held learns that as its rest; let
    # go, the centred stick is 0.7 from it, and only the relearn ends the activity
    b = Boat(idle_timeout=10.0, pad_lost_timeout=3.0, missing_pad_grace=100.0,
             activity_axes=DEMO_AXES)
    b.run(1.0, joy=UNPRESSED)
    b.run(wc.BASELINE_KEEP_SECONDS + 5.0, joy=None)
    b.run(1.0, joy=_xpad(0.0, 0.0, throttle=0.7))               # the new rest: held
    b.run(25.0, joy=UNPRESSED)
    assert b.core.state == wc.AUTONOMOUS and b.core.reason == wc.REASON_IDLE


def test_a_stick_held_through_a_short_gap_still_counts_with_relearning_on():
    # BASELINE_KEEP_SECONDS: the rest survives a dropout, so the held stick is still input
    b = Boat(idle_timeout=100.0, pad_lost_timeout=3.0, missing_pad_grace=100.0,
             activity_axes=DEMO_AXES)
    b.run(5.0, joy=UNPRESSED)
    b.run(6.0, joy=None)
    assert b.core.state == wc.AUTONOMOUS
    b.take()
    b.now += 0.1
    assert ('mode', 'manual') in b.core.on_joy(b.now, *_xpad(0.0, 0.0, throttle=0.7))


def test_an_activity_axis_the_pad_does_not_have_is_ignored():
    b = Boat(idle_timeout=5.0, activity_axes=(1, 20))
    b.run(8.0, joy=UNPRESSED)
    assert b.core.state == wc.AUTONOMOUS


@pytest.mark.parametrize('bad', [(-1,), (1.5,)])
def test_a_negative_or_fractional_activity_axis_is_refused(bad):
    with pytest.raises(ValueError, match='activity_axes'):
        wc.Params(activity_axes=bad).validate()


def test_the_navigator_flipping_unavailable_and_back_is_logged():
    b = Boat(missing_pad_grace=1.0, resend_period=30.0, unavailable_after=70.0)
    b.run(80.0, joy=None)
    assert any('has not taken the section' in line for line in b.log)
    b.tasks(len(b.sent))
    b.run(1.0, joy=None)
    assert any('answering again' in line for line in b.log)


def test_a_section_whose_every_line_failed_backs_off_before_repeating():
    b = Boat(missing_pad_grace=1.0, repeat_delay=10.0, failed_repeat_delay=100.0)
    b.run(3.0, joy=None)
    b.tasks(1, failed=(0, 1, 2))
    assert b.core.mission_state == wc.COMPLETE
    b.run(50.0, joy=None)
    assert len(b.sent) == 1
    b.run(55.0, joy=None)
    assert len(b.sent) == 2


def test_a_repeat_long_after_the_first_send_is_not_flagged_as_an_unavailable_navigator():
    # live (4 boats, 9 minute run): the section repeated after a long survey was flagged at once,
    # because the wait for the navigator was measured from the very first send
    b = Boat(missing_pad_grace=1.0, repeat_delay=10.0, unavailable_after=120.0)
    b.run(3.0, joy=None)
    b.tasks(1)
    for _ in range(20):                                 # surveying for a long time
        b.run(20.0, joy=None, step=1.0)
        b.tasks(1)
    b.tasks(1, done=(0, 1, 2))
    b.run(15.0, joy=None)
    assert b.core.mission_state == wc.LOADING
    assert b.core.snapshot(b.now)['navigator_unavailable'] is False
    assert not any('has not taken' in line for line in b.log)


# -- a respawned watchdog (the launch runs it with respawn=True) ------------------------------


def test_a_respawned_core_does_not_take_feedback_that_carries_the_previous_instances_ids():
    old = Boat(idle_timeout=5.0)
    old.core.nonce = 'aaa'
    new = Boat(idle_timeout=5.0)
    new.core.nonce = 'bbb'
    old.run(8.0)
    new.run(8.0)
    assert old.core.generation == new.core.generation == 1      # both restarted at generation 1
    assert old.sent != new.sent and 'aaa' in old.sent[0] and 'bbb' in new.sent[0]
    prefix = 'b_aaas1'
    stale = [(prefix, False, '')] + [
        ('%s/%s_l%03d' % (prefix, prefix, n), True, '') for n in range(3)]
    new.do(new.core.on_tasks(new.now, stale))
    assert new.core.mission_state == wc.LOADING                 # not acknowledged, not complete
    assert new.core.snapshot(new.now)['lines_done'] == 0


def test_the_first_takeover_after_a_start_sends_clear_tasks_even_in_boot():
    b = Boat()
    b.now += 0.2
    pressed = (list(REST[0]), [1] + [0] * 10)
    actions = b.core.on_joy(b.now, *pressed)            # a touch before anything else happened
    assert b.core.state == wc.MANUAL
    assert ('command', 'clear_tasks') in actions
    # and only once at start-up: later quiet ticks add only the scheduled repeats
    b.take()
    b.run(10.0)
    assert b.take().count(('command', 'clear_tasks')) == wc.CLEAR_REPEATS


def test_a_new_instance_clears_a_predecessors_mission_shortly_after_it_starts():
    b = Boat()
    b.run(0.5)
    assert b.take() == []
    b.run(1.0)
    assert b.take()[:1] == [('command', 'clear_tasks')]


def test_a_takeover_repeats_its_clear_tasks_but_not_over_a_new_mission():
    b = Boat(idle_timeout=5.0)
    b.run(8.0)
    b.tasks(1)
    b.now += 0.1
    assert ('command', 'clear_tasks') in b.core.on_joy(b.now, *touched())
    b.take()
    b.run(6.0, joy=touched())
    assert b.take().count(('command', 'clear_tasks')) == wc.CLEAR_REPEATS


def test_an_area_change_that_cannot_be_split_clears_the_loaded_mission():
    b = Boat(idle_timeout=5.0)
    b.run(8.0)
    b.tasks(1)
    b.take()

    def refuse(generation, nonce='', lines=None):
        raise ValueError('too small')
    b.core.mission = refuse
    b.core.on_area(b.now)
    b.run(3.0, joy=None)
    out = b.take()
    assert ('command', 'clear_tasks') in out
    assert b.core.mission_state == wc.NO_AREA


def test_autonomous_is_not_announced_when_the_section_cannot_be_planned():
    def refuse(generation, nonce='', lines=None):
        raise ValueError('too small')
    b = Boat(idle_timeout=10.0)
    b.core.mission = refuse
    b.run(14.0)
    assert b.core.mission_state == wc.NO_AREA
    modes = [t for k, t in b.take() if k == 'mode']
    assert 'autonomous' not in modes


def test_a_zero_activity_time_is_a_time_not_unset():
    b = Boat(idle_timeout=5.0, pad_lost_timeout=100.0)
    b.core.on_joy(0.0, *REST)                   # the pad appears at time 0.0
    b.core.tick(4.0)
    assert b.core.state == wc.MANUAL
    b.core.tick(5.5)
    assert b.core.state == wc.AUTONOMOUS and b.core.reason == wc.REASON_IDLE


# -- a boat that runs aground backs off and surveys again -------------------------------------

def _surveying(**params):
    """Return a boat handed over and running generation 1 of its section."""
    b = Boat(idle_timeout=5.0, **params)
    b.run(8.0)
    b.tasks(1)
    b.take()
    assert b.core.state == wc.AUTONOMOUS and b.core.mission_state == wc.RUNNING
    return b


def test_aground_puts_the_helm_in_standby_clears_and_reverses():
    b = _surveying(recover_reverse_s=4.0)
    actions = b.core.on_aground(b.now)
    assert actions == [('mode', 'standby'), ('command', 'clear_tasks'),
                       ('helm', wc.RECOVER_HELM)]
    assert b.core.mission_state == wc.RECOVERING and b.core.desired_mode() == 'standby'
    assert b.core.snapshot(b.now)['recoveries'] == 1
    b.run(2.0)
    out = b.take()
    assert ('helm', wc.RECOVER_HELM) in out and all(k != 'command' for k, _ in out)
    assert b.core.mission_state == wc.RECOVERING


def test_after_the_reverse_the_boat_is_autonomous_again_and_the_rest_is_sent():
    b = _surveying(recover_reverse_s=4.0)
    b.do(b.core.on_aground(b.now))
    b.run(5.0)
    out = b.take()
    assert ('mode', 'autonomous') in out
    assert b.sent == ['replace_task mission_plan b_s1', 'replace_task mission_plan b_s2']
    assert b.core.mission_state == wc.LOADING and b.core.desired_mode() == 'autonomous'
    assert b.subsets == [None, [1, 2]]           # the remaining lines, less the one it hit on
    assert all(k != 'helm' for k, _ in out[out.index(('mode', 'autonomous')):])
    b.tasks(2)
    assert b.core.mission_state == wc.RUNNING


def test_the_recoveries_are_limited_per_hand_over_and_reset_by_the_next_one():
    b = _surveying(recover_reverse_s=1.0, recover_max=2)
    for n in (1, 2):
        assert b.core.on_aground(b.now)[0] == ('mode', 'standby')
        b.run(2.0)
        b.tasks(n + 1)
        b.take()
    assert b.core.on_aground(b.now) == []
    assert any('no recovery left' in line for line in b.log)
    assert b.core.snapshot(b.now)['recoveries'] == 2
    b.now += 0.1
    b.do(b.core.on_joy(b.now, *touched()))                     # the pad takes the boat
    b.run(6.0)                                                   # and leaves it idle again
    assert b.core.state == wc.AUTONOMOUS
    assert b.core.snapshot(b.now)['recoveries'] == 0
    b.tasks(4)
    assert b.core.on_aground(b.now)[0] == ('mode', 'standby')


def test_out_of_recoveries_a_stuck_boat_goes_back_to_its_start_and_is_handed_over_again():
    b = _surveying(recover_reverse_s=1.0, recover_max=1, teleport_when_stuck=True)
    assert b.core.on_aground(b.now)[0] == ('mode', 'standby')
    b.run(2.0)
    b.tasks(2)
    b.take()
    actions = b.core.on_aground(b.now)
    assert actions[0] == ('mode', 'manual') and actions[-1] == ('reset', '')
    assert ('command', 'clear_tasks') in actions
    assert b.core.state == wc.MANUAL and b.core.mission_state == wc.NOT_LOADED
    assert any('stuck, back to the start' in line for line in b.log)
    assert b.core.snapshot(b.now)['recoveries'] == 0
    assert b.core.snapshot(b.now)['teleports'] == 1
    b.run(4.0)                                                   # the idle time runs
    assert b.core.state == wc.MANUAL
    b.run(2.0)
    assert b.core.state == wc.AUTONOMOUS and b.core.reason == wc.REASON_IDLE
    b.tasks(3)
    assert b.core.on_aground(b.now)[0] == ('mode', 'standby')      # a fresh budget


def test_a_section_whose_every_line_failed_goes_back_to_the_start_at_once():
    b = Boat(missing_pad_grace=1.0, failed_repeat_delay=100.0, teleport_when_stuck=True)
    b.run(3.0, joy=None)
    b.take()
    b.tasks(1, failed=(0, 1, 2))
    out = b.take()
    assert ('reset', '') in out and out[0] == ('mode', 'manual')
    assert b.core.snapshot(b.now)['teleports'] == 1
    b.run(3.0, joy=None)                        # no pad: handed over again at once
    assert b.core.state == wc.AUTONOMOUS and len(b.sent) == 2


def test_without_teleport_the_exhausted_and_failed_cases_behave_as_before():
    b = _surveying(recover_reverse_s=1.0, recover_max=1)
    b.core.on_aground(b.now)
    b.run(2.0)
    b.tasks(2)
    b.take()
    assert b.core.on_aground(b.now) == []
    assert b.core.state == wc.AUTONOMOUS and b.core.snapshot(b.now)['teleports'] == 0


def test_a_touch_of_the_pad_during_a_recovery_hands_the_boat_back():
    b = _surveying(recover_reverse_s=4.0)
    b.do(b.core.on_aground(b.now))
    b.take()
    b.now += 0.5
    actions = b.core.on_joy(b.now, *touched())
    assert actions[0] == ('mode', 'manual')
    assert b.core.state == wc.MANUAL and b.core.mission_state == wc.NOT_LOADED
    b.run(1.0)
    assert all(k != 'helm' for k, _ in b.take())


def test_a_line_that_failed_with_nothing_hit_lets_the_mission_carry_on():
    b = _surveying(recover_reverse_s=4.0)
    b.tasks(1, failed=(0,))
    assert b.take() == []                           # no clear, no standby, no reverse, no send
    assert b.core.mission_state == wc.RUNNING and b.core.desired_mode() == 'autonomous'
    assert b.core.snapshot(b.now)['recoveries'] == 0        # spends no recovery
    assert any('nothing hit: the mission goes on' in line for line in b.log)
    b.run(3.0)
    assert b.sent == ['replace_task mission_plan b_s1']     # the same mission runs on
    b.tasks(1, done=(1, 2), failed=(0,))
    assert b.core.mission_state == wc.COMPLETE
    snap = b.core.snapshot(b.now)
    assert (snap['lines_total'], snap['lines_done'], snap['lines_failed']) == (3, 3, 1)
    assert any('complete (3 lines, 1 failed)' in line for line in b.log)


def test_a_line_that_failed_right_after_a_contact_backs_off_first():
    b = _surveying(recover_reverse_s=1.0, contact_window_s=10.0)
    b.do(b.core.on_aground(b.now))                   # the contact: recovery 1, reversing
    contact_at = b.now
    b.run(2.0)                                       # reverse done, section 2 sent
    b.tasks(2)
    b.take()
    assert b.core.mission_state == wc.RUNNING
    b.now = contact_at + 8.0                         # still inside the window
    b.tasks(2, failed=(0,))
    out = b.take()
    assert out[0] == ('mode', 'standby') and ('helm', wc.RECOVER_HELM) in out
    assert b.core.mission_state == wc.RECOVERING
    assert b.core.snapshot(b.now)['recoveries'] == 2
    assert any('after a contact' in line for line in b.log)


def test_a_line_that_failed_long_after_a_contact_only_lets_the_mission_carry_on():
    b = _surveying(recover_reverse_s=1.0, contact_window_s=10.0)
    b.do(b.core.on_aground(b.now))
    contact_at = b.now
    b.run(2.0)
    b.tasks(2)
    b.take()
    b.now = contact_at + 10.5                        # the window has passed
    b.tasks(2, failed=(0,))
    assert b.take() == []
    assert b.core.mission_state == wc.RUNNING
    assert b.core.snapshot(b.now)['recoveries'] == 1    # only the contact spent one


def test_failures_with_nothing_hit_never_teleport_until_every_line_has_failed():
    b = _surveying(recover_reverse_s=4.0, recover_max=1, teleport_when_stuck=True)
    b.tasks(1, failed=(0,))
    b.tasks(1, failed=(0, 1))
    assert b.take() == [] and b.core.state == wc.AUTONOMOUS
    b.tasks(1, failed=(0, 1, 2))                    # the last one too: the section is lost
    out = b.take()
    assert ('reset', '') in out and b.core.state == wc.MANUAL
    assert b.core.snapshot(b.now)['teleports'] == 1


# -- a recovery resumes the section: the remaining lines, not the whole section ---------------

def test_a_contact_resumes_with_the_lines_after_the_one_under_way():
    b = _surveying(recover_reverse_s=1.0)
    b.tasks(1, done=(0,))                            # line 1 done, line 2 under way
    b.do(b.core.on_aground(b.now))
    assert any('then the remaining 1 of 3 lines' in line for line in b.log)
    b.run(2.0)
    assert b.subsets == [None, [2]]                  # line 2 is dropped: it put the boat aground
    assert b.core.mission_state == wc.LOADING
    snap = b.core.snapshot(b.now)
    assert (snap['lines_total'], snap['lines_done'], snap['lines_failed']) == (3, 2, 1)
    assert snap['lines_in_mission'] == 1
    b.tasks(2)
    assert b.core.mission_state == wc.RUNNING
    b.tasks(2, done=(0,))
    assert b.core.mission_state == wc.COMPLETE
    assert any('complete (3 lines, 1 failed)' in line for line in b.log)
    assert b.core.snapshot(b.now)['lines_done'] == 3


def test_a_line_that_failed_after_a_contact_resumes_with_the_next_line():
    b = Boat(idle_timeout=5.0, recover_reverse_s=1.0, contact_window_s=30.0)
    b.core.on_aground(b.now, 'held by PONTON')       # manual: only remembered for the window
    b.run(8.0)
    b.tasks(1)
    b.take()
    b.tasks(1, failed=(0,))                          # line 1 failed: it is done already
    assert b.take()[0] == ('mode', 'standby')
    b.run(2.0)
    assert b.subsets == [None, [1, 2]]               # lines 2 and 3, the one under way kept
    assert b.core.snapshot(b.now)['lines_failed'] == 1


def test_a_resume_maps_its_lines_back_to_the_section_across_recoveries():
    b = _surveying(recover_reverse_s=1.0, recover_max=6)
    b.do(b.core.on_aground(b.now))                   # on line 1: resume 2, 3
    b.run(2.0)
    b.tasks(2)
    b.do(b.core.on_aground(b.now))                   # on line 2 (the resume's first): resume 3
    b.run(2.0)
    assert b.subsets == [None, [1, 2], [2]]
    b.tasks(3, done=(0,))
    assert b.core.mission_state == wc.COMPLETE
    snap = b.core.snapshot(b.now)
    assert (snap['lines_total'], snap['lines_done'], snap['lines_failed']) == (3, 3, 2)


def test_a_contact_on_the_last_line_finishes_the_section_after_the_reverse():
    b = _surveying(recover_reverse_s=1.0, repeat_delay=10.0)
    b.tasks(1, done=(0, 1))
    b.do(b.core.on_aground(b.now))
    b.run(2.0)
    assert len(b.sent) == 1                          # nothing left to send
    assert b.core.mission_state == wc.COMPLETE
    assert b.core.desired_mode() == 'autonomous'
    b.run(11.0)
    assert b.subsets == [None, None]                 # the repeat is the whole section again


def test_a_section_whose_every_line_failed_across_resumes_goes_back_to_the_start():
    b = _surveying(recover_reverse_s=1.0, teleport_when_stuck=True)
    b.do(b.core.on_aground(b.now))                   # line 1 failed by the contact
    b.run(2.0)
    b.tasks(2)
    b.tasks(2, failed=(0, 1))                        # lines 2 and 3 failed, nothing hit
    out = b.take()
    assert ('reset', '') in out and b.core.state == wc.MANUAL
    assert any('every line of the section failed' in line for line in b.log)


def test_a_resume_the_mission_cannot_make_is_replaced_by_the_whole_section():
    b = _surveying(recover_reverse_s=1.0)
    real = b.mission

    def no_resume(generation, nonce='', lines=None):
        if lines is not None:
            raise ValueError('no section to resume')
        return real(generation, nonce, None)
    b.core.mission = no_resume
    b.do(b.core.on_aground(b.now))
    b.run(2.0)
    assert b.subsets == [None, None]
    assert any('cannot resume the section' in line for line in b.log)
    assert b.core.mission_state == wc.LOADING
    assert b.core.snapshot(b.now)['lines_total'] == 3


def test_a_resume_with_the_wrong_number_of_line_ids_is_replaced_by_the_whole_section():
    b = _surveying(recover_reverse_s=1.0)
    real = b.mission
    b.tasks(1, done=(0,))
    b.do(b.core.on_aground(b.now))                   # a resume of one line, [2]
    b.core.mission = lambda g, n='', lines=None: real(g, n, None)   # three ids for it
    b.run(2.0)
    assert any('3 line ids for 1 lines' in line for line in b.log)
    assert b.core.mission_state == wc.LOADING and len(b.core._line_ids) == 3
    snap = b.core.snapshot(b.now)
    assert (snap['lines_total'], snap['lines_done'], snap['lines_failed']) == (3, 0, 0)


def test_a_hand_over_after_a_resume_starts_the_whole_section_again():
    b = _surveying(recover_reverse_s=1.0)
    b.do(b.core.on_aground(b.now))
    b.run(2.0)
    assert b.subsets[-1] == [1, 2]
    b.now += 0.1
    b.do(b.core.on_joy(b.now, *touched()))
    b.run(7.0)
    assert b.core.state == wc.AUTONOMOUS and b.subsets[-1] is None
    assert b.core.snapshot(b.now)['lines_failed'] == 0


def test_a_new_area_during_a_recovery_sends_the_new_whole_section():
    b = _surveying(recover_reverse_s=1.0)
    b.do(b.core.on_aground(b.now))
    b.core.on_area(b.now)
    b.run(2.0)
    assert b.subsets[-1] is None


def test_a_silent_mission_manager_gets_the_lines_not_done_yet():
    b = Boat(missing_pad_grace=1.0, tasks_silence=20.0)
    b.run(3.0, joy=None)
    b.tasks(1, done=(0,))
    b.run(25.0, joy=None)
    assert b.subsets == [None, [1, 2]]
    assert b.core.snapshot(b.now)['lines_done'] == 1


def test_a_contact_while_the_boat_is_not_surveying_still_counts_for_the_window():
    b = Boat(idle_timeout=5.0, recover_reverse_s=1.0, contact_window_s=30.0)
    assert b.core.on_aground(b.now, 'held by PONTON') == []     # manual: nothing to recover
    b.run(8.0)
    b.tasks(1)
    b.take()
    assert b.core.state == wc.AUTONOMOUS and b.core.mission_state == wc.RUNNING
    b.tasks(1, failed=(0,))
    assert b.take()[0] == ('mode', 'standby')         # the pier is still astern: back off


def test_a_finished_section_resets_the_recoveries():
    b = _surveying(recover_reverse_s=1.0, recover_max=1)
    b.do(b.core.on_aground(b.now))
    b.run(2.0)
    b.tasks(2)
    b.tasks(2, done=(0, 1, 2))
    assert b.core.mission_state == wc.COMPLETE
    assert b.core.snapshot(b.now)['recoveries'] == 0


def test_no_recovery_when_it_is_off_or_the_boat_is_not_surveying():
    b = _surveying(recover_reverse_s=0.0)
    assert b.core.on_aground(b.now) == [] and b.core.mission_state == wc.RUNNING
    c = Boat(idle_timeout=5.0, recover_reverse_s=4.0)
    c.run(2.0)
    assert c.core.state == wc.MANUAL and c.core.on_aground(c.now) == []


def test_the_helms_standby_during_a_recovery_is_not_a_yield():
    b = _surveying(recover_reverse_s=2.0)
    b.do(b.core.on_aground(b.now))
    b.core.on_heartbeat(b.now, 'standby')
    assert b.core._yielded is False
    b.run(3.0)
    assert len(b.sent) == 2                                      # the section went out again


@pytest.mark.parametrize('bad', [{'recover_reverse_s': -1.0}, {'recover_max': -1},
                                 {'contact_window_s': -0.5}])
def test_bad_recovery_parameters_are_refused(bad):
    with pytest.raises(ValueError):
        wc.Params(**bad).validate()


# -- the recovery reverses until the boat is back on free water of the map -------------------

FULL = '-1 0.0'                                     # the helm at recover_throttle -1.0


def _free_after(b, seconds, to_go=60.0):
    """Feed a map answer: off free water (``to_go`` m left) until ``seconds`` from now."""
    free_at = b.now + seconds
    b.water = lambda now: (True, 0.0) if now >= free_at - 1e-9 else \
        (False, to_go * (free_at - now) / max(seconds, 1e-9))
    b.core.on_water(b.now, *b.water(b.now))
    return free_at


def _helm_times(b, helm):
    return [t for t, a in b.timeline if a == ('helm', helm)]


def _until_free(**params):
    values = {'recover_reverse_s': 1.0, 'recover_max_reverse_s': 20.0,
              'recover_throttle': -1.0, 'recover_hold_s': 2.0}
    values.update(params)
    return _surveying(**values)


def test_the_reverse_goes_on_until_the_boat_is_on_free_water_then_holds_then_resends():
    b = _until_free()
    start = b.now
    free_at = _free_after(b, 5.0)
    actions = b.do(b.core.on_aground(b.now))
    assert actions == [('mode', 'standby'), ('command', 'clear_tasks'), ('helm', FULL)]
    assert any('backing off until free water (60 m to go; 1 to 20 s)' in line
               for line in b.log)
    b.run(4.0)
    assert b.core.mission_state == wc.RECOVERING and len(b.sent) == 1   # still reversing
    b.run(10.0)
    reverse = _helm_times(b, FULL)
    hold = _helm_times(b, wc.HOLD_HELM)
    assert abs(reverse[-1] - free_at) <= 0.11       # the reverse stops when the water is free
    assert hold and hold[0] >= reverse[-1]
    assert hold[-1] - hold[0] == pytest.approx(1.9, abs=0.11)
    assert any('back on free water after 5.0 s of reverse' in line for line in b.log)
    sends = [t for t, a in b.timeline
             if t >= start and a[0] == 'command' and a[1].startswith('replace')]
    assert len(sends) == 1 and sends[0] > hold[-1]  # the resend comes after the hold
    assert sends[0] - start == pytest.approx(7.0, abs=0.25)
    assert b.subsets == [None, [1, 2]]
    assert b.core.mission_state == wc.LOADING and b.core.desired_mode() == 'autonomous'
    assert b.core.snapshot(b.now)['recoveries'] == 1


def test_a_boat_free_at_once_still_gets_the_minimum_reverse():
    b = _until_free(recover_reverse_s=2.0, recover_hold_s=0.0)
    start = b.now
    _free_after(b, 0.0)
    b.do(b.core.on_aground(b.now))
    b.run(5.0)
    reverse = _helm_times(b, FULL)
    assert reverse[-1] - start == pytest.approx(1.9, abs=0.11)
    assert len(b.sent) == 2


def test_a_boat_that_never_reaches_free_water_stops_at_the_cap_and_spends_a_recovery():
    b = _until_free(recover_max=6)
    start = b.now
    b.water = lambda now: (False, 80.0)
    b.core.on_water(b.now, False, 80.0)
    b.do(b.core.on_aground(b.now))
    b.run(20.5)
    first_reverse = [t for t in _helm_times(b, FULL) if t < start + 21.0]
    assert first_reverse[-1] - start == pytest.approx(19.9, abs=0.11)
    assert any('not on free water after 20.0 s of reverse (80 m to go): giving up' in line
               for line in b.log)
    assert any('backing off until free water (80 m to go, 5 s so far)' in line
               for line in b.log)
    assert b.core.snapshot(b.now)['recoveries'] == 2         # the contact's and the cap's
    b.run(2.5)                                               # the hold, then the check again
    assert len(b.sent) == 1                                  # no lines into the obstacles
    assert b.core.mission_state == wc.RECOVERING
    assert b.core.snapshot(b.now)['recoveries'] == 3
    assert any('not on free water before the lines: backing off' in line for line in b.log)


def test_out_of_recoveries_at_the_cap_the_boat_goes_back_to_its_start():
    b = _until_free(recover_max=1, teleport_when_stuck=True)
    b.water = lambda now: (False, 80.0)
    b.core.on_water(b.now, False, 80.0)
    b.do(b.core.on_aground(b.now))                           # recovery 1 of 1
    b.run(21.0)
    out = b.take()
    assert ('reset', '') in out and b.core.state == wc.MANUAL
    assert any('still not on free water after the reverse, no recovery left' in line
               for line in b.log)
    assert b.core.snapshot(b.now)['teleports'] == 1


def test_out_of_recoveries_without_teleport_the_lines_go_out_after_the_cap():
    b = _until_free(recover_max=1, recover_max_reverse_s=3.0, recover_hold_s=0.0)
    b.water = lambda now: (False, 80.0)
    b.core.on_water(b.now, False, 80.0)
    b.do(b.core.on_aground(b.now))
    b.run(6.0)
    assert len(b.sent) == 2 and b.core.mission_state == wc.LOADING   # left to the navigator
    assert any('leaving the boat to the navigator' in line for line in b.log)


def test_without_a_free_water_answer_the_reverse_is_the_fixed_time():
    b = _until_free(recover_reverse_s=3.0, recover_hold_s=0.0)
    start = b.now
    b.core.on_water(b.now, False, 50.0)                      # one answer, then none: stale
    b.do(b.core.on_aground(b.now))
    b.run(6.0)
    assert _helm_times(b, FULL)[-1] - start == pytest.approx(2.9, abs=0.11)
    assert any('no free-water answer: the fixed time' in line for line in b.log)
    assert len(b.sent) == 2
    c = _until_free(recover_reverse_s=3.0, recover_hold_s=0.0)   # never an answer at all
    c.do(c.core.on_aground(c.now))
    assert any('for 3 s (no free-water answer: a fixed time)' in line for line in c.log)
    c.run(4.0)
    assert len(c.sent) == 2


def test_a_touch_of_the_pad_while_waiting_for_free_water_or_holding_takes_over():
    for wait in (5.0, 9.0):                                  # reversing past the minimum; holding
        b = _until_free(recover_hold_s=5.0)
        _free_after(b, 6.0)
        b.do(b.core.on_aground(b.now))
        b.run(wait)
        b.take()
        b.now += 0.1
        actions = b.core.on_joy(b.now, *touched())
        assert actions[0] == ('mode', 'manual')
        assert b.core.state == wc.MANUAL and b.core.mission_state == wc.NOT_LOADED
        b.run(1.0)
        assert all(k != 'helm' for k, _ in b.take())


def test_a_hand_over_off_free_water_backs_out_first_then_sends_the_section():
    # a visitor drove the boat into the mud and left the pad (beluga, 2026-10-22)
    b = Boat(idle_timeout=5.0, recover_reverse_s=1.0, recover_throttle=-1.0,
             recover_hold_s=2.0)
    b.run(3.0)
    b.take()
    assert b.core.state == wc.MANUAL
    b.water = lambda now: (False, 40.0)
    b.run(2.5)
    assert b.core.state == wc.AUTONOMOUS
    out = b.take()
    assert ('mode', 'standby') in out and ('helm', FULL) in out
    assert ('mode', 'autonomous') not in out and b.sent == []    # no lines into the shallows
    assert b.core.mission_state == wc.RECOVERING
    assert b.core.snapshot(b.now)['recoveries'] == 1
    assert any('not on free water before the lines: backing off until free water' in line
               for line in b.log)
    _free_after(b, 3.0)
    b.run(6.0)
    assert b.sent == ['replace_task mission_plan b_s1'] and b.subsets == [None]
    assert ('mode', 'autonomous') in b.take()
    assert b.core.mission_state == wc.LOADING


def test_a_hand_over_on_free_water_or_with_no_answer_sends_at_once():
    for water in ((True, 0.0), None):
        b = Boat(idle_timeout=5.0, recover_reverse_s=1.0)
        b.water = None if water is None else (lambda now, w=water: w)
        b.run(8.0)
        assert b.sent == ['replace_task mission_plan b_s1']
        assert all(a != ('mode', 'standby') for a in b.take())


def test_a_repeat_of_the_section_off_free_water_backs_out_first():
    b = _until_free(repeat_delay=1.0, recover_hold_s=0.0)
    b.tasks(1, done=(0, 1, 2))                       # coasted past the last line's end
    b.water = lambda now: (False, 20.0)
    b.run(2.0)
    assert len(b.sent) == 1 and b.core.mission_state == wc.RECOVERING
    _free_after(b, 1.0)
    b.run(3.0)
    assert len(b.sent) == 2 and b.subsets[-1] is None


def test_off_free_water_with_the_recovery_off_the_lines_go_out_as_before():
    b = Boat(idle_timeout=5.0, recover_reverse_s=0.0)
    b.water = lambda now: (False, 40.0)
    b.run(8.0)
    assert b.sent == ['replace_task mission_plan b_s1']


@pytest.mark.parametrize('bad', [{'recover_throttle': 0.0}, {'recover_throttle': 0.5},
                                 {'recover_throttle': -1.5}, {'recover_max_reverse_s': -1.0},
                                 {'recover_hold_s': -0.1}])
def test_bad_reverse_parameters_are_refused(bad):
    with pytest.raises(ValueError):
        wc.Params(**bad).validate()


def test_the_default_reverse_is_the_old_half_reverse():
    assert wc.Params().recover_throttle == -0.5
    b = _surveying()
    assert b.core.on_aground(b.now)[-1] == ('helm', wc.RECOVER_HELM)


# -- the whole demo's reset (/asv_sim/sim_reset: the panel's or the automatic one) --------

def test_a_demo_reset_makes_a_surveying_boat_send_its_whole_section_again():
    b = _surveying()
    b.tasks(1, done=(0,))                       # one line of three done
    sent_before = len(b.sent)
    assert b.core.on_world_reset(b.now) == []
    assert any('surveying the whole section again' in line for line in b.log)
    assert b.core.state == wc.AUTONOMOUS and b.core.mission_state == wc.NOT_LOADED
    b.run(3.0)
    assert len(b.sent) == sent_before + 1
    assert b.subsets[-1] is None                # the whole section, not the remaining lines
    assert b.core.snapshot(b.now)['teleports'] == 0
    assert ('reset', '') not in b.take()        # the simulator already reset: nothing sent


def test_a_demo_reset_leaves_a_boat_the_pad_drives_to_the_pad():
    b = Boat(idle_timeout=5.0)
    b.run(2.0, joy=touched())
    assert b.core.state == wc.MANUAL
    b.take()
    assert b.core.on_world_reset(b.now) == []
    assert b.core.state == wc.MANUAL
    assert any('next hand-over surveys the whole section' in line for line in b.log)
    b.run(8.0)                                  # let go: the hand-over sends the whole section
    assert b.core.state == wc.AUTONOMOUS and b.subsets[-1] is None


def test_a_demo_reset_abandons_a_recovery_under_way():
    b = _surveying(recover_reverse_s=4.0)
    assert b.core.on_aground(b.now)[0] == ('mode', 'standby')
    assert b.core.mission_state == wc.RECOVERING
    b.core.on_world_reset(b.now)
    assert b.core.mission_state == wc.NOT_LOADED
    assert b.core.snapshot(b.now)['recoveries'] == 0
    b.run(3.0)
    assert b.subsets[-1] is None
    assert wc.RECOVER_HELM not in [a[1] for a in b.take() if a[0] == 'helm']
