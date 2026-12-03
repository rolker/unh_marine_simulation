# Ocean Discovery Day 2026: demo report

The four-boat survey demo (`run_demo.sh --nav`, this package) ran on the event computer
`pickerel` at Ocean Discovery Day, Friday 2026-10-23 and Saturday 2026-10-24. Visitors drove
the boats with gamepads; idle boats surveyed on their own. This report is what the recordings
say about how the demo was used, how the autonomy and the mapping held up, and what is worth
knowing for real operations.

All figures come from the run recordings in `~/data/logs/demo/` on `pickerel` (see
[Data and method](#data-and-method)). Times are local (EDT).

## Summary

- **About 530 visitor driving sessions over the two days.** That is 25.7 boat-hours of driving
  (median session 1.2–1.8 min). All four pads were used about equally.
- **6,400 km sailed over Friday and Saturday**: 1,315 km by visitors, 5,100 km autonomous.
  **232 km² newly mapped**, which is about 130 fills of the 1.78 km² survey area. About 88% of it
  met the survey standard.
- **No crashes in the Saturday run.** Friday afternoon's start (14:50) ran 65 h, through
  Saturday and Sunday, until it was stopped on Monday 08:03, with no process deaths before that
  stop. The nine restarts on Friday morning were planned, each one to install fixes.
- **Visitors were hard on the boats, as intended.** With a visitor driving, contacts were about
  8× as frequent as under autonomy, and there was a deliberate bumper-boat session (Saturday
  13:30–13:40, 200 boat-to-boat contacts in that hour).
- **Three findings matter beyond the demo** (details in
  [Relevant to real operations](#relevant-to-real-operations)):
  - CUBE drops soundings once its full-grid republish no longer fits in the publish interval.
  - The crabbing follower often reaches the end of a survey line without being accepted, then
    aborts on stall rule 1.
  - nav2 containers crash at every shutdown.

## What ran

| Repo (all on `jazzy`) | Commit at the 14:50 Friday start |
|---|---|
| unh_marine_simulation | `b9a12c2` |
| unh_marine_navigation | `32d6aff` |
| cube_bathymetry | `ff47b98` |
| camp | `2bdad83` |

The table gives the branch heads at that time. Friday's earlier runs had older commits.

- **Boats:** four (bluefin, clownfish, urchin, beluga), 35 × 15 m hulls in CAMP.
- **Speeds:** survey speed 10 m/s (19.4 kn); manual top speed 40 m/s.
- **Sonar:** 10 Hz pings with a 150° swath.
- **Mapping:** one fused CUBE grid at 2 m resolution, published every 0.5 s.
- **Survey area:** a 1.78 km² polygon in Portsmouth Harbour, split into four grid cells, one per
  boat.
- **Navigation on:** nav2 with the crabbing path follower, the stall monitor, the end-gate goal
  checker, the avoidance controller and an AIS costmap layer fed by simulated AIS between the
  boats.
- **Auto-reset:** the demo resets itself once coverage reaches 70% and every boat has been
  autonomous for 30 s (raised from 50% on Friday morning, `866c5ce`).
- **DDS:** Fast DDS on UDPv4 only. Shared memory was turned off in the host-local `env.bash`
  after the startup hangs described below.

## Visitor use

A *session* is one continuous stretch with a boat in MANUAL. A pause longer than the 10 s idle
timeout hands the boat back to autonomy, so one visitor can count as several sessions.

| | Friday | Saturday |
|---|---|---|
| First / last session | 08:25 / 14:51 | 08:15 / 15:23 |
| Sessions | 258 | 273 |
| Time on the pads | 14.4 boat-h | 11.3 boat-h |
| Median session | 1.8 min | 1.2 min |
| 90% of sessions shorter than | 10.3 min | 5.7 min |
| Longest session | 18.8 min | 21.0 min |
| All four pads in use | 39% of the time | 19% |
| No pad in use | 28% | 43% |
| Busiest hours | 09:00–13:00 | 11:00–15:00 |

Sessions per boat were 60–76 on each day, so no seat went unused.

**Driving style.**
- **Speed.** Visitor boats had a median speed of 12.8 m/s and spent 9% of their time above
  30 m/s (top 45 m/s). Autonomous boats held 10 m/s (90% of the time under 11.1 m/s).
- **Contacts per boat-hour** (Friday 08:37 to Monday 08:03, 25.6 boat-h manual and 260 boat-h
  autonomous):

  | Contact | Manual | Autonomous |
  |---|---|---|
  | Another boat | 18.7 | 2.1 |
  | Terrain (grounding) | 17.3 | 2.3 |
  | Charted object | 8.8 | 1.4 |

- **What visitors hit.** The most common charted objects were shoreline constructions (SLCONS,
  349), obstructions (OBSTRN, 170) and pontoons (PONTON, 66).
- **How hard.** Visitor groundings had a median closing speed of 10.3 m/s, and 10% were above
  29.8 m/s.

## Distance and coverage

The "event" window is 08:00–16:00. "Rest of day" is the other 16 hours of that calendar day;
Friday's includes 00:00–08:00 from Thursday's overnight stress run.

| Friday + Saturday | Manual (visitors) | Autonomous, event | Autonomous, rest of day |
|---|---|---|---|
| Distance | 1,314 km | 1,170 km | 3,930 km |
| New area mapped | 31.9 km² | 38.6 km² | 161.5 km² |
| Of that, meeting the standard | 26.0 km² (81%) | 34.5 km² (90%) | 143.3 km² (89%) |
| New area per km | 0.024 km² | 0.033 km² | 0.041 km² |

| Day | Visitor km | Autonomous km (event / rest of day) | New km², visitors | New km², autonomous (event / rest of day) |
|---|---|---|---|---|
| Fri | 743 | 537 / 1,966 | 20.3 | 19.0 / 91.6 |
| Sat | 572 | 633 / 1,964 | 11.6 | 19.6 / 69.9 |

**Reading the coverage numbers.**
- **Visitors drove half the event distance but mapped less than half the new area.** They
  re-crossed water that was already mapped.
- **The 81% meeting the standard** fits their higher speeds.
- **Part of the gap is the reset rule.** No auto-reset happens while anyone is driving, so
  during the event the grid filled to 95% (Friday) and 93% (Saturday). Near the top there is
  little new water left for anyone.
- **Unattended, the demo reset every ~15 min at 70%**, which keeps fresh water in front of the
  boats. That is why autonomous new area per km is highest outside the event.

## Autonomy performance (unattended)

These numbers cover Friday 15:00 to Monday 08:00, with no visitors. The demo reset itself 3–4
times an hour (230 world resets over the whole 65 h run).

- **Survey lines.** Each hour about 155 lines completed and 15–25 failed (≈11%). There were
  about 2 teleports and 20–30 recoveries an hour.
- **Groundings.** 2.3 per boat-hour. The median recorded depth was 3.15 m, much deeper than the
  0.4 m draft. That depth is sampled under the hull centre, so my unconfirmed guess is that a
  corner of the 35 × 15 m footprint touched first (see
  [Demo issues](#demo-issues-for-next-time)).
- **Boat-to-boat contacts.** 420 over the 65 h, median closing speed 4.5 m/s:
  - 264 (63%) within 60 s of a world reset;
  - 18 within 60 s of a teleport;
  - 138 at other times.

  Most involve beluga or bluefin against clownfish or urchin. Two seconds after a reset the
  closest pair of boats is a median of 47 m apart. This matches the roster's start line, where
  boats sit about 48 m apart centre to centre: 35 × 15 m hulls with about 33 m between hulls.
  They then cross while heading to their cells.

## Stability

- **Friday's nine restarts were planned.** Each stop matches a set of fixes installed during
  the event: the 70% auto-reset and CAMP track clearing (08:25), overlapping survey cells (09:0x),
  the 1 m depth contour (10:3x), the land raised above the tide (12:0x) and CAMP hull drawing
  (14:4x).
- **The 14:46 start was stopped after three minutes.**
- **The 14:50 start ran 65 h.** Its only process deaths are the nine at the Monday stop.
- **Every stop of every run ends the same way.** Three of the four nav2 component containers
  die with SIGSEGV (-11) after SIGTERM, and the fourth is SIGKILLed (-9). Each `joy_linux_node`
  aborts (-6) after ignoring SIGINT.
- **The recording cost:** 17 GB for the 65 h run, about 260 MB/h of small topics in MCAP+zstd.

## Relevant to real operations

These findings involve code or behaviour shared with the real boats. bizzyboat, echoboat and
ben configure the crabbing path follower; bizzyboat and izzyboat launch `cube_bathymetry`.

### 1. CUBE loses soundings once its full-grid republish no longer fits the publish interval

`cube_bathymetry` rebuilds and sends the whole grid every `grid_publish_interval` (0.5 s
here). The `publish_thread` option (`7913170`) moves that work to a worker thread, and
`soundings_queue_depth` was 200. Even so, the time per publish grew in step with covered area.
The table uses the ingest reports (every 10 s, ~23,500 of them) for the 65 h run:

| Grid coverage | Mean publish time | Soundings lost |
|---|---|---|
| 0–20% | 60–117 ms | 224 (only at 0–5%, right after resets) |
| 20–60% | 135–257 ms | 0 |
| 60–80% | 339–420 ms | 0 |
| 80–85% | 483 ms | 2,416 |
| 85–90% | 483 ms | 10,843 |
| 90–95% | 507 ms | 17,433 |

**What went wrong.**
- **When.** Once the publish took about as long as the 0.5 s interval, the ingest callback was
  busy 100% of the time.
- **Effect on ingest.** Soundings waited about 5 s in the queue, the ingest rate fell from
  40/s to 8–27/s, and messages were lost.
- **How much.** 30,916 soundings were lost, detected as gaps in the publisher sequence numbers.
  That is 2.4% of all soundings in the event hours, and every one was lost between Saturday
  12:10 and 14:50. Unattended (8.07 M soundings, resets at 70%) none were lost.
- **The worker thread did not keep ingest separate from the publish.** The longest gap between
  ingest callbacks (~530 ms) matched the publish time: `snapshot` ~280 ms plus `coverage_push`
  ~240 ms.

**Why it matters for real surveys.**
- **Real grids get far bigger.** At 2 m cells, 1.4 km² was enough to reach this point, and a
  day's survey grid grows well past that. With full-grid republish at a fixed interval, a real
  boat would start losing soundings at some grid size, and only the ingest report would show
  it.
- **Possible fixes:**
  - publish only the changed part of the grid (incremental or dirty-subwindow mode);
  - scale the interval with grid size;
  - fully separate ingest from snapshot and coverage.
- **Treat ingest-report losses as an alarm in the field.**

### 2. Crabbing follower: boats reach the line end without being accepted, then abort on stall rule 1

Over the 65 h run the controller aborted FollowPath 971 times, 967 of them on stall rule 1:
"distance to go not reduced for 30 s".
- **Where.** 700 (72%) happened with the cursor on the **final segment** of the line.
- **How close the boat got.** The median best distance to go was **22 m**. The median distance
  at the abort was **81 m**, so the boat came close to the end, was not accepted, and drifted or
  steered away.
- **The pattern is in the code from 2026-10-22.** The end-gate goal checker (`cd87de8`), the
  goal checker chosen per FollowPath in `bt_task_navigator` (`c47995e`), the follower's
  past-end steering (`c90b552`) and the stall monitor (`55aa7b6`, `ccbc9ac`) are all from that
  day. None has run on water.
- **It varies by boat:** clownfish 424 aborts, beluga 230, bluefin 225, urchin 92. Cell
  geometry probably matters, but that is unproven.
- **Investigate before enabling this stack on a boat.** The stall monitor is doing its job as a
  safety net. The question is why a boat 22 m from the end isn't accepted, and why past-end
  steering doesn't bring it back.

Related noise: each abort also logs `Failed to get result for follow_path/hover in node halt!`
from `bt_task_navigator` (several hundred per boat) at ERROR level. Real ERRORs get lost among
them.

### 3. nav2 component containers crash on every shutdown

Every stop of every run shows the same ending:
- three of the four `component_container_isolated` nav2 containers die with SIGSEGV after
  SIGTERM;
- the fourth has to be SIGKILLed.

Not yet investigated. A boat whose shutdown or restart path relies on a clean nav2 exit (state
saved on exit, lifecycle shutdown hooks, a supervisor waiting for exit 0) is affected the same
way.

### 4. Fast DDS shared memory left behind by killed processes hangs every new participant

Found during setup week (2026-10-21/22):
- **The failure.** A SIGKILLed process can leave a 0-byte `fastrtps_port*` file in `/dev/shm`.
  Every new Fast DDS participant on that host then spins on it forever, so nodes hang silently
  at startup. `fastdds shm clean` skips the file as "in use".
- **Fixes used for the demo:**
  - the manager deletes empty port files before each start (`c639848`);
  - the event host runs Fast DDS on UDPv4 only (`FASTDDS_BUILTIN_TRANSPORTS=UDPv4`).
- **Who is exposed.** Any field host on Fast DDS whose processes can be SIGKILLed: watchdogs,
  OOM kills, power-loss recovery. bizzyboat's operator-bridge scripts set `rmw_zenoh_cpp`, which
  does not use this mechanism.

### 5. Gamepad trigger axes change their rest value after the first press

On the GameSir G7 SE pads, trigger axes 2 and 5 read 0.0 until first pressed, then rest at
+1.0.
- **What broke.** Any logic that learns "rest" at startup or detects activity by deviation from
  rest thinks the pad is held forever. In the demo, a boat never handed back to autonomy.
- **The demo fix.** It watches only the stick axes and buttons, and re-learns rest after a
  still period.
- **Real boats.** The same caution applies to any pad-based takeover or deadman logic.

### 6. Velocity frame convention: the sim used to lie

Before `04aa7bd` (2026-10-22), `asv_sim` published the nav velocity with ENU components under
a body frame_id. `mru_transform` rotates by frame_id, so speeds downstream were wrong, which
caused the speed runaways seen in the first nav rehearsals. The real boats publish body-axes
velocity.
- **Older simulations.** Tuning or conclusions from simulations before that commit should be
  re-checked.
- **Other publishers.** Any other source feeding `mru_transform` (replays, other sims) must
  match frame_id and axes.

### 7. AIS-only awareness did not keep autonomous boats apart

The AIS costmap layer and the avoidance controller were on, and still 138 unattended
boat-to-boat contacts were not caused by a reset or a teleport. That is about 2 per hour
across the fleet, at low closing speeds.
- **The demo crowded the boats.** Cells overlap on purpose (`grid_extend_*`), the hulls are
  35 m long and lines are 60 m apart.
- **Real multi-boat work.** Before relying on the AIS layer and the avoider to keep vehicles
  apart, check this with realistic hulls and spacing.

### 8. Coverage scoring is judged against the instantaneous surface (open)

During the event, `coverage_assessment` was changed to count seafloor that dries at low tide
as covered (`fef36ef`). The standard is now judged against `max(depth, 0)` relative to the
instantaneous sea surface. Two questions are open, and the design was flagged for a revisit
after the event:
- a fixed datum versus the instantaneous surface (S-44 3.2.1 against `SurveyStandard.msg`);
- the `CoverageAssessment` / `CoverageContribution` message comments still describe the old
  rule.

## Demo issues for next time

- **Reset start line too tight.** The four starts are ~48 m apart for 35 × 15 m hulls, which
  causes 63% of unattended boat-to-boat contacts. Space them further apart, or stagger the
  restart.
- **Groundings in "deep" water.** The median depth at an autonomous grounding is 3.15 m. Check
  whether the hull footprint is what touches, and if so log the depth at the contact point.
- **Generated nav costmap.** Replace `demo_costmap.py` (the static map plus a shared map server)
  with the existing chart path: `s57_grids` on the ENC cells `asv_sim` already ships, plus
  `s57_layer` in both costmaps. The same applies to the watchdog's line clipping.
- **Shutdown hangs.** The manager tick blocked in `destroy_client` after the nav2 containers
  segfaulted (fixed by the manager_fix merge, `8e22bcd`). The containers still crash, see item 3
  above.
- **Recording.** Worked as designed. It is the reason this report exists.

## Data and method

- **Runs.** `~/data/logs/demo/<stamp>/` on `pickerel`: three runs on Thursday 2026-10-22
  (14:38, 15:01, 16:06 to Friday 08:36), ten starts on Friday (one at 08:36 never recorded),
  and the long run `20261023-145027` (Friday 14:50 to Monday 08:03, 392 MCAP files, 17 GB).
  The bags were only read, never modified.
- **Topics used.** `<boat>/demo_watchdog/state`, `<boat>/piloting_mode`,
  `<boat>/sensors/nav/position` and `velocity` (sampled at 1 Hz), `/asv_sim/collisions`,
  `/asv_sim/sim_reset` and the per-boat resets, `/demo/demo_auto_reset/state`,
  `/coverage_assessment`, and `/rosout` at WARN and above. The CUBE ingest reports come from
  `console.log`.
- **Distance.** Sums of 1 Hz position steps. Steps faster than 50 m/s (1,726 teleport or reset
  jumps) are dropped, and every kilometre counts because the sonar pings throughout.
- **Coverage.** The sum of every increase in `area_covered` (and `area_meeting_standard`)
  between resets. Decreases other than resets were negligible: 0.17 km² against 443 km² of
  gains over the whole recording.
- **Manual vs autonomous coverage** is an estimate. CUBE fuses all boats into one `fleet`
  source, so each second's gain is split by the distance each mode travelled in that second.
- **Mode.** Taken from the watchdog state. A boat counts as manual only while its watchdog
  says MANUAL.
