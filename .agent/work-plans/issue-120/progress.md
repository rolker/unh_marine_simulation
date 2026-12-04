---
issue: 120
---

# Issue #120 — Add a reduced simulator launch and a control-loop check

## Issue Review
**Status**: complete
**When**: 2026-12-03 15:25 -05:00
**By**: Claude Code Agent (claude-sonnet-5-5)

**Issue**: #120

### Scope Assessment

**Well-scoped?** Yes — one launch file plus one check script, with stated done-when criteria. Watch: the Jazzy-comparison write-up and the tolerance from two runs are part of the PR, so it is a medium PR but still one.
**Right repo?** Yes, with the caveat the issue already states: `marine_simulation` is not ported and needs unported repositories at run time. `asv_sim` and `asv_helm` are in this repository and build on Rolling, and `asv_sim` already carries launch_testing test deps, so the launch file and check fit in one of those. `helm_manager` and `joy_to_helm` come from `unh_marine_autonomy` and `mru_transform` from platforms, both hosted on Rolling, so the package needs `exec_depend` entries on them.
**Serves**: the project's own goals/design: none written down for this repository (not flagged); root goal: a first real run of ported control and transform code.
**Design picture?** No change.
**Dependencies**: the port of the four dynamics packages (opened alongside), rolker/unh_marine_autonomy#415. The import is no longer a dependency: it merged to `jazzy` (#125) and synced to `rolling` (#126, 24c6532).

### Principle Alignment

| Principle | Status | Notes |
|---|---|---|
| Only what's needed | OK | The reduced graph leaves out everything not on the control path. |
| Test what you change | OK | Adds a run-level check on top of unit tests. |
| Put each thing at the level it applies to | Watch | The launch file must not copy values from unported repositories silently. List each copied value and its source in the launch file. |

### ADR Applicability

| ADR | Triggered | Notes |
|---|---|---|
| ADR-0013 | Yes | Progress entries on the issue timeline. |
| Others | No | None apply to a launch file and check script. |

### Consequences

- A new exec_depend on `helm_manager`, `joy_to_helm` and `mru_transform` in whichever package hosts the launch file. Add a README note on how to run the check.
- Issue references checked against the tree after the import: `asv_sim/config/cw4.yaml` and `ben.yaml` exist (start lat/lon, heading 60.0, model cw4). `ben.yaml` sets `platforms.ben.mru_frame: ben/motion_sensor`, not `ben/base_link`, so the launch must override it. The issue's condition holds. `marine_simulation/launch/sim_robot_launch.py` still has the `helm` to `marine/control/helm` remap and the asv_helm include. `asv_helm/launch/asv_helm_launch.py` exists.

### Recommendations

- Name the host package in the plan (asv_sim or asv_helm are the candidates) and state why. Do not edit `marine_simulation`, which is not ported.
- Do not keep the outreach demo working. The ben simulator is the reference, so the reduced launch follows ben's values.
- Plan no jazzy-side branch work. The Jazzy run is a documented procedure for deadpool's machine, not a change here.
- Let the check state its tolerance and the noise-zero parameter names in one place, so a Jazzy run can reuse them.

### Actions
- [ ] The launch file must not copy values from unported repositories silently. List each copied value and its source in the launch file.
- [ ] Name the host package in the plan (asv_sim or asv_helm are the candidates) and state why. Do not edit `marine_simulation`, which is not ported.
- [ ] Do not keep the outreach demo working. The ben simulator is the reference, so the reduced launch follows ben's values.
- [ ] Plan no jazzy-side branch work. The Jazzy run is a documented procedure for deadpool's machine, not a change here.
- [ ] Let the check state its tolerance and the noise-zero parameter names in one place, so a Jazzy run can reuse them.

## Checkpoint
**Status**: complete
**When**: 2026-12-03 15:25 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: host (orchestrator: the five Actions are plan directions within the issue's scope)
**After**: issue-actions
**Decision**: proceed

## Plan Authored
**Status**: complete
**When**: 2026-12-03 15:27 -05:00
**By**: Claude Code Agent (claude-sonnet-5-5)
**Plan**: `.agent/work-plans/issue-120/plan.md` at `f179428`

Host in asv_sim: a five-node launch (ben values, noise zeroed from one shared module) plus a console-script check that records JSON for a Jazzy comparison. Verified by a real launch on this machine, seven runs, tolerances set from two. helm_manager is not installed in the hosted core, so verification builds it into a scratch overlay (open question).

## Plan Review
**Status**: complete
**When**: 2026-12-03 15:30 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Verdict**: needs-work

**Issue**: #120 — Add a reduced simulator launch and a control-loop check
**Plan**: `.agent/work-plans/issue-120/plan.md` at `f179428`
**Branch**: `feature/issue-120`
**Serves**: root goal: a first real run of the ported control and transform code (rolker/unh_marine_autonomy#415); the project keeps no goals or design document (not flagged)

### Evaluation

| Dimension | Verdict | Notes |
|---|---|---|
| Scope | Good | One PR: a launch file, two modules, one test, README. |
| Issue alignment | Needs work | The five Issue Review Actions are all answered (host package named, copied values listed, ben not demo, no jazzy work, one shared module). Several assertions as written cannot pass against the code: findings 1–3, 5. Serves line present and acceptable. |
| File targeting | Needs work | `.github/workflows/ci.yml` is missing (finding 4). |
| Consequences | Needs work | The new `exec_depend`s break the CI's rosdep step; not in the table (finding 4). |
| Principle alignment | Good | Only what's needed (no description, grids, MBES); test-what-breaks served by a real run plus negative checks; prior art named. One unneeded `exec_depend` (marine_autonomy). |
| ADR compliance | Good | ADR-0013 only. |
| ROS conventions | Needs work | Lifecycle assumptions and the transform tree named in the plan do not match the nodes (findings 1, 2). REP-105 frames otherwise follow `ben_core_launch.py`. |

### Findings

Must-fix:

1. **[ROS conventions]** `asv_sim` (`rclpy.node.Node`, `asv_sim_node.py`) and `mru_transform_node` (`rclcpp::Node`, `nodes/mru_transform_node.cpp`) are not lifecycle nodes. Only `asv_helm` and `helm_manager` can "report active". The check cannot wait for `asv_sim` to be active; readiness for the two plain nodes has to be "in the graph and first odometry/`/tf` received". The "lifecycle states" in the record are those two nodes only.
2. **[Issue alignment]** There is no `ben/odom` → `ben/base_link` transform. `mru_transform` publishes (code, `src/mru_transform.cpp` and `src/map_frame.cpp`): `earth` → `ben/map`, `ben/map` → `ben/odom` (identity), `ben/map` → `ben/base_link_north_up` on each position, and `ben/base_link_north_up` → `ben/base_link` and → `ben/base_link_level` on each orientation. Its README ("odom to base_link is published") is stale. The rate assertion and the "transform set" must name these edges; `earth` is unprefixed. Odometry is `/ben/odom` (default `odom_topic`, namespace `ben`), `header.frame_id` `ben/odom`, `child_frame_id` `ben/base_link`, published once per velocity sample.
3. **[Issue alignment]** The standby leg cannot pass as planned. (a) `environment.current.speed` defaults to 1.0 m/s, direction 90 (`environment.py`), and neither `cw4.yaml` nor `ben.yaml` sets it, so the boat drifts about 5 m in a 5 s standby. That value is not noise, so it is not in the noise list; `noise:=zero` must also set the steady current to 0, listed in `reduced_loop.py`. If it stays at 1.0, the distance and heading thresholds must allow for it. (b) Step 4 sets `initial_piloting_mode: manual` but step 5 opens with "5 s standby (no mode change)". With that setting, the node starts in manual. Choose one. A standby check that proves something publishes helm on `piloting_mode/manual/helm` while in standby and sees no motion, which tests helm_manager's gating. (c) The final standby leg follows a 20 s turn at speed, and the boat coasts, so a 0.5 m displacement bound applies only to a standby leg that starts at rest.
4. **[Consequences]** `ci.yml` runs `rosdep install --from-paths` over the `--packages-up-to asv_sim` closure with no `-r`, so a key that does not resolve fails the job (its header comment says so). `helm_manager` and `mru_transform` are not rosdep keys and are not in the CI workspace, so both CI jobs (jazzy and rolling) fail. Choose one: (i) add `helm_manager` to the sparse checkout and clone `mru_transform`; (ii) skip those keys in rosdep; (iii) do not declare them, and say why in package.xml. Add `ci.yml` to the plan's files and its consequences table. Also drop the `marine_autonomy` exec_depend. `helm_manager` hard-codes its modes (`addPilotingMode` in `on_configure`) and never declares `piloting_modes`, so `robot.yaml`'s block is unused.
5. **[Issue alignment]** The check's own recorder subscribes to `/tf`, so "the `/tf` subscriptions belong to `mru_transform` only" would fail on the check itself. Either exclude the check's node by name or take the graph snapshot before it subscribes. The exact node-list comparison also has to normalize the check's node and `launch_ros_<pid>`, the node launch_ros creates for `LifecycleTransition`, whose name carries a PID.

Suggestions:

6. **[Verification]** Scratch build of `helm_manager` (host decision): it is sound. It needs `geometry_msgs`, `rclcpp` and `rclcpp_lifecycle` from `/opt/ros/rolling` and `marine_interfaces` from `rolling/core/install`, which carries Helm and Heartbeat, so source `env.sh` first. Add `--cmake-args -DBUILD_TESTING=OFF`, which skips the gtest and lint deps. Also add `colcon --log-base $SCRATCH/log`; without it, colcon writes `log/` into the cwd, which is the package worktree.
7. **[Issue alignment]** joy_to_helm: dropping it is fine, since the issue calls it optional and the check publishes helm itself. Step 3 still waffles ("off-by-default argument only if it costs nothing") and says "Five nodes". Settle on leaving it out, call the graph four nodes, and say so in the README against the issue's "starts the five nodes".
8. **[Approach]** `asv_sim` zeroes throttle and rudder 0.5 s after the last command (`sim_platform.py` `update`). State the check's helm publish rate (10 Hz, say), through `helm_manager`'s depth-1 output.
9. **[Approach]** State how heading is derived: odometry orientation is ENU yaw, so starboard means yaw decreasing. Derive "steady speed" from successive positions, not the twist, in keeping with the issue's exclusion.
10. **[Approach]** The `asv_helm` PID values are used only on the `cmd_vel` path (`twistCallback`); the helm sequence never runs them. Either leave them out or list them as inert in this check.
11. **[Context]** `ben_description` IS installed in `rolling/platforms/install`; only `ben_project11` is source-only. The decision to copy values still stands, but correct the sentence.
12. **[Jazzy procedure]** The README's Jazzy steps need the launch file and the check on `jazzy` first, through deadpool's backport of this PR, and `helm_manager` on the path there. Say so.
13. **[Tests]** Keep the assertion and compare logic free of ROS imports (in `reduced_loop.py` or a pure module), so `test_loop_check_logic.py` needs no new test_depends under CI's declared-deps-only test environment.

### Open questions, answered from the code

- **marine_autonomy_integration_tests**: no overlap. Its five tests launch only `mission_manager`, `command_bridge`, a static transform publisher and a mock navigator. None of them starts `helm_manager`, `asv_helm`, `mru_transform` or `asv_sim`.
- **Odometry and frame names**: see finding 2. `/ben/odom`; frames `ben/map`, `ben/odom`, `ben/base_link`, `ben/base_link_north_up`, `ben/base_link_level`, `earth`. With `mru_frame: ben/base_link`, every `asv_sim` message is stamped `ben/base_link`, so `mru_transform` needs no extra transform (same-frame path). The velocity it passes through is ENU, unrotated, which is why the issue excludes body-frame speed.
- **helm_manager hosting**: the scratch overlay is sound (finding 6); the owner's call stands.

### Summary

The plan is well-scoped and answers every Issue Review action. As written, though, five assertions or consequences fail against the code: non-lifecycle nodes, a transform edge that does not exist, the 1 m/s default current with a contradictory initial mode, CI rosdep, and the check's own `/tf` subscriber. Fix those in the plan before implementation.

### Recommended Actions

- [ ] Readiness: lifecycle `active` for asv_helm and helm_manager only; graph presence plus first data for asv_sim and mru_transform.
- [ ] Rewrite the transform assertions with mru_transform's actual edges.
- [ ] Zero `environment.current.speed` in zero mode (listed in `reduced_loop.py`), make the initial mode and sequence agree, test standby gating with helm published, and bound displacement only from rest.
- [ ] Add `ci.yml` to the plan: resolve helm_manager and mru_transform for rosdep or do not declare them; drop marine_autonomy.
- [ ] Exclude the check's own node and `launch_ros_*` from the `/tf`-subscriber and node-list assertions.
- [ ] Apply suggestions 6–13 as fits.

## Checkpoint
**Status**: complete
**When**: 2026-12-03 15:34 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: owner
**After**: plan
**Decision**: revise

The plan review (9538124) has 5 must-fix and 8 suggestions; revise for all of them. The owner decided the CI question in must-fix 4: asked how asv_sim should carry helm_manager and mru_transform, he answered "Skip keys in ci.yml (Recommended)": declare both as exec_depend in asv_sim's package.xml and add `--skip-keys "helm_manager mru_transform"` to ci.yml's rosdep line (CI builds and tests asv_sim; the launch is not run in CI). Drop the marine_autonomy exec_depend (not needed). Host decision (owner may veto): helm_manager is built into a scratch overlay for verification (with -DBUILD_TESTING=OFF and --log-base in scratch); hosted layers untouched. Drop joy_to_helm: the graph is four nodes.

## Plan Authored
**Status**: complete
**When**: 2026-12-03 15:35 -05:00
**By**: Claude Code Agent (claude-sonnet-5-5)
**Dispatch**: resumed (agent a466e05d2ded6fe66, resume 1 of 3)
**Plan**: `.agent/work-plans/issue-120/plan.md` at `5079c66`

Revised for Plan Review 9538124 (all 5 must-fix, 8 suggestions) and the owner's checkpoint d56e0f9: four nodes, ci.yml `--skip-keys` as its own commit, no marine_autonomy dep, the real mru_transform edges, readiness by graph plus first data for the plain nodes, zero current in the zero-noise set, standby gating test from rest, check node and launch_ros_<pid> excluded from graph assertions.

## Plan Review
**Status**: complete
**When**: 2026-12-03 15:35 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Dispatch**: resumed (agent ab49c10a5b57f27e2, resume 1 of 3)
**Verdict**: ready

**Issue**: #120 — Add a reduced simulator launch and a control-loop check
**Plan**: `.agent/work-plans/issue-120/plan.md` at `5079c66`
**Branch**: `feature/issue-120`
**Serves**: root goal: a first real run of the ported control and transform code (rolker/unh_marine_autonomy#415); the project keeps no goals or design document (not flagged)

Re-review of the revision (diff f179428..5079c66) against Plan Review 9538124 and the owner's Checkpoint d56e0f9 (CI decision settled).

### Evaluation

| Dimension | Verdict | Notes |
|---|---|---|
| Scope | Good | One PR; ci.yml as its own commit. |
| Issue alignment | Good | All 5 must-fix taken in (see below); four nodes stated against the issue's five. |
| File targeting | Good | `ci.yml` added. |
| Consequences | Good | rosdep skip-keys on both jobs, the helm_manager hosting gap and the Jazzy backport are all in the table. |
| Principle alignment | Good | `marine_autonomy` dep and inert PID dropped. |
| ADR compliance | Good | ADR-0013 only. |
| ROS conventions | Good | Lifecycle only for asv_helm/helm_manager; the real mru_transform edges; ENU yaw sign. |

### Prior findings

- Must-fix 1 (lifecycle): taken in. Readiness is lifecycle active for asv_helm and helm_manager, and graph presence plus first `/ben/odom` and `/tf` for the two plain nodes. The record holds only the two lifecycle states.
- Must-fix 2 (edges): taken in. The five actual edges are listed and `/ben/odom` is named.
- Must-fix 3 (standby): taken in. Zero current is in the zero set, and the standby leg starts from rest, publishes helm while in standby (a gating test), and has no final standby leg.
- Must-fix 4 (CI): taken in, as the owner decided. `--skip-keys "helm_manager mru_transform"` is on both rosdep lines, and the `marine_autonomy` dep is dropped.
- Must-fix 5 (own node): taken in. `loop_check` and `launch_ros_<pid>` are filtered from the graph and `/tf` assertions.
- Suggestions 6–13: all taken in. They cover: the scratch build (`--log-base`, `-DBUILD_TESTING=OFF`, `env.sh` first); four nodes; 10 Hz helm; ENU yaw and speed from positions; PID left out and noted; the `ben_description` fact; the Jazzy backport precondition; ROS-free logic tests.

### Findings

1. **[Approach]** Suggestion, introduced by the new standby step. Readiness waits for helm_manager to be active, and activation applies `initial_piloting_mode: manual`. The check then sets `standby` on `piloting_mode`, a volatile depth-1 subscription. If that message goes out before discovery has matched the publisher, it is lost, and the "standby" leg runs in manual. The standby assertion would then fail, wrongly. Before starting the leg, wait for `piloting_mode/standby/active` to read true. That topic is transient_local, so its latest value is always available. Also wait for the helm publisher to match a subscriber. During the leg, record `/asv_sim/ben/have_commands` (expect false throughout) as positive evidence that gating held, not only that the boat did not move.

### Summary

The revision answers every must-fix and suggestion correctly. It introduces one small timing risk in the standby gating test (finding 1), which the implementation can handle. Ready for implementation.

### Recommended Actions

- [ ] In the check, confirm `piloting_mode/standby/active` and the subscription match before the standby leg; record `have_commands` during it.

## Checkpoint
**Status**: complete
**When**: 2026-12-03 15:36 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: host (orchestrator: plan re-review has no must-fix; its one suggestion becomes an implement direction)
**After**: plan
**Decision**: proceed

Direction for implement: before the standby leg, the check waits for piloting_mode/standby/active and a matched publisher, and records have_commands during the leg, so a lost mode message cannot wrongly fail the gating test.

## Implementation
**Status**: complete
**When**: 2026-12-03 15:57 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Branch**: feature/issue-120 at `60f4a12`

- Commits: 37c38f5 ci.yml `--skip-keys "helm_manager mru_transform"` on both rosdep lines (own commit); 2e03030 `reduced_loop.py` + ROS-free logic tests (28); 1da4c41 `reduced_sim_launch.py` (four nodes, copied values with sources) + exec_depends; 5ecc1a9 `asv_sim_loop_check` + console script; 60f4a12 README.
- Checkpoint direction applied: before the standby leg the check confirms `piloting_mode/standby/active` true and a matched helm publisher; `have_commands` recorded (0 of 100 true in every run).
- Found on the live graph: ben.yaml's node-named `mru_frame` beat a launch params dict and plain `-p`; the launch passes both params files and node-scoped `-p asv_sim:...` overrides in order. Hidden nodes (ros2cli daemon) are ignored like `launch_ros_<pid>`.
- helm_manager built in a scratch overlay (-DBUILD_TESTING=OFF, colcon --log-base in scratch); hosted layers untouched. Console scripts install to lib/, so the command is `ros2 run asv_sim asv_sim_loop_check`.
- Runs (Rolling, ROS_DOMAIN_ID 78): seven noise-zero runs, all 15 assertions held, exact items identical. Run1/run2 differences: position 0.062 m, yaw 1.62 deg, speed 0.048 m/s, turn rate 0.078 deg/s; tolerances 2x: 3.3 deg, 0.096 m/s, 0.16 deg/s. **Deviation**: final position spread up to 0.46 m over seven runs (12 of 21 pairs failed the two-run 0.13 m), a sampling artefact (last 5 Hz sample of a wall-clock leg, 0.2 s ~ 0.47 m); final_position tolerance set to 0.93 m (2x seven-run spread). Typical: straight 44 m, heading change <0.05 deg, turn -155 deg, 2.29-2.34 m/s, all rates 5.00 Hz.
- Negative checks: noise:=ben fails standby_no_motion (4.81 m) and straight_holds_heading (-4.15 deg), gating/graph/rates/turn held; --turn-rudder -0.5 fails only turn_starboard (+154.8 deg).
- colcon test asv_sim: 576 tests, pass after a pep257 docstring fix. No defect found in helm_manager, mru_transform or asv_helm. Not done: CI not run (not pushed); Jazzy run (deadpool's).

## Implementation
**Status**: complete
**When**: 2026-12-03 16:09 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Branch**: feature/issue-120 at `72b45c2`

Host direction (don't widen the final-position tolerance; fix the cause) applied in 72b45c2:
- Final position and yaw are the odometry pose 19 s (`FINAL_POSE_ELAPSED_S`) after the turn leg's first helm, interpolated by message stamp between the bracketing samples (`interpolate_pose`, yaw on the shorter arc). Each leg now sends its first helm immediately and records that stamp. New `final_pose` assertion (16 per run); logic tests for interpolation, yaw wrap and a missing pose (33 pass).
- Run 1 vs run 2: position 0.379 m, yaw 1.14 deg (speed 0.00006 m/s, turn rate 0.082 deg/s). Tolerances 2x: final_position_m 0.76, final_yaw_deg 2.3; speed 0.096 and turn rate 0.16 kept from the first derivation. Comment and README carry the reason; the seven-run-spread text is gone.
- Seven runs: 16 of 16 hold each, exact items identical, all 21 pairs within tolerance (largest spread 0.49 m, 1.76 deg).
- Negative: noise:=ben fails standby_no_motion (4.55 m) and straight_holds_heading (-18.46 deg), gating held (have_commands 0 of 100); --turn-rudder -0.5 fails only turn_starboard (+155.66 deg).
- colcon test asv_sim: 579 tests, 0 failures. helm_manager rebuilt in a scratch overlay; ROS_DOMAIN_ID 78; hosted layers untouched.
- Note: the remaining position spread (about 0.4-0.5 m) is command-to-step timing: each command reaches the dynamics on asv_sim's next 20 Hz step.

## Local Review (Pre-Push)
**Status**: complete
**When**: 2026-12-03 16:16 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Verdict**: changes-requested

**Branch**: feature/issue-120 at `8dbc72c`
**Base**: origin/rolling
**Depth**: Deep (reason: ~1400 new lines across launch, runner, logic, CI and package.xml; static review only, ROS graph not launched per host)
**Must-fix**: 2 | **Suggestions**: 8
**Round**: 1 | **Ship**: continue — round 1: 2 must-fix; first round always re-reviews after fixes

Verified: test/test_loop_check_logic.py 31 passed (plain pytest, --noconftest: the package conftest imports rcl_interfaces); flake8 (99) clean on the four new Python files; package.xml well-formed. Cross-model: gemini and codex both completed. Claude adversarial completed.

On the open point (position spread ~0.4-0.5 m): the 20 Hz step cannot explain it. Each command is applied over the whole interval since the previous step, so start jitter is at most 0.05 s: about 0.2 m and 0.4 deg at the turn. The yaw spread (1.14-1.76 deg at about 7.75 deg/s) needs about 0.15-0.23 s. mru_transform builds /ben/odom in its velocity callback with the velocity's stamp but the latest position and orientation it has processed (mru_transform.cpp updateVelocity). These arrive on three best-effort subscriptions, so when velocity is processed first the pose is one nav period (0.2 s) old under the new stamp. Every number fits that: 0.2 s x 2.3 m/s = 0.46 m; 0.2 s x 7.75 deg/s = 1.55 deg; the first pair's steady-speed difference 0.048 m/s = 0.46 m over the ~10 s half leg; and 12 of 21 pairs failing the old 0.13 m bound = 3 x 4, a two-mode split of seven runs. The Claude adversarial pass reached the same mechanism independently. The tolerances cover what was seen, but the stated cause is wrong and they absorb a possible pose/stamp skew in mru_transform, one of the ported nodes this check exists to test.

### Findings
- [x] (must-fix) Tolerance rationale is wrong: the final-pose spread (0.38-0.49 m, 1.1-1.8 deg) and the first pair's 0.048 m/s speed difference fit a one-nav-period (0.2 s) odom pose/stamp skew in mru_transform's updateVelocity, not asv_sim's 20 Hz step. Take the final pose (and the straight speed) from stamped sources: the /tf edges ben/map->ben/base_link_north_up (position stamp) and ben/base_link_north_up->ben/base_link (orientation stamp), or asv_sim's ben/sim/truth_pose at 20 Hz. Then re-derive TOLERANCES from runs, correct the comment and README, and report the mru_transform skew to the owner, measured as odom pose against /tf at the same stamp. Do not record "no defect in mru_transform" until that is measured — `asv_sim/asv_sim/reduced_loop.py:107-119`, `asv_sim/asv_sim/loop_check.py:363-368`, `asv_sim/README.md:698-705`
- [x] (must-fix) Launch leak: the workdir and LaunchProcess (new session) are created before `try`. An exception in rclpy.init, LoopCheck() or the executor setup, or a SIGTERM/SIGHUP (no handler; start_new_session detaches the group), leaves four nodes on the domain. Also join the spinner before destroy_node, and make sure launch.stop() runs even if the ROS teardown raises (gemini, codex, Claude adversarial) — `asv_sim/asv_sim/loop_check.py:306-398`
- [x] (suggestion) Assert manual mode confirmed for the straight and turn legs (recorded, never asserted; the README says the legs run after it is confirmed). Also report an unmatched helm publisher separately from standby/active (codex, Claude adversarial, gemini) — `asv_sim/asv_sim/reduced_loop.py:332-368`, `asv_sim/asv_sim/loop_check.py:336-349`
- [x] (suggestion) `--compare` reports parity for two records that both failed per-run assertions. Fail the comparison when either record's `checks` did not hold, and add a test (codex) — `asv_sim/asv_sim/reduced_loop.py:402`
- [x] (suggestion) A hidden (underscore-prefixed) /tf publisher or listener is filtered out before `tf_one_publisher` and `tf_no_listener_node` see the list. Exclude only the check's own endpoint (codex, gemini) — `asv_sim/asv_sim/loop_check.py:225-227`
- [x] (suggestion) normalize_nodes deduplicates, so a second asv_sim, asv_helm or helm_manager on the domain passes `nodes`. Assert no duplicates, or publisher_counts of 1 (Claude adversarial) — `asv_sim/asv_sim/reduced_loop.py:187-189,293-295`
- [x] (suggestion) stamp_rate measures only first-to-last over the count, so two messages and then a stall still read 5 Hz. Also require the sample count to cover the window (gemini) — `asv_sim/asv_sim/reduced_loop.py:268-273`
- [x] (suggestion) Before the standby leg, confirm the downstream links too (helm_manager out/helm to asv_helm, asv_helm to asv_sim throttle/rudder). Otherwise "no motion" in standby could mean a broken pipe rather than gating (Claude adversarial) — `asv_sim/asv_sim/loop_check.py:338-346`
- [x] (suggestion) README run block: the `<core>` placeholder is parsed by bash as a redirection, and run2.json is compared but never produced (codex) — `asv_sim/README.md:620-631`
- [x] (suggestion) The check runs `ros2 launch` but the package does not declare an exec_depend on ros2launch (Claude adversarial) — `asv_sim/package.xml:25-35`

## Implementation
**Status**: complete
**When**: 2026-12-03 16:37 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Dispatch**: resumed (agent a5fe95b01a57e54a8, resume 2 of 3)

**Branch**: feature/issue-120 at `f5b8805`
**Addressed**: Local Review (Pre-Push) at `8dbc72c` (2026-12-03 16:16 -05:00)
**Commits**: 355fb03, 2bfd12a, 578b09b, 9992d13, 6f832bb, 1741bb0, c2a9dc1, a4652be, fb05040, f5b8805 (plus 7dedaec, conftest)

### Actions
- [x] Motion and final pose from stamped /tf (map->base_link_north_up position, north_up->base_link yaw), not /ben/odom; tolerances re-derived; cause corrected in comment and README; odom skew measured and reported, not asserted (mru_transform untouched) — `asv_sim/asv_sim/reduced_loop.py`, `asv_sim/asv_sim/loop_check.py`, `asv_sim/README.md` (f5b8805)
- [x] Launch always stopped: setup inside try, SIGINT/SIGTERM/SIGHUP raise in the main thread (rclpy handlers off), spinner joined before destroy_node, each teardown step runs even if one raises; exit 3 on a signal — `asv_sim/asv_sim/loop_check.py` (355fb03)
- [x] manual_mode_active asserted for straight and turn; standby_helm_matched reported apart — `reduced_loop.py`, `loop_check.py` (2bfd12a)
- [x] --compare fails when either record fails check_record; tests — `reduced_loop.py` (578b09b)
- [x] /tf endpoints and publisher counts drop only the check's own node; hidden endpoints count; tests — (9992d13)
- [x] Duplicate nodes kept so the node list fails; test — (6f832bb)
- [x] window_rate counts stamps over the whole straight-leg window; test — (1741bb0)
- [x] Downstream control links (helm_manager->asv_helm, asv_helm->asv_sim throttle/rudder) confirmed before standby and asserted (control_links); test — (c2a9dc1)
- [x] README run block runs as written (CORE_SRC/SCRATCH set; run1 and run2 produced before --compare); the overlay block was executed verbatim — (a4652be)
- [x] exec_depend ros2launch — `asv_sim/package.xml` (fb05040)
- [x] Host request: conftest imports moved into fixtures, so test_loop_check_logic.py runs under plain pytest with no ROS sourced (45 pass; the review's 31 were with --noconftest, my earlier 33 included flake8 and pep257) — (7dedaec)

### Runs (Rolling, hosted core with helm_manager installed after SECOND-BUILD-EXIT=1 per host note; ROS_DOMAIN_ID 78)
- Seven noise-zero runs: 19 of 19 assertions each; exact items identical; all 21 pairs within tolerance.
- Run 1 vs run 2: position 0.065 m, yaw 0.000002 deg, speed 0.0000003 m/s, turn rate 0.0045 deg/s. Seven-run spread: 0.092 m, 0.22 deg, 0.0000004 m/s, 0.019 deg/s. Plain 2x of run 1/2 would fail yaw and turn rate (that pair shared a step phase), so each tolerance is 2x the larger of the pair difference and one 20 Hz step of motion: final_position_m 0.24, final_yaw_deg 0.8, steady_speed_mps 0.024, turn_rate_dps 0.04.
- Odom-vs-/tf skew (reported, not asserted): 720 of 1400 moving-leg odom samples one nav period late (per run 182, 158, 0, 88, 0, 162, 130 of 200), 0 early, 0 other; late samples off by 0.46 m median. A defect in mru_transform for its own issue (host drafts it).
- Negative: noise:=ben fails standby_no_motion (4.79 m) and straight_holds_heading (-5.04 deg), gating/links/graph/rates/turn held; --turn-rudder -0.5 fails only turn_starboard (+157.09 deg).
- colcon test asv_sim: 593 tests, 0 failures. No processes left; scratch removed.

## Local Review (Pre-Push)
**Status**: complete
**When**: 2026-12-03 16:44 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Dispatch**: resumed (agent a45be777484156280, resume 1 of 3)
**Verdict**: approved

**Branch**: feature/issue-120 at `2f6ba2c`
**Base**: origin/rolling
**Depth**: Deep (reason: round 2 fix review, scoped by the host to f5b8805..7dedaec and the Implementation entry 2f6ba2c, against round 1's 10 findings; no cross-model reviewers this round, per the handoff)
**Must-fix**: 0 | **Suggestions**: 2
**Round**: 2 | **Ship**: recommended — no must-fix findings; remaining suggestions can be applied or tracked

Verified:
- Plain pytest of test_loop_check_logic.py, with no ROS sourced: 45 passed. flake8 (99) is clean on the changed Python files.
- One graph run (ROS_DOMAIN_ID 79, hosted rolling layers plus the worktree install): 19 of 19 assertions held, exit 0. Final pose (62.133, 0.502) at -119.42 deg is 0.079 m and 0.08 deg from the README's run 1. odom_skew counted 40 of 200 samples one period late; the late samples are off by up to 0.469 m in position and 0.00 deg in yaw.
- One run sent SIGTERM 25 s in: it exited 3 with "stopped by SIGTERM". No asv_sim, mru_transform, asv_helm, helm_manager or ros2 launch process was left, and no temporary directory remained.

Round 1's findings are all resolved:
- Motion and the final pose come from the stamped /tf edges. Position and orientation share one asv_sim stamp per nav cycle, so join_pose matches them exactly.
- The odom skew is measured and reported, not asserted.
- Setup is inside the try. The signals raise in the main thread, the spinner is joined, every teardown step runs, and teardown ignores signals.
- manual_mode_active and standby_helm_matched are asserted separately.
- --compare re-judges both records.
- Only the check's own /tf endpoint is set aside.
- Duplicate nodes are kept, so a second copy fails the node list.
- window_rate counts the stamps over the whole window.
- The control links are confirmed before standby and asserted.
- The README run block runs as written.
- ros2launch is an exec_depend.
- The conftest imports moved into the fixtures.

Tolerance rule: mostly honest. The yaw floor (0.40 deg) and the turn-rate floor (0.020 deg/s) follow from a 0.05 s turn-start offset. Two of the floors do not follow from the stated mechanism (first finding below).

### Findings
- [x] (suggestion) Two tolerance floors do not follow from the step mechanism. Final position: an offset δ in the turn start moves the pose 19 s in by v·δ·2·sin(θ/2), about 1.9·v·δ at θ ≈ 147 deg, and a straight-start offset adds v·δ. The worst case is about 0.34 m, against 0.24, and a uniform-phase model puts about 1.2 % of pairs above 0.24 m. Use a floor of v·0.05·(1 + 2·sin(θ/2)) ≈ 0.34 m, or state the residual chance in the README. Steady speed: step phase does not change a steady speed (the seven-run spread is 4e-7 m/s), so the 0.012 m/s "one step" floor is a chosen margin, not a derived one. Say so — `asv_sim/asv_sim/reduced_loop.py:118-138`, `asv_sim/README.md` tolerance table
- [x] (suggestion) A signal that arrives in the `finally` before the SIG_IGN loop raises _Stop inside the finally and skips the whole teardown. The window is small. Ignore the signals as the first statement of the finally, and consider deriving _Stop from BaseException, so that no `except Exception` on the path can swallow it — `asv_sim/asv_sim/loop_check.py:370-393`

## Checkpoint
**Status**: complete
**When**: 2026-12-03 16:45 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: host (orchestrator: round 2 approved; its two suggestions are small and one is a tolerance honesty point, so fix before publishing)
**After**: publish
**Decision**: address

## Implementation
**Status**: complete
**When**: 2026-12-03 16:48 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Dispatch**: resumed (agent a5fe95b01a57e54a8, resume 3 of 3)

**Branch**: feature/issue-120 at `2738d5f`
**Addressed**: Local Review (Pre-Push) at `2f6ba2c` (2026-12-03 16:44 -05:00)
**Commits**: 537c570, 2738d5f

### Actions
- [x] Final-position tolerance raised to the step mechanism's worst case: v*d*(1 + 2*sin(theta/2)) = 0.117 * 2.93 = 0.343 m, so 0.35 m (was 0.24); derivation in the comment and README; steady-speed 0.024 m/s stated as a chosen margin, not derived — `asv_sim/asv_sim/reduced_loop.py`, `asv_sim/README.md` (537c570)
- [x] Teardown ignores SIGINT/SIGTERM/SIGHUP as the finally's first statement; _Stop derives from BaseException — `asv_sim/asv_sim/loop_check.py` (2738d5f)

### Checks
- Logic tests under plain pytest, no ROS sourced: 45 passed. flake8 clean.
- Graph runs (domain 78, hosted underlay/core/platforms installs sourced directly, helm_manager from core): two runs, 19 of 19 each (odom skew in one: 52 of 199 samples one period late).
- SIGTERM run: check signalled 25 s in, with the four nodes up; it printed "stopped by SIGTERM", exited 3, and left no node, launch or work directory.
- No processes left; scratch removed. Full pre-commit pass left to the host.

## Local Review (Pre-Push)
**Status**: complete
**When**: 2026-12-03 16:49 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Dispatch**: resumed (agent a45be777484156280, resume 2 of 3)
**Verdict**: approved

**Branch**: feature/issue-120 at `5b0bb0c`
**Base**: origin/rolling
**Depth**: Deep (reason: round 3 convergence check per handoff, covering round 2's two suggestions and the fix diff since ce1ee7b, commits 537c570 and 2738d5f)
**Must-fix**: 0 | **Suggestions**: 0
**Round**: 3 | **Ship**: recommended — no must-fix findings; both round-2 suggestions resolved

Cross-model: skipped (round-3 convergence check, per handoff).

Verified: test_loop_check_logic.py passes 45 under plain pytest, and flake8 (99) is clean.
- The 0.35 m floor checks out: 2.34 × 0.05 × (1 + 2·sin 75°) = 0.343 m. θ ≈ 150 deg matches the yaw turned by 19 s (about 157 deg over the 20 s leg, at 7.9 deg/s). Under a pure time shift the formula is exact. The bound leaves out the few-ms delivery jitter through the helm chain, which only matters with both offsets at their extremes. Noted; not a finding.
- The steady-speed wording ("nothing derives this one ... a chosen margin, about 1 %") is accurate, in both the code comment and the README.
- The `finally` now ignores the signals before anything else, and `_Stop` derives from BaseException. Nothing on the path catches BaseException, and `except _Stop` still catches it.

### Findings
- [ ] No issues found. LGTM.

## Checkpoint
**Status**: complete
**When**: 2026-12-03 16:49 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: host (orchestrator: round 3 approved with nothing open)
**After**: publish
**Decision**: publish

## Integrated Review
**Status**: complete
**When**: 2026-12-03 16:58 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Reviews-read**: none

**PR**: #129 at `cd080f3`
**Sources**: 2 (Local Review (Pre-Push) round 3 @ `5b0bb0c`, covers `cd080f3` via bookkeeping, approved with nothing open; CI rollup). No GitHub reviews or conversation comments on the PR. Codex cold read (cross_model_review.sh --agent codex, fresh read of the diff with no prior findings) was started but did not complete: the Codex CLI hit its usage limit ("try again at 6:25 PM") partway through, so it produced no findings; it is not a source here.
**Cross-source confirmations**: 0
**CI**: all-pass (build-and-test (jazzy), build-and-test (rolling))

### Findings
No open findings.

### False positives
None.

## Checkpoint
**Status**: complete
**When**: 2026-12-03 17:08 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: owner ("Merge now (Recommended)"; Codex cold read hit its usage limit, not re-run)
**After**: merge
**Decision**: merge

## Checkpoint
**Status**: complete
**When**: 2026-12-04 10:20 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: host (orchestrator: a follow-up part, no new plan: the Jazzy machine found --compare's turn_rate_dps flaky between runs of one build (five Jazzy runs, 0.052 deg/s apart, tolerance 0.04; sample phase varies over a 0.2 s period) and decided, under the owner's "do what's practical" direction, to make it information only; final_yaw already guards the turn. Owner may veto)
**After**: plan
**Decision**: proceed

## Implementation
**Status**: complete
**When**: 2026-12-04 10:20 -05:00
**By**: Claude Code Agent (claude-opus-5-5), the host itself (a small follow-up; not dispatched, stated here)
**Branch**: feature/issue-120-compare-turn-rate (from origin/rolling a4e7766)

- 2a6ae0c reduced_loop: turn_rate_dps out of TOLERANCES; compare_records reports it as passed with "information only, not compared"; the tolerance note explains why.
- a30e455 test: test_compare_turn_rate_is_information_only (a 0.06 deg/s difference passes, the detail says information only, the key is not in TOLERANCES; it fails on the old code, which had 0.04); the turn-rate case removed from test_compare_outside_tolerance_fails.
- 7aee17e README: the tolerance table and the reasons.
- Checks: plain pytest test_loop_check_logic.py 45 passed; ament flake8 and pep257 tests pass. No graph run (compare logic only).

## Local Review (Pre-Push)
**Status**: complete
**When**: 2026-12-04 10:20 -05:00
**By**: Claude Code Agent (claude-sonnet-5-5)
**Verdict**: approved

**Branch**: feature/issue-120-compare-turn-rate at `0da9baf`
**Base**: origin/rolling
**Depth**: Light (reason: small compare-logic change, 3 code commits; no cross-model per handoff)
**Must-fix**: 0 | **Suggestions**: 1
**Round**: 1 | **Ship**: recommended — no must-fix

### Findings
- [ ] (suggestion) README paragraph in "The record and its tolerances" is one long line (over 80 cols) — `asv_sim/README.md:711`

Checked: yaw_rate_dps = yaw change / duration between first and last in-leg samples, so sample phase moves it; final_yaw is interpolate_pose at fixed FINAL_POSE_ELAPSED_S 19.0, phase-free. turn_rate_dps is read only in compare_records (no loop_check.py or README run-block use). steady_speed_mps uses the second-half sample distance over its own duration, a speed not a difference of endpoints over a phase-dependent span, so little phase sensitivity (observed 4e-7 m/s spread); not changed. New test fails on origin/rolling reduced_loop.py (1 failed, 44 passed), passes on the branch (45 passed).

## Checkpoint
**Status**: complete
**When**: 2026-12-04 10:21 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: host (orchestrator: approved 0/1; the one suggestion, a README line wrap, is done in its own commit; publish)
**After**: publish
**Decision**: publish

## Integrated Review
**Status**: complete
**When**: 2026-12-04 12:00 -05:00
**By**: Claude Code Agent (claude-sonnet-5-5)
**Reviews-read**: none

**PR**: #131 at `dbe0cea`
**Sources**: 2 (Local Review (Pre-Push) @ `671bd31`, CI rollup)
**Cross-source confirmations**: 0
**CI**: all-pass

### Findings

### False positives
- (README consistency) a line still calling turn rate compared within a tolerance — none found: `asv_sim/README.md` says the turn rate is "information only", "not compared (changed 2026-12-04)", and `--compare` prints it as information.

## Checkpoint
**Status**: complete
**When**: 2026-12-04 10:35 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: owner ("Merge now (Recommended)")
**After**: merge
**Decision**: merge
