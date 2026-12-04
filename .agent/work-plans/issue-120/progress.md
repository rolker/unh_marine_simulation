---
issue: 120
---

# Issue #120 — Reduced simulator launch and a control-loop check (jazzy delivery)

## Issue Review
**Status**: complete
**When**: 2026-12-04 09:51 -05:00
**By**: Claude Code Agent (Claude Sonnet 5.5)

**Issue**: #120
**Comment**: (not posted; backport review for the jazzy delivery of PR #129, merge a4e7766)
**Scope verdict**: ready (backport only, no new design)

### Actions
- [ ] Cherry-pick onto origin/jazzy (610f186), in this order, leaving out every `.agent/` path (the code commits after 355fb03 also touch `.agent/work-plans/issue-120/progress.md`, which does not exist on jazzy and conflicts as a modify/delete; take the code hunks only): 37c38f5 (CI), 2e03030, 1da4c41, 5ecc1a9, 60f4a12, 72b45c2, 7dedaec, 355fb03, 2bfd12a, 578b09b, 9992d13, 6f832bb, 1741bb0, c2a9dc1, a4652be, fb05040, f5b8805, 537c570, 2738d5f. The other 21 commits of PR #129 are `.agent/` records only: leave out.
- [ ] Scratch check: all 19 apply with no code conflict (9 files, +1958/-7: ci.yml, asv_sim README, loop_check.py, reduced_loop.py, reduced_sim_launch.py, package.xml, setup.py, test/conftest.py, test/test_loop_check_logic.py); the three modules byte-compile and the 45 logic tests pass on the result.
- [ ] No Rolling-only API found in the new files (rclpy, launch_ros, tf2_msgs, lifecycle_msgs, nav_msgs, marine_interfaces only). The ci.yml `--skip-keys "helm_manager mru_transform"` change is needed on jazzy as well (same file is carried on both branches).
- [ ] mru_transform#55 (odom stamp matching): not a dependency. The check measures motion from stamped `/tf` and only reports `/odom` pose skew (`odom_skew`, INFO line, not asserted); `/odom` is only asserted for rate. Expect a different `odom_skew` on jazzy until #55 lands, which is itself the comparison result worth keeping. Tolerances were set on Rolling with the stamp-matching present, so a Jazzy-vs-Rolling `--compare` should be read with that in mind. mru_transform#55 could not be resolved by `gh pr view 55` on rolker/mru_transform from here (verify the number); jazzy lacks odom_matching.hpp and its tests, rolling has them.
- [ ] Run on Jazzy needs these packages on deadpool's jazzy layers: asv_sim, asv_helm, mbes_sim, marine_interfaces (all this repo's / unh_marine_autonomy jazzy), helm_manager (unh_marine_autonomy, origin/jazzy has it), mru_transform (origin/jazzy, current tip 2923782), plus ros2launch. The five nodes are asv_sim, mru_transform, asv_helm, helm_manager and the check. README's Rolling CORE_SRC path (`$HOME/project11/rolling/core/src`) must be pointed at the jazzy layer; its "Comparing with Jazzy" section is the procedure (`ros2 run asv_sim asv_sim_loop_check --out jazzy.json`, then `--compare`).
- [ ] Rolling branch is 78 commits ahead and jazzy 8 ahead of the merge base; apart from the paths above, only mbes_sim/package.xml (+4) differs, so no hidden rolling-only dependency in asv_sim.

## Checkpoint
**Status**: complete
**When**: 2026-12-04 09:51 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: host (the actions are the backport's own steps and checks; none changes scope)
**After**: issue-actions
**Decision**: proceed

Host decision (owner may veto): the first Jazzy loop-check run uses jazzy's mru_transform as it is now (without the #55 stamp matching, an issue whose backport is in review, not a PR); its odom_skew is recorded as the pre-#55 baseline, and the run is repeated once #55's backport merges. The Rolling result for --compare is requested from the pickerel session, which owns the rolling run.

## Plan Authored
**Status**: complete
**When**: 2026-12-04 09:52 -05:00
**By**: Claude Code Agent (claude-sonnet-5-5)
**Issue**: #120 (jazzy delivery of PR #129; plan only, nothing cherry-picked, built or run yet)

### Steps
1. **Cherry-picks** (base origin/jazzy 610f186, this branch). One at a time, `git cherry-pick -x`, in the review's order: 37c38f5, 2e03030, 1da4c41, 5ecc1a9, 60f4a12, 72b45c2, 7dedaec, 355fb03, 2bfd12a, 578b09b, 9992d13, 6f832bb, 1741bb0, c2a9dc1, a4652be, fb05040, f5b8805, 537c570, 2738d5f (19). On the expected modify/delete of `.agent/work-plans/issue-120/progress.md`: `git checkout HEAD -- .agent/work-plans/issue-120/progress.md` (keep this branch's file), `git add` it, then `git cherry-pick --continue`. Afterwards check `git diff --stat 610f186.. -- . ':!.agent'` is the review's 9 files, +1958/-7, and `git log --oneline 610f186..` shows 19 `(cherry picked from ...)` trailers. Skip the other 21 commits (`.agent/` records).
2. **README** (separate commit after the picks; in `asv_sim/README.md`). The README is shared by both branches, so reword rather than add a Jazzy note: in "Running it", replace "(the value below is the Rolling machine's)" and the hard-coded `$HOME/project11/rolling/core/src` with a wording right on both, e.g. "set it to your layer's `src` (for example `$HOME/project11/core/src` on a Jazzy machine, `$HOME/project11/rolling/core/src` on the Rolling one)". The "Comparing with Jazzy" section says "Nothing here runs on Jazzy yet ... must first reach the jazzy branch"; once the picks land that is false on jazzy, so reword it to "Runs on both Rolling and Jazzy; compare a Jazzy record with a Rolling one", keeping the procedure and the odom_skew caveat (pre-/post-#55). **Flag for forward-port to rolling**: the same README commit has to land on rolling so the two do not diverge (note it in the PR body and on the rolling side).
3. **Build (Jazzy)**, from `package_worktree` using its env.sh/build.sh: `MAKEFLAGS=-j4 ./build.sh --parallel-workers 2 --packages-up-to asv_sim asv_helm mbes_sim`; then `./test.sh --parallel-workers 2 --packages-select asv_sim`. Record package counts built and tests passed/failed/skipped (expect the 45 logic tests from loop_check, plus asv_sim's existing ones; report the actual total).
4. **One headless run** on deadpool's jazzy layers, with a `ROS_DOMAIN_ID` no other graph uses and no GUI: check `ros2 pkg prefix helm_manager mru_transform` first (build helm_manager into an overlay per the README if missing; mru_transform as it is on jazzy now, tip 2923782, no #55 stamp matching). Launch the reduced launch in the background under `timeout`, then `timeout 300 ros2 run asv_sim asv_sim_loop_check --out /home/roland/agent_workspace/.agent/scratchpad/sim120_jazzy/jazzy_pre55.json`; stop the launch and confirm no leftover processes (bracketed pattern, not a bare `pgrep -f`). Record pass/fail per assertion and `odom_skew` as the **pre-#55 baseline**. If the run fails, report the failing assertion and stop; do not tune tolerances or work around the check.
5. **Later**: (a) rerun the same command, with `--out ...jazzy_post55.json`, after the mru_transform#55 backport merges and the jazzy layer is rebuilt; odom_skew should move, and the pair is the before/after. The review could not resolve #55 with `gh pr view`: verify the number before relying on it. (b) `ros2 run asv_sim asv_sim_loop_check --compare <pickerel rolling.json> <jazzy json>` needs the Rolling record from the pickerel session copied to the same scratchpad dir, built from the same asv_sim commit; read the odom_skew difference in light of #55 (tolerances were set with stamp matching present), so compare against the post-#55 jazzy record for the verdict.

### Out of scope
New design, tolerance changes, mru_transform changes, pushing (host owns).

## Plan Review
**Status**: complete
**When**: 2026-12-04 09:53 -05:00
**By**: Claude Code Agent (claude-sonnet-5-5)
**Plan**: Plan Authored (b7a8e4b)
**Verdict**: approve with changes (one step 4 correction, three small additions)

### Findings
- **Step 4 launches the sim twice (change).** The check starts `ros2 launch asv_sim reduced_sim_launch.py` itself, in its own process group, and stops it at the end (README "Running it"). Do not start a separate background launch: run only `ROS_DOMAIN_ID=<n> timeout 300 ros2 run asv_sim asv_sim_loop_check --out ...` (README example uses 78; pick one unused by `ros2 node list` under that id first). A second launch would put duplicate nodes on the graph and fail the "all four nodes" gate.
- **Cleanup (change).** The check's own teardown is the cleanup. After it exits, confirm by PID not by `pgrep -f`: record the check's PID, `wait` on it, then verify with `ps -o pid= --ppid`/the process-group id, or `ros2 node list` under the domain being empty. If `timeout` fires, SIGTERM goes to the check only, so kill the launch's process group explicitly (`kill -- -<pgid>`) and use a bracketed pattern (`pgrep -f '[a]sv_sim_loop_check'`) only as a final sanity check, not as a wait loop. Also `ros2 daemon stop` is not needed; the domain id isolates the daemon.
- **Bounded and headless: ok.** `timeout 300` plus the check's own `--ready-timeout` (default 60 s) bound it; the reduced launch has no GUI, rviz or MBES. Say in the entry that the run is headless by construction.
- **Environment (ok, one addition).** The worktree's `env.sh` sources /opt/ros/jazzy, the main-tree layers (underlay, core, platforms, site, sensors, simulation) and then the worktree's `simulation_ws/install` last, so the worktree's asv_sim wins once built. The dependencies resolve today: helm_manager in core/install, mru_transform in platforms/install, asv_helm in simulation/install, marine_interfaces in core, ros2launch in jazzy. Addition: after the build, assert `ros2 pkg prefix asv_sim` is under the worktree's `simulation_ws/install` (and asv_helm too, since step 3 rebuilds it) before running; the main tree's simulation/install also has asv_sim and would silently be used if the worktree overlay were missing. No helm_manager overlay build appears needed. Also record `git -C` tip of the mru_transform actually installed (plan assumes 2923782).
- **mru_transform#55 (resolved).** It is an issue: `gh issue view 55 -R rolker/mru_transform` returns "/odom pose can lag its stamp by one navigation period", OPEN. Reword step 5(a) from "after the #55 backport merges" with that number verified; no PR yet. Step 5 "verify the number" is closed.
- **Cherry-picks (ok).** All 19 commits exist locally and the order matches the issue review. The `checkout HEAD --` handling of the `.agent/` progress.md conflict is right. Keep `-x`; if a later pick touches only `.agent/`, abort that pick rather than empty-commit.
- **README commit (ok).** Rewording instead of adding a Jazzy note is right; the forward-port flag is needed. The rolling README also says "two runs and their comparison" with 78; keep.
- **Build/test (ok).** Job counts are named (`-j4`, `--parallel-workers 2`). Rebuilding asv_helm and mbes_sim in the overlay is fine. Report actual totals.
- **Failure policy (ok).** Stop and report on a failed assertion; no tolerance tuning.

### Actions
- [ ] Step 4: drop the separate background `ros2 launch`; run the check alone under `timeout` and a private ROS_DOMAIN_ID.
- [ ] Step 4: wait on the check by PID; on timeout kill the launch's process group; no `pgrep -f` wait loops.
- [ ] Step 4: before running, verify `ros2 pkg prefix asv_sim asv_helm` resolve into the worktree overlay, and note the installed mru_transform commit.
- [ ] Step 5(a): cite mru_transform#55 as an open issue with its backport on feature/issue-55.

## Checkpoint
**Status**: complete
**When**: 2026-12-04 09:54 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: host (plan review: approve with changes; the changes are corrections to the run step, not scope)
**After**: plan
**Decision**: proceed

Implement with the Plan Review's corrections: the loop check alone (it starts and stops the reduced launch itself), under an unused ROS_DOMAIN_ID and timeout 300; PID wait, explicit process-group kill on timeout, bracketed pgrep only as a last check; pre-run check that asv_sim/asv_helm resolve into the worktree overlay, and record the installed mru_transform commit. The mru_transform#55 backport is now rolker/mru_transform PR 58 (open, not merged), so this run is the pre-#55 baseline.

## Implementation
**Status**: complete
**When**: 2026-12-04 10:00 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Plan**: Plan Authored (b7a8e4b) with the Plan Review (936e128) and Checkpoint (b7ce744) corrections

### Steps
1. **Cherry-picks**: all 19 applied with `-x` in the review's order onto 610f186 (4cd5389..05c22fd). 7 clean; the 12 from 355fb03 on hit the expected `.agent/work-plans/issue-120/progress.md` conflict, resolved by keeping this branch's file (unchanged since b7ce744). No code conflict, no empty pick. `git diff --stat 610f186.. -- . ':!.agent'` = the review's 9 files, +1958/-7; 19 `(cherry picked from ...)` trailers; `asv_sim` and `.github` are byte-identical to the rolling merge a4e7766. flake8 (`.flake8` config) clean on the five Python files; pre-commit is not installed here, so it was run as flake8 directly.
2. **README** (bdb1ba9, documentation only): "Running it" now says to set `CORE_SRC` to the layer's `src` (Jazzy `$HOME/project11/core/src`, Rolling `$HOME/project11/rolling/core/src`), block defaults to the Jazzy path; "Comparing with Jazzy" now says it runs on both, asks for records from the same asv_sim commit, and notes `odom_skew` is reported, not compared (`--compare` reads only odom's rate), and depends on each layer's mru_transform (mru_transform#55). **Forward-port bdb1ba9 to rolling** so the README stays one text.
3. **Build/test (Jazzy)**: `MAKEFLAGS=-j4 ./build.sh --parallel-workers 2 --packages-up-to asv_sim asv_helm mbes_sim` = 4 packages finished (asv_sim_msgs, mbes_sim, asv_helm, asv_sim), 0 failed. `./test.sh --parallel-workers 2 --packages-select asv_sim` = 593 tests, 591 passed, 0 failures, 0 errors, 2 skipped (test_contact_pin::test_print_pins, test_copyright); the 45 `test_loop_check_logic` tests all pass. Logs: `/home/roland/agent_workspace/.agent/scratchpad/sim120_jazzy/{build,test}.log`.
4. **Loop check (Jazzy, pre-#55 baseline)**: pre-run, `ros2 pkg prefix` put asv_sim and asv_helm in the worktree's `simulation_ws/install`; helm_manager in core/install (src jazzy bc153a44), mru_transform in platforms/install (src jazzy 2923782, no `odom_matching.hpp`: no #55 stamp matching), ros2launch in /opt/ros/jazzy. `ROS_DOMAIN_ID=87` (empty by `ros2 node list --no-daemon`), `timeout -k 30 300 ros2 run asv_sim asv_sim_loop_check --out .../jazzy_pre55.json`, the check alone (it starts and stops the reduced launch), headless by construction (no GUI, rviz or MBES). Exit 0 in 51 s, **19 of 19 hold**: nodes, lifecycle, /tf publisher/listener, the 5 edges, 4 rates at 5.00 Hz, standby (0.000 m, have_commands 0/100, helm matched, control links), manual active, straight 44.37 m / 0.03 deg, turn -156.02 deg, final pose x 62.142 m, y 0.518 m, yaw -119.324 deg (within the README's Rolling runs' spread). **odom_skew (pre-#55 baseline)**: 200 samples, 197 aligned, 3 one_period_late, 0 early/other/unbracketed; position error median 0.000 m, max 0.467 m; yaw error max 0.00 deg. Record and log: `/home/roland/agent_workspace/.agent/scratchpad/sim120_jazzy/jazzy_pre55.{json,log}`.
5. **Cleanup**: waited on the check's PID; no process left with `ROS_DOMAIN_ID=87` in its environment and none matching the bracketed node/launch patterns under this user; no daemon started (`--no-daemon`). No session scratch files were created.

### Later (unchanged from the plan)
- Rerun as `jazzy_post55.json` after mru_transform PR 58 (the jazzy backport of open issue #55) merges and the platforms layer is rebuilt.
- `--compare` against the pickerel Rolling record from the same asv_sim commit, once it is copied to the same scratchpad dir.

## Local Review (Pre-Push)
**Status**: complete
**When**: 2026-12-04 10:06 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Verdict**: approved

**Branch**: feature/issue-120 at `862050c`
**Base**: origin/jazzy
**Depth**: Deep (reason: +2061/-7 over 10 files incl. .github/workflows/ci.yml; review weighted per handoff on the README commit, the jazzy CI change and jazzy effects; cross-model narrowed per handoff to Codex once on the README + CI diff, Gemini skipped)
**Must-fix**: 0 | **Suggestions**: 4
**Round**: 1 | **Ship**: recommended — no must-fix findings; remaining suggestions can be applied or tracked

Verified: asv_sim/ and .github/ byte-identical to rolling a4e7766 apart from asv_sim/README.md (`git diff --stat a4e7766 HEAD -- asv_sim .github`); python3 -m flake8 (.flake8) clean on the 6 changed Python files; xmllint clean; yamllint only flags two pre-existing long lines (c454918). rosdep on jazzy: helm_manager, mru_transform, marine_interfaces have no rule; ros2launch, ament_index_python, nav_msgs, tf2_msgs, lifecycle_msgs resolve. PR 129's CI already ran the jazzy job (ros:jazzy-ros-core, jazzy sparse clone) on these exact asv_sim/.github bytes with the skip-keys: pass. CI change is right for jazzy; no further key to skip (Codex agrees). Claude adversarial (jazzy APIs, jazzy helm_manager/mru_transform params and topics): nothing jazzy-specific; its claim that odom_skew is asserted per record is a false positive (check_record never reads it; only loop_check.py:405-411 prints it).

Turn-rate margin, symptom and evidence only (no tolerance change, no fix prescribed): Jazzy vs Rolling turn_rate_dps 0.0385 (post55) / 0.0409 (pre55) against 0.04. Both Jazzy records show the same ~0.1 s shift against the Rolling record in two legs: straight distance 0.227 m shorter (= 0.097 s at 2.341 m/s) and turn yaw change 0.76-0.81 deg smaller (~0.1 s at 7.9 deg/s). The pose interpolated at the fixed 19 s elapsed agrees (0.049 m, 0.17 deg) and steady speed agrees to 1e-7 m/s, so the dynamics relative to each leg's helm stamp match. leg_metrics takes yaw_rate as (last - first sample yaw) / span over the 5 Hz /tf samples inside [start_stamp, end_stamp]; the first sample's offset from the helm stamp ranges over one nav period (0.2 s), worth up to ~0.08 deg/s of turn rate, while the 0.04 tolerance was derived from one 20 Hz step (0.05 s). Points to the measurement window's nav phase, not to the backported code or the distro. Open question for Roland; applies to rolling equally. Records hold no raw samples, so the phase cannot be read back directly.

### Findings
- [ ] (suggestion) turn_rate_dps depends on the 5 Hz sample phase within the leg window (up to ~0.08 deg/s vs tolerance 0.04); Jazzy/Rolling margin explained by a ~0.1 s phase shift seen in both legs; open question, rolling design — `asv_sim/asv_sim/reduced_loop.py:266`
- [ ] (suggestion) "Both records should come from the same asv_sim commit" cannot hold across branches (backport picks have new SHAs); say the same asv_sim code — `asv_sim/README.md:768`
- [ ] (suggestion) "read a difference in it as a difference between the two mru_transforms" overreaches: pre-#55 skew varied 0-91 % per run on one build (the README's own figure) — `asv_sim/README.md:771`
- [ ] (suggestion) "the code ported to Rolling" is now true of Jazzy too (pre-existing line, fits the README commit's both-distros aim) — `asv_sim/README.md:586`

## Checkpoint
**Status**: complete
**When**: 2026-12-04 10:07 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: host (round 1 approved; three README wording suggestions are cheap and belong in the same README commit that gets forward-ported)
**After**: publish
**Decision**: address

Fix S2 (same asv_sim code, not commit), S3 (odom_skew difference not only the mru_transform build: skew varied per run before the fix), S4 (README:586 "ported to Rolling" now true of Jazzy too) in the README. S1 (turn-rate measurement window vs tolerance) goes to the owner as an open question for the rolling design; the host adds more Jazzy runs as evidence.

## Implementation
**Status**: complete
**When**: 2026-12-04 10:09 -05:00
**By**: Claude Code Agent (claude-sonnet-5-5)

**Branch**: feature/issue-120 at `5cfd38b`

Addressed review findings S2, S3, S4 in `asv_sim/README.md` (one commit, to be forward-ported to rolling); checked against `loop_check.py` (skew is only printed, not asserted or compared; `ros_distro` only recorded) and the README's own skew figure (0 to 91 % per run).
- [x] S2: "same `asv_sim` code" (backport commits have new ids)
- [x] S3: odom_skew difference no longer attributed to the two mru_transforms; before #55 it varied per run on one build
- [x] S4: "the code ported to Rolling" now "the control and transform code" (true on both branches)
- [ ] S1 (turn-rate measurement window): deferred, owner open question for the rolling design; host gathering more Jazzy runs

## Local Review (Pre-Push)
**Status**: complete
**When**: 2026-12-04 10:07 -05:00
**By**: Claude Code Agent (claude-sonnet-5-5)
**Verdict**: approved

**Branch**: feature/issue-120 at `6543096`
**Base**: origin/jazzy
**Depth**: Light (reason: narrow check of README commit 5cfd38b only; round 1 approved the rest)
**Must-fix**: 0 | **Suggestions**: 1
**Round**: 2 | **Ship**: recommended

Checked S2, S3, S4 against `loop_check.py`, `reduced_loop.py` and the README's own figure. `odom_skew` is computed in `reduced_loop.py` and recorded and printed by `loop_check.py` only; the compare path does not touch it, and `ros_distro` is only recorded and printed, so the README statements hold. "0 to 91 %, see above" matches README:703. "control and transform code" is accurate on both branches.

### Findings
- [ ] (suggestion) The S2 sentence at `asv_sim/README.md:768` is one ~150-character line, where the surrounding prose wraps at about 78; rewrap it (the parenthesis can move to the next line).

## Checkpoint
**Status**: complete
**When**: 2026-12-04 10:09 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: host (round 2 approved, 0 must-fix; branch up to date with origin/jazzy)
**After**: publish
**Decision**: publish

Round 2's suggestion (rewrap README:768 prose line) goes to triage. Host loop-check evidence (noise zero, this branch's asv_sim): five post-fix Jazzy runs, all 19/19; turn rate -7.880 to -7.933 deg/s; Rolling record -7.921 sits inside that spread; two Jazzy runs of one build (run3 vs run5) fail --compare on turn_rate_dps at 0.0524 > 0.04. S1 stays the owner's open question (rolling design, both branches).

## Integrated Review
**Status**: complete
**When**: 2026-12-04 10:16 -05:00
**By**: Claude Code Agent (claude-sonnet-5-5)
**Reviews-read**: none

**PR**: #130 at `6f5420d`
**Sources**: 2 (Local Review (Pre-Push) @ `6543096` covering head via bookkeeping, round 1 @ `dcb2da2` superseded by round 2; CI rollup)
**Cross-source confirmations**: 0
**CI**: all-pass

### Findings
- [ ] (suggestion, Local Review (Pre-Push) @ `6543096`) Rewrap the ~150-character prose line at `asv_sim/README.md:768` to about 78 columns, moving the parenthesis to the next line — `asv_sim/README.md`

### Deferred to owner (not a fix item)
- S1: the turn-rate measurement window in `leg_metrics` (`reduced_loop.py`) varies over one 0.2 s navigation period, against a 0.04 deg/s compare tolerance sized for one 0.05 s step. Two Jazzy runs of one build differ by 0.0524 deg/s. This is the owner's open question on the rolling design, and is not changed here.

### Notes
- No GitHub reviews or comments exist on the PR; CI: build-and-test (jazzy) passed, build-and-test (rolling) skipped by design.
- PR body numbers checked against the `sim120_jazzy` records: turn-rate and straight-leg values match all six records (-7.880/-7.882/-7.880/-7.903/-7.933/-7.921 deg/s; 44.374/44.374/44.374/44.488/44.786/44.600 m), run 3 vs run 5 differ by 0.0524 deg/s, and the post-fix compare against Rolling reports 14 of 14 hold.

### False positives
- none

## Checkpoint
**Status**: complete
**When**: 2026-12-04 10:16 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: host (one cosmetic docs item)
**After**: findings
**Decision**: address

Rewrap the prose line at asv_sim/README.md:768. S1 (turn-rate item) stays with the owner, who is discussing whether the comparison needs it at all; nothing in this PR depends on the answer.

## Implementation
**Status**: complete
**When**: 2026-12-04 10:16 -05:00
**By**: Claude Code Agent (claude-haiku-5-5)
**Branch**: feature/issue-120
**PR**: 130

- [x] Rewrapped the compare paragraph at asv_sim/README.md:768 (1be8a7a); word diff empty.

## Review (PR mode)
**Status**: complete
**When**: 2026-12-04 10:17 -05:00
**By**: Claude Code Agent (claude-sonnet-5-5)
**Verdict**: approved

**PR**: #130 at `14ea013`
**Base**: origin/jazzy
**Depth**: Light (reason: one docs-only commit since triage, 1be8a7a; no cross-model reviewers)
**Must-fix**: 0 | **Suggestions**: 0

`git diff --word-diff` from d191d75 to 1be8a7a on `asv_sim/README.md` shows no word changes: 8 lines rewrapped, content identical. The rewrapped compare paragraph (README:768 onward) now wraps at about 78 columns and the parenthesis moved to the next line, closing the round 2 suggestion. No GitHub reviews or comments exist on the PR.

### Findings
- none

## Integrated Review
**Status**: complete
**When**: 2026-12-04 10:25 -05:00
**By**: Claude Code Agent (claude-sonnet-5-5)
**Reviews-read**: none

**PR**: #130 at `14ea013`
**Sources**: 3 (previous Integrated Review @ `d191d75`, fix `1be8a7a`, Review (PR mode) @ `14ea013`; PR has no GitHub reviews or comments)
**Cross-source confirmations**: 0
**CI**: all-pass (build-and-test (jazzy) passed in 7m57s; build-and-test (rolling) skipped by design)

### Findings
- none open. The one suggestion from d191d75 (rewrap the long prose line at `asv_sim/README.md:768`) is resolved by `1be8a7a`; the PR-mode review confirms the word diff is empty.

### Deferred to owner (not a fix item)
- S1: the turn-rate measurement window in `leg_metrics` (`reduced_loop.py`) varies over one 0.2 s navigation period, against a 0.04 deg/s compare tolerance sized for one 0.05 s step. Two Jazzy runs of one build differ by 0.0524 deg/s. This is the owner's open question on the rolling design, and is not changed here.

### False positives
- none

## Checkpoint
**Status**: complete
**When**: 2026-12-04 10:25 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: owner
**After**: merge
**Decision**: merge

Owner chose "Merge" for PR 130. Jazzy CI passed at 14ea013; later heads are records only. Turn-rate comparison item: removal handed to the pickerel session on rolling (host decision, owner may veto), to come back by backport.

## Checkpoint
**Status**: complete
**When**: 2026-12-04 10:36 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: host (a new part after PR 130's merge; the owner's standing go-ahead for Rolling-port backports, 2026-12-04)
**After**: plan
**Decision**: revise

Next part: backport rolling PR 131's turn-rate change (merged as 7fb6c00c): cherry-pick -x 2a6ae0c (code), a30e455 (test), 7aee17e (README), 84236c2 (README wrap); skip 7af530e, 1017bf6, dbe0cea (forward-ports of jazzy's own README commits). Host decision behind it (owner may veto): turn_rate_dps out of --compare, kept in the record.

## Plan Authored
**Status**: complete
**When**: 2026-12-04 10:37 -05:00
**By**: Claude Code Agent (claude-sonnet-5-5)
**Issue**: #120 (part: backport of rolling PR 131's turn-rate change; plan only, nothing picked, built or run)

### Steps
1. **Cherry-picks** onto this branch (base origin/jazzy ec280fb): `git cherry-pick -x 2a6ae0c a30e455 7aee17e 84236c2`. A scratch `git cherry-pick --no-commit` of all four applied cleanly (README auto-merged, no conflicts); touches `asv_sim/README.md`, `asv_sim/asv_sim/reduced_loop.py`, `asv_sim/test/test_loop_check_logic.py` (+44/-16). Tree reset clean afterwards. Skip 7af530e, 1017bf6, dbe0cea.
2. **Build and test**: `MAKEFLAGS=-j4 ./build.sh --parallel-workers 2 --packages-select asv_sim`, then `./test.sh --parallel-workers 2 --packages-select asv_sim`; report packages built and tests passed/failed/skipped.
3. **Show it holds**: `ros2 run asv_sim asv_sim_loop_check --compare` on /home/roland/agent_workspace/.agent/scratchpad/sim120_jazzy/jazzy_post55_run3.json vs jazzy_post55_run5.json (failed on turn rate before); expect pass, with turn rate reported as information only. No new simulator runs.

### Out of scope
Tolerance changes, new runs, pushing (host owns).

## Plan Review
**Status**: complete
**When**: 2026-12-04 10:37 -05:00
**By**: Claude Code Agent (claude-sonnet-5-5)
**Issue**: #120 (part: turn-rate backport; reviewed Plan Authored 628afd6)

**Verdict**: approve, no changes needed.

- The four commits (2a6ae0c code, a30e455 test, 7aee17e + 84236c2 README) are exactly the turn-rate change: reduced_loop.py, test_loop_check_logic.py, asv_sim/README.md only (+44/-16, matches the plan).
- The three skipped commits (7af530e, 1017bf6, dbe0cea) are forward-ports of jazzy's own README commits (jazzy hashes bdb1ba9, 5cfd38b, 1be8a7a), so they are on jazzy already. The residual README difference is the turn-rate edit the plan picks.
- Nothing else needed; build/test and the --compare of the two existing records cover the change. Out-of-scope list is right.

## Checkpoint
**Status**: complete
**When**: 2026-12-04 10:37 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: host (plan review: approve, no changes)
**After**: plan
**Decision**: proceed

## Implementation

**Status**: complete (turn-rate backport)
**When**: 2026-12-04 10:40 -05:00
**By**: Claude Code Agent (claude-sonnet-5-5)
**Branch**: feature/issue-120

- Cherry-picked with -x: 2a6ae0c, a30e455, 7aee17e, 84236c2 (now 1304657, 9541fa8, 9e4930a, 3529952).
- asv_sim build: OK. Tests: 593 total, 593-2-0 = 591 pass, 0 fail, 2 skipped.
- --compare run3 vs run5: 14 of 14 hold; turn_rate_dps: 0.0524 deg/s apart (information only, not compared).
- --compare jazzy_post55 vs rolling_a4e7766_d5a4eb4: 14 of 14 hold; turn_rate_dps: 0.0385 deg/s apart (information only, not compared).
- No simulator runs.

## Local Review (Pre-Push)
**Status**: complete
**When**: 2026-12-04 10:40 -05:00
**By**: Claude Code Agent (claude-sonnet-5-5)
**Issue**: #120 (part: turn-rate backport; commits 1304657, 9541fa8, 9e4930a, 3529952 since ec280fb)

**Verdict**: approve, ready to push. No findings.

- Scope: the four verbatim cherry-picks of rolling PR 131 (reviewed on rolling); diff vs ec280fb touches only asv_sim/README.md, reduced_loop.py, test_loop_check_logic.py (+44/-16, as planned). Host confirmed the two code files byte-identical to origin/rolling.
- README on jazzy reads right: the record paragraph, tolerance table row (not compared, information only) and the turn-rate bullet are consistent; the bullet cites the five Jazzy runs (-7.880 to -7.933 deg/s, 0.052 apart) that motivated it.
- Implementation results taken as recorded (not re-run): asv_sim 593 tests, 0 fail, 2 skipped; run3 vs run5 --compare 14/14 with turn rate information only.
- Light review only; no cross-model reviewers, no build or launch.

## Checkpoint
**Status**: complete
**When**: 2026-12-04 10:41 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: host (pre-push review approved, no findings)
**After**: publish
**Decision**: publish

## Integrated Review
**Status**: complete
**When**: 2026-12-04 10:46 -05:00
**By**: Claude Code Agent (claude-sonnet-5-5)
**Issue**: #120 (part: turn-rate backport)
**Reviews-read**: none

**PR**: #132 at `8647bc5` (code head 3529952)
**Sources**: 3 (pre-push review 5a4a674: approved, no findings; publish checkpoint 8647bc5; implementation 860c77e; PR has no GitHub reviews or comments)
**Cross-source confirmations**: 0
**CI**: all-pass (build-and-test (jazzy) passed in 5m19s; build-and-test (rolling) skipped by design)

### PR body vs implementation
Claims match 860c77e: four cherry-picks (2a6ae0c, a30e455, 7aee17e, 84236c2), three skipped; 593 tests, 591 pass, 0 fail, 2 skipped; run3 vs run5 14/14 with turn rate 0.0524 deg/s information only; post-fix Jazzy vs Rolling record 14/14.

### Findings
- none open.

### False positives
- none

## Checkpoint
**Status**: complete
**When**: 2026-12-04 11:05 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: owner
**After**: merge
**Decision**: merge

Owner chose "Merge" for PR 132.
