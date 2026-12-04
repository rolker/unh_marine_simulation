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
