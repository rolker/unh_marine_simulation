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
