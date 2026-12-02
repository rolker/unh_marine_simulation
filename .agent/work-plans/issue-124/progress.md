---
issue: 124
---

# Issue #124 — Field import: unh_marine_simulation (2026-10-26), simulator fixes and capabilities, launch manager hardening, and the Ocean Discovery Day demo package

## Issue Review
**Status**: complete
**When**: 2026-12-02 11:00 -05:00
**By**: Claude Code Agent (claude-sonnet-5-5)

**Issue**: #124

### Scope Assessment

**Well-scoped?** Yes, with a caveat. The owner chose one merge pull request reviewed as a whole (settled), so size (156 commits, 127 files, about +29,400 lines) is not a finding. The review is easier if it is read per package (`asv_sim`, `mbes_sim`, `asv_helm`, `launch_manager_proto`, `marine_simulation`), and the three defect fixes and the `asv_sim.platform` import repair are the parts that must be right before merge.
**Right repo?** Yes. All of the code belongs to `unh_marine_simulation`; the field branch is this repository's own work.
**Serves**: none. The project has no goals or design document registered (`project_setting.sh doc` reports the project as not registered), and a project is not asked to keep either. In plain terms: it gets field-written simulator fixes and capabilities onto GitHub so the Jazzy and Rolling lines stop diverging.
**Design picture?** No change to a workspace design section; the project has no design document of its own. The merge adds the new `marine_simulation` demo package and new opt-in simulator parameters; their documentation is covered under Consequences.
**Dependencies**: Must land after unh_marine_navigation#117, cube_bathymetry#188, camp and unh_marine_autonomy#439, because the demo package configures their features (stated in the issue). Blocks the by-hand merge of `jazzy` into `rolling`.

### Principle Alignment

| Principle | Status | Notes |
|---|---|---|
| Verify before claiming | Action needed | The issue says "a merge with GitHub's `jazzy` is clean" and counts 156 commits / 127 files. Re-check on the actual merge (hashes kept, tip `404d105`, merge base) before the PR description repeats them. Nothing can be built on Jazzy here, so the PR must list what was read versus what only the Jazzy agent can run. |
| Test what breaks | Action needed | The three defect fixes (`04aa7bd` nav frame, `2787c8d` reversed prop, `34b217e` intertidal silence) should each have a test that fails without it. Confirm they exist; the two field tests still importing `asv_sim.platform` fail until repaired and must be fixed in a small follow-up commit. |
| A change includes its consequences | Watch | New opt-in parameters (update rate, truth pose, drag exponent, heel/trim, tidal current, sideslip, Nomoto yaw, contacts, grounding, throttle floor) need to be in the package READMEs and parameter docs; check that the field commits did this. |
| Only what's needed | Watch | `demo_costmap.py` (which the demo report itself recommends replacing) and `clean_shared_memory` (deletes other users' `fastrtps_*` files in `/dev/shm`) are the owner's decision at the pull request (settled); the review should present each with its risk so the decision is quick. About 24,000 lines of demo package is large for review; skim for generated or vendored files that need not be tracked. |
| Small steps; step back when they stop converging | Watch | Review fixes should be small follow-up commits; anything larger becomes an issue (as the owner decided), not growth in this PR. |
| Leave in a project only what it chose to carry | OK | The `.agent/work-plans/issue-124/` records are carried in the PR (settled). |

### ADR Applicability

| ADR | Triggered | Notes |
|---|---|---|
| 0013 | Yes | This entry and later ones use the canonical `progress.md` headings. |
| 0019 | Yes | Base is `jazzy`; the PR must target `jazzy`, not the default branch. |
| 0024 | Watch | Distro is Jazzy for this package worktree; Rolling edits (`PyQt5`, `.warn(`) are explicitly deferred to the rolling merge, not this PR. |
| Others | No | None of the other ADRs apply. |

### Consequences

- After merge, `jazzy` is merged into `rolling` by hand; the demo package's `PyQt5` use and one `.warn(` call need Rolling changes there (already in the issue).
- Unit tests that import `asv_sim.platform` must use `asv_sim.sim_platform` after GitHub's rename.
- Parameters the demo configures in navigation, cube_bathymetry, camp and `joy_to_helm` must exist on the pinned versions at the time of merge, or the demo launch fails.

### Recommendations

- Repair the two field tests that import `asv_sim.platform` (use `sim_platform`) as a small follow-up commit in the PR, with a grep for any other remaining `asv_sim.platform` use.
- Before merge, give the Jazzy agent an explicit checklist: full `colcon build` and `colcon test` of the five packages on Jazzy, the three defect-fix tests, the demo launch with the dependent packages at their post-import versions, and a check that `clean_shared_memory` is not run by default if it is kept.
- Present the `demo_costmap.py` and `clean_shared_memory` decisions to the owner at the pull request with the risk of each, and apply his choice in a follow-up commit.
- Confirm the merge ordering (unh_marine_navigation#117, cube_bathymetry#188, camp, unh_marine_autonomy#439 first) is recorded in the PR description so it is not merged early.
- Check that each of the three defect fixes has a regression test and that new opt-in parameters are documented; file an issue for any gap too large for a small commit.

### Actions
- [ ] The issue says "a merge with GitHub's `jazzy` is clean" and counts 156 commits / 127 files. Re-check on the actual merge (hashes kept, tip `404d105`, merge base) before the PR description repeats them. Nothing can be built on Jazzy here, so the PR must list what was read versus what only the Jazzy agent can run.
- [ ] The three defect fixes (`04aa7bd` nav frame, `2787c8d` reversed prop, `34b217e` intertidal silence) should each have a test that fails without it. Confirm they exist; the two field tests still importing `asv_sim.platform` fail until repaired and must be fixed in a small follow-up commit.
- [ ] Repair the two field tests that import `asv_sim.platform` (use `sim_platform`) as a small follow-up commit in the PR, with a grep for any other remaining `asv_sim.platform` use.
- [ ] Before merge, give the Jazzy agent an explicit checklist: full `colcon build` and `colcon test` of the five packages on Jazzy, the three defect-fix tests, the demo launch with the dependent packages at their post-import versions, and a check that `clean_shared_memory` is not run by default if it is kept.
- [ ] Present the `demo_costmap.py` and `clean_shared_memory` decisions to the owner at the pull request with the risk of each, and apply his choice in a follow-up commit.
- [ ] Confirm the merge ordering (unh_marine_navigation#117, cube_bathymetry#188, camp, unh_marine_autonomy#439 first) is recorded in the PR description so it is not merged early.
- [ ] Check that each of the three defect fixes has a regression test and that new opt-in parameters are documented; file an issue for any gap too large for a small commit.

## Checkpoint
**Status**: complete
**When**: 2026-12-02 10:54 -05:00
**By**: Claude Code Agent (claude-fable-5-2)
**Decided-by**: host (the review's actions are all work for the plan and the pull request; none changes the issue's scope)
**After**: issue-actions
**Decision**: proceed

The owner started this drive on 2026-12-02 with a standing go-ahead: "yes, keep on making progress towards having everthing imported, then rolling port done." The Issue Review's actions go into the plan-task handoff as they are. Two points the host adds for the plan:

- Since 2026-12-02 the pull request is prepared and reviewed on this machine (Rolling only) and then built, tested and merged by an agent on the owner's Jazzy machine. The plan names what that agent must build and run.
- The issue says this import goes last, after unh_marine_navigation#117, cube_bathymetry#188, camp and unh_marine_autonomy#439. cube_bathymetry#188 and unh_marine_autonomy#439 are on `jazzy`; camp is pull request rolker/camp#250, in testing; unh_marine_navigation#117 has parts 1 and 2 of 5 on `jazzy` and part 3 waits for the owner. Preparing this pull request does not wait for them; whether it merges before navigation's last part is the owner's at the merge question.

## Plan Authored
**Status**: complete
**When**: 2026-12-02 13:00 -05:00
**By**: Claude Code Agent (claude-sonnet-5-5)
**Plan**: `.agent/work-plans/issue-124/plan.md` at `31eff6cca850bb6a4ce34cfa0d91a10d3ed8de15`

One reviewed merge pull request to `jazzy`: `git merge --no-ff` of the field tip `404d105` by hash (156 commits, 127 files, +29,400 -1,120; merge clean on the real refs), then small follow-up commits (the `asv_sim.platform` test import repair first). The plan separates what was checked here on Rolling (Python tests; the three fixes' tests checked by reverting each fix: 34b217e and 2787c8d fail without the fix, 04aa7bd's own test covers only a helper and its real coverage is `test_sideslip`, which needs the import repair) from the list the Jazzy agent must build and run, and presents `demo_costmap.py` and `clean_shared_memory` to the owner with the risk and the follow-up commit for each choice.
