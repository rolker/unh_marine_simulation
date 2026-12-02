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

## Plan Review
**Status**: complete
**When**: 2026-12-02 11:04 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Verdict**: ready

**Issue**: #124 — Field import: unh_marine_simulation (2026-10-26), simulator fixes and capabilities, launch manager hardening, and the Ocean Discovery Day demo package
**Plan**: `.agent/work-plans/issue-124/plan.md` at `31eff6c`
**Branch**: `feature/issue-124`
**Serves**: None: the project has no registered goals or design document. In plain terms: get field-written simulator fixes and capabilities onto GitHub so the Jazzy and Rolling lines stop diverging.

Checked independently in a scratch bare clone (field tip fetched read-only, removed afterwards): tip `404d1056`, merge base `423ff56`, 156 commits, `git merge-tree` of `e699a42` and the tip gives tree `22869ce` with exit 0, and of the branch head `c087fa4` and the tip is clean too (the field branch carries no `issue-124` records). The only `asv_sim.platform` uses outside `.agent/` history are the two tests and the `demo_boat_keeper.py` docstring the plan names; `04aa7bd` touched only `platform.py`, the README and `test_body_velocity.py`, and `test_body_velocity.py` tests only `enu_to_body`. `test_sideslip.py` imports `asv_sim.platform` at module level, so without the repair the whole file fails to collect; the plan's account of `04aa7bd`'s coverage is right.

Rolling results from this review (not Jazzy): `test_tide_integration` run with `launch_test` against a scratch colcon build of `asv_sim_msgs` and `asv_sim` passes (4 tests OK) at both `e699a42` and the merged tree `22869ce`; the file is unchanged by the import and `asv_sim/test/conftest.py` excludes it from plain pytest, so the plan's failure came from how it was run. `ament_copyright` and `test_copyright.py` on `launch_manager_proto` pass at both `e699a42` and `22869ce` (every new file has a header), so the plan's `test_copyright` failure did not reproduce either.

### Evaluation

| Dimension | Verdict | Notes |
|---|---|---|
| Scope | Good | One merge plus small follow-ups, as settled. |
| Issue alignment | Good | Every Issue Review action is covered: counts re-derived, import repair with grep, Jazzy checklist, owner decisions presented with risks, merge ordering in the body, fixes' tests checked by reverting. |
| File targeting | Good | Merge, the two tests and the docstring are the right set; nothing else imports the old module. |
| Consequences | Good | Rename, parameter docs, the two optional drops, the later rolling merge. |
| Principle alignment | Needs work | Step 1 lacks recovery from a stopped or failed merge and does not protect the hashes at the final merge; two "unexplained" Rolling failures are artefacts of how they were run and should not reach the PR body as open questions. |
| ADR compliance | Good | 0013, 0019, 0024 handled. |
| ROS conventions | Good | No new interfaces; tests by `colcon test` and `launch_test`. |

### Findings

1. **[Principle alignment: hashes kept]** (medium) — Nothing in the plan or the PR body stops the hashes being lost after step 1: the repository allows squash and rebase merges, and a rebase of `feature/issue-124` (for example to catch up with `jazzy`) would rewrite all 156 commits. `merge_pr.sh` uses `--merge`, but the Jazzy agent is not told to use it. Add to the PR body and step 1: merge only with a merge commit (`merge_pr.sh` or `gh pr merge --merge`), never squash or rebase; bring the branch up to date only by merging `jazzy` into it; after the merge, confirm `404d105` is an ancestor of `jazzy`.
2. **[Principle alignment: half-merged state]** (medium) — Step 1 says "stop and ask" only for a wrong tip hash. Add: start from a clean tree (`git status --short` empty); record the pre-merge `HEAD`; if `git merge` stops, `git merge --abort`; if any post-merge check fails, `git reset --hard <pre-merge HEAD>` before stopping; and check `git rev-parse HEAD^2` equals `404d1056e46f79a30914d901db9fe3e2d443892a` (the count of 156 alone does not prove the second parent) and that `git diff --stat 22869ce HEAD` shows only `.agent/work-plans/issue-124/`.
3. **[Principle alignment: verify before claiming]** (low) — `test_tide_integration` passes on Rolling with `launch_test` before and after the merge (above), and `test_copyright` passes on both trees. Replace "cause not determined" and "not triaged" with these results, and in Jazzy checklist item 3 say `launch_test asv_sim/test/test_tide_integration.py` (it is excluded from `colcon test` by `conftest.py`).
4. **[Principle alignment: verify before claiming]** (low) — The plan's Rolling numbers come from a scratch tree. Step 5 should say that the PR body quotes only the re-run in the package worktree, and that any failure there is run again on `jazzy` before the merge (`e699a42`) in the same environment and reported as pre-existing, caused by the import, or environmental. This covers the 11 `marine_simulation` failures, which `build.sh`/`test.sh` install-based runs should settle; no separate step is needed for them beyond that baseline.

### Summary

The plan is sound and its facts check out: clean merge by hash, correct 156 count, correct reading of the three fixes' tests, honest Rolling/Jazzy split, owner decisions presented with risks. Findings 1 and 2 are small additions to step 1 and the PR body that make the hash-keeping and the merge safe; 3 and 4 tidy up the Rolling results. Ready once those are added during implementation.

### Recommended Actions

- [ ] Add the merge-commit-only rule, the no-rebase rule and the post-merge ancestor check to step 1 and the PR body.
- [ ] Add the clean-tree precondition, `merge --abort` / reset-to-pre-merge recovery, the `HEAD^2` hash check and the tree-diff check to step 1.
- [ ] Record `test_tide_integration` and `test_copyright` as passing on Rolling before and after the merge; name `launch_test` for the tide test in the Jazzy checklist.
- [ ] In step 5, quote only package-worktree results and baseline any failure against `e699a42`.

## Checkpoint
**Status**: complete
**When**: 2026-12-02 11:05 -05:00
**By**: Claude Code Agent (claude-fable-5-2)
**Decided-by**: host (the plan review's verdict is ready; its four findings are directions for implement and the pull request body, none changes the approach)
**After**: plan
**Decision**: proceed

The Plan Review at `47f895f` (plan `31eff6c`) found: (1) medium, the field hashes can be lost after step 1 by a squash or rebase merge or a rebase of the branch; (2) medium, step 1 does not prevent a half-merged state; (3) low, `test_tide_integration` and `test_copyright` are not real failures (the tide test passes under `launch_test`, which is how it must be run); (4) low, the pull request body quotes only the Rolling re-run in the package worktree, each failure compared with `e699a42` in the same environment. All four are quoted in the implement handoff as corrections to the plan.

Host decision, open to the owner's veto: the stale `asv_sim.platform` mention in the docstring of `demo_boat_keeper.py` is corrected in its own one-line commit after the test import repair.

Left for the owner at the pull request, as the plan presents them: whether `demo_costmap.py` comes in, stays out or is off by default; whether `clean_shared_memory` comes in, stays out or runs only on request; whether this merges before unh_marine_navigation#117's last part. The implement pass imports both as the field branch has them and changes neither.
