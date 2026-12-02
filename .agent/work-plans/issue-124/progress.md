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

## Implementation
**Status**: complete
**When**: 2026-12-02 11:40 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Branch**: feature/issue-124 at `7cbba14`

The field branch is merged by hash, keeping its 156 commits and their hashes. Three small follow-up commits come after it. Everything below was built and tested on **ROS 2 Rolling** (Ubuntu 26.04, Python 3.14, bash 5.3). None of it is a Jazzy result. `demo_costmap.py` and `clean_shared_memory` are imported exactly as the field branch has them, and the owner still decides whether they stay.

### Commits (for the pull request body)

| Commit | Subject |
|---|---|
| `ee8e98e` | Merge field server branch jazzy (gitcloud:field/unh_marine_simulation) at 404d105 (#124) |
| `14d7b63` | asv_sim tests: import Platform and enu_to_body from asv_sim.sim_platform |
| `1db3b01` | demo_boat_keeper: docstring names asv_sim.sim_platform after the rename |
| `7cbba14` | demo_manager: escape the percent sign in the --auto-reset help |

The merge commit:
- The tree was clean before the merge, which started from `cb915aa`.
- The field branch was fetched into the temporary ref `refs/field-import/jazzy`. Its tip was `404d1056e46f79a30914d901db9fe3e2d443892a`.
- `git merge --no-ff` of that hash completed with no conflicts.
- `HEAD^2` is `404d1056e46f79a30914d901db9fe3e2d443892a`.
- `git diff 22869ce ee8e98e` shows only `.agent/work-plans/issue-124/plan.md` and `progress.md`.
- `git rev-list --count e699a42..HEAD^2` is 156, of which 11 are merges. The field commits are dated 2026-10-21 to 2026-10-26, with merge base `423ff56`.
- Against `e699a42` the merge changes 127 files, +29,400 -1,120.
- The temporary ref was deleted.

`7cbba14` is a defect found in this pass and is outside the plan:
- `demo_manager.py`'s `--auto-reset` help says "70 % of". argparse formats help strings with `%`, so it reads `% o` as a conversion.
- On Python 3.12 (Jazzy), `demo_manager.py --help` raises `TypeError`.
- On Python 3.14, the parser refuses the string as soon as it is built, which failed 80 of the 176 tests in `test_demo_manager.py`.
- The fix is `70 %%`, which prints as "70 %".
- It came in with field commit `866c5ce`.

**Merging the pull request (hashes kept):** merge with a merge commit only (`merge_pr.sh`, or `gh pr merge --merge`), never squash or rebase. Never rebase `feature/issue-124`; to update it, merge `jazzy` into it. After the merge, `git merge-base --is-ancestor 404d1056e46f79a30914d901db9fe3e2d443892a origin/jazzy` must succeed.

### Parameter documentation (plan step 3)

Each parameter the merge adds was checked against that package's README, one name at a time:
- `declare_parameter` names: `asv_sim`, `mbes_sim`, `asv_helm`, `marine_simulation`.
- every key in `asv_sim/config/demo.yaml`.
- new `argparse` options of the scripts.

All are documented. `costmap_origin_longitude` is written as "`costmap_origin_latitude`/`longitude`". `--ais` is documented as `--no-ais`. `--min-free-gb` is the internal form of `--record-min-free-gb`. No commit was needed.

This was a check by name only. The 29,400 lines were not read line by line.

### Rolling build (package worktree `build.sh --parallel-workers 4`, at `7cbba14`)

| Package | Result |
|---|---|
| `asv_sim_msgs`, `asv_sim`, `mbes_sim`, `launch_manager_proto`, `marine_simulation`, `marine_charts_to_gazebo_world`, `portsmouth_nh_gazebo` | build |
| `asv_helm` (C++, with the new `throttle_floor.hpp`) | builds. No compiler warnings; the only output is CMake's `cmake_minimum_required` deprecation notice. |
| `vrx_project11` | fails: `Unknown CMake command "ament_target_dependencies"`, which Rolling removed. The merge does not touch this package. Environmental (Rolling) and already the case before the merge. |

### Rolling tests at `7cbba14`

Run with `test.sh --parallel-workers 4` in the package worktree. Each failure was compared with `e699a42`, built and tested the same way in a scratch workspace on the same environment.

| Package | Rolling result | Failures and their label |
|---|---|---|
| `asv_sim_msgs` | 2 tests, 0 failures | |
| `asv_helm` | `test_throttle_floor` 5 tests, 0 failures | |
| `mbes_sim` | 137 tests, 0 failures | |
| `asv_sim` | 548 tests, 1 failure, 2 skipped | `test_flake8`: one `CNL100` in `test/test_sideslip.py:492`. **Caused by the import** (lint); flake8 passes on `e699a42`. |
| `asv_sim` `test_tide_integration` (`launch_test`) | 4 tests OK | Passes under `launch_test`, as the plan review found at `e699a42` and `22869ce`. `conftest.py` keeps it out of plain pytest, so it was never a real failure. |
| `launch_manager_proto` (`colcon test`) | runs no tests ("NO TESTS RAN", exit 5) | **Pre-existing**: the same happens at `e699a42`. |
| `launch_manager_proto` (`python3 -m pytest test`, at `1db3b01`; the package is unchanged at `7cbba14`) | 253 tests, 2 failures | `test_flake8`: six `CNL100` in `test_exit_guard.py`, `test_retired_clients.py` and `test_tick_watchdog.py`. **Caused by the import** (lint); flake8 passes on `e699a42`. `test_launch_manager.py::test_a_run_once_group_that_fails_is_loud_and_the_rest_keeps_running`: **pre-existing**, fails the same way at `e699a42`. `test_copyright` passes, so the plan's `test_copyright` failure was not real. |
| `marine_simulation` | 1,822 test cases, 60 failures, 38 skipped | See the next table. |

The 60 `marine_simulation` failures (24 + 7 + 14 + 2 + 1 + 7 + 5 = 60):

| Count | Where | Label |
|---|---|---|
| 24 | `test_demo_boats_launch` | Environmental: "the mission_manager package is not installed". The navigation stack is not in this Rolling workspace. `e699a42` has 8 of the same kind. |
| 7 | `test_demo_boats_launch` (3), `test_demo_nav` (4) | Environmental: `package 'ben_project11' not found`. Also seen at `e699a42`. |
| 14 | `test_demo_perspective` (11), `test_demo_manager` (3) | Rolling-only, caused by the import: `QSettings` has no `IniFormat` under Qt6. These are new tests. This belongs to the PyQt5 work for the later `jazzy` into `rolling` merge; not expected on Jazzy (Qt5). |
| 2 | `test_run_demo::test_ctrl_c_still_reaches_the_manager_...[plain,hold]` | Environmental, new tests. Under bash 5.3, a process substitution's `trap '' INT` does not leave SIGINT ignored in the `tee` it execs (seen in `/proc/<pid>/status`). Ctrl-c kills the tees and the script dies of SIGPIPE. It fails the same way with GNU `tee`. Not expected on 24.04 (bash 5.2); this matters for the Rolling line. |
| 1 | `test_demo_boats_launch::test_a_missing_shim_is_refused_with_the_reason` | Pre-existing: fails the same way at `e699a42`. |
| 7 | `flake8` C420 (`auto_reset_core.py`, `demo_boat_keeper.py`) | Environmental (linter version): Rolling's flake8-comprehensions has rule C420, which also fails on `e699a42`. |
| 5 | `flake8` CNL100 in field test files | **Caused by the import** (lint). Whether Jazzy's lint flags it depends on its flake8 plugins; the Jazzy agent checks. |

`copyright` and `pep257` pass for `marine_simulation` after the merge. At `e699a42`, `copyright` had 1 failure and `pep257` had 3.

### The three defect fixes: the test that fails without each (Rolling)

Each fix's source was reverted in a scratch copy of the tree at `7cbba14`, then the field's tests were run against it.

| Fix | Test | Without the fix | With it |
|---|---|---|---|
| `34b217e` intertidal silence (`mbes_sim`) | `mbes_sim/test/test_mbes_sim_node.py::test_ground_above_low_water_pings_when_the_tide_covers_it` | 1 failed, 13 passed | 14 passed |
| `2787c8d` reversed prop (`asv_sim`) | `asv_sim/test/test_prop_reverse.py` | 6 failed, 5 passed | 11 passed |
| `04aa7bd` nav velocity in body axes (`asv_sim`) | `asv_sim/test/test_sideslip.py::test_the_body_velocity_shows_a_skid_as_sway`. `test_body_velocity.py` only tests the `enu_to_body` helper. | Two publish lines in `sim_platform.py` reverted: 1 failed, 57 passed | 58 passed (needs `14d7b63`) |

### What the Jazzy agent must build and run (24.04, Jazzy)

1. Fresh `colcon build --parallel-workers 4` of `asv_sim_msgs`, `asv_sim`, `mbes_sim`, `asv_helm`, `launch_manager_proto`, `marine_simulation` and the repository's other packages, with `MAKEFLAGS=-j4`. Note any `asv_helm` warning.
2. `colcon test --parallel-workers 4` of the same packages. Check each failure against `jazzy` before the merge (`e699a42`). In particular:
   - Does flake8 flag the 12 `CNL100` in the field's test files (`asv_sim` 1, `launch_manager_proto` 6, `marine_simulation` 5)? If it does, that is a one-commit fix (a blank line after each class line).
   - Does `launch_manager_proto` run any tests under `colcon test`? If not, run `python3 -m pytest test` in that package.
3. By name:
   - `asv_sim/test/test_prop_reverse.py`
   - `asv_sim/test/test_body_velocity.py`
   - `asv_sim/test/test_sideslip.py`
   - `mbes_sim/test/test_mbes_sim_node.py`
   - `asv_helm` `test_throttle_floor`
   - every `launch_manager_proto` test: `test_exit_guard`, `test_reaper`, `test_stuck_tick`, `test_tick_watchdog`, `test_retired_clients`, `test_launch_manager`
   - `marine_simulation/test/test_demo_manager.py`, `test_demo_perspective.py` and `test_run_demo.py`. These fail on Rolling for Qt6 and bash 5.3 reasons and are expected to pass on Jazzy.
   - `launch_test asv_sim/test/test_tide_integration.py`, which `conftest.py` excludes from plain pytest.
4. For each of the three fixes, confirm its test fails with the fix reverted:
   - `34b217e`: the `mbes_sim.py` hunk.
   - `2787c8d`: the `dynamics.py` hunks.
   - `04aa7bd`: the two `twcs.twist.twist.linear.x/y` lines in `sim_platform.py`.
5. Check that `git grep -n "asv_sim\.platform" -- ':!.agent'` finds nothing.
6. Check that `ros2 run marine_simulation demo_manager.py --help` prints, including the `--auto-reset` text.
7. The demo launch (`marine_simulation` demo launch and manager) with navigation, cube_bathymetry, camp and `joy_to_helm` at their post-import versions:
   - every parameter the demo sets exists on the pinned versions;
   - the demo comes up and a boat drives a line;
   - `clean_shared_memory` behaves as the owner decided and runs nowhere unexpected.
8. Merge only after unh_marine_navigation#117, cube_bathymetry#188, camp (rolker/camp#250) and unh_marine_autonomy#439 are on `jazzy`. Whether to merge before navigation #117's last part is the owner's decision.
9. Merge with a merge commit only. Then confirm `404d105` is an ancestor of `jazzy`.

### Proposed issues (not fixed here)

- **launch_manager_proto: `colcon test` runs no tests.** colcon reports "NO TESTS RAN" and exits 5, at `e699a42` and after the merge (Rolling). Its 253 pytest tests run only under `python3 -m pytest`. This is likely how colcon detects pytest for this `ament_python` package.
- **run_demo.sh: ctrl-c kills the log tees under bash 5.3.**
  - On Ubuntu 26.04 (bash 5.3), `trap '' INT` in the process substitution does not stop SIGINT reaching the `tee`.
  - Ctrl-c ends the tees and the script dies of SIGPIPE, which `test_run_demo`'s two ctrl-c tests show.
  - This is for the Rolling line; the field ran on 24.04.
- **launch_manager_proto: `test_a_run_once_group_that_fails_is_loud_and_the_rest_keeps_running` fails on Rolling.** It fails before and after the merge; the cause was not determined.
- **Field test files fail flake8 `CNL100`.** 12 places in 8 files. Only if the Jazzy lint flags it; otherwise it can wait for the Rolling port.
- **(Already noted for the Rolling merge) demo_perspective uses Qt5 enum names.** `QSettings.IniFormat` fails under Qt6 in 14 tests.
- **(Already noted for the Rolling merge) `vrx_project11` uses `ament_target_dependencies`,** which Rolling removed.

### Left for the owner at the pull request

- `demo_costmap.py`: in, out, or in but off by default.
- `clean_shared_memory`: in, out, or opt-in.
- Whether this merges before unh_marine_navigation#117's last part.
- `7cbba14` is a code fix outside the plan. It is one character, in a help string.

## Local Review (Pre-Push)
**Status**: complete
**When**: 2026-12-02 11:46 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Verdict**: changes-requested

**Branch**: feature/issue-124 at `8085fa1`
**Base**: origin/jazzy
**Depth**: Deep (reason: 129 files, +29,829 -1,120; process handling, signals and shared memory)
**Must-fix**: 1 | **Suggestions**: 8
**Round**: 1 | **Ship**: continue — round 1: 1 must-fix, mechanical; first round always re-reviews after fixes

Reviewed as a whole, as the owner settled. Read closely: `asv_sim` dynamics.py in full; the sim_platform.py nav and truth-pose code; the diffs of asv_sim_node.py, model.py, environment.py and collision.py; the three fixes `04aa7bd`, `2787c8d` and `34b217e`; mbes_sim.py and swath.py in full; all of `asv_helm`; and `launch_manager_proto`'s manager.py diff, reaper.py, lifecycle_rclpy.py and the exit, reaper and stuck-tick tests. In `marine_simulation`, read `clean_shared_memory`, `reset_state_dir`, the demo lock, the demo_manager.py call site and argparse, `demo_costmap.write_occupancy_map` and the demo_record.py validation.

Scanned only, by grep for files, processes, signals and shm: the rest of `marine_simulation` (about 24,000 lines). Also scanned: the rest of collision.py, charts.py, demo_bathy.py, and the asv_sim tests other than prop_reverse, body_velocity, truth_pose and update_rate.

Checked and correct:
- `04aa7bd`: the body-frame conversion, its signs and the frame. The only consumer, `ais_core.py`, was updated.
- `2787c8d`: right in all four quadrants, with no division by speed.
- `34b217e`: datum and sign right; an unknown tide keeps the old behaviour; its test fails without the fix.
- Every opt-in capability leaves dynamics unchanged at its declared default.
- The throttle floor at its defaults (0.5, 0) is exactly the old `0.5*|rudder|`.
- `7cbba14` is correct. An AST check of every argparse help, description and epilog in the repository finds no other unescaped `%`.

Not opt-in, all intended and documented:
- The body-frame velocity and the reverse-prop fix reach every user.
- The `<ns>/sim/truth_pose` topic is on by default.
- New `heel` and `trim` diagnostics.
- Nav is now published on every 4th dynamics tick; the rate is the same.

Static analysis (ament_flake8, Rolling) on the 102 changed `.py` files finds 13 `CNL100` and 7 `C420`:
- 12 of the `CNL100` come from the import; the 13th, `mbes_sim/test/test_demo_bathy.py:324`, is on `origin/jazzy` already.
- All 7 `C420` are in new field files. `origin/jazzy`'s only 2 were in demo_boats_selftest.py, and the merge removes them.

Cross-model:
- Codex: the scripted run failed, because the prompt of 1.82 M characters is over its limit of 1.05 M. It was re-run directly on a scoped prompt (the five risk areas, read-only sandbox) and completed with 9 findings:
  - two confirmed: the ExitGuard lock and the throttle above 1;
  - one agreed: body z dropped;
  - one kept as a suggestion: demo_record NaN;
  - `mbes_sim.py:231`, PoseWithCovariance passed to `do_transform_pose_stamped`: false positive, because the function reads only `.pose`;
  - the PID-reuse race: dismissed, negligible;
  - the watchdog starting late and children forked after the scan: moved to a proposed issue;
  - `/dev/shm`: folded into the owner's facts.
- Gemini (agy): failed again, with an empty response and a headless-mode Bash denial. This is the fourth failure.

### Findings
- [x] (must-fix) `_stubborn_pids()` SIGKILLs every process of the user, machine-wide, whose command line contains `SIG_IGN`. That includes test_reaper's and test_launch_runner's children, the same test in another worktree, and any unrelated program; it can also fail its own assert. Match the harness token too, as `Harness.leftovers()` does. — `launch_manager_proto/test/test_launch_manager.py:332`
- [x] (suggestion) `ExitGuard` uses a plain `threading.Lock`, and the SIGINT, SIGTERM and SIGHUP handlers call `guard.arm()` on the main thread, which also arms and disarms it at teardown. A signal at that moment deadlocks the hang guard itself. Use `threading.RLock` (Codex agrees). — `launch_manager_proto/launch_manager_proto/manager.py:131`
- [x] (suggestion) The throttle floor factor is validated only as finite and >= 0, and the floor is applied after the [-1, 1] clamp, so a factor above 1 publishes |throttle| > 1. Cap the factor at 1, or clamp after the floor (Codex agrees). — `asv_helm/include/asv_helm/throttle_floor.hpp:27`
- [x] (suggestion) A NaN tide now pings and publishes depth NaN (the old guard `> 0` rejected it). Add `math.isfinite(self.tide_level)` to the guard. — `mbes_sim/mbes_sim/mbes_sim.py:315`
- [x] (suggestion) `beam_count < 1` raises ValueError in the timer callback and stops the node; the other parameters fall back with a warning. — `mbes_sim/mbes_sim/mbes_sim.py` (beam_angles call)
- [x] (suggestion) The body-frame twist drops the body z component, so horizontal speed reads about 1-2 % low at the demo's trim and under waves. Publish it as `linear.z` (Codex agrees). — `asv_sim/asv_sim/sim_platform.py:404` (deferred: to a proposed issue: it changes what every consumer of the nav velocity receives, and what the real boats publish in z must be checked first)
- [x] (suggestion) The recording config accepts `.nan`/`.inf`. A NaN `min_free_gb` disables the free-space stop, and an infinite `split_seconds` crashes at `int()`. Add `math.isfinite`. — `marine_simulation/marine_simulation/demo_record.py:196`
- [x] (suggestion) The 12 `CNL100` from the import are worth one commit (a blank line after each class line). They fail `test_flake8` in `asv_sim` and `marine_simulation` on Rolling, and probably on Jazzy too, since ament_flake8 depends on flake8-class-newline. Test files only. — asv_sim 1, launch_manager_proto 6, marine_simulation 5
- [x] (suggestion) The records call the 7 `C420` failures "environmental, also fails on e699a42". They are in new field code (auto_reset_core.py, demo_boat_keeper.py) and are flagged only by Rolling's newer flake8-comprehensions. Relabel them in the PR body. — `.agent/work-plans/issue-124/progress.md:224` (deferred: old entry left as written; the correction (C420 is in new field files, flagged only by Rolling's newer flake8) is stated in the Implementation entry for the PR body)
- [ ] (proposed issue) launch_manager_proto exit guard and reaper edge cases:
  - after a stop of more than 30 s (ctrl-z, SIGSTOP), faulthandler's freeze exit ends a healthy manager;
  - a closed terminal's double SIGHUP counts as the second, hard signal;
  - the freeze watchdog starts only after `rclpy.init`;
  - the reaper ignores tagged children forked after its first scan;
  - the `os._exit` paths leak `/tmp/demo_manager_*`;
  - any detached process that inherits the tag is killed (document whether that is intended).
- [ ] (proposed issue) At the default `idle_rpm` 750 and clutch 0, thrust flips from +c·w_idle² at throttle 0 to -0.2·c·w_idle² at -0.01, a step at stick centre (the jet already had it). — `asv_sim/asv_sim/dynamics.py:662`
- [ ] (proposed issue) The packaged chart `US5NH02M.tiff` puts all land at +2 m MLLW, so with the intertidal fix any tide above 2 m (the sim reaches +3.2 m) lets boats ping and drive over all land on the default grid.

## Implementation
**Status**: complete
**When**: 2026-12-02 12:06 -05:00
**By**: Claude Code Agent (claude-opus-5-5)

**Branch**: feature/issue-124 at `428da0e`
**Addressed**: Local Review (Pre-Push) at `8085fa1` (2026-12-02 11:46 -05:00), entry committed in `16534e4`
**Commits**: `68aeaba`, `3def16f`, `be302a4`, `237a3dc`, `c79d24f`, `d21fcf7`, `428da0e`

Each fix is a small follow-up commit on top of the field code, one fix per commit, with a test where one was cheap. No field code was refactored.

### Actions
- [x] (must-fix) `_stubborn_pids()` killed every process of the user with `SIG_IGN` in its command line. The stubborn fixture now takes the `token` launch argument and carries `stubborn_<token>` on its command line. The test matches that argument and `SIG_IGN`, as `Harness.leftovers()` matches its token. — `launch_manager_proto/test/test_launch_manager.py:332`, `test/fixtures/stubborn_launch.py` (`68aeaba`)
- [x] `ExitGuard` now uses `threading.RLock`. Nothing relied on the lock being non-reentrant. A new test re-enters `arm()` with the lock held. — `launch_manager_proto/launch_manager_proto/manager.py:131` (`3def16f`)
- [x] The throttle floor is now at most 1 (`std::min(1.0, factor * |rudder|)` in `throttleFloor`). That is the same as clamping after the floor, and unlike a change in the node it can be unit-tested. The factor is not capped. New gtest `AFactorAboveOneNeverAsksForMoreThanFullThrottle`. — `asv_helm/include/asv_helm/throttle_floor.hpp:27` (`be302a4`)
- [x] The ping guard requires `math.isfinite(self.tide_level)`, so a NaN tide pings nothing, as before the intertidal change. An infinite tide also pings nothing now; before, it pinged with an infinite depth. New test `test_a_tide_that_is_not_a_number_pings_nothing`. — `mbes_sim/mbes_sim/mbes_sim.py:315` (`237a3dc`)
- [x] A `beam_count` below 1 falls back to the declared default of 120, with a throttled warning, as the other parameters do. New test `test_a_beam_count_below_one_falls_back_to_the_default`. — `mbes_sim/mbes_sim/mbes_sim.py` (`c79d24f`)
- [x] `load_config` refuses a non-finite `split_seconds` or `min_free_gb`, using the same message as the other bad values. Four new parametrized cases (NaN and inf for each). — `marine_simulation/marine_simulation/demo_record.py:196` (`d21fcf7`)
- [x] The 12 flake8 `CNL100` places: a blank line after each class line, whitespace only, in test files (asv_sim 1, launch_manager_proto 6, marine_simulation 5). — (`428da0e`)
- [x] The body-frame twist drops the body z component. — `asv_sim/asv_sim/sim_platform.py:404` (deferred: becomes a proposed issue, below. The fix changes what every consumer of the nav velocity receives, and the field commit says it publishes "as the real boats do", so what the real boats publish in z must be checked first)
- [x] Records correction for the 7 flake8 `C420` failures. — `.agent/work-plans/issue-124/progress.md:224` (deferred: the old entry is left as written; the correction is below)
- [ ] The review's three proposed issues (index 9 to 11: launch_manager_proto exit guard and reaper edge cases, the `idle_rpm` thrust step at stick centre, and the packaged chart's land at +2 m MLLW) are left open for the host to file. They are not code actions.

### Correction to the records (for the PR body)
The earlier Implementation entry calls the 7 flake8 `C420` failures in `marine_simulation` "environmental, also fails on e699a42". **That label is wrong.** All 7 are in new field files: `marine_simulation/marine_simulation/auto_reset_core.py:184-187` and `marine_simulation/scripts/demo_boat_keeper.py:205-207`. They are flagged only by Rolling's newer flake8-comprehensions. The PR body should label them "in imported field code; flagged only by Rolling's newer flake8 (C420)". They are still there after this pass, as instructed.

### Proposed issue (from the deferral)
**asv_sim: the body-frame nav velocity drops its z component.** `sim_platform.py` rotates the noisy SOG/COG velocity from ENU into the body frame and publishes only `linear.x` (forward) and `linear.y` (left). The body-frame z part is dropped. When the boat pitches or rolls (the demo's trim, waves), the horizontal speed read from `linear.x`/`linear.y` comes out about 1 to 2 % low. Before choosing between publishing `linear.z` and publishing the velocity level, check what the real boats' nav velocity carries in z. The field commit says it publishes "as the real boats do".

### Tests (Rolling, this machine; no Jazzy here)
- `asv_helm`: rebuilt with `build.sh --packages-select asv_helm` (`MAKEFLAGS=-j4`); `colcon test --parallel-workers 4`: 7 tests, 0 errors, 0 failures (`test_throttle_floor` 6 of 6, including the new case).
- `mbes_sim`: `python3 -m pytest test/` gives 139 passed.
- `launch_manager_proto`: `python3 -m pytest test/` gives 253 passed and 1 failed. The failure is `test_launch_manager.py::test_a_run_once_group_that_fails_is_loud_and_the_rest_keeps_running`, the pre-existing failure the earlier entry recorded (it fails the same way at `e699a42`). `test_flake8` now passes. The fixed stubborn test passed on its own first (`-k ignores_signals`). Afterwards no `stubborn_*` or `fake_lifecycle_node` process was left.
- `marine_simulation`: `python3 -m pytest test/test_demo_record.py` gives 48 passed.
- `ament_flake8`: `asv_sim` and `launch_manager_proto` find no problems. `marine_simulation` has 7 errors, all of them the `C420` above (no `CNL100` left). `mbes_sim` has 6, from code this pass did not touch and not part of a test suite (mbes_sim has no `test_flake8`): 5 in `launch/mbes_sim_launch.py`, which is unchanged from jazzy, and one more `CNL100` in the new field test `mbes_sim/test/test_demo_bathy.py:324`. That `CNL100` is outside the 12 the host named, so it was not changed.

## Local Review (Pre-Push)
**Status**: complete
**When**: 2026-12-02 12:01 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Verdict**: approved
**Dispatch**: resumed (agent a1521f2b6a1ffbd89, resume 1 of 3)

**Branch**: feature/issue-124 at `ae04681`
**Base**: origin/jazzy
**Depth**: Deep (reason: whole-branch classification, 129 files and +29,800 lines; this fix round is scoped to the seven fix commits `68aeaba` to `428da0e`)
**Must-fix**: 0 | **Suggestions**: 0
**Round**: 2 | **Ship**: recommended — no must-fix findings

Each fix closes its round-1 finding:

- **`68aeaba`**: `stubborn_launch.py` is used only by the `a9` test, and the fixture defaults its token to `x`. The token reaches the stubborn process through the manager's group `arguments`, the same path the other fixtures use. Checked on Rolling: while the test ran, a /proc scan found `stubborn_a9` on the process's command line, so the leak assert is not vacuous. The test passed, 1 passed in 21 s.
- **`3def16f`**: the lock is now an RLock, and the new test re-enters `arm()` with the lock held.
- **`be302a4`**: every path through the node still publishes a value in [-1, 1].
  - The throttle is clamped to [-1, 1] before the floor (`asv_helm_node.cpp:96`).
  - The floor is in [0, 1], and the fade only shrinks it.
  - `max(t, floor)` and `min(t, -floor)` therefore stay in [-1, 1].
  - A NaN factor cannot get through on_configure validation.
- **`237a3dc`**: correct. An infinite tide no longer pings either.
- **`c79d24f`**: correct.
- **`d21fcf7`**: correct.
- **`428da0e`**: whitespace only.

The 13th `CNL100`, at `mbes_sim/test/test_demo_bathy.py:324`: round 1 was right.
- The file exists on `origin/jazzy`, and the merge only modifies it.
- `git blame` puts line 324 in `84d492a`, an ancestor of `origin/jazzy`.
- `ament_flake8` on an `origin/jazzy` export flags the same line.
- It is not from the import, and `mbes_sim` has no `test_flake8`.

Codex ran on the fix diff only (`16534e4..428da0e`, about 18 KB) and completed with 4 findings. None is kept:
1. A signal arriving inside `Timer.cancel()`'s Event lock could still deadlock. This is real, but it is a narrower remainder of a round-1 suggestion, and no config can trigger it. Noted, not a finding.
2. The fixed token `a9` is shared by two runs of the same test overlapping on one machine. That is a narrow case, and far better than the machine-wide match. Its "vacuous assert" concern is disproved by the /proc check above.
3. `math.isfinite` overflows on a YAML integer of 10^400. Not plausible.
4. Capping before the fade changes the curve only for a factor above 1. No configuration uses one (the demo uses 0.5), and the behaviour for factors of 1 or less is unchanged.

Gemini was not asked, after four failures today.

The host's decisions stand. The z-velocity point is a proposed issue. The three proposed issues from round 1 remain open for the owner.

### Findings
- [ ] No issues found. LGTM.

## Checkpoint
**Status**: complete
**When**: 2026-12-02 12:02 -05:00
**By**: Claude Code Agent (claude-fable-5-2)
**Decided-by**: host (round 2 of the pre-push review approved the branch with no must-fix and no new suggestion)
**After**: publish
**Decision**: publish

The branch is pushed and a pull request to `jazzy` opened. Nothing on it has been built or run on Jazzy: this machine has ROS 2 Rolling only, and every result in the timeline is a Rolling result.

By the owner's division of work of 2026-12-02, the pull request is then built, tested and merged by an agent on his Jazzy machine. Before that handover the branch stays with this machine for one thing: his two decisions (`demo_costmap.py`; `clean_shared_memory`), each applied as a follow-up commit if it changes code. After the handover this machine does not push to the branch again.

Outside reviewers: Codex ran in both rounds (round 1 on the five risk areas after the whole diff exceeded its size limit, round 2 on the fix diff); Gemini failed in round 1 for the fourth time that week (headless mode denied a tool call) and was not asked in round 2.

Still open for the owner: the review's three proposed issues, the fix pass's proposed issue (the body-frame velocity's z component), the Implementation entry's proposed issues, and whether this merges before unh_marine_navigation#117's last part.

## Implementation
**Status**: complete
**When**: 2026-12-02 12:29 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**PR**: #125 at `8bba246`

**Owner's decision (2026-12-02, at the pull request)**: to "How should `clean_shared_memory` come in?" he answered **"Opt-in flag (Recommended)"**: "Adds `--clean-shm` (default off) to the demo manager and has `run_demo.sh` pass it, so the demo keeps its protection and other ways of starting the manager do not clean unasked. One small commit with a test; undone by reverting it."

**Second owner decision (2026-12-02)**: to "Does `demo_costmap.py` come in with this import?" he answered **"Keep, file an issue (Recommended)"**: it stays imported unchanged, and an issue for replacing it with `s57_grids` and `s57_layer` is drafted for his approval by the host.

**What changed** (one commit):
- `demo_manager.py`: `--clean-shm` / `--no-clean-shm` (`argparse.BooleanOptionalAction`, default off); the call to `demo_support.clean_shared_memory()` runs only under `if args.clean_shm:`. Help text says what it removes and that the files can be any ROS process of the same user, on any domain. The "nobody's but ours" comment now says the lock is per home directory and covers demos only, so the files can belong to the same user's other ROS work on any domain (other users' files are out of reach in the sticky `/dev/shm`). Module docstring mentions that `run_demo.sh` passes the flag.
- `run_demo.sh`: passes `--clean-shm` as the first manager option (not with `--help`), so a caller's `--no-clean-shm` comes later and wins; header comment explains.
- Tests: `test_demo_manager.py` gains a parametrized test (default: not called; `--clean-shm`: called; `--no-clean-shm`: not; `--clean-shm --no-clean-shm`: not); the existing order test and refused-start test now pass `--clean-shm` so they still test what they did. `test_run_demo.py` gains a test that the manager receives `--clean-shm`, that `--no-clean-shm` follows it, and that `--help` gets neither; the five exact-argument-list tests now expect `--clean-shm` first. The three `clean_shared_memory` tests in `test_demo_support.py` are unchanged and pass.
- README: options table row; "What the one command does" and "Demo launch manager" by-hand lines show `--clean-shm`; the troubleshooting paragraph says `run_demo.sh` passes it and other starts do not clean unless asked.

**Every place that starts `demo_manager.py`** (`git grep -n demo_manager`):
- `scripts/run_demo.sh`: the demo; passes `--clean-shm`.
- `scripts/install_demo_shortcut.sh` (desktop icon): runs `run_demo.sh`, so the demo; cleans through it, no change.
- `README.md` "the same, by hand" line in "Demo launch manager" and the "what it runs" block: describe the demo; now show `--clean-shm`.
- `scripts/demo_boats_selftest.py --demo` (`demo_manager.py --profile headless`): another way; does not pass it.
- `test/test_demo_manager_live.py`: another way (a test on a private domain); does not pass it.
- `README.md` other by-hand examples (`--profile headless`, `--no-layout`, `--boats ... --no-joysticks --no-layout`, `--nav`, `--discovery-server`), `launch_manager_proto/README.md` (`ros2 run marine_simulation demo_manager.py`): other ways; unchanged.
- Launch files and `demo_manager.yaml` only mention it in comments; no desktop files are tracked.
- `doc/ocean_discovery_day_2026.md` ("the manager deletes empty port files before each start (`c639848`)") is a dated field record; left as written.

**Tests (Rolling)**: `python3 -m pytest marine_simulation/test/test_demo_manager.py marine_simulation/test/test_run_demo.py`: 241 passed, 5 failed; the 5 are the known Rolling-only ones (3 `test_demo_manager` perspective cases on Qt 6 `QSettings.IniFormat`, 2 `test_run_demo` ctrl-c cases under bash 5.3, returncode -13). `-k clean` across the package test directory: 17 passed, 1 skipped (live test, datum grids missing). `ament_flake8` on the three changed Python files: no problems. `bash -n run_demo.sh`: ok (shellcheck not installed). No Jazzy run on this machine.

## Local Review
**Status**: complete
**When**: 2026-12-02 13:18 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Verdict**: approved

**PR**: #125 at `8fe4171`
**Depth**: Deep (reason: 129 files, +30,171 -1,128; process handling, signals and shared memory)
**Must-fix**: 0 | **Suggestions**: 8

First PR-mode review, on the Jazzy machine (deadpool, ROS 2 Jazzy, Python 3.12). The host's Jazzy build and test of this head (`BUILD_TEST.md` in the sim124 scratchpad) was taken as given and not repeated; only bounded read-only checks and plain-Python snippets were run here. No ROS process, no demo, no `/dev/shm` change.

Host's priority points:
1. `8bba246` (`--clean-shm`): sound. Default off (`BooleanOptionalAction`, default False), cleaning only under `if args.clean_shm:` after the demo lock and every preflight. `run_demo.sh` adds `--clean-shm` first for every non-help start, so the desktop icon (`run_demo.sh --hold`, same `args` array on the hold path), `--profile headless` and `--discovery-server` all clean, and a caller's `--no-clean-shm` comes later and wins. Nothing else calls `clean_shared_memory`. What it deletes: Jazzy's `fastdds shm clean` (read in `/opt/ros/jazzy/tools/fastdds/shm/clean.py`) removes only segments and ports whose `_el`/`_sl` lock no live process holds (flock test); a live process on any domain keeps its lock, and another user's lock file it cannot open counts as in use. The demo's own pass unlinks only regular `fastrtps_*` files of 0 bytes, older than 30 s, not `_el`/`_sl` (not `sem.*`): a port or segment is ftruncated right after creation, so only a creator killed in between leaves one. Other users' files: unlink fails in the sticky `/dev/shm` and is skipped. The same user's live ROS processes on other domains are not touched (in this machine's `/dev/shm` every 0-byte file is an `_el` lock). The fastdds output regex matches Jazzy's lines (`N zombie ports cleaned`). No finding.
2. `--nav` with jazzy's navigation (`ad45b2a`): confirmed by reading. `marine_simulation/marine_simulation/demo_nav.py` `nav2_params()` adds `end_gate_goal_checker` with `plugin: marine_nav_crabbing_path_follower::EndGateGoalChecker` (`END_GATE_PARAMETERS`, lines 263-267; appended to `goal_checker_plugins` at 520-521) and sets `run_tasks.transit_goal_checker_id` / `survey_line_goal_checker_id` (533-534); `write_params()` writes the file. Both come from unh_marine_navigation's field import part 4 (`cd87de8`, `c47995e`, `570a3c1`, per that repo's issue-117 plan); its stall detection (part 3) and past-end steering (part 5) are relied on in comments only. Without `--nav` (the default, and the desktop icon) none of this is loaded. (a) Merge order is the owner's: options are merge after navigation parts 3 to 5 (then `--nav` works as in the field); merge now and accept that `--nav` is broken on jazzy until then (the default demo is unaffected); or a follow-up that makes `--nav` refuse to start when the plugin is missing. (b) The manager's READY for `boats` deliberately excludes nav2's nodes (`demo_manager.yaml` `exclude`, one writer per node) and counts `mission_manager` only; README line 1190 documents that a failed nav2 bring-up still shows READY and names `demo_boats_selftest.py --nav` as the check. Not a defect against the stated contract; a suggestion below.
3. Jazzy differences: none found in the changed code. New imports are all on Jazzy (`argparse.BooleanOptionalAction`, rclpy `SignalHandlerOptions`, `executor.shutdown(timeout_sec)`, `add_post_set_parameters_callback`, ros2bag flags, contourpy 1.0.7, `python_qt_binding` Qt 5 with a PyQt5 fallback). No distro checks in the diff. Gazebo files changed only in docstrings. Untested here because of skips: the shipped sections and costmap against the land-raised truth grid (5 tests: `test_demo_costmap` x3, `test_demo_watchdog`, `test_survey_sections`), and this machine has only the unraised grid, so a demo here runs on land at +2 m MLLW (the launch warns); the demo's nav values against `bizzyboat_project11` (2 `test_demo_nav`); the rqt plugin ids against `rqt_operator_tools`; the `marine_colormap` registration; cppcheck of the unchanged `demo_zmq_ports.c`. `test_demo_manager_live` was run separately by the host and passed.
4. `ros2launch_session` shutdown change: the manager is not affected. It never calls `LaunchSession.shutdown()`: `_GroupSession` overrides `_wrap_launch_description` without the process collectors, so `from_service`'s exit sees no process names and calls nothing. Every manager stop goes through `LaunchService.shutdown()` directly (`shutdown_if_running`, `stop_all`) or queues `Shutdown` with `emit_event_sync` (signal handlers); nothing assumed the session's shutdown blocks. The underlay is a develop install, so the host's 254 tests ran with the fixed session. Note, not a finding: `LaunchService.shutdown()` from the executor thread still holds launch's lock while waiting on the loop (the pattern the session fix removed); the tick watchdog and the 45 s exit guard bound it. The comments at `manager.py:39-41`, `:588-589` and launch_manager_proto README line 211 (the context exit shuts the service down) predate the import and no longer hold for `_GroupSession`.

Static analysis (Jazzy): `ament_flake8` on every changed `.py`: one `CNL100`, `mbes_sim/test/test_demo_bathy.py:324`, on jazzy already. `xmllint` on the changed `package.xml` files: clean. `cppcheck` on the `asv_helm` changes: clean. `yamllint` gives alignment and line-length style only (not enforced; dropped). `shellcheck` is not installed.

Outside reviewers:
- `cross_model_review.sh --pr 125 --agents gemini,codex` sent both the whole diff (1.84 M characters; the script neither truncates nor splits).
- Codex refused it (input limit 1.05 M), `EXIT=1`. It was re-run through `_cli_review.sh` on a scoped prompt: `origin/jazzy...8fe4171` without `*/test/*`, Markdown, `.agent/` and `config/demo.perspective` (819 KB: every production source, launch, config and script change, but not the tests, docs or records). Completed with 4 findings: two kept (S3, S4), two already open as proposed issues (reaper misses children forked after its first scan; body-frame velocity drops z).
- Gemini (agy) was given the full 1.84 MB prompt and completed (first completion after four failures). It says its inline copy ended near 1.6 MB and that it read the rest from the worktree with its own subagents. 6 "critical", 15 "high", 9 "medium" and many low items, mostly hardening of field demo code. Checked: C1 equals Codex's S3; C2 kept as S6 (plausible by reading, not reproduced); C6 (`reset_state_dir`), H1 (`demo_zmq_ports.c`) and H7 (`bathy_grid.py`) are code this PR does not change; C5 is the round-1 exit-guard remainder, bounded by the guard. The rest are unverified and go to one proposed issue.
- Claude adversarial (fresh subagent; demo_manager shm, demo_nav and demo_costmap left out): no must-fix, 5 suggestions; S5, S7 and S8 kept. Its run of the logger call-site pattern showed it does not raise on Python 3.12, so it was dropped. It fuzzed `WatchdogCore` (3000 sequences) and `plan_section` (1500 polygons) with no failure.

### Findings
- [ ] (suggestion) With `--nav` the manager reports `boats` READY while nav2's bring-up has failed (by design, since it does not own nav2's nodes; documented at README:1190). A read-only readiness probe of nav2 (for example `lifecycle_manager_navigation/is_active`) would make a dead navigation stack show as not READY, and would surface the missing navigation dependency at once. Proposed issue. — `marine_simulation/config/demo_manager.yaml:101-107`
- [ ] (suggestion) `--nav` needs unh_marine_navigation's field import part 4 (`EndGateGoalChecker`, per-FollowPath goal checker ids), but neither the README nor a preflight says so; on jazzy `controller_server` aborts at configure. How to handle it goes with the owner's merge-order decision. — `marine_simulation/marine_simulation/demo_nav.py:263-267, 520-534`
- [ ] (suggestion) Extra `name:=value` launch arguments go only to `boats`. With `--nav`, overriding `mbes_grid_file`, `costmap_min_depth`, `costmap_margin` or `charted_objects` leaves the shared `nav_map` server on its defaults, so nav2 plans against a different map than the simulator and the watchdog use (Codex and Gemini both). — `marine_simulation/scripts/demo_manager.py:491`
- [ ] (suggestion) The fixed-point ray cast keeps an unconverged range as a valid sounding. At the demo's 150-degree swath (75-degree outer beams) it is 1.1 m off on a 15 % slope and 14.1 m on 25 %; at 80 degrees and 15 % it is 8.9 m (reproduced with `cast_swath`). The docstring's "a cell or two off" understates this. Check the residual, or drop such beams. — `mbes_sim/mbes_sim/swath.py:286-307`
- [ ] (suggestion) A NaN throttle passes the platform clamp and becomes -1 (full astern) in `Dynamics.update`; a NaN rudder slews without a bound. The clamps are on jazzy already, but the reverse-prop fix makes the astern case real. Drop non-finite commands in the callbacks. — `asv_sim/asv_sim/sim_platform.py:285, 289`; `asv_sim/asv_sim/dynamics.py:186`
- [ ] (suggestion) The watchdog latches `_yielded` on a late `standby` heartbeat after a world reset or a teleport changed the wanted mode; nothing but the pad clears it, so a boat nobody touches would stay in standby while it shows AUTONOMOUS (Gemini, by reading, not reproduced). — `marine_simulation/marine_simulation/watchdog_core.py:369-376, 637-659`
- [ ] (suggestion) Merge artifact: the `drag_exponent` block was inserted between `drag_noise`'s assignment and its `need_update = True`. It is harmless today (`drag_noise` is read directly). — `asv_sim/asv_sim/model.py:444-448`
- [ ] (suggestion) Depth contour: `gdal.Warp` errors (a grid with no CRS) raise `RuntimeError` past the clean "refused" path, and `simplify` measures distance to the infinite line, so a near-closed open contour can lose a long inlet. — `marine_simulation/marine_simulation/depth_contour.py:232-236, 274-278`
- [ ] (proposed issue) Hardening candidates from Gemini, not individually verified: stale free-water state right after a reset, the `demo_record` pre-exec parent-death race, `AutoResetCore` taking coverage during a reset, the AIS velocity rotated by a stale heading, the CUBE's two lifecycle writers, the costmap cache key without a version, `--record-min-free-gb nan`, `topic_patterns` alternation anchoring, and `RESERVED_NAMES` without `demo`. Full list: `review-gemini-findings.md` in the sim124 scratchpad (`xmodel_pr1/`).

## Integrated Review
**Status**: complete
**When**: 2026-12-02 13:23 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Reviews-read**: none

**PR**: #125 at `8fe4171`
**Sources**: 3 (Local Review @ `8fe4171` (PR mode, Jazzy, Codex and Gemini ran); the stale Local Review (Pre-Push) @ `8085fa1` for its three open proposed issues; the host's Jazzy build and test of `8fe4171`, `BUILD_TEST.md` in the sim124 scratchpad). No GitHub review, no conversation comment, no CI check.
**Cross-source confirmations**: 0 (no GitHub comment to confirm against; S3 was raised by both Codex and Gemini inside the one local review)
**CI**: none

### CI: why no check ran
`.github/workflows/ci.yml` triggers on `pull_request` to `jazzy` (and `rolling`), with no path filter. The workflow is `active`, Actions is enabled, and the branch does not change the file. PR #125 is from the same repository, not a draft, and `MERGEABLE`/`CLEAN`; the merge ref exists. No pushed commit message carries a skip directive. Still, GitHub created no workflow run and no `github-actions` check suite for the head or the merge ref (`gh run list --branch feature/issue-124` is empty; the head has only the `travis-ci` and `claude` app suites, both `queued`). The repository's events feed has no PushEvent or PullRequestEvent for the branch or #125 today.

**Cause**: GitHub's incident "Incident with Webhooks and Actions" (githubstatus.com), opened 16:26 UTC and still `investigating` at 18:13 UTC. The PR was opened at 17:02 UTC and `8fe4171` was pushed at about 17:29 UTC, both inside it. GitHub's updates say "Some Actions workflow runs may be delayed or fail to start" and "Some background work has been temporarily paused ... and will be processed once service recovers". The workflow was not changed. If no run appears once the incident is resolved, the host's next push to the branch (this entry and the PR-mode review commit) sends a new `synchronize` event. Note for the merge question: when it does run, CI builds and tests only `asv_sim_msgs`, `asv_helm`, `asv_sim` and `mbes_sim` (jazzy job only). `marine_simulation` and `launch_manager_proto` are covered only by the host's Jazzy run (all pass except `portsmouth_nh_gazebo`'s lint, identical on `jazzy`).

### How the findings were classified
By the owner's standing directions: no big changes during the port, so an improvement or a defect left alone becomes a drafted issue (2026-11-23). He also said today that the demo was quick outreach work, he does not want to keep the demo working now, and the real-world improvements should reach the single-boat simulator. So a demo-only item is at most a line in a demo follow-up. Single-boat or shared code is fixed here only if the fix is small and clearly correct and the defect came in with this import or became reachable through it. **None meets that bar, so nothing is fixed in this pull request.**

Code paths: `mbes_sim` (`swath.py`, the node) and `asv_sim` are used by the single-boat simulator (`simulator_launch.py` → `sim_robot_launch.py` → `mbes_sim_launch.py`, default `swath_angle` 120 degrees) and by the demo. `watchdog_core`, `depth_contour`, `demo_manager`, `demo_nav` and `launch_manager_proto` are used only by the demo.

### Findings
- [x] (suggestion, Local Review @ `8fe4171`, S4; path: both) Valid. The terrain-following ray cast is new with the import (on `jazzy`, `mbes_sim.py` used a flat-seabed swath). It keeps the last fixed-point iterate whether or not it converged. By the docstring's own rule the error shrinks by `slope · tan(beam angle)` per iteration. On the single-boat default (60-degree outer beams) that stays well under 1, and the soundings are close. The metre-scale errors come at the demo's 75-degree beams on steep ground. A fix needs a decision: what residual counts as converged, and whether to drop the beam or iterate more. Dropping beams changes coverage, so this is not a mechanical fix. — `mbes_sim/mbes_sim/swath.py:286-307` (deferred: follow-up draft **I1**)
- [x] (suggestion, Local Review @ `8fe4171`, S5; path: both) Valid, pre-existing. `max(min(nan, 1), -1)` is NaN in the callbacks. `Dynamics.update`'s clamp then turns a NaN throttle into -1, full astern. A NaN rudder makes `_step` slew right with no bound. The same clamps are on `jazzy` (`sim_platform.py:243-248` there), so the import did not make this reachable. The reverse-prop fix only changes what full astern does. The fix is small (`math.isfinite` in both callbacks), but by the owner's rule it is a follow-up. — `asv_sim/asv_sim/sim_platform.py:285, 289`; `asv_sim/asv_sim/dynamics.py:186` (deferred: follow-up draft **I2**)
- [x] (suggestion, Local Review @ `8fe4171`, S7; path: both, but no behaviour change) Valid, cosmetic. Field commit `1acd4d3` put the `drag_exponent` block between `drag_noise`'s assignment and its `need_update = True`. `update_coefficients()` does not read `drag_noise`, so nothing changes. — `asv_sim/asv_sim/model.py:443-448` (deferred: one line in follow-up draft **I2**)
- [x] (suggestion, Local Review @ `8fe4171`, S1; path: demo only) Valid as stated. Its own contract (README line 1190) documents it. — `marine_simulation/config/demo_manager.yaml:101-107` (deferred: line in follow-up draft **I3**)
- [x] (suggestion, Local Review @ `8fe4171`, S2; path: demo only) The fact is known, and the owner has said it need not hold this merge. It is recorded for the merge question below, not as a finding. The README note or preflight it suggests is a demo item. — `marine_simulation/marine_simulation/demo_nav.py:263-267, 520-534` (deferred: line in follow-up draft **I3**)
- [x] (suggestion, Local Review @ `8fe4171`, S3, Codex and Gemini both; path: demo only) Valid: the extra `name:=value` arguments reach only `spec.groups['boats']`, never `nav_map`. — `marine_simulation/scripts/demo_manager.py:490-491` (deferred: line in follow-up draft **I3**)
- [x] (suggestion, Local Review @ `8fe4171`, S6; path: demo only) Plausible by reading, not reproduced. `on_heartbeat` latches `_yielded`, and `on_world_reset` does not clear it. — `marine_simulation/marine_simulation/watchdog_core.py:369-376, 637-659` (deferred: line in follow-up draft **I3**)
- [x] (suggestion, Local Review @ `8fe4171`, S8; path: demo only) Valid by reading: `gdal.Warp` is outside the refused path, and `simplify` uses the distance to the infinite line. — `marine_simulation/marine_simulation/depth_contour.py:232-236, 274-278` (deferred: line in follow-up draft **I3**)
- [x] (proposed issue, Local Review @ `8fe4171`; Gemini's unverified hardening list) Split by code path. The items the entry names are demo only → **I3**. The full list in `xmodel_pr1/review-gemini-findings.md` also has items in the shared simulator: H6, H9 and M3 (`mbes_sim` `PoseBuffer`/`SonarSim`); H7 and M4 (`bathy_grid`, which this PR does not change); H15 and M1 (`asv_sim` collision and parameter validation). Those go to **I1**/**I2** as unverified candidates. C5, H13 and M6 (`launch_manager_proto`) go to **I4**. The scratchpad file is machine-local, so copy the items into the issue when it is filed. (deferred: drafts I1 to I4)
- [x] (proposed issue, carried from the stale Local Review (Pre-Push) @ `8085fa1`; path: demo only, `launch_manager_proto` is used only by the demo manager) Exit guard and reaper edge cases. (deferred: follow-up draft **I4**)
- [x] (proposed issue, carried from @ `8085fa1`; path: both) At the default `idle_rpm` 750 and clutch 0, thrust steps at stick centre. — `asv_sim/asv_sim/dynamics.py:662` (deferred: follow-up draft **I2**)
- [x] (proposed issue, carried from @ `8085fa1`; path: both, since `sim_robot_launch.py`'s default `mbes_grid_file` is `US5NH02M.tiff`) The packaged chart puts all land at +2 m MLLW. With the intertidal fix, a tide above 2 m pings over land. (deferred: follow-up draft **I1**)
- [x] (proposed issue, carried from the Implementation entry at `428da0e`; path: both) The body-frame nav velocity drops its z component. (deferred: follow-up draft **I2**)

Not re-drafted here: the `demo_costmap.py` → `s57_grids` issue the host already owes the owner, and the Rolling-line items (Qt 6 enums, bash 5.3 ctrl-c, `vrx_project11`). The Implementation entry's "`launch_manager_proto` runs no tests under `colcon test`" does not hold on Jazzy (254 run, `BUILD_TEST.md` §4), so it is dropped.

### Follow-up issue drafts (for the owner to file; none created)
**I1. mbes_sim: sounding accuracy on steep ground and wide swaths, and the packaged chart's land height**
The terrain-following ray cast (`swath.py` `cast_swath`, new with the 2026-10-26 field import) keeps the last fixed-point iterate whether or not it converged. With the demo's 150-degree swath it is off by about 1 m on a 15 % slope and by 14 m on 25 % (reproduced with `cast_swath`), and its docstring understates this. The single-boat default of 120 degrees is much less affected. Decide on a convergence check (residual threshold; drop the beam or iterate more). Two more items: the packaged `US5NH02M.tiff` puts all land at +2 m MLLW, so with the intertidal fix a tide above 2 m pings over land; and Gemini's unverified `mbes_sim`/`bathy_grid` candidates (H6, H7, H9, M3, M4 from the PR 125 cross-model review) are to be checked.

**I2. asv_sim: command and velocity edge cases from the field import review**
A NaN throttle becomes full astern and a NaN rudder slews without bound, because the clamps in `sim_platform.py`'s callbacks and in `Dynamics.update` pass NaN through to `min`/`max`. This was already so on `jazzy`; drop non-finite commands in the callbacks. Also: the thrust step at stick centre at the default `idle_rpm` 750 and clutch 0 (`dynamics.py:662`); the body-frame nav velocity dropping its z component (check what the real boats publish in z first); the `drag_exponent` block's misplaced `need_update` in `model.py:443-448` (cosmetic); and Gemini's unverified H15 (collision) and M1 (parameter validation).

**I3. Demo (parked): hardening left from the field import review**
These are demo-only items from the PR 125 review, parked until the demo is worked on again (the owner, 2026-12-02: no demo upkeep for now):
- with `--nav`, `boats` shows READY while nav2's bring-up failed (a read-only nav2 readiness probe);
- `--nav` needs unh_marine_navigation's field import part 4 (`EndGateGoalChecker`), and neither the README nor a preflight says so;
- extra `name:=value` arguments reach `boats` but not `nav_map`;
- the watchdog's `_yielded` latch survives a world reset;
- `depth_contour`'s `gdal.Warp` errors and infinite-line `simplify`;
- Gemini's unverified demo list (C1 to C4, C6, H1 to H5, H8, H10 to H12, H14, M2, M5, M7 to M9).

**I4. launch_manager_proto: exit guard and reaper edge cases**
The exit guard and reaper edge cases from the first pre-push review of PR 125:
- after a stop of more than 30 s, the freeze exit ends a healthy manager;
- a closed terminal's double SIGHUP counts as the hard signal;
- the freeze watchdog starts only after `rclpy.init`;
- the reaper misses tagged children forked after its first scan;
- the `os._exit` paths leak `/tmp/demo_manager_*`;
- any detached process that inherits the tag is killed.

Fold in Gemini's unverified C5 (signal inside `Timer.cancel()`), H13 and M6. Today the package is used only by the demo manager.

### Facts for the merge question (not findings)
- `--nav` does not start against `jazzy`'s navigation until unh_marine_navigation's field import part 4 lands. `controller_server` aborts at configure on `EndGateGoalChecker` (observed, `BUILD_TEST.md` §6). By the owner's words this need not hold the merge. Without `--nav` (the default, and the desktop icon) none of it loads.
- **Pending**: the separate check of whether the Ben single-boat simulator behaves the same before and after the import. Its result is to be added before the merge question.
- CI has not run (above). The host's Jazzy build and test of `8fe4171` passed everything except `portsmouth_nh_gazebo`'s lint, which is identical on `jazzy`. The three defect fixes each fail their test when reverted on Jazzy.
- Merge with a merge commit only (hashes kept), then check `git merge-base --is-ancestor 404d1056e46f79a30914d901db9fe3e2d443892a origin/jazzy`.

### False positives
- none

### Next step
There are no open findings and no fix plan. The PR is ready for the merge decision once the Ben single-boat check is in and CI has run, or its absence is accepted. `merge_pr.sh` also wants a `## Decision summary` in the PR body or a comment.

## Local Review
**Status**: failed
**When**: 2026-12-02 13:26 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Verdict**: none (the review did not run)

**PR**: #125 at `89a13c5`
**Depth**: Deep (reason: 31,413 changed lines, 129 files); single-agent Codex read per handoff, did not run (Codex usage limit)
**Must-fix**: 0 | **Suggestions**: 0 (nothing was reviewed)

Codex (codex-cli 0.156.1) was started twice in parallel at 13:25:36 through `_cli_review.sh codex` (cross_model_review.sh cannot take a path-limited diff). Prompt 1: title, URL and `git diff origin/jazzy...HEAD` limited to 65 production files (no tests, Markdown, `.agent/`, `demo.perspective`), 818,778 characters. Prompt 2: the same header with the 54 changed test files, 784,122 characters. No plan context and no earlier review material in either. Both exited 1 within 15 s with no review. Codex's error text: "You've hit your usage limit. Upgrade to Pro (https://chatgpt.com/explore/pro), visit https://chatgpt.com/codex/settings/usage to purchase more credits or try again at 2:25 PM." (the tests run reported it as "Error running remote compact task: You've hit your usage limit ..."). No other reader was substituted. This pull request has no cold read yet.

### Findings
- [ ] Cold read did not run: Codex usage limit, retry after 14:25 -05:00

## Local Review
**Status**: complete
**When**: 2026-12-02 14:33 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Verdict**: changes-requested

**PR**: #125 at `562012a` (code head `8fe4171`; no code change since)
**Depth**: Deep (reason: cold read, cross-model only: codex, per handoff); 31,413 changed lines, 129 files. The diff exceeds Codex's prompt limit, so it was split into two cold prompts (title, URL and diff only, nothing from earlier reviews), run by the host through `_cli_review.sh codex` after the 13:25 usage-limit failure: (1) production, `git diff origin/jazzy...HEAD` for 65 files, 818,778 characters; (2) the 54 changed test files, 784,122 characters. Not given to Codex: Markdown, `.agent/` records and `marine_simulation/config/demo.perspective` (10 files, about 325 KB of diff).
**Must-fix**: 5 | **Suggestions**: 1 (Codex's ratings, kept; the lead judges all six real)

Each finding below gives Codex's rating, the lead's judgment after reading the code at the cited line, whether the Integrated Review @ `8fe4171` already records it, and the code path (single-boat simulator, demo only, or both). Whether a real finding is fixed here or stays a follow-up is for triage and the owner (standing direction: no big changes during the port; a defect left alone becomes an issue draft).

### Findings
- [x] (must-fix; lead: real) Map overrides (`mbes_grid_file`, `costmap_min_depth`, `costmap_margin`, `charted_objects`) passed as extra `name:=value` arguments reach only `spec.groups['boats']`, not `nav_map`; confirmed at lines 490-491. Already recorded: S3, follow-up draft **I3**. Path: demo only. — `marine_simulation/scripts/demo_manager.py:490` (deferred: deferred by the owner 2026-12-02 to follow-up issue draft I3)
- [x] (must-fix; lead: real) `cast_swath` keeps the last of a fixed number of fixed-point iterates with no residual check, so an unconverged range is published; Codex reproduced 2.32 m off the bottom at 10 m depth, 20 % slope, 75-degree beam, consistent with I1's own reproduction. Already recorded: S4, follow-up draft **I1**. Path: both (worst at the demo's 75-degree beams; single-boat default 60-degree outer beams much less affected). — `mbes_sim/mbes_sim/swath.py:297` (deferred: deferred by the owner 2026-12-02 to follow-up issue draft I1)
- [x] (must-fix; lead: real) The body-frame velocity is computed with `enu_to_body(..., 0.0, yaw, pitch, roll)` and the body-Z component is discarded (`forward, left, _`), so the published x/y are not recoverable as horizontal velocity under pitch or roll. Already recorded: "body-frame nav velocity drops its z component", follow-up draft **I2** (check what the real boats publish in z first). Path: both. — `asv_sim/asv_sim/sim_platform.py:404` (deferred: deferred by the owner 2026-12-02 to follow-up issue draft I2)
- [x] (must-fix; lead: real) `reap()` rescans with `[p for p in find(tag) if p in remaining]`, so a tagged process that appears after the first scan is never signalled and the reaper can report done while it lives. Already recorded: "the reaper misses tagged children forked after its first scan", follow-up draft **I4**. Path: demo only (`launch_manager_proto` is used only by the demo manager). — `launch_manager_proto/launch_manager_proto/reaper.py:89` (deferred: deferred by the owner 2026-12-02 to follow-up issue draft I4)
- [x] (must-fix; lead: real, narrow window) The fake recorder writes the `hup=` readiness marker before installing its SIGINT/SIGTERM handlers; `_start()` returns on that marker and the test signals at once, so a descheduled fake recorder can die on default SIGINT and the test flakes. Test-only; the fix is to write the marker after both handlers. New (not in the Integrated Review or drafts I1 to I4). Path: demo only (tests `scripts/demo_record.py`). — `marine_simulation/test/test_demo_record.py:476`
- [x] (suggestion; lead: real) The real-process recorder tests have no unconditional cleanup (fixture teardown or `try/finally`), so a failed assertion or `communicate()` timeout can leave the supervisor or the detached fake recorder running. Test-only. New. Path: demo only. — `marine_simulation/test/test_demo_record.py:520`

Summary: four of Codex's six findings are already in the Integrated Review's follow-up drafts (I1, I2, I3, I4) and were deferred there by the owner's directions; the two new ones are test-only, in the demo recorder's tests. Codex did not see the Markdown, `.agent/` or `demo.perspective` changes.

## Implementation
**Status**: complete
**When**: 2026-12-02 14:46 -05:00
**By**: Claude Code Agent (claude-opus-5-5)

**PR**: #125 at `ea56436`
**Addressed**: Local Review at `562012a` (2026-12-02 14:33 -05:00)
**Commits**: a4a5b76, ea56436

### Actions
- [x] Fake recorder now installs its SIGINT/SIGTERM handlers before writing the `hup=` readiness marker (a4a5b76) — `marine_simulation/test/test_demo_record.py:476`
- [x] Real-process tests get unconditional cleanup: the `fake_ros2` fixture yields a `started` list that `_start` appends each supervisor to; its teardown kills (process group, SIGKILL) and reaps any supervisor still running, then kills the fake recorder by the `pid=` it now logs on its `started` line. The tests' own assertions, including the killed-supervisor test's check that the recorder closes on its own, run before teardown and are unchanged (ea56436) — `marine_simulation/test/test_demo_record.py:488-520`
- [x] Map overrides reach only the boats group, not `nav_map` — `marine_simulation/scripts/demo_manager.py:490` (deferred: deferred by the owner 2026-12-02 to follow-up issue draft I3)
- [x] `cast_swath` publishes an unconverged range — `mbes_sim/mbes_sim/swath.py:297` (deferred: deferred by the owner 2026-12-02 to follow-up issue draft I1)
- [x] Body-frame nav velocity drops its z component — `asv_sim/asv_sim/sim_platform.py:404` (deferred: deferred by the owner 2026-12-02 to follow-up issue draft I2)
- [x] Reaper misses tagged children forked after its first scan — `launch_manager_proto/launch_manager_proto/reaper.py:89` (deferred: deferred by the owner 2026-12-02 to follow-up issue draft I4)

### Checks
- `test_demo_record.py` only, headless (`QT_QPA_PLATFORM=offscreen ROS_DOMAIN_ID=88 timeout -k 10 240`), three runs in a row: 48 passed (5.17 s), 48 passed (5.38 s), 48 passed (5.25 s). No supervisor or fake recorder process left afterwards (`ps`).
- `flake8` on the file: 0 findings before, 0 after.
- Full test suite not run (owner's instruction); left to the host.

## Checkpoint
**Status**: complete
**When**: 2026-12-02 14:52 -05:00
**By**: Claude Code Agent (claude-fable-5-2)
**Decided-by**: owner
**After**: merge
**Decision**: merge

At the findings question the owner answered "go with your recomendations": fix the two test-only findings of the Codex cold read here (`a4a5b76`, `ea56436`), defer the other four to the follow-up drafts I1 to I4. Asked then whether to merge now, and told that the demo's `--nav` will not start until navigation field import part 4 is on `jazzy` and that the two fix commits have had no review round, he answered: "merge the sim import".
