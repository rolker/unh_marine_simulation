# Plan: Field import: unh_marine_simulation (2026-10-26), simulator fixes and capabilities, launch manager hardening, and the Ocean Discovery Day demo package

## Issue

https://github.com/rolker/unh_marine_simulation/issues/124

## Context

The field server's `jazzy` (`git@gitcloud:field/unh_marine_simulation.git`, tip `404d105`) holds work GitHub's `jazzy` (`e699a42`) lacks. The owner's decision, settled: one pull request to `jazzy`, a real merge (`git merge --no-ff` of the field tip) so the field commit hashes survive, reviewed as a whole. Defects found get small follow-up commits on top, one fix per commit; larger points become issues whose text the owner approves. No refactoring or improvement of field code. The `.agent/work-plans/issue-124/` records are carried in the pull request.

Counts re-derived on the real refs (scratch bare clone; field tip fetched read-only):

| Item | Issue says | Checked |
|---|---|---|
| Field tip | `404d105` | `404d1056e46f79a30914d901db9fe3e2d443892a` |
| GitHub `jazzy` | n/a | `e699a42` (the worktree's `origin/jazzy`) |
| Merge base | n/a | `423ff56` (GitHub has 11 commits since it) |
| Commits to import | 156 (145 + 11 merges) | 156 (145 non-merge + 11 merges), matches |
| Files / lines of the merge result against GitHub `jazzy` | 127, +29,400 -1,120 | 127 files, +29,400 -1,120 (57 added, 70 modified), matches. A plain two-tip diff reads 132 files +29,409 -1,409 because it also undoes GitHub's own 11 commits; do not quote that. |
| Clean merge | clean | `git merge-tree --write-tree` exits 0, tree `22869ce`; no conflicts. The GitHub `platform.py` to `sim_platform.py` rename is followed by the merge. |

Where the lines are: `marine_simulation` tests and scripts dominate (demo package about 24,000 lines); `asv_sim` 16 new test files; `launch_manager_proto` 8 test files, `reaper.py`; `mbes_sim` `swath.py` and a node test; `asv_helm` `throttle_floor.hpp` and a test. Largest tracked non-code files are already on GitHub (`mbes_sim/data/US5NH02M.tiff` 69 MB, two ENC `.000` files); the merge adds no binary of that size. No other generated or vendored file was seen in the added list.

## Approach

Implement runs in the package worktree (`feature/issue-124`, based on `jazzy`).

1. **Fetch and merge by hash.** `git fetch git@gitcloud:field/unh_marine_simulation.git '+refs/heads/jazzy:refs/field-import/jazzy'`; confirm `git rev-parse refs/field-import/jazzy` is `404d1056e46f79a30914d901db9fe3e2d443892a` (stop and ask if not); `git merge --no-ff 404d1056e46f79a30914d901db9fe3e2d443892a` with a message naming the issue; check `git rev-list --count origin/jazzy..HEAD^2` is 156 and the tree equals `22869ce` plus the carried `.agent/work-plans/issue-124/` files; then `git update-ref -d refs/field-import/jazzy`. Do not push.
2. **Repair the two field tests that import `asv_sim.platform`**, one commit: `asv_sim/test/test_body_velocity.py:5` and `asv_sim/test/test_sideslip.py:24-25` use `asv_sim.sim_platform`. A grep of the merged tree finds no other import; the docstring in `marine_simulation/scripts/demo_boat_keeper.py:38` names `asv_sim.platform.Platform.reset_callback` and goes in the same commit as a comment-only fix (decision for the owner if he prefers it left: it is a comment). Checked on Rolling: both files then pass (58 passed with the repair, scratch tree).
3. **Review per package, read-only first**, in this order: `asv_sim`, `mbes_sim`, `asv_helm`, `launch_manager_proto`, `marine_simulation`. For each: read the diff, confirm each new opt-in parameter is declared and documented in that package's README (all five READMEs and `marine_simulation/doc/ocean_discovery_day_2026.md` were changed by the field commits; the check is per parameter, not per file), and confirm defaults leave existing behaviour unchanged. A gap that is a sentence is a small commit; a larger one is an issue text for the owner.
4. **The owner's two decisions** (below): do nothing to the code until he chooses; then apply as one follow-up commit each.
5. **Rolling build and the checks in the next section.** Report them as Rolling results, never as Jazzy.
6. **Write the pull request body** (section "Pull request body for the Jazzy agent"), targeting `jazzy`, with the merge ordering and a list of the follow-up commits.
7. **Record** a progress entry; no push (the host pushes).

## What can honestly be checked here (Ubuntu 26.04, ROS 2 Rolling only)

Reading, Python syntax, and Python unit tests that do not need Jazzy. Already tried on the merged tree in a scratch checkout (Rolling, after building `asv_sim_msgs` and `mbes_sim`):

- `python3 -m compileall` over the five packages: passes.
- `asv_sim/test`: 543 passed, 2 skipped, 3 failed. The failures: `test_flake8` and `test_pep257` (these also fail on GitHub `jazzy` as it is, with Rolling's linter versions, so not caused by the import) and `test_tide_integration` (a launch test, "Launch stopped before the active tests finished"; cause not determined here; the Jazzy agent runs it).
- `mbes_sim` node and swath tests: 39 passed.
- `launch_manager_proto/test`: `test_copyright` fails (linter-style, not triaged); the rest was not completed here.
- `marine_simulation` tests: a subset ran, 178 passed, 11 failed because the package is not installed in the scratch tree (resource lookup), not a code finding; the full suite and the launch tests need the dependent packages and are for the Jazzy agent.
- `asv_helm` is C++ (`throttle_floor.hpp`, `test_throttle_floor.cpp`): not built here yet; implement builds it in the package worktree (`build.sh`) as a Rolling result if the dependencies resolve.
- The final repaired tree gets the same set re-run in the package worktree through its `env.sh`, `build.sh`, `test.sh`, using `--parallel-workers 4` or `-j 4`.

Not checkable here: any Jazzy build or test, the demo launch, Gazebo/RViz/camp behaviour, CMake against Jazzy's package versions, the dependent packages at their post-import versions.

## Do the three defect fixes have a test that fails without them?

Checked by reverting the fix's source in the merged scratch tree and running the field's tests (Rolling):

| Fix | Test | Result without the fix |
|---|---|---|
| `34b217e` intertidal silence (`mbes_sim`) | `test_mbes_sim_node.py::test_ground_above_low_water_pings_when_the_tide_covers_it` | Fails. Good. |
| `2787c8d` reversed prop (`asv_sim`) | `test_prop_reverse.py` | 6 of 11 fail (including `test_coasting_astern_is_slowed_not_pushed`). Good. |
| `04aa7bd` nav velocity in body axes (`asv_sim`) | `test_body_velocity.py` | Tests only the new helper `enu_to_body`; it cannot fail "without the fix" because the helper arrives with the fix, and it asserts nothing about what `Platform` publishes. The test that does is `test_sideslip.py::test_the_body_velocity_shows_a_skid_as_sway` (a later commit): with the publish lines reverted it fails (57 pass, 1 fails), with them it passes. So the coverage exists, but only once the `sim_platform` import in `test_sideslip.py` is repaired (step 2), which makes step 2 a precondition for the fix being tested at all. |

## Owner's decisions at the pull request (presented, not decided)

**1. `demo_costmap.py`** (650 lines; `marine_simulation/marine_simulation/demo_costmap.py`, test `test_demo_costmap.py`). A generated nav2 map and costmap from the truth grid. The demo's own report recommends replacing it with `s57_grids` and `s57_layer`.
- Risk if it comes in: carries code its authors mean to retire, and any later replacement must remove it from many places. It also adds `nav2_map_server` and gdal/numpy to the demo's runtime.
- Risk if it stays out: it is not isolated. It is imported by `demo_nav.py`, `depth_contour.py`, `survey_sections.py`, `scripts/demo_watchdog.py`, `launch/demo_nav_map_launch.py`, `launch/demo_boats_launch.py`, named in `config/demo_params.yaml`, `CMakeLists.txt` (`ament_add_pytest_test(test_demo_costmap ...)`), and in five other test files. Removing it means removing or rewiring the nav-map launch, the watchdog's and survey sections' clearance use, and the tests that cover them, which is a large change to field code, against the "no refactoring" rule.
- How applied: kept = nothing to do. Dropped = one follow-up commit that deletes `demo_costmap.py` and its test and the `CMakeLists.txt` line and cuts the dependants; because of the reach, the plan's recommendation is that "drop" be an issue plus a later commit, and this pull request keep the module, but the owner decides. A smaller choice also exists: keep the module and only turn the demo's use off by default in `config/demo_params.yaml`, one commit, if a default is the worry.

**2. `clean_shared_memory`** (`demo_support.py:1153`, called unconditionally at `scripts/demo_manager.py:527` just before the groups start; three tests). It runs `fastdds shm clean` and unlinks any regular, empty `/dev/shm/fastrtps_*` file older than 30 s (not the `_el`/`_sl` lock files), whoever started the participant.
- Risk if it comes in: another user's or another ROS domain's participant that is mid-creation on a shared host could lose a port file (the 30 s age limits that; `/dev/shm` is sticky here, `drwxrwxrwt`, so a non-root user cannot unlink another user's file, but root can, and same-user other demos can). It is silent unless the demo is run with stderr visible. It guards against a real hang the field saw (2026-10-21, `fastrtps_port7011` of 0 bytes).
- Risk if it stays out: the hang returns on a host where a participant was SIGKILLed; the demo needs the manual `fastdds shm clean` plus removing the empty files.
- How applied: kept = nothing. Dropped = one follow-up commit removing the call at `demo_manager.py:527`, the function and its constants, and its three tests (`test_demo_support.py`, `test_demo_manager.py` monkeypatches). A middle choice: keep the function but run it only with an opt-in flag; one commit adding the argument.

## Pull request body for the Jazzy agent

The body states: base `jazzy`; a real merge, 156 commits (145 plus 11 merges), 127 files +29,400 -1,120, tip `404d105`, clean merge, hashes kept; what was only read versus run (the Rolling results above, labelled Rolling); the follow-up commits; the two owner decisions with the outcome; the merge ordering. The Jazzy agent builds and runs, on 24.04 with Jazzy:

1. Fresh `colcon build` of `asv_sim_msgs`, `asv_sim`, `mbes_sim`, `asv_helm`, `launch_manager_proto`, `marine_simulation` (and the other packages in the repo), `--parallel-workers 4`; note any warning from `asv_helm` (the new header-only `throttle_floor.hpp`).
2. `colcon test` of the same, listing failures and checking each against `jazzy` before the merge (the lint tests `test_flake8`, `test_pep257`, `test_copyright` may already fail there).
3. By name: `asv_sim/test/test_prop_reverse.py` (`2787c8d`), `asv_sim/test/test_body_velocity.py` and `test_sideslip.py` (`04aa7bd`, after the repair), `mbes_sim/test/test_mbes_sim_node.py::test_ground_above_low_water_pings_when_the_tide_covers_it` (`34b217e`), `asv_helm`'s `test_throttle_floor`, and every `launch_manager_proto` test (`test_exit_guard`, `test_reaper`, `test_stuck_tick`, `test_tick_watchdog`, `test_retired_clients`), plus `asv_sim`'s launch test `test_tide_integration` (failed on Rolling here for an undetermined reason).
4. For each of the three fixes, confirm the test fails with the fix reverted (the 04aa7bd one by reverting the two publish lines in `sim_platform.py`).
5. `grep -rn "asv_sim.platform"` finds only intended use.
6. The demo launch (`marine_simulation` demo launch and manager) with navigation, cube_bathymetry, camp and `joy_to_helm` at their post-import versions: every parameter the demo sets exists on the pinned versions; the demo comes up and a boat drives a line. Check that `clean_shared_memory` behaves as the owner decided and is not run in an unexpected place.
7. Merge only after unh_marine_navigation#117, cube_bathymetry#188, camp (rolker/camp#250) and unh_marine_autonomy#439 are on `jazzy`; cube_bathymetry#188 and unh_marine_autonomy#439 already are; camp #250 is in testing; navigation #117 has parts 1 and 2 of 5 on `jazzy`. Whether to merge before navigation's last part is the owner's.

## Files to Change

| File | Change |
|------|--------|
| (merge of 404d105) | 127 files, field work, unchanged |
| `asv_sim/test/test_body_velocity.py`, `asv_sim/test/test_sideslip.py` | import `asv_sim.sim_platform` (follow-up commit) |
| `marine_simulation/scripts/demo_boat_keeper.py` | docstring names `asv_sim.platform`, comment only, same commit |
| README or parameter doc gaps found in step 3 | one small commit each |
| owner's choices | one follow-up commit per choice, as described |
| `.agent/work-plans/issue-124/` | plan and progress, carried |

## Prior Art

Nothing new is built. The merge reuses the field history; the backport pattern follows the earlier import PRs of this repository (for example #123, merged on `jazzy`). Checking the fixes by reverting source against the field's tests is the method used for the table above.

## Serves

None: the project has no registered goals or design document. In plain terms: get field-written simulator fixes and capabilities onto GitHub so the Jazzy and Rolling lines stop diverging.

## Design Picture

No change to the design picture. The project has no design document of its own.

## Principles Self-Check

| Principle | Consideration |
|---|---|
| Verify before claiming | Counts and merge cleanliness re-derived on the real refs; Rolling results labelled as such; Jazzy items listed for the Jazzy agent, not claimed. |
| Test what breaks | Each fix checked for a failing-without test; 04aa7bd's coverage is only in `test_sideslip`, gated on the import repair. |
| A change includes its consequences | Per-parameter README check in step 3; the `platform` import repair; the dependency ordering in the body. |
| Only what's needed | `demo_costmap.py` and `clean_shared_memory` left to the owner with the risk of each. |
| Small steps | One fix per follow-up commit; larger points become issues the owner approves. |
| Leave in a project only what it chose to carry | The progress records are carried, settled. |

## ADR Compliance

| ADR | Triggered | How addressed |
|---|---|---|
| 0013 | Yes | `Plan Authored` entry in `progress.md`. |
| 0019 | Yes | The pull request targets `jazzy`. |
| 0024 | Watch | Package worktree builds against Rolling here; the Jazzy build is the other machine's. `PyQt5` and one `.warn(` call are for the later `jazzy` into `rolling` merge, out of scope (noted only). |

## Consequences

| If we change... | Also update... | Included in plan? |
|---|---|---|
| `asv_sim.platform` to `sim_platform` rename | two field tests and one docstring | Yes (step 2) |
| New opt-in parameters | READMEs and parameter docs | Yes (step 3) |
| Dropping `demo_costmap.py` | launch files, watchdog, survey sections, config, CMake, five other tests | Only if the owner chooses; recommended as a later issue |
| Dropping `clean_shared_memory` | `demo_manager.py`, `demo_support.py`, three tests | Only if the owner chooses |
| Later `jazzy` into `rolling` merge | PyQt5 use, one `.warn(` | No, out of scope |

## Open Questions

- Owner: `demo_costmap.py` in, out, or in but off by default (above).
- Owner: `clean_shared_memory` in, out, or opt-in (above).
- Owner: merge before navigation #117's last part, or after.
- Owner: leave the `asv_sim.platform` docstring in `demo_boat_keeper.py` or fix it with the tests.

## Estimated Scope

Single pull request: the merge plus a handful of small follow-up commits.
