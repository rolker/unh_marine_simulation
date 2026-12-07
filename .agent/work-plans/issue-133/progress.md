---
issue: 133
---

# Issue #133 — Move the sim start script into marine_simulation as simulator.bash (a stopgap until the sim runs on every middleware)

## Issue Review
**Status**: complete
**When**: 2026-12-07 11:22 -05:00
**By**: Claude Code Agent (claude-sonnet-5-5)

**Issue**: #133

### Scope Assessment

**Well-scoped?** Yes. One move of two scripts plus about 360 lines of their tests (test_launch_and_config.py, from the "sim's scripts" section to the stub-ros2 signal tests), one exec_depend, a header and a README note. One PR in this repository.
**Right repo?** Yes. The scripts only wrap `simulator_launch.py`, which lives here. Two things stay in ben_project11 and need their own PR (the owner opens issues for other repositories): (a) deleting `scripts/start_ben_sim.bash`, `scripts/ben_sim_env.bash`, their `install(PROGRAMS)` line in CMakeLists.txt, the package.xml comment and the README sections; (b) `launch/ben_core_launch.py`, whose RMW warning text (lines 79 and 88) tells users to run `ros2 run ben_project11 start_ben_sim.bash`. The warning function and its tests (the "RMW warning of ben_core_launch.py" block) stay there, since the issue says only the script tests move; the strings should name `ros2 run marine_simulation simulator.bash` instead.
**Serves**: none written down for this project (no goals or design document consulted); in effect the ben-sim-first goal, with the stopgap script kept next to the launch file it wraps.
**Design picture?** No change.
**Dependencies**: ordering between the two PRs. Merge this one first, then the ben_project11 removal and warning-text change, so no commit leaves the warning pointing at a script that does not exist. ben_project11 is already an exec_depend here; the new `rmw_cyclonedds_cpp` exec_depend is the only addition. The script's join line uses `ros2 pkg prefix ben_project11` and must change to `marine_simulation`.

### Principle Alignment

| Principle | Status | Notes |
|---|---|---|
| Put each thing at the level it applies to | OK | The sim starter moves from a boat package to the simulation package. |
| Only what's needed | OK | Moved as is; making the script unnecessary is explicitly out of scope. |
| Keep one current design | OK | No design change. The header and README must state the stopgap and its reasons, so the crutch is recorded where users look. |
| Cross-repository change | Watch | Removal from ben_project11 and the warning-text change are another repository's PR; until then both copies exist. Do not edit ben_project11 here. |

### ADR Applicability

| ADR | Triggered | Notes |
|---|---|---|
| ADR-0013 (progress timeline) | Yes | Work-plan and progress entries as usual. |
| Others | No | No workspace infrastructure touched. |

### Consequences

- Rename internal names: `ME=start_ben_sim` (temp-dir prefix, log prefix), the `ben_sim_env:` messages, `BEN_SIM_CYCLONEDDS_URI` and the "Keep in step with" comments. Decide whether to keep or rename the variable; the tests must follow.
- The old tests read the installed prefix (`PREFIX / 'lib' / PACKAGE / name`); marine_simulation's tests mostly read the source tree. The moved tests need the install prefix or a path to `scripts/`, plus an `ament_add_pytest_test` entry. They use a stub `ros2` on PATH and signal timing (waits of up to 10 s), so check they are stable under ctest.
- CMakeLists.txt: add both scripts to `install(PROGRAMS ... DESTINATION lib/${PROJECT_NAME})`; `simulator_env.bash` must keep its refuse-to-run-unsourced check. package.xml: add `rmw_cyclonedds_cpp`.
- Keep the run line `ros2 launch marine_simulation simulator_launch.py "$@"` and the exit codes (2 for a missing package, 130/143/129 on signals).

### Recommendations

- Move the scripts byte-for-byte first (rename only), run the moved tests, then edit names and the header, so the "same arguments, signal handling and exit codes" claim is checked by the unchanged tests.
- Write the header's stopgap paragraph with the three reasons from the issue (Fast DDS Nav2 stall, ben_project11#35 and unh_marine_navigation#131; rmw_zenoh 0.14.2 chart grids, s57_tools#70; Cyclone loopback results) and the exit condition (remove when the sim runs reliably on every middleware), and add the same note to the package README.
- Hand off a note for the owner to open the ben_project11 issue and PR (script and test removal, README, CMake, package.xml, and the `ben_core_launch.py` warning text), to merge after this PR.
- Do not build or run anything under ~/project11/rolling during this work; test with the worktree's test.sh and a stub ros2 only.

### Actions
- [ ] Move the scripts byte-for-byte first (rename only), run the moved tests, then edit names and the header, so the "same arguments, signal handling and exit codes" claim is checked by the unchanged tests.
- [ ] Write the header's stopgap paragraph with the three reasons from the issue (Fast DDS Nav2 stall, ben_project11#35 and unh_marine_navigation#131; rmw_zenoh 0.14.2 chart grids, s57_tools#70; Cyclone loopback results) and the exit condition (remove when the sim runs reliably on every middleware), and add the same note to the package README.
- [ ] Hand off a note for the owner to open the ben_project11 issue and PR (script and test removal, README, CMake, package.xml, and the ben_core_launch.py warning text), to merge after this PR.
- [ ] Do not build or run anything under ~/project11/rolling during this work; test with the worktree's test.sh and a stub ros2 only.

## Checkpoint
**Status**: complete
**When**: 2026-12-07 11:23 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: owner
**After**: issue-actions
**Decision**: proceed

Owner chose "Accept, plan next" for the four Actions (F1 unchanged move then rename, F2 stopgap header and README, F3 separate ben_project11 issue and PR merged after this one, F4 nothing built or run under ~/project11/rolling). He also chose to open the ben_project11 companion issue now.

## Plan Authored
**Status**: complete
**When**: 2026-12-07 11:45 -05:00
**By**: Claude Code Agent (claude-sonnet-5-5)
**Plan**: `.agent/work-plans/issue-133/plan.md` at `8419f4c`

Seven steps: byte-for-byte copy of the scripts and their tests, wire CMake/package.xml and run the unchanged tests, then rename inside, write the stopgap header and README, verify with build.sh/test.sh at explicit job counts, and hand off the ben_project11#39 removal list. Nothing under ~/project11/rolling is touched. Open: renaming BEN_SIM_CYCLONEDDS_URI; test path convention (source tree).
