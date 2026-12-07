# Plan: Move the sim start script into marine_simulation as simulator.bash (a stopgap until the sim runs on every middleware)

## Issue

https://github.com/rolker/unh_marine_simulation/issues/133

## Context

`start_ben_sim.bash` and `ben_sim_env.bash` (ben_project11, merged 2026-12-04) set up Cyclone on loopback and run `ros2 launch marine_simulation simulator_launch.py "$@"`. They belong next to that launch file. The tests are lines 450-~820 of ben_project11's `test/test_launch_and_config.py` (the "sim's scripts" section through the signal tests); the RMW-warning tests after them stay in ben_project11. This PR touches only this repository; ben_project11 removal is rolker/ben_project11#39, merged after this PR. Nothing is built, run or edited under ~/project11/rolling; sources are copied with `git -C ~/project11/rolling/platforms/src/ben_project11 show origin/rolling:<path>`.

## Approach

1. **Byte-for-byte copy** — `git show origin/rolling:scripts/start_ben_sim.bash` to `marine_simulation/scripts/simulator.bash`, `ben_sim_env.bash` to `scripts/simulator_env.bash` (chmod +x on both), and lines 450-~820 of the test file to `marine_simulation/test/test_simulator_scripts.py` with only the minimum edits to import: its own header/imports (ast, os, pathlib, signal, subprocess, sys, time, ET, pytest only as used), script paths pointing at the new names. Drop the unused `PREFIX`/`PACKAGE` globals. Test paths: read `scripts/` in the source tree (`Path(__file__).parent.parent / 'scripts'`, as the package's other script tests do), not an install prefix.
2. **Wire it** — CMakeLists.txt: add both scripts to `install(PROGRAMS ...)`, and `ament_add_pytest_test(test_simulator_scripts test/test_simulator_scripts.py TIMEOUT 120)` (signal tests wait up to 10 s each; the default 60 s may be short). Add one test that CMakeLists installs both names (so `ros2 run marine_simulation simulator.bash` works). package.xml: `<exec_depend>rmw_cyclonedds_cpp</exec_depend>`.
3. **Run the moved tests with only the rename applied** (`../test.sh`, explicit job count, e.g. `-j 4` / `--parallel 4`) to show "same arguments, signal handling and exit codes" holds. Commit this as its own commit (move).
4. **Rename inside** — `ME=simulator`, temp-dir prefix `simulator.XXXXXX`, messages `simulator_env:`; `BEN_SIM_CYCLONEDDS_URI` becomes `SIM_CYCLONEDDS_URI`; "Keep in step with" comments name the new files; the join line uses `ros2 pkg prefix marine_simulation` and `lib/marine_simulation/simulator_env.bash`; the missing-package check, exit code 2 and the run line are unchanged. Tests follow the renames (messages, join line, temp dir name, the `ben_project11` strings in the stub). Commit separately.
5. **Header and README** — replace the "Why Cyclone" paragraph with a "Stopgap" paragraph: a crutch until the sim runs reliably on every middleware, if that is practical; remove it then. Reasons: Fast DDS Nav2 bringup stalls (0 of 10, ben_project11#35; BT navigator abort, unh_marine_navigation#131); rmw_zenoh 0.14.2 chart grids lost under load (s57_tools#70); Cyclone loopback 30 of 30 bringups (#35), 10 of 10 line runs (#36). Drop the sentence about ben_core_launch.py's warning naming the script (that is ben_project11's). Add a README section "Starting the ben sim (stopgap)" with the run line, the join line, and the same note; update the README's mention of `.agents/README.md` only if it conflicts (none expected).
6. **Verify** — `../build.sh` and `../test.sh` for marine_simulation with explicit job counts, run the new test file alone three times to check timing stability under ctest, `bash -n` both scripts, `pre-commit`/lint (ament_lint_auto, flake8 on the test) clean. No launch of the simulator, no colcon in ~/project11/rolling.
7. **Hand-off** — in the final report/PR description list for ben_project11#39: delete `scripts/start_ben_sim.bash`, `scripts/ben_sim_env.bash`, the CMake install line, package.xml comment, README sections, the script tests (lines 450-~820), and change the `ben_core_launch.py` warning text (lines 79, 88) and its test assertions (`'start_ben_sim.bash' in message`) to `ros2 run marine_simulation simulator.bash`. Merge order: this PR first.

## Files to Change

| File | Change |
|------|--------|
| `marine_simulation/scripts/simulator.bash` | new (moved, renamed, header with stopgap note) |
| `marine_simulation/scripts/simulator_env.bash` | new (moved, renamed) |
| `marine_simulation/test/test_simulator_scripts.py` | new (moved tests, source-tree paths) |
| `marine_simulation/CMakeLists.txt` | install both scripts, add pytest entry with TIMEOUT |
| `marine_simulation/package.xml` | exec_depend rmw_cyclonedds_cpp |
| `marine_simulation/README.md` | stopgap section |

## Prior Art

The scripts and tests already exist and are moved, not redesigned. Test-path convention taken from this package's other script tests (source tree). Install-prefix lookup from the old tests rejected: it needs a build first and ties the tests to colcon.

## Serves

Ben sim on Rolling first (owner's goal 1); the 4-boat multi-agent sim can reuse the script later. Project goals/design document: none consulted.

## Design Picture

No change to the design picture; the project keeps no design document that covers this.

## Principles Self-Check

| Principle | Consideration |
|---|---|
| Put each thing at the level it applies to | Sim starter moves from a boat package to the simulation package |
| Only what's needed | Moved as is; no attempt to remove the need for it |
| Keep one current design | Stopgap and exit condition recorded in header and README |
| Cross-repository change | ben_project11 untouched here; separate PR after this one |

## ADR Compliance

| ADR | Triggered | How addressed |
|---|---|---|
| ADR-0013 | Yes | plan and progress entries |
| Others | No | no workspace infrastructure touched |

## Consequences

| If we change... | Also update... | Included in plan? |
|---|---|---|
| Script names | ben_core_launch.py warning text and tests | No: ben_project11#39 |
| Script copies | ben_project11 copies deleted | No: ben_project11#39, until then both exist |
| New exec_depend | package.xml | Yes |

## Open Questions

- Rename `BEN_SIM_CYCLONEDDS_URI` to `SIM_CYCLONEDDS_URI`? Plan says yes (it is a script-local variable, not exported); say so if anything outside reads it.
- The test file keeps the ben_project11 `PREFIX` pattern only if the owner wants installed-file checks; plan uses source tree plus a CMake text check.

## Estimated Scope

Single PR in this repository.
