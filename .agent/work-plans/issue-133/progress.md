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

## Plan Review
**Status**: complete
**When**: 2026-12-07 11:26 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Verdict**: ready

**Issue**: #133 — Move the sim start script into marine_simulation as simulator.bash (a stopgap until the sim runs on every middleware)
**Plan**: `.agent/work-plans/issue-133/plan.md` at `8419f4c`
**Branch**: `feature/issue-133`

### Evaluation

| Dimension | Verdict | Notes |
|---|---|---|
| Scope | Good | Two scripts, one test file, CMakeLists, package.xml, README in one package. One PR. |
| Issue alignment | Good | Covers all four "Done when" items for this repository (ben_project11 removal is ben_project11#39) and all four accepted Issue Review actions: unchanged move then rename (steps 1-4), stopgap header and README (step 5), hand-off (step 7), nothing under ~/project11/rolling (Context, step 6). Serves: "Ben sim on Rolling first (owner's goal 1); the 4-boat multi-agent sim can reuse the script later. Project goals/design document: none consulted." No project goals document, so not flagged. |
| File targeting | Good | Checked against the sources at ben_project11 origin/rolling: the script section is lines 450-819 of test_launch_and_config.py; the RMW-warning tests start at 820 and stay. Test path convention matches this package (`test_install_demo_shortcut.py` reads `parents[1] / 'scripts'`). |
| Consequences | Needs work | The hand-off list for ben_project11#39 names ben_core_launch.py lines 79 and 88 only; lines 69, 73 (docstring) and 166 (comment) also name start_ben_sim.bash (finding 4). |
| Principle alignment | Needs work | Test what breaks: the renamed join line (`ros2 pkg prefix marine_simulation`, `lib/marine_simulation/simulator_env.bash`) has no test, old or planned (finding 2). Behaviour preservation is otherwise well protected by running the unchanged tests before the rename. |
| ADR compliance | Good | ADR-0013 only; no workspace infrastructure touched. |
| ROS conventions | Needs work | marine_simulation runs ament_lint_common (copyright, flake8, pep257), which ben_project11's test file was never held to (finding 1). Install to lib/marine_simulation and `ros2 run` use are standard. |

### Findings

1. **[ROS conventions]** — The new `test/test_simulator_scripts.py` needs this package's BSD copyright header (as in `test/test_run_demo.py`) and the D213 docstring style `.agents/README.md` asks of new files; the source file has neither. marine_simulation's lint already fails on older launch files (`.agents/README.md` line 161), so step 6's "lint clean" should read "no lint failures in the new or changed files". Do not carry the old file's autouse `this_install_first` fixture: it reads the dropped `PREFIX`.
2. **[Principle alignment: test what breaks]** — No test checks the join line the script prints, and step 4 changes it (package and file name). Add an assertion to the moved `runs_the_launch_on_cyclone` test that stdout carries `other shells join with: source "<prefix>/lib/marine_simulation/simulator_env.bash"` (the stub answers `pkg prefix` with `$STUB_DIR/prefix`). Step 4 also says the tests follow "the `ben_project11` strings in the stub": the stub has none; nothing to change there.
3. **[Issue alignment]** — In this repository a bare `#35` or `#36` names an unh_marine_simulation issue. The stopgap paragraph (step 5 writes "(#35)", "(#36)") and the README must qualify them: ben_project11#35, ben_project11#36, as the old header does.
4. **[Consequences]** — Extend the step 7 hand-off for ben_project11#39 with ben_core_launch.py lines 69 and 73 (the `rmw_warning` docstring) and 166 (comment), besides the warning text at 79 and 88 and the test assertions.
5. **[Principle alignment]** — Given that the owner confirmed the current script works live, make the behaviour check explicit in the PR: a `diff` of `simulator.bash` against `git show origin/rolling:scripts/start_ben_sim.bash` (and the env file likewise) showing only the renames listed in step 4 and the header. Cheap, and it shows reviewers the code body is untouched.
6. **[Open question, answered]** — Renaming `BEN_SIM_CYCLONEDDS_URI` is safe: it is script-local, not exported, and nothing in ben_project11 (launch, tests, README) or elsewhere under ~/project11/rolling reads it. The header comment that names it must follow.
7. **[Verify]** — Run build.sh first with a counted `--parallel-workers N`; test.sh builds without a job count when there is no install directory, then pass `--packages-select marine_simulation` and a counted job flag to test.sh.

### Summary

A sound, minimal move plan whose order (unchanged tests first, then rename) protects the behaviour the owner confirmed live. The findings are small and can be handled during implementation: lint header for the new test file, a test for the renamed join line, qualified cross-repository references, and a fuller hand-off list.

### Recommended Actions

- [ ] Give test_simulator_scripts.py the package's copyright header and D213 docstrings; drop the `this_install_first` fixture; judge lint by the new and changed files.
- [ ] Add a stdout assertion for the join line (`lib/marine_simulation/simulator_env.bash`).
- [ ] Write ben_project11#35 / ben_project11#36 in the header and README, not bare numbers.
- [ ] Add ben_core_launch.py lines 69, 73 and 166 to the ben_project11#39 hand-off.
- [ ] Show, in the PR, the diff of each new script against its origin/rolling source, limited to the step 4 renames and the header.
- [ ] Run build.sh before test.sh, both with counted job flags, test.sh with `--packages-select marine_simulation`.

## Checkpoint
**Status**: complete
**When**: 2026-12-07 11:28 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: owner
**After**: plan
**Decision**: proceed

Owner chose "Approve, implement": the plan at 8419f4c with the Plan Review's F1-F7 folded in during implementation (lint on new/changed files only, a join-line test, ben_project11#35/#36 references, ben_core_launch.py lines 69/73/166 to ben_project11#39, a script diff in the PR, the SIM_CYCLONEDDS_URI rename, build before test with counted jobs).

## Implementation
**Status**: complete
**When**: 2026-12-07 11:34 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Branch**: feature/issue-133 at `b935546`

- `4a6513f` move unchanged: `scripts/start_ben_sim.bash` and `scripts/ben_sim_env.bash` (ben_project11 origin/rolling) copied byte for byte as `marine_simulation/scripts/simulator.bash` and `simulator_env.bash`; test lines 450-819 moved to `test/test_simulator_scripts.py` (BSD header, D213 module docstring, scripts read from the source tree, no PREFIX/fixture); CMakeLists installs both and adds the pytest entry (TIMEOUT 120); package.xml exec_depend `rmw_cyclonedds_cpp`. New tests: CMakeLists installs both names; the printed join line (F2). The unchanged tests passed against the unchanged scripts.
- `8cc28aa` renames: `ME=simulator`, temp dir `simulator.XXXXXX`, `simulator_env:` messages, `BEN_SIM_CYCLONEDDS_URI` -> `SIM_CYCLONEDDS_URI` (F6), `__ben_sim_uri` -> `__simulator_uri`, join line `$(ros2 pkg prefix marine_simulation)/lib/marine_simulation/simulator_env.bash`, "Keep in step with" and usage comments; tests follow, join-line test now checks `lib/marine_simulation/simulator_env.bash`.
- `b935546` header "Stopgap" paragraph (three reasons with ben_project11#35, ben_project11#36, rolker/unh_marine_navigation#131, rolker/s57_tools#70; exit condition), ben_core_launch.py warning sentence dropped; README section "Starting the ben sim (stopgap)".
- F5: diff of each script against its origin/rolling source is only the renames above and the header (46 changed lines in simulator.bash, all renames or header).

Tests (2 workers; nothing built or run under ~/project11/rolling, no simulator launched):
- `./build.sh --packages-select marine_simulation --parallel-workers 2`: `Summary: 1 package finished`
- `./test.sh --packages-select marine_simulation --parallel-workers 2` (after the move and again at b935546): `Summary: 1894 tests, 0 errors, 0 failures, 17 skipped`; copyright, flake8, pep257 and the other linters pass.
- `./test.sh --packages-select marine_simulation --parallel-workers 2 --ctest-args -R test_simulator_scripts`, three runs: Passed in 1.84 s, 1.78 s, 1.81 s.

Left for ben_project11#39 (F4): delete the two scripts, their install line, package.xml comment, README sections and test lines 450-819; change ben_core_launch.py lines 69, 73, 79, 88 and 166 and the `'start_ben_sim.bash' in message` test assertions to `ros2 run marine_simulation simulator.bash`. Merge this PR first.

## Local Review (Pre-Push)
**Status**: complete
**When**: 2026-12-07 11:40 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Verdict**: approved

**Branch**: feature/issue-133 at `fe8eaaa`
**Base**: origin/rolling
**Depth**: Standard (reason: 6 package files, ~790 lines, new executable scripts and tests)
**Must-fix**: 0 | **Suggestions**: 4
**Round**: 1 | **Ship**: recommended — no must-fix findings; remaining suggestions can be applied or tracked

Equivalence check (the owner's key question): `diff` of `simulator.bash` against ben_project11 origin/rolling (`028da44`) `scripts/start_ben_sim.bash`, and of `simulator_env.bash` against `scripts/ben_sim_env.bash`, shows only names (`ME`, message prefixes, `SIM_CYCLONEDDS_URI`/`__simulator_uri`, mktemp template, join-line package and path) and header comments. The CycloneDDS URI, package checks, RMW/discovery settings, traps, marker, wait loop, exit codes and `exec ros2 launch marine_simulation simulator_launch.py "$@"` are byte-identical. Both 100755, installed by `install(PROGRAMS ... lib/${PROJECT_NAME})` as in ben_project11; no name clash. Adversarial pass: every original test assertion kept, 36 tests pass. Cross-model: gemini and codex complete; their two must-fix claims each (no shebang in simulator_env.bash, non-atomic marker write, `ros2 run` not forwarding a PID-targeted HUP) describe the original scripts' behaviour carried unchanged, so they are out of scope for a move and listed below as a follow-up suggestion.

### Findings
- [x] (suggestion) No test checks the launch command line or `"$@"` forwarding (stub's `launch)` branch ignores its arguments); "same arguments" rests on the diff only — `marine_simulation/test/test_simulator_scripts.py:225`
- [x] (suggestion) README's HUP-forwarding and exit-2 claims hold for the script, not the `ros2 run` entry (ros2 run forwards only INT/TERM and resolves the package first); scope the wording — `marine_simulation/README.md:19`
- [x] (suggestion) `.agents/README.md` scripts/test listing does not name simulator.bash, simulator_env.bash or test_simulator_scripts.py — `.agents/README.md:58`
- [x] (suggestion) Follow-up only, not this move (pre-existing in the originals, cross-model): simulator_env.bash has no shebang though installed executable; marker write is not atomic; a pending TERM can be downgraded by a later INT; join line interpolates the prefix unquoted-safe; signal tests lack process cleanup on failure — `marine_simulation/scripts/simulator.bash:141` (deferred: owner deferred at the checkpoint: carried-over weaknesses of the originals; the scripts' executable code stays unchanged in this move)

## Checkpoint
**Status**: complete
**When**: 2026-12-07 11:42 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: owner
**After**: publish
**Decision**: address

Owner chose "Fix F1-F3, publish": address suggestions 1-3 of the round-1 Local Review (Pre-Push) (a test of the launched command and argument pass-through; README wording that ros2 run forwards only INT/TERM and fails itself when marine_simulation is missing; list the new scripts and test in .agents/README.md). Suggestion 4 (carried-over weaknesses of the originals) is deferred to one follow-up issue, not fixed here, to keep the move unchanged.

## Implementation
**Status**: complete
**When**: 2026-12-07 11:46 -05:00
**By**: Claude Code Agent (claude-opus-5-5)

**Branch**: feature/issue-133 at `36b0187`
**Addressed**: Local Review (Pre-Push) at `fe8eaaa` (2026-12-07 11:40 -05:00)
**Commits**: dbd0eec, 0ca7e7a, 8cd13b8, 36b0187

### Actions
- [x] Test that the script launches exactly `ros2 launch marine_simulation simulator_launch.py` with its arguments unchanged (stub's `launch)` branch records its arguments; cases: none, and ones with a space, an empty one and a flag) — `marine_simulation/test/test_simulator_scripts.py` (dbd0eec; docstring rewrapped for flake8 in 36b0187)
- [x] README scopes HUP forwarding and the exit-2 check to the script; through `ros2 run` only INT and TERM reach it and a missing marine_simulation fails in `ros2 run` first — `marine_simulation/README.md:19` (0ca7e7a)
- [x] simulator.bash, simulator_env.bash and test_simulator_scripts.py listed — `.agents/README.md:58` (8cd13b8)
- [x] Carried-over weaknesses of the originals — `marine_simulation/scripts/simulator.bash:141` (deferred: owner deferred at the checkpoint; the scripts' executable code stays unchanged in this move)

### Checks
- `./build.sh --packages-select marine_simulation --parallel-workers 2`: 1 package finished
- `./test.sh --packages-select marine_simulation --parallel-workers 2`: Summary: 1896 tests, 0 errors, 0 failures, 17 skipped (the first run caught an over-long docstring line from this pass, fixed in 36b0187)
- Scripts' executable lines unchanged; not pushed.

## Local Review (Pre-Push)
**Status**: complete
**When**: 2026-12-07 11:51 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Dispatch**: resumed (agent a5bb5af490cd97046, resume 1 of 3)
**Verdict**: approved

**Branch**: feature/issue-133 at `060b71d`
**Base**: origin/rolling
**Depth**: Standard (reason: whole-diff classification, fix round 2; 6 package files, new executable scripts and tests)
**Must-fix**: 0 | **Suggestions**: 0
**Round**: 2 | **Ship**: recommended — no must-fix findings; remaining suggestions can be applied or tracked

Round-1 suggestions 1-3 are addressed. dbd0eec: the stub records the launch arguments, and a test asserts exactly `launch marine_simulation simulator_launch.py` plus the arguments unchanged (none; a space, an empty one, a flag). 0ca7e7a: the README scopes HUP and exit 2 to the script; through `ros2 run` only INT and TERM reach it (checked in ros2run/api: it handles SIGINT and SIGTERM only), and ros2 run fails first if marine_simulation is missing. 8cd13b8: `.agents/README.md` lists the scripts and the test. Neither script changed since round 1 (`git diff ee51936..HEAD -- marine_simulation/scripts` is empty). The test file passes directly (38 passed). Cross-model: gemini and codex complete. Their must-fix claims (no shebang in simulator_env.bash; a hung `ros2 pkg prefix` defers the trap) and suggestions (signals during `end()`; join-line quoting; signal-test cleanup) all concern the originals' executable code, which the owner deferred to one follow-up issue (round-1 suggestion 4), so they are not counted here. Gemini's CMake-regex point is moot: CMakeLists.txt has a single `install(PROGRAMS` block.

### Findings
- [ ] No issues found. LGTM.

## Checkpoint
**Status**: complete
**When**: 2026-12-07 11:51 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: owner
**After**: publish
**Decision**: publish

The owner's answer at the round-1 publish checkpoint was "Fix F1-F3, publish". F1-F3 are fixed (060b71d) and the round-2 pre-push review (1e7f29a) approved with no findings, so this records that answer's publish half.

## Integrated Review
**Status**: complete
**When**: 2026-12-07 11:52 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Reviews-read**: none

**PR**: #134 at `fa52b00`
**Sources**: 3 (Local Review (Pre-Push) @ `fe8eaaa` round 1, Local Review (Pre-Push) @ `060b71d` round 2 (covers `fa52b00` via bookkeeping), CI rollup); no human or Copilot review on the PR, no conversation comments
**Cross-source confirmations**: 0
**CI**: pending

Round 1's suggestions 1-3 were fixed (dbd0eec, 0ca7e7a, 8cd13b8, 36b0187) and round 2 approved them with no findings; round 1's suggestion 4 (carried-over weaknesses of the original scripts) was deferred by the owner and is tracked as rolker/unh_marine_simulation#135, not open work here. The `sources` helper returns no open local findings at this head and no GitHub comments. CI at `fa52b00`: build-and-test (jazzy) and build-and-test (rolling) both pending (run 47871737199); ci_wait is `never`, so this is recorded as read, not as a pass.

### Findings
None open.

### False positives
- (Local Review cross-model, round 2) Gemini's CMake-regex point — moot: CMakeLists.txt has a single `install(PROGRAMS` block.

## Local Review
**Status**: complete
**When**: 2026-12-07 11:54 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Verdict**: approved

**PR**: #134 at `fa52b00`
**Depth**: Deep (reason: cold read, cross-model only: codex, per handoff)
**Must-fix**: 0 | **Suggestions**: 3

Codex raised 3 findings (2 as must-fix). All three are in executable lines carried over unchanged from ben_project11's start_ben_sim.bash (checked against origin/rolling), so per the move's scope they are downgraded to suggestions for rolker/unh_marine_simulation#135, not blockers.

### Findings
- [ ] (suggestion) Inherited: a caller that starts `ros2 run` in the background from a non-interactive shell leaves SIGINT ignored on entry, so bash cannot trap INT and an INT to `ros2 run` leaves the sim running; tests reset SIGINT first. Not yet listed in #135 — `marine_simulation/scripts/simulator.bash:148`
- [ ] (suggestion) Inherited, already in #135: printed join line puts the resolved prefix unescaped inside double quotes (use printf %q) — `marine_simulation/scripts/simulator.bash:189`
- [ ] (suggestion) Inherited: recovery wait treats any 127 as "status unavailable", so a launch that really exits 127 during a signal is reported with the signal status. Not yet listed in #135 — `marine_simulation/scripts/simulator.bash:225`

## Integrated Review
**Status**: complete
**When**: 2026-12-07 11:55 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Dispatch**: resumed (agent ae39e6089b312e75e, resume 1 of 3)
**Reviews-read**: none

**PR**: #134 at `efeea95` (GitHub head `fa52b00`; the local commits since are progress.md only, not pushed)
**Sources**: 3 (Local Review @ `fa52b00` cold read, codex (covers `efeea95` via bookkeeping); cold-read reviewer's own note on the PR's new text; CI rollup); no human or Copilot review on the PR, no conversation comments
**Cross-source confirmations**: 0
**CI**: pending

Round 2. Builds on the Integrated Review at `fa52b00` (round 1 closed, nothing open). The cold read's three codex suggestions are all in executable lines carried over unchanged from start_ben_sim.bash and are tracked on rolker/unh_marine_simulation#135 (the join-line quoting in its body; SIGINT-ignored-on-entry and the 127 status in issuecomment-7489451153), so they are deferred, not open work here. CI on `fa52b00` (run 47871737199): build-and-test (jazzy) and build-and-test (rolling) both pending; ci_wait is `never`, recorded as read.

### Findings
- [x] (suggestion, cold-read reviewer) Header comment in the PR's own new text points at this move as the future work: "Making it unnecessary is separate work (rolker/unh_marine_simulation#133)", but #133 is the issue this PR closes; point it at the right follow-up (or drop the reference). Small comment fix, owner decides — `marine_simulation/scripts/simulator.bash:34`
- [x] (suggestion, Local Review @ `fa52b00` codex) SIGINT ignored on entry when started in the background from a non-interactive shell, so INT to `ros2 run` leaves the sim running — `marine_simulation/scripts/simulator.bash:148` (deferred: carried over unchanged; tracked on rolker/unh_marine_simulation#135 comment 7489451153)
- [x] (suggestion, Local Review @ `fa52b00` codex) Printed join line puts the resolved prefix unescaped inside double quotes — `marine_simulation/scripts/simulator.bash:189` (deferred: carried over unchanged; tracked in rolker/unh_marine_simulation#135 body)
- [x] (suggestion, Local Review @ `fa52b00` codex) Recovery wait treats any 127 as "status unavailable", so a real 127 exit during a signal is reported with the signal status — `marine_simulation/scripts/simulator.bash:225` (deferred: carried over unchanged; tracked on rolker/unh_marine_simulation#135 comment 7489451153)

### False positives
None.

## Checkpoint
**Status**: complete
**When**: 2026-12-07 12:40 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: owner
**After**: findings
**Decision**: address

Owner chose "Drop the reference" for the open finding: marine_simulation/scripts/simulator.bash line 34 cites rolker/unh_marine_simulation#133 as the separate work that will make the script unnecessary, but #133 is this move. Fix: keep the sentence, drop the issue number (comment-only). The cold read's three codex points stay deferred to #135. CI at the time: both jobs in progress (run 47871737199).

## Implementation
**Status**: complete
**When**: 2026-12-07 12:42 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Dispatch**: resumed (agent abaed8924534c24d1, resume 1 of 3)

**PR**: #134 at `fc9a66b`
**Addressed**: Integrated Review at `efeea95` (2026-12-07 11:55 -05:00)
**Commits**: fc9a66b

### Actions
- [x] Dropped the self-reference: the header now reads "# Making it unnecessary is separate work." (owner: drop the reference; comment-only, no executable line touched) — `marine_simulation/scripts/simulator.bash:34` (fc9a66b). README.md and simulator_env.bash checked: no such reference.
- [x] SIGINT ignored on entry — `marine_simulation/scripts/simulator.bash:148` (deferred: carried over unchanged; owner keeps it for rolker/unh_marine_simulation#135)
- [x] Join line prefix unescaped — `marine_simulation/scripts/simulator.bash:189` (deferred: carried over unchanged; owner keeps it for rolker/unh_marine_simulation#135)
- [x] Any 127 treated as status unavailable — `marine_simulation/scripts/simulator.bash:225` (deferred: carried over unchanged; owner keeps it for rolker/unh_marine_simulation#135)

### Checks
- `./build.sh --packages-select marine_simulation --parallel-workers 2`: 1 package finished
- `./test.sh --packages-select marine_simulation --parallel-workers 2`: Summary: 1896 tests, 0 errors, 0 failures, 17 skipped
- Not pushed.

## Local Review
**Status**: complete
**When**: 2026-12-07 12:46 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Dispatch**: resumed (agent a5bb5af490cd97046, resume 2 of 3)
**Verdict**: approved

**PR**: #134 at `707512d`
**Depth**: Standard (reason: whole-PR classification kept per the fix-round rule, though the change since the last review is one comment line)
**Must-fix**: 0 | **Suggestions**: 1

Since the round-2 pre-push approval the only code change is fc9a66b: the header of `simulator.bash` line 34 drops the self-reference to #133 ("Making it unnecessary is separate work."), as the owner chose. Comment-only; no executable line changed. The other remaining "133" mentions (test docstring, package.xml comment, README) correctly name this move. No reviews or conversation comments on the PR; CI on 707512d pending (build-and-test jazzy and rolling). Cross-model on the PR: gemini and codex complete. Their must-fix claims (no `#!` in simulator_env.bash; SIGINT ignored on entry) and most suggestions (atomic marker, 127 status, join-line quoting) are carried-over code already tracked in rolker/unh_marine_simulation#135. Three carried-over points not yet in #135, for its owner to add if wanted: signals arriving during `end()` re-enter `on_signal`; a signal during `mktemp -d` can leak the directory; `ros2 pkg prefix marine_simulation` runs twice. Not counted here (owner deferred all carried-over weaknesses).

### Findings
- [ ] (suggestion) README's join instructions ("same ROS_DOMAIN_ID") do not cover `enable_bridge:=true`, where simulator_launch.py sets ROS_DOMAIN_ID for the bridged side; the same wording is in the carried header, so a note or #135 — `marine_simulation/README.md:27`

## Integrated Review
**Status**: complete
**When**: 2026-12-07 12:47 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Dispatch**: resumed (agent ae39e6089b312e75e, resume 2 of 3)
**Reviews-read**: none

**PR**: #134 at `ac992ed` (GitHub head `707512d`; the local commit after it is progress.md only, not pushed)
**Sources**: 2 (Local Review @ `707512d` PR-mode, gemini and codex cross-model (covers `ac992ed` via bookkeeping); CI rollup); no human or Copilot review on the PR, no conversation comments
**Cross-source confirmations**: 0
**CI**: pending

Round 3. The round-2 open finding is fixed: fc9a66b changes only the header comment at `marine_simulation/scripts/simulator.bash:34`, which now reads "Making it unnecessary is separate work." with no issue number, as the owner chose. The `sources` helper lists the cold read at `fa52b00` (3 findings) as stale, because fc9a66b touched simulator.bash. The Integrated Review at `efeea95` already deferred those 3 findings to rolker/unh_marine_simulation#135, so they are not listed again. The PR-mode review's one suggestion, and the 3 cross-model points it left uncounted, all concern text or code carried over from start_ben_sim.bash. They are tracked on #135 in issuecomment-7490903094. CI on `707512d` (run 47881957614): build-and-test (jazzy) and build-and-test (rolling) are both pending. ci_wait is `never`, so CI is recorded as it stands, not as a pass.

### Findings
- [x] (suggestion, Local Review @ `707512d`) README's join instructions ("same ROS_DOMAIN_ID") do not cover `enable_bridge:=true`, where simulator_launch.py sets ROS_DOMAIN_ID for the bridged side — `marine_simulation/README.md:27` (deferred: the wording comes from the carried-over script header; tracked on rolker/unh_marine_simulation#135 comment 7490903094)

### False positives
None.

## Checkpoint
**Status**: complete
**When**: 2026-12-07 12:54 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: owner
**After**: merge
**Decision**: merge

Owner chose "Merge now". CI at the time: run 47871737199 on fa52b00 had Jazzy pass and Rolling fail one test outside this PR (asv_sim test_tide_integration.test_altitude_varies_with_tide, "Altitude range 0.333m is too small", timing-sensitive per #122); run 47881957614 on 707512d still in progress on both distros. project11 ci_wait=never.
