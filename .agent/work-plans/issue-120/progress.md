---
issue: 120
---

# Issue #120 — Add a reduced simulator launch and a control-loop check

## Issue Review
**Status**: complete
**When**: 2026-12-03 15:25 -05:00
**By**: Claude Code Agent (claude-sonnet-5-5)

**Issue**: #120

### Scope Assessment

**Well-scoped?** Yes — one launch file plus one check script, with stated done-when criteria. Watch: the Jazzy-comparison write-up and the tolerance from two runs are part of the PR, so it is a medium PR but still one.
**Right repo?** Yes, with the caveat the issue already states: `marine_simulation` is not ported and needs unported repositories at run time. `asv_sim` and `asv_helm` are in this repository and build on Rolling, and `asv_sim` already carries launch_testing test deps, so the launch file and check fit in one of those. `helm_manager` and `joy_to_helm` come from `unh_marine_autonomy` and `mru_transform` from platforms, both hosted on Rolling, so the package needs `exec_depend` entries on them.
**Serves**: the project's own goals/design: none written down for this repository (not flagged); root goal: a first real run of ported control and transform code.
**Design picture?** No change.
**Dependencies**: the port of the four dynamics packages (opened alongside), rolker/unh_marine_autonomy#415. The import is no longer a dependency: it merged to `jazzy` (#125) and synced to `rolling` (#126, 24c6532).

### Principle Alignment

| Principle | Status | Notes |
|---|---|---|
| Only what's needed | OK | The reduced graph leaves out everything not on the control path. |
| Test what you change | OK | Adds a run-level check on top of unit tests. |
| Put each thing at the level it applies to | Watch | The launch file must not copy values from unported repositories silently. List each copied value and its source in the launch file. |

### ADR Applicability

| ADR | Triggered | Notes |
|---|---|---|
| ADR-0013 | Yes | Progress entries on the issue timeline. |
| Others | No | None apply to a launch file and check script. |

### Consequences

- A new exec_depend on `helm_manager`, `joy_to_helm` and `mru_transform` in whichever package hosts the launch file. Add a README note on how to run the check.
- Issue references checked against the tree after the import: `asv_sim/config/cw4.yaml` and `ben.yaml` exist (start lat/lon, heading 60.0, model cw4). `ben.yaml` sets `platforms.ben.mru_frame: ben/motion_sensor`, not `ben/base_link`, so the launch must override it. The issue's condition holds. `marine_simulation/launch/sim_robot_launch.py` still has the `helm` to `marine/control/helm` remap and the asv_helm include. `asv_helm/launch/asv_helm_launch.py` exists.

### Recommendations

- Name the host package in the plan (asv_sim or asv_helm are the candidates) and state why. Do not edit `marine_simulation`, which is not ported.
- Do not keep the outreach demo working. The ben simulator is the reference, so the reduced launch follows ben's values.
- Plan no jazzy-side branch work. The Jazzy run is a documented procedure for deadpool's machine, not a change here.
- Let the check state its tolerance and the noise-zero parameter names in one place, so a Jazzy run can reuse them.

### Actions
- [ ] The launch file must not copy values from unported repositories silently. List each copied value and its source in the launch file.
- [ ] Name the host package in the plan (asv_sim or asv_helm are the candidates) and state why. Do not edit `marine_simulation`, which is not ported.
- [ ] Do not keep the outreach demo working. The ben simulator is the reference, so the reduced launch follows ben's values.
- [ ] Plan no jazzy-side branch work. The Jazzy run is a documented procedure for deadpool's machine, not a change here.
- [ ] Let the check state its tolerance and the noise-zero parameter names in one place, so a Jazzy run can reuse them.

## Checkpoint
**Status**: complete
**When**: 2026-12-03 15:25 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: host (orchestrator: the five Actions are plan directions within the issue's scope)
**After**: issue-actions
**Decision**: proceed

## Plan Authored
**Status**: complete
**When**: 2026-12-03 15:27 -05:00
**By**: Claude Code Agent (claude-sonnet-5-5)
**Plan**: `.agent/work-plans/issue-120/plan.md` at `f179428`

Host in asv_sim: a five-node launch (ben values, noise zeroed from one shared module) plus a console-script check that records JSON for a Jazzy comparison. Verified by a real launch on this machine, seven runs, tolerances set from two. helm_manager is not installed in the hosted core, so verification builds it into a scratch overlay (open question).
