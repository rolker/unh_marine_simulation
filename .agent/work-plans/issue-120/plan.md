# Plan: Add a reduced simulator launch and a control-loop check

## Issue

https://github.com/rolker/unh_marine_simulation/issues/120

## Context

The Rolling port touched `helm_manager`, `mru_transform` and `asv_helm`, which rest on unit tests. No launch starts only the control path: `demo_boats_launch.py` needs the robot description, `cube_bathymetry` and datum grids. The Issue Review (47f4699) gave five Actions, answered proceed (612ab69); each is a numbered directive below. Findings from reading the tree and the hosted layers on 2026-12-03:

- `helm_manager` is NOT in `rolling/core/install` (`ros2 pkg prefix helm_manager` after `env.sh` fails). Its binary is in `core/build/helm_manager`, uninstalled. `joy_to_helm` and `mru_transform` are installed. `ben_project11` and `ben_description` are not in the instance the launch may depend on, so ben's values are copied (Action 1).
- `asv_sim` and `asv_helm` have no install in the package worktree yet; `./build.sh` makes them.
- Noise lives in three places: `platforms.ben.sensor_noise.{gps.horizontal,gps.vertical,imu.orientation,imu.angular_rate,velocity.speed,velocity.course}`, `models.cw4.{thrust_noise,yaw_rate_noise,drag_noise}` (defaults 0.1) and `environment.current.noise.{speed,direction}`.
- Manual input to `helm_manager` is `<ns>/piloting_mode/manual/helm` (`marine_interfaces/Helm`, throttle and rudder in -1..1).

## Approach

1. **Host package: `asv_sim`** (Action 2). It is `ament_python`, already ships `launch/` and `config/` through `setup.py`, already carries the `launch_testing` test deps and the `launch_xml`/`launch_ros` exec deps, and owns `cw4.yaml`/`ben.yaml`. `asv_helm` is `ament_cmake`, has no config and no Python tests. `marine_simulation` is not touched. Add `exec_depend` on `asv_helm`, `helm_manager`, `mru_transform`, `marine_autonomy` (for `config/robot.yaml`'s `piloting_modes`) and `marine_interfaces`. No `joy_to_helm`: the check publishes helm messages itself, so the node is not launched (the review's consequence line listed it; this drops it).
2. **One place for shared values** (Action 5): `asv_sim/reduced_loop.py`, importable by both the launch file and the check. It holds `ZERO_NOISE_PARAMS` (every noise name above, set to 0.0), `TOLERANCES`, `HELM_SEQUENCE` and the pass thresholds. The launch file takes `noise:=zero` (default for the check) or `noise:=ben` (leave the model defaults).
3. **Launch file** `asv_sim/launch/reduced_sim_launch.py`, namespace `ben`, `use_sim_time` false. Five nodes: `asv_sim` with `cw4.yaml`, `ben.yaml`, a `mru_frame` override to `ben/base_link` and the noise list; `mru_transform_node` named `mru_transform` with `base_frame ben/base_link`, `map_frame ben/map`, `odom_frame ben/odom`; `asv_helm` and `helm_manager` as lifecycle nodes, configured and activated by the packages' own launch files; `joy_to_helm` is an off-by-default argument only if it costs nothing, otherwise left out. Remaps from `sim_robot_launch.py` and `robot_core_launch.py`: `asv_sim` `position/orientation/velocity` to `sensors/nav/*`, `throttle`/`rudder` to `control/*`; `asv_helm` `helm` to `marine/control/helm`, `cmd_vel` to `marine/control/cmd_vel`, `have_commands` to `/asv_sim/ben/have_commands`; `helm_manager` `out/helm` to `marine/control/helm`, `out/cmd_vel` to `marine/control/cmd_vel`.
4. **Copied values, listed with their source in the launch file** (Action 1), following ben, not the demo (Action 3): `helm_manager` `output_type: helm`, `max_speed: 2.75`, `max_yaw_speed: 0.5`, `initial_piloting_mode: manual` (`ben_project11/config/ben.yaml`; initial mode from the issue); `asv_helm` PID `Kp 0.36, Ki 1.0, Kd 0.01, limits +-1.0, windup 1.0, max_dt 1.0` (same file); `mru_transform` sensor `nav` topics under `sensors/nav/*` (`ben_sim.yaml`); the three frames (`ben_core_launch.py`); `mru_frame` override and why. Not taken: demo tide speed factor, `demo.yaml` update rates, bizzy/drix branches, MBES and `cube_bathymetry` groups. Rates stay at ben's `asv_sim` defaults (20 Hz dynamics, divisor 4, so 5 Hz navigation).
5. **Check** `asv_sim/loop_check.py`, console script `asv_sim_loop_check` (`setup.py` `entry_points`). It starts `ros2 launch asv_sim reduced_sim_launch.py` as a subprocess (own process group, killed on exit), waits for `asv_sim`, `asv_helm`, `helm_manager` to report `active`, then runs the timed sequence: 5 s standby (no mode change), set manual, 20 s straight (throttle 0.5, rudder 0), 20 s turn (throttle 0.5, rudder +0.5), 5 s back to standby. It records timestamped odometry, `/tf`, graph info and writes `record.json`. It does not assert body-frame speed from the odometry twist.
6. **Assertions and tolerances** (stated in `reduced_loop.py`, one run on this machine sets them; see Verification). Motion: straight-leg distance above 15 m (the survey's 40 s trial gave 57.5 m); heading change on the straight leg under 3 degrees; positive rudder turns to starboard (heading increases clockwise by more than 10 degrees over the turn leg); standby displacement under 0.5 m. Transforms: `/tf` has exactly one publisher and it is `mru_transform`; each of `ben/odom` to `ben/base_link` and the odometry arrive at 5 Hz within 10 percent over the 20 s straight leg. No hidden listener: no node whose name matches `transform_listener_impl_*` in the graph, and the `/tf` subscriptions belong to `mru_transform` only.
7. **Jazzy-comparison record** (the Action 5 and the issue's section): `record.json` carries final position, heading, steady speed, turn rate (compared within tolerance) and node list, transform set, publisher counts, rates, lifecycle states (compared exactly), with the noise list used and the ROS distro. A short `--compare a.json b.json` mode applies the tolerances. The README gets a "Reduced loop check" section: how to run on Rolling and the procedure for deadpool's Jazzy machine (the same two commands, then `--compare`). No jazzy branch work here (Action 4).
8. **Tests and lint**: `asv_sim/test/test_loop_check_logic.py`, pure pytest on the assertion functions with synthetic records (good record passes; wrong sign, no motion, two `/tf` publishers, a listener node each fail). `test_flake8`/`pep257`/`copyright` already cover the new files; add the BSD header as the other files carry it.

## Files to Change

| File | Change |
|------|--------|
| `asv_sim/launch/reduced_sim_launch.py` | New: five-node launch with copied-value table |
| `asv_sim/asv_sim/reduced_loop.py` | New: noise list, tolerances, helm sequence, thresholds |
| `asv_sim/asv_sim/loop_check.py` | New: runner, assertions, recorder, `--compare` |
| `asv_sim/test/test_loop_check_logic.py` | New: assertion logic on synthetic records |
| `asv_sim/setup.py` | Console script `asv_sim_loop_check` |
| `asv_sim/package.xml` | `exec_depend`: asv_helm, helm_manager, mru_transform, marine_autonomy, marine_interfaces, nav_msgs, tf2_msgs, lifecycle_msgs |
| `asv_sim/README.md` | How to run, tolerances, Jazzy procedure, what was and was not compared |

## Prior Art

`marine_simulation/launch/sim_robot_launch.py` and `marine_autonomy/launch/robot_core_launch.py` supply remaps and structure (copied, trimmed). `asv_helm_launch.py` and `helm_manager_launch.py` supply the lifecycle activation, reused by include. `asv_sim`'s existing `launch_testing` deps and the `test_update_rate.py` style are followed. A `launch_testing` test was considered for the check; a console script is chosen because the record must be produced and compared on another machine, and a pytest wrapper can call it. `marine_autonomy_integration_tests` was not read in depth; open question below.

## Serves

The project has no written goals or design for this repository; root goal: a first real run of the ported control and transform code (rolker/unh_marine_autonomy#415).

## Design Picture

No change to the design picture; the repository keeps no design document.

## Principles Self-Check

| Principle | Consideration |
|---|---|
| Only what's needed | Five nodes, no robot description, no datum grids, no `joy_to_helm`, no MBES |
| Test what you change | Adds a run-level check over code covered only by unit tests |
| Put each thing at the level it applies to | Copied values and sources are listed in the launch file; shared constants live in one module |

## ADR Compliance

| ADR | Triggered | How addressed |
|---|---|---|
| ADR-0013 | Yes | `## Plan Authored` entry on the issue timeline |
| Others | No | A launch file and a check script |

## Consequences

| If we change... | Also update... | Included in plan? |
|---|---|---|
| `asv_sim/package.xml` deps | Build on Rolling and Jazzy dependency resolution | Yes (Rolling); Jazzy is deadpool's |
| `asv_sim/setup.py` entry points | README run instructions | Yes |
| New `test_*.py` | Pre-commit exec bit only applies to shell scripts | n/a |

## Verification (run on this machine, hosted Rolling layers read only)

The check must really run; unit tests alone do not satisfy "done". Setup, all from the package worktree through its `env.sh` (which sources `rolling/{underlay,core,platforms,sensors,simulation}/install` read only):

1. `./build.sh --packages-select asv_sim asv_helm --parallel-workers 4` in the package worktree (writes only the worktree's `simulation_ws/{build,install,log}`).
2. `helm_manager` is not installed in hosted core. Build it to a scratch overlay without writing to the hosted instance: `colcon build --base-paths /home/roland/project11/rolling/core/src/unh_marine_autonomy/helm_manager --build-base $SCRATCH/build --install-base $SCRATCH/install --parallel-workers 4`, with `$SCRATCH` from `mktemp -d` under `/tmp/claude-1000/s/872134685308/scratchpad`, then source `$SCRATCH/install/local_setup.bash` after `env.sh`. If this fails, the verification is partial and the report says so. Removing the hosted-install gap is the port session's call, not this PR's.
3. Run `asv_sim_loop_check --out run1.json` twice back to back with noise at zero. The tolerances in `reduced_loop.py` are then set from the difference between the two records (final position, heading, steady speed, turn rate), rounded up with a margin of 2x, and the two records are quoted in the PR.
4. Run it five more times; all must pass, with the records within the set tolerance of run1. Pass criterion: exit code 0 on every run and every assertion in step 6 true; exact items (node list, transform set, publisher counts, lifecycle states) identical across all seven records.
5. Negative checks: run once with `noise:=ben` (the model defaults) to confirm the assertions still hold but the records differ (the noise list is doing something), and once with the helm `rudder` sign flipped in the sequence to confirm the sign assertion fails.
6. Confirm no leftover processes (`ros2 node list` empty, no `asv_sim`/`mru_transform_node` in `pgrep`) and delete `$SCRATCH`.

## Open Questions

- Whether the owner wants the hosted-core install gap for `helm_manager` fixed first, or the scratch overlay accepted for this PR's verification (the PR's README then must say `helm_manager` has to be on the path).
- Whether `marine_autonomy_integration_tests` already covers part of this (not examined).
- Odometry topic and `/tf` frame names are taken from the survey's description; confirm against the live graph in step 3 of Verification before fixing the thresholds.

## Estimated Scope

Single PR, medium size (one launch file, two modules, one test file, README).
