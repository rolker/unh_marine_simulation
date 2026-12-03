# Plan: Add a reduced simulator launch and a control-loop check

## Issue

https://github.com/rolker/unh_marine_simulation/issues/120

## Context

The Rolling port touched `helm_manager`, `mru_transform` and `asv_helm`, which rest on unit tests. No launch starts only the control path: `demo_boats_launch.py` needs the robot description, `cube_bathymetry` and datum grids. The Issue Review (47f4699) gave five Actions, answered proceed (612ab69); the Plan Review (9538124) and the owner's Checkpoint (d56e0f9) revised this plan. Facts read from the tree on 2026-12-03:

- `helm_manager` is NOT in `rolling/core/install` (`ros2 pkg prefix helm_manager` fails after `env.sh`); its binary sits in `core/build/helm_manager`, uninstalled. `joy_to_helm`, `mru_transform` and `ben_description` are installed. Only `ben_project11` is source-only, so ben's values are copied (Action 1).
- Only `asv_helm` and `helm_manager` are lifecycle nodes. `asv_sim` (`rclpy`) and `mru_transform_node` are plain nodes.
- `mru_transform` publishes `earth` to `ben/map`, `ben/map` to `ben/odom` (identity), `ben/map` to `ben/base_link_north_up` on each position, and `ben/base_link_north_up` to `ben/base_link` and to `ben/base_link_level` on each orientation. Odometry is `/ben/odom`, `frame_id ben/odom`, `child_frame_id ben/base_link`, one per velocity sample. There is no `ben/odom` to `ben/base_link` edge.
- Noise lives in `platforms.ben.sensor_noise.{gps.horizontal,gps.vertical,imu.orientation,imu.angular_rate,velocity.speed,velocity.course}`, `models.cw4.{thrust_noise,yaw_rate_noise,drag_noise}` (default 0.1) and `environment.current.noise.{speed,direction}`. A steady current is not noise: `environment.current.speed` defaults to 1.0 m/s, direction 90, set by neither `cw4.yaml` nor `ben.yaml`.
- `helm_manager` hard-codes its piloting modes (it never reads `piloting_modes`); manual input is `<ns>/piloting_mode/manual/helm` (`marine_interfaces/Helm`, -1..1). `asv_sim` zeroes throttle and rudder 0.5 s after the last command.
- `marine_autonomy_integration_tests` does not overlap (it starts none of the four nodes).

## Approach

1. **Host package: `asv_sim`** (Action 2). It is `ament_python`, already ships `launch/` and `config/`, carries the `launch_testing` deps and owns `cw4.yaml`/`ben.yaml`. `asv_helm` is `ament_cmake` with no config or Python tests. `marine_simulation` is not touched. `package.xml` adds `exec_depend` on `asv_helm`, `helm_manager`, `mru_transform`, `marine_interfaces`, `nav_msgs`, `tf2_msgs`, `lifecycle_msgs`; no `marine_autonomy` (helm_manager ignores `piloting_modes`), no `joy_to_helm`.
2. **CI** (owner's decision): `.github/workflows/ci.yml`, as its own commit, adds `--skip-keys "helm_manager mru_transform"` to both `rosdep install` lines (jazzy and rolling jobs), with a comment: neither is a rosdep key nor in the CI workspace; CI builds and tests `asv_sim`, the launch is not run there. The ci.yml header comment is updated to say so.
3. **Four nodes, not five**: `asv_sim`, `mru_transform_node` (namespace `ben`, name `mru_transform`), `asv_helm`, `helm_manager`. `joy_to_helm` is left out (the issue calls it optional; the check publishes helm messages). The README says the graph is four nodes against the issue's "five".
4. **One place for shared values** (Action 5): `asv_sim/reduced_loop.py`, no ROS imports, holds `ZERO_NOISE_PARAMS`, `TOLERANCES`, `HELM_SEQUENCE`, thresholds, the expected frame edges, and the pure assertion and compare functions. The zero set is every noise name above at 0.0 plus `environment.current.speed: 0.0` (and `environment.current.noise.direction`, `.speed`). The launch takes `noise:=zero` (check default) or `noise:=ben` (model defaults, and the 1.0 m/s current).
5. **Launch file** `asv_sim/launch/reduced_sim_launch.py`, namespace `ben`, `use_sim_time` false: `asv_sim` with `cw4.yaml`, `ben.yaml`, `platforms.ben.mru_frame: ben/base_link` and the noise set; `mru_transform_node` with `base_frame ben/base_link`, `map_frame ben/map`, `odom_frame ben/odom` and the `nav` sensor topics; `asv_helm` and `helm_manager` through their own launch files (lifecycle activation). Remaps from `sim_robot_launch.py` and `robot_core_launch.py`: `asv_sim` `position/orientation/velocity` to `sensors/nav/*`, `throttle`/`rudder` to `control/*`; `asv_helm` `helm` to `marine/control/helm`, `cmd_vel` to `marine/control/cmd_vel`, `have_commands` to `/asv_sim/ben/have_commands`; `helm_manager` `out/helm`, `out/cmd_vel` to the same `marine/control/*`.
6. **Copied values, each listed with its source in the launch file** (Action 1), ben not the demo (Action 3): `helm_manager` `output_type: helm`, `max_speed: 2.75`, `max_yaw_speed: 0.5`, `initial_piloting_mode: manual` (`ben_project11/config/ben.yaml`; initial mode from the issue); `mru_transform` `nav` topics (`ben_sim.yaml`) and the three frames (`ben_core_launch.py`); the `mru_frame` override. The `asv_helm` PID block (Kp 0.36 ...) is used only on the `cmd_vel` path, which the helm sequence never runs, so it is left out and the README says so. Not taken: demo tide factor, `demo.yaml` rates, bizzy/drix, MBES and `cube_bathymetry`. Rates stay at ben's defaults (20 Hz, divisor 4, so 5 Hz navigation).
7. **Check** `asv_sim/loop_check.py`, console script `asv_sim_loop_check`. It launches `ros2 launch asv_sim reduced_sim_launch.py` as a subprocess (own process group, killed on exit). Readiness: `asv_helm` and `helm_manager` report `active`; `asv_sim` and `mru_transform` are in the graph and the first `/ben/odom` and `/tf` have arrived. The graph snapshot is taken from `ros2`-style node and endpoint info with the check's own node (`loop_check`) and `launch_ros_<pid>` filtered out. Sequence (helm published at 10 Hz, since `asv_sim` zeroes commands after 0.5 s; helm_manager's output is depth 1): the boat starts at rest; 5 s of helm throttle 0.5 published on `piloting_mode/manual/helm` while `helm_manager` is in `standby` (set at start through `piloting_mode`), expecting no motion (gating test); switch to `manual`; 20 s straight (throttle 0.5, rudder 0); 20 s turn (throttle 0.5, rudder +0.5). No final standby leg. It does not assert body-frame speed from the odometry twist.
8. **Derived quantities**: odometry orientation is ENU yaw, so a starboard turn is yaw decreasing; heading change is the yaw difference unwrapped. Steady speed and distance come from successive positions (`/ben/odom` pose), not the twist. Turn rate is yaw change over the turn leg.
9. **Assertions and tolerances** (in `reduced_loop.py`; numeric bounds are set from run data, see Verification): standby leg from rest: displacement under 0.5 m with the current zero; straight leg: distance above 15 m (survey: 57.5 m in 40 s) and heading change under 3 degrees; turn leg: yaw decreases by more than 10 degrees. Transforms: `/tf` has exactly one publisher, `mru_transform`, ignoring the check's own subscription; the `/tf` subscriptions other than the check's contain no `transform_listener_impl_*` and no node but `mru_transform`; the five edges above arrive, `ben/map`-to-`ben/base_link_north_up` and `/ben/odom` at 5 Hz within 10 percent over the straight leg (the orientation-driven edges at the orientation rate, measured the same way).
10. **Jazzy record** (Action 5): `record.json` holds final position, yaw, steady speed, turn rate (compared within tolerance) and node list, transform edge set, publisher counts, rates, and the lifecycle states of `asv_helm` and `helm_manager` only (exact), with the noise set and ROS distro. The node list excludes `loop_check` and `launch_ros_<pid>`. `--compare a.json b.json` applies the tolerances. The README's Jazzy procedure states that the launch file and check must first reach `jazzy` through deadpool's backport of this PR, and `helm_manager` must be on the path there; then the same commands and `--compare`. No jazzy work here (Action 4).
11. **Tests**: `asv_sim/test/test_loop_check_logic.py`, pure pytest over `reduced_loop.py` with synthetic records (good record passes; wrong sign, no motion, standby motion, two `/tf` publishers, a listener node, a missing edge each fail; the check's own node and `launch_ros_<pid>` are ignored). It imports no ROS module, so no new test_depends. Flake8, pep257 and copyright tests cover the new files (BSD header).

## Files to Change

| File | Change |
|------|--------|
| `asv_sim/launch/reduced_sim_launch.py` | New: four-node launch with the copied-value table |
| `asv_sim/asv_sim/reduced_loop.py` | New: noise and current set, tolerances, sequence, thresholds, pure assertion and compare logic |
| `asv_sim/asv_sim/loop_check.py` | New: runner, readiness, recorder, graph snapshot |
| `asv_sim/test/test_loop_check_logic.py` | New: logic tests, no ROS |
| `asv_sim/setup.py` | Console script `asv_sim_loop_check` |
| `asv_sim/package.xml` | `exec_depend`s listed in step 1 |
| `asv_sim/README.md` | Run, tolerances, four nodes, inert PID, Jazzy procedure, what was and was not compared |
| `.github/workflows/ci.yml` | Own commit: `--skip-keys "helm_manager mru_transform"` on both rosdep lines, comment and header note |

## Prior Art

`sim_robot_launch.py` and `robot_core_launch.py` supply remaps and structure (trimmed copy). The packages' own launch files supply lifecycle activation. `asv_sim`'s `launch_testing` deps and test style are followed. A console script is chosen over `launch_testing` because the record must be produced and compared on another machine; a pytest wrapper can call it. `marine_autonomy_integration_tests` was read: no overlap.

## Serves

The project has no written goals or design for this repository; root goal: a first real run of the ported control and transform code (rolker/unh_marine_autonomy#415).

## Design Picture

No change to the design picture; the repository keeps no design document.

## Principles Self-Check

| Principle | Consideration |
|---|---|
| Only what's needed | Four nodes; no description, grids, MBES, `joy_to_helm`, inert PID or `marine_autonomy` dep |
| Test what you change | A real run over code covered only by unit tests, plus negative checks |
| Put each thing at the level it applies to | Copied values and sources in the launch file; shared constants in one module; CI skip key explained in `ci.yml` |

## ADR Compliance

| ADR | Triggered | How addressed |
|---|---|---|
| ADR-0013 | Yes | `## Plan Authored` entry on the issue timeline |
| Others | No | A launch file, a check and a CI line |

## Consequences

| If we change... | Also update... | Included in plan? |
|---|---|---|
| `asv_sim/package.xml` exec_depends | `ci.yml` rosdep (`--skip-keys`, both jobs) | Yes, own commit |
| `asv_sim/setup.py` entry points | README run instructions | Yes |
| `helm_manager` not in hosted core install | Verification overlay; README says it must be on the path | Yes; hosting is the port session's call |
| Jazzy comparison | Backport of launch and check to `jazzy` | No, deadpool's; documented |

## Verification (run on this machine, hosted Rolling layers read only)

1. From the package worktree: `./build.sh --packages-select asv_sim asv_helm --parallel-workers 4` (writes only `simulation_ws/{build,install,log}`).
2. Build `helm_manager` to a scratch overlay, after sourcing `env.sh` (needs `marine_interfaces` from hosted core): `SCRATCH=$(mktemp -d -p /tmp/claude-1000/s/872134685308/scratchpad)`, then `colcon build --base-paths /home/roland/project11/rolling/core/src/unh_marine_autonomy/helm_manager --build-base $SCRATCH/build --install-base $SCRATCH/install --log-base $SCRATCH/log --parallel-workers 4 --cmake-args -DBUILD_TESTING=OFF`, and source `$SCRATCH/install/local_setup.bash` after `env.sh`. If it fails the verification is partial and the report says so.
3. Run `asv_sim_loop_check --out run1.json` twice back to back, noise zero. First read the live graph to confirm node, topic and frame names before fixing numeric thresholds. Set the tolerances from the difference between the two records (final position, yaw, steady speed, turn rate) with a 2x margin; quote both records in the PR.
4. Run five more times. Pass: exit 0 each time, every assertion true, and the exact items (node list, edge set, publisher counts, lifecycle states) identical across all seven records, with the numeric items within tolerance.
5. Negative checks: once with `noise:=ben` (records differ, drift appears in standby, the standby assertion fails as expected with the 1.0 m/s current; note which assertions hold); once with the rudder sign flipped to confirm the sign assertion fails.
6. Confirm no leftover processes (`pgrep` for `asv_sim`, `mru_transform_node`, `asv_helm`, `helm_manager`) and delete `$SCRATCH` and the run files.

## Open Questions

- The odometry and `/tf` rates of the orientation-driven edges are not stated in the issue; step 3 of Verification measures them before the thresholds are fixed.
- Whether the owner later wants `helm_manager` installed in the hosted core (port session); not needed for this PR.

## Estimated Scope

Single PR, medium size (one launch file, three modules, one test file, README, one CI commit).
