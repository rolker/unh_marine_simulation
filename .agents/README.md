# Agent Guide: unh_marine_simulation

> ROS 2 packages for simulating marine autonomous surface vehicles (ASVs), including dynamics, sensors, helm controllers, and Gazebo world generation.

## Package Inventory

| Package | Language | Description |
|---------|----------|-------------|
| `asv_sim` | Python | ASV dynamics simulator with configurable platform models and environment |
| `asv_sim_msgs` | C++ (msg gen) | Service and message definitions for the ASV simulator (`SetPose`, `Collision`) |
| `asv_helm` | C++ | Converts Twist/Helm commands to throttle and rudder outputs |
| `vrx_project11` | C++ | WAM-V differential-thrust helm with nav2 integration |
| `mbes_sim` | Python | Multibeam echosounder simulator using bathymetry grids |
| `marine_charts_to_gazebo_world` | Python | Generates Gazebo Harmonic SDF worlds from S57 ENC chart data |
| `portsmouth_nh_gazebo` | Python | Pre-configured Gazebo world for Portsmouth NH harbor |
| `launch_manager_proto` | Python | Prototype persistent launch and lifecycle manager (convergence loop, groups, profiles, status/command); **no marine dependency**, the seed of the future `ros2launch_manager` repository; see `launch_manager_proto/README.md` |
| `marine_simulation` | CMake (config, launch, scripts) | Aggregation package with scenario launch files, configs, and the multi-boat demo (launch, roster, self-test, graph check, `demo_manager.py` and its configuration) plus the whole display, started by one command (`run_demo.sh` runs `demo_manager.py`, which runs the boats, CAMP, the target-area publisher, the scorer and the window placement as manager groups); the shared helpers are an installed Python package (`marine_simulation.roster`, `marine_simulation.demo_support`); see `marine_simulation/README.md` |

## Repository Layout

```
unh_marine_simulation/
├── asv_sim/                           # ASV dynamics simulator
│   ├── asv_sim/                       #   Python module (dynamics, environment, model, platform, collision, charts)
│   ├── config/                        #   Platform configs (ben.yaml, cw4.yaml, drix.yaml, demo.yaml, ...)
│   ├── enc/                           #   NOAA S-57 cells US5PSMCC/US5PSMCD (+ update, README, user agreement) for charted-object collision
│   └── test/                          #   Linting, tide tests, test_multi_platform.py (in-process)
├── asv_sim_msgs/                      # Service and message definitions
│   ├── msg/Collision.msg
│   └── srv/SetPose.srv
├── asv_helm/                          # Helm controller (Twist → throttle/rudder)
│   └── src/asv_helm_node.cpp
├── vrx_project11/                     # WAM-V platform integration
│   ├── src/wamv_helm.cpp
│   ├── launch/                        #   7 launch files (sim, nav, operator)
│   ├── config/                        #   nav2_params.yaml, wamv.yaml
│   └── urdf/                          #   WAM-V URDF model
├── mbes_sim/                          # Multibeam sonar simulator
│   ├── mbes_sim/mbes_sim.py
│   ├── mbes_sim/bathy_grid.py        #   Nearest-cell GDAL lookup (None off the grid / on nodata)
│   ├── mbes_sim/demo_bathy.py        #   `build_demo_bathy`: CCOM 2 m/4 m compilation -> demo truth grid
│   ├── test/                         #   pytest: bathy_grid, demo_bathy (fake image service)
│   └── data/US5NH02M.tiff            #   Chart bathymetry grid (69 MB)
├── marine_charts_to_gazebo_world/     # Chart-to-Gazebo converter
│   └── marine_charts_to_gazebo_world/ #   generate_world, s57_reader, terrain, heightmap, ...
├── portsmouth_nh_gazebo/              # Portsmouth NH Gazebo world
│   ├── config/                        #   portsmouth.yaml, isles_of_shoals.yaml, ...
│   └── launch/                        #   harbor_launch.py, isles_of_shoals_launch.py, ...
├── launch_manager_proto/              # Launch/lifecycle manager prototype (generic, issue #97)
│   ├── launch_manager_proto/          #   lifecycle_core, lifecycle_rclpy, config, manager_core, manager, cli
│   └── test/                          #   fakes + fake lifecycle node, core/config/process tests
└── marine_simulation/                 # Scenario launch files
    ├── marine_simulation/             #   installed Python package: roster.py (boats), demo_nav.py (the nav2 parameter delta and the nav2 node names), demo_perspective.py (the rqt perspective and how rqt starts on it), demo_support.py (CAMP settings, demo lock, scorer parameters, CAMP/placement/publisher actions)
    ├── launch/                        #   sim_test, sim_demo, sim_drix, demo_boats_launch.py, and the manager's groups: demo_camp_launch.py, demo_target_area_launch.py, demo_boat_keeper_launch.py, demo_layout_launch.py, ...
    ├── config/                        #   bob_platform.yaml, udp_bridge.yaml, demo_roster/params/joysticks/layout/manager.yaml, demo.perspective (rqt, generated from the roster), demo_camp_profile.conf, demo_camp_view.yaml (optional view override; default = fit to the target), demo_target_polygon_camp.json
    ├── scripts/                       #   demo_boats_selftest.py, check_multi_boat_graph.py, demo_manager.py, place_windows.py, run_demo.sh, install_demo_shortcut.sh, publish_survey_area.py, demo_boat_keeper.py (resets a boat that strays off the target area + margin to its roster start via /asv_sim/<boat>/sim_reset; the manager's keeper group)
    ├── test/                          #   pytest: boats launch fail-fast checks, demo_support helpers, graph check, demo manager and its groups, run_demo.sh, install_demo_shortcut.sh (fake desktop), survey-area publisher
    └── README.md                      #   demo boats: arguments, pad checklist, reset notes
```

## Architecture Overview

The repo provides a three-level simulation architecture:

1. **Physics simulation** (`asv_sim`) — Dynamics engine that models thrust, drag,
   rudder response, and environmental forces (current, wind). Each platform is
   configured via YAML files that define propulsion type (jet/prop), mass, drag
   coefficients, and maximum RPM.

2. **Sensor simulation** (`mbes_sim`) — Multibeam echosounder that generates sonar
   detections from a bathymetry grid, publishing `SonarDetections` and `PointCloud2`.

3. **3D visualization** (`marine_charts_to_gazebo_world`, `portsmouth_nh_gazebo`) —
   Generates Gazebo Harmonic worlds from S57 ENC chart data and ETOPO bathymetry.

**Helm controllers** (`asv_helm`, `vrx_project11/wamv_helm`) convert high-level
velocity commands (`cmd_vel`) into platform-specific actuator outputs (throttle/rudder
or differential thrust).

**Scenario launch files** in `marine_simulation` compose these components into
complete simulation setups with platform-specific configs from external repos
(`ben_project11`, `drix_project11`).

Data flow: `cmd_vel` → helm → `throttle`/`rudder` → `asv_sim` → position/orientation → `mbes_sim` → sonar data

## Key Files to Read First

1. `asv_sim/asv_sim/asv_sim_node.py` — Main simulator node; creates platforms from config
2. `asv_sim/config/ben.yaml` — Platform-instance configuration (model reference, frame, initial pose); see `cw4.yaml` for model-level dynamics parameters
3. `asv_helm/src/asv_helm_node.cpp` — Helm controller showing Twist-to-actuator conversion
4. `asv_sim_msgs/srv/SetPose.srv` — Service interface for resetting platform position
5. `marine_simulation/launch/sim_robot_launch.py` — Robot simulation launch file (dynamics, helm, sensors)
6. `mbes_sim/mbes_sim/mbes_sim.py` — Sonar simulator showing lifecycle node pattern
7. `marine_simulation/launch/demo_boats_launch.py` — Several boats at once: per-boat namespace groups built from `config/demo_roster.yaml`, one shared `asv_sim`
8. `marine_simulation/scripts/demo_manager.py` — The one start command for the whole demo display (`scripts/run_demo.sh` calls it; `scripts/install_demo_shortcut.sh` writes a desktop icon that runs `run_demo.sh --hold` in a terminal, after checking that `~/.config/marine_simulation_demo/env.bash` gives a `ros2`): fills `config/demo_manager.yaml` from the roster and runs the groups boats, camp (`demo_camp_launch.py`, CAMP on a settings file generated on every start), target_area (`demo_target_area_launch.py`), scorer, rqt (`demo_rqt_launch.py`: `rqt --force-discover` on a perspective generated for the boats that are run (Survey Coverage plus one Ping Profile per boat; `marine_simulation.demo_perspective.generated_file` writes `~/.local/state/marine_simulation_demo/rqt/demo-<hash>.perspective`; `config/demo.perspective` is the whole-roster reference the tests check): imported with `--perspective-file` on a first start or `--rqt-fresh`, started by the name rqt gives an import, the hidden `@demo-<hash>.perspective`, after; on the operator's persistent rqt settings, not placed, `follows: [camp]`, `restart: never`) and layout (`demo_layout_launch.py`, `scripts/place_windows.py` once)

## Build & Test

```bash
# From the layer workspace directory (layers/main/simulation_ws/)
colcon build --packages-select asv_sim asv_sim_msgs asv_helm vrx_project11 mbes_sim marine_charts_to_gazebo_world portsmouth_nh_gazebo launch_manager_proto marine_simulation

# Testing requires setup.bash in the same shell
source ../../../.agent/scripts/setup.bash && colcon test --packages-select asv_sim && colcon test-result --verbose
```

Known build issues:
- `mbes_sim` includes a 69 MB chart bathymetry TIFF (`data/US5NH02M.tiff`); initial clone is large
- `marine_charts_to_gazebo_world` requires GDAL (`python3-gdal`) and may fail to build if GDAL headers are missing
- `portsmouth_nh_gazebo` downloads ETOPO data on first launch and caches it in `~/.cache/marine_charts_to_gazebo_world/`
- `vrx_project11` depends on `marine_interfaces` and `marine_autonomy` from the core layer

## Cross-Layer Dependencies

| Package | Depends On | Layer | What It Imports |
|---------|-----------|-------|-----------------|
| `asv_helm` | `marine_interfaces` | core | `marine_interfaces/msg/Helm`, `marine_interfaces/msg/Heartbeat` |
| `asv_helm` | `marine_autonomy` | core | Build-time (C++ headers, PID controller) and runtime dependency |
| `vrx_project11` | `marine_interfaces` | core | `marine_interfaces/msg/Heartbeat` |
| `vrx_project11` | `marine_autonomy` | core | Runtime dependency |
| `mbes_sim` | `marine_acoustic_msgs` | underlay | `marine_acoustic_msgs/msg/SonarDetections` |
| `mbes_sim` | `marine_autonomy` | core | `marine_autonomy.nav`, `marine_autonomy.geodesic` |
| `marine_simulation` | `cube_bathymetry` | sensors | Runtime (rviz plugin) |
| `launch_manager_proto` | `ros2launch_session` | underlay | `LaunchSession.from_service()` (one shared `LaunchService`); no marine package, enforced by `test_boundary.py` |
| `marine_simulation` (whole display, `demo_manager.py`) | `camp`, `coverage_assessment`, `geographic_msgs`, `wmctrl` (apt) | ui / sensors / system | Runtime: CAMP executable, scorer launch and example config, window placement with `wmctrl` |
| `marine_simulation` (demo boats) | `ben_description`, `helm_manager`, `joy_to_helm`, `marine_autonomy`, `mru_transform`, `cube_bathymetry` | platforms / core / sensors | Runtime: URDF xacro, per-node launch files, `joy_linux` driver from apt (`ros-jazzy-joy-linux`) |
| `marine_simulation` (demo boats, `enable_nav`) | `mission_manager`, `ben_project11` (its `nav2_bringup_launch.py` and `config/nav2_params.yaml`), `nav2_bringup`, `marine_nav_interfaces` (self-test) | core / platforms / system | Runtime: `mission_manager_launch.py` per boat, Ben's nav2 bring-up per boat with the delta of `marine_simulation.demo_nav` |

## Common Pitfalls

- **Default branch is `jazzy`**, not `main`. Always verify with `gh repo view --json defaultBranchRef`.
- **Platform configs are name-sensitive**: `asv_sim` reads a `platforms` parameter (list of names) and looks for matching YAML files. A typo in the platform name causes a silent failure.
- **Lifecycle nodes**: `mbes_sim` uses ROS 2 lifecycle — it must be configured and activated before it publishes data. Launch files handle this, but manual testing requires explicit state transitions.
- **Coordinate frame**: `asv_sim` publishes in geographic coordinates (lat/lon via `NavSatFix`), not in a local frame. Consumers must handle the geographic-to-local transform.
- **S57 ENC data**: `marine_charts_to_gazebo_world` and `portsmouth_nh_gazebo` require S57 ENC chart data. Set `ROS_S57_ENC_ROOT` environment variable to the ENC data directory, or the world generation will produce a flat terrain.
- **`asv_sim` has a default current of 1.0 m/s toward 090.** `environment.current.speed` defaults to 1.0, so an undriven boat drifts east at about 2 knots unless a launch sets it to 0 (`demo_boats_launch.py` does, via `current_speed`; `sim_robot_launch.py` does not).
- **An unknown `asv_sim` platform name is not an error.** `Platform` declares defaults for every key, so a name with no config becomes a `default`-model boat at 0,0. Only `demo_boats_launch.py` checks names against its roster.
- **`SetParameter`, `SetRemap` and `SetParametersFromFile` append to the context's list in place, and a `GroupAction` only copies the dict that holds it.** Once an enclosing scope already holds the list, a value set inside one group survives the group and lands on every later node. `global_params` exists as soon as any top-level `SetParameter` ran (`sim_robot_launch.py` starts with `use_sim_time`), so the real single-vehicle launches **do** leak (found by capturing the parameters each node received): `sonar_frame_id`, `ping_interval` and `grid_file` from the mbes_sim group reach `detections_to_pointcloud` and the cube, and `sea_surface_frame` reaches `chart_datum` and nav2. `ros_remaps` leaks the same way, but only once an enclosing scope already holds a `ros_remaps` list; a first `SetRemap` inside a group creates the list in the group's own copy and discards it. The demo launch avoids all of this with copy-on-write `ScopedSetParameter` / `ScopedSetRemap`, which are defined in `marine_simulation/launch/demo_boats_launch.py` (a launch file, not importable from elsewhere; the roster functions it uses live in the importable `marine_simulation.roster`) and pinned by a `LaunchService` test in `test_demo_boats_launch.py`. There is no scoped `SetParametersFromFile`; the demo uses one, unscoped, at the top level only. Use scoped classes in any launch that builds more than one namespaced group, and never rely on a leak: see the next bullet.
- **Frame defaults that are not prefixed collide at the second vehicle.** `chart_datum` and `sea_surface_estimator` default `mhhw_frame` to `chart_datum_mhhw`, `sea_surface_estimator` defaults `chart_datum_frame` to `chart_datum`, and `cube_bathymetry` defaults `base_link_frame` to `base_link`. The demo launch sets all of them per boat. `sim_robot_launch.py` never sets the cube's `base_link_frame`: `cube_bathymetry` gets `ben/base_link` only because the leak above carries the `detections_to_pointcloud` group's `base_link_frame` into it. So fixing the leak in the real launches must be done together with an explicit cube `base_link_frame`, or the cube falls back to `base_link` (follow-up issue; plan PR two keeps the explicit cube parameter as its own commit).
- **With `enable_nav` the boats' nav2 nodes have one writer, nav2's own lifecycle manager.** `ben_project11/launch/navigation_launch.py` starts ten lifecycle servers plus `lifecycle_manager_navigation` (autostart, bond based), and the two costmaps are lifecycle nodes of their own (`<boat>/local_costmap/local_costmap`, `<boat>/global_costmap/global_costmap`). The launch manager's `boats` group and the launch's guard therefore exclude them (`exclude` in `demo_manager.yaml`, `--exclude` of `converge`, the regular expression is `demo_nav.nav_exclude_regex`); `mission_manager` is the one lifecycle node nav adds (ten per boat). nav2 takes its whole stack down when a node dies and these nodes are not respawned (`use_respawn: False`). A new nav2 server in Ben's `lifecycle_nodes` list must be added to `demo_nav.NAV2_SERVERS` (a test compares the two).
- **`nav2_bringup_launch.py` pushes the boat's namespace itself (`use_namespace`).** The demo includes it outside the boat's `PushROSNamespace` group (`nav_actions`); inside, the nodes would be `/<boat>/<boat>/...`. `mission_manager_launch.py` is the opposite: it pushes nothing (`namespace=''`) and must sit inside the group, or one `/mission_manager` serves every boat. `navigation_launch.py` also uses a plain `SetParameter('use_sim_time')`, which leaks `false` (the default) to the nodes launched after it.
- **`mission_manager` dies on a mission sent before TF `earth -> <boat>/map` exists** (`EarthTransforms.geoToPose` returns `None` and `parseMission` appends it), and respawns after five seconds. Send a mission only once the boat's `map` frame is published (the self-test waits for its frames first), and expect `replace_task` to be forwarded to nav2 only once `run_tasks` is up: repeat it until the tasks show on `marine/status/mission_tasks`.
- **The demo's pad buttons are not read, and nothing in the demo sets `autonomous` unless something publishes `<boat>/piloting_mode`.** `config/demo_params.yaml` sets every `joy_to_helm` mode and drive button to `-1` (and even when they were read, the requests went to `marine/send_command`, which nothing receives: no `command_bridge`); `helm_manager` starts in `manual` (`initial_piloting_mode`). The same file makes either stick drive (`throttle_axes: [1, 4]`, `rudder_axes: [3, 0]`, largest magnitude wins) at full speed with no trigger (`slow_mode_axis: -1`); all of it is live-settable with `ros2 param set`.
- **nav2 in the demo knows no land and no other boat.** The chart layer is removed from both costmaps (`demo_nav.nav2_params`, one source of truth for Ben's parameter file plus a named delta that fails loudly when the source no longer fits it).
- **`joy_linux` reads `/dev/input/jsN`, not evdev.** Bind a pad to a USB port with the by-path link ending `-joystick` (not `-event-joystick`); the launch refuses a link that does not resolve to a `jsN` node. `joy` (SDL) cannot tell identical pads apart. `joy_to_helm` silently ignores a message whose `axes` or `buttons` array is too short for an enabled index (the demo enables no button, so only the 8 axes matter). A missing device is refused by default (`when_missing: refuse` in the joystick file); `config/demo_joysticks_plug_order.yaml` sets `when_missing: wait` on `/dev/input/js0..js3`, so the launch warns, starts the boat anyway and lets `joy_linux` retry the device every second (its own behaviour) until a pad is plugged in: any number of pads, in plug order. The checks that need the device (`jsN` node, no shared node) then cover only the pads that are there.
- **The demo needs the datum grids on the host.** `chart_datum` loads `~/data/world/datum/geoid/us_noaa_g2018u0.tif` and `vdatum/*_mllw.gtx`; if they are absent it only warns and `<boat>/chart_datum` never appears, so `demo_boats_launch.py` checks for them and refuses to start.
- **A four-boat stack (about 50 processes) is not fully discoverable with `ROS_LOCALHOST_ONLY=1`.** Observed: a second process saw only part of the graph. Use default discovery on a private `ROS_DOMAIN_ID` for the self-test.
- **Empty string parameters cannot be `-p` overrides** (`Failed to parse global arguments`); put them in a parameter file (the demo's `draft_dir` / `prior_store_dir` for `cube_bathymetry`).
- **`marine_simulation` lint was already failing** (copyright, flake8 I100, pep257 D213 in `bizzyboat_massabesic_launch.py`, `gazebo_*_launch.py`, `simulator_launch.py`); new files there follow the D213 style (summary on the second line).
- **A Python (`rclpy`) lifecycle node dies on a transition that is invalid for its state.** `Transition is not registered` escapes the service callback and the process exits 1 (C++ nodes just answer `success=false`). Two writers on one node therefore kill it: a `launch_ros` autostart chain plus anything else. Inside `launch_manager_proto` the manager is the only writer (it does not register launch_ros's `ChangeState` handler for groups with a `lifecycle` section) and re-reads right before every request; the standalone `converge` guard coexists with a launch's chains by waiting for the state to be quiet, which narrows the race but cannot close it.
- **`LaunchSession.from_service()` shuts the whole shared `LaunchService` down when its `with` block exits**, so a manager holds each group's context open (one thread per group) until it exits itself. `LaunchService.run()` must be on the main thread, `shutdown_when_idle=False` or an all-stopped manager exits, and `rclpy.init()` must be given `SignalHandlerOptions.NO` or its SIGINT handler replaces launch's and ctrl-c stops nothing. launch leaves SIGTERM at its default disposition (it records a handler, installs none), so a plain `kill` orphans every process unless the program installs its own.
- **Restarting a launch description in the same `LaunchService` leaves the old one's event handlers registered**, and `launch_ros` lifecycle chains subscribe by node name, so the old chains answer the new processes. `launch_manager_proto` records handlers by the `LAUNCH_MANAGER_GROUP` environment tag and unregisters them when a group has stopped, except `OnShutdown` ones (launch_ros registers the handler that stops its adapter thread from whichever group first needs the adapter; removing it hangs the process at exit).
- **Never leave processes of a test behind.** Use `kill` on a pid or process group you started, never `pkill -f`; the live check (`marine_simulation/test/test_demo_manager_live.py`) refuses to run without a private `ROS_DOMAIN_ID` above 100, and a SIGKILLed manager orphans its children (they keep the node names, and a second launch then sees duplicates).
- **CAMP's state in the demo is a generated settings file, not the operator's.** `demo_camp_launch.py` (the manager's `camp` group, via `marine_simulation.demo_support.camp_actions`) starts CAMP with `XDG_CONFIG_HOME=~/.local/state/marine_simulation_demo/xdg_config` and rewrites `UNH-CCOMJHC/CCOMAutonomousMissionPlanner.conf` there on every start from `config/demo_camp_profile.conf` plus one live coverage layer per roster boat, and the view: **CAMP's own saved window and view win** (`demo_support.carry_over` copies `MainWindow/geometry|state|mapCenter|mapScale` and `[MapView]` from the previous file as raw lines, byte for byte; the geometry is a Qt-escaped byte array, never re-encoded), and the generated fitted view is only the first-start default (or `--camp-fresh`, a flag of `demo_manager.py`, argument `camp_fresh` of `demo_camp_launch.py`; honoured once per manager process, so a restart of the camp group keeps what CAMP saved since; `seed_camp_settings` puts the old file back when the write after the reset fails). The faithful view restore needs a CAMP with rolker/camp#242 (resize anchor keeps the centre): without it the window restores but the view shifts when it is maximized or resized at startup. GNOME's `org.gnome.mutter auto-maximize` (default true) maximizes a new window covering ~80 % of the work area, so a saved big window can come back maximized over rqt; `run_demo.sh` warns (never changes it) and the README tells the operator to set it false once. The demo does not place CAMP's window (the shipped `demo_layout.yaml` has no windows; a layout with none is a clean no-op), because CAMP restores its own and a resize from outside fights its deferred view restore (camp#242). A CAMP setting that is not carried or in the template is not restored (no chart lists). The template's `[LiveCoverageLayer]` section (colormap `viridis`, manual range -59.4 to -29.4) is copied into every boat's live layer: the tiles' `depth` band is the WGS84 ellipsoid height, **positive up**, so a depth range of 0 to 30 m at Portsmouth is -59.4 to -29.4 (`range_min` is the deep end). The map centre is a Qt `QPointF` in Web Mercator metres; `qt_point_variant` writes Qt's own INI encoding of it and is pinned against Qt-written samples. Its directory is deleted on every start, so `reset_settings_root` refuses anything but that exact path (no symlink, marker file present).
- **`camp_launch.py` takes one argument, `hide_left_panel`.** `demo_camp_launch.py` starts the `CCOMAutonomousMissionPlanner` executable directly (`demo_support.camp_node`; rolker/camp#240 asks for more launch arguments); keep the two in step. The demo passes CAMP's `--hide-left-panel` option (launch argument `camp_hide_left_panel`, default true: the left column, logo, ROS link, platforms, mission and layer trees, starts snapped shut so the map has the window). It is per start and never remembered: CAMP persists no splitter state, `MainWindow/state` is toolbars and docks, so `carry_over` carries nothing of it and the operator's own CAMP never sees it. Needs a CAMP with that option (camp `e9a4e38`); an older CAMP refuses to start on an unknown option, so pass `camp_hide_left_panel:=false` there.
- **Window placement needs X11 and `wmctrl`, and cannot be tested here.** `place_windows.py` is tested with a fake `wmctrl`; the real WM_CLASS of CAMP and the `wmctrl -e` behaviour on the owner's window manager are checked at the rehearsal. `demo_manager.py` refuses to start (before any group runs) on Wayland, without `wmctrl`, or with a layout naming a monitor that is not connected, by running `place_windows.py --check`.
- **Extra boats-launch arguments go through `name:=value` after the manager's options** (`run_demo.sh tide_speed_factor:=1`). `demo_manager.py` checks each name against the `DeclareLaunchArgument`s of `demo_boats_launch.py` (`demo_support.declared_launch_arguments`, read at run time) and refuses an unknown one, or one the `boats` group in `demo_manager.yaml` already sets (`boats`, `roster_file`, `enable_joysticks`, `joystick_config`, `lifecycle_guard`), with `THE DEMO DID NOT START` and exit 2. They reach only the `boats` group. The old `demo_launch.py` forwarded any `name:=value` to every included launch without checking.
- **Scorer parameters are generated from the roster**, from the example `coverage_assessment.yaml` installed by the cube repo, into a temporary directory `/tmp/demo_manager_*` that `demo_manager.py` removes on exit. Do not copy the example into this repo: its boat names would become a second roster. `demo_manager.py` reuses `marine_simulation.demo_support.scorer_parameters` (it does not keep its own copy): without the first boat's `map_frame` the scorer waits forever for a plain `map` frame and never assesses.
- **Closing the CAMP window stops the whole demo** (`follows: [camp]` on boats, target_area, scorer and layout in `demo_manager.yaml`; the manager then exits). A second demo is refused by a flock on `~/.local/state/marine_simulation_demo/lock` that `demo_manager.py` takes once for the process lifetime (the launch files its groups run never take it: a lock per group start would be refused on a restart); a CAMP already running is refused by a process scan before any group starts. CAMP's live tile cache is redirected into the same state directory and emptied each start, because it lives outside the QSettings file.
- **Maximised mode never sends a monitor-sized `wmctrl -e`, and checks `_NET_WM_STATE` with `xprop`.** wmctrl -lG offsets a decorated window by its frame once more, so the check takes `_NET_FRAME_EXTENTS` (same xprop call) out of the reported rectangle before the bounds test. mutter treats a client resized to exactly the monitor's geometry as full screen (no title bar) and then ignores the maximise, while the window still covers 100 % of the monitor; so the window goes to a centred half-size rectangle first and is accepted only when maximised and not full screen (found at the live run; the fake desktop in `test_place_windows.py` reproduces the heuristic).
- **`wmctrl -b` reads at most two properties after `add`/`remove`/`toggle`.** A four-property clear silently left `maximized_horz` set; the fake `wmctrl` in `test_place_windows.py` now rejects such a call.
- **The packaged chart grid `US5NH02M.tiff` has no nodata tag and no NaN.** Land and drying cells are negative "depths" (minimum -10), and `mbes_sim` does not ping where `chart_depth < 0`. `build_demo_bathy` keeps that convention: its -9999 nodata appears only outside the chart extent, and `BathyGrid.getDepth` returns `None` there.
- **CCOM GIS 2 m and 16 m image services mark nodata as 3.4e38 by VALUE** (the exported GeoTIFF carries no nodata tag); the 4 m service uses -99999. `demo_bathy` masks anything beyond +-1e4 m. ArcGIS also answers some errors with HTTP 200 and a JSON body, so the fetch checks for a TIFF header and retries.
- **The demo truth grid is generated, not committed** (`ros2 run mbes_sim build_demo_bathy`, see `marine_simulation/README.md`); `demo_boats_launch.py` falls back to the chart grid with a printed message when it is absent.
- **`survey_area` is latched: a publisher must be transient_local, and `ros2 topic echo` needs `--qos-durability transient_local --qos-reliability reliable` to see it.** `publish_survey_area.py` (CAMP project file to `marine_interfaces/SurveyArea`, for the `coverage_assessment` scorer) uses reliable, transient_local, depth 100; a volatile publisher never reaches the scorer. Run it in the root namespace so the topic is `/survey_area`. It reads the file once; restart it to pick up an edit. A standard with `a = b = 0` means "not set" to the scorer (0 % meeting), so the node refuses it.
- **A run-once group (`layout`) is `restart: never`, not a failure when it ends.** A clean exit of the last process of a `restart: never` group sets the group `STOPPED` (detail `exited(0)`), stops only the groups that `follow` it (nothing follows `layout`), and `command start layout` runs it again; a non-zero exit is `FAILED` and logged at ERROR but does not stop the demo. The same rule closes CAMP: the difference is only who `follows` it. Never make a long-running group `restart: never` without checking who follows it, or its normal exit will not be reported as a failure.
- **The helpers the manager and the group launch files share are an installed Python package (`marine_simulation.roster`, `marine_simulation.demo_support`), installed with `ament_python_install_package`.** Import them normally. Do not load them (or `demo_boats_launch.py`) with `importlib.util.spec_from_file_location`: a test (`test_nothing_that_ships_loads_a_module_by_file_path`) fails on it, and a lock kept in a module that is loaded afresh by path on every group start is lost.
- **The target polygon goes to two places from one `--target` file.** CAMP opens it (the outline) and `target_area` publishes it to the scorer; by default both use the installed `config/demo_target_polygon_camp.json`. `survey_area` stays latched, see the earlier bullet.
- **The scorer refuses a target area over `max_raster_cells` (1,000,000 lattice cells, bounding box), so the demo scores at 2 m.** The shipped polygon is 2.5 million cells at the example's `cell_size: 1.0` (`Rejecting SurveyArea 'area0000': polygon spans 2.49846e+06 lattice cells`; found at the first live CAMP run, never by the selftest's small area) and about 625,000 at 2 m. `demo_support.scorer_parameters` therefore overrides `cell_size` with `DEMO_SCORER_CELL_SIZE = 2.0` (named, not an edit of the copied example); CUBE still maps at 1 m. `test_the_shipped_target_polygon_fits_the_scorers_raster_limit` fails when a polygon or cell size no longer fits. A rejected area publishes no assessment at all and the scorer stays `active`, so look for the log line.
- **`asv_sim` integrates drag and yaw damping implicitly and sub-steps long gaps (issue #84).** The explicit scheme this replaced overshot through zero once `dt * drag_coefficient * speed^2 / mass` exceeded about 2 (always after a multi-second stall), grew each step until `speed ** 3` overflowed, and killed the node. Do not go back to `speed += a * dt` with `a` computed from the start-of-step drag. A non-finite state value resets that one platform to rest and logs an ERROR naming it; look for `became nan` in the log if a boat sits still after a stall.

### `asv_sim` stepping parameters (verified against `asv_sim/asv_sim_node.py` and `asv_sim/model.py`)

| Parameter | Type | Default | Range | Effect |
|-----------|------|---------|-------|--------|
| `update_rate` | double, Hz | `20.0` | 0.1 to 200 | One dynamics step per tick of the node's single timer; live, a change replaces the timer. Was a fixed 0.05 s timer |
| `nav_update_divisor` | int | `4` | 1 to 1000 | Navigation outputs (position, orientation, velocity, tide) go out on every N-th update, from inside the update callback, right after that tick's dynamics; nav rate = `update_rate` / N. Was a separate fixed 0.2 s timer (5 Hz), which could fire anywhere relative to the dynamics tick. The demo sets 1: `mru_transform` publishes odom per nav message and `mbes_sim` places each ping at the last odom, so the nav rate spaces the pings along the track |
| `models.<name>.drag_exponent` | double | `3.0` | 1 to 4 | Power of the speed the hull drag follows; the coefficient is re-derived so thrust and drag balance at `max_speed` for any value. 3 = the historical cubic law; 1 = linear, one time constant `max_speed * mass / max_force` for launch and coast-down alike (the demo uses it: 10 s at 100 m/s and 10 m/s²) |
| `models.<name>.max_step` | double, s | `0.1` | 0.001 to 10 | Longest step integrated in one go; a longer gap is split into equal sub-steps no longer than this |
| `models.<name>.max_substeps` | int | `100` | 1 to 10000 | Most sub-steps per update; beyond `max_substeps * max_step` seconds the remainder of a gap is dropped, with a warning (at most one per 5 s per platform) |
| `models.<name>.yaw_time_constant` | double, s | `0.0` | 0 to 60 | Prop drive only: first-order lag the yaw rate follows the rudder with (implicit step, cannot overshoot); 0 is the historical instant response. The prop yaw rate (`rudder_coefficient * water speed over the rudder * sin(rudder) / rudder_distance`, a fixed turning radius so it grows with speed: 373 deg/s at 100 m/s with 0.25) is also capped at `max_turn_rate`, which before only shaped the jet drive |

- **`asv_sim` boats block each other and the bottom (issue #111); contact is resolved inside `Dynamics`, once per integration sub-step, never from the node's update loop.** `Dynamics._step` calls `asv_sim.collision.Collisions.resolve` right after the position and the current are applied; a pass over the platforms after the whole update would tunnel through a shore or a hull after a stalled gap (up to 27 m at top speed in one update). Contact code runs in its own try/except (`Dynamics._resolve_contact`): a bug there is logged once per 5 s and the integrated step stands, it must never look like a numerical excursion (that resets the boat to rest). Boats are indestructible: only position and speed are corrected. Terrain collision exists only when `collision.grid_file` is set (the demo passes the sonars' grid); without it, boats block each other but nothing stops them at a shore. Land, nodata and off-grid cells are walls; a boat that starts aground may move anywhere not shallower. A new obstacle source (charted objects, issue #113) is an object with `correct(step, lat, lon)` appended to `Collisions.sources`. Contact is resolved in hops no longer than half a beam (a long `max_step` is not a tunnelling hole), boats first then terrain, up to three passes; terrain wins in a wedge. Terrain clearance is unclamped for land and `VOID_CLEARANCE` (-1e6) for nodata/off-grid; a boat in the void is not blocked inside it but cannot leave onto land. `geodesic.inverse` loops without bound for near-antipodal points, so `BoatSource` rejects far boats with a flat-earth test before calling it. Dynamics noise (`thrust_noise`, `yaw_rate_noise`) makes a head-on meeting glancing, so two boats slide past each other; tests that want an exact stop set the noise to 0.

### `asv_sim` contact parameters (verified against `asv_sim/asv_sim_node.py` and `asv_sim/model.py`)

| Parameter | Type | Default | Range | Effect |
|-----------|------|---------|-------|--------|
| `collision.boats` | bool | `true` | | Boats block each other; `false` lets them pass through |
| `collision.stop_on_terrain` | bool | `false` | | A terrain contact takes all of the boat's speed whatever the angle (default: it keeps the part along the shore and slides, `speed * (1 - cos^2)`); boats and charted objects always slide. Read once at start. The demo sets it: at 100 m/s a boat sliding along the shore at full speed looked like no collision |
| `collision.enc_dir` | string | `''` | | One S-57 `.000` or a directory of cells, read once with OGR (`asv_sim/charts.py`); empty means no charted objects; unreadable path, unknown class override or cells over 0.5 degree apart raise at start |
| `collision.enc_footprints` | string array | `['']` | | `CLASS=metres` overrides (radius or half width; 0 drops the class); the default is the table in `asv_sim/README.md` |
| `collision.grid_file` | string | `''` | | Bathymetry GeoTIFF read once at start with `mbes_sim.bathy_grid.BathyGrid`; empty means no terrain collision; an unreadable file raises at start |
| `models.<name>.length` | double, m | `4.0` | 0.01 to 1000, not less than `beam` | Hull length (capsule footprint) |
| `models.<name>.beam` | double, m | `1.7` | 0.01 to 1000, not more than `length` | Hull width |
| `models.<name>.draft` | double, m | `0.4` | 0.01 to 1000 | The boat grounds where grid depth + tide is less than this |

- **Charted objects (issue #113) come from OGR on the S-57 cells, not from the C++ `s57_grids` stack (asv_sim keeps its dependency surface small; `python3-gdal` is already `mbes_sim`'s).** The classes follow `marine_charts`'s `S57Dataset::getGrid` lethal list plus the hazards, and add buoys and beacons (the costmap ignores them). Land is left to the bathymetry grid. `UWTROC`/`WRECKS`/`OBSTRN` with a `VALSOU` block only while depth + tide < draft; without one they block at every tide. The cells are installed with the package (`asv_sim/enc`, about 2.3 MB; US5PSMCD ships with its `.001` update, which OGR applies) so the demo needs nothing under `ENC_ROOT`; the demo launch passes `share/asv_sim/enc` (argument `charted_objects`). `collision.enc_dir` must hold the cells of the area only: overlapping cells of different scales are all read. The footprints are choices, not chart data.

Topic: `/asv_sim/collisions` (`asv_sim_msgs/msg/Collision`, reliable, depth 10), one message per contact onset.
