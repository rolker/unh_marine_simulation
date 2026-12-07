# marine_simulation

Scenario launch files and configs that compose the simulation packages. This file
covers the **demo boats** (Ocean Discovery Day, issues #87 and #88): several
simulated boats at once, each driven by its own gamepad; with `--nav` (`enable_nav`) each also
runs the navigation stack, off unless asked for.
The older launch files (`sim_robot_launch.py`, `simulator_launch.py`, ...) are
described in the repository's `.agents/README.md`; the script that starts
`simulator_launch.py` is the next section.

## Starting the ben sim (stopgap)

From a shell with the Rolling chain sourced:

```bash
ros2 run marine_simulation simulator.bash [launch arguments]
```

The script checks that `rmw_cyclonedds_cpp` and `marine_simulation` are installed (exit 2
otherwise), puts the sim on `rmw_cyclonedds_cpp` on this machine's loopback interface only
(`CYCLONEDDS_URI` with `lo` and `ParticipantIndex none`, discovery range `SUBNET`, no static
peers, naming each inherited value it replaces), prints the domain and the join line, and runs
`ros2 launch marine_simulation simulator_launch.py "$@"`, forwarding INT, TERM and HUP (as
TERM) and exiting with the launch's status. Started through `ros2 run`, only INT and TERM
reach it (`ros2 run` forwards no HUP), and a missing `marine_simulation` fails in `ros2 run`
itself before the script starts. Other shells on this machine (a separately started CAMP,
the ros2 CLI, rviz) join with the same `ROS_DOMAIN_ID` and

```bash
source "$(ros2 pkg prefix marine_simulation)/lib/marine_simulation/simulator_env.bash"
```

A shell left on Fast DDS sees nothing. The header of `scripts/simulator.bash` has the
details and its known limits.

**A crutch, not the design.** The script stays only until the sim runs reliably on every
middleware, if that is practical; then it and `simulator_env.bash` are removed. It works
around:

- Fast DDS (the default): Nav2 bringup stalls with separate processes, 0 of 10 bringups
  (ben_project11#35); a plain `ros2 launch` on 2026-12-07 hit it, the BT navigator aborting
  on activation (rolker/unh_marine_navigation#131) and leaving the boat uncommandable.
- rmw_zenoh 0.14.2 defaults: large chart grids are lost under load (rolker/s57_tools#70).
- Cyclone, loopback only, works: 30 of 30 bringups (ben_project11#35), 10 of 10 line runs
  (ben_project11#36).

Running `ros2 launch marine_simulation simulator_launch.py` directly is the opt-out: it uses
whatever RMW the shell has. The script moved here from ben_project11 (`start_ben_sim.bash`,
`ben_sim_env.bash`) in issue 133.

## Whole demo display

One command starts everything on the demo computer: the boats, the coverage
scorer, CAMP with the planned layers (its window and map view come back as the
operator last left them), and any other windows on the right screens. `scripts/run_demo.sh` (installed as
`lib/marine_simulation/run_demo.sh`) is the helper's command: it finds this
computer's files and starts the launch manager (`demo_manager.py`, see "Demo launch
manager" below). That is the only way to start the demo; the desktop icon that
`install_demo_shortcut.sh` makes runs it in a terminal window.

### Helper card

Keep this on paper next to the computer.

```
TO START THE DEMO
  1. Plug in the four game controllers (the lights on them come on). On a
     computer whose USB ports are not labelled, plug them in in this order:
     blue, orange, purple, white.
  2. Double-click the icon "Ocean Discovery Day Demo" on the desktop. A black
     terminal window opens. (No icon: open a terminal, press the UP ARROW key
     once, then ENTER.)
  3. Wait about two minutes. Do not touch the mouse.
     Expect: the big screen shows the map with the harbour and the survey
     box; the four boats appear near the middle; the second screen stays
     as it was. (The very first time on a computer the map window may be small or
     the view off: click the maximise button in its title bar, set the view to
     taste, close the map window, and start again; from then on it comes back
     the same. Once per computer, if the start prints a WARNING about
     auto-maximize, run the command it shows.)
  4. A controller that does not steer its boat: unplug it, plug it back
     in, wait five seconds. If it still does not work, call the number below.
  5. A message starting THE DEMO DID NOT START says in a sentence what is
     wrong (a map window is already open: close it; a cable is unplugged: plug
     it in). Fix that, press ENTER to close the window, and double-click the
     icon again. Anything else strange (a window in the wrong place, a frozen
     map): close the map window, wait for "Press ENTER", press it, and
     double-click the icon again. Still wrong: call.

  6. A second window, rqt ("rqt"), may be open: it shows the coverage score
     and one multibeam profile per boat. It comes up filled in the first time
     on a computer; if you rearrange it, close it and it is remembered.

  7. With the navigation stack on (the demo started with --nav): a boat that
     nobody drives for 30 seconds starts surveying its own part of the survey
     box by itself, and a boat with no controller plugged in does that from the
     start. Touch the stick (or any button) and the boat is yours at once; if
     you leave it alone for 30 seconds it surveys again, from the beginning of
     its part.

TO STOP EVERYTHING: close the map window (the big one). Everything else
shuts down by itself (with the navigation stack on, that takes about a
minute); wait until the terminal window says "Press ENTER to
close this window", then press ENTER. (If that does not work: click the
terminal and press CTRL and C together.)

WHO TO CALL:  <NAME - OWNER TO FILL IN>   <PHONE - OWNER TO FILL IN>
```

The icon runs `run_demo.sh --hold` in a terminal (`--hold` waits for ENTER before the
window closes, so the last message stays readable). The up-arrow fallback is the
command typed last, so type it once yourself first: `~/bin/run_demo.sh` (any copy of
`scripts/run_demo.sh`).

### Setting up a computer (once)

1. `sudo apt install wmctrl` (it is `<exec_depend>wmctrl</exec_depend>`, so
   `rosdep install` also gets it). Window placement needs an X11 session: at
   the login screen choose "GNOME on Xorg"; on Wayland the demo refuses to
   start and says so.
2. Create `~/.config/marine_simulation_demo/` holding:
   - `env.bash`: the line(s) that source the workspace `setup.bash`.
   - `joysticks.yaml`: a copy of `config/demo_joysticks.yaml` with this
     computer's by-path device links (see Gamepads below), or, on a computer
     without labelled ports, a copy of `config/demo_joysticks_plug_order.yaml`
     as it is (the pads drive the boats in the order they are plugged in, and
     any number of pads works).
   - `layout.yaml`: optional; only for windows that need placing (the installed layout
     places none): a copy of `config/demo_layout.yaml` with the monitor names from
     `xrandr --listmonitors`.
   - `target.json`: optional, the saved CAMP file holding the target survey area
     (see "Target area" below).
3. Put the icon on the desktop: `install_demo_shortcut.sh` (installed beside
   `run_demo.sh` in `lib/marine_simulation`; `ros2 pkg prefix marine_simulation`
   gives the prefix). It refuses until `env.bash` exists and gives a working
   `ros2`, because a double click starts with no workspace sourced. Run it
   again if the workspace moves: the icon holds the full path (and a
   `DEMO_CONFIG_DIR` given to the installer). The check starts from a plain
   system `PATH`, so a ROS terminal does not hide a bad `env.bash`. (The file is
   `marine_simulation_demo.desktop` on the desktop; delete it to remove the icon.)
4. Rehearse from a cold boot: start the computer, double-click the icon, and
   check the card above against what appears. This is a human check; the tests
   below cannot do it.

### What the one command does

```bash
export ROS_DOMAIN_ID=42   # run_demo.sh sets 42 unless DEMO_ROS_DOMAIN_ID (0 to 101) is set, e.g. when two people share a host
run_demo.sh                # the helper's command; the options below are passed on
# what it runs, with this computer's files:
ros2 run marine_simulation demo_manager.py --clean-shm \
    --joysticks $HOME/.config/marine_simulation_demo/joysticks.yaml \
    --layout $HOME/.config/marine_simulation_demo/layout.yaml
```

`demo_manager.py` starts the groups under the launch manager: the boats, CAMP (private
settings, emptied tile cache), the target-area publisher, the scorer (its target exists
before it starts), the boat keeper, rqt and, once CAMP is up, the window placement. The groups, their rules and the
profiles are in "Demo launch manager" below.

| Option | Default | Meaning |
|---|---|---|
| `--boats a,b` | the whole roster | Comma separated boat names; the scorer and CAMP's layers follow. |
| `--roster FILE` | `config/demo_roster.yaml` | Boat roster: the only place boat names live. |
| `--joysticks FILE` | `config/demo_joysticks.yaml` (`run_demo.sh`: `~/.config/marine_simulation_demo/joysticks.yaml`) | Gamepad bindings of this computer. |
| `--no-joysticks` | off | Do not start the `joy_linux` drivers. |
| `--nav` / `--no-nav` | off | Run the navigation stack on every boat (see "The navigation stack"); nothing else changes, and the boats stay in `manual`. |
| `--layout FILE` | `config/demo_layout.yaml` (`run_demo.sh`: `layout.yaml` in the config directory) | Window layout of this computer. |
| `--no-layout` | off | Do not move the windows. |
| `--no-keeper` | off | Do not reset a boat that strays off the map (see "Boat keeper"). |
| `--auto-reset` / `--no-auto-reset` | on | With `--nav` and the watchdogs: reset the whole demo by itself when the survey is mostly done and nobody is playing (see "Automatic reset when nobody is playing"). |
| `--camp-fresh` | off | Discard the window and map view CAMP saved when it last closed, for this start (see "First start on a computer"). |
| `--rqt-fresh` | off | Import the shipped rqt perspective again (Survey Coverage and one Ping Profile per boat), replacing the one rqt stored, for this start (see "rqt and the coverage plugin"). |
| `--target FILE` | `config/demo_target_polygon_camp.json` (`run_demo.sh`: `target.json` when present) | Saved CAMP `.json` with the target survey area: CAMP opens it and the publisher sends it to the scorer. |
| `--record` / `--no-record` | on | Record the run's small topics into `~/data/logs/demo/<date-time>/bag` (see "Recording: every run, in ~/data/logs/demo"). |
| `--run-dir DIR` | `$DEMO_RUN_DIR` (`run_demo.sh`: the directory of this run's console log), else a new one under `~/data/logs/demo` | The run directory the bag goes into (made when missing; the bag is a new `bag`, `bag-2`, ... in it). |
| `--record-config FILE` | `config/demo_record.yaml` | What is recorded. |
| `--record-min-free-gb GB` | the configuration's `min_free_gb` (5) | Free disk space below which the demo runs without recording. |
| `--clean-shm` / `--no-clean-shm` | off (`run_demo.sh`: on) | Just before the groups start, run `fastdds shm clean` and remove the empty `/dev/shm/fastrtps_*` files older than 30 s that a killed process leaves (see "When the demo does not come up, or does not stop"). Those files can belong to any ROS process of the same user, on any domain, not only a demo, so this can disturb that work; `run_demo.sh --no-clean-shm` leaves them. |
| `--hold` | off | `run_demo.sh` only (never reaches the manager): wait for ENTER before the script ends, for a terminal window that closes with it (the desktop icon). |
| `--profile NAME` | `demo` | `demo`, `headless` (no CAMP, no placement) or `boats`. |
| `--config FILE` | `config/demo_manager.yaml` | Another manager configuration. |

The CAMP profile and view are `config/demo_camp_profile.conf` and
`config/demo_camp_view.yaml` (an optional override of CAMP's starting view; by default the view
is fitted to the target area, see below).

**Other boats-launch arguments** go after the options in the launch form `name:=value`, to
`run_demo.sh` or `demo_manager.py` alike:

```bash
run_demo.sh tide_speed_factor:=1 current_speed:=0.3
run_demo.sh --boats bluefin,clownfish tide_speed_factor:=0
ros2 run marine_simulation demo_manager.py --profile headless beam_count:=30 ping_interval:=0.5
```

Each name is checked against what `demo_boats_launch.py` itself declares (read from the launch
file, so the list cannot drift), and a name the launch does not declare is refused as `THE
DEMO DID NOT START: tide_speed_fcator:= is not an argument of the boats launch; it has ...`
(exit 2). The six the manager sets itself from its own options (`boats`, `roster_file`,
`enable_joysticks`, `enable_nav`, `joystick_config`, `lifecycle_guard`) are refused too: use `--boats`,
`--roster`, `--no-joysticks`/`--joysticks`, `--nav`/`--no-nav`. A name given twice keeps the last value. The
arguments reach only the `boats` group.

**Closing the CAMP window (or CAMP dying) stops everything and the manager exits**, so
the helper stops the demo by closing the map window.

The manager refuses to start, before anything else runs, and prints `THE DEMO DID NOT
START: <reason>` with exit status 2, when: another demo already holds the lock in
`~/.local/state/marine_simulation_demo`; a CAMP is already running (its settings file is the demo's, and
two CAMPs would fight over it); the joystick, layout or target file is not a file; the target file is not a CAMP project
the publisher accepts (`publish_survey_area.py --check FILE`); an extra `name:=value` argument
is unknown or is one the manager sets itself; the layout is
malformed, names a monitor that is not connected, or the session is not X11 or `wmctrl` is
missing (the same `place_windows.py --check` that `run_demo.sh` makes first and reports as
one sentence). `run_demo.sh` itself refuses, with the same phrase and exit status 1, when
this computer's `joysticks.yaml` is missing (`layout.yaml` is optional), the domain override is not
0 to 101, ROS is not set up, or a map window is open. The scorer's parameters are
generated from the roster (so `--boats a,b` scores exactly those boats) into a temporary
directory (`/tmp/demo_manager_*`) the manager removes on exit. The lock does not outlive the manager: after a
`kill -9` the lock is free but the boats and CAMP keep running, and a second `--profile
headless` would start duplicates of the boats (stop the orphans first).

### Recording: every run, in ~/data/logs/demo

Every start of the demo makes one new directory and records into it, unless `--no-record`:

```
~/data/logs/demo/                  ($DEMO_LOG_ROOT instead, for a test or another disk)
  20261023-093005/                 one per start, named by the local time; never reused
    console.log                    everything run_demo.sh and the manager printed
    bag/                           the recording (rosbag2, MCAP)
      metadata.yaml                written when the recording stops cleanly
      bag_0.mcap                   a new file every 10 minutes (split_seconds)
      bag_1.mcap ...
    bag-2/                         only if the recorder had to be started again
  20261023-093005-2/               a second start within the same second
```

What the 2026 Ocean Discovery Day recordings showed (visitor use, distance and coverage,
autonomy failures, and findings for real operations) is in
[`doc/ocean_discovery_day_2026.md`](doc/ocean_discovery_day_2026.md).

**What is recorded** (`config/demo_record.yaml`, the boats from the roster): per boat the pad
(`/<boat>/joy`), who drives (`piloting_mode` and its per-mode `active` flags, the watchdog's
`demo_watchdog/state`), navigation (`sensors/nav/position`, `orientation`, `velocity`), the
simulator's true pose (`sim/truth_pose`, 30 Hz), throttle and rudder (`control/*`), the helm
manager's output and the autonomy's commands (`marine/control/helm`, `marine/control/cmd_vel`,
`cmd_vel_nav`, `piloting_mode/autonomous/cmd_vel` and `helm`), the mission (`marine/status/mission_tasks`,
`marine/status/mission_manager`, the commands sent to the mission manager), the path
controller's PID state, the collision monitor's state, the global plan of a transit (`plan`,
made rarely), the AIS contacts, `asv_sim`'s resets and diagnostics (throttle, rudder, rpm,
drift angle, sway, tide, current speed and direction) and every lifecycle `transition_event`;
for the whole demo `/rosout` (every node's log), `/tf_static`, `/asv_sim/collisions`, the tide
(`/asv_sim/environment/tide_level`), `/survey_area`, the scorer's `/coverage_assessment`,
the automatic reset's `/demo/demo_auto_reset/state`, `/demo_manager/status` and `command`,
and `/diagnostics`. **Not recorded**: costmaps, maps,
grids and tiles, soundings and detections, point clouds, scans, markers and visualization,
the controller's copy of the plan and the smoothed plan, the behaviour tree log, `/odom`, and
`/tf`: it is 167 Hz and about 43 kB/s, mostly the URDF's jet drive and sonar ram joints, while
the boats' poses are recorded on their own and the map frames are fixed (every boat's map
origin is the target area's centre). `test/test_demo_record.py` checks the list against a
captured four-boat topic list, including what must stay out.

**Privacy.** The demo has no camera and no microphone. The recording holds gamepad inputs
(sticks and buttons, with their times) and the simulator's state; nothing identifies a
visitor.

**Size.** Measured on pickerel, four boats with `--nav`, 2026-10-22: 229 topics, 134 kB/s
serialized; the bag on disk (zstd chunks) 105 to 129 kB/s, about 0.4 to 0.5 GB per hour, 3 to
4 GB for an eight-hour day. The pads are the largest part (about 100 Hz each while they are
being used).

**Disk.** Nothing deletes or overwrites anything under `~/data/logs`: it is data of record.
Instead, the free space is printed at every start (`Free disk space for the logs and the
recording: ...`), and with less than `min_free_gb` (5 GB) free the demo starts without
recording (`WARNING: only ... free ...: NOT RECORDING (the demo runs)`); a recording that
runs the disk down to it is stopped cleanly (checked every 30 s). Console logs before this
change are in `~/.local/state/marine_simulation_demo/console/`, left as they were.

**Stopping.** The `record` group follows CAMP like the others and needs nothing: a recorder
that fails is a FAILED group and the demo runs on. `scripts/demo_record.py` runs
`ros2 bag record` in a session of its own, so ctrl-c and a closed terminal reach only the
script, which passes one SIGINT on and waits for the bag to be closed (rosbag2 closes it on
SIGINT or SIGTERM, but dies on SIGHUP). Launch waits 30 s for that before SIGTERM (its default
is 5), 10 s more before SIGKILL; a recorder closes in well under a second. A recorder that
crashes is started again into `bag-2`, `bag-3`, ... (five times at most), and one whose
script is killed gets SIGINT from the kernel.

**A bag that was cut short** (power loss, `kill -9`): its last file has no index and the
directory may have no `metadata.yaml`. Only what was not yet written is lost (measured: about 3 s at
the end of a 30 s recording killed with SIGKILL); rebuild the index, then read it as usual. The bag directory is data of
record too: copy it first if in doubt.

```bash
ros2 bag reindex ~/data/logs/demo/<run>/bag -s mcap     # writes metadata.yaml
```

**Reading a bag:**

```bash
ros2 bag info ~/data/logs/demo/<run>/bag                 # duration, topics, message counts
ros2 bag play ~/data/logs/demo/<run>/bag --topics /bluefin/joy /bluefin/sim/truth_pose
ros2 bag play ~/data/logs/demo/<run>/bag --start-offset 600 --rate 4
```

Play it on a domain of its own, with no demo running there (the recorded `/rosout`,
`/demo_manager/command` and `sim_reset` are replayed too; leave out what must not reach a
live demo). In Python, `rosbag2_py.SequentialReader` reads it (storage id `mcap`); Foxglove
Studio opens the `.mcap` files directly. The `mcap` command-line tool (`mcap info`,
`mcap recover`) is not installed with ROS; `ros2 bag reindex` does the recovery.

### CAMP starts in a known state

CAMP keeps its view, layer lists and layer settings in a Qt settings file.
(CAMP also starts with its left column snapped shut, CAMP's `--hide-left-panel`, so the map
has the window: `camp_hide_left_panel:=false` on `demo_camp_launch.py` keeps it open. CAMP
never remembers this; it keeps no splitter state.)
The demo gives CAMP its own settings directory (`demo_camp_launch.py`, the manager's `camp` group)
(`XDG_CONFIG_HOME=~/.local/state/marine_simulation_demo/xdg_config`) and writes
that file on every start (from the template, keeping only what CAMP saved of its window
and view, see below), so the operator's own CAMP settings are never read
or changed. The live coverage tile cache, which CAMP keeps outside its settings
file, is moved to `~/.local/state/marine_simulation_demo/live_tile_cache` and emptied
on every start too, so a previous session's tiles are not warm-loaded. Both
directories are guarded: they are only deleted at those exact paths, never through a
symlink, and only when they hold the marker file the demo writes. The file is
`config/demo_camp_profile.conf` (OpenStreetMap as the only background map) plus,
generated at launch:

- **the one bathymetry grid layer's colormap and range.** CAMP makes a map layer of every
  `grid_map_msgs/GridMap` topic it discovers (keyed `CAMP\Layers\<topic>` in its settings), and
  the demo's one CUBE (see [One CUBE, one grid](#one-cube-one-grid)) publishes the fused
  surface of every boat on `/demo/mbes/grid`. The profile's `[BathymetryGridLayer]` section (not
  a CAMP section: it is written into that layer's `MapItem` group) seeds it visible with
  `colormap=viridis` and a **manual** range of -59.4 to -29.4 m, written on every start (what
  the operator changes in CAMP's colormap menu is not kept, only the window and view are). CAMP
  reads these keys in `GridMap::readSettings`: `colormap`, `range_mode` (`manual`; without it
  CAMP stretches the palette over each message's own extents, so the colours would shift as
  the survey grows), `range_min`, `range_max`, `visible`, and the bathymetry render mode's keys
  (`render_mode=bathymetry`: CAMP draws one composite of the grid's `elevation` and
  `uncertainty` layers, the colour with a hill shade under it, and the CUBE uncertainty shown as
  quality against the demo's survey standard, the same `a = 0.5 m, b = 0.013` IHO S-44 test the
  scorer applies, with `water_surface=-29.4` giving the depth: to standard is the full colour,
  up to twice the allowance it greys out, up to four times it fades to a quarter opacity, so a
  first ping is faint and grey and repeat passes firm up and colour in; see CAMP's
  `docs/bathymetry_render_design.md`). The numbers are negative because the
  grid's `elevation` layer is the seabed's height in the `demo_survey` frame, which like every
  `<boat>/map` is anchored at WGS84 ellipsoid altitude 0 (`mru_transform`'s `MapFrame`), so it
  is the ellipsoid height in metres, positive up, not a depth: over 17 m of water at Portsmouth
  it reads about -46 m. The sea surface is at about -29.4 m there (measured from a demo run's
  tiles against the chart grid), so -29.4 down to -59.4 is 0 to 30 m of water, the Ping
  Profile's range, with the deep end first: viridis then runs dark (deep) to light yellow
  (shallow), a perceptually uniform ramp whose luminance rises monotonically. The surface height
  is a property of the Portsmouth site (geoid separation), so another site needs its own two
  numbers. The other GridMap topics CAMP would also show, the CUBE's `tiles` and the scorer's
  `coverage_grid`, are written `visible=false`, and the CUBE's live coverage (tile) layer, which
  CAMP makes of its `coverage_catalog`, is written switched off and hidden: the demo draws the
  grid, not the over-the-horizon tile stream (a 5 s catalog, best-effort pushes, catch-up
  requests), so a ping shows on the map within the grid publish interval (0.5 s) plus the render.
  The template's `[RosLayers] default_visible=false` (a CAMP setting, `camp_map/ros/layer.cpp`)
  makes every other layer CAMP discovers (a GridMap or OccupancyGrid topic, a marker topic, a
  `coverage_catalog`) start hidden unless the file names it visible, so the display is
  **predefined**: what shows is what this file says, at every start, whatever else is published
  (nav2's costmaps with `--nav`, say). CAMP persists a layer's `visible` and `opacity` under
  `MapItem/<key>` when it closes, for discovered ROS layers as for file layers, but the demo
  rewrites that file every start and carries only the window and view over, so a layer toggled
  during a run is back to the file's state at the next. A hidden GridMap or OccupancyGrid layer
  holds no ROS subscription (it resubscribes when shown), and a live coverage layer that is not
  enabled never subscribes, so hidden layers cost nothing.

- **CAMP's AIS layer, hidden.** CAMP draws every `marine_ais_msgs/AISContact` topic it sees
  under one top-level, non-removable layer named `AIS` (its settings key
  `CAMP\Layers\AIS`, the layer's item path; [RosLayers] `default_visible` does not apply to it,
  it is not a discovered layer). With `--nav` the demo's simulated AIS (`demo_ais`, see
  [The boats see each other](#the-boats-see-each-other-simulated-ais)) reports every boat, so
  CAMP would draw a second marker on each boat, moved every report, which reads as boats
  jumping. The profile writes `CAMP\Layers\AIS\visible=false` on every start
  (`demo_support.CAMP_HIDE_AIS`; `camp_hide_ais:=false` on `demo_camp_launch.py` leaves the
  layer to CAMP's default, shown). Ticking it on in CAMP's Layers tab shows the contacts for
  that run. The key was checked against what a private, offscreen CAMP writes when it quits.
  The template must not set this key itself (the start refuses it).

- **what CAMP remembers.** When CAMP closes it saves its window (`MainWindow/geometry`,
  `MainWindow/state`, which include maximised or not) and its map view
  (`MainWindow/mapCenter`, `MainWindow/mapScale` and the `[MapView]` section). On every start
  the previous file, if there is one, is read first and those lines are carried into the new
  one **exactly as CAMP wrote them** (the geometry is a Qt-escaped byte array and is never
  re-encoded). Everything else comes from the template every start, so a layer toggled in CAMP
  resets, and the tile cache is still emptied. **Needs a CAMP with rolker/camp#242** (its
  resize anchor keeps the map centre): without it the window comes back as saved but the view
  shifts when the window is maximized or resized at startup. A view is kept only whole (centre and scale
  together); a saved file that cannot be read makes it a first start, with a note in the log
  (`CAMP window and view from its last run: ...`). `--camp-fresh` discards the saved window and
  view for that start.
- the map view, **only on a first start (nothing saved yet) or with `--camp-fresh`**: `MainWindow/mapCenter`, `MainWindow/mapScale` and the matching
  `MapView/mapView/*` keys. The centre is the middle of the boats' start
  positions (or `lat`/`lon` in `config/demo_camp_view.yaml`), converted with
  CAMP's own Web Mercator formula; the scale is `scale` in that file. By default
  (`camp_view: {}`, as shipped) neither is used: the view is **fitted** to the target
  area, the centre being the middle of the polygon's bounding box and the scale the
  largest that shows all of it with a 12.5 % margin on every side, for the window the
  layout file gives CAMP (its `rect`, or the size of the monitor it is maximised or full
  screen on, read with `xrandr`; 1920x1080 is assumed, and logged, when that cannot be
  read). The map widget is taken as the window minus 15 % of the width for CAMP's side
  panel and 200 px for the bars above it, on purpose a little small. The target is the
  file CAMP opens and the publisher sends to the scorer. Giving `scale` (with optional
  `lat`/`lon`) in the view file overrides the fit and is used exactly as written. The
  chosen view is logged as `CAMP map view: ...` at start. CAMP stores
  the centre in map units, so the value in the settings file is exact and the same
  on every start. What the helper sees can differ: CAMP applies the centre at its
  first window size and the window is then maximised, which may shift the
  map (rolker/camp#242). Check the view at the rehearsal.
- nothing per boat: the boats' platforms come from `/marine/platforms` and need no settings.

Everything else CAMP would restore (chart, raster and vector lists) is left out on purpose,
so exactly these layers show and nothing else. The window size, position and panel
arrangement are CAMP's own, saved and restored as described above; the window layout below
does not place CAMP.

Known limits of this approach:

- OpenStreetMap tiles need internet. Without it the background is blank.
- `XDG_CONFIG_HOME` is changed for the whole CAMP process, not only its settings, so
  anything else CAMP or Qt reads from `~/.config` (platform theme, fonts) is not
  seen; look and feel can differ from the operator's CAMP. Check at the rehearsal.
- The fitted view assumes CAMP's panel and bars take 15 % of the width and 200 px of the
  height; check at the rehearsal that the whole polygon shows with a margin, and set
  `scale` in `config/demo_camp_view.yaml` if it does not.
- The grid layer key (`CAMP\Layers\demo\mbes\grid`) follows CAMP's `GridMap::itemID()` and was
  checked by reading the settings back with Qt; the live layer key pattern was read from a real
  CAMP settings file. The rehearsal confirms both match this graph.
- The file is only the first source of truth for the layers: an operator who
  changes them in CAMP during the demo changes only that run.
- `camp_launch.py` takes no arguments, so `demo_camp_launch.py` starts the CAMP
  executable itself (rolker/camp#240 asks for launch arguments).

### rqt and the coverage plugin

The manager's `rqt` group (`demo_rqt_launch.py`) starts rqt on a perspective generated for the boats
that are run (`--boats`, `--roster`); for the whole roster it is the shipped
`config/demo.perspective`: **Survey Coverage** (`rqt_coverage/CoveragePlugin`, topic
`coverage_assessment`) and one **Ping Profile** (`rqt_ping_profile/PingProfilePlugin`) per roster
boat, titled with the boat's name, on the full topic `/<boat>/sensors/mbes/detections`, fixed
depth range 0 to 30 m (the range the bathymetry grid layer in CAMP uses, so the two displays
cover the same 30 m of water at Portsmouth; the numbers differ, see above; the plugin draws
the platform's colour itself). The file is generated from the roster by
`python3 -m marine_simulation.demo_perspective config/demo_roster.yaml config/demo.perspective`,
and `test_demo_perspective.py` fails when it no longer matches the roster. It also carries a
window arrangement (`mainwindow` geometry, dock state, toolbar areas): the generated file takes
the one rqt stored for the newest earlier `@demo-*.perspective` in `ros.org/rqt_gui.ini` (newest by
the generated file's time in the state directory), else the shipped seed in
`demo_perspective_seed.py` (the operator's vertical column, regenerated with
`python3 -m marine_simulation.demo_perspective --seed-from <rqt_gui.ini> <@demo-....perspective>`),
so a changed plugin set comes up as the operator left it and the hash of the content, which names
the file, never includes the arrangement. `--rqt-fresh` resets the plugins' settings and keeps the
arrangement.

How rqt names it (read from `qt_gui` in Jazzy and checked live): `--perspective-file` imports the
file as a **hidden** perspective named `@` plus the file name; an existing one of that name is
replaced; it is not listed in the Perspectives menu and is not made rqt's current perspective, but
it is saved in `ros.org/rqt_gui.ini` when rqt exits like any other. The group writes the
perspective for the boats it runs to `~/.local/state/marine_simulation_demo/rqt/demo-<hash>.perspective`
(the hash is of the content), so the imported name is `@demo-<hash>.perspective`. It starts rqt with
`--perspective-file` on a **first start** (the operator's `ros.org/rqt_gui.ini` holds no perspective of
that name: the first run on a computer, a different set of boats, a changed layout; a plain `demo`
perspective left by an older version is ignored) or with `--rqt-fresh` (the first start of the group
in that session only, like `--camp-fresh`), and with `--perspective @demo-<hash>.perspective` after, so
rqt keeps the geometry and changes per set of boats. One log line says which way it was started.
If the settings file cannot be read or the perspective cannot be written, rqt starts without the
demo perspective (a log line says why) and the demo goes on. A perspective rqt saved half-way (a
kill during the write) comes back empty: start once with `--rqt-fresh`. rqt runs on the operator's
normal settings (`ros.org/rqt_gui.ini`), not on the demo's wiped-per-start home.
`--lock-perspective` is not used (the menu is needed to rearrange the plugins, and the close
button is how the operator closes the window), and the window is not placed. To get the shipped
arrangement back after rearranging, start once with `--rqt-fresh`.
The coverage plugin's default topic
`coverage_assessment` resolves to the scorer's
`/coverage_assessment` (type `marine_interfaces/msg/CoverageAssessment`, transient local), which
the headless run of this branch showed publishing with no namespace, so nothing needs to be set in
its config dialog; the plugin tolerates a scorer that comes up late. rqt has no `requires` and
stops with CAMP; closing rqt by itself does not stop the demo. rqt is started with
`--force-discover` because it caches its plugin list in its settings: without it a plugin package
built after the first rqt start (for example `rqt_ping_profile`) would not appear in the Plugins
menu.

### Setting up the demo computer

A checklist for one computer, the Ubuntu 24.04 desktop with an RTX 5080 and the four GameSir G7 SE
pads that runs the demo at the event, in the order to do it. "Checked" means checked on the dev
host on 2026-10-14; the steps marked **on the machine** depend on the hardware and have to be
checked there. "Setting up a computer (once)" above is the per-user part (the files in
`~/.config/marine_simulation_demo`); this is the machine under it.

1. **X11 session.** The window placement and CAMP's saved geometry need X11 (position
   persistence broke on Wayland). Ubuntu's `61-gdm.rules` makes GDM prefer Xorg once an nvidia
   driver of version 470 or later binds; check at the login screen, with the gear menu, that the
   session is the Xorg one and not Wayland before logging in. Set the display layout **after** landing on X11:
   GNOME keys saved monitor layouts on connector names, and those differ between the two
   sessions (`HDMI-0`, `DP-2` on nvidia X11, `HDMI-1`, `DP-3` on Wayland), so a layout made on
   Wayland is not found on X11. Copy `~/.config/monitors.xml` aside before changing it: mutter
   keeps one backup generation only.
2. **nvidia driver (on the machine).** The dev host runs the 615 open driver; the RTX 5080 may
   need a newer one than that. Install the driver the machine needs and check `nvidia-smi` and
   the Xorg session (step 1) before the kernel work below.
3. **A kernel with the G7 SE fix, and the kernel parameter.** The pads enumerate as
   3537:10a0 and, without the fix, fall back to HID mode: no rumble, and joystick numbers that
   no longer match `config/demo_params.yaml`. The fix is the `r` letter of `usbcore.quirks`
   (`USB_QUIRK_WINDOWS_CONFIG_REQ_SIZE`), in mainline 7.2 and in stable 6.18.45 and 7.1.9
   onward; Ubuntu's 6.8 and HWE kernels do not have it. Checked with mainline 7.2.6 from
   [kernel.ubuntu.com/mainline](https://kernel.ubuntu.com/mainline/): with the parameter below,
   the pads bind `xpad`, rumble works and the joystick numbers match `demo_params.yaml`.
   - `usbcore` is built into the kernel, so `modprobe.d` cannot set it. Put
     `GRUB_CMDLINE_LINUX_DEFAULT="$GRUB_CMDLINE_LINUX_DEFAULT usbcore.quirks=3537:10a0:r"` in
     `/etc/default/grub.d/gamesir-g7se.cfg`, run `sudo update-grub`, reboot, and check
     `cat /proc/cmdline` shows it.
   - The mainline debs do not install on 24.04 as they are. Their maintainer scripts call
     `run-parts` with two directories and Noble's `run-parts` takes one: repack the image,
     headers and modules debs under `fakeroot` (`dpkg-deb -R`, drop the
     `/usr/share/kernel/*.d` argument from the scripts in `DEBIAN/`, `dpkg-deb -b`).
   - The kernel is built with gcc-15 flags, so the nvidia DKMS module fails with the default
     compiler. Build it with gcc-14: `sudo apt install gcc-14`; write
     `override CC = gcc-14` into `/usr/src/linux-headers-<version>/.kernelvariables`;
     `sudo dkms install nvidia/<driver version> -k <kernel version>`; then
     `sudo dpkg --configure -a` (it reruns the initramfs and `update-grub` that the failed
     build skipped). Until that finishes there is no boot entry for the new kernel.
   - Cold-boot check: with all four pads plugged in before power-on, `ls /dev/input/js*`
     shows `js0` to `js3` and `lsusb -t` shows `Driver=xpad` under each pad.
4. **ROS 2 Jazzy and the workspace.** Install ROS 2 Jazzy, clone the workspace and run
   `make build` from its root. `make build` does not install apt packages: install them with
   `rosdep install --from-paths src --ignore-src -y` from the layer directory (it resolves this
   package's `exec_depend`s: `ros-jazzy-joy-linux`, `wmctrl` and the rest).
5. **GNOME auto-maximize.** `gsettings set org.gnome.mutter auto-maximize false` once for the
   demo user (see "First start on a computer").
6. **The per-machine files** in `~/.config/marine_simulation_demo/`: `env.bash` (sources the
   workspace `setup.bash`) and `joysticks.yaml`. The by-path device names hold the PCI address
   of the USB controller, so fill `joysticks.yaml` on this computer with all four pads in their
   final ports (see Gamepads). Or use the plug-order file
   `config/demo_joysticks_plug_order.yaml`, which binds `/dev/input/js0` to `js3` in plug
   order and needs no labelled ports. The desktop icon comes from
   `install_demo_shortcut.sh` (see "Helper card").
7. **First starts.** CAMP first (see "First start on a computer"), then rqt: it imports the
   shipped perspective by itself on a first start (see "rqt and the coverage plugin") and shows
   Survey Coverage and the four Ping Profiles; rearrange them once and close rqt. Then the
   **cold-boot check** with all four pads attached at power-on: power the computer off, plug
   the pads in, power on, log in on X11, start the demo, and check the helper card against
   what appears.

### First start on a computer

CAMP has nothing saved on a new computer, so its first window is the default size with the
fitted view. Start the demo (`run_demo.sh`), click the **maximise button in CAMP's title bar**,
set the view the way it should come up (zoom and pan), and **close CAMP**, which stops the demo.
Start it again: CAMP comes back maximised on the same view, and every later start does too.
On a GNOME computer run `gsettings set org.gnome.mutter auto-maximize false` once for the demo
user (undo with `true`): GNOME otherwise maximizes any new window that covers about 80 % of the
work area when it first appears, so a CAMP window you left big but not maximized would come
back maximized, over rqt. `run_demo.sh` prints a one-line warning with this command when the
setting is still `true` (it never changes it, and the demo starts anyway).

To forget it (a different screen, a bad view saved), start once with `--camp-fresh` (it applies to the first start of the CAMP group in that session only; a manager restart of the group keeps what CAMP saved since). If CAMP is killed or crashes it never saves, and the next start generates the view again (the generated profile carries a marker comment that CAMP's own save removes). A computer that already has its own `~/.config/marine_simulation_demo/layout.yaml` with a `camp` entry still places CAMP: delete that entry (an empty `windows: []` is fine; `run_demo.sh` no longer needs the file at all: without `~/.config/marine_simulation_demo/layout.yaml` nothing is placed). The saved
window and view are CAMP's own settings file under
`~/.local/state/marine_simulation_demo/xdg_config/`.

### Window layout

`config/demo_layout.yaml` places no window by default: CAMP is deliberately not placed (it
remembers its own window, see above), and the scoreboard does not exist yet. A layout with no
windows is a no-op: `place_windows.py` exits 0 at once (no session, tool or wait needed) and the
`layout` group finishes cleanly. The file shows how to add an entry for a window that does need
placing. Each entry names a window (by WM_CLASS
and/or title), a monitor (as `xrandr --listmonitors` names it) and either
`maximized: true` (fills the monitor's work area and keeps the title bar with its Close
button, so the operator never needs a keyboard shortcut), `fullscreen: true` (covers the whole
monitor, no title bar) or a `rect` in pixels from that monitor's top left corner; exactly one
of the three. A maximised window counts as in place when it lies on its monitor and covers at
least 85 % of it (a geometry check, like the other two). The
example leaves an entry for the scoreboard (not built yet) as a comment.
`scripts/place_windows.py` waits for the windows (90 s by default, one deadline for
all), takes the newest window that matches, clears its full screen and maximised
state, moves it with `wmctrl` (a maximised window is first moved to a rectangle inside the monitor, never to the monitor's exact size, which mutter takes for a full screen request), checks the geometry (and for a maximised window its `_NET_WM_STATE` with `xprop`: maximised and not full screen) and moves it once more if the
application resized itself, and exits non-zero naming any window it could not
place. It runs as the manager's `layout` group, a **run-once** group: it starts when
CAMP is running, and a clean exit just ends the group (status `STOPPED`, detail
`exited(0)`; nothing else stops). A failure makes the group `FAILED`, logged at ERROR
level, and the launch file prints `*** THE WINDOWS ARE NOT IN PLACE ... ***`; the rest of
the demo keeps running. `launch_manager_proto command start layout` places the windows
again, after `clear-failure layout` when it failed.
`place_windows.py --check --layout FILE` only checks the session, tools, layout
and monitors. A window that is closed and reopened by hand is not placed again
(close the map window to stop and start the demo again instead).

### Boat keeper

A boat sent out of the harbour at full throttle leaves the map and is lost to its driver.
`demo_boat_keeper.py` (the manager's `keeper` group, `requires: [boats]`, stops with CAMP)
watches every boat's navigation fix and, when a boat has been outside the allowed region
for `grace_s` (3 s), publishes `true` on `/asv_sim/<boat>/sim_reset`, which puts the boat
back at its roster start, at rest, with any pending stick command dropped. The region is
the target survey area of the CAMP file (every area in it) grown by `margin_m` (400 m), in
a local metric frame about the area's centroid. After a reset the boat is left alone for
`cooldown_s` (5 s); a fix older than `stale_s` (5 s) counts for nothing and the keeper
warns once that the fixes stopped. One INFO line names each reset and how far out the boat
was. `--no-keeper` takes the group out of every profile; the numbers go on the command
line as launch arguments of the keeper group's launch, e.g. `margin_m:=600`, or with
`ros2 run marine_simulation demo_boat_keeper.py --ros-args -p margin_m:=600.0` by hand.
The node refuses to start on a target file it cannot read or whose area is degenerate.

### Target area

The target polygon is drawn in CAMP and saved as a `.json` project file. The demo uses
`config/demo_target_polygon_camp.json` unless `--target FILE` is given (`run_demo.sh` passes
`~/.config/marine_simulation_demo/target.json` when it exists). The same file goes to
two places: CAMP opens it, which shows the outline, and the manager's `target_area` group
runs `publish_survey_area.py` on it, which sends it to the scorer on the latched
`survey_area` topic. The scorer's group `requires` the publisher, so it never starts without a
target; a file the publisher refuses makes `target_area` `FAILED` and the scorer waits,
`BLOCKED`, naming it.

**The demo scores on a 2 m lattice.** The scorer refuses a target area whose bounding box has
more than `max_raster_cells` (1,000,000) lattice cells. The shipped polygon (1.77 km², a box of
about 1408 x 1774 m) is 2.5 million cells at the example's 1 m and about 625,000 at 2 m, so the
generated scorer parameters set `cell_size: 2.0` (`demo_support.DEMO_SCORER_CELL_SIZE`), the
cell the one CUBE maps at too (`demo_cube_launch.py`'s `cell_size`), so the scorer never
resamples. A test fails if the shipped polygon no longer fits, so a larger
polygon (or a smaller scoring cell) is caught in CI and not at the event. For your own
target, check the box: (north-south metres / cell) x (east-west metres / cell) must stay
under 1,000,000.

### Checks

```bash
./simulation_ws/test.sh marine_simulation          # unit tests and lint
# the manager's headless profile (boats, target area, scorer; no CAMP, no windows; needs the
# datum grids and no gamepads):
ros2 run marine_simulation demo_boats_selftest.py --start-launch --demo --boats bluefin,clownfish
```

`--demo` starts `demo_manager.py --profile headless` instead of the boats launch, then
checks the boats as usual and that `coverage_assessment` becomes active and assesses a target
area the self-test publishes itself. Not covered by any test: CAMP's real window class, the
`wmctrl` calls on a live desktop, the `layout` group after a real CAMP is up, the target
file opening in CAMP, the view after the window is maximised, and the cold-boot
rehearsal. `~/.local/state/marine_simulation_demo` stays after the demo ends (settings,
tile cache, lock); it is small and reset on every start, so there is no need to delete it.

## Demo boats

```bash
# keep the demo off other people's ROS graph (any free domain id, 0 to 101)
export ROS_DOMAIN_ID=42

# four boats, a gamepad each: needs the joy_linux driver and a joystick file
# copied and edited for this host (see Gamepads below), because the shipped
# config/demo_joysticks.yaml holds placeholder paths and the launch refuses them
ros2 launch marine_simulation demo_boats_launch.py joystick_config:=$HOME/demo_joysticks.yaml

# no gamepads: drive them with fake joystick messages, or not at all
ros2 launch marine_simulation demo_boats_launch.py enable_joysticks:=false

# check the whole thing without hardware (starts and stops the launch itself)
ros2 run marine_simulation demo_boats_selftest.py --start-launch

# the whole demo (boats, CAMP, target area, scorer, window placement), which stops everything
# when CAMP is closed: run_demo.sh, i.e. the launch manager (see "Demo launch manager" below)
ros2 run marine_simulation demo_manager.py --no-layout
```

The launch starts about 47 processes (the one CUBE is the `cube` group's, not a boat's) and
other ROS machines on the network
may share the default ROS domain, so run the demo, the self-test and any
`ros2 topic` checks on a private `ROS_DOMAIN_ID` and leave discovery at its
default (see the self-test notes below for why not `ROS_LOCALHOST_ONLY`).

**Host requirement: datum grids.** Each boat's `chart_datum` node loads the
geoid grid `~/data/world/datum/geoid/us_noaa_g2018u0.tif` and the VDatum grids
`~/data/world/datum/vdatum/*_mllw.gtx`.
Without them it only logs a warning and never publishes `<boat>/chart_datum` or
`<boat>/chart_datum_mhhw`, so the rest of the launch would look healthy while
every TF tree stays incomplete. The launch therefore refuses to start when the
geoid grid or a `*_mllw.gtx` file is missing.

One `asv_sim` node simulates every boat. Each boat also has its own namespace,
TF frame prefix and these nodes (the lifecycle ones start from the same per-node
launch files the real boats use): `robot_state_publisher`, `joint_state_publisher`, `mru_transform`,
`sea_surface_estimator`, `chart_datum`, `asv_helm`, `helm_manager`,
`platform_sender`, `mbes_sim`, `detections_to_pointcloud` (in `<boat>/sensors/mbes`),
`joy_to_helm`, and with joysticks on a `joy_node` (the `joy_linux` driver). There is no CUBE
per boat: every boat's point cloud goes to the one `cube_bathymetry` of the whole demo (see
[One CUBE, one grid](#one-cube-one-grid)). There is no `udp_bridge`, `command_bridge` or
`s57_grids`; `mission_manager` and nav2 run only with `enable_nav`
(see [The navigation stack](#the-navigation-stack)).

The venue is Portsmouth Harbour. The simulated multibeams sample the demo truth grid
(see [Demo truth bathymetry](#demo-truth-bathymetry)) when it has been built, and the packaged
5 m chart grid `mbes_sim/data/US5NH02M.tiff` otherwise.

### Launch arguments

| Argument | Default | Meaning |
|---|---|---|
| `boats` | empty (every boat) | Comma separated boat names to run. A boat keeps its roster position, so its pad does not change with the subset. |
| `roster_file` | `config/demo_roster.yaml` | Boat names, platform colours, start poses. |
| `joystick_config` | `config/demo_joysticks.yaml` | Joystick device links; copy and edit per host. |
| `enable_joysticks` | `true` | Start a `joy_linux` driver per boat. `joy_to_helm` runs either way, so `sensor_msgs/Joy` on `<boat>/joy` drives the boat. |
| `enable_nav` | `false` | Run the navigation stack on every boat: `mission_manager` and the real `ben_project11` nav2 bring-up. See [The navigation stack](#the-navigation-stack). |
| `nav_composition` | `true` | With `enable_nav`: compose each boat's nav2 servers into one container (`demo_nav2_composed_launch.py`) instead of one process per server (`ben_project11`'s bring-up with `use_composition: False`, as on the boat). |
| `enable_ais` | `true` | With `enable_nav`: the boats see each other as simulated AIS targets (`/demo/demo_ais`) in both costmaps of every boat (`ais_layer`); planned transits go around them, survey lines do not. See [The boats see each other: simulated AIS](#the-boats-see-each-other-simulated-ais). |
| `enable_auto_reset` | `true` | With `enable_nav` and `enable_watchdog`: run the automatic reset (`/demo/demo_auto_reset`). See [Automatic reset when nobody is playing](#automatic-reset-when-nobody-is-playing). |
| `enable_depth_contour` | `true` | Draw in CAMP the line where the truth grid holds 1 m of water at the current tide (`/demo/demo_depth_contour`, layer `/demo/depth_contour`). See [The 1 m line follows the tide](#the-1-m-line-follows-the-tide). |
| `auto_reset_coverage_threshold` | empty | The covered fraction of the target area (0 to 1) at or above which the automatic reset may fire. Empty: `config/demo_params.yaml` (0.7). |
| `auto_reset_hold_s` | empty | Seconds every boat must have been autonomous without a break. Empty: `config/demo_params.yaml` (30). |
| `auto_reset_min_interval_s` | empty | Seconds at least between two resets. Empty: `config/demo_params.yaml` (120). |
| `charted_objects` | `true` | The piers, pontoons, piles, buoys, beacons, rocks and wrecks of the ENC cells installed with `asv_sim` (`share/asv_sim/enc`) block the boats; `false` leaves them out. |
| `tide_speed_factor` | `248` | Multiplier on the tidal constituent speeds. 248 = one M2 cycle every 3.0 minutes (M2 is 28.984 degrees per hour, a 745.2 minute cycle; 745.2 / 248 = 3.005 min), so an audience sees a whole tide; 10 = about 75 minutes; 1 = real time; 0 = a frozen tide. A 3 minute tide floods and dries the flats of the truth grid in that rhythm (a boat grounds where depth plus tide is under its draft); the boat keeper and the joystick watchdog do not look at the tide; the rqt tide panel shows the cycle. |
| `current_speed` | `0.0` | Water current in m/s. `asv_sim` itself defaults to 1.0 m/s toward 090, which drifts an undriven boat east at about 2 knots. |
| `mbes_grid_file` | empty | Ground-truth bathymetry the simulated multibeams sample. Empty means `$MBES_DEMO_GRID`, else `~/data/sim/mbes_truth/portsmouth_demo_utm19n_land20.tif` (the demo truth grid, land raised above the tide) when it exists, else `~/data/sim/mbes_truth/portsmouth_demo_utm19n.tif` (the grid as built, whose land floods at high water; with a warning naming `raise_demo_land`), else `mbes_sim/data/US5NH02M.tiff` (the launch prints which and why, on stderr). An explicit path must be a file. See [Demo truth bathymetry](#demo-truth-bathymetry). |
| `ping_interval` | `0.1` | Seconds between simulated multibeam pings (10 Hz: a ping every 2 m, one CUBE cell, up to 20 m/s; faster driving leaves visible gaps, on purpose). |
| `beam_count` | `60` | Beams per ping. At the demo's 2 m CUBE cells a 150 degree swath is about 96 m wide in 13 m of water, so 60 beams is 1.6 m across-track spacing, still finer than a cell everywhere shallower than about 25 m, and it halves the sounding rate into the one CUBE. |
| `attitude_latency` | `0.1` | Seconds the attitude and heading `mbes_sim` lays its swath from lag the truth (its `attitude_latency`; 0 = none, must not be negative). The sonar is positioned from the simulator's true pose (`<boat>/sim/truth_pose`, every dynamics update, 30 Hz in the demo) while the navigation fixes come every 3rd update (10 Hz, `asv_sim` `nav_update_divisor`): the soundings projection sees only the fixes and interpolates between them, so a hard turn at speed costs data quality through navigation error, and with a latency the outer beams move by about yaw rate times latency times range. |
| `sonar_max_range` | `120.0` | Metres: a beam whose range to the seabed is longer is dropped by `mbes_sim` (`max_range`), and `detections_to_pointcloud` drops a detection beyond the same range (`maximum_range`, whose own default is 12000 m; `minimum_range` stays at its default of 0). At 150 degrees the outer beam is 75 degrees from the vertical and the heel of up to 25 degrees in a turn tilts one edge of the fan to the horizon: the beams just inside it, at 80 to 89 degrees, reach the seabed hundreds of metres out and land stray soundings. 120 m keeps every beam to about 80 degrees in 20 m of water and about 84 in 13 m. Must be positive. |
| `sonar_max_incidence` | `85.0` | Degrees from the vertical, after the attitude, beyond which `mbes_sim` drops a beam before casting it (`max_incidence_deg`); more than 0, at most 90. |
| `swath_angle` | `150` | Full swath angle of the simulated multibeam in degrees, more than 0 and less than 180 (`mbes_sim` alone defaults to 120). The swath half width is depth times tan(angle / 2): at 150 degrees a boat in 13 m of water paints a strip about 96 m wide, against 45 m at 120. Live on each boat: `ros2 param set /<boat>/mbes_sim swath_angle 160.0`. |
| `lifecycle_guard` | `true` | Run a guard process that takes any boat lifecycle node a lost `change_state` reply left behind to `active` (issue #96). Turn it off when the launch manager runs this launch: it is the one writer then. |

The launch refuses to start (with the reason) when a boat name is unknown or
repeated, a roster value is not a finite number in range, the joystick list does
not match the roster, two boats share a pad (also when two links resolve to one
device), a configured pad is missing (unless the joystick file says
`when_missing: wait`, see "Plug-order mode" below) or its link resolves to something other than
a `jsN` node (the `-event-joystick` link), `when_missing` is anything but
`refuse` or `wait`, `joy_linux` is not installed,
`deadzone` is outside [0, 1) or `autorepeat_rate` is 2 Hz or less, a boolean
argument is anything but `true`/`1`/`yes`/`on` or `false`/`0`/`no`/`off`,
an explicit `mbes_grid_file` (or `$MBES_DEMO_GRID`) is not a file, `beam_count` or `ping_interval` is
not positive (or not finite), `swath_angle` is not between 0 and 180 (both excluded), `tide_speed_factor` or `current_speed` is negative
(or not finite; 0 is allowed for both), the datum grids above are missing, or
`enable_nav` is true and `mission_manager`, `ben_project11` or `nav2_bringup` is not installed. It also refuses a truth grid GDAL cannot read or whose CRS is not projected in metres, and prints a warning for every boat whose start position has no water in the grid (the sonar publishes nothing there).

### The roster is the only place boat names live

`config/demo_roster.yaml` lists the boats in controller order: `name`, the colour
of the `pad` that drives it, the platform `color` CAMP draws, and the start pose
(depths from `US5NH02M.tiff` are recorded in the file). The launch derives
everything else from it: namespaces, TF frames (`<name>/base_link`, `<name>/map`,
`<name>/odom`, `<name>/map_tide`, `<name>/chart_datum`, ...), the `asv_sim`
platform (including `mru_frame: <name>/motion_sensor`), and the `platform_sender`
name, which is the tab title in CAMP (CAMP makes one tab per `/marine/platforms`
platform name). The size CAMP draws each boat at is not in the roster: the launch
reads `models.demo.length` and `models.demo.beam` from `asv_sim`'s `config/demo.yaml`
(the hull `asv_sim` grounds and collides) and hands them to `platform_sender` as
`length` and `width`, reference point at the centre, so the drawn boat and the
colliding boat are always the same hull. The launch refuses to start when those two
keys are missing or not greater than zero. To rename a boat, edit the roster. To add a fifth, add a roster
entry and one more device line in the same position in the joystick file.

The first four boats are `bluefin` (blue pad), `clownfish` (orange), `urchin`
(purple) and `beluga` (white).

### Gamepads

The driver is `joy_linux` (`ros-jazzy-joy-linux`, an `exec_depend`; run
`rosdep install` or `make build` on each machine). The SDL based `joy` package
cannot pin four identical pads: its `device_id` is a plug-order index and its
`device_name` is the same for identical pads. `joy_linux` opens a device path, and
a `/dev/input/by-path/` link names a physical USB port, so a boat stays bound to
its port across reboots.

`joy_linux` reads the kernel **joystick** interface, so the link to use ends in
`-joystick`. The link ending in `-event-joystick` is the evdev node and does not
work. Port labelling for the event (first boat first):

| USB port label | Pad | Boat |
|---|---|---|
| 1 | blue | first roster entry |
| 2 | orange | second |
| 3 | purple | third |
| 4 | white | fourth |

`config/demo_joysticks.yaml` lists the links in that order with placeholder
paths. The by-path names contain the PCI address of the USB controller, so make a
copy per machine, fill in its real links and launch with `joystick_config:=<copy>`.

#### Plug-order mode (any pads, no labelled ports)

`config/demo_joysticks_plug_order.yaml` binds the boats to `/dev/input/js0`,
`js1`, `js2`, `js3` instead: the kernel numbers pads in the order they are plugged
in, so the first pad drives the first roster boat, and so on. Its
`when_missing: wait` tells the launch to start a boat whose device is not there
without refusing: the `joy_linux` driver still gets the path and retries opening
it every second (its own behaviour), so any number of pads works and a pad
plugged in later, even during the demo, drives the boat of the next free number.
A pad unplugged and plugged back in gets the lowest free number again, so it
keeps its boat unless another pad came in meanwhile. The launch prints one
`not plugged in` line per missing pad, and still checks the pads that are there
(a `jsN` node each, no two boats on one node). `when_missing: refuse` is the
default and what the by-path file relies on: there a missing pad means a wrong
cable, and the demo must not start with a boat nobody can drive. Use plug-order
mode on a computer without labelled ports (a development machine, the demo
before the event computer exists); use the by-path file on the event computer.

Controls (`joy_to_helm`, configured explicitly in `config/demo_params.yaml`): either
stick drives the boat. Up/down on a stick is throttle (`throttle_axes: [1, 4]`, left
and right stick Y), sideways is rudder (`rudder_axes: [3, 0]`, sent as `rudder =
-axes[i]`). When both sticks are pushed, the one pushed further wins on each axis
(largest magnitude; opposing pushes resolve to the harder one, they do not cancel).
Full speed always: there is no slow-mode trigger (`slow_mode_axis: -1`) and
`full_mode_factor: 1.0` is the one throttle scale. Every mode and drive button is
off (`-1`), so no button on the pad changes anything. All of it can be changed on
a running boat for experiments (`ros2 param set /bluefin/joy_to_helm
full_mode_factor 0.6`); see `joy_to_helm/README.md` in `unh_marine_autonomy`.

#### Pad checklist (first real-pad test is at the dry run)

1. Put the pad in XInput mode (GameSir G7 SE: see its manual for the mode switch) before plugging it in.
2. Plug blue into port 1, orange into 2, purple into 3, white into 4.
3. `ls -l /dev/input/by-path/ | grep -- '-joystick$'` shows one link per pad, each pointing at a `jsN`. Copy those into your `joystick_config`, in boat order.
4. Launch, then `ros2 topic echo --once /<boat>/joy`: `axes` must have 8 entries (a pad in the wrong mode reports a different layout, and then the sticks land on the wrong axes). The demo config reads no buttons, so a pad reporting fewer than 11 still drives.
5. Move each stick once: throttle on `axes[1]` (left) and `axes[4]` (right), rudder on `axes[3]` (right) and `axes[0]` (left). Confirm that pushing either stick right turns the boat to starboard, and that either stick alone drives at full speed with no trigger pulled.
6. Drive each boat in turn and confirm it is the boat with the matching colour in CAMP; unplug and replug one pad and confirm it still drives the same boat (unverified until the dry run: `joy_linux` is expected to re-open the device itself, and the launch does not respawn the node).
7. Press every button while driving: nothing may change (the mode and drive buttons are all `-1` in `config/demo_params.yaml`). Before that config, B and X asked for a piloting mode change that nothing handled and stopped the helm until the next heartbeat.

### One CUBE, one grid

The demo fuses every boat's soundings into **one** `cube_bathymetry` node, the launch
manager's `cube` group (`demo_cube_launch.py`, `marine_simulation.demo_cube`), rather than a
CUBE per boat. Each boat still runs its own `mbes_sim` and `detections_to_pointcloud` (the
cloud needs the boat's own base link, level and tide frames), but every cloud is published on
`/demo/mbes/soundings` and CUBE transforms each from its own frame to `earth` through TF, so
four boats in four map frames land on one surface and overlapping swaths improve the
estimate instead of sitting on four separate ones. The grid is expressed in, and its window
centred on, a fixed frame `demo_survey`: a level east-north-up frame at the centre of the
target area's bounding box at ellipsoid altitude 0 (the convention `mru_transform` anchors
every `<boat>/map` with), published by a `static_transform_publisher` from numbers
`demo_cube.survey_frame_transform` computes. CUBE's `grid` is a window of `ca_window_radius_m`
around `window_frame`; with the static frame the window is fixed, and its radius is the
larger half extent of the target's bounding box plus `window_margin_m` (100 m): about 1000 m
for the shipped polygon, 1000 x 1000 cells of 2 m, about 8 MB, published every
`grid_publish_interval` (0.5 s; the next ping after the interval triggers one, so a ping
shows in CAMP within that plus the render). CAMP draws exactly that topic as one layer (see
"CAMP starts in a known state") and the scorer folds it in as its one source, `fleet`.

| Argument of `demo_cube_launch.py` | Default | Meaning |
|---|---|---|
| `target_area_file` | the installed polygon | The CAMP file the window is centred on and sized to (the same file CAMP opens and the scorer scores against). |
| `params_file` | the installed `demo_params.yaml` | CUBE's parameter file (no `draft_dir`, no `prior_store_dir`: nothing reloads from disk). |
| `cell_size` | `2.0` | CUBE cell size in metres; the scorer rasterises at the same 2 m. 1 m would be four million cells per publish. |
| `window_margin_m` | `100.0` | Grid beyond the target's bounding box on every side, metres. |
| `grid_publish_interval` | `0.5` | Seconds between two publishes of the fused grid. |

The `window_frame` and `grid_publish_interval` parameters are `cube_bathymetry`'s (added for
this demo); until a CUBE with them is installed the node refuses the unknown parameters, so
the `cube` group fails loudly rather than publishing a window around a vessel.

### Resetting between rounds

Each boat returns to its start pose, at rest, on `std_msgs/Bool` to
`/asv_sim/<boat>/sim_reset` (or `/asv_sim/sim_reset` for all of them):

```bash
ros2 topic pub --once /asv_sim/sim_reset std_msgs/msg/Bool "{data: true}"
```

`sim_reset` moves the boats only. It does not clear the CUBE grid; emptying it
is a lifecycle cleanup and configure of the one `/demo/mbes/cube_bathymetry` node, a
host procedure that is not part of this launch.

`cube_bathymetry` keeps no state on disk for the demo: `draft_dir` and
`prior_store_dir` are set empty in `config/demo_params.yaml` (the `/**/cube_bathymetry`
wildcard matches the one CUBE). A
round reset that cleans up and reconfigures the CUBE node only starts from an
empty grid when nothing is reloaded from disk, so **do not layer `bizzyboat.yaml`
or any other config that sets `draft_dir` or `prior_store_dir` onto the demo**.

### Automatic reset when nobody is playing

With `--nav` and the watchdogs, one node, `/demo/demo_auto_reset` (`scripts/demo_auto_reset.py`,
its rule in `marine_simulation/auto_reset_core.py`), resets the demo when the survey is mostly
done and every boat has been left to its watchdog, so the next visitors find a fresh map. It
does exactly what the one-click **Reset** of the operator's tide panel (`rqt_sim_tide`) does,
in the panel's order and with the panel's names (`demo_perspective.SIM_RESET_TOPIC`,
`CUBE_RESET_SERVICE`, `SCORER_RESET_SERVICE`): `std_msgs/Bool` true on `/asv_sim/sim_reset`
(every boat back to its start, at rest), then the CUBE's `std_srvs/Trigger`
`/demo/mbes/cube_bathymetry/reset` (a fresh grid), then, once the CUBE has answered or failed,
the scorer's `/coverage_assessment/reset` (the score starts over). A step that does not answer
in 10 s counts as failed and the next one runs.

It resets when **all** of these hold:

- every boat that runs has a watchdog state (`/<boat>/demo_watchdog/state`, latched JSON,
  every second) no older than `state_timeout_s` (5 s), and every one says `AUTONOMOUS`: a
  `MANUAL` or `BOOT` boat, or one whose watchdog is silent, blocks it;
- every boat has been `AUTONOMOUS` without a break for `all_auto_hold_s` (30 s). A pad touch
  makes that boat `MANUAL` at once, which restarts its clock; the clock starts when the node
  first *receives* `AUTONOMOUS` (a latched state found at start says nothing about since when),
  and a respawn of the node starts it again;
- the covered fraction of the target area is at least `coverage_threshold` (0.5). It is the
  coverage panel's covered figure: the latest `marine_interfaces/CoverageAssessment` per
  `area.id` on `/coverage_assessment`, `area_covered` over `area_total` (pooled over the
  areas), sanitised as `rqt_coverage` does it. Only an assessment received since the last
  reset counts (the scorer publishes its emptied result when it is reset), so an old one, or a
  scorer that failed to reset, cannot trigger the next reset at once;
- `min_interval_s` (120 s) have passed since the last reset, this node's or one seen on
  `/asv_sim/sim_reset` (the operator's panel);
- `asv_sim` subscribes to `/asv_sim/sim_reset` and both reset services are up: a due reset is
  not started half-way (a reset that moved the boats but left the grid would come straight
  back), and the log says what is missing.

Every change of decision is logged on the node's log, and the current one again every minute,
for example `not resetting: urchin MANUAL`, `not resetting yet: coverage 72 %, all 4 boats
autonomous for 12 s of 30 s` and `coverage 72 % and all 4 boats autonomous for 30 s: resetting
the demo`, then each step (`reset grid: ok`) and `automatic reset 1 done: boats reset; grid
cleared; score cleared`. Its status is `/demo/demo_auto_reset/state` (`std_msgs/String`,
latched JSON: the parameters, the coverage, each boat's state and seconds autonomous, the
seconds since the last reset, the decision and its reason, every second), which every run
records.

The values are in `config/demo_params.yaml` (`/**/demo_auto_reset`), and all of them are live:

```bash
ros2 param set /demo/demo_auto_reset coverage_threshold 0.8
ros2 param set /demo/demo_auto_reset enabled false        # off for the rest of the run
```

`auto_reset_coverage_threshold:=`, `auto_reset_hold_s:=` and `auto_reset_min_interval_s:=` on
the manager's command line (boats launch arguments) change them for one run, and
`--no-auto-reset` leaves the node out. A bad value is refused with the reason (at the start, or
by `ros2 param set`, which keeps the old one).

After a reset the boats are back at their starts and the coverage is about 0, so the next
reset waits for the survey to reach the threshold again. The watchdogs hear the reset (they
subscribe to `/asv_sim/sim_reset`, so the panel's Reset does the same): a boat that was
surveying stays `AUTONOMOUS`, drops what was left of its section (the grid it was filling was
just cleared) and sends its whole section again from its start, a recovery under way is
abandoned, and a boat a pad drives is left to the pad, whose next hand-over sends the whole
section. Until 2026-10-22 the watchdogs did not hear it, and a reset boat carried on with the
rest of its old section into a cleared grid.

Every whole-demo reset also clears the boats' tracks in CAMP (it keeps two hours of each boat's
track, so without this the tracks of every earlier round pile up on the map). The same node
does it, for its own resets and for any `true` it sees on `/asv_sim/sim_reset` (the tide
panel's Reset, or a `ros2 topic pub` like the one above), and also while `enabled` is false:
`CAMP_CLEAR_DELAY_S` (2 s) after the reset, once the boats are back at their starts, it calls
CAMP's `std_srvs/Trigger` `/camp/clear_tracks` (CAMP's node-private `~/clear_tracks`; the
manager starts CAMP as node `camp`) without waiting for it, and logs CAMP's answer, for example
`CAMP tracks: cleared 412 track points from 4 nav sources on 4 platforms`. Each boat keeps its
latest fix, so it stays drawn. CAMP not running, or one without the service, is logged once
(`CAMP tracks not cleared: /camp/clear_tracks is not available ...`, and once more when it is
back) and never holds up a reset. A single boat's reset (`/asv_sim/<boat>/sim_reset`, the boat
keeper's) clears nothing, and with `--no-auto-reset` (no node) nothing clears CAMP's tracks
on a reset: CAMP's **Settings > Clear tracks**, or
`ros2 service call /camp/clear_tracks std_srvs/srv/Trigger`, does it by hand.

### The 1 m line follows the tide

CAMP shows one orange-red line, the layer `/demo/depth_contour`: where the water is 1 m deep
**now**, over the simulator's truth bathymetry (the resolved `mbes_grid_file`, not the boats'
survey). It moves with the simulated tide, so an audience sees the flats flood and dry, and it
is where a boat touches bottom: `asv_sim` grounds a boat where grid depth plus tide is less
than its draft (0.4 m), so the 1 m line has 0.6 m under the keel.

One node, `/demo/demo_depth_contour` (`scripts/demo_depth_contour.py`, its logic in
`marine_simulation/depth_contour.py`, no ROS), started by the boats launch with or without
`--nav` (`enable_depth_contour:=false` leaves it out):

- **The datum.** The truth grid is metres below MLLW, positive down (land and drying ground
  negative). `asv_sim` publishes its tide on `/asv_sim/environment/tide_level`
  (`std_msgs/Float64`, metres above MLLW: `Environment.getTide`, `msl_above_mllw` 1.43 m plus
  the M2, N2 and S2 constituents, -0.35 to +3.2 m), and its grounding test uses the same tide
  at the same moment: `collision.py`'s `TerrainSource._depth` is `grid depth + tide`. So the
  line is the grid depth `contour_depth_m - tide`: 1.35 m below MLLW at the lowest tide, MLLW
  itself at a 1 m tide, the land 2.2 m above MLLW at high water. A rising tide moves it toward
  the shore. (The grid's own vertical datum is treated as MLLW; see the caveat under
  [Demo truth bathymetry](#demo-truth-bathymetry). The boats' `chart_datum` node only
  publishes TF frames and plays no part in a grounding.)
- **The grid** is read once at start (0.1 s): the target area's bounding box plus
  `crop_margin_m` (300 m) around its centre, resampled onto the `demo_survey` plane (east and
  north metres of the target's centre, the frame the fused CUBE grid uses) in 2 m cells,
  1188 by 1188.
- **The line** is contourpy's marching squares (`python3-contourpy`, which
  `python3-matplotlib` brings), each piece simplified to `simplify_m` (2 m, Douglas-Peucker)
  and the pieces shorter than `min_length_m` (20 m) dropped: 445 to 1552 points over the
  demo's tide range, 12 ms on average and 27 ms at worst per line (measured 2026-10-23 on the
  demo computer with the demo running, every 5 cm from -0.35 to +3.2 m), plus about 4 ms to
  build the marker (on the grid as built, before its land was raised). On that grid most of
  the land was the chart's plateau 2 m above MLLW, under more than 1 m of water at high water,
  so the line shrank to the higher islands and rocks and the boats drove over the rest. The
  demo truth grid's land is 20 m above MLLW (see
  [Demo truth bathymetry](#demo-truth-bathymetry)), so at high water the line follows the
  shore and the drying flats.
- **When.** Nothing before the first tide. Then again when the tide has moved
  `min_tide_change_m` (5 cm), not sooner than `min_period_s` (1 s) after the last line, and
  every `max_period_s` (30 s) whatever the tide. At the demo's tide speed (248, a whole tide
  in 3 minutes) that is about one line a second at mid tide and fewer near high and low water.
  A tide that jumps (a whole-demo reset, a changed tide setting) shows within about a second.
- **What CAMP gets.** `/demo/depth_contour`, `visualization_msgs/MarkerArray`, reliable and
  transient local: one `LINE_LIST` marker (namespace `depth_contour`, id 0, so every line
  replaces the last) in the `demo_survey` frame (`demo_cube_launch.py`'s static
  `earth -> demo_survey`; CAMP places a marker through TF and needs an east-north-up frame),
  `scale.x` = `line_width` (3 m; CAMP also draws a 2 px line, so it shows at every zoom),
  `color` r, g, b, a. A `DELETE` of that marker when there is no line or it is switched off.
  CAMP makes a layer of every marker topic it discovers, named by the topic; the demo's CAMP
  profile hides discovered layers by default, so `demo_support` writes this one visible
  (`SHOWN_MARKER_TOPICS`). CAMP subscribes volatile: a CAMP started after the node gets the
  line with the next one, within `max_period_s`.

The values are in `config/demo_params.yaml` (`/**/demo_depth_contour`). All but
`crop_margin_m` and `resolution_m` are live, and a change draws the line again at once:

```bash
ros2 param set /demo/demo_depth_contour contour_depth_m 2.0
ros2 param set /demo/demo_depth_contour color "[1.0, 1.0, 0.0, 1.0]"
ros2 param set /demo/demo_depth_contour enabled false      # the line goes away
```

The first line is logged with its tide, grid depth, pieces, point count and compute time,
then a summary every minute: the lines drawn, the mean and worst compute time, the tide and
point count of the latest line.

### Self-test and graph check

`demo_boats_selftest.py` needs no gamepad. It publishes Xbox-shaped
`sensor_msgs/Joy` (8 axes, 11 buttons) to each `<boat>/joy`, with `joy_to_helm`,
`helm_manager`, `asv_helm` and `asv_sim` in the loop, and checks the node set (one
`asv_sim`, the one CUBE `/demo/mbes/cube_bathymetry`, eleven nodes per boat, plus a `joy_node` each
with `--joysticks`, and fourteen more per boat with `--nav`, one more with `--watchdog`), every
boat's TF frames, the graph
check below, that driving one boat moves only that boat, that with all boats driven
at once an idle boat stays put and only the boats given a rudder turn, and that
the fused grid `/demo/mbes/grid` delivers with mapped cells, and
that `/marine/platforms` carries one platform per boat with the roster's name
and colour (the CAMP tab names and colours). With `--start-launch` it passes
`--boats` and `--roster` on to the launch (`--joysticks` starts the real
`joy_linux` drivers instead of `enable_joysticks:=false`), stops the launch on any
exit including SIGINT and SIGTERM, and fails at once if the launch exits early.
With `--nav` the launch gets `enable_nav:=true` (`--nav` of the manager with `--demo`) and the
self-test also checks that every nav2 lifecycle node of every boat is `active`, that the first boat,
set to `autonomous` and sent a one-line `SurveyPattern` as CAMP sends it, reports the mission's tasks
on `marine/status/mission_tasks` and drives the line, that the other boats stay in `manual` and
do not move, and that the nodes are still active afterwards (`--nav-seconds` is the time allowed
for the line). With `--watchdog pad` or `--watchdog attract` (both imply `--nav` and need `--demo --start-launch`, which
the self-test checks at once: the manager's target-area publisher gives the watchdog its area) the boats run the watchdog and the older
scenarios are skipped, because the watchdog drives boats nobody is driving. `pad` simulates an
untouched pad on the first boat (short idle timeout, no missing-pad rule): it must go
autonomous, have its section mission taken and drive it; one active Joy message must hand it
back to manual that moment and clear the mission; idle again must send the whole section anew
(the next generation, line 0 first, nothing done); the boat without a pad stays put. `attract` has
no pad at all: every boat must go autonomous, get a mission of its own and drive. Both end with
every nav2 node still active.
It resets the boats at the end and exits non-zero if a check fails. It needs the
datum grids above: the launch refuses to start without them. Run it on a
private `ROS_DOMAIN_ID` and leave discovery at its default: with
`ROS_LOCALHOST_ONLY=1` (or `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`) a second
process on the machine saw only part of the roughly 47 processes of the four-boat
stack.

`check_multi_boat_graph.py` is the graph part alone, for a launch that is already
running: no duplicate node names, every TF frame has exactly one parent, and no
boat publishes into another boat's namespace (nor a topic outside the boats'
namespaces, other than the shared ones: `/marine/platforms`, `/tf`, `/tf_static`,
`/diagnostics`, `/rosout`, `/parameter_events`, `/clock`). It only looks at
publishers, and it treats the root-namespace `asv_sim` as belonging to no boat, so
a subscription to another boat's topic or a wrong topic published by `asv_sim`
itself is not caught here (the self-test's presence checks cover `asv_sim`'s
per-boat topics).

### The navigation stack

`enable_nav:=true` (or `run_demo.sh --nav`, `demo_manager.py --nav`) adds to every boat what the
real boats run, from the real launch files:

- `mission_manager` (`mission_manager_launch.py`, `map_frame` = the boat's own `<boat>/map`),
  one more lifecycle node the manager and the guard own (nine per boat), inside the boat's
  namespace;
- the boat's nav2 stack, in the boat's namespace and without respawn: by default composed into
  one container per boat (`nav_composition:=true`, see
  [Discovery server and nav2 composition](#discovery-server-and-nav2-composition-issue-116)),
  with `nav_composition:=false` the real `ben_project11/launch/nav2_bringup_launch.py`
  (`use_namespace`, `use_composition: False`). Either way the same ten nav2 servers `controller_server` (the
  `AvoidanceController` wrapping the `CrabbingPathFollower`, below), `smoother_server`, `planner_server`, `behavior_server` (the hover
  plugin), `manda_coverage`, `velocity_smoother`, `collision_monitor`, `bt_task_navigator`,
  `waypoint_follower`, `docking_server`, the costmap nodes `local_costmap/local_costmap` and
  `global_costmap/global_costmap`, and nav2's own `lifecycle_manager_navigation`. That include sits
  outside the boat's namespace group because it pushes the namespace itself. `velocity_smoother`
  publishes `piloting_mode/autonomous/cmd_vel`, which `helm_manager` passes through in `autonomous`
  as a Twist (`output_type: dual` in `config/demo_params.yaml`: the pad's Helm goes straight to the
  boat, the nav2 Twist goes to `asv_helm`, whose PID on the odometry speed makes the throttle, so
  the survey speed is closed-loop; with the old `helm` output the Twist became an open-loop
  `speed / max_speed` throttle, which on the demo's prop drive is nowhere near the asked speed).

  Both costmaps know where the land is. Ben's learn it from the ENC (`chart_layer`); the demo
  has no ENC tree, and with that layer simply removed both costmaps were empty, so nav2 planned
  every transit as a straight line, beach or not (2026-10-21: boats into the shore at 13 to
  22 m/s on the way to their first line). `marine_simulation.demo_costmap` turns the truth
  grid the sonars sample (`mbes_grid_file`) into a nav2 `map_server` map at launch: every
  cell shallower than `costmap_min_depth` (1 m of MLLW depth, no tide: the 0.4 m draft at the
  lowest tide, 0.35 m below MLLW, with a quarter metre under the keel, so exact at low water and
  conservative by up to 3.6 m at high; it was 2 m until 2026-10-22, which made obstacles of the
  0 to 2 m water, navigable at every tide, in which the full-chord survey lines spend 17 % of
  their length, and a line end inside an obstacle is one the avoidance controller cannot
  avoid) is occupied (black, lethal),
  and so are the charted piers, pontoons, piles, buoys, beacons, rocks and wrecks the
  simulator collides with (`charted_objects`, the same ENC cells, drawn as capsules of their
  footprint width; run 10 of 2026-10-21: a boat backing off its line was held by the
  pontoons at the Coast Guard station, which the planner did not know);
  the band `costmap_margin` wide around that (30 m, half the hull plus turn room) is a grey
  CAUTION level (the yaml's `mode: scale` and the static layer's `trinary_costmap: false`
  turn it into a cost of about 150 of 254: dear, so NavFn goes around it, but passable, so
  a boat that ends up inside it can plan its way out; until run 6 of 2026-10-21 the band
  was occupied too, NavFn refuses to plan FROM a lethal cell, and a boat that overran a line
  end at 20 m/s or backed into the band during a recovery was stuck for good); the rest
  free. A `nav2_costmap_2d::StaticLayer` in the chart layer's slot of both costmaps
  (`demo_nav`) folds it in, Ben's inflation layer inflates it at 40 m instead of Ben's 150
  (the map's obstacles already carry the hull margin; 150 m of inflation over a map that is
  three quarters occupied drowned the channel). ONE `map_server` serves every boat: the launch manager's
  `nav_map` group (`demo_nav_map_launch.py`, only with `--nav`; `/demo/nav/map_server`,
  converged by the manager, started before the boats so the transient-local map is latched
  when the costmaps subscribe) publishes `/demo/nav/static_map` (an absolute name, not
  `map`, which is the frame's name; a relative name resolved under the costmap NODE's
  namespace and no layer ever became current, run 4) in the static `demo_survey` frame the
  fused CUBE uses, and the static layer transforms it into each boat's costmap frame through
  TF. It was one map server per boat composed into each nav2 container until run 5
  (2026-10-21): four of them loading the same 4.5 MB image at once through ImageMagick
  segfaulted one container and took that boat's navigation down with it. One file serves
  all four boats because their map frames coincide: every boat's `mru_transform` anchors
  `<boat>/map` at the same point, the target area's bounding box centre (`target_file`, the
  same point the fused CUBE's `demo_survey` frame uses), instead of the boat's first fix.
  The map server launch builds (or reuses) the map with the same inputs the boats launch
  uses, so it is the same cached file. The map is the grid resampled (minimum
  depth per cell) onto an east/north metre grid centred there (transverse Mercator, `k = 1`,
  which is `mru_transform`'s tangent plane to well under a metre over the target), at the
  global costmap's 2.5 m; the files are `costmap-<hash>.{pgm,yaml}` under the demo's
  `nav` state directory, cached by grid, origin and parameters, never rewritten in place.

  The survey lines are avoided on. The behaviour tree hands `FollowPath` the nominal line
  with no planner, and Ben's `FollowPath` is the bare crabbing follower, so until 2026-10-22
  nothing avoided anything on a line; with the lines running edge to edge of the area (the
  watchdog section) they cross land and shallows. `FollowPath` is now
  `marine_nav_avoidance_controller::AvoidanceController` (`demo_nav.AVOIDANCE_PARAMETERS`,
  the BizzyBoat wiring): it reshapes the line inside a corridor against the controller's own
  local costmap (static map, the other boats as AIS, inflation; Ben's 350 m window at
  0.5 m) and hands the result to the crabbing follower, its `primary_controller`, which it
  configures under the same name, so the follower's keys (`FollowPath.default_speed`,
  `pid.*`, `stall.*`, the look-ahead) are where they were. The demo values, each reasoned in
  the comment above the constant: `max_deviation` 60 m (the line spacing; a boat lying along
  the line needs 7.5 + 40 + 7.5 = 55 m to be cleared outright), `along_track_spacing` 5 m,
  `lateral_resolution` 2 m, `max_lateral_change` 4 m (a 39 degree detour, steep because the
  far end of the window is pinned to the line), `anchor_behind_distance` 75 m (the full
  deviation can be held at the boat), weights 1 (line) to 25 (obstacles), smoothness 10,
  chatter damping 1, and `avoid_speed` 5 m/s while deviating. On a port of the solver a
  35 x 15 m AIS contact on the line is passed 21 to 30 m hull to hull whichever way it
  lies, and a line within 40 m of land and parallel to it is moved out to 40 m. The
  follower's `marine_control` panel channel is `crabbing` (the decorator's is `FollowPath`).

  **Lines that run onto land.** The corridor solver pins both ends of its range to the
  line: the anchor behind the boat and the first station outside the window (or the line's
  end). When a pinned end is on a wall (lethal), or a wall spans the whole corridor, there is
  no solution and the decorator passes the NOMINAL line, unchanged and at full speed. So a
  line whose last stretch crosses land is avoided on until the window reaches the shore
  (about 175 m, up to 250 m on a diagonal, before it), then followed straight onto it; the
  end gate (30 m either side of the line's end) lies on the land. The boat grounds (the
  simulator's terrain contact, at MLLW depth plus tide under the 0.4 m draft), the watchdog
  backs it off, counts the line failed and resumes with the next. A line can still complete
  where the tide floods the stretch (at +3.2 m the flats float the hull), never across a
  charted object. A line whose START is on land fails at once: the transit to it is a NavFn
  plan to a lethal goal, refused. On the shipped target with the demo's grid cells and the
  demo map (measured 2026-10-22 from the planner's own output), 23 of the 43 lines touch an
  occupied or caution cell: every one of the third boat's 11 lines (cell 3) has 350 to 840 m
  of land and shallows at one end, and three of the fourth boat's 11 lie on them entirely. The fix belongs to the navigator: the decorator should
  end the path short of a wall it cannot pass rather than hand the nominal line through,
  and the line be counted done there. Until then the watchdog trims the line ENDS off the
  map's obstacles (`trim_line_ends_to_map`, 2026-10-22, with the depth threshold lowered to
  1 m the same day, which freed the 0 to 2 m water the lines spend 17 % of their length in):
  each end comes back to the first free cell `line_end_clearance_m` (10 m) clear of any
  occupied or caution cell, so about 40 m from the nearest occupied one (the 30 m band plus 10;
  it was 40 m, about 70 m from occupied, which cost about 1.4 km of line), and the rest of
  the line stays whole. Measured on the shipped target with the demo map at 1 m (truth grid,
  charted objects, the demo origin, the roster's `grid_cells`): 43 lines, 29.6 km before the
  trim, 41 lines and 19.6 km after (bluefin 9 lines, 4.9 to 4.6 km, 4 starts and 4 ends cut
  by 2 to 62 m; clownfish 12, 5.2 to 4.9 km, 2 starts and 3 ends by 4 to 86 m; urchin 11,
  12.4 to 5.3 km, 5 starts and 6 ends by 360 to 870 m of flats and shore; beluga 9 of 11,
  7.1 to 4.8 km, 3 starts and 2 ends by 46 to 670 m, and two lines of 465 and 155 m that lie
  wholly within the clearance dropped). What is left is all 2 m deep or more but 36 m of 1 to
  2 m, and no line crosses an occupied or caution cell between its ends: there is no mid-line
  obstacle for the avoider to go around. A mid-line obstacle would stay in the line (the old
  `clip_lines_to_map`, the longest free run, would split or shorten the line there).

  The speed chain allows 20 m/s; the survey itself runs at 10 m/s (`SURVEY_SPEED_MPS`,
  `survey_speed_knots`), derived not measured: the shipped target is about 29.6 km of lines,
  7.4 km per boat, about 12 minutes plus turns at 10 m/s. Every
  limit between the follower and the helm is raised from Ben's 2.75 m/s, in two places:
  `marine_simulation.demo_nav` (the nav2 delta: `FollowPath.default_speed` 20, a 2 s look-ahead,
  the anticipatory turn slow-down at a 60 m path radius to 30 %, `max_yaw_rate` 0.52 rad/s, the
  cross-track gain schedule referenced to the 2.75 m/s the gains were tuned at,
  `xy_goal_tolerance` 10 m, and the velocity smoother at 20 m/s, 3 m/s^2, 0.52 rad/s; the
  comment above the constants gives each key's old value and reason) and `config/demo_params.yaml`
  (`helm_manager` and `asv_helm` at 20 m/s and 0.52 rad/s, the `asv_helm` PID gains). 20 m/s, not
  the 25 first wanted: it is the crabbing path follower's hard upper bound on `default_speed`
  (a higher mission speed is refused by its parameter set); raising it is a change to
  `unh_marine_navigation`. The turn-around: at the model's 30 deg/s cap the radius is speed /
  0.52 rad/s, 38 m at 20 m/s (a 76 m U-turn, wider than the 60 m to the next line) and 11 m at
  the slowed 6 m/s, which fits. The lines now run to the area's edge (`edge_margin` 0, it was
  the 40 m run-out that kept the slowed turn inside the area), so the turn-around is outside
  it, on water NavFn plans the transit through. None of this has run live yet: the nav-on rehearsal is where the follower's
  line tracking at 20 m/s, the slow-down into the turns and the hand-over are judged.

The boats start in `manual` as before; nothing in the demo sets `autonomous` yet. To drive one by
hand, the way CAMP does (`mission_manager` reads the plan from `<boat>/marine/mission_manager/command`):

```bash
ros2 topic pub --once /bluefin/piloting_mode std_msgs/msg/String "{data: autonomous}"
ros2 topic pub --once /bluefin/marine/mission_manager/command std_msgs/msg/String \
  "{data: 'replace_task mission_plan [{\"type\":\"Waypoint\",\"latitude\":43.0752,\"longitude\":-70.7092}]'}"
ros2 topic pub --once /bluefin/piloting_mode std_msgs/msg/String "{data: manual}"
```

The self-test `--nav` does the same with a one-line `SurveyPattern`. `marine_simulation.demo_nav` holds
the one difference from Ben's nav2 parameters (`ben_project11/config/nav2_params.yaml`, read at
every start and written, with the change, to `~/.local/state/marine_simulation_demo/nav/`): the
`chart_layer` is removed from both costmaps (it needs the S57 ENC tree and one `s57_grids` node per
boat, and the demo has neither), the global costmap is 3200 m square at 2 m instead of 5000 m at 1 m (the
local costmap is Ben's), and the `GridBased` planner is NavFn instead of `SmacPlannerHybrid`,
which gave up on the 700 m transit to a survey section's first line over the empty costmap; the launch also sets nav2's `bond_timeout` to 30 s (default 4 s) for each
boat's stack. `mission_manager` converts a mission's latitude and longitude to the
boat's own map frame, so the per-boat map origins need no change.

nav2's lifecycle nodes are brought up by nav2's own lifecycle manager; the launch manager's `boats`
group (`exclude` in `demo_manager.yaml`) and the guard (`--exclude`) leave them alone, so each node
has one writer. nav2 takes its whole stack down when one of its nodes dies, and the boats' nodes
are not respawned (composed, a crash of any server takes the container, lifecycle manager included, so the boat's whole nav2 is gone at once; `nav_composition:=false` is the way back), so a nav2 failure shows as a dead boat navigator, not as a restart. Two things nothing
checks outside the self-test: the manager's `READY` for the boats counts `mission_manager` and
not nav2 (which it does not own), so a boat whose nav2 bring-up failed still shows `READY`; and
the launch's own guard (without the manager) exits once the nodes are up, so a `mission_manager`
that respawns after that stays `unconfigured` (the manager keeps converging, the guard does
not). `demo_boats_selftest.py --nav` is the check for both. Stopping the
demo takes about fifteen seconds longer with nav on: `behavior_server` is still running its
`hover` action and is killed after the launch's SIGINT/SIGTERM timeouts.

**What it costs** (measured with `demo_boats_selftest.py` on the development computer, 16 cores and
31 GB, sampled every 10 s once the boats were up; the event computer is not measured):

| | processes | resident memory | CPU, settled | CPU, first minute or two |
|---|---|---|---|---|
| 2 boats, no nav | 26 | 2.1 GB | 0.5 to 1.0 cores | |
| 2 boats, nav | 50 | 4.4 GB | 1.3 to 1.5 cores | up to 3.7 cores |
| 4 boats, no nav | 50 | 4.5 GB | 2.2 to 2.4 cores | |
| 4 boats, nav | about 100 | about 11 GB | 4 to 7 cores | 14 to 16 cores for about 100 s |

Four boats with nav therefore saturate a 16 core computer while they start. That showed two ways
at nav2's default settings: its lifecycle manager gave up on one boat's whole stack
(`Server controller_server was unable to be reached after 4.00s by bond`, the boat's nav2 stayed
`inactive`), and the planner of a boat missed nav2's ten second acknowledge timeout with the 1 m
global costmap, so the first mission line was marked failed. `demo_nav.BOND_TIMEOUT_S` (30 s) and
the coarser global costmap are the answer; with them four boats passed the self-test through the
launch manager. A slower computer than this one may still need fewer boats (`--boats`) with nav.

On the event computer (20 cores) four boats with nav ran at a load average of 19 on
2026-10-21, and the boats' odometry arrived at 8.9 Hz for a 10 Hz source with messages
lost. If that stays the case, these are the knobs, all in Ben's `nav2_params.yaml` unless
noted and overridable in `demo_nav.py`'s delta: the follower's `controller_frequency`
(5 Hz, the path follower's loop; 2 to 3 Hz still tracks a 20 m/s line that is a kilometre
long), the local costmap's `update_frequency` 5 Hz / `publish_frequency` 2 Hz and the global
costmap's 1 Hz / 1 Hz (each global update inflates the whole 2.6 million cell window at
40 m; its publish is 2.6 million cells on the wire per boat per second, and nothing but a
viewer reads it, so `publish_frequency` 0.2 is free), `expected_planner_frequency` (0.2 Hz,
already low), the fused CUBE's `grid_publish_interval` (0.5 s in `demo_cube_launch.py`, a
few hundred milliseconds of CPU per publish), the sonars' `ping_interval` (0.1 s; 10 Hz
x 60 beams x 4 boats into one CUBE) and `asv_sim`'s `update_rate` (30 Hz in `demo.yaml`)
with its `nav_update_divisor`. Measure before turning any of them: the first one to try is
the global costmap's publish rate, the last the controller's.

### The boats see each other: simulated AIS

With `enable_nav`, the boats launch also runs one node for every boat, `/demo/demo_ais`
(`scripts/demo_ais.py`; switch it off with `enable_ais:=false` on the boats launch, `--no-ais`
on `demo_manager.py` or `run_demo.sh`; it does nothing without nav). It reads each boat's own
navigation, the noisy fixes the rest of the stack sees (`/<boat>/sensors/nav/position`,
`orientation`, `velocity`, 10 Hz from `asv_sim`; never `sim/truth_pose`), and every 2 s
publishes each boat as a `marine_ais_msgs/AISContact` on `/<other>/ais/contacts` of every
other boat, never on its own. Both costmaps of every boat read their topic through an
`ais_layer::AISLayer` (`ais_layer`), so the planner routes around the other boats as it would
around AIS traffic.

- **Rate.** 2 s (`report_period`), what ITU-R M.1371 has a class A ship send above 23 knots,
  and from 14 knots while it changes course: the boats survey at 10 m/s (19 kn, turning at
  every line end) and are driven up to 40 m/s by hand. The layer dead-reckons each contact
  from its last report along its velocity and paints the swept corridor, so at 10 m/s a
  report is at most 20 m behind the boat.
- **MMSIs.** `900000001` and up, one per roster position (`ais_core.mmsi`: 900000000 + 1 +
  the boat's index in `demo_roster.yaml`), so a boat keeps its number when `--boats` runs a
  subset. No real ship has a 9xxxxxxxx MMSI (ship MMSIs start with their flag's MID, 201 to
  775), so these cannot be mistaken for traffic. The node logs them at start.
- **What a contact holds** (`marine_simulation/ais_core.py`, filled the way `marine_ais_tools`'
  parser and tracker fill a real one): `header.stamp` = the stamp of the position fix it
  carries (the layer's age, dead reckoning and expiry run from it), `position_message_id` 1
  (class A), latitude and longitude (altitude NaN, as AIS has none), the heading as an ENU yaw
  quaternion with the tracker's 5 degree sigma in `covariance[35]`, the tracker's 5 m position
  sigma, SOG/COG as an ENU velocity in m/s (`twist.twist.linear`, x east, y north: the layer
  adds it to the position in the costmap frame `<boat>/map_tide`, whose axes are east and
  north; checked on the live tree, `earth -> <boat>/map_tide` is the local ENU rotation),
  navigational status 0 (under way, so it is dead-reckoned), and the hull: a 35 m x 15 m
  `footprint` about the reported position (the hull's centre, where `asv_sim` centres its
  collision capsule; read from `models.demo.length`/`beam` of `asv_sim/config/demo.yaml`,
  like CAMP's outline) and the same size as AIS dimensions (A/B/C/D 18/17/8/7). A boat whose
  fix is older than 5 s (`max_fix_age`) is not reported, and a missing velocity or heading is
  sent as unknown (NaN, the unknown variance), as the parser does.
- **The layer** (`demo_nav.AIS_LAYER_PARAMETERS`) sits between the static layer and inflation
  in both costmaps (`static_layer`, `ais_layer`, `inflation_layer`), with bizzyboat's field
  values (`bizzyboat_project11/config/nav2_overlay.yaml`, whose comments give the reasons):
  `contact_cost` 252, `envelope_edge_cost` 1, `unknown_speed` 1.0, `max_envelope` 40.0; plus
  the demo's own: `max_age_class_a` 30 s and `max_prediction_time` 30 s (90 s and 120 s by
  default: a boat whose reports stop would leave a dead-reckoned corridor across the survey
  for a minute and a half) and `max_samples` 16 (64: the painting on the 0.5 m local costmap
  is a quarter, and hulls along the corridor stay closer than the 15 m beam up to a 120 m
  corridor). `topic` is the boat's `/<boat>/ais/contacts` and `ignore_mmsis` its own MMSI,
  belt and braces. Since both differ per boat and neither bring-up fills a per-boat value into
  a shared file (they substitute `<robot_namespace>` and `<tf_prefix>` only), with AIS every
  boat has its own parameter file, `nav2_params-<boat>-<hash>.yaml` in the demo's `nav` state
  directory.
- **What it avoids, and what not.** Only the planner reads costs (NavFn, on the global
  costmap), and the planner plans only transits: a goto, and the lead-in to a survey line's
  start. A survey line itself is not planned: the navigator's tree (`run_tasks.xml`,
  `SurveyLine`) hands `FollowPath` the nominal line, and the demo's `FollowPath` is the bare
  crabbing path follower, which ignores costs. **So the boats do not avoid each other on a
  survey line**, only in transits. In a transit 252 is below nav2's inscribed cost, so NavFn
  goes around a contact but may cross its envelope when there is no other way, and a path
  planned BEFORE a contact moved onto it stays valid: the tree replans at 2 Hz only when
  `IsPathValid` fails, and nav2 jazzy's planner server counts only lethal (254) and inscribed
  (253) cells as blocking (its `IsPathValid` service has no cost threshold to set). To make a
  contact block a transit in progress, raise the cost (live, per costmap; bizzyboat's comment
  says why it starts at 252):
  `ros2 param set /<boat>/global_costmap/global_costmap ais_layer.contact_cost 254`.
  Avoidance ON a line is what `marine_nav_avoidance_controller` does (bizzyboat wraps the
  crabbing follower in it: `FollowPath.plugin` the decorator, `primary_controller` the
  follower); it is not in the demo, because its field values are a 5 m boat's (a 6 m
  `max_deviation` cannot clear a 15 m beam, and a corridor it cannot solve falls back to the
  nominal line) and it weighs every local costmap cost, the 40 m inflation and the margin band
  included. Untested in this simulation at 35 m and 10 m/s.
- **To look at it:** `ros2 topic echo /bluefin/ais/contacts` shows the other boats' reports,
  `ros2 topic hz` 1.5 Hz with four boats (three contacts every 2 s).
- **What it costs.** The node: 1.6 % of a core with four boats (measured on the event
  computer, 2026-10-22, against a fake 10 Hz publisher of the twelve nav topics on a private
  domain); its callbacks only keep the message. The layers: each costmap update paints, per
  contact, up to `max_samples` + 1 hulls of radius 19 m plus an envelope of about 12 m (2 x
  (5 m + 0.5 m/s x age), up to `max_envelope`), so a few thousand cells per hull on the 2.5 m
  global costmap (1 Hz) and about 15 000 on the 0.5 m local one (5 Hz); `max_samples`,
  `max_envelope` and the costmaps' update rates are what bound it. Not measured live.

### The joystick watchdog

With `enable_nav`, each boat also runs `demo_watchdog.py` (switch it off with
`enable_watchdog:=false` on the boats launch, `--no-watchdog` on `demo_manager.py`; it does
nothing without nav). Neither the land nor the other boats are its business: its lines run from
edge to edge of the area, and the navigator keeps the boat off both (the avoidance controller
on the survey lines, NavFn on the transits, the static and AIS layers above). It decides who
drives the boat:

- While somebody touches the boat's pad, the boat stays in `manual`.
- When nobody has for `idle_timeout` (10 s in the demo; the watchdog's own default, what a
  real pad-less boat would want, is 30 s), or no pad has
  sent anything `missing_pad_grace`
  (10 s) after the start, or the pad stops sending for `pad_lost_timeout` (3 s), it publishes
  `autonomous` on `<boat>/piloting_mode` and sends the boat's section of the target area to
  `mission_manager`.
- The first Joy message that shows activity puts the boat back in `manual` (that message's turn:
  `manual` first, then `clear_tasks`). **Handing the boat to autonomy again restarts the whole
  section from its first line**: nothing is paused or resumed.
- `run_demo.sh --nav --no-joysticks` is the unattended attract mode: no pad, so every boat
  surveys its own section from the start.

*Activity* of a Joy message is a button that is pressed or that changed since the previous message
(a button counts whatever the learned rest state is, so one held while the pad appears takes the
boat), or a *counted* axis farther than `activity_threshold` (0.05) from its rest value or moved
more than that since the previous message. The counted axes (`activity_axes`; empty, the
watchdog's default, counts every axis) are the ones `joy_to_helm` drives with: the boats launch
reads them from the `joy_to_helm` entry of `config/demo_params.yaml` and passes them, `[0, 1, 3,
4]`, the two sticks. The triggers do not count: under `joy_linux` an xpad trigger reads 0.0 until
it is first pressed and rests at +1.0 after, so once a visitor had squeezed one it sat 1.0 from
the rest learned at start-up and kept its boat in `manual` all day (beluga, 2026-10-22). So a
trigger press alone does not take a boat back from the survey either: the triggers drive
nothing, and taking the boat would only stop it. Rest is the first message after the pad appeared
(so a pad that is merely plugged in does not take a boat), and it heals: once the counted axes
have been still (within `activity_threshold`) for `rest_relearn_s` (3 s), each of them within
`rest_relearn_bound` (0.2) of centre takes its current value as its rest, so a worn stick that
comes back to 0.08 hands over 3 s later than a clean one, while a stick held still farther out
keeps its old rest and stays activity (a held stick keeps the boat the pad's; a stick held very
gently, under 0.2, does hand over after 3 s plus `idle_timeout`). A pad that comes back within a
minute keeps the rest state it had, so a stick held through a dropout is input, and `joy_linux`
repeats an untouched pad at 10 Hz, so message times say
nothing; only the content does. The pad's mode buttons stay inert (there is no `command_bridge`);
`joy_to_helm` still turns the sticks into helm commands while the boat is `manual`.

The section: the target area (the latched `/survey_area`, the first area by id) is shared out
by `section_layout`. The demo's `grid` cuts it into a checkerboard of cells of equal area, 2 by
2 for four boats (rows across the survey lines, each cut along them), the *i*-th boat in roster
order getting the *i*-th cell counted along the rows, and neighbouring cells run their lines
square to each other, so the boats do not all survey the same way; `bands` (the watchdog's
default) cuts it across the survey lines into as many parallel bands of equal area as there
are boats that run. Inside its section a boat runs parallel lines `line_spacing`
apart (60 m: the 150 degree swath is about 96 m wide in 13 m of water and 45 m in 6 m, so the
lines overlap in the channel and leave gaps on the shallow edges), along the long side of the
area unless `line_heading_deg` says otherwise, pulled in from the boundary by `edge_margin`
(measured square to the edge, so the clearance is the margin at an oblique boundary too). **The
demo's lines are the polygon's full chords** (`edge_margin` 0, `clip_lines_to_water` and
`clip_lines_to_map` false, since 2026-10-22): they cross whatever land and shallows the
polygon takes in, and keeping the boat off them is the navigator's job, not the line
planner's, except at their ENDS: `trim_line_ends_to_map` (on, `line_end_clearance_m` 10 m, the
same day) cuts each segment's leading and trailing stretches on the costmap map's obstacles
back to its first and last free cell 10 m clear of any occupied or caution cell (a disc, by
`demo_costmap.MapClearance`, so the boat turns on free water a hull length plus from the
caution band), and keeps everything between whole, an obstacle mid-line included
(`survey_sections.trim_ends_to_map`; every segment of a concave line at its own ends, a
segment wholly on obstacles dropped). The avoidance controller's corridor is pinned to the
line's ends, so an end on an obstacle is one it cannot avoid (the nav section, "Lines that run
onto land"), and NavFn refuses a transit to a start on one. The grid's cuts still share out
surveyable water (`weight_cells_by_water`, below), so each boat gets a fair share of what can
be surveyed. `grid_cells` picks each boat's cell (NW, SW, NE, SE in roster order, the order in
which no two transits from the starts cross), and `grid_extend_east`, `grid_extend_west`,
`grid_extend_north` and `grid_extend_south` (one value per boat in roster order, metres;
`survey_sections.plan_section`'s `extend`) grow a boat's cell past its cuts into its
neighbours', so the boats' surveys overlap: the cuts, and so the other cells, do not move, the
grown cell is still clipped to the polygon, and each direction goes to the cell side facing
nearest it. The demo (since 2026-10-23) gives bluefin 60 m east (one more line, over urchin's
west ends) and 200 m south (its lines run down to the west lobe's southern edge rather than
stopping at the row cut), and clownfish 60 m east (its lines end about 30 m past beluga's first
line); the lines are spaced across the grown cell, so they move a few metres. Zeros, or a list
for another number of boats, extend nothing; a negative or non-finite value stops the watchdog
at start.

What the files are for, and the clips the demo has switched off (kept, with their tests, for a
demo that wants them back). The watchdog is handed the sonars' bathymetry grid (`grid_file`,
the resolved `mbes_grid_file`) and, with nav, the costmap map nav2 plans on (`costmap_yaml`, the
file the boats launch built, with `costmap_origin_latitude`/`longitude`). Surveyable water is
water at least `min_depth_m` deep (1 m, the costmap map's own threshold, which the boats
launch passes; 2 m until 2026-10-22) that lies in a free map cell at least
`map_clearance_m` (120 m, a disc) from any occupied or caution cell (`demo_costmap.MapClearance`);
`weight_cells_by_water` cuts the grid by it. `clip_lines_to_water` cuts each line back to its
longest run of such water with `shore_margin_m` (50 m) to spare along the line at both ends,
sampled every 2 m, and `clip_lines_to_map` once more to the map's free cells;
`trim_line_ends_to_map` trims only the line ends to that map, with `line_end_clearance_m`
(40 m) instead (above; the map is read once for both clearances); a file that
neither the switches nor the layout use is not loaded. Their history: the polygon's edges lie
on the shore, and on 2026-10-21, with no clip and no land in the costmaps, all four boats drove
their line ends onto the beach at 13 to 22 m/s and stuck there, so the depth clip and a 40 m
`edge_margin` (the run-out for the turn-around at speed) came in; the depth clip is
one-dimensional along the line while the map's obstacles are grown in two dimensions, so on
run 5 a line end 27 m from the nearest shallow cell passed it and sat on an occupied cell,
where NavFn refused every plan and the boat ran the line into the obstacle regardless, so the
map clip came in, its clearance growing to 120 m (a 20 m/s boat with a 5 m/s current under it
coasted about 100 m past a line end before the next path arrived, seen on the east shore in
nav run 7). The costmaps now carry the land, the survey speed is 10 m/s and the avoidance
controller runs on the lines (the nav section), so the demo hands the shore back to the
navigator. The lines are run alternating
direction, from the end of the band nearer the boat and beginning at the line end nearer the boat (the
watchdog reads the boat's nav fix; a fixed first corner put two boats' first goal 1.65 km away
on 2026-10-21, outside nav2's planning window), and
sends them as a CAMP `SurveyPattern` (one `TrackLine` per segment; a concave outline gives
several segments on one line) at `survey_speed_knots` (19.4, that is 9.98 m/s, set on 2026-10-22 after eleven nav-on runs at 20 m/s in which every remaining failure scaled with speed; 38.9 came to 20.012 m/s, which the follower's hard 20.0 m/s bound rejected on the first live run, leaving its own default): the plan
`mission_manager` reads from `marine/mission_manager/command`, so a real boat would run the same
thing. The shipped target (1.78 km2) at 60 m is about 29.6 km of lines edge to edge, 19.6 km once
their ends are trimmed (4.6 to 5.3 km per boat, measured on the plan: "Lines that run onto
land" in the nav section), about 8 minutes per boat at 10 m/s plus the turns (derived, not measured); a finished section
repeats after `repeat_delay` (10 s; `on_complete: hold`
stays). Every send has its own label (`<boat>_<nonce>_s<n>`, the nonce being the start time of
that watchdog process), so feedback of an earlier send, or of the process before a respawn, is
never taken for the current one.

What the watchdog does about the things that go wrong:

- No target area yet (`NO_AREA` in its state, `has_area` false): the boat stays `manual` (it is
  not announced `autonomous` until there is a section to run) and the section is sent when an
  area arrives (the `boats` profile of the manager has none, the `demo` and `headless` profiles
  have the target-area publisher). The area is a latched sample that reaches the node when its
  publisher is discovered, which with a hundred processes on one computer takes tens of seconds
  (up to a minute for a late joiner, measured); after 30 s without one the node logs that it is
  waiting and subscribes again. An area that cannot be split (`area_error` in the state) is not
  retried until a new area arrives. A copy of an area with an older stamp than the one held does
  not replace it.
- `mission_manager` dies on a plan sent before TF `earth -> <boat>/map` exists, so the first send
  waits for that frame (settled for 3 s). A goal sent while nav2 is still starting is rejected
  by it for good, so an unacknowledged send is repeated every 15 s (the acknowledgement is the
  section's tasks appearing on `marine/status/mission_tasks`); after 120 s the state says
  `navigator_unavailable`, and it keeps trying.
- A running mission that goes silent for 60 s is sent again; a helm that comes back in `manual`
  (it respawned) is told again after 2 s; a helm that reports `standby` is left alone until the
  pad is touched (idle or a missing pad do not override it: nothing is announced or sent).
- A takeover always sends `clear_tasks` when a plan may still be held, even when the state says
  nothing is loaded (the area changed, or a resend was pending), and sends it twice more at
  `command_gap` intervals (the topic is volatile and a lost one would leave the old survey
  running). An area change that leaves the new area unsplittable clears the loaded mission too.
- The launch respawns a watchdog that dies (`respawn=True`). The new process cannot know what its
  predecessor left in `mission_manager`, so it sends `clear_tasks` one second after it starts, or
  at the first touch of a pad if that comes sooner, and its task labels carry a nonce, so
  `mission_manager`'s old feedback never counts. Any error while planning a section (a malformed
  polygon included) is treated as an area that cannot be split, not as a crash.
- A section whose every line failed (a navigator that cannot plan) waits `failed_repeat_delay`
  (120 s) before it repeats, instead of every `repeat_delay`. `navigator_unavailable` flips are
  logged, and the wait for the navigator is counted from the latest send after the last
  acknowledgement.
- A line that cannot be driven (a boat that is aground or held by a charted object or another
  boat, see "Boats block each other and the shallows") is not driven forever: the follower's
  stall monitor and nav2's progress checker abort the follower, the behaviour tree retries
  three times, records the line failed (`SetTaskFailed`) and goes on to the next one, so a
  blocked boat loses about a minute per line (`lines_failed` in the state) and then surveys
  what it can. A line that fails with nothing hit (a planner refusal, a stall) is therefore
  only logged by the watchdog: the mission carries on with its remaining lines. Until
  2026-10-22 the watchdog sent the whole section again on every such failure, which predated
  the tree's own skip-and-continue and the stall monitor; clownfish ended a five-minute run at
  0 of 12 lines that way.
- A boat that runs aground while surveying is backed off: on a terrain or charted-object
  contact of this boat on `/asv_sim/collisions` (or a line the navigator records failed
  within `contact_window_s`, 10 s, of such a contact: the boat is held by what it hit), the
  watchdog puts the helm in `standby` (neither the pad nor nav2 drives), clears the mission,
  and gives `asv_helm` reverse on `marine/control/helm` (`recover_throttle`, the demo: -1.0,
  full; a message every tick since the simulator forgets a helm after 0.5 s) until the boat's
  position (`sensors/nav/position`, a fix no older than 2 s) is on free water of the costmap
  map (`costmap_yaml`, a cell `free_water_clearance_m`, 0, from any occupied or caution cell:
  past the 30 m caution band, so nav2's planner can plan from it), for at least
  `recover_reverse_s` (3 s) and at most `recover_max_reverse_s` (20 s). The log says
  `backing off until free water (x m to go ...)`, then `back on free water after x s of
  reverse` or, at the cap, `giving up the reverse`; a cap spends one more recovery. Without a
  map or a fix the reverse is the fixed `recover_reverse_s`. Then `recover_hold_s` (3 s) of
  zero helm, so the boat settles astern of what it hit, then it announces `autonomous` and
  sends the REMAINING lines of
  the section: those not done yet, as they were planned (same ends, same order), less the line
  the boat hit something on, which counts as failed (re-running it sends the boat back onto
  the same shore). The section's lines are counted across these resumes (`lines_total`,
  `lines_done`, `lines_failed` are the section's; `lines_in_mission` is the last send's). A
  contact on the last line ends the section. A line that fails with nothing hit is not a
  recovery (see above): there is nothing to back off from, and a blind reverse put a boat into
  the piers astern of its line (run 10 of 2026-10-21). A mission that goes silent for 60 s
  is resumed the same way, with the lines it had not reported done.
  Until 2026-10-22 the reverse was a fixed 6 s of half reverse (about 27 m in open water).
  The map marks water under 1 m at MLLW as occupied and the planner refuses to plan from an
  occupied cell, so a boat that touched bottom is always inside the map's obstacles, and
  with asv_sim's soft grounding (the keel ploughs 13 to 30 m into a gentle shoal) 6 s often
  left it there: bluefin failed 7 of 9 lead-in transits in a row at the planner (`Failed to
  create plan with tolerance of: 1.5`) and was teleported (14:40). Full reverse is afloat
  again in 1 to 3 s (half: 2 to 8 s) and backs 60 m in 4.4 s (half: 9.7 s), so a boat is
  out in about 6 to 8 s; it is moving astern at about 23 m/s when the reverse stops and
  coasts some 40 m more during the hold, into the water it came in through.
  The same check runs before every send (a hand-over, a resume, a repeat): a boat known to
  be off free water is backed out first, as a recovery, before its lines go out. A visitor
  drove beluga into the mud in `manual` (no recovery there: the visitor drives), it sat on
  the bottom for about two minutes, and at the hand-over every transit failed at the planner
  (2026-10-22). Reverse goes astern along the hull, which is out the way the boat came when
  it went in bow first; a boat driven in astern backs further in until the cap.
  At most `recover_max` (6) recoveries per hand-over
  (`recoveries` in the state); after that, with `teleport_when_stuck` (the demo: on; the
  watchdog's own default: off), the boat is sent back to its start (`std_msgs/Bool` on
  `/asv_sim/<boat>/sim_reset`, the keeper's topic: the boat reappears on the starting line
  at rest, `teleports` in the state), put in `manual` with the mission cleared, and handed
  over again after the usual idle time with a fresh recovery budget; a section that ends
  with every line failed goes back the same way at once instead of waiting
  `failed_repeat_delay` on the beach (run 6 of 2026-10-21: `section ... complete (7 lines,
  7 failed)`). Without it the boat is left to the navigator's own failure handling above.
  The boat keeper, which resets a boat 400 m outside the area, is the backstop.

The state is published as JSON on `<boat>/demo_watchdog/state` (latched): `state` (`BOOT`,
`MANUAL`, `AUTONOMOUS`), `reason` (`idle`, `pad_missing`), `mission` (`NOT_LOADED`, `LOADING`,
`RUNNING`, `COMPLETE`, `NO_AREA`, `RECOVERING`), the section's lines done, failed and in total,
the lines of the last send (`lines_in_mission`), the pad and the helm mode, `recoveries`,
`teleports`, `free_water` (true, false, or null with no answer). The decisions are in
`marine_simulation/watchdog_core.py` (no ROS in it,
tested with fake Joy), the section in `survey_sections.py`. The watchdog's launch arguments are
`enable_watchdog`, `idle_timeout`, `missing_pad_grace` and `line_spacing` (empty: the values of
`config/demo_params.yaml`, `/**/demo_watchdog`); the launch also hands it the resolved
`mbes_grid_file` as `grid_file`.

nav2's behaviour tree navigator opens a Groot publisher with fixed ZeroMQ ports on every goal
(`BT::Groot2Publisher` in `marine_nav_bt_task_navigator`), so on one computer only the first
boat could run a goal (`Address already in use`). Each boat's nav2 processes are therefore started
with `libdemo_zmq_ports.so` preloaded (`src/demo_zmq_ports.c`) and `DEMO_ZMQ_PORT_OFFSET` set to ten
times the boat's place among the boats that run, which moves their ZeroMQ binds; a navigator that
takes the port as a parameter makes it unnecessary.

### Discovery server and nav2 composition (issue 116)

At four boats with nav the demo is about 100 processes, and in Jazzy each process is a Fast DDS
participant that discovers every other one. Two changes try to cut that cost.

**nav2 composition (on by default with nav).** `launch/demo_nav2_composed_launch.py` loads the nine
nav2 servers and nav2's lifecycle manager into one `component_container_isolated` per boat
(`/<boat>/nav2_container`); `manda_coverage` is not a registered component and stays its own
process, so a boat's eleven nav2 processes become two. The node names, namespaces, parameters,
remappings and the lifecycle manager's node list are the ones of the non-composed bring-up (a test
compares `demo_nav.COMPOSED_NODES` with `ben_project11`'s `navigation_launch.py`). `ben_project11`'s
own composed branch is not used: it composes a second, unconfigured `bt_navigator`, leaves out
`manda_coverage` and remaps `collision_monitor` differently. The composed stack is included in the
same per-boat group as the non-composed one, so `bond_timeout` and the `LD_PRELOAD` /
`DEMO_ZMQ_PORT_OFFSET` ZeroMQ port shim apply to the container process (a test pins the group scope; no goal was driven live, so the shim in a container is not observed yet). The real boat's launch is
untouched. `nav_composition:=false` (a `name:=value` argument of `demo_manager.py`) gives the old
bring-up.

**Fast DDS discovery server (opt in, off by default).** `demo_manager.py --discovery-server`
(`run_demo.sh --discovery-server` or `DEMO_DISCOVERY_SERVER=1`) starts `fastdds discovery` as the
manager's first group (`discovery`, UDP port 11811 plus the ROS domain id, this host only), exports
`ROS_DISCOVERY_SERVER=127.0.0.1:<port>` to the demo's processes only and makes the manager's own node
a super client (`ROS_SUPER_CLIENT=TRUE`, set while its node is created and removed before any group
starts). A taken port stops the demo with the reason. The `ros2` command line, `ros2 node list`, the
self-test (`--discovery-server`, or `ROS_DISCOVERY_SERVER` in its environment) and
`check_multi_boat_graph.py` only see the whole graph as a super client; in a terminal:

```bash
export ROS_DOMAIN_ID=<demo domain> ROS_DISCOVERY_SERVER=127.0.0.1:<11811 + domain> ROS_SUPER_CLIENT=TRUE
ros2 daemon stop        # a daemon started without these still shows the peer to peer graph
```

**Numbers: single runs on the dev laptop (16 cores), not benchmarks.** Each line is one four-boat
run with nav through `demo_manager.py --profile headless --no-joysticks --nav` (private domain
150, four boats, forty nav2 lifecycle nodes polled with `get_state`). The real measurement, with
repeats, is still to be done on the demo computer (pickerel).

| switches | all 40 nav2 nodes active | processes | CPU (30 s, total) | memory | late joiner sees the latched survey area |
|---|---|---|---|---|---|
| composition off, no server | 113 s | 101 | 4.9 cores | 12.0 GB | 37 s (all 134 nodes after 39 s) |
| composition on, no server | 28 s | 65 | 3.4 cores | 8.3 GB | 2.6 s (all 138 nodes after 3.8 s) |
| composition off, server | never (see below) | | | | |
| composition on, server | never (see below) | | | | |

With the discovery server and four boats with nav, no run came up: with composition on and off,
and with the server on 127.0.0.1 or on all interfaces, nav2's costmaps never got the
`<boat>/base_link` to `<boat>/map_tide` transform (the controller server could not activate), and
in two runs lifecycle `change_state` requests got no reply (`/bluefin/helm_manager: configure failed
5 times: no reply`, `platform_send.py` died on a repeated configure). Making every process a super
client (`ROS_SUPER_CLIENT=TRUE` for the whole demo) did not help. Four boats without nav through the
server were fine (the graph check reports no problem; two boats came up in 8 s). The cause was
not found, so the server is an experiment that stays off; the controller rate per boat was not
measured (no mission was driven in these runs). These were one run each; they show what happens,
not by how much.

### The lifecycle guard

Each boat runs nine lifecycle nodes (ten with `enable_nav`), configured and activated by one-shot chains in the
per-package launch files. Intermittently a chain stops (a `change_state` reply or a
transition event is lost under load) and a node sits in `inactive` for the whole session:
no sonar, no datum frames, a boat that never drives (issue #96). `lifecycle_guard` starts
one extra process, `launch_manager_proto converge`, which reads each boat node's state and
takes it the rest of the way, leaving a node alone until its state has been quiet for three
seconds so that a slow chain is not raced. It prints what it did (`[launch_manager_proto]
/clownfish/joy_to_helm: sending activate from inactive`) and exits 0 once all nodes are
active and no new one has appeared for fifteen seconds, or prints which nodes it could not
fix. It needs `launch_manager_proto` (a dependency of this package).

### Demo truth bathymetry

The 5 m chart grid is derived from charts. The demo samples the best bathymetry we have: the
CCOM GIS "WGOM, LI, SNE Bathymetry and Backscatter Compilation", fetched from its public image
services and mosaicked by `mbes_sim`'s `build_demo_bathy`. The grid is generated, not
committed. Build it once per machine (about 10 seconds, needs network access to
`gis.ccom.unh.edu`):

```bash
ros2 run mbes_sim build_demo_bathy --bbox -70.7405 43.0537 -70.6695 43.0937 \
    --land-elevation 20 --out ~/data/sim/mbes_truth/portsmouth_demo_utm19n_land20.tif
```

The demo runs on `portsmouth_demo_utm19n_land20.tif`. A machine that already has the grid as
built without `--land-elevation` (`portsmouth_demo_utm19n.tif`) raises its land into a new
file instead, offline in under a second; the source is only read:

```bash
ros2 run mbes_sim raise_demo_land --land-elevation 20 \
    --in ~/data/sim/mbes_truth/portsmouth_demo_utm19n.tif \
    --out ~/data/sim/mbes_truth/portsmouth_demo_utm19n_land20.tif
```

Without the raised grid the launches fall back to `portsmouth_demo_utm19n.tif` with a warning,
and without either to the chart grid.

The box is `WEST SOUTH EAST NORTH` in degrees, about 5.9 km by 4.6 km. The output is a
UTM 19N GeoTIFF, depth positive down, 2 m cells by default (`--resolution` overrides), tiled
LZW Float32, with `portsmouth_demo_utm19n.tif.provenance.json` beside it (service URLs, every
tile request box, fetch time, checksums, coverage, options). It prints a coverage summary and
the measured difference between the compilation and the chart grid where both exist. An
existing output is refused without `--force`; a failed run leaves nothing behind. `--work-dir`
keeps the fetched tiles so a rerun within 24 hours does not fetch again; `--regional` adds the
16 m regional service as a fill; `--chart-grid` replaces the fill grid.

Fill precedence per cell: 2 m compilation, 4 m compilation, 16 m regional (only with
`--regional`), then the packaged chart grid. The chart grid has no nodata: land and drying
cells are negative depths, which `mbes_sim` does not ping, and they stay negative in the demo
grid. The grid's nodata value (-9999) appears only outside the chart extent, and `mbes_sim`
returns no sounding for such a cell. Each `mbes_sim` node loads the whole grid (about 27 MB
for the box above); keep the box to the demo area.

**Land.** The chart grid has no land heights: every cell it maps as land is exactly -2.0
(2 m above MLLW), and that plateau filled 3,510,334 of the demo grid's 6,697,016 cells (the
build of 2026-10-14). The simulated tide reaches +3.2 m above MLLW, so for much of every
cycle the whole shore had 1.2 m of water over it: boats drove over land, the sonars mapped it
as shallows and the 1 m contour ran across it. `--land-elevation M` (and `raise_demo_land`)
raise the land to M metres above MLLW by one rule (`demo_bathy.LAND_RULE`, recorded in the
provenance): a cell at or above the plateau (depth <= -2.0) is land; a cell within 0.1 m below
it (-2.0 < depth <= -1.9) is land only when its nearest chart cell is the chart's land value.
The second clause separates the two things in that band: the bilinear resample of the 5 m chart
onto 2 m cells blends the plateau into its neighbours (land), and the chart itself carries a
drying ramp in 0.01 m steps from -1.99 to -1.90 (real flats, left alone). Land is raised to
`min(depth, -M)`, so nothing is lowered; every cell shallower than 1.9 m above MLLW and every
nodata cell is untouched. On the 2026-10-14 grid that raised 3,544,900 cells: the plateau
(3,510,334), the compilation's measured ground above it (16,742, up to 3.3 m above MLLW, which
the 3.2 m tide also covered), and 17,824 plateau-edge cells; it left 9,355 cells of the chart's
ramp and 510,560 drying cells as they were. `raise_demo_land` writes
`<out>.provenance.json` with the source grid's (and its provenance's) SHA-256, the chart grid's,
the rule and these counts.

Sources and attribution: Bathymetry: WGOM, LI, SNE Bathymetry and Backscatter Compilation, UNH
Center for Coastal and Ocean Mapping / Joint Hydrographic Center, via the CCOM GIS image services
`WGOM_LI_SNE_Bathymetry_2m_WMAS`
(`https://gis.ccom.unh.edu/server/rest/services/WGOM-LI-SNE/WGOM_LI_SNE_Bathymetry_2m_WMAS/ImageServer`)
and `WGOM_LI_SNE_BTY_4m_20230922_WMAS_IS`
(`https://gis.ccom.unh.edu/server/rest/services/WGOM-LI-SNE/WGOM_LI_SNE_BTY_4m_20230922_WMAS_IS/ImageServer`).
The services and their portal items state no licence or copyright terms (checked 2026-10-14);
contributing surveys are named by the `WGOM_LI_SNE_Footprints` map service. **Licence statement:
pending, to be requested from CCOM GIS.** The 2 m cell size is the product's, not the source
surveys' (0.5 to 2 m per the footprint layer).

**Vertical datum caveat.** The vertical datum of the compilation is not stated in the service
metadata or its portal item (**confirmation pending from CCOM GIS**). The demo treats it as
comparable to the chart grid (MLLW) so the simulated tide applies the same way, and applies no
correction. The coverage summary reports the measured offset between the two where they overlap
(compilation minus chart; the build on 2026-10-14 gave a median of 0.89 m). It is suitable for
the demo; do not call it survey truth until CCOM GIS confirms the datum.

### Target survey area for the coverage scorer

`coverage_assessment` (in `cube_bathymetry`) scores coverage against target areas
it receives as `marine_interfaces/SurveyArea` on a latched `survey_area` topic
(reliable, transient_local, depth 100). CAMP only sends a survey area out as a mission
plan, which this demo does not run, so `publish_survey_area.py` reads the area from a
saved CAMP project file and publishes it:

```bash
export ROS_DOMAIN_ID=42   # the demo's domain
# the shipped demo polygon (config/demo_target_polygon_camp.json), S-44 Order 1a
ros2 run marine_simulation publish_survey_area.py
# your own file
ros2 run marine_simulation publish_survey_area.py --ros-args -p file:=$HOME/my_target.json
```

To draw a new target: in CAMP add a survey area (its outline is the polygon), then
File > Save. Point `file` at that project file. CAMP's File > Open reads the same file to show the
outline, so one file serves both. The node reads the file once at startup and keeps
running (the latched sample lives in the publisher) so a scorer that starts later still
receives it; to pick up
an edit, restart the node. The stamp is wall-clock time (not the simulation clock, which
reads 0 until `/clock` arrives), and the scorer replaces an area when the same id arrives
again with a newer stamp, so no scorer reset is needed.

Run it in the **root namespace** (as above): the topic is then `/survey_area`, which
is what the scorer's example `coverage_assessment.yaml` subscribes to.

| Parameter | Default | Meaning |
|---|---|---|
| `file` | installed `config/demo_target_polygon_camp.json` | CAMP project file; every `SurveyArea` item in it (nested groups included) is published, its `Waypoint` children are the vertices |
| `topic` | `survey_area` | Relative, so it follows the node's namespace: under a launch namespace it becomes `/<ns>/survey_area`, which the scorer would not hear |
| `area_id` | empty | Empty uses each CAMP item's label (`area0000`, ...); non-empty is accepted only for a file with exactly one area |
| `priority` | `0` | `SurveyArea.priority` (int16, lower is more urgent) |
| `standard_name` | `demo` | `SurveyStandard.name` |
| `standard_a`, `standard_b` | `0.5`, `0.013` | `allowed(depth) = sqrt(a^2 + (b*depth)^2)`; the defaults are IHO S-44 Order 1a |

The node exits with status 1 and a message on stderr when it is given: a missing,
unreadable or non-JSON file, a file with no `SurveyArea`, an area with fewer than 3
distinct vertices (a repeated closing point counts once), more than 10000 vertices, more
than 100 areas (the latched history is 100 deep, so a late scorer would lose the rest; the scorer itself holds only 20 by default, its `max_areas`, and refuses further new ids with an ERROR), a
file over 16 MB or nested too deeply, or a vertex without a finite latitude in [-90, 90] and longitude in
[-180, 180], two areas with one label, an `area_id` for a multi-area file, a priority
outside int16, a parameter of the wrong type, or a standard the scorer would read as "not set" (`a` and `b` both 0, or
either negative or not finite): that would leave the scoreboard at 0 % with no
explanation.

Checked against the scorer's example config by reading both (not yet against a running
graph with the scorer): the scorer's `/survey_area` matches this node's topic in the root
namespace; the one `cube_bathymetry` publishes `/demo/mbes/grid`, the scorer's one
`grid_topics` entry (source `fleet`); the grid's frame `demo_survey` is the scorer's
`map_frame`, and the first boat's `<boat>/map_tide` and `<boat>/base_link` match
`water_surface_frame` and `water_surface_boat_frame`. Starting the scorer and this node
together with the boats is the single demo launch (issue #94).

### Boats block each other and the shallows

The demo boats cannot pass through each other and cannot go where the water is
shallower than their draft (0.4 m) at the current tide: land and no-data cells
of the truth grid are walls. They are indestructible; a contact only stops
them, and they can back away. The launch hands `asv_sim` the same grid file the
sonars sample (`collision.grid_file`). `demo.yaml` gives the `demo` model a
4.0 x 1.7 m hull, 0.4 m draft. The demo tide is sped up (`tide_speed_factor`),
so the shallows move in and out within a round; at low water a boat can be
aground and must back out. Contacts are announced on `/asv_sim/collisions`
(`asv_sim_msgs/msg/Collision`). To let boats pass through each other, start
`asv_sim` with `collision.boats:=false` (not a launch argument yet; set it in a
copy of `demo.yaml`). Charted objects (piers, pontoons, piles,
buoys, beacons, rocks, wrecks of the S-57 cells in `asv_sim/enc`) block the boats too
(`charted_objects:=false` turns them off); a contact names the S-57 class in the event. Details: `asv_sim/README.md`.

### When the demo does not come up, or does not stop

- **Nothing starts, `asv_sim` is silent.** The boats group waits and then fails (`group boats
  FAILED: not ready after 180 s: 8 of 36 expected lifecycle nodes seen`) and the `asv_sim`
  process logs nothing after `process started`, not even its parameters. Every new ROS
  process on the computer is stuck creating its DDS participant. Cause, seen 2026-10-21: a
  Fast DDS shared-memory port file under `/dev/shm` that an earlier kill left EMPTY
  (`fastrtps_port7011`, 0 bytes); every later participant opens it and waits forever for a
  header its dead creator never wrote. `run_demo.sh` starts the manager with `--clean-shm`,
  which cleans this on every start, after the demo lock is taken and every check has passed
  (`fastdds shm clean`, then the empty segment files older than 30 s; the lock files
  `*_el`/`*_sl` are empty by design and are kept) and prints one `shared memory: ...` line.
  `demo_manager.py` started any other way (by hand, `demo_boats_selftest.py --demo`, the live
  test) does not clean unless given `--clean-shm`: the demo lock covers only demos, and the
  files can belong to the same user's other ROS work on any domain. By hand, with no ROS
  process of yours running:
  `fastdds shm clean; find /dev/shm -maxdepth 1 -name 'fastrtps_*' -size 0 ! -name '*_el' ! -name '*_sl' -delete`.
- **The demo does not stop, and a new start says another demo is running.** With the
  navigation stack on, nav2's containers ignore SIGINT and SIGTERM under load, so launch
  escalates to SIGKILL (about a minute from closing the map to the last process). The manager
  then has to exit by itself; since 2026-10-21 an exit guard ends it within 20 s of every
  group being stopped (45 s after a signal or once the launch loop has ended), printing every
  thread's stack first and exiting 3, so the lock (an `flock`, released with the process) is
  never held by a hung manager. A second SIGTERM to the manager ends it at once. Since
  2026-10-22 a manager whose own thread is stuck (seen: 28 minutes inside Fast DDS after the
  nav2 containers were killed) is ended too: within about 30 s of the stall during a stop
  (exit 3), or 30 s after no Python could run at all (exit 1, faulthandler's
  `Timeout (0:00:30)!` dump), and whatever its groups left running is stopped by its reaper.
  `kill -USR1 <manager pid>` prints the stacks of a manager that is still running. Everything
  `run_demo.sh` and the manager print is also in `~/data/logs/demo/<run>/console.log`, beside
  that run's bag (every run is kept; the path is the first line printed; runs before
  2026-10-23 are in `~/.local/state/marine_simulation_demo/console/`).

### Known limits

- The pad's buttons are not read at all (`joy_to_helm` has every mode and drive button set to `-1` in `config/demo_params.yaml`), and there is no bridge or command bridge for the mode requests they would send. A boat leaves `manual` only when something publishes on `<boat>/piloting_mode`, with the navigation stack on or off.
- With the navigation stack on, nav2 knows the land from the truth grid and the charted objects (the static layer) and the other boats only from their simulated AIS reports (the AIS layer, `enable_ais`); only the planner reads either, a survey line is not planned at all (the boats do not avoid each other on a line) and a transit in progress is not replanned for a boat at cost 252 (see [The boats see each other: simulated AIS](#the-boats-see-each-other-simulated-ais)). There is no obstacle layer (no sensor sees the other boats).
- The tide topic `/asv_sim/environment/tide_level` is shared by every boat on purpose.
- `asv_sim`'s `set_pose` service and `sim_reset` topic work per boat (they were both broken before issue #88).
- Four `mbes_sim` nodes and `asv_sim` each load the whole truth grid (69 MB for the packaged chart grid, about 27 MB for the demo truth grid); expect memory use to scale with the boat count.

### Tests

```bash
source setup.bash && ./simulation_ws/build.sh asv_sim marine_simulation
./simulation_ws/test.sh asv_sim marine_simulation
```

## Demo launch manager

`demo_manager.py` runs the demo under `launch_manager_proto` (issue #97), the prototype of
the persistent launch and lifecycle manager designed in
`unh_marine_autonomy/docs/launch_manager.md`. Since issue #102 it is the only way to start
the demo: `run_demo.sh` calls it. The manager's own README describes the manager; this is
how the demo uses it.

```bash
export ROS_DOMAIN_ID=...                 # a private one
run_demo.sh                                                     # the helper's command
ros2 run marine_simulation demo_manager.py --clean-shm --layout my_layout.yaml   # the same, by hand
ros2 run marine_simulation demo_manager.py --profile headless   # no CAMP, no window placement
ros2 run marine_simulation demo_manager.py --boats bluefin,clownfish --no-joysticks --no-layout
ros2 run launch_manager_proto launch_manager_proto status       # what is it doing?
```

`config/demo_manager.yaml` has these groups and three profiles:

| Group | Launch file | Rule |
|---|---|---|
| `boats` | `demo_boats_launch.py` (with `lifecycle_guard:=false`) | READY when every boat's eight lifecycle nodes are `active`; `follows: [camp]` |
| `cube` | `demo_cube_launch.py` (the static `earth -> demo_survey` frame and the one `cube_bathymetry` of every boat's soundings, see "One CUBE, one grid") | `requires: [discovery]`, `follows: [camp]`, lifecycle node `/demo/mbes/cube_bathymetry` to `active`, `restart: on-failure` |
| `camp` | `demo_camp_launch.py` (CAMP on the demo's private settings and an emptied live tile cache, via `marine_simulation.demo_support.camp_actions`; not CAMP's own `camp_launch.py`, which would show the operator's settings and an earlier session's coverage) | `requires: [boats]`, `restart: never`: starts only once the boats are READY |
| `target_area` | `demo_target_area_launch.py` (`publish_survey_area.py`, latched, on the target file) | READY when `/survey_area_publisher` is in the graph; `follows: [camp]` |
| `scorer` | `coverage_assessment_launch.py`, parameters generated by `demo_support.scorer_parameters` (the one grid `/demo/mbes/grid` as source `fleet` in `demo_survey`; the tide off the first boat) | `requires: [boats, target_area, cube]`, `follows: [camp]`, lifecycle node `/coverage_assessment` to `active` |
| `rqt` | `demo_rqt_launch.py` (`rqt --perspective-file` on the perspective generated for the boats, on a first start or `--rqt-fresh`, `--perspective @demo-<hash>.perspective` after; see "rqt and the coverage plugin") | no `requires`, `follows: [camp]`, `restart: never`; a missing `rqt` is a log message, never a failed demo |
| `layout` | `demo_layout_launch.py` (`place_windows.py`, once) | `requires: [camp]`, `follows: [camp]`, `restart: never` (run once, see "Window layout") |
| `record` | `demo_record_launch.py` (`demo_record.py`, which runs `ros2 bag record` on `config/demo_record.yaml` into the run directory) | `requires: [discovery]`, `follows: [camp]`, `restart: never`; nothing requires or follows it; `--no-record`, or less free disk than `min_free_gb`, takes it out (see "Recording: every run, in ~/data/logs/demo") |
| `keeper` | `demo_boat_keeper_launch.py` (`demo_boat_keeper.py` on the target file and the roster) | `requires: [boats]`, `follows: [camp]`, READY when `/demo_boat_keeper` is in the graph; `--no-keeper` takes it out (see "Boat keeper") |

Profiles: `demo` (all of them), `headless` (record, boats, cube, target area, scorer and keeper), `boats`
(boats only); `--no-layout` takes `layout` out of every profile, `--no-keeper` `keeper`. The groups that **follow** CAMP stop
when its window closes and the manager exits, so the terminal returns. Boat names come from
`config/demo_roster.yaml` only; the configuration has placeholders that the script fills in.
The helpers the script and the launch files share (`marine_simulation.roster`,
`marine_simulation.demo_support`) are an installed Python package; nothing is loaded by file
path, and a test pins that.

The manager is the only thing that configures and activates the boats' lifecycle nodes. It
sends every transition itself, checks the state first and again just before sending, and a
lost reply cannot strand a node. A node that the launch's `respawn=True` restarts comes
back `unconfigured` and is repaired. **Group stop and start work** (`launch_manager_proto
command stop boats`, `... start boats`); a stopped group's processes are all gone.

**What a helper sees when something is wrong.** CAMP only opens once the boats are READY. If
a boat cannot be brought up, the terminal shows an ERROR line naming the node (`group boats
FAILED: lifecycle node /clownfish/mbes_sim FAILED: configure failed 5 times: ...`) and
`launch_manager_proto status` shows the same, with `!` marking every node that is not
active. The fix is to close the manager (Ctrl-C) and run it again.

The lifecycle guard of the plain launch is not as loud: a node it cannot fix is reported by
the guard's own last line (`did not converge ... saw N of M expected node(s)`) and by the exit
code of the `lifecycle_guard` process in the launch output, and the rest of the launch keeps
running.

Host-only test of the whole thing (about two minutes, needs the datum grids and a private
domain above 100; it never starts CAMP or any GUI):

```bash
ROS_DOMAIN_ID=173 ./simulation_ws/test.sh marine_simulation    # test_demo_manager_live.py
```
