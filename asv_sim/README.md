# asv_sim
ROS Nodes that simulates a generic ASV.

## Update and navigation rates

One timer drives the node. Every tick steps the dynamics of every platform;
every `nav_update_divisor`-th tick also publishes the navigation outputs
(position, orientation, velocity, and the tide level), right after that
tick's dynamics, so a navigation message always carries the state of the
update it follows and the two rates cannot drift in phase.

| Parameter | Type | Default | Range | Meaning |
|-----------|------|---------|-------|---------|
| `update_rate` | double, Hz | `20.0` | 0.1 to 200 | Dynamics steps per second |
| `nav_update_divisor` | int | `4` | 1 to 1000 | Publish navigation on every N-th update: nav rate = `update_rate` / N |

The defaults are the 0.05 s and 0.2 s timers the node used to have. Both
are live: a new `update_rate` replaces the timer, a new divisor applies on the
next update. The upper bound is a 5 ms period; the Python dynamics and contact
resolution for a few boats take about a millisecond per tick, and a rate the
node cannot keep makes it fall behind its own clock until `max_step` /
`max_substeps` drop simulated time. `ros2 param set /asv_sim update_rate 25`
is refused as a type mismatch (the parameter is a double): send `25.0`.

Each platform also publishes its **truth pose** on `<namespace>/sim/truth_pose`
(`geographic_msgs/GeoPoseStamped`) on EVERY dynamics update, independent of the
divisor: the true latitude, longitude and ellipsoidal altitude and the true
roll, pitch and heading as a quaternion in the IMU's ENU convention (yaw
counter-clockwise from east, `euler2quat(90 deg - heading, pitch, roll)`), no
sensor noise, stamped with the update time, `frame_id` =
`platforms.<name>.base_link_frame` (default `<name>/base_link`). It is for
consumers that are part of the simulation (`mbes_sim` lays its swath from it);
`platforms.<name>.publish_truth_pose` (default true) removes the publisher.

The demo (`config/demo.yaml`) steps at 30 Hz with the divisor at 3: the
simulated multibeam places each ping from the 30 Hz truth pose, while the
10 Hz navigation fixes are what the rest of the stack sees, so the soundings
projection interpolates between fixes and a hard turn at speed costs data
quality through navigation error between fixes.

## Navigation outputs: frames

Every navigation message is stamped with the platform's `mru_frame` (a
body-aligned sensor frame, e.g. `<boat>/motion_sensor`). The velocity
(`geometry_msgs/TwistWithCovarianceStamped`) is in **body axes**, REP 103:
`linear.x` forward, `linear.y` left. It is the noisy SOG/COG rotated by the same
attitude the orientation message reports. That is the contract of the real
boats' sources (bizzyboat: mavros `local_position/velocity_body`, and the SBG
driver's body velocity). `mru_transform` rotates the velocity from its
`header.frame_id` into `base_link`, so the body components reach `odom` as
surge and sway. Until 2026-10-22, asv_sim sent east/north components under the
body frame. `odom` then carried them as surge and sway, and `asv_helm`'s speed PID
read a boat heading west at 10 m/s as -10 m/s.

A model with sideslip (below) moves along its whole water-relative velocity, so
SOG/COG carry the skid and the body velocity shows it as sway: a boat skidding
in a hard turn to starboard slides to port, `linear.y` > 0, and its `linear.x`
is the surge only, less than the speed over the ground.

## Environment: the current, and the tidal current

The steady current (`environment.current.speed`, m/s, default 1.0, and
`environment.current.direction`, degrees the water flows toward, default 90) is
uniform and applied to every boat every step, with the jitter of
`environment.current.noise.speed` / `.direction` added. A launch wanting still water
sets the speed to 0 (`demo_boats_launch.py` does, through `current_speed`).

A **tidal current** (git-bug 4f8744a, in its spatial form) can be added to it. It is
driven by the tide's rate of change, lives at a few *stations* on the channel axis,
and is weaker in shallow water. Off by default; every parameter is live.

| Parameter | Type | Default | Meaning |
|---|---|---|---|
| `environment.current.tidal.enabled` | bool | `false` | Add the tidal current to the steady one. |
| `environment.current.tidal.stations.latitudes`, `.longitudes` | double[] | `[]` | Station positions, degrees (parallel arrays). |
| `environment.current.tidal.stations.flood_directions` | double[] | `[]` | Direction the water flows on the flood at each station, degrees; the ebb is the reverse. |
| `environment.current.tidal.stations.peak_speeds` | double[] | `[]` | Speed at each station at peak flood, m/s. |
| `environment.current.tidal.influence_m` | double | `1500.0` | Beyond this distance from the nearest station the tidal part is zero; it fades linearly over the last 20 % (full strength within 80 % of it). |
| `environment.current.tidal.ebb_factor` | double | `1.0` | Peak ebb speed as a fraction of the peak flood speed. |
| `environment.current.tidal.channel_depth` | double | `0.0` | Depth at which the current has its full speed; shallower water scales it by depth / channel_depth, never below `shallow_floor`. 0: no attenuation. |
| `environment.current.tidal.shallow_floor` | double | `0.2` | Least attenuation factor. |

**Time.** The signal `s(t)` is the derivative of the harmonic tide (`getTide`: the
same constituents, phases and `environment.tide.speed_factor`, so a compressed tide
cycle gives a correspondingly faster current cycle), divided by the sum over the
constituents of amplitude x angular speed, the exact bound of that derivative. So
`s` runs between about -1 and 1: 0 at high and low water, strongest at mid-tide,
positive while the tide rises (the flood). A tide held still (`speed_factor` 0) gives
no tidal current.

**Space.** Speed and direction are interpolated *separately* over the stations
with inverse-distance-squared weights (`1 / max(d, 10 m)^2`): the speed is the
weighted mean of the peak speeds and the direction the weighted circular mean of
the flood directions. A boat midway between two stations whose directions differ
by 90 degrees therefore gets the mean speed at the mean bearing, where a blend of
vectors would have given it 71 % of it; a bend in the channel keeps its speed.
Distances are equirectangular about each station (under 0.1 % off over a few
kilometres). Beyond `influence_m` of every station the tidal part is zero, with
the linear taper above, so the field is continuous at the edge.

**Depth.** With `channel_depth` set, the speed is multiplied by
`clamp(depth / channel_depth, shallow_floor, 1)`, the depth read from the same
bathymetry grid the terrain collision uses (`collision.grid_file`); the node wires
`Environment.depth_at` to it. Without a grid, or off it, the current is not
attenuated there, and the node says so once.

**Result.** The tidal vector (peak speed x |s| x the ebb factor on the ebb x the taper
x the depth factor, along the flood direction or its reverse) is added to the steady
current as vectors; the noise applies to the sum. The stations are checked as a set
(parallel arrays of one length, at least one) when the node starts and whenever
`enabled` is set true; a live change to the arrays passes one array at a time
(`ros2 param set` sets one parameter per call), and until the set agrees again the
stations are read up to the shortest array.

**Watching it.** Each boat's diagnostics carry the current actually applied,
`<asv_sim>/<boat>/diagnostics/current_speed` and `.../current_direction`, and, with
the tidal current on, `.../tide_signal` (`s`), all `std_msgs/Float64`; plot them with
`rqt_plot` or `ros2 topic echo` next to `<asv_sim>/environment/tide_level`.

## Sideslip: skidding in a hard turn

A hull turns by running at a drift angle, and its side force is limited. With
`max_lateral_acceleration` > 0 a hard turn therefore **skids**: the bow turns
as the rudder asks (the yaw-rate law is unchanged), but the path can curve only
as fast as the side force allows, about `max_lateral_acceleration / speed`
radians per second; the difference becomes drift, and the drift costs speed.
The water-relative velocity is a vector in the boat's axes, `speed` (surge,
along the bow, as before) and `sway` (positive to starboard). Each integration
sub-step (`Dynamics._skid`):

1. **Kinematics**: the hull turns by `yaw_rate * dt` under the velocity, which
   keeps its direction in the world, so in the boat's axes it rotates by
   `-yaw_rate * dt` (exact; the speed is unchanged).
2. **Side force**: rotates the velocity back toward the hull axis (the bow, or
   the stern going astern) by at most `max_lateral_acceleration * dt / |V|`.
   Within that the hull grips (drift exactly 0); beyond it the rest stays as
   drift, which the hull takes back at the same rate once the turn eases.
3. **Drift drag**: `drift_drag_coefficient * |sway|` of deceleration along the
   velocity (implicit: the velocity is divided by `1 + dt * k * |sin(drift)|`).

Thrust and the surge drag then act along the bow as before. Position follows
the whole velocity plus the current. Every part is a rotation or an implicit
shrink, so no step length makes it unstable, and the side force per unit mass
never exceeds `max_lateral_acceleration`. With a drift, thrust along the bow
also pulls the path round, so under power the path can curve somewhat tighter
than the side force alone gives. A contact takes away the sway into the
obstacle as it does the surge, and `collision.stop_on_terrain` stops both; a
reset, `set_pose` and an excursion recovery zero the sway, and switching the
sideslip off live drops it. The diagnostics carry `sway` (m/s), `drift_angle`
(deg, the velocity's angle off the hull axis, positive to starboard: a turn to
starboard drifts negative) and `lateral_acceleration` (m/s^2) for a model with
sideslip only.

| Key | Default | Range | Meaning |
|-----|---------|-------|---------|
| `max_lateral_acceleration` | `0.0` m/s^2 | 0 to 1000 | Largest hull side force per unit mass; 0 = no sideslip, the velocity always along the heading (the historical model, unchanged) |
| `drift_drag_coefficient` | `0.0` 1/s | 0 to 100 | Extra deceleration per m/s of sway, along the velocity; only acts with sideslip |

Both are validated (finite, >= 0) and live. Only the demo (`demo.yaml`) sets
them: 5 m/s^2 (the path curves at most about 29 deg/s at 10 m/s, 14 at 20, 8 at
35) and 1.0/s (sideways motion four times as draggy as forward). Offline, 5 s of
full rudder from a steady straight run, at the throttle that held it: from
10 m/s the boat ends at 8.1 m/s gripping on a 15 m radius; from 20 m/s at
9.6 m/s, drift 15 deg (42 at the peak); from 35 m/s at 13.5 m/s, drift 34 deg
(60 at the peak), having lost 14 m/s in the first 1.5 s. Without sideslip all
three keep their speed on a 15 m radius (140 deg/s at 35 m/s).

## Yaw: the prop drive's Nomoto model

The prop drive's yaw rate comes from a rudder law: the water over the rudder
(`rudder_speed`, the larger of the prop wash's square root and the surge)
gives

    r_ss = rudder_coefficient * rudder_speed * sin(rudder_angle) / rudder_distance

a fixed turning radius whatever the speed. Without the Nomoto model (the
default) the boat has exactly that rate as soon as the rudder has its angle:
no yaw inertia, the only lag is the rudder slew (`max_rudder_change_rate`).
With `nomoto_length` > 0 the rate is a first-order state (Nomoto's
first-order ship-steering model):

    T * dr/dt + r = r_ss,    T = nomoto_length / max(|rudder_speed|, nomoto_min_speed)

capped at `nomoto_max_time_constant` when that is > 0. `T` scales with length
over speed, as in ship manoeuvring theory (`T * U / L` is of order 1 for
ships), so a fast boat settles into its turn sooner. The steady turn is
`r_ss`: radius and rate are unchanged, only the build-up and the unwinding
take time. Each integration sub-step is exact for its held inputs,
`r += (r_ss - r) * (1 - exp(-dt / T))` (`Dynamics._nomoto`), so the rate
moves toward `r_ss` and never past it, at any step length. The heading, the
sideslip's kinematics, the heel and the IMU all use that rate.

The yaw-rate noise (`yaw_rate_noise`, per step) is added to the rate the
heading integrates and the IMU publishes, **not** to the state: a lagged
state would sum per-step noise into a random walk of the rate itself (a
centred rudder wandering through 190 deg in 30 s). With a centred rudder the
state stays exactly 0 and the heading wanders exactly as without the lag
(within 11.4 deg over 30 s at 10 m/s, 20 seeds). The state (`nomoto_yaw_rate`)
is zeroed by a reset, `set_pose` and an excursion recovery, and by a contact
that puts a turn back or stops the boat dead (`collision.stop_on_terrain`);
sliding along an obstacle keeps it. Switching the model on live starts from
the current rate, switching it off returns to `r_ss` at once. A model with
the lag adds the diagnostics `yaw_rate_steady` (rad/s, `r_ss`) and
`nomoto_time_constant` (s). The jet drive has its own moment model and
ignores these keys.

| Key | Default | Range | Meaning |
|-----|---------|-------|---------|
| `nomoto_length` | `0.0` m | 0 to 1000 | Length in the time constant; 0 = no lag (the historical model, unchanged) |
| `nomoto_min_speed` | `1.0` m/s | 0.01 to 1000 (> 0) | Floor on the speed in `T`, so `T` stays bounded at rest |
| `nomoto_max_time_constant` | `0.0` s | 0 to 600 | Longest `T`; 0 = no cap |

All three are validated (finite; length and cap >= 0, the floor > 0) and
live. Only the demo (`demo.yaml`) sets them: 10 m on its 35 m hull
(`T * U / L` = 0.29, an arcade-quick hull), the 1 m/s floor and a 2 s cap.
The cap keeps a boat that coasts to rest mid-turn from spinning on for up to
`nomoto_length / nomoto_min_speed` = 10 s. Offline, the time to 63 % of the
new rate after a small rudder step from a steady straight run (demo drive,
no noise, 30 Hz):

| Speed | Water over the rudder | T | 63 % time |
|-------|-----------------------|---|-----------|
| 3 m/s | 3.55 m/s (the wash) | 2.0 s (2.8 uncapped) | 2.0 s |
| 10 m/s | 10 m/s | 1.0 s | 1.0 s |
| 20 m/s | 20 m/s | 0.50 s | 0.50 s |
| 35 m/s | 35 m/s | 0.29 s | 0.30 s |

**With the sideslip** the two compose: the bow rate is the lagged one, the
skid acts on the velocity after the heading turns. In a hard turn from
35 m/s the skid takes the surge, and with it the water over the rudder,
away; the lagged rate trails the falling `r_ss`, so the bow swings on a
little longer and the peak drift is larger (73 deg against 60, full rudder
at the throttle that held 35 m/s), still bounded, and the hull grips again
once the rudder is centred.

**With an open-loop heading controller** (asv_helm's `rudder = -yaw_rate_cmd
/ max_yaw_speed` behind a proportional heading loop) the lag costs phase
margin. The plant's gain from rudder to rate grows with the speed (the rudder
law) while `T` falls with it, so their product, and the phase the lag takes
at crossover, is about the same at every speed; it is the speed-scaled gain
plus the loop's sampling and latency that bring a full-rudder limit cycle
at high speed, and the lag brings it at lower speed than without. Offline
(5 Hz loop, gain 1, command limit and `max_yaw_speed` 0.52, throttle held,
heading steps of 10 to 180 deg, no path-following outer loop): with 0.15 s
of measurement latency the loop settles at every speed up to 40 m/s without
the lag, and limit-cycles from 30 m/s with 10 m; with 0.3 s it limit-cycles
from 30 m/s without the lag (the kind seen in the demo) and from 20 m/s with
it. At 10 m/s and below it settles in every case. A smaller
`nomoto_length`, or a heading gain that falls with the speed, moves the
onset back up.

## Attitude: waves, heel and trim

Roll and pitch are REP-103 about the boat's own axes: roll positive lifts the
port side (starboard down), pitch positive is bow DOWN (a right-handed rotation
about +y, port). The IMU and the truth pose publish them as they are;
`cube_bathymetry`'s projector flips pitch to its own bow-up convention at its
boundary. Three things add up to the attitude:

- **Waves**: the `environment.waves.{heave,roll,pitch}.{amplitudes,periods,phases}`
  harmonic components, multiplied by `environment.waves.scale` (default 1.0;
  0 is flat calm, 0.5 calmer, 2 lively; live).
- **Heel in a turn**: `heel_sign * heel_factor * atan2(lateral, g)`,
  the apparent-gravity angle of the lateral acceleration, clamped to
  `max_heel`. `lateral` is `speed * yaw_rate` for a model without sideslip
  (the path turns with the bow); with sideslip it is the hull side force the
  boat developed (`lateral_acceleration`, at most `max_lateral_acceleration`),
  since a skidding bow turns faster than the path and only the path's
  curvature presses the boat sideways. A positive yaw rate is a turn to
  starboard, so `heel_sign` `+1` leans the boat into the turn (starboard down,
  a planing hull) and `-1` outward (a displacement hull).
- **Trim under throttle**: `trim_factor * atan2(a, g)` bow up while
  accelerating and bow down while braking, plus `running_trim_deg *
  (speed / max_speed)^2` bow up, clamped to `max_trim`.

Heel and trim each follow their target with a first-order lag
(`heel_time_constant`, `trim_time_constant`; implicit step, so a long gap lands
between the old value and the target, never past it), and `set_pose` / a reset
puts both back to 0. The factors default to 0, so every existing model's
attitude is the waves alone. The per-boat diagnostics carry `heel` and `trim`
in degrees (trim bow-up positive) beside `wave_roll` and `wave_pitch`.

| Key | Default | Range | Meaning |
|-----|---------|-------|---------|
| `heel_factor` | `0.0` | 0 to 10 | Fraction of the apparent-gravity angle the boat rolls in a turn; 1 banks like a level turn |
| `heel_sign` | `1.0` | `1.0` or `-1.0` | `+1` into the turn, `-1` outward |
| `heel_time_constant` | `0.5` s | 0 to 60 | Lag of the heel behind its target; 0 = at once |
| `max_heel` | `45.0` deg | 0 to 90 | Clamp on the heel target, either way |
| `trim_factor` | `0.0` | 0 to 10 | Fraction of `atan2(surge acceleration, g)` the bow rises (or drops when braking) |
| `running_trim_deg` | `0.0` deg | -45 to 45 | Bow-up trim at `max_speed`, scaled by the speed squared |
| `trim_time_constant` | `0.5` s | 0 to 60 | Lag of the trim behind its target; 0 = at once |
| `max_trim` | `20.0` deg | 0 to 60 | Clamp on the trim target, either way |

The demo sets `heel_factor` 0.5 with `max_heel` 25: with its 5 m/s^2 side force
the heel is at most 0.5 x atan(5 / 9.8) = 13.5 deg at any speed; `trim_factor`
0.1 (about 4.6 deg under the 10 m/s2 launch (0.1 x atan(10 / 9.8))) and 3 deg of running trim. The
sonar (`mbes_sim`) lays its swath with the true attitude and a short latency,
so a hard turn's roll is what degrades the data, and smooth driving does not.

## Stepping and numerical robustness

`Dynamics.update()` accepts any gap since the previous update.

- Drag (a power of the speed, `drag_exponent`, cubic by default; sign-preserving) and the jet model's yaw damping
  are integrated implicitly, so a step can at most bring the speed or yaw
  rate to rest, never past it. A long step cannot diverge. At the node's
  default 0.05 s step (`update_rate` 20 Hz) the terminal speed under constant thrust is exactly the same
  as with the earlier explicit scheme (`max_speed`), and the acceleration
  transient differs by up to about 2 % where the speed curve bends.
- A gap longer than `max_step` is integrated as equal sub-steps of at most
  `max_step` seconds. At most `max_substeps` sub-steps are taken per update;
  the rest of a longer gap is dropped, with a warning that the platform fell
  behind (logged at most once every 5 s). Noise is applied in every sub-step,
  as it would be for the same number of ordinary updates.
- If a state value (speed, sway, yaw rate and its Nomoto state, position,
  heading, rpm, rudder angle) is not finite after an update, or the arithmetic fails, the platform is
  logged at ERROR level by name, reset to rest (sway and drift included) at
  its last finite position and the node carries on. The node does not exit on a numerical excursion.

Model parameters (`models.<name>.<key>`, set in the model YAML):

| Key | Default | Range | Meaning |
|-----|---------|-------|---------|
| `drag_exponent` | `3.0` | 1 to 4 | Hull drag is `drag_coefficient * |v|^n`, the coefficient derived so thrust and drag balance at `max_speed` for any `n`. `3` is the historical cubic law. `1` (linear) gives the launch and the coast-down one shared time constant, `max_speed * mass / max_force` (= `max_speed^2 * mass / max_power`): the speed reaches 63 % of `max_speed` after it from rest, and falls to 37 % after it with the stick released. `n = 1` is solved in closed form, the rest by Newton on the same monotone equation; below 1 that equation has no unique root, above 4 the coast is longer than cubic and `v^n` overflows sooner |
| `max_substeps` | `100` | 1 to 10000 | Most sub-steps per update; the default covers a 10 s gap, a longer one is dropped with a warning |

## Contact: boats block each other and the bottom

Boats are indestructible. A contact only keeps a boat from getting any
further into what it touches: no damage, no penalty, no reset. Implemented in
`asv_sim/collision.py` and called by `Dynamics` once per integration
sub-step (after the position and the current are applied, before course and
speed over ground are computed), so a long stalled gap is resolved step by
step and a boat cannot tunnel through a shore or another hull.

- **Boat to boat.** The hull is a capsule of the model's `length` and `beam`.
  A boat that would overlap another is moved out along the contact normal by
  the overlap, so boats touch and slide but never pass through each other, and
  backing away is always free. Only the boat being stepped moves; the other
  boat is untouched. Two boats put on top of each other (`set_pose`, a roster)
  are pushed apart on their next step.
- **Boat to bottom.** Needs `collision.grid_file`. Hull clearance is the least,
  over the centre, bow, stern, port and starboard points, of grid depth plus
  tide minus `draft`. Land (negative or zero depth) is graded by its height;
  no-data cells and positions off the grid are the void, a wall. A step that would take the boat into
  negative clearance, shallower than where it is, loses the part of its motion
  that points shallower; if that is not enough it stays where it was. A boat
  that already is aground (a low tide, a `set_pose` onto the shallows) may
  move anywhere that is not shallower, so it can always get out. A boat in
  the void can only move through the void or into water, never onto land or
  a shoal, and a warning names it once. A turn that would swing the hull
  onto land is put back (heading restored, yaw rate and the prop drive's
  Nomoto state zeroed). Between a boat
  and the shore the shore wins: the boat is kept out of the land and may
  overlap the other boat for that step. The datum
  caveat of the demo grid (CCOM does not state it; it is treated as MLLW, as
  the sonar does) applies. Wave heave, roll and pitch are ignored.
- **Long hops.** A step longer than half a beam (a long `max_step`, a fast
  current) is checked in pieces of at most that length, so a thin hull or
  shore cannot be jumped.
- **Speed.** A boat moving into the obstacle keeps only the part of its speed
  that is along the hull axis and across the contact: `speed * (1 - cos^2)`
  of the angle between its heading and the contact normal. With several contacts at once the most restrictive one decides (a corner stops the boat as the wall it faces does). Head on it stops,
  at a glancing angle it keeps sliding, reversing is free. Heading, rpm and
  rudder are not changed. With `collision.stop_on_terrain` a terrain contact
  takes all of the speed whatever the angle (the shore is a wall, not a
  rail; the arcade demo sets it because a fast boat sliding along the shore
  at full speed looks like no collision at all); boats and charted objects
  keep the sliding rule. Thrust still acts next step, so backing off or
  turning away is free either way.
- **Event.** `~/collisions` (`asv_sim_msgs/msg/Collision`, reliable) gets one
  message per contact onset, not one per step; a contact is over after one
  second without overlap (a boat that touches, backs off and touches again
  within a second is one event). The topic is not latched: a subscriber that
  starts later does not see earlier events. The node also logs one INFO line.
  `closing_speed` is the closing speed of the attempted motion, current
  included.
- **Charted objects.** With `collision.enc_dir`, the piers, pontoons, piles,
  buoys, beacons, rocks and wrecks of S-57 ENC cells block boats the same way
  (see below). A contact is named by the S-57 class in the event's `other`.
- **More obstacle sources.** `Collisions.sources` is a list of objects with
  `correct(step, lat, lon)`; boats, charted objects and terrain are three of
  them, run in that order (the bottom has the last word). Another source is
  appended to the list.

| Parameter | Default | Meaning |
|-----------|---------|---------|
| `collision.boats` | `true` | Boats block each other; `false` lets them pass through |
| `collision.stop_on_terrain` | `false` | A boat that touches the bottom or the shore stops dead whatever the angle; `false` keeps the part of its speed along the shore and slides. Boats and charted objects always slide. Read once at start |
| `collision.grid_file` | `''` | Bathymetry GeoTIFF (as `mbes_sim.bathy_grid` reads it); empty: no terrain collision. Read once at start; an unreadable file stops the node |
| `collision.enc_dir` | `''` | One S-57 `.000` cell or a directory of cells (flat, or one directory per cell as in an ENC_ROOT); empty: no charted objects. Read once at start with GDAL's OGR S-57 driver; an unreadable path, a class override that is not known, or cells more than half a degree apart stop the node. Point it at the cells of the area only (overlapping cells of different scales would all be read) |
| `collision.enc_footprints` | `[]` | Overrides `CLASS=metres` of the footprints below (radius of a point, half width of a line); `0` leaves the class out, e.g. `BOYLAT=1.5`, `SLCONS=0` |
| `models.<name>.length` | `4.0` m | Hull length (0.01 to 1000); must not be less than `beam` |
| `models.<name>.beam` | `1.7` m | Hull width |
| `models.<name>.draft` | `0.4` m | Keel depth; the boat grounds where the water is shallower |

`collision.grid_file` is loaded whole into memory (about 27 MB for the demo
truth grid, 69 MB for the chart grid); do not point it at a multi-gigabyte
compilation.

The defaults are the C-Worker 4 (`cw4.yaml`). `coastal_surveyor`, `drix` and
`echoboat240` use them without having been checked against those boats.

### Charted objects

`asv_sim/charts.py` reads the S-57 cells and turns the features of the classes
below into circles (points) and segments with a half-width (lines; the rings of
areas, which are hollow: a boat cannot cross the ring, so it cannot get inside,
but a boat placed inside one is not pushed out). The classes follow the classification of `marine_charts`'s
`S57Dataset::getGrid`, the one behind the real boats' costmap: what it rasterises
as lethal, plus the discrete hazards. Buoys and beacons are ignored there but a
boat can hit them, so they are here. Land (`LNDARE`, `COALNE`) is left to the
bathymetry grid.

| S-57 class | Footprint (m) | Meaning |
|---|---|---|
| `SLCONS` | 1.0 | shoreline construction: piers, quays, walls |
| `PONTON`, `FLODOC` | 0.5 | pontoons and floating docks |
| `PILPNT` | 0.5 | pile |
| `PYLONS` | 1.5 | pylon, bridge support |
| `CAUSWY`, `DAMCON`, `DYKCON`, `GATCON`, `FSHFAC`, `HULKES`, `OBSTRN` | 1.0 | causeway, dam, dyke, gate, fishing facility, hulk, obstruction |
| `WRECKS` | 1.5 | wreck |
| `UWTROC` | 1.0 | underwater or awash rock |
| `BCNCAR`, `BCNISD`, `BCNLAT`, `BCNSAW`, `BCNSPP` | 0.75 | beacons |
| `BOYCAR`, `BOYINB`, `BOYISD`, `BOYLAT`, `BOYSAW`, `BOYSPP` | 1.0 | buoys |

`UWTROC`, `WRECKS` and `OBSTRN` with a charted `VALSOU` block only while that depth
plus the tide is less than the boat's draft; without one, and every other class, at
every tide. (The costmap treats `OBSTRN` as always lethal and `UWTROC`/`WRECKS`
without a sounding as awash; going by the sounding for `OBSTRN` too is a deliberate
difference: the two charted `OBSTRN` soundings in the demo cells are 9 to 10 m.)
Two objects of one class touched within a second are one event (the speed rule still
sees every contact). The footprints are choices made here, not
chart data; a pontoon or pier outline of the chart is thin, so the half-width is
what makes it a thing a hull can hit. Frame: an azimuthal equidistant projection
centred on the loaded data (below a centimetre per kilometre within the half
degree limit); the per-class counts are logged at start.

`enc/` holds the two harbour-scale NOAA cells that cover the demo area, installed
with the package (about 2.3 MB), so a machine needs nothing under `ENC_ROOT`; see
`enc/README.md` for editions and source.
