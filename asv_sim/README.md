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

Boats are indestructible. By default a contact only keeps a boat from getting
any further into what it touches: no damage, no penalty, no reset. Two opt-in
settings change that, both off (0) by default so every configuration that does
not set them behaves exactly as before (pinned bit for bit by
`test/test_contact_pin.py`): restitution makes boats bounce off each other and
off charted objects ([Bumper boats](#bumper-boats-restitution)), and soft
grounding lets a keel plough into a shoal before it stops
([Soft grounding](#soft-grounding)). The demo (`config/demo.yaml`) sets both.
Implemented in
`asv_sim/collision.py` and called by `Dynamics` once per integration
sub-step (after the position and the current are applied, before course and
speed over ground are computed), so a long stalled gap is resolved step by
step and a boat cannot tunnel through a shore or another hull.

- **Boat to boat.** The hull is a capsule of the model's `length` and `beam`.
  A boat that would overlap another is moved out along the contact normal by
  the overlap, so boats touch and slide but never pass through each other, and
  backing away is always free. Only the boat being stepped moves; the other
  boat is untouched (with restitution its velocity changes, never its
  position). Two boats put on top of each other (`set_pose`, a roster)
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
  turning away is free either way. A contact with a restitution above 0
  takes an impulse instead of this rule, and a soft-grounding contact the
  drag below.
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
| `collision.stop_on_terrain` | `false` | A boat that touches the bottom or the shore stops dead whatever the angle; `false` keeps the part of its speed along the shore and slides. Boats and charted objects slide unless their restitution is above 0; with `collision.soft_grounding` it applies to the walls only. Read once at start |
| `collision.boat_restitution` | `0.0` | Boat-to-boat coefficient of restitution, 0 to 1; 0 is the blocking above ([Bumper boats](#bumper-boats-restitution)). Live |
| `collision.object_restitution` | `0.0` | The same against a charted object, 0 to 1. Live |
| `collision.max_spin_rate` | `90.0` deg/s | Most yaw rate one impact may add, 0 to 720; 0: impacts never spin a hull. Live |
| `collision.bounce_min_speed` | `1.0` m/s | Closing speed under which a bouncing contact is inelastic (resting contact), 0 to 10. Live |
| `collision.soft_grounding` | `false` | A keel in the bottom ploughs with a drag instead of stopping ([Soft grounding](#soft-grounding)). Live |
| `collision.grounding_drag` | `6.0` 1/(m s) | Deceleration per metre of keel in the bottom and per m/s, 0 to 1000. Live |
| `collision.grounding_backing_factor` | `0.25` | Share of that drag on a boat moving toward deeper water, 0 to 1. Live |
| `collision.grounding_stop_depth` | `0.3` m | Keel depth in the bottom at which the bottom is a wall again (never more than the draft), 0.01 to 100. Live |
| `collision.grounding_crawl_speed` | `0.5` m/s | Speed under which a boat moving up the slope stops, 0 to 10. Live |
| `collision.grid_file` | `''` | Bathymetry GeoTIFF (as `mbes_sim.bathy_grid` reads it); empty: no terrain collision. Read once at start; an unreadable file stops the node |
| `collision.enc_dir` | `''` | One S-57 `.000` cell or a directory of cells (flat, or one directory per cell as in an ENC_ROOT); empty: no charted objects. Read once at start with GDAL's OGR S-57 driver; an unreadable path, a class override that is not known, or cells more than half a degree apart stop the node. Point it at the cells of the area only (overlapping cells of different scales would all be read) |
| `collision.enc_footprints` | `[]` | Overrides `CLASS=metres` of the footprints below (radius of a point, half width of a line); `0` leaves the class out, e.g. `BOYLAT=1.5`, `SLCONS=0` |
| `models.<name>.length` | `4.0` m | Hull length (0.01 to 1000); must not be less than `beam` |
| `models.<name>.beam` | `1.7` m | Hull width |
| `models.<name>.draft` | `0.4` m | Keel depth; the boat grounds where the water is shallower |

`collision.grid_file` is loaded whole into memory (about 27 MB for the demo
truth grid, 69 MB for the chart grid); do not point it at a multi-gigabyte
compilation.

The live settings are checked (range, type, finite) before they are taken; a
refused `ros2 param set` leaves the resolver as it was. In Python they are
attributes of `Collisions` (`Collisions(..., boat_restitution=0.7)`,
`Collisions.configure(...)`, `asv_sim.collision.SETTINGS`).

### Bumper boats (restitution)

With `collision.boat_restitution` (or `collision.object_restitution`) above 0,
a contact that is closing (the contact point's relative velocity along the
contact normal `vn < 0`; boats at rest in contact, or separating, get nothing)
is an impulse along the normal instead of the velocity rule above. The
position correction (no overlap) is the same as without it.

- **Velocities.** Each boat's velocity through the water is built in the world
  frame from its surge and sway (`speed`, `sway`) and its heading; the point
  velocity adds `w * (r_n, -r_e)` for the yaw rate `w` (clockwise, as the
  headings) of a hull whose yaw state can carry a spin, with `r` the contact
  point (on the hull capsule's outline) from the hull's centre.
- **Impulse.** `j = -(1 + e) vn / sum(1/m + k^2/I)` over the one or two hulls
  (a charted object is immovable: no term), with `m` the model's `mass`,
  `k = r_n n_e - r_e n_n` the lever of the contact point about the normal
  `n`, and the `k^2/I` term only for a hull that can spin. Each hull's
  velocity changes by `+-j n / m` and its yaw state by `+-j k / I`, and the
  velocity is written back into `speed` and `sway`. Head on between equal
  boats the rammer keeps `(1 - e)/2` of its speed and the target takes
  `(1 + e)/2`; momentum is conserved and the kinetic energy changes by
  `j vn (1 - e) / 2 <= 0`: an impact never adds energy (`e <= 1`).
- **Yaw inertia.** `I = m (L^2 + B^2) / 12`, a uniform rectangle of the
  hull's `length` and `beam` (241667 kg m^2 for the demo's 2000 kg, 35 m by
  15 m). Not the jet drive's thin disc `m r^2 / 2` with `r` the
  `rudder_distance` (and `yaw_inertia_coefficient`): that radius tunes the
  steering response, it is not the hull's size, and would make the 35 m hull
  spin like a dinghy. The contact acts at the hull outline, so the inertia
  comes from the same outline.
- **Spin.** It goes into the yaw state that integrates: the jet's `yaw_rate`,
  or the prop drive's Nomoto state (`nomoto_yaw_rate`, and `yaw_rate` for
  the step's output) when `nomoto_length > 0`. It decays through the normal
  yaw dynamics (the jet's damping, the Nomoto lag back to the rudder's rate,
  at most `nomoto_max_time_constant`). The prop drive without Nomoto sets
  its rate from the rudder on every step, so it has nothing to carry a spin:
  it is treated as a hull that does not turn on impact (no `k^2/I` term).
  `collision.max_spin_rate` bounds the rate one impact adds: if a hull would
  exceed it the whole impulse is scaled down to the bound, and if the hull
  centres then still close, a second inelastic push with the spins frozen
  stops that. Both steps are energy-safe; the bound costs bounce.
- **No sideslip.** A model with `max_lateral_acceleration` 0 has no `sway` and
  cannot carry a sideways velocity. The impulse is computed as for a free
  hull and then projected onto its surge: the sideways part is lost to its
  keel. So a boat without sideslip is not shoved sideways (a T-bone neither
  moves nor turns it unless it has a spin state; the rammer is left with what
  a free target would leave it), momentum is not conserved (the water takes
  the rest) and energy only drops. Full bumper-boat behaviour needs sideslip.
  With sideslip, the sideslip model then turns a sideways velocity toward
  the hull axis (at most `max_lateral_acceleration`) while the drift drag
  takes it.
- **Resting contact.** Under `collision.bounce_min_speed` of closing speed the
  impulse is inelastic (`e = 0`): a boat held against a hull or a pier by its
  thrust rests there (and pushes a boat along) instead of bouncing on every
  step. The thrust adds about 0.33 m/s a step at the demo's 30 Hz, so the
  1 m/s default keeps a held stick from bouncing.
- **Events.** Unchanged: one `~/collisions` message and one INFO line per
  contact onset, with the closing speed. `Collisions.bounces` counts the
  impulses applied with `e > 0`.
- **Long hops.** Unchanged: a hop is at most half a beam, so two demo boats
  closing at 80 m/s (2.7 m per 30 Hz step) are always caught.

Offline, the demo (`config/demo.yaml`, `e` 0.7 boats and 0.4 objects, a
stopped target, 30 Hz, numbers just after the hit; `Dynamics` and `Collisions`
as they run in the node):

| Hit | Rammer after | Target after | Spin (peak) |
|---|---|---|---|
| In line, bow into the stern, 10 m/s | 1.4 m/s | 8.2 m/s | none |
| In line, 30 m/s | 4.3 m/s | 24.2 m/s (energy x 0.67) | none |
| T-bone, centred, 30 m/s | 4.3 m/s | 22.8 m/s sideways (2 m/s after 4 s) | none |
| 45 deg onto the side 5 m aft of centre, 10 m/s | 7.0 m/s | 4.1 m/s | 15 and 11 deg/s |
| The same at 30 m/s | 20.7 m/s | 12.5 m/s | 46 and 29 deg/s |

A hull glancing a pier at 15 deg and 10 m/s leaves it at 4.4 m/s turned 14 deg
away (35 deg/s at the peak); at 45 deg and 30 m/s it runs on along the pier at
23 m/s (69 deg/s at the peak). The second hit of a glance is usually the stern
swinging in after the bow was pushed off.

### Soft grounding

With `collision.soft_grounding` a keel in the bottom no longer stops the boat:
where the clearance (grid depth + tide - draft, the least over the five hull
points) is negative but the water is not dry, the step is let through and a
terrain contact is still made (its event at the onset, as before). The
penetration is `p = draft - water`, at the deepest hull point.

- **Drag.** The velocity through the water `V = (speed, sway)` is slowed by
  `grounding_drag * p * |V|`, against the motion whichever way the boat moves,
  integrated implicitly (`V / (1 + dt * drag * p)`: it shrinks and never
  reverses, at any step length). At a steady penetration the speed falls
  linearly with the distance ploughed (`dv/dx = -drag * p`), so a boat stops
  within a definite distance, a longer one the faster it came. It vanishes at
  rest, so any thrust moves a grounded boat. A viscous form (the drag grows
  with how much bottom the keel moves and how fast) rather than a dry
  friction, which would hold a boat whose reverse is weaker than the friction.
- **Backing out.** Moving toward deeper water (the contact normals point
  there; every one within 90 deg of the velocity) the keel slides back along
  the furrow it ploughed: `grounding_backing_factor` of the drag.
- **Stop.** Moving up the slope slower than `grounding_crawl_speed` the boat
  stops (the thrust starts it again next step, so held forward it creeps on);
  a keel deeper than `grounding_stop_depth` (at most the draft), dry ground
  (water 0 or less) and no data stay walls, handled by the blocking rule and
  `stop_on_terrain` as without soft grounding.

Offline, the demo hull (draft 0.4 m, drag 6, backing 0.25, stop depth 0.3 m)
on linear shoals, from the first contact:

| Shoal | Stick | 9 to 10 m/s | 28.5 m/s |
|---|---|---|---|
| 1 % (the mud is 30 m wide) | released | 12.9 m, 3.6 s, keel 0.13 m in | 24.9 m, 2.8 s, keel 0.26 m in |
| 1 % | held forward | ploughs on to the wall, 30 m in | the same |
| 10 % (3 m wide) | either | 2.6 to 2.8 m, 0.3 to 0.4 s | 1.8 m, 0.1 s (the wall) |

Afloat again (the bow's keel out of the bottom) after full reverse in 1 to
3 s, after the demo watchdog's recovery (half reverse) in 2 to 8 s.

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

## Reduced simulator and control-loop check

`launch/reduced_sim_launch.py` starts only the control and transform path for
ben, so the control and transform code (`helm_manager`, `mru_transform`,
`asv_helm`) can run for real without the robot description, bathymetry, datum
grids or MBES that `demo_boats_launch.py` needs. Four nodes, not the five the
issue (#120) names: `joy_to_helm` is left out, since the check publishes the
helm itself.

| Node | Name | Source of its settings |
|---|---|---|
| `asv_sim` | `/asv_sim` | `cw4.yaml`, `ben.yaml`, `mru_frame` set to `ben/base_link` |
| `mru_transform_node` | `/ben/mru_transform` | ben's `nav` sensor topics and frames |
| `asv_helm` | `/ben/asv_helm` | its defaults (cw4/ben limits) |
| `helm_manager` | `/ben/helm_manager` | ben's `output_type`, `max_speed`, `max_yaw_speed`; starts in `manual` |

The launch file lists every value it copies from repositories this one does
not depend on (`ben_project11`, `unh_marine_autonomy`'s
`robot_core_launch.py`, `marine_simulation`'s `sim_robot_launch.py`) and its
source. ben's `asv_helm` PID block is not copied: it runs only on the
`cmd_vel` path, which the check's helm sequence never uses.

`noise:=zero` (the default) sets every sensor, model and current-jitter noise
parameter to 0 and the steady current (1.0 m/s by default) to 0;
`noise:=ben` keeps asv_sim's defaults. The parameter names are in
`asv_sim/reduced_loop.py` (`ZERO_NOISE_PARAMS`), with everything else the
check uses: the helm sequence, the thresholds, the tolerances and the
expected graph and transform edges.

### Running it

`helm_manager` and `mru_transform` must be on the path (`exec_depend`s of this
package, not built by this repository's CI). If `ros2 pkg prefix helm_manager`
fails, build it into an overlay first. `CORE_SRC` is the `src` folder of the
layer that holds `unh_marine_autonomy`: set it to your layer's `src`, for
example `$HOME/project11/core/src` on a Jazzy machine and
`$HOME/project11/rolling/core/src` on the Rolling one:

```bash
CORE_SRC="$HOME/project11/core/src"
SCRATCH="$(mktemp -d)"
colcon --log-base "$SCRATCH/log" build \
  --base-paths "$CORE_SRC/unh_marine_autonomy/helm_manager" \
  --build-base "$SCRATCH/build" --install-base "$SCRATCH/install" \
  --parallel-workers 4 --cmake-args -DBUILD_TESTING=OFF
source "$SCRATCH/install/local_setup.bash"
```

Then, with a `ROS_DOMAIN_ID` no other graph uses, two runs and their
comparison:

```bash
export ROS_DOMAIN_ID=78
ros2 run asv_sim asv_sim_loop_check --out run1.json
ros2 run asv_sim asv_sim_loop_check --out run2.json
ros2 run asv_sim asv_sim_loop_check --compare run1.json run2.json
```

The check starts `ros2 launch asv_sim reduced_sim_launch.py` in its own
process group and stops it at the end. It waits until `asv_helm` and
`helm_manager` report `active`, all four nodes are in the graph and the first
`/ben/odom` and `/tf` have arrived, then publishes a helm at 10 Hz on
`/ben/piloting_mode/manual/helm` (asv_sim zeroes throttle and rudder 0.5 s
after the last command):

1. **standby**, 5 s, throttle 0.5, rudder 0. The check first sets `standby`
   on `/ben/piloting_mode` until `/ben/piloting_mode/standby/active` reads
   true, waits for its helm publisher to match `helm_manager`, and confirms
   the path downstream (`helm_manager` to `asv_helm` on
   `marine/control/helm`, `asv_helm` to `asv_sim` on `control/throttle` and
   `control/rudder`), so no motion means gating, not a broken pipe.
   `helm_manager` must drop the helm: the boat, at rest with no current, must
   not move, and `/asv_sim/ben/have_commands` must stay false.
2. **straight**, 20 s, throttle 0.5, rudder 0, after `manual` is confirmed
   active.
3. **turn**, 20 s, throttle 0.5, rudder +0.5.

Exit status 0 means every assertion held; each is printed. `--noise ben`
runs with the default noise and current; `--turn-rudder -0.5` turns to port
(both are negative checks: they must fail).

### What it asserts

From the stamped `/tf` pose (`ben/map` to `ben/base_link_north_up` for the
position, `ben/base_link_north_up` to `ben/base_link` for the ENU yaw, each
at its own message stamp; speed and distance come from successive positions,
never a twist):

- standby: displacement under 0.5 m, `have_commands` never true, standby
  confirmed active, the check's helm publisher matched with `helm_manager`
  (reported on its own), and the downstream control links present;
- manual confirmed active before the straight and turn legs;
- straight: distance over 15 m, heading change under 3 degrees;
- turn: yaw decreases by more than 10 degrees (positive rudder is a starboard
  turn), and `/tf` brackets the final pose 19 s into the leg;

and from the graph:

- the four nodes, each once (a second copy on the domain fails), ignoring
  the check's own node, `launch_ros_<pid>` and hidden nodes; `asv_helm` and
  `helm_manager` `active`;
- `/tf` has one publisher, `mru_transform`, and no subscriber but
  `mru_transform` (and the check): no `transform_listener_impl_*` node. Only
  the check's own endpoint is set aside here; a hidden node on `/tf` counts;
- the five edges `mru_transform` publishes: `earth` to `ben/map`, `ben/map`
  to `ben/odom`, `ben/map` to `ben/base_link_north_up` (on each position),
  `ben/base_link_north_up` to `ben/base_link` and to `ben/base_link_level`
  (on each orientation); there is no `ben/odom` to `ben/base_link` edge;
- `ben/map` to `ben/base_link_north_up`, the two orientation edges and
  `/ben/odom` at 5 Hz within 10 % over the straight leg (ben's 20 Hz
  dynamics, navigation every 4th step). The messages stamped inside the leg
  are counted over its whole length, so a stall reads as a low rate.

Reported, not asserted: `/ben/odom`'s pose against the `/tf` pose at the same
stamp while the boat moves (`odom_skew` in the record, an `INFO` line in the
output). `mru_transform` builds each odometry message in its velocity
callback, under the velocity's stamp, from the latest position and
orientation it has processed. The three arrive on separate subscriptions, so
when the velocity is processed first the pose is one navigation step (0.2 s,
about 0.46 m at 2.3 m/s) older than its stamp. Over seven noise-zero runs on
2026-12-03, 720 of 1400 odometry samples (0 to 91 % per run) carried the
previous step's pose, the rest the right one, none other. That is a defect
in `mru_transform`, for its own issue; the check measures motion from `/tf`
so that it does not depend on it.

### The record and its tolerances

`--out` writes a JSON record: the final position and yaw (see below), the
straight leg's steady speed (second half of the leg), compared within
`TOLERANCES`; the turn rate, recorded and printed by `--compare` as information only (below); the node list, transform edges, publisher counts and the two
lifecycle states, compared exactly; the measured rates, compared against
5 Hz within 10 %; and the noise set and `ROS_DISTRO`.

Tolerances (`TOLERANCES`), set on Rolling on 2026-12-03 from noise-zero runs.
With no noise the runs differ only in where each command lands against
asv_sim's 20 Hz dynamics steps: a leg starts up to one step (d = 0.05 s)
later in one run than in another.

| Item | Run 1 | Run 2 | Difference | Step bound | Tolerance |
|---|---|---|---|---|---|
| Final position (x, y), m | 62.196, 0.550 | 62.140, 0.516 | 0.065 | 0.343 | 0.35 |
| Final yaw, deg | -119.340 | -119.340 | 0.000 | 0.40 | 0.8 |
| Steady speed, m/s | 2.3414 | 2.3414 | 0.000 | none | 0.024 (chosen) |
| Turn rate, deg/s | -7.918 | -7.914 | 0.0045 | not compared | information only |

- Final position: the worst case of the step mechanism. A straight-leg start
  offset moves the final pose by v·d; a turn-leg start offset moves the pose
  19 s into the turn along the arc by v·d·2·sin(θ/2), θ the yaw turned
  (about 150 degrees). At v = 2.34 m/s that is 0.117 × (1 + 1.93) = 0.343 m;
  the tolerance is that bound, rounded up.
- Final yaw: twice one step's worth (0.40 degrees at 7.9 deg/s).
- Turn rate: not compared (changed 2026-12-04). It comes from the first and
  last 5 Hz `/tf` samples inside the turn leg, and their phase after the helm
  command varies over a whole 0.2 s navigation period, not one 0.05 s step.
  Five noise-zero Jazzy runs of one build gave -7.880 to -7.933 deg/s, and two
  of them were 0.052 deg/s apart, past the 0.04 tolerance this item had.
  The final yaw, interpolated at a fixed 19 s, already catches a real change
  in turn rate (0.8 degrees over 19 s is about 0.04 deg/s), so the rate stays
  in the record and `--compare` prints it as information.
- Steady speed: step phase does not change a steady speed (seven runs spread
  0.0000004 m/s), so no mechanism sets this one. 0.024 m/s is a chosen
  margin, about 1 % of the speed.

Twice the two-run difference alone was too tight: runs 1 and 2 fell on the
same step phase, and seven runs spread 0.092 m, 0.22 degrees, 0.0000004 m/s
and 0.019 deg/s. The final pose is the `/tf` pose 19 s after the turn leg
starts (the stamp of its first helm, sent the moment the leg begins),
interpolated between the samples that bracket that time by their message
stamps (`FINAL_POSE_ELAPSED_S`, `interpolate_pose`).

Over seven runs every assertion held, the exact items were identical, and
every pair stayed within tolerance. With `noise:=ben` the standby leg
drifted 4.8 m on the 1.0 m/s current and the straight leg's heading changed
5.0 degrees, both failing as expected, while gating (`have_commands` never
true), the control links, the graph, the edges, the rates and the turn sign
held. With `--turn-rudder -0.5` only the starboard assertion failed (yaw
+157.1 degrees).

Not compared: the odometry pose and twist (body-frame speed), the roll, pitch and
heave from waves, the tide, and anything on the `cmd_vel` path.

### Comparing with Jazzy

The launch file and the check run on both Rolling and Jazzy, with
`helm_manager` and `mru_transform` on the path. Record a run on the Jazzy
machine and compare it with a Rolling record:

```bash
ros2 run asv_sim asv_sim_loop_check --out jazzy.json
ros2 run asv_sim asv_sim_loop_check --compare rolling.json jazzy.json
```

Both records should come from the same `asv_sim` code (a backport's commits
have new ids, so compare the code, not the sha). `--compare` first judges each
record by its own assertions (two failed runs that agree prove nothing), then
applies the same tolerances; the distro is recorded but not compared.
`odom_skew` is not compared either: it depends on whether the `mru_transform`
on each layer matches the odometry pose to its stamp (mru_transform#55).
Before that fix it varied from run to run on one build (0 to 91 %, see above),
so a difference in it between two records says nothing about the distros.
