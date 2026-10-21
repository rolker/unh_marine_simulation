# mbes_sim

A multibeam echosounder simulated on a bathymetry grid. One lifecycle node,
`mbes_sim`, pings a fan of beams from the boat's pose, finds where each beam
meets the grid and publishes the detections the real sonar driver would, so the
rest of the survey chain (`detections_to_pointcloud`, CUBE, the coverage scorer)
runs on simulated data unchanged.

## Nodes

### `mbes_sim` (lifecycle)

Configure declares the parameters and creates the publishers; activate opens the
grid, subscribes to the pose source and starts the ping timer.

| Direction | Topic | Type | Notes |
|---|---|---|---|
| in | `odom` | `nav_msgs/Odometry` | The pose when `truth_pose_topic` is empty: the latest message, georeferenced through TF (`earth <- odom frame`), its orientation used as the attitude. |
| in | `<truth_pose_topic>` | `geographic_msgs/GeoPoseStamped` | The pose when `truth_pose_topic` is set: position in degrees, orientation an ENU quaternion (body to ENU, REP-103); buffered and interpolated at the ping time. |
| in | `<tide_level_topic>` | `std_msgs/Float64` | Tide above MLLW, metres; added to the chart depth. |
| out | `depth` | `std_msgs/Float32` | Water depth under the sonar at each ping. |
| out | `detections` | `marine_acoustic_msgs/SonarDetections` | One per ping: `two_way_travel_times`, `rx_angles` (radians, starboard positive), flags all `DETECT_OK`, intensities 1. |
| out | `soundings` | `sensor_msgs/PointCloud2` | The same beams as points in the sonar frame (x forward, y starboard, z down). |

| Parameter | Default | Meaning |
|---|---|---|
| `grid_file` | the packaged `data/US5NH02M.tiff` | Bathymetry GeoTIFF (band 1, depth in metres, positive down, nodata or NaN for no data; the demo uses the generated truth grid). Re-read when changed. |
| `swath_angle` | `120.0` | Full swath, degrees; the beams span `-swath/2` to `+swath/2`. Read every ping (live). |
| `beam_count` | `120` | Beams per ping (live). |
| `beam_spacing` | `across` | `across`: the beams meet a flat seabed at even across-track spacing, `beam_count` points from the port edge stepping `2W / beam_count` with `W = depth * tan(swath / 2)` (one step short of the starboard edge), the spacing the flat swath always had. `angle`: even in angle from edge to edge inclusive, what an equiangular multibeam does. |
| `ping_interval` | `1.0` | Seconds between pings; the timer is replaced when it changes; 0 or less stops pinging. |
| `sonar_frame_id` | `mbes` | `header.frame_id` of the outputs. |
| `tide_level_topic` | `tide_level` | See above. |
| `attitude_latency` | `0.0` | Seconds. The swath is laid from the pose of this long before the ping (see below). |
| `max_range` | `0.0` | Metres; 0 = no limit. A beam whose range along its ray to the seabed is longer is not published (`stats['beams_far']`), and its ray walk stops at the first iterate past the limit, so no grid lookup is spent on it. Read every ping (live); negative or non-finite = off, with a warning. |
| `rx_beamwidth_deg` | `1.0` | Across-track receive beam width, degrees, published as `ping_info.rx_beamwidths` (radians, one per beam) so `detections_to_pointcloud`'s error model uses it instead of its generic device value (and stops warning). Read every ping (live); a non-positive or non-finite value falls back to 1.0 with a warning. |
| `max_incidence_deg` | `0.0` | Degrees from the vertical, in the world frame after the attitude; 0 = no limit. A steeper beam is not published (`stats['beams_oblique']`) and is never walked. Either cull or both may be used. Live, same validation. |
| `truth_pose_topic` | `''` | Empty: pose from `odom`. Set: pose from this `GeoPoseStamped` topic. |
| `pose_buffer_seconds` | `2.0` | How long poses are kept for the latency lookup (at least twice the latency and half a second). |

## The swath

Frames: body `x` forward, `y` port, `z` up (REP-103); the sonar frame is the body
rolled 180 degrees about `x` (the Ben URDF `mbes` joint), so `x` forward, `y`
starboard, `z` down. A beam at steering angle `a` points along `(0, sin a, cos a)`
in the sonar frame.

Each ping, the pose's quaternion rotates every beam into east-north-up and the
ray from the sonar is walked down to the grid: with `d` the unit direction, the
range `r` solves `-d.up * r = W(d.east * r, d.north * r)`, `W` being the water
depth (chart plus tide) at a horizontal offset from the sonar. That is a
fixed-point iteration from the depth under the sonar, four grid lookups per
beam; on a seabed of slope `s` along the beam the error shrinks by
`s * tan(incidence)` per step, a few centimetres on a 10 % slope under a 70
degree beam, and the last value is kept on ground too steep to converge.
Footprints are placed on a local linear frame: the grid positions of the sonar
and of one metre east and north of it, two geodesic solves per ping.

What is published for a beam is its own angle `a` and the range along its ray,
the same quantities the flat swath produced. A projector that rotates the sonar
frame by the true attitude at the ping stamp puts the sounding back where the
ray met the seabed. With zero roll and pitch the detections equal the flat
formula to floating point (`test_swath.py` pins it). A beam the attitude rolls
to or above the horizon is not returned, nor is one whose footprint has no
water; both are counted in the node's `stats`.

Two optional culls take out the horizon-skimmers that a rolled fan produces: with
a 150 degree swath the outer beam is 75 degrees from the vertical, and a 25
degree heel in a turn puts the port or starboard edge at 100 degrees (dropped as
above the horizon) while the beams just inside it sit at 80 to 89 degrees and
reach the seabed hundreds of metres out, a stray sounding far from the swath.
`max_range` drops a beam by its range along the ray (the walk stops at the first
iterate past the limit, before that lookup, so a dropped beam costs nothing; a
beam over ground that shoals under it could in principle have come back under
the limit on a later iterate, which is accepted); `max_incidence_deg` drops it by
its angle from the vertical before any lookup. Both are counted in `stats`
(`beams_far`, `beams_oblique`). The demo sets 120 m and 85 degrees: 120 m keeps
every beam to about 80 degrees in 20 m of water and about 84 in 13 m.

The attitude comes from the pose quaternion directly, never from Euler angles,
so the sign conventions are whatever the producer's are: asv_sim's IMU and truth
pose (REP-103: roll lifts port, pitch lowers the bow) and `mru_transform`'s TF
agree, and the projector downstream rotates by the same quaternion.

Cost: a 60-beam ping is about 0.3 ms on the demo computer.

## Poses, latency and the truth feed

With `truth_pose_topic` empty the node is fed like a real sonar: the latest
`odom`, which carries the navigation estimate's noise, and the sounding header
is stamped at the ping. The pose used is the latest message; nothing is
interpolated between fixes, so a nav rate lower than the ping rate stacks pings
on one fix, exactly as a real system with a slow nav feed would misplace them.

With `truth_pose_topic` set the node reads the simulator's true pose instead
(asv_sim publishes `<boat>/sim/truth_pose` at its dynamics rate: stamp = the
dynamics update time, `frame_id` = the boat's base link) and positions each
ping by interpolating the buffered poses at the ping time: position and
altitude linearly, attitude by slerp (the heading takes the short arc through
north). A ping after the newest pose is extrapolated at the last velocity for
at most one sample interval, attitude held; beyond that the newest pose is
used. The sounding header is still stamped at the ping, so `detections_to_pointcloud`
georeferences it through the navigation TF at that time: the sonar knew where it
truly was, the survey chain only knows what the nav says, and the difference
between the two is the positioning error a slow or noisy nav feed introduces.
That is the point of the feed: the nav rate can be lowered to make the nav
error visible while the ping rate stays high.

`attitude_latency` lays the swath from the pose `latency` seconds before the
ping (interpolated on the truth path; on the odom path the newest fix at or
before that time). The header stamp is unchanged, so the projector applies the
true attitude at the ping while the fan was laid from an older one. On a
straight line nothing changes; in a turn the outer beams move by about
`yaw rate x latency x range`, and a fast roll or pitch change tilts the fan
against the attitude the projector uses. That is how a real attitude sensor's
lag degrades data, and it is why aggressive driving should make worse data than
smooth driving: the error grows with the rates, not with the attitude itself. If
the buffer does not reach back far enough the oldest pose is used and
`stats['latency_clamped']` counts it (a throttled warning says so).

Demo values the demo launch sets (see `marine_simulation`): `truth_pose_topic:
sim/truth_pose`, `attitude_latency: 0.1`, `beam_count: 60`, `swath_angle: 150`.
0.1 s is the order of a real INS-to-sonar time alignment error; with the demo's
30 deg/s turn cap and 25 m ranges it moves an outer beam by about 1.3 m in a hard
turn and nothing on a line.

`stats` (a dict on the node: `pings`, `no_pose`, `latency_clamped`,
`extrapolated`, `beams_up`, `beams_dry`) is readable in tests and from a
debugger; nothing publishes it.

## Tools

`ros2 run mbes_sim build_demo_bathy` builds the demo truth grid from the CCOM
2 m / 4 m compilations (see `demo_bathy.py` and the `marine_simulation` README).

## Tests

`colcon test --packages-select mbes_sim`: `test_swath.py` (geometry and the
pose buffer, no ROS), `test_mbes_sim_node.py` (a real node on a synthetic grid,
poses injected into the callbacks, publishers replaced by recorders),
`test_bathy_grid.py`, `test_demo_bathy.py` (a fake image service; one network
test skips offline).
