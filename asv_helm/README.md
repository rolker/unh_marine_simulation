# asv_helm
ROS node that converts Twist messages to ASV pilot commands

## Twist input (`cmd_vel`)

- **Throttle:** a PID (`marine::PID`, parameters under `pid.*`) on the odometry surge
  (`odom` `twist.twist.linear.x`, body axes) toward `twist.linear.x`, clamped to [-1, 1]. With
  no odometry fresher than 1 s it falls back to `twist.linear.x / max_speed`.
- **Rudder:** open loop, `-twist.angular.z / max_yaw_speed`, clamped to [-1, 1].
- **Throttle floor:** while the rudder is over, the throttle is at least
  `min_throttle_rudder_factor * |rudder|` (or at most its negative when going astern), so a jet,
  which turns only with thrust, or a prop boat near a stop, which steers only on its wash, can
  turn. With `steerage_speed` > 0 the floor fades linearly with the measured surge, to none at
  `steerage_speed` and above, where the boat steers on its own speed
  (`include/asv_helm/throttle_floor.hpp`).

| Parameter | Default | Meaning |
|---|---|---|
| `max_speed` | `2.75` m/s | Scales the open-loop throttle fallback: the drive's real top speed |
| `max_yaw_speed` | `0.5` rad/s | Yaw rate that full rudder is taken to give |
| `min_throttle_rudder_factor` | `0.5` | Throttle floor per unit of rudder; 0 turns the floor off |
| `steerage_speed` | `0.0` m/s | Surge at which the floor has faded out; 0 keeps the full floor at every speed (the historical behaviour) |

All are read at configure. A `min_throttle_rudder_factor` or `steerage_speed` that is negative
or not finite fails the configure transition.
