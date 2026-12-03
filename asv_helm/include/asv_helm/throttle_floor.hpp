// Center for Coastal and Ocean Mapping
// University of New Hampshire
// Copyright 2026, All rights reserved.

#ifndef ASV_HELM__THROTTLE_FLOOR_HPP_
#define ASV_HELM__THROTTLE_FLOOR_HPP_

#include <algorithm>
#include <cmath>

namespace asv_helm
{

/// The least throttle asv_helm sends while the rudder is over, so the boat can steer.
///
/// A jet turns only with thrust, and a prop boat near a stop steers only on the wash over
/// its rudder, so the twist path has always floored the throttle at `factor * |rudder|`
/// (0.5 since the twist support of 2023). At speed the boat steers on its own speed and the
/// floor only forces throttle: half throttle at full rudder fed a speed runaway on the
/// 2026-10-22 demo boats. With `steerage_speed` > 0 the floor fades linearly with the
/// measured surge, from all of it at rest to none at `steerage_speed` and above.
/// `steerage_speed` 0 (the default), or a surge that is not known (no fresh odometry),
/// keeps the full floor: the historical behaviour.
/// The floor is at most 1, the full throttle, so a factor above 1 cannot raise the
/// throttle asv_helm publishes past the [-1, 1] it clamps to.
inline double throttleFloor(
  double rudder, double factor, double steerage_speed, double surge, bool surge_known)
{
  const double floor = std::min(1.0, factor * std::abs(rudder));
  if (!(steerage_speed > 0.0) || !surge_known || !std::isfinite(surge)) {
    return floor;
  }
  return floor * std::max(0.0, 1.0 - std::abs(surge) / steerage_speed);
}

/// Whether a value is usable as `min_throttle_rudder_factor` or `steerage_speed`.
inline bool validFloorParameter(double value)
{
  return std::isfinite(value) && value >= 0.0;
}

}  // namespace asv_helm

#endif  // ASV_HELM__THROTTLE_FLOOR_HPP_
