#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>

namespace mib {

struct SeatAxisTravel {
  int32_t from, to, min, max, tolerance;
  uint32_t max_speed, max_acceleration;
};

struct SeatAxisProfile {
  uint32_t velocity{}, acceleration{}; // zero velocity means hold without enabling
};

// A single normalized trapezoid scaled to each joint's distance. Both bounds
// can be set by a different joint. Controller profile units are integer counts.
inline std::optional<std::array<SeatAxisProfile, 3>>
seat_group_profile(const std::array<SeatAxisTravel, 3> &axes) {
  std::array<double, 3> distance{};
  double rate = std::numeric_limits<double>::max();
  double acceleration = rate;
  for (size_t i = 0; i < axes.size(); ++i) {
    const auto &a = axes[i];
    if (a.min >= a.max || a.from < a.min || a.from > a.max || a.to < a.min || a.to > a.max ||
        a.tolerance < 0 || !a.max_speed || !a.max_acceleration)
      return std::nullopt;
    const double travel = std::abs(static_cast<double>(a.to) - a.from);
    if (travel <= a.tolerance)
      continue;
    distance[i] = travel;
    rate = std::min(rate, a.max_speed / travel);
    acceleration = std::min(acceleration, a.max_acceleration / travel);
  }
  std::array<SeatAxisProfile, 3> plan{};
  for (size_t i = 0; i < axes.size(); ++i) {
    if (distance[i] == 0)
      continue;
    auto scale = [&](double normalized, uint32_t cap) {
      return static_cast<uint32_t>(
          std::clamp(std::round(distance[i] * normalized), 1.0, static_cast<double>(cap)));
    };
    plan[i] = {scale(rate, axes[i].max_speed), scale(acceleration, axes[i].max_acceleration)};
  }
  return plan;
}

} // namespace mib
