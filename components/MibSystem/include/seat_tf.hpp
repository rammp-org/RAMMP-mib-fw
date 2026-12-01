#pragma once

#include <chrono>
#include <cmath>
#include <numbers>
#include <optional>

#include "messages/odometry_message.hpp"
#include "seat_kinematics.hpp"

namespace mib {

#ifdef MIB_SEAT_TF
inline constexpr bool publish_seat_tf = true;
#else
inline constexpr bool publish_seat_tf = false;
#endif
inline constexpr char footprint_frame[] = "base_footprint";
inline constexpr auto planar_child_frame = publish_seat_tf ? footprint_frame : rammp::kBaseFrame;

inline std::optional<rammp::TransformStamped> seat_transform(
    const std::optional<SeatPose> &pose, std::chrono::steady_clock::time_point oldest,
    std::chrono::steady_clock::time_point last_sent, std::chrono::steady_clock::time_point now,
    std::chrono::system_clock::time_point wall_now) {
  if (!pose || oldest <= last_sent || oldest > now || !std::isfinite(pose->pitch_deg) ||
      !std::isfinite(pose->roll_deg) || !std::isfinite(pose->elevation_mm)) {
    return std::nullopt;
  }
  // Report the oldest contributing encoder time in the same clock domain as wheel odometry.
  const auto epoch = wall_now.time_since_epoch() - (now - oldest);
  const auto sec = std::chrono::floor<std::chrono::seconds>(epoch);
  const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(epoch - sec);
  constexpr double half_rad_per_deg = std::numbers::pi / 360.0;
  const double pitch = -pose->pitch_deg * half_rad_per_deg;
  const double roll = pose->roll_deg * half_rad_per_deg;
  const double sp = std::sin(pitch), cp = std::cos(pitch);
  const double sr = std::sin(roll), cr = std::cos(roll);
  // R_y(pitch) R_x(roll), zero yaw relative to the planar footprint.
  return rammp::TransformStamped{
      .header = {.stamp = {.sec = static_cast<int32_t>(sec.count()),
                           .nanosec = static_cast<uint32_t>(ns.count())},
                 .frame_id = footprint_frame},
      .child_frame_id = rammp::kBaseFrame,
      .transform = {.translation = {.x = 0, .y = 0, .z = pose->elevation_mm / 1000.0},
                    .rotation = {.x = cp * sr, .y = sp * cr, .z = -sp * sr, .w = cp * cr}}};
}

} // namespace mib
