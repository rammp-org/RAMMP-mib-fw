#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iterator>
#include <numbers>
#include <optional>

#include "messages/joint_state_message.hpp"
#include "messages/odometry_message.hpp"
#include "seat_kinematics.hpp"
#include "seat_leg_map.hpp"

namespace mib {

#ifdef MIB_SEAT_TF
inline constexpr bool publish_seat_tf = true;
#else
inline constexpr bool publish_seat_tf = false;
#endif
inline constexpr char footprint_frame[] = "base_footprint";
inline constexpr auto planar_child_frame = publish_seat_tf ? footprint_frame : rammp::kBaseFrame;

/// The ROS time of `oldest`, in the same clock domain as wheel odometry.
inline rammp::Time encoder_stamp(std::chrono::steady_clock::time_point oldest,
                                 std::chrono::steady_clock::time_point now,
                                 std::chrono::system_clock::time_point wall_now) {
  const auto epoch = wall_now.time_since_epoch() - (now - oldest);
  const auto sec = std::chrono::floor<std::chrono::seconds>(epoch);
  const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(epoch - sec);
  return {.sec = static_cast<int32_t>(sec.count()), .nanosec = static_cast<uint32_t>(ns.count())};
}

inline std::optional<rammp::TransformStamped> seat_transform(
    const std::optional<SeatPose> &pose, std::chrono::steady_clock::time_point oldest,
    std::chrono::steady_clock::time_point last_sent, std::chrono::steady_clock::time_point now,
    std::chrono::system_clock::time_point wall_now) {
  if (!pose || oldest <= last_sent || oldest > now || !std::isfinite(pose->pitch_deg) ||
      !std::isfinite(pose->roll_deg) || !std::isfinite(pose->elevation_mm)) {
    return std::nullopt;
  }
  constexpr double half_rad_per_deg = std::numbers::pi / 360.0;
  const double pitch = -pose->pitch_deg * half_rad_per_deg;
  const double roll = pose->roll_deg * half_rad_per_deg;
  const double sp = std::sin(pitch), cp = std::cos(pitch);
  const double sr = std::sin(roll), cr = std::cos(roll);
  // R_y(pitch) R_x(roll), zero yaw relative to the planar footprint.
  return rammp::TransformStamped{
      // The oldest contributing encoder time.
      .header = {.stamp = encoder_stamp(oldest, now, wall_now), .frame_id = footprint_frame},
      .child_frame_id = rammp::kBaseFrame,
      .transform = {.translation = {.x = 0, .y = 0, .z = pose->elevation_mm / 1000.0},
                    .rotation = {.x = cp * sr, .y = sp * cr, .z = -sp * sr, .w = cp * cr}}};
}

/// The base URDF's joints for /base/joint_states, from the seat legs' measured joints.
///
/// Every non-fixed joint of the base URDF, so robot_state_publisher can place every link. Only
/// the seat legs are measured; the others are published where they are held: the carriages at 0
/// (where the seat model assumes them; never commissioned), the front caster at 0 (not driven),
/// the rear caster's actuator and shock rods at 0 (the URDF holds that actuator fixed to the
/// chassis, not linked to the arm). Stamped with the oldest contributing encoder sample, and
/// only once per new sample. From ewang360's rammp-org/RAMMP-mib-fw#96.
inline std::optional<rammp::JointState> seat_joint_states(
    const std::optional<SeatUrdfJoints> &joints, std::chrono::steady_clock::time_point oldest,
    std::chrono::steady_clock::time_point last_sent, std::chrono::steady_clock::time_point now,
    std::chrono::system_clock::time_point wall_now) {
  if (!joints || oldest <= last_sent || oldest > now) {
    return std::nullopt;
  }
  const double measured[] = {joints->main_left_arm_rad, joints->main_right_arm_rad,
                             joints->rear_caster_arm_rad, joints->main_left_rod_m,
                             joints->main_right_rod_m};
  if (!std::all_of(std::begin(measured), std::end(measured),
                   [](double value) { return std::isfinite(value); })) {
    return std::nullopt;
  }
  rammp::JointState message{};
  message.header.stamp = encoder_stamp(oldest, now, wall_now);
  message.name = {rammp::kJointMainSwingArmLeft,     rammp::kJointMainSwingArmRight,
                  rammp::kJointRearCasterSwingArm,   rammp::kJointMainElevatorRodLeft,
                  rammp::kJointMainElevatorRodRight, rammp::kJointMainPlateLeft,
                  rammp::kJointMainPlateRight,       rammp::kJointFrontCasterSwingArm,
                  rammp::kJointFrontCasterMotorRod,  rammp::kJointRearCasterMotorRod,
                  rammp::kJointRearCasterDampenerRod};
  // The five measured joints first, in name order; the held ones at 0.
  message.position.assign(std::begin(measured), std::end(measured));
  message.position.resize(message.name.size(), 0.0);
  return message;
}

} // namespace mib
