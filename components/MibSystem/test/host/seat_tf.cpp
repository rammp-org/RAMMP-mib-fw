#include <cassert>
#include <chrono>
#include <cmath>
#include <limits>
#include <string_view>

#include "seat_tf.hpp"

using namespace std::chrono_literals;

int main() {
#ifdef MIB_SEAT_TF
  static_assert(mib::publish_seat_tf && std::string_view(mib::planar_child_frame) == "base_footprint");
#else
  static_assert(!mib::publish_seat_tf && std::string_view(mib::planar_child_frame) == "base_link");
#endif
  using Clock = std::chrono::steady_clock;
  const Clock::time_point oldest{1s};
  const auto now = oldest + 250ms;
  const std::chrono::system_clock::time_point wall{123s};
  auto convert = [&](std::optional<mib::SeatPose> pose, Clock::time_point last = {}) {
    return mib::seat_transform(pose, oldest, last, now, wall);
  };
  mib::SeatPose pose{.elevation_mm = 140};
  auto tf = convert(pose);
  assert(tf && tf->header.frame_id == "base_footprint" && tf->child_frame_id == "base_link");
  assert(tf->header.stamp.sec == 122 && tf->header.stamp.nanosec == 750000000);
  assert(tf->transform.translation.x == 0 && tf->transform.translation.y == 0);
  assert(std::abs(tf->transform.translation.z - 0.140) < 1e-12);
  assert(tf->transform.rotation.w == 1);

  // Rotate each body axis into footprint coordinates and compare its vertical projection.
  for (float nose_up : {-30.f, 0.f, 30.f}) {
    for (float left_up : {-20.f, 0.f, 20.f}) {
      pose.pitch_deg = nose_up;
      pose.roll_deg = left_up;
      const auto q = convert(pose)->transform.rotation;
      const double pitch = nose_up * std::numbers::pi / 180;
      const double roll = left_up * std::numbers::pi / 180;
      assert(std::abs(2 * (q.x * q.z - q.w * q.y) - std::sin(pitch)) < 1e-12);
      assert(std::abs(2 * (q.y * q.z + q.w * q.x) - std::cos(pitch) * std::sin(roll)) < 1e-12);
      assert(std::abs(2 * (q.x * q.y + q.w * q.z)) < 1e-12); // forward axis has zero yaw
    }
  }
  assert(!convert(std::nullopt));
  assert(!convert(pose, oldest));
  assert(!convert(pose, now));
  assert(!mib::seat_transform(pose, now + 1ms, {}, now, wall));
  for (auto field : {&mib::SeatPose::elevation_mm, &mib::SeatPose::pitch_deg, &mib::SeatPose::roll_deg}) {
    auto invalid = pose;
    invalid.*field = std::numeric_limits<float>::quiet_NaN();
    assert(!convert(invalid));
  }

  // /base/joint_states: every URDF joint, the measured ones from the legs, the encoder stamp,
  // and only once per new sample.
  const mib::SeatUrdfJoints urdf{.main_left_arm_rad = -0.2,
                                 .main_right_arm_rad = -0.21,
                                 .rear_caster_arm_rad = 0.3,
                                 .main_left_rod_m = -0.02,
                                 .main_right_rod_m = -0.021};
  auto js = mib::seat_joint_states(urdf, oldest, {}, now, wall);
  assert(js && js->name.size() == 11 && js->position.size() == 11);
  assert(js->velocity.empty() && js->effort.empty());
  assert(js->header.stamp.sec == 122 && js->header.stamp.nanosec == 750000000);
  assert(js->name[0] == "motor_swing_arm_l" && js->position[0] == -0.2);
  assert(js->name[2] == "rear_caster_swing_arm" && js->position[2] == 0.3);
  assert(js->name[4] == "motor_elevator_rod_r" && js->position[4] == -0.021);
  for (size_t i = 5; i < 11; ++i) {
    assert(js->position[i] == 0.0);
  }
  assert(!mib::seat_joint_states(std::nullopt, oldest, {}, now, wall));
  assert(!mib::seat_joint_states(urdf, oldest, oldest, now, wall));
  assert(!mib::seat_joint_states(urdf, now + 1ms, {}, now, wall));
  auto nan_joints = urdf;
  nan_joints.rear_caster_arm_rad = std::numeric_limits<double>::quiet_NaN();
  assert(!mib::seat_joint_states(nan_joints, oldest, {}, now, wall));
}
