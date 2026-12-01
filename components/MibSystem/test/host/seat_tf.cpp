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
}
