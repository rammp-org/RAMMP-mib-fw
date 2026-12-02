#pragma once

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <optional>

namespace mib {

/// Poll-time verification for the snorlax RC bench configuration. Each observation is one
/// SDO. The four readings in a round are sequential, bounded in age rather than atomic.
class ReleaseCheck {
public:
  using Clock = std::chrono::steady_clock;
  enum class Field { Disabled, Pwm, CurrentMa, Position };
  enum class Result { Waiting, Arrived, Failed };

  void begin(Clock::time_point released, int32_t position) {
    *this = {};
    released_ = round_start_ = released;
    low_ = high_ = position;
  }

  Field field() const { return field_; }
  const char *failure() const { return failure_; }

  Result check_time(Clock::time_point now) {
    using namespace std::chrono_literals;
    if (now - released_ >= 3s)
      return fail("post-release verification timed out");
    if (now - round_start_ > 150ms)
      return fail("post-release feedback stale");
    return Result::Waiting;
  }

  Result observe(int32_t value, Clock::time_point now, int32_t target, int32_t tolerance) {
    using namespace std::chrono_literals;
    if (check_time(now) == Result::Failed)
      return Result::Failed;
    switch (field_) {
    case Field::Disabled:
      if (!value)
        return fail("drive not switch-on disabled after release");
      field_ = Field::Pwm;
      break;
    case Field::Pwm:
      if (value != 0)
        return fail("nonzero PWM after release");
      field_ = Field::CurrentMa;
      break;
    case Field::CurrentMa:
      if (value < -300 || value > 300)
        return fail("post-release current exceeds 300 mA");
      if (zero_since_ && value != 0)
        return fail("post-release current returned after zero");
      zero_current_ = value == 0;
      field_ = Field::Position;
      break;
    case Field::Position:
      if (int64_t(value) - target < -int64_t(tolerance) || int64_t(value) - target > tolerance)
        return fail("released position outside target tolerance");
      low_ = std::min(low_, value);
      high_ = std::max(high_, value);
      if (int64_t(high_) - low_ > 5)
        return fail("post-release movement exceeds 5 counts");
      if (zero_current_) {
        if (!zero_since_)
          zero_since_ = now;
        if (now - *zero_since_ >= 500ms)
          return Result::Arrived;
      }
      round_start_ = now;
      field_ = Field::Disabled;
      break;
    }
    return Result::Waiting;
  }

private:
  Result fail(const char *reason) {
    failure_ = reason;
    return Result::Failed;
  }
  Field field_{Field::Disabled};
  Clock::time_point released_{};
  Clock::time_point round_start_{};
  std::optional<Clock::time_point> zero_since_;
  int32_t low_{}, high_{};
  bool zero_current_{};
  const char *failure_ = "";
};

} // namespace mib
