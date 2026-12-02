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

  void begin(Clock::time_point readback_start) {
    *this = {};
    readback_start_ = round_start_ = readback_start;
  }

  Field field() const { return field_; }
  Clock::time_point readback_start() const { return readback_start_; }
  const char *failure() const { return failure_; }

  Result check_time(Clock::time_point now) {
    using namespace std::chrono_literals;
    if (now - readback_start_ >= 3s)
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
      // A released drive reads a steady 120-190 mA sensor offset on snorlax (2026-12-02), and an
      // exact-zero rule failed when one reading hit 0 and the next did not. PWM is checked every
      // round, so the current only has to stay inside the bound.
      if (value < -300 || value > 300)
        return fail("post-release current exceeds 300 mA");
      field_ = Field::Position;
      break;
    case Field::Position:
      if (int64_t(value) - target < -int64_t(tolerance) || int64_t(value) - target > tolerance)
        return fail("released position outside target tolerance");
      low_ = std::min(low_.value_or(value), value);
      high_ = std::max(high_.value_or(value), value);
      if (int64_t(*high_) - *low_ > 5)
        return fail("post-release movement exceeds 5 counts");
      // A complete released round: disabled, zero PWM, bounded current, steady position.
      if (!released_since_)
        released_since_ = now;
      if (now - *released_since_ >= 500ms)
        return Result::Arrived;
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
  Clock::time_point readback_start_{};
  Clock::time_point round_start_{};
  std::optional<Clock::time_point> released_since_;
  std::optional<int32_t> low_, high_;
  const char *failure_ = "";
};

} // namespace mib
