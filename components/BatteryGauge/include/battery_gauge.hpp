#pragma once

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <optional>
#include <span>

namespace mib {

/// @brief One point of a battery's voltage-to-charge curve: the pack voltage at rest (no
/// load, settled) and the charge it means.
struct BatteryCurvePoint {
  float volts;   ///< Pack voltage at rest, V.
  float percent; ///< Charge at that voltage, 0..100.
};

/// @brief True if `curve` can be interpolated: at least two points, volts strictly rising,
/// percent never falling and within 0..100.
constexpr bool battery_curve_valid(std::span<const BatteryCurvePoint> curve) {
  if (curve.size() < 2) {
    return false;
  }
  for (size_t i = 0; i < curve.size(); i++) {
    if (curve[i].percent < 0.0f || curve[i].percent > 100.0f) {
      return false;
    }
    if (i > 0 &&
        (curve[i].volts <= curve[i - 1].volts || curve[i].percent < curve[i - 1].percent)) {
      return false;
    }
  }
  return true;
}

/// @brief The charge, 0..100, at `volts` on `curve` (battery_curve_valid): linear between
/// the two points either side, the first point's percent below it and the last's above.
constexpr float battery_percent_at(std::span<const BatteryCurvePoint> curve, float volts) {
  if (volts <= curve.front().volts) {
    return curve.front().percent;
  }
  const auto high = std::find_if(curve.begin() + 1, curve.end(),
                                 [volts](const BatteryCurvePoint &p) { return volts <= p.volts; });
  if (high == curve.end()) {
    return curve.back().percent;
  }
  const auto &low = *(high - 1);
  const float t = (volts - low.volts) / (high->volts - low.volts);
  return low.percent + t * (high->percent - low.percent);
}

/// @brief How many of `curve`'s points lie above `empty_volts`: battery_curve_floored()'s size
/// is this plus one.
constexpr size_t battery_points_above(std::span<const BatteryCurvePoint> curve, float empty_volts) {
  return static_cast<size_t>(
      std::count_if(curve.begin(), curve.end(),
                    [empty_volts](const BatteryCurvePoint &p) { return p.volts > empty_volts; }));
}

/// @brief `curve` with its bottom moved up to `empty_volts`: that voltage reads 0 %, the last
/// point still reads 100 %, and in between the curve keeps its shape, rescaled. Points at or
/// below `empty_volts` are dropped. For an operating floor above the cells' own empty point.
/// N must be battery_points_above(curve, empty_volts) + 1; check the result with
/// battery_curve_valid().
template <size_t N>
constexpr std::array<BatteryCurvePoint, N>
battery_curve_floored(std::span<const BatteryCurvePoint> curve, float empty_volts) {
  std::array<BatteryCurvePoint, N> floored{};
  const float floor_percent = battery_percent_at(curve, empty_volts);
  const float range = curve.back().percent - floor_percent;
  floored[0] = {empty_volts, 0.0f};
  size_t next = 1;
  for (const auto &point : curve) {
    if (point.volts > empty_volts && next < N && range > 0.0f) {
      floored[next++] = {point.volts, (point.percent - floor_percent) / range * 100.0f};
    }
  }
  return floored;
}

/// @brief The chair battery's charge from its voltage readings, steady while the motors
/// draw current.
///
/// A reading under load sags below the battery's resting voltage, and a voltage-to-charge
/// curve is only true at rest. So the caller says whether each reading was taken at rest
/// (nothing has drawn current for a while), and the gauge reports:
/// - the median of the last `window` readings taken at rest, for up to `hold` after the
///   newest of them. While the chair drives, the number stands still.
/// - after `hold` with no reading at rest (driving without a pause that long), the median
///   of the readings under load since then. That is low by the sag, so the number errs
///   towards empty rather than going stale.
/// - nothing before the first reading.
///
/// Not thread-safe: the caller locks. No allocation.
class BatteryGauge {
public:
  using Clock = std::chrono::steady_clock;

  /// Most readings a median takes.
  static constexpr size_t kMaxWindow = 32;

  struct Config {
    std::span<const BatteryCurvePoint> curve; ///< battery_curve_valid().
    size_t window;                            ///< Readings per median, 1..kMaxWindow.
    Clock::duration hold;                     ///< How long a rested estimate stands under load.
  };

  explicit BatteryGauge(const Config &config)
      : config_(config) {
    config_.window = std::clamp<size_t>(config_.window, 1, kMaxWindow);
  }

  /// One pack voltage reading. `rested`: nothing drew current for long enough before it.
  void add(float volts, bool rested, Clock::time_point now) {
    if (!std::isfinite(volts)) {
      return;
    }
    if (rested) {
      // An estimate older than hold is stale: start over rather than mix it in.
      if (rested_.count > 0 && now - rested_at_ > config_.hold) {
        rested_.clear();
      }
      rested_.push(volts, config_.window);
      rested_at_ = now;
      loaded_.clear(); // only readings under load since the last rest count
    } else {
      loaded_.push(volts, config_.window);
    }
  }

  /// The smoothed pack voltage the charge is read from, or nothing before any reading.
  std::optional<float> volts(Clock::time_point now) const {
    if (rested_.count > 0 && now - rested_at_ <= config_.hold) {
      return rested_.median();
    }
    if (loaded_.count > 0) {
      return loaded_.median();
    }
    if (rested_.count > 0) {
      return rested_.median(); // held past hold, but nothing newer to go on
    }
    return std::nullopt;
  }

  /// The charge, 0..100, or nothing before any reading.
  std::optional<float> percent(Clock::time_point now) const {
    const auto v = volts(now);
    if (!v) {
      return std::nullopt;
    }
    return battery_percent_at(config_.curve, *v);
  }

  /// True if the number comes from readings at rest (not held past `hold`).
  bool rested(Clock::time_point now) const {
    return rested_.count > 0 && now - rested_at_ <= config_.hold;
  }

  /// Forget every reading.
  void reset() {
    rested_.clear();
    loaded_.clear();
  }

private:
  struct Ring {
    std::array<float, kMaxWindow> values{};
    size_t next{0};
    size_t count{0};
    void push(float v, size_t window) {
      values[next] = v;
      next = (next + 1) % window;
      count = std::min(count + 1, window);
    }
    void clear() {
      next = 0;
      count = 0;
    }
    float median() const {
      std::array<float, kMaxWindow> sorted = values;
      std::sort(sorted.begin(), sorted.begin() + count);
      return count % 2 == 1 ? sorted[count / 2]
                            : 0.5f * (sorted[count / 2 - 1] + sorted[count / 2]);
    }
  };

  Config config_;
  Ring rested_;
  Ring loaded_;
  Clock::time_point rested_at_{};
};

} // namespace mib
