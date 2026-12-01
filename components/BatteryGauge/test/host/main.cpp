// Host checks for the BatteryGauge: the curve interpolation, the chair's battery_curve
// from MIBconfig.hpp, and the smoothing that keeps the charge still while the chair drives.

#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>

#include "MIBconfig.hpp"
#include "battery_gauge.hpp"

using namespace std::chrono_literals;
using mib::battery_curve_valid;
using mib::battery_percent_at;
using mib::BatteryCurvePoint;
using mib::BatteryGauge;

namespace {

int failures = 0;

#define CHECK(condition)                                                                           \
  do {                                                                                             \
    if (!(condition)) {                                                                            \
      std::printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #condition);                           \
      ++failures;                                                                                  \
    }                                                                                              \
  } while (0)

bool near(float a, float b, float tolerance = 1e-3f) { return std::fabs(a - b) <= tolerance; }

constexpr std::array<BatteryCurvePoint, 3> kCurve{{{40.0f, 0.0f}, {50.0f, 50.0f}, {52.0f, 100.0f}}};

void curve_validity() {
  std::printf("curve validity\n");
  CHECK(battery_curve_valid(kCurve));
  CHECK(battery_curve_valid(mib::config::battery_curve));
  constexpr std::array<BatteryCurvePoint, 1> one{{{40.0f, 0.0f}}};
  CHECK(!battery_curve_valid(one));
  constexpr std::array<BatteryCurvePoint, 2> falling_volts{{{50.0f, 0.0f}, {40.0f, 100.0f}}};
  CHECK(!battery_curve_valid(falling_volts));
  constexpr std::array<BatteryCurvePoint, 2> equal_volts{{{40.0f, 0.0f}, {40.0f, 100.0f}}};
  CHECK(!battery_curve_valid(equal_volts));
  constexpr std::array<BatteryCurvePoint, 2> falling_percent{{{40.0f, 60.0f}, {50.0f, 50.0f}}};
  CHECK(!battery_curve_valid(falling_percent));
  constexpr std::array<BatteryCurvePoint, 2> over_100{{{40.0f, 0.0f}, {50.0f, 101.0f}}};
  CHECK(!battery_curve_valid(over_100));
  constexpr std::array<BatteryCurvePoint, 2> under_0{{{40.0f, -1.0f}, {50.0f, 100.0f}}};
  CHECK(!battery_curve_valid(under_0));
}

void interpolation() {
  std::printf("interpolation\n");
  // On the points.
  CHECK(near(battery_percent_at(kCurve, 40.0f), 0.0f));
  CHECK(near(battery_percent_at(kCurve, 50.0f), 50.0f));
  CHECK(near(battery_percent_at(kCurve, 52.0f), 100.0f));
  // Linear between them, each segment its own slope.
  CHECK(near(battery_percent_at(kCurve, 45.0f), 25.0f));
  CHECK(near(battery_percent_at(kCurve, 51.0f), 75.0f));
  CHECK(near(battery_percent_at(kCurve, 50.5f), 62.5f));
  // Clamped outside.
  CHECK(near(battery_percent_at(kCurve, 0.0f), 0.0f));
  CHECK(near(battery_percent_at(kCurve, 39.9f), 0.0f));
  CHECK(near(battery_percent_at(kCurve, 52.1f), 100.0f));
  CHECK(near(battery_percent_at(kCurve, 80.0f), 100.0f));
  // Usable at compile time, as MIBconfig's static_assert needs.
  static_assert(battery_percent_at(kCurve, 45.0f) == 25.0f);
}

void floored_curve() {
  std::printf("floored curve\n");
  // kCurve with its bottom at 45 V, which read 25 % on it: 45 V -> 0, 50 V (50 %) ->
  // (50 - 25) / 75 = 33.3 %, 52 V -> 100. Points at or below the floor are dropped.
  constexpr size_t n = mib::battery_points_above(kCurve, 45.0f) + 1;
  static_assert(n == 3);
  constexpr auto floored = mib::battery_curve_floored<n>(kCurve, 45.0f);
  static_assert(battery_curve_valid(floored));
  CHECK(near(floored[0].volts, 45.0f) && near(floored[0].percent, 0.0f));
  CHECK(near(floored[1].volts, 50.0f) && near(floored[1].percent, 100.0f / 3.0f));
  CHECK(near(floored[2].volts, 52.0f) && near(floored[2].percent, 100.0f));
  // The shape between is kept: halfway along the old 45..50 segment is halfway here too.
  CHECK(near(battery_percent_at(floored, 47.5f), 50.0f / 3.0f));
  CHECK(near(battery_percent_at(floored, 44.0f), 0.0f));
  // A floor exactly on a point does not duplicate it.
  constexpr size_t on_point = mib::battery_points_above(kCurve, 50.0f) + 1;
  static_assert(on_point == 2);
  constexpr auto from_50 = mib::battery_curve_floored<on_point>(kCurve, 50.0f);
  static_assert(battery_curve_valid(from_50));
  CHECK(near(battery_percent_at(from_50, 51.0f), 50.0f));
  // A floor at or above full leaves nothing to interpolate: invalid, which MIBconfig's
  // static_assert catches.
  constexpr auto too_high = mib::battery_curve_floored<1>(kCurve, 52.0f);
  static_assert(!battery_curve_valid(too_high));
}

void chair_curve() {
  std::printf("chair curve (VISET 13S6P Li-ion, floor %.1f V)\n", mib::config::battery_empty_volts);
  const auto &curve = mib::config::battery_curve;
  // The floor Alex chose reads 0 %, the charger's 54.6 V reads 100 %, clamped outside.
  CHECK(near(curve.front().volts, mib::config::battery_empty_volts));
  CHECK(near(battery_percent_at(curve, 46.5f), 0.0f));
  CHECK(near(battery_percent_at(curve, 40.0f), 0.0f));
  CHECK(near(battery_percent_at(curve, 54.6f), 100.0f));
  CHECK(near(battery_percent_at(curve, 58.0f), 100.0f));
  // Never falls as the voltage rises, and stays in 0..100, across and past the range.
  float last = -1.0f;
  for (float v = 30.0f; v <= 60.0f; v += 0.01f) {
    const float p = battery_percent_at(curve, v);
    CHECK(p >= last && p >= 0.0f && p <= 100.0f);
    last = p;
  }
  // The same shape as the cells' curve: every point above the floor maps linearly.
  const auto &cells = mib::config::battery_cell_curve;
  const float floor_percent = battery_percent_at(cells, mib::config::battery_empty_volts);
  for (const auto &point : cells) {
    if (point.volts > mib::config::battery_empty_volts) {
      CHECK(near(battery_percent_at(curve, point.volts),
                 (point.percent - floor_percent) / (100.0f - floor_percent) * 100.0f, 0.01f));
    }
  }
  // What the chair has read at rest: 46.4 V and 46.8 V (2026-11-30, run down), 50.0 V
  // (2026-12-01, after charging).
  const float low = battery_percent_at(curve, 46.4f);
  const float run_down = battery_percent_at(curve, 46.8f);
  const float today = battery_percent_at(curve, 50.0f);
  std::printf("  46.4 V -> %.1f %%, 46.8 V -> %.1f %%, 50.0 V -> %.1f %%\n", low, run_down, today);
  CHECK(near(low, 0.0f));
  CHECK(run_down > 0.0f && run_down < 10.0f);
  CHECK(today > 50.0f && today < 60.0f);
}

BatteryGauge::Clock::time_point at(std::chrono::seconds s) {
  return BatteryGauge::Clock::time_point{} + 1h + s;
}

void gauge_empty_and_median() {
  std::printf("gauge: nothing before a reading; median of the window\n");
  BatteryGauge gauge({.curve = kCurve, .window = 5, .hold = 10min});
  CHECK(!gauge.percent(at(0s)));
  CHECK(!gauge.volts(at(0s)));
  CHECK(!gauge.rested(at(0s)));

  gauge.add(50.0f, true, at(0s));
  CHECK(gauge.percent(at(0s)) && near(*gauge.percent(at(0s)), 50.0f));
  CHECK(gauge.rested(at(0s)));
  // Two readings: the mean of the two middles.
  gauge.add(51.0f, true, at(1s));
  CHECK(near(*gauge.volts(at(1s)), 50.5f));
  // A spike (a contact bounce, a regen burst) does not move the median.
  gauge.add(50.0f, true, at(2s));
  gauge.add(58.0f, true, at(3s));
  gauge.add(50.0f, true, at(4s));
  CHECK(near(*gauge.volts(at(4s)), 50.0f));
  // The window slides: five readings at 51 V push the old ones out.
  for (int i = 5; i < 10; i++) {
    gauge.add(51.0f, true, at(std::chrono::seconds{i}));
  }
  CHECK(near(*gauge.volts(at(9s)), 51.0f));
  // A non-finite reading is ignored.
  gauge.add(std::numeric_limits<float>::quiet_NaN(), true, at(10s));
  CHECK(near(*gauge.volts(at(10s)), 51.0f));
  gauge.reset();
  CHECK(!gauge.volts(at(10s)));
}

void gauge_holds_while_driving() {
  std::printf("gauge: holds the rested charge while the chair drives\n");
  BatteryGauge gauge({.curve = kCurve, .window = 15, .hold = 10min});
  for (int i = 0; i < 15; i++) {
    gauge.add(50.0f, true, at(std::chrono::seconds{i}));
  }
  // Nine minutes of driving, sagging to 45..47 V: the charge stays at 50 %.
  for (int i = 15; i < 15 + 9 * 60; i++) {
    gauge.add(45.0f + static_cast<float>(i % 3), false, at(std::chrono::seconds{i}));
    if (i % 60 == 0) {
      CHECK(near(*gauge.percent(at(std::chrono::seconds{i})), 50.0f));
    }
  }
  CHECK(gauge.rested(at(554s)));
  // Past the hold (10 min after the last reading at rest), it follows the readings under
  // load: the median of 45, 46, 47 is 46 V.
  const auto late = at(14s) + 10min + 1s;
  CHECK(!gauge.rested(late));
  CHECK(near(*gauge.volts(late), 46.0f));
  CHECK(near(*gauge.percent(late), 30.0f));

  // The chair stops and rests: the first reading at rest replaces the stale estimate
  // (the pre-drive 50 V) rather than being outvoted by it, and the readings under load
  // are dropped.
  const auto rest = late + 30s;
  gauge.add(49.0f, true, rest);
  CHECK(gauge.rested(rest));
  CHECK(near(*gauge.volts(rest), 49.0f));
  // Driving again at once: back to holding the new rested value.
  gauge.add(44.0f, false, rest + 1s);
  CHECK(near(*gauge.volts(rest + 1s), 49.0f));
  // Past the hold again, only the readings under load since that rest count: 44 V, not
  // the earlier drive's 45..47.
  CHECK(near(*gauge.volts(rest + 10min + 1s), 44.0f));
}

void gauge_short_stops() {
  std::printf("gauge: a stop inside the hold blends with the earlier rest\n");
  BatteryGauge gauge({.curve = kCurve, .window = 5, .hold = 10min});
  for (int i = 0; i < 5; i++) {
    gauge.add(50.0f, true, at(std::chrono::seconds{i}));
  }
  for (int i = 5; i < 65; i++) {
    gauge.add(46.0f, false, at(std::chrono::seconds{i}));
  }
  // Two readings at rest after a minute's drive: the median still says 50 V, so a short
  // stop does not swing the number; three more and it has moved to the new level.
  gauge.add(49.5f, true, at(65s));
  gauge.add(49.5f, true, at(66s));
  CHECK(near(*gauge.volts(at(66s)), 50.0f));
  gauge.add(49.5f, true, at(67s));
  gauge.add(49.5f, true, at(68s));
  gauge.add(49.5f, true, at(69s));
  CHECK(near(*gauge.volts(at(69s)), 49.5f));
}

void gauge_boot_under_load() {
  std::printf("gauge: readings under load alone still give a number\n");
  BatteryGauge gauge({.curve = kCurve, .window = 3, .hold = 10min});
  gauge.add(48.0f, false, at(0s));
  CHECK(!gauge.rested(at(0s)));
  CHECK(near(*gauge.volts(at(0s)), 48.0f));
  gauge.add(47.0f, false, at(1s));
  gauge.add(46.0f, false, at(2s));
  gauge.add(45.0f, false, at(3s));
  CHECK(near(*gauge.volts(at(3s)), 46.0f));
}

void gauge_window_limits() {
  std::printf("gauge: window clamped to 1..kMaxWindow\n");
  BatteryGauge zero({.curve = kCurve, .window = 0, .hold = 10min});
  zero.add(48.0f, true, at(0s));
  zero.add(50.0f, true, at(1s));
  CHECK(near(*zero.volts(at(1s)), 50.0f)); // a window of 1: the last reading
  BatteryGauge huge({.curve = kCurve, .window = 1000, .hold = 10min});
  for (int i = 0; i < 100; i++) {
    huge.add(i < 60 ? 40.0f : 50.0f, true, at(std::chrono::seconds{i}));
  }
  // The last kMaxWindow (32) readings are all 50 V.
  CHECK(near(*huge.volts(at(99s)), 50.0f));
}

} // namespace

int main() {
  curve_validity();
  interpolation();
  floored_curve();
  chair_curve();
  gauge_empty_and_median();
  gauge_holds_while_driving();
  gauge_short_stops();
  gauge_boot_under_load();
  gauge_window_limits();
  if (failures != 0) {
    std::printf("%d check(s) failed\n", failures);
    return 1;
  }
  std::printf("all BatteryGauge checks passed\n");
  return 0;
}
