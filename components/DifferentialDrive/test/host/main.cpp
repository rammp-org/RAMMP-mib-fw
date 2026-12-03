// Host checks for WheelAngleFilter, the smooth wheel angle behind /base/odom's pose, and the
// DiffDriveOdometry it feeds. They run with the chair's shipped constants from MIBconfig.hpp.
// docs/wheel-odometry/make_figures.py runs the same code in a whole-drive simulation.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <numbers>
#include <random>
#include <vector>

#include "MIBconfig.hpp"
#include "diff_drive_odometry.hpp"
#include "wheel_angle_filter.hpp"

using mib::DiffDriveOdometry;
using mib::WheelAngleFilter;
using Step = WheelAngleFilter::Step;

namespace {

int failures = 0;

#define CHECK(condition)                                                                           \
  do {                                                                                             \
    if (!(condition)) {                                                                            \
      std::printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #condition);                           \
      ++failures;                                                                                  \
    }                                                                                              \
  } while (0)

const WheelAngleFilter::Config kConfig = mib::config::wheel_angle_filter;
const double kStep = kConfig.step_rad;
const double kRadius = mib::config::differential_drive.wheel_diameter_m / 2.0;
constexpr uint32_t kReportMs = 20; // MotorState at 50 Hz
constexpr double kReportS = kReportMs / 1000.0;

/// The hall angle a board reports for a true shaft angle: whole steps.
float hall(double true_rad) { return float(std::floor(true_rad / kStep) * kStep); }

/// The board's hall speed tracking loop (pace-racer-fw hall_drive.hpp): 2 Hz, zeta 0.7, error
/// clamped to 0.5 rad, at 1 kHz on the hall angle. Its speed state is the reported velocity.
struct TrackingLoop {
  double angle = 0, speed = 0;
  void step(double hall_rad, double dt) {
    const double wn = 2 * std::numbers::pi * 2.0;
    const double e = std::clamp(hall_rad - angle, -0.5, 0.5);
    speed += wn * wn * e * dt;
    angle += (speed + 2 * 0.7 * wn * e) * dt;
  }
};

/// One wheel driven through a speed profile, reported at 50 Hz through the tracking loop.
struct Drive {
  struct Sample {
    double true_rad{}, filtered_rad{}, hall_rad{}, velocity{};
    Step step{};
  };
  std::vector<Sample> samples;
};

/// Run a wheel through `speed(t)` (shaft rad/s) for `seconds`, starting at `uptime_ms`.
template <typename Speed> Drive drive(Speed speed, double seconds, uint32_t uptime_ms = 1000) {
  Drive out;
  WheelAngleFilter filter(kConfig);
  TrackingLoop loop;
  double theta = 0;
  constexpr int kSub = 20; // 1 kHz physics per 50 Hz report
  for (int report = 0; report * kReportS <= seconds; report++) {
    for (int i = 0; i < kSub; i++) {
      theta += speed(report * kReportS + i * 0.001) * 0.001;
      loop.step(hall(theta), 0.001);
    }
    const Step step =
        filter.update(uptime_ms + uint32_t(report) * kReportMs, hall(theta), float(loop.speed));
    out.samples.push_back({theta, filter.angle_rad(), hall(theta), loop.speed, step});
  }
  return out;
}

double ramp(double t, double t0, double t1) { return std::clamp((t - t0) / (t1 - t0), 0.0, 1.0); }

void stationary() {
  std::printf("stationary\n");
  // A parked wheel: the hall angle never changes and the speed is +-1e-4 rad/s of noise.
  std::mt19937 rng(1);
  std::uniform_real_distribution<float> noise(-1e-4f, 1e-4f);
  WheelAngleFilter filter(kConfig);
  DiffDriveOdometry odom({.wheel_diameter_m = 0.355f, .wheel_separation_m = 0.6096f});
  const float parked = 12.0f * float(kStep);
  CHECK(filter.update(5000, parked, 0.0f) == Step::STARTED);
  odom.update(filter.angle_rad(), filter.angle_rad());
  double worst = 0;
  for (uint32_t i = 1; i <= 60 * 50; i++) {
    CHECK(filter.update(5000 + i * kReportMs, parked, noise(rng)) == Step::TRACKED);
    worst = std::max(worst, std::fabs(filter.angle_rad() - parked));
    odom.update(filter.angle_rad(), filter.angle_rad());
  }
  std::printf("  60 s parked: angle within %.2e rad, pose x %.2e m\n", worst, odom.pose().x_m);
  CHECK(worst < 1e-3 * kStep);              // the noise moves it by microns
  CHECK(std::fabs(odom.pose().x_m) < 1e-5); // no drift
  CHECK(std::fabs(odom.pose().yaw_rad) < 1e-9);
}

void constant_speed() {
  std::printf("constant speed\n");
  // 0.05 and 0.15 m/s with the true speed reported (a settled tracking loop): the angle
  // moves on every report, and stays within one step of the truth.
  for (double mps : {0.05, 0.15}) {
    const double w = mps / kRadius;
    WheelAngleFilter filter(kConfig);
    double worst = 0, previous = 0;
    bool every_report_moves = true;
    for (uint32_t i = 0; i <= 30 * 50; i++) {
      const double truth = w * i * kReportS + 0.4 * kStep;
      CHECK(filter.update(i * kReportMs, hall(truth), float(w)) ==
            (i == 0 ? Step::STARTED : Step::TRACKED));
      if (i > 0) {
        every_report_moves &= filter.angle_rad() > previous;
        worst = std::max(worst, std::fabs(filter.angle_rad() - truth));
      }
      previous = filter.angle_rad();
    }
    std::printf("  %.2f m/s: worst error %.2f steps\n", mps, worst / kStep);
    CHECK(every_report_moves);
    CHECK(worst <= kStep);
  }
}

void start_stop() {
  std::printf("start and stop with the tracking loop's lagging speed\n");
  // 0 -> 0.15 m/s at 0.3 m/s^2, cruise, stop at 0.6 m/s^2, rest.
  const double cruise = 0.15 / kRadius;
  const auto run =
      drive([&](double t) { return cruise * (ramp(t, 1.0, 1.5) - ramp(t, 6.0, 6.25)); }, 16.0);
  double worst = 0;
  for (const auto &s : run.samples) {
    CHECK(s.step == Step::TRACKED || s.step == Step::STARTED);
    worst = std::max(worst, std::fabs(s.filtered_rad - s.true_rad));
  }
  const auto &last = run.samples.back();
  std::printf("  worst error %.2f steps; at rest 9.75 s after the stop, %.3f steps from the hall "
              "angle\n",
              worst / kStep, std::fabs(last.filtered_rad - last.hall_rad) / kStep);
  CHECK(worst < 2 * kStep);
  CHECK(std::fabs(last.filtered_rad - last.hall_rad) < 0.01 * kStep); // settles on the hall angle
}

void reversal() {
  std::printf("reversal\n");
  // +0.05 m/s, straight through zero to -0.05 m/s at 0.3 m/s^2, and back to rest.
  const double w = 0.05 / kRadius;
  const auto run = drive(
      [&](double t) {
        return w * (ramp(t, 0.5, 0.67) - 2 * ramp(t, 5.0, 5.33) + ramp(t, 10, 10.17));
      },
      16.0);
  double worst = 0;
  for (const auto &s : run.samples) {
    CHECK(s.step == Step::TRACKED || s.step == Step::STARTED);
    worst = std::max(worst, std::fabs(s.filtered_rad - s.true_rad));
  }
  std::printf("  worst error %.2f steps\n", worst / kStep);
  CHECK(worst < 1.5 * kStep);
}

void resets() {
  std::printf("resets\n");
  WheelAngleFilter filter(kConfig);
  CHECK(!filter.started());
  CHECK(filter.update(100000, 50.0f, 1.0f) == Step::STARTED);
  CHECK(filter.angle_rad() == 50.0f);
  CHECK(filter.update(100020, 50.0f, 1.0f) == Step::TRACKED);
  CHECK(filter.angle_rad() > 50.0);

  // A board reboot: uptime and the angle restart from zero.
  CHECK(filter.update(3000, 0.1f, 0.0f) == Step::RESTARTED);
  CHECK(filter.angle_rad() == 0.1f);

  // Reports more than gap_s apart: the hall angle is taken as is.
  const auto gap_ms = uint32_t(kConfig.gap_s * 1000);
  CHECK(filter.update(3000 + gap_ms, 0.2f, 0.0f) == Step::TRACKED); // exactly gap_s: tracked
  CHECK(filter.update(3000 + 2 * gap_ms + 1, 0.3f, 0.0f) == Step::GAP);
  CHECK(filter.angle_rad() == 0.3f);

  // An error past reset_error_steps.
  const auto far = float(0.3 + (kConfig.reset_error_steps + 1) * kStep);
  CHECK(filter.update(3000 + 2 * gap_ms + 21, far, 0.0f) == Step::DIVERGED);
  CHECK(filter.angle_rad() == far);
  // Just inside it is tracked, and pulled hard.
  const double before = filter.angle_rad();
  const auto near = float(before + (kConfig.reset_error_steps - 1) * kStep);
  CHECK(filter.update(3000 + 2 * gap_ms + 41, near, 0.0f) == Step::TRACKED);
  CHECK(filter.angle_rad() > before && filter.angle_rad() < near);

  // Non-finite reports are dropped.
  const double kept = filter.angle_rad();
  CHECK(filter.update(3000 + 2 * gap_ms + 61, NAN, 0.0f) == Step::IGNORED);
  CHECK(filter.update(3000 + 2 * gap_ms + 61, 1.0f, INFINITY) == Step::IGNORED);
  CHECK(filter.angle_rad() == kept);

  filter.reset();
  CHECK(!filter.started());
  CHECK(filter.update(10, 2.0f, 0.0f) == Step::STARTED);
}

void uptime_wrap() {
  std::printf("uptime_ms wrap\n");
  // uptime_ms wraps every 49.7 days. Across the wrap the interval is still 20 ms: tracked,
  // not a reboot.
  WheelAngleFilter filter(kConfig);
  const uint32_t before = UINT32_MAX - 9; // 10 ms before the wrap
  CHECK(filter.update(before, 0.0f, 1.0f) == Step::STARTED);
  CHECK(filter.update(before + kReportMs, 0.0f, 1.0f) == Step::TRACKED); // wraps to 10
  // Advanced 20 ms at 1 rad/s, then pulled back slightly toward the hall angle.
  CHECK(filter.angle_rad() > 0.019 && filter.angle_rad() < 0.02);
}

void extrapolation() {
  std::printf("angle_at\n");
  WheelAngleFilter filter(kConfig);
  filter.update(0, 1.0f, 2.0f);
  CHECK(filter.angle_at(0.0) == 1.0);
  CHECK(std::fabs(filter.angle_at(0.01) - 1.02) < 1e-9);
  CHECK(filter.angle_at(-1.0) == 1.0); // a report newer than the stamp: no rewind
  // A wheel that has gone quiet stops advancing.
  CHECK(std::fabs(filter.angle_at(10.0) - (1.0 + 2.0 * kConfig.max_extrapolation_s)) < 1e-6);
}

void continuity() {
  std::printf("continuity\n");
  // The pull and its slope are continuous, in particular at one step where the far term
  // starts. Its slope there is 1 / time_constant_s from both sides.
  WheelAngleFilter filter(kConfig);
  const double h = 1e-6 * kStep;
  for (double sign : {1.0, -1.0}) {
    const double at = sign * kStep;
    const double below = (filter.pull_radps(at) - filter.pull_radps(at - sign * h)) / (sign * h);
    const double above = (filter.pull_radps(at + sign * h) - filter.pull_radps(at)) / (sign * h);
    CHECK(std::fabs(below - 1.0 / kConfig.time_constant_s) < 1e-3);
    CHECK(std::fabs(above - 1.0 / kConfig.time_constant_s) < 1e-3);
  }
  double max_step = 0;
  for (double e = -10 * kStep; e < 10 * kStep; e += 1e-3 * kStep) {
    max_step =
        std::max(max_step, std::fabs(filter.pull_radps(e + 1e-3 * kStep) - filter.pull_radps(e)));
    CHECK(filter.pull_radps(e) * e >= 0); // always toward the hall
    CHECK(std::fabs(filter.pull_radps(-e) + filter.pull_radps(e)) < 1e-12); // symmetric
  }
  CHECK(max_step < 0.01); // no jump anywhere in +-10 steps

  // In motion, the filtered angle's rate is the reported speed plus the pull. Each new hall
  // step moves the pull by about step / time_constant_s; the raw angle's rate jumps by a
  // whole step per report.
  const double w = 0.05 / kRadius;
  const auto run =
      drive([&](double t) { return w * (ramp(t, 0.5, 0.67) - ramp(t, 8.0, 8.08)); }, 12.0);
  double max_pull_jump = 0, max_raw_jump = 0, previous_pull = 0, previous_raw = 0;
  for (size_t i = 1; i < run.samples.size(); i++) {
    const auto &a = run.samples[i - 1], &b = run.samples[i];
    const double pull = (b.filtered_rad - a.filtered_rad) / kReportS - b.velocity;
    const double raw = (b.hall_rad - a.hall_rad) / kReportS;
    if (i > 1) {
      max_pull_jump = std::max(max_pull_jump, std::fabs(pull - previous_pull));
      max_raw_jump = std::max(max_raw_jump, std::fabs(raw - previous_raw));
    }
    previous_pull = pull;
    previous_raw = raw;
  }
  std::printf("  rate change per report: pull %.4f rad/s, raw hall angle %.3f rad/s\n",
              max_pull_jump, max_raw_jump);
  CHECK(max_pull_jump < 2 * kStep / kConfig.time_constant_s);
  CHECK(max_raw_jump > 0.9 * kStep / kReportS);
}

void odometry_precision() {
  std::printf("odometry precision far from boot\n");
  // 10,000 rad is ~1.8 km of travel. A float angle there resolves 1 mrad; the double path keeps
  // a 0.1 mrad step.
  DiffDriveOdometry odom({.wheel_diameter_m = 0.355f, .wheel_separation_m = 0.6096f});
  odom.update(10000.0, 10000.0);
  for (int i = 1; i <= 100; i++) {
    odom.update(10000.0 + i * 1e-4, 10000.0 + i * 1e-4);
  }
  const double expected = 100 * 1e-4 * 0.1775;
  CHECK(std::fabs(odom.pose().x_m - expected) < 1e-9);
}

} // namespace

int main() {
  std::printf("chair: step %.4f rad, time constant %.2f s, far gain %.1f, gap %.2f s, reset %.0f "
              "steps\n",
              kStep, kConfig.time_constant_s, kConfig.far_gain, kConfig.gap_s,
              kConfig.reset_error_steps);
  stationary();
  constant_speed();
  start_stop();
  reversal();
  resets();
  uptime_wrap();
  extrapolation();
  continuity();
  odometry_precision();
  if (failures != 0) {
    std::printf("%d check(s) failed\n", failures);
    return 1;
  }
  std::printf("all DifferentialDrive checks passed\n");
  return 0;
}
