// Wheel odometry simulation: the firmware's raw hall-angle odometry against the
// WheelAngleFilter one, both running the firmware's own C++ (DiffDriveOdometry,
// WheelAngleFilter and the MIBconfig constants).
//
// Each wheel's true shaft angle follows a body velocity profile with the drive profile's
// acceleration limits. The board's side is modelled on the PACE RACER hall drive
// (hall_drive.hpp): the reported position is the hall step count, with edges up to 8% of a
// step off even spacing, and the reported velocity is its tracking loop's speed state
// (2 Hz, zeta 0.7, error clamped to 0.5 rad), run at 1 kHz on the quantized angle. Boards
// report at 50 Hz on their own clock with 0.5-3 ms of network delay; the odometry task
// runs at 19.5 Hz, as measured on the chair.
//
// Usage: odom_sim <walk|high> <per-tick csv> <per-report csv|-> [time_constant_s far_gain]
// Build and analysis: ../make_figures.py.

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <numbers>
#include <random>
#include <string>
#include <vector>

#include "MIBconfig.hpp"
#include "diff_drive_odometry.hpp"
#include "wheel_angle_filter.hpp"

#ifdef SIM_ESPP_KALMAN
#include "kalman_filter.hpp"
#endif

namespace {

constexpr double kPhysicsDt = 0.001;     // s
constexpr double kReportPeriod = 0.020;  // s, MotorState at 50 Hz
constexpr double kTickPeriod = 1 / 19.5; // s, /base/odom as measured on the chair
constexpr double kPllHz = 2.0;           // hub20 kHallPllHz
constexpr double kPllClamp = 0.5;        // rad, hall_drive.hpp

const auto &kDrive = mib::config::differential_drive;
const double kRadius = kDrive.wheel_diameter_m / 2.0;
const double kTrack = kDrive.wheel_separation_m;
const double kStep = 2 * std::numbers::pi / kDrive.hall_steps_per_rev;

struct Segment {
  double start_s, v_mps, w_radps;
};

struct Profile {
  std::vector<Segment> segments;
  double end_s{};
  double accel{}, decel{}, alpha{}, alpha_stop{}; // m/s^2 and rad/s^2
};

// NORMAL driving limits; the reversal goes straight through zero.
Profile walk_profile() {
  return {{{0, 0, 0},
           {1, 0.05, 0},
           {9, 0.15, 0},
           {15, 0, 0},
           {17, 0, 0.12},
           {25, 0, 0},
           {27, -0.05, 0},
           {31, 0.05, 0},
           {35, 0, 0}},
          38,
          0.3,
          0.6,
          1.0,
          1.5};
}

// HIGH profile: 2 m/s^2 to 1 m/s and back, then a 3.14 rad/s spin at 4 rad/s^2.
Profile high_profile() {
  return {{{0, 0, 0}, {0.5, 1.0, 0}, {3.5, 0, 0}, {5, 0, 3.14}, {7, 0, 0}}, 9, 2.0, 2.0, 4.0, 4.0};
}

double approach(double value, double target, double rate, double dt) {
  return value + std::clamp(target - value, -rate * dt, rate * dt);
}

struct Board {
  double theta = 0;      // true shaft angle
  double hall_phase = 0; // where the first hall boundary sits, as a fraction of a step
  double pll_theta = 0, pll_w = 0;
  uint32_t uptime0_ms = 0; // board uptime at sim t = 0
  double report_phase_s = 0;

  // Hall edges are not evenly spaced: each of the six per electrical turn sits a few
  // percent of a step off its ideal place (sensor placement), as on a real motor.
  static constexpr double kEdgeOffset[6] = {0.06, -0.04, 0.08, -0.07, 0.02, -0.05};
  static double edge(long n) { return double(n) + kEdgeOffset[((n % 6) + 6) % 6]; }
  float position() const {
    const double x = theta / kStep + hall_phase;
    auto n = long(std::floor(x));
    if (x < edge(n)) {
      n--;
    } else if (x >= edge(n + 1)) {
      n++;
    }
    return float(double(n) * kStep);
  }
  void step_pll(double dt) {
    const double wn = 2 * std::numbers::pi * kPllHz;
    const double e = std::clamp(double(position()) - pll_theta, -kPllClamp, kPllClamp);
    pll_w += wn * wn * e * dt;
    pll_theta += (pll_w + 2 * 0.7 * wn * e) * dt;
  }
};

struct Report {
  double sent_s, received_s;
  uint32_t uptime_ms;
  float position, velocity;
  double true_rad;
};

struct Pose {
  double x, y, yaw;
};

} // namespace

int main(int argc, char **argv) {
  if (argc < 4) {
    std::fprintf(stderr, "usage: %s <walk|high> <tick csv> <report csv|-> [tau far_gain]\n",
                 argv[0]);
    return 2;
  }
  const std::string scenario = argv[1];
  const Profile profile = scenario == "high" ? high_profile() : walk_profile();
  auto filter_config = mib::config::wheel_angle_filter;
  if (argc >= 6) {
    filter_config.time_constant_s = std::strtof(argv[4], nullptr);
    filter_config.far_gain = std::strtof(argv[5], nullptr);
  }
  const mib::DiffDriveOdometry::Config odom_config{
      .wheel_diameter_m = kDrive.wheel_diameter_m,
      .wheel_separation_m = kDrive.wheel_separation_m,
      .invert_left = kDrive.invert_left,
      .invert_right = kDrive.invert_right,
  };
  const double sign[2] = {kDrive.invert_left ? -1.0 : 1.0, kDrive.invert_right ? -1.0 : 1.0};

  std::mt19937 rng(7);
  std::uniform_real_distribution<double> latency(0.0005, 0.003);
  Board boards[2];
  boards[0] = {.hall_phase = 0.3, .uptime0_ms = 123456, .report_phase_s = 0.003};
  boards[1] = {.hall_phase = 0.7, .uptime0_ms = 98765, .report_phase_s = 0.011};

  // Truth at 1 kHz, through the same kinematics.
  mib::DiffDriveOdometry truth_odom(odom_config);
  truth_odom.update(0.0, 0.0);
  std::vector<Pose> truth;
  std::vector<double> truth_v, truth_w;
  std::vector<Report> reports[2];
  double v = 0, w = 0;
  size_t segment = 0;
  const auto steps = size_t(profile.end_s / kPhysicsDt);
  double next_report[2] = {boards[0].report_phase_s, boards[1].report_phase_s};
  for (size_t i = 0; i <= steps; i++) {
    const double t = i * kPhysicsDt;
    while (segment + 1 < profile.segments.size() && t >= profile.segments[segment + 1].start_s) {
      segment++;
    }
    const auto &target = profile.segments[segment];
    const bool slowing_v = std::fabs(target.v_mps) < std::fabs(v);
    const bool slowing_w = std::fabs(target.w_radps) < std::fabs(w);
    v = approach(v, target.v_mps, slowing_v ? profile.decel : profile.accel, kPhysicsDt);
    w = approach(w, target.w_radps, slowing_w ? profile.alpha_stop : profile.alpha, kPhysicsDt);
    const double wheel_mps[2] = {v - w * kTrack / 2, v + w * kTrack / 2};
    for (int k = 0; k < 2; k++) {
      boards[k].theta += sign[k] * wheel_mps[k] / kRadius * kPhysicsDt;
      boards[k].step_pll(kPhysicsDt);
      if (t >= next_report[k]) {
        reports[k].push_back({t, t + latency(rng),
                              boards[k].uptime0_ms + uint32_t(std::lround(t * 1000)),
                              boards[k].position(), float(boards[k].pll_w), boards[k].theta});
        next_report[k] += kReportPeriod;
      }
    }
    truth_odom.update(boards[0].theta, boards[1].theta);
    const auto &p = truth_odom.pose();
    truth.push_back({p.x_m, p.y_m, p.yaw_rad});
    truth_v.push_back(v);
    truth_w.push_back(w);
  }
  auto truth_at = [&](double t) {
    return std::min(size_t(std::max(0.0, std::round(t / kPhysicsDt))), truth.size() - 1);
  };

  // Per-report: each wheel's filter runs on every report, as handle_motor_state does.
  mib::WheelAngleFilter filters[2] = {mib::WheelAngleFilter(filter_config),
                                      mib::WheelAngleFilter(filter_config)};
#ifdef SIM_ESPP_KALMAN
  // espp's KalmanFilter<1>, tuned so its steady-state gain per 50 Hz report gives the
  // same time constant: K = dt / tau, Q = K^2 R / (1 - K).
  espp::KalmanFilter<1> kalman[2];
  const float gain = float(kReportPeriod / filter_config.time_constant_s);
  for (auto &k : kalman) {
    k.set_measurement_noise(1.0f);
    k.set_process_noise(gain * gain / (1.0f - gain));
  }
#endif
  struct Latest {
    bool seen = false;
    Report report{};
    uint32_t last_uptime = 0;
    double fused = 0, kalman = 0;
  } latest[2];

  FILE *report_csv = std::strcmp(argv[3], "-") ? std::fopen(argv[3], "w") : nullptr;
  if (report_csv) {
    std::fprintf(report_csv, "wheel,received_s,true_rad,hall_rad,velocity_radps,fused_rad,"
                             "kalman_rad,true_radps\n");
  }
  size_t next[2] = {0, 0};
  auto deliver_until = [&](double t) {
    for (int k = 0; k < 2; k++) {
      while (next[k] < reports[k].size() && reports[k][next[k]].received_s <= t) {
        const Report &r = reports[k][next[k]++];
        filters[k].update(r.uptime_ms, r.position, r.velocity);
#ifdef SIM_ESPP_KALMAN
        const float dt = latest[k].seen ? (r.uptime_ms - latest[k].last_uptime) / 1000.0f : 0.0f;
        kalman[k].predict({r.velocity}, dt);
        kalman[k].update({r.position});
        latest[k].kalman = kalman[k].get_state()[0];
#endif
        latest[k].seen = true;
        latest[k].report = r;
        latest[k].last_uptime = r.uptime_ms;
        latest[k].fused = filters[k].angle_rad();
        if (report_csv) {
          const size_t ti = truth_at(r.sent_s);
          const double true_radps =
              sign[k] * (truth_v[ti] + (k ? 1 : -1) * truth_w[ti] * kTrack / 2) / kRadius;
          std::fprintf(report_csv, "%d,%.4f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f\n", k, r.received_s,
                       r.true_rad, r.position, r.velocity, latest[k].fused, latest[k].kalman,
                       true_radps);
        }
      }
    }
  };

  // Per-tick: the odometry task. Every estimate is written with the truth at its stamp.
  mib::DiffDriveOdometry raw(odom_config), fused(odom_config), kalman_odom(odom_config);
  FILE *tick_csv = std::fopen(argv[2], "w");
  if (!tick_csv) {
    std::perror(argv[2]);
    return 1;
  }
  std::fprintf(tick_csv, "raw_stamp_s,fused_stamp_s,raw_x,raw_y,raw_yaw,fused_x,fused_y,fused_yaw,"
                         "kalman_x,kalman_y,kalman_yaw,twist_v,twist_w,truth_raw_x,truth_raw_y,"
                         "truth_raw_yaw,truth_raw_v,truth_raw_w,truth_x,truth_y,truth_yaw,"
                         "truth_v,truth_w\n");
  size_t seen_count[2] = {0, 0};
  for (double t = 0.007; t < profile.end_s; t += kTickPeriod) {
    deliver_until(t);
    // Publish only once both wheels have reported, and only on a new report, as
    // publish_odometry() does.
    const bool updated = next[0] != seen_count[0] || next[1] != seen_count[1];
    seen_count[0] = next[0];
    seen_count[1] = next[1];
    if (!latest[0].seen || !latest[1].seen || !updated) {
      continue;
    }
    // Raw: the firmware before this change, stamped at publish time.
    raw.update(latest[0].report.position, latest[1].report.position);
    // Fused: both wheels brought to the newer report's receive time, stamped there.
    const double stamp = std::max(latest[0].report.received_s, latest[1].report.received_s);
    const double behind[2] = {stamp - latest[0].report.received_s,
                              stamp - latest[1].report.received_s};
    fused.update(filters[0].angle_at(behind[0]), filters[1].angle_at(behind[1]));
    // espp's filter, given the same stamp and the same catch-up.
    kalman_odom.update(latest[0].kalman + latest[0].report.velocity * behind[0],
                       latest[1].kalman + latest[1].report.velocity * behind[1]);
    const auto twist = raw.velocity(latest[0].report.velocity, latest[1].report.velocity);

    const auto &r = raw.pose(), &f = fused.pose(), &k = kalman_odom.pose();
    const size_t ti_raw = truth_at(t), ti = truth_at(stamp);
    std::fprintf(tick_csv,
                 "%.4f,%.4f,%.7f,%.7f,%.7f,%.7f,%.7f,%.7f,%.7f,%.7f,%.7f,%.6f,%.6f,"
                 "%.7f,%.7f,%.7f,%.6f,%.6f,%.7f,%.7f,%.7f,%.6f,%.6f\n",
                 t, stamp, r.x_m, r.y_m, r.yaw_rad, f.x_m, f.y_m, f.yaw_rad, k.x_m, k.y_m,
                 k.yaw_rad, twist.linear_mps, twist.angular_radps, truth[ti_raw].x, truth[ti_raw].y,
                 truth[ti_raw].yaw, truth_v[ti_raw], truth_w[ti_raw], truth[ti].x, truth[ti].y,
                 truth[ti].yaw, truth_v[ti], truth_w[ti]);
  }
  std::fclose(tick_csv);
  if (report_csv) {
    std::fclose(report_csv);
  }
  return 0;
}
