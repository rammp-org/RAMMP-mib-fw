#include "wheel_angle_filter.hpp"

#include <algorithm>
#include <cmath>

namespace mib {

namespace {

/// The pull rate over the error, 1 / s: 1 / time_constant_s within one step, rising
/// smoothly past it.
double pull_gain(double error_rad, const WheelAngleFilter::Config &config) {
  const double steps = std::fabs(error_rad) / config.step_rad;
  double gain = 1.0 / config.time_constant_s;
  if (steps > 1.0) {
    gain *= 1.0 + config.far_gain * (steps - 1.0) * (steps - 1.0) / steps;
  }
  return gain;
}

} // namespace

void WheelAngleFilter::restart(float position_rad, float velocity_radps, uint32_t uptime_ms) {
  started_ = true;
  last_uptime_ms_ = uptime_ms;
  angle_rad_ = position_rad;
  velocity_radps_ = velocity_radps;
}

WheelAngleFilter::Step WheelAngleFilter::update(uint32_t uptime_ms, float position_rad,
                                                float velocity_radps) {
  if (!std::isfinite(position_rad) || !std::isfinite(velocity_radps)) {
    return Step::IGNORED;
  }
  if (!started_) {
    restart(position_rad, velocity_radps, uptime_ms);
    return Step::STARTED;
  }
  // Unsigned difference: uptime_ms wrapping (every 49.7 days) still gives the true
  // interval. Going backwards by more than a gap is a reboot, and the board's angle
  // restarted from zero with it.
  const uint32_t elapsed_ms = uptime_ms - last_uptime_ms_;
  const auto gap_ms = static_cast<uint32_t>(config_.gap_s * 1000.0f);
  if (elapsed_ms > gap_ms) {
    const bool rebooted = uptime_ms < last_uptime_ms_;
    restart(position_rad, velocity_radps, uptime_ms);
    return rebooted ? Step::RESTARTED : Step::GAP;
  }

  const double dt_s = elapsed_ms / 1000.0;
  angle_rad_ += double(velocity_radps) * dt_s;
  const double error_rad = double(position_rad) - angle_rad_;
  if (std::fabs(error_rad) > config_.reset_error_steps * config_.step_rad) {
    restart(position_rad, velocity_radps, uptime_ms);
    return Step::DIVERGED;
  }
  angle_rad_ += error_rad * -std::expm1(-dt_s * pull_gain(error_rad, config_));
  last_uptime_ms_ = uptime_ms;
  velocity_radps_ = velocity_radps;
  return Step::TRACKED;
}

double WheelAngleFilter::angle_at(double since_report_s) const {
  const double ahead_s = std::clamp(since_report_s, 0.0, double(config_.max_extrapolation_s));
  return angle_rad_ + double(velocity_radps_) * ahead_s;
}

double WheelAngleFilter::pull_radps(double error_rad) const {
  return pull_gain(error_rad, config_) * error_rad;
}

} // namespace mib
