#pragma once

#include <cstdint>

namespace mib {

/// @brief Smooth shaft angle of one drive wheel, for the odometry pose.
///
/// A drive board reports its shaft angle in whole hall steps and its speed from a
/// tracking loop. Integrated directly, the steps make the pose a staircase. This
/// filter advances the angle by the reported speed between reports and pulls it
/// toward the hall angle:
///
///   predict:  a += velocity * dt                (dt from the board's uptime_ms)
///   correct:  e  = hall - a
///             a += e * (1 - exp(-dt * gain(e)))
///
/// gain(e) is 1 / time_constant_s within one step, so quantization and speed noise
/// are smoothed over seconds. Past one step the pull rate grows smoothly:
///
///   pull(e) = gain(e) * e = (step / time_constant_s) * (u + far_gain * (u - 1)^2),
///   u = |e| / step > 1,
///
/// which keeps the error bounded when the reported speed lags an acceleration. The
/// pull and its slope are continuous at one step, so the angle and its rate never
/// jump. The exponential step never overshoots the hall angle, for any dt.
///
/// The angle jumps to the hall angle only on a reset: the first report, a board
/// restart (uptime going backwards), a gap between reports, or an error past
/// reset_error_steps.
///
/// \note Plain math with no hardware or logging dependency, so it can be
///       exercised off-target.
class WheelAngleFilter {
public:
  /// @brief Filter tuning.
  struct Config {
    float step_rad{0.0f};            ///< One hall step of the shaft, in radians.
    float time_constant_s{1.5f};     ///< Pull time constant within one step, in seconds.
    float far_gain{4.0f};            ///< Extra pull past one step; see the class notes.
    float gap_s{0.5f};               ///< Reports further apart than this reset the angle.
    float reset_error_steps{20.0f};  ///< An error past this many steps resets the angle.
    float max_extrapolation_s{0.1f}; ///< angle_at() advances at most this far past a report.
  };

  /// @brief What one report did to the angle.
  enum class Step : uint8_t {
    TRACKED,   ///< Predicted and corrected: the angle moved smoothly.
    STARTED,   ///< First report: the angle was set to the hall angle.
    RESTARTED, ///< The board restarted (uptime went backwards): set to the hall angle.
    GAP,       ///< The reports were more than gap_s apart: set to the hall angle.
    DIVERGED,  ///< The error passed reset_error_steps: set to the hall angle.
    IGNORED,   ///< A non-finite position or velocity: the report was dropped.
  };

  /// @brief Construct a filter that has not seen a report.
  /// @param config Filter tuning.
  explicit WheelAngleFilter(const Config &config)
      : config_(config) {}

  /// @brief Take one report from the wheel's board.
  /// @param uptime_ms The board's uptime when it sampled the wheel (MotorState::uptime_ms).
  /// @param position_rad Reported shaft angle, multiturn, in whole hall steps.
  /// @param velocity_radps Reported shaft speed.
  /// @return What the report did to the angle.
  /// @note Only RESTARTED and STARTED move the board's angle origin. A GAP or a
  ///       DIVERGED reset moves the angle to where the hall count says it is, so
  ///       odometry should integrate that jump as motion, as it would a raw angle.
  Step update(uint32_t uptime_ms, float position_rad, float velocity_radps);

  /// @brief Forget the wheel, so its next report starts the filter again.
  void reset() { started_ = false; }

  /// @brief Get whether the filter has an angle.
  /// @return True once a report has been taken.
  bool started() const { return started_; }

  /// @brief Get the filtered angle at the last report.
  /// @return The shaft angle, in radians, in the board's frame.
  double angle_rad() const { return angle_rad_; }

  /// @brief Get the filtered angle some time after the last report.
  /// @param since_report_s Time since the last report; clamped to [0, max_extrapolation_s].
  /// @return The last angle advanced at the last reported speed.
  double angle_at(double since_report_s) const;

  /// @brief Get the pull toward the hall angle for a given error.
  /// @param error_rad Hall angle minus filtered angle.
  /// @return The pull rate, in radians per second, with the sign of the error.
  double pull_radps(double error_rad) const;

private:
  void restart(float position_rad, float velocity_radps, uint32_t uptime_ms);

  Config config_;
  bool started_{false};
  uint32_t last_uptime_ms_{0};
  double angle_rad_{0.0};
  float velocity_radps_{0.0f};
};

} // namespace mib
