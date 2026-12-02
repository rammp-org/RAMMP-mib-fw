#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "MIBconfig.hpp"
#include "arbiter.hpp"
#include "arbitration_server.hpp"
#include "base_component.hpp"
#include "battery_gauge.hpp"
#include "bsp.hpp"
#include "diff_drive_odometry.hpp"
#include "drive_controller.hpp"
#include "estop/estop.hpp"
#include "messages.hpp"
#include "rtps_pubsub.hpp"
#include "seat_leg_map.hpp"
#include "service_link.hpp"
#include "task.hpp"

/// @brief Top-level MIB application: owns the system state machine and RTPS endpoints.
///
/// Brings the board up through mib::bsp::MIB, then runs three periodic tasks: a
/// fast state task that advances the system state machine, a slower
/// publication task that reports system / seat state to the rest of the robot,
/// and the motor command task that commands every rammp::kAxes board and
/// reports them to the joystick as rammp::Motors.
///
/// Which external controller may drive is the mib::Arbiter's call (docs/arbitration.md);
/// what an admitted command means is the state machine's. The Jetson acquires through the
/// mib::ArbitrationServer's services and stamps its token on every rammp::TwistSetpoint,
/// the only tokened input; ending autonomy (a stick touch, a DISABLE) revokes it, and the
/// e-stop latch latches the Arbiter. The joystick's and push-assist board's messages
/// carry no token and are not arbitrated: their states are the state machine's alone.
/// Every change of owner halts the drive through on_arbiter_halt(), which also drops an
/// autonomy state to IDLE when nobody holds the base any more.
///
/// \note Construction does no hardware work; call start() to bring the system up.
class MibSystem : public espp::BaseComponent {
public:
  /// Construct the MIB system. Binds to the MIB board singleton.
  MibSystem();

  /// Bring the system up and run it.
  /// Starts the state task, waits for initialization to finish, then starts the
  /// publication, motor command, and odometry tasks.
  /// \note Blocks the calling thread for the lifetime of the application, and
  ///       returns early if initialization fails (state becomes ERROR).
  void start();

private:
  /// High-level operating state of the MIB.
  enum class SystemState {
    INIT,          ///< Bringing up the board, Ethernet, RTPS, and pub/sub.
    IDLE,          ///< Initialized and waiting; drive is disabled.
    CALIBRATE,     ///< Running a calibration routine.
    DRIVE_ENABLED, ///< Drive commands are accepted and acted on.
    AUTONOMOUS,    ///< The Jetson drives the base; any joystick input ends it (back to IDLE).
    SHARED,        ///< Shared control; the joystick commands nothing, even when touched.
    PUSH_ASSIST,   ///< Push-assist control; the handle force is applied to the drive.
    ESTOP, ///< Emergency stop: the e-stop latch is active, drive stopped; IDLE once it clears.
    ERROR, ///< Initialization or runtime failure; not operational.
  };

  /// Guards shared with the state-machine model (tools/hfsm/mib_system.json).
  /// \return True if the command asks to enable driving.
  static bool drive_enable_requested(const rammp::DriveCommand &command) {
    return command.request == rammp::DriveRequest::ENABLE;
  }
  /// \return True if the command asks to disable driving.
  static bool drive_disable_requested(const rammp::DriveCommand &command) {
    return command.request == rammp::DriveRequest::DISABLE;
  }
  /// \return True if the command changes the profile while already driving (an ENABLE
  ///         received in DRIVE_ENABLED).
  static bool profile_change_requested(const rammp::DriveCommand &command) {
    return command.request == rammp::DriveRequest::ENABLE;
  }
  /// \return True if the command asks for AUTONOMOUS or SHARED (the Jetson's requests).
  static bool autonomy_requested(const rammp::DriveCommand &command) {
    return command.request == rammp::DriveRequest::AUTONOMOUS ||
           command.request == rammp::DriveRequest::SHARED;
  }
  /// \return True if the stick is off centre or any button is pressed.
  static bool joystick_touched(const rammp::XYTwist &sample) {
    return sample.x != 0.0f || sample.y != 0.0f || sample.twist != 0.0f ||
           sample.buttons != rammp::Buttons::NONE;
  }

  /// Create the RTPS publishers and subscribers.
  /// \note The RTPS participant must already be started.
  /// \return True if every endpoint was registered successfully.
  bool initialize_pubsub();

  /// Run one iteration of the state machine, acting on the current state.
  /// \note Runs on the state task.
  void run_state_step();

  /// The control panel's side of one axis-table board: its tuning writer, and any panel
  /// override, pending tuning or clear-fault. The board's command writer and last
  /// MotorState are motor_publishers_ and motor_states_.
  struct AxisLink {
    std::unique_ptr<espp::Publisher<rammp::MotorTuning>> tuning_publisher;
    rammp::MotorCommand override_command{};                 ///< The panel's command.
    std::chrono::steady_clock::time_point override_until{}; ///< Override lapses here.
    rammp::MotorTuning tuning{};                            ///< Last tuning requested.
    std::chrono::steady_clock::time_point tuning_until{};   ///< Resend it until here.
    uint8_t clear_fault_req{0};                             ///< Carried in every command.
    rammp::MotorCommand last_command{};                     ///< What the MIB last sent.
  };

  /// Bring up the service link (WebUSB + UART) the control panel talks to.
  /// \note Runs before INIT, so the panel can connect without an Ethernet link.
  void start_service_link();

  /// Handle one frame of the control module (see mib_panel_protocol.hpp).
  /// \note Runs on a service-link worker task.
  void handle_panel_frame(const espp::stream_frame::Frame &frame,
                          const mib::ServiceLink::reply_fn &reply);

  /// The MIB's state for the panel's status view, as a JSON object.
  std::string status_json();

  /// Emit one telemetry sample on the service link.
  /// \note Runs on the telemetry task.
  void emit_telemetry();

  /// Apply a stick sample (the HMI joystick's or the control panel's) to the state: it drives
  /// in DRIVE_ENABLED, and a touch ends AUTONOMOUS.
  void apply_stick(const rammp::XYTwist &sample);

  /// The Arbiter's halt: stop the drive, and go to IDLE from AUTONOMOUS or SHARED when nobody
  /// holds the base any more (OWNERSHIP_REVOKED). Idempotent and never calls arbiter_.
  /// \note Runs on the task that changed ownership (an RTPS thread, or the state task for
  ///       the e-stop), sometimes under the Arbiter's mutex. Takes twist_mutex_.
  void on_arbiter_halt(mib::HaltReason reason);

  /// Publish /base/control_status now if it changed, after acting on arbiter_ locally.
  /// \note Never from on_arbiter_halt(): it reads the Arbiter's status under its mutex.
  void publish_control_status();

  /// Disable drive and drop every override before a firmware update starts.
  /// \note Runs on a service-link worker task.
  void make_safe_for_ota();

  /// True while the panel overrides at least one axis.
  bool any_override_active() const;

  /// Enter ESTOP from the current state and stop the drive. ESTOP holds for
  /// mib::config::estop_hold_duration, then asks the e-stop latch to clear (repeated every
  /// mib::config::estop_clear_retry while the latch refuses), and returns to IDLE once the
  /// latch has cleared. Called by run_state_step() while latch_.is_active().
  /// \note Ignored in INIT (the blocking INIT step would overwrite the state; INIT enters
  ///       ESTOP itself for the boot latch, without the hold) and in ERROR (bring-up
  ///       failed; not operational).
  void enter_estop();

  /// Jetson control requests. The Jetson asks with a rammp::DriveCommand whose request is
  /// AUTONOMOUS or SHARED (handle_drive_command(), which calls enter_autonomy() directly)
  /// and ends it with DISABLE, so these stop-and-start helpers have no caller of their own
  /// yet. They run on an RTPS receive thread. Autonomy starts from IDLE or DRIVE_ENABLED
  /// and always ends in IDLE, so driving has to be re-enabled from the joystick afterwards.
  /// IDLE or DRIVE_ENABLED -> AUTONOMOUS. Ignored elsewhere.
  void handle_autonomous_request();
  /// AUTONOMOUS -> IDLE. Ignored elsewhere.
  void handle_autonomous_stop();
  /// IDLE or DRIVE_ENABLED -> SHARED. Ignored elsewhere.
  void handle_shared_request();
  /// SHARED -> IDLE. Ignored elsewhere.
  void handle_shared_stop();

  /// Enter AUTONOMOUS or SHARED from a manual state.
  /// \return False (and logs) if the current state is not IDLE or DRIVE_ENABLED.
  bool enter_autonomy(SystemState autonomy_state, const char *name);

  /// Leave autonomy: stop the drive and go to IDLE.
  void leave_autonomy(const char *reason);

  /// Handle one drive setpoint from the Jetson (autonomy).
  /// \param linear_mps Forward velocity in metres per second.
  /// \param angular_radps Angular velocity in radians per second, positive counter-clockwise.
  /// \note Acted on in AUTONOMOUS and SHARED only. Runs on an RTPS receive thread.
  void handle_autonomy_setpoint(float linear_mps, float angular_radps);

  /// Stop the drive once external controller setpoints go quiet. State task only.
  void stop_if_twist_lapsed();

  /**
   * @brief Leave PUSH_ASSIST for IDLE if no HandleForce arrived within twist_setpoint_timeout.
   *
   * Runs on the state task. Any sample counts, flagged or not, so this means the board has
   * gone (cable, power, reboot). Returning to PUSH_ASSIST takes a new request.
   */
  void leave_push_assist_if_lapsed();

  /// Enter CALIBRATE from IDLE.
  /// \note The trigger (a joystick command or another source) is not finalized; nothing
  ///       calls this yet. Only valid from IDLE.
  void enter_calibrate();

  /// Leave ESTOP for IDLE once the e-stop latch has cleared. Until then, after the hold,
  /// ask the latch to clear every mib::config::estop_clear_retry. Nothing is resumed:
  /// driving must be re-enabled and the Jetson must request control again.
  /// \note Runs on the state task.
  void run_estop_step();

  /// Handle one joystick sample from the HMI.
  /// \param sample The received normalized stick position, buttons, and drive mode.
  /// \note Runs on an RTPS receive thread - return quickly, do not block.
  void handle_joystick_message(const rammp::XYTwist &sample);

  /// Handle a seat control command. ELEVATION is solved for a level seat into leg counts and
  /// queued for the seat task; the other axes are not driven yet and are refused.
  /// \param command The requested seat axis and target position.
  /// \param allow_tilt_back Testing only (the control panel): an elevation a level seat cannot
  ///        reach is solved with the smallest tilt back that reaches it, up to
  ///        mib::config::seat_test_max_tilt_back_deg.
  /// \note Runs on an RTPS receive thread - return quickly, do not block.
  /// \return False if the command was refused: not IDLE, a seat leg not ready, or an
  ///         elevation the legs cannot reach.
  bool handle_seat_control_command(const rammp::SeatCommand &command,
                                   bool allow_tilt_back = false);

  /// @name Seat (the main left, main right and rear caster legs; SeatControl)
  /// @{

  /// The bus is up, the e-stop is clear, and the three seat legs are commissioned and ready.
  /// \return False with the reason in `why`.
  bool seat_legs_ready(std::string &why);

  /// The seat legs' map, from MIBconfig.hpp's geometry and calibration and each leg's
  /// calibrated range. Empty if the legs are not up or the calibration is invalid, logged
  /// unless `log_failure` is false. No CAN traffic: safe on any task.
  std::optional<mib::SeatLegMap> seat_leg_map(bool log_failure = true);

  /// The three seat legs' latest counts (Actuator::current_position()), without a bus read.
  /// Empty if one is not known or is stale.
  std::optional<mib::SeatLegCounts> seat_leg_counts();

  /// Start the seat task once the leg actuators are up.
  /// \note Runs on the state task during INIT.
  void start_seat_task();

  /// One seat-task step, every mib::config::seat_task_interval: start a queued seat move,
  /// put the measured seat pose in seat_state_, publish /base/joint_states, and follow a
  /// move until the three legs have finished (or seat_move_timeout stops them).
  void run_seat_step();

  /// Move the three seat legs to `target`, each at the speed that makes them arrive together.
  /// \return False, with every leg already started stopped again, if a leg refused.
  /// \note Seat task only.
  bool start_seat_move(const mib::SeatLegCounts &target);

  /// Log the seat legs' counts and the pose they give.
  void log_seat_pose(const char *what, const std::optional<mib::SeatLegCounts> &counts,
                     const std::optional<mib::JointConfig> &joints,
                     const std::optional<mib::SeatPose> &pose);

  /// Publish the base URDF's joints on /base/joint_states from the seat legs' counts. Joints
  /// the MIB does not measure are published at their fixed positions; see the function.
  /// Publishes nothing while a count is unknown or the seat calibration is invalid.
  /// \note Seat task only.
  void publish_joint_states(const std::optional<mib::SeatLegMap> &map,
                            const std::optional<mib::SeatLegCounts> &counts);
  /// @}

  /// Handle a drive enable or disable command.
  /// \param command The requested drive state and response profile.
  /// \note Runs on an RTPS receive thread - return quickly, do not block.
  /// \return False if the command was refused.
  bool handle_drive_command(const rammp::DriveCommand &command);

  /// @name Leg actuators (the panel's LEG_* commands; mib_panel_protocol.hpp)
  /// Each blocks for its CAN exchanges (a few ms): a service-link worker, never an RTPS
  /// receive thread. Each refuses an unknown leg, a leg that is not commissioned (the MIB
  /// never writes to it), and a bus that did not come up, with the reason in `why`.
  /// @{

  /// Move one leg to an absolute count, or with `relative` by `counts` from where it is.
  /// Clamped to the leg's range by the actuator. IDLE with the e-stop clear only.
  bool move_leg(uint8_t leg, int32_t counts, bool relative, std::string &why);

  /// Jog one leg (Actuator::jog()): by `delta` from where it is meant to be now, or with 0,
  /// end a jog. The one move accepted with the clamp lifted. IDLE with the e-stop clear only.
  bool jog_leg(uint8_t leg, int32_t delta, std::string &why);

  /// Lift (on) or restore (off) one leg's range clamp for calibration. IDLE only.
  bool set_leg_calibration(uint8_t leg, bool on, std::string &why);

  /// Install one leg's calibrated range: the actuator clamps to it, writes it to the
  /// controller (commissioned legs) and saves it in NVS. IDLE only; min below max.
  bool set_leg_range(uint8_t leg, int32_t min_counts, int32_t max_counts, std::string &why);

  /// Read one leg's position-loop gains from its controller, as JSON for LEG_PID_REPLY:
  /// {"leg","name","p","i","d","max_i","deadzone"}, gains / 1024. Any leg, any state (a read).
  bool read_leg_pid(uint8_t leg, std::string &json, std::string &why);

  /// The checks every LEG_* command shares.
  /// \return The actuator, or nullptr with `why`.
  mib::Actuator *leg_for_command(uint8_t leg, bool needs_motion, const char *what,
                                 std::string &why);
  /// @}

  /// Bring the CAN bus and the leg actuators up, then start the leg task. A bus that does
  /// not come up is logged, not fatal: the MIB runs without legs.
  /// \note Runs on the state task during INIT.
  void start_leg_task();

  /// One leg-task tick: outside IDLE, with the e-stop latch active or during a firmware
  /// update, stop any leg that is moving; then run the move engines
  /// (MIB::poll_actuators()), and read one idle leg's position for the status JSON every
  /// leg_position_refresh.
  /// \note Runs on the leg task, every Actuator::kTickPeriod.
  void run_leg_step();

  /// Read one MCP266's main battery voltage every mib::config::battery_read_interval, round
  /// robin over the controllers, while no leg moves.
  /// \note Runs on the leg task (run_leg_step()), which owns the CAN bus's SDO traffic.
  void read_battery();

  /// Publish /base/battery_state: the lowest voltage of the controllers whose last read was
  /// answered within mib::config::battery_stale_after. Nothing while there is none, so ROS sees
  /// the topic go quiet rather than a stale voltage. The percentage is battery_gauge_'s, from
  /// the readings at rest (mib::config::battery_curve).
  /// \note Runs on the publication task.
  void publish_battery_state();

  /// Handle a push-assist handle force command.
  void handle_push_assist_force(const rammp::HandleForce &force);

  /// Handle one board's state report.
  /// \param index The board's row in rammp::kAxes.
  /// \param state The received state.
  /// \note Runs on an RTPS receive thread - return quickly, do not block.
  void handle_motor_state(size_t index, const rammp::MotorState &state);

  /// Handle a motor jog request from the joystick (hold-to-run, motor debug).
  /// \param jog The requested board and direction.
  /// \note Runs on an RTPS receive thread - return quickly, do not block.
  void handle_motor_jog(const rammp::MotorJog &jog);

  /// Publish the current system state.
  /// \note Runs on the publication task.
  void publish_system_state();

  /// Publish the current seat state.
  /// \note Runs on the publication task.
  void publish_seat_state();

  /// Publish a command to every rammp::kAxes board: the wheel speeds while
  /// driving, a jog while IDLE, otherwise DISARMED.
  /// \note Runs on the motor command task.
  void publish_motor_commands();

  /// Start the IMU read task if the IMU initialized.
  /// \note Runs on the state task during INIT. A missing IMU is logged, not fatal.
  void start_imu_task();

  /// Read the IMU once and periodically log its orientation and calibration.
  /// \note Runs on the IMU task.
  /// \return True if the read succeeded.
  bool update_imu();

  /// Publish one Diagnostics sample, one item per RAMMP_DIAG_TABLE row.
  /// Rows the MIB has no reading for are sent with no values.
  /// \note Runs on the publication task.
  void publish_diagnostics();

  /// Publish the motor debug list: every board with its latest state.
  /// \note Runs on the motor command task.
  void publish_motor_states();

  /// Advance wheel odometry and publish it to ROS 2 as /base/odom and the
  /// odom -> base_link transform on /tf (REP-105).
  /// \note Runs on the odometry task.
  void publish_odometry();

  /// Log the latest joystick input, system state, and motor output.
  /// \note Runs at the slower publication-task rate.
  void log_drive_status();

  mib::bsp::MIB &mib_;                    ///< Board support: Ethernet and RTPS participant.
  mib::DriveController drive_controller_; ///< Chassis and seat motion controller.
  mib::Arbiter arbiter_; ///< Which external controller may command the base. Its mutex is
                         ///< ordered BEFORE every mutex on_arbiter_halt() takes
                         ///< (twist_mutex_): never call into it while holding one of those.
  estop::Latch latch_; ///< Robot-wide e-stop latch (~6.4 KB: keep MibSystem static).
  std::atomic<SystemState> state_{SystemState::INIT}; ///< Current state; shared across tasks.
  std::atomic<bool> error_reported_{false};    ///< This stay in ERROR has been logged.
  std::chrono::steady_clock::time_point estop_hold_until_{}; ///< End of the ESTOP hold; default = no hold (boot latch). State task only.
  std::chrono::steady_clock::time_point estop_last_clear_attempt_{}; ///< Last start_clear_attempt(). State task only.
  std::atomic<rammp::DriveProfile> drive_profile_{rammp::DriveProfile::NORMAL}; ///< Active drive profile.
  /// The chassis's pose over the ground, measured from the seat legs (run_seat_step()):
  /// elevation = height of the base URDF's root-link origin above the plane under the wheels,
  /// front_back_tilt = pitch (front up positive), lateral_tilt = roll (left up positive), as
  /// SeatPose. translation stays 0: the carriages are not measured yet.
  rammp::SeatState seat_state_{};
  std::optional<mib::SeatLegCounts> seat_request_; ///< Queued seat move; seat_state_mutex_.
  std::unique_ptr<espp::Task> seat_task_;          ///< Seat moves, pose and joint states.
  bool seat_moving_{false};                        ///< Seat task only.
  std::chrono::steady_clock::time_point seat_move_deadline_{}; ///< Seat task only.
  std::chrono::steady_clock::time_point seat_next_report_{};   ///< Seat task only.
  bool joint_states_ok_{true}; ///< The last joint-state publish worked. Seat task only.
  std::unique_ptr<espp::Publisher<rammp::JointState>>
      joint_state_publisher_; ///< /base/joint_states.
  mutable std::mutex seat_state_mutex_;        ///< Protects seat state across RTPS and publish tasks.
  rammp::XYTwist latest_joystick_{};           ///< Most recent joystick sample for diagnostics.
  mutable std::mutex joystick_mutex_;          ///< Protects the latest joystick sample.
  mib::DiffDriveOdometry odometry_;            ///< Wheel odometry; used only on the odometry task.
  uint8_t status_sequence_{0};                 ///< Sequence number for MIB status samples.
  uint8_t motor_command_sequence_{0};          ///< Sequence number for motor command samples.
  uint8_t diagnostics_sequence_{0};            ///< Sequence number for diagnostics samples.
  uint8_t motor_states_sequence_{0};           ///< Sequence number for Motors samples.
  /// When publish_motor_states() last sent a Motors sample (epoch = never).
  std::chrono::steady_clock::time_point last_motor_state_publish_timestamp_{};
  /// Latest state of each kAxes board, and when it arrived (epoch = never).
  std::array<rammp::MotorState, rammp::kAxisCount> motor_states_{};
  std::array<std::chrono::steady_clock::time_point, rammp::kAxisCount> motor_state_times_{};
  std::array<bool, rammp::kAxisCount> motor_online_{}; ///< As last reported, for logging.
  std::array<rammp::FaultCode, rammp::kAxisCount> motor_fault_{}; ///< As last logged; NONE = none.
  bool drive_state_updated_{false}; ///< A drive report arrived since the last odometry step.
  bool odometry_resync_{false};     ///< A drive wheel's angle restarted; resync odometry.
  mutable std::mutex motor_state_mutex_;       ///< Protects motor states across RTPS and tasks.
  rammp::MotorJog latest_jog_{};               ///< Most recent jog request.
  std::chrono::steady_clock::time_point latest_jog_time_{}; ///< When it arrived.
  mutable std::mutex jog_mutex_;                            ///< Protects the latest jog request.
  bool jog_requested_{false}; ///< A fresh jog asked for; motor task only.
  std::unique_ptr<espp::Publisher<rammp::MibStatus>> status_publisher_; ///< MIB status output.
  std::unique_ptr<espp::Publisher<rammp::Diagnostics>> diagnostics_publisher_; ///< Readings output.
  /// One command output per kAxes row, in table order.
  std::array<std::unique_ptr<espp::Publisher<rammp::MotorCommand>>, rammp::kAxisCount>
      motor_publishers_;
  /// One state input per kAxes row, in table order.
  std::array<std::unique_ptr<espp::Subscriber<rammp::MotorState>>, rammp::kAxisCount>
      motor_state_subscribers_;
  std::unique_ptr<espp::Publisher<rammp::Motors>> motor_states_publisher_;  ///< Motor debug list.
  std::unique_ptr<espp::Subscriber<rammp::MotorJog>> motor_jog_subscriber_; ///< Jog input.
  std::array<AxisLink, rammp::kAxisCount> axes_{}; ///< Every PACE RACER axis, in table order.
  mutable std::mutex axes_mutex_;                  ///< Protects axes_.
  std::atomic<bool> ota_active_{false};            ///< A firmware update is being written.
  std::atomic<bool> endpoints_ready_{false};       ///< initialize_pubsub() succeeded.
  uint8_t tuning_req_{0};                          ///< Last MotorTuning::tuning_req_id.
  float panel_stick_x_{0.0f};                      ///< Panel stick, guarded by joystick_mutex_.
  float panel_stick_y_{0.0f};
  std::chrono::steady_clock::time_point panel_stick_until_{}; ///< Panel stick lapses here.
  std::mutex twist_mutex_; ///< Orders setpoints against leaving autonomy; guards twist_until_.
                           ///< Ordered after arbiter_'s mutex: on_arbiter_halt() takes it.
  std::unique_ptr<mib::ArbitrationServer> arbitration_server_; ///< /base control services.
  std::unique_ptr<espp::Subscriber<rammp::HandleForce>>
      push_assist_subscriber_;                          ///< Push-assist handles.
  std::chrono::steady_clock::time_point twist_until_{};       ///< Twist setpoints lapse here.
  std::unique_ptr<mib::ServiceLink> service_;                 ///< WebUSB / UART control panel link.
  std::unique_ptr<espp::Task> telemetry_task_;                ///< Feeds the panel's plots.
  std::unique_ptr<espp::Publisher<rammp::Odometry>> odometry_publisher_; ///< /base/odom.
  std::unique_ptr<espp::Publisher<rammp::TFMessage>> tf_publisher_;      ///< /tf.
  std::unique_ptr<espp::Subscriber<rammp::XYTwist>> joystick_subscriber_; ///< HMI joystick input.
  std::unique_ptr<espp::Subscriber<rammp::SeatCommand>> seat_command_subscriber_; ///< Seat input.
  std::unique_ptr<espp::Subscriber<rammp::DriveCommand>>
      drive_command_subscriber_;                                             ///< Drive input.
  std::unique_ptr<espp::Subscriber<rammp::TwistSetpoint>> twist_subscriber_; ///< External input.
  std::unique_ptr<espp::Task> state_task_;                ///< Advances the state machine.
  std::unique_ptr<espp::Task> publication_task_;          ///< Publishes state at a lower rate.
  std::unique_ptr<espp::Task> motor_command_task_;        ///< Publishes motor commands at 20 Hz.
  std::unique_ptr<espp::Task> imu_task_;                  ///< Reads the IMU at 100 Hz.
  std::chrono::steady_clock::time_point last_imu_log_{};  ///< Last IMU log time; IMU task only.
  std::chrono::steady_clock::time_point imu_next_wake_{}; ///< Next IMU read time; IMU task only.
  std::atomic<bool> imu_reading_ok_{false}; ///< True if the latest IMU read succeeded.
  std::unique_ptr<espp::Task> odometry_task_; ///< Publishes odometry at 20 Hz.
  std::unique_ptr<espp::Task> leg_task_;      ///< Runs the leg actuators' move engines.
  std::chrono::steady_clock::time_point leg_next_wake_{};    ///< Leg task only.
  std::chrono::steady_clock::time_point leg_last_refresh_{}; ///< Leg task only.
  size_t leg_refresh_index_{0};                              ///< Leg task only.
  /// One controller's last main-battery reading (read_battery()).
  struct BatteryReading {
    float volts{0.0f};
    rammp::Time stamp{};                               ///< When it was read (ROS time).
    std::chrono::steady_clock::time_point read_at{};   ///< When it was read; epoch = never.
    std::chrono::steady_clock::time_point failed_at{}; ///< Last unanswered read; epoch = never.
    bool answering{false}; ///< The last read succeeded; only such a reading is published.
    bool tried{false};     ///< A read has been tried; for logging a first failure.
  };
  std::vector<BatteryReading> battery_readings_; ///< One per controller; battery_mutex_.
  mutable std::mutex battery_mutex_;             ///< Leg task writes, publication task reads.
  /// The lowest reading answered within battery_stale_after (the controllers share the
  /// battery, and wiring drop only lowers what one sees), or null. Hold battery_mutex_.
  const BatteryReading *
  lowest_fresh_battery_reading(std::chrono::steady_clock::time_point now) const;
  /// Charge from the lowest fresh readings, at rest or not; battery_mutex_.
  mib::BatteryGauge battery_gauge_{{.curve = mib::config::battery_curve,
                                    .window = mib::config::battery_median_window,
                                    .hold = mib::config::battery_rest_hold}};
  /// Last time a leg moved or a drive board drew current (battery_rest_after). Leg task and
  /// RTPS task; atomic.
  std::atomic<std::chrono::steady_clock::rep> battery_load_seen_{0};
  std::chrono::steady_clock::time_point battery_last_read_{}; ///< Leg task only.
  size_t battery_read_index_{0};                              ///< Leg task only.
  float battery_logged_percent_{-1.0f}; ///< Charge last logged, -1 = none; leg task only.
  std::unique_ptr<espp::Publisher<rammp::BatteryState>>
      battery_publisher_; ///< /base/battery_state.
};
