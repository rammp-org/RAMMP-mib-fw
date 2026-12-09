#include "mib_system.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <ctime>
#include <limits>
#include <mutex>
#include <span>
#include <string>
#include <string_view>
#include <thread>
#include <utility>

#include "MIBconfig.hpp"
#include "esp_heap_caps.h"
#include "esp_task_wdt.h"
#include "format.hpp"
#include "mib_health.hpp"
#include "motor_names.hpp"
#include "sdkconfig.h"
#include "seat_tf.hpp"

using namespace std::chrono_literals;

// The RTPS endpoint pool in sdkconfig.defaults: a MotorCommand and a MotorTuning writer and a
// MotorState reader per axis-table board, plus the fixed endpoints below. A row added to the
// axis table needs the limits raised; these checks fail the build until they are. An sdkconfig
// made before the limits were raised keeps its old values: delete it.
namespace {
/// Fixed writers: MibStatus, Diagnostics, Motors, estop-core's EStop and SPDP.
constexpr size_t kFixedWriters = 5;
/// Reliable, so stateful, writers: /base/odom, /tf, /base/battery_state, /base/joint_states,
/// /base/imu, and the ArbitrationServer's /base/control_status and three service replies. In
/// the stateful and per-participant limits, not the stateless one.
constexpr size_t kReliableWriters = 9;
/// Reliable readers: the ArbitrationServer's three service requests. In the stateful and
/// per-participant limits and the reader callbacks, not the stateless one.
constexpr size_t kReliableReaders = 3;
/// Fixed readers: the joystick's XYTwist, SeatCommand (old raw-DDS name), DriveCommand and
/// MotorJog, SeatCommand under its ROS 2 name, the external controller's TwistSetpoint,
/// estop-core's EStop, SPDP and push assist board's HandleForce.
constexpr size_t kFixedReaders = 9;
/// SEDP's publication and subscription endpoints: in the per-participant limits only.
constexpr size_t kSedpEndpoints = 2;
constexpr size_t kWriters = 2 * rammp::kAxisCount + kFixedWriters;
constexpr size_t kReaders = rammp::kAxisCount + kFixedReaders;
/// Why a drive wheel's odometry angle was reset, for the log.
const char *wheel_reset_reason(mib::WheelAngleFilter::Step step) {
  switch (step) {
  case mib::WheelAngleFilter::Step::RESTARTED:
    return "restarted: the board rebooted";
  case mib::WheelAngleFilter::Step::GAP:
    return "reset to the hall angle: a gap in its reports";
  case mib::WheelAngleFilter::Step::DIVERGED:
    return "reset to the hall angle: too far from it";
  case mib::WheelAngleFilter::Step::IGNORED:
    return "kept: a non-finite report was dropped";
  default:
    return nullptr;
  }
}
/// Current time as a ROS 2 stamp, from the system clock: the ROS host's once SNTP has synced
/// (MIB::init_time_sync()), time since boot (1970) until then.
rammp::Time ros_time_now() {
  const auto since_epoch = std::chrono::system_clock::now().time_since_epoch();
  const auto seconds = std::chrono::duration_cast<std::chrono::seconds>(since_epoch);
  const auto nanoseconds =
      std::chrono::duration_cast<std::chrono::nanoseconds>(since_epoch - seconds);
  return {.sec = static_cast<int32_t>(seconds.count()),
          .nanosec = static_cast<uint32_t>(nanoseconds.count())};
}

/// A gap between two of the HMI's stick samples worth a log line: well under the stick's own
/// timeout (mib::config::joystick_timeout) and the e-stop latch's deadman
/// (mib::config::estop_policy), so the near misses show too.
constexpr auto kHmiGapLog = std::chrono::milliseconds{150};
/// After such a gap, the samples handled within this long are counted.
constexpr auto kHmiGapBurstWindow = std::chrono::milliseconds{100};
/// No watched nodes: estop-core's default watches the HMI as a deadman.
constexpr std::string_view kNoWatchedNodes[] = {""};

/// Minutes east of UTC at `now` in the TZ the BSP set (mib::config::timezone), DST included.
int16_t utc_offset_minutes(time_t now) {
  std::tm local{};
  std::tm utc{};
  if (localtime_r(&now, &local) == nullptr || gmtime_r(&now, &utc) == nullptr) {
    return 0;
  }
  // mktime reads the UTC fields as local time, so it lands `offset` seconds before `now`.
  utc.tm_isdst = local.tm_isdst;
  return static_cast<int16_t>((now - std::mktime(&utc)) / 60);
}

/// The hottest of a motor board's four temperature sensors, C.
float hottest_temp(const rammp::MotorState &state) {
  return *std::max_element(state.temps.begin(), state.temps.end());
}

} // namespace

static_assert(CONFIG_RTPS_LIMIT_NUM_STATELESS_WRITERS >= kWriters,
              "raise CONFIG_RTPS_LIMIT_NUM_STATELESS_WRITERS with the axis table");
static_assert(CONFIG_RTPS_LIMIT_NUM_STATELESS_READERS >= kReaders,
              "raise CONFIG_RTPS_LIMIT_NUM_STATELESS_READERS with the axis table");
static_assert(CONFIG_RTPS_LIMIT_MAX_NUM_READER_CALLBACKS >= kReaders + kReliableReaders,
              "raise CONFIG_RTPS_LIMIT_MAX_NUM_READER_CALLBACKS with the axis table");
static_assert(CONFIG_RTPS_LIMIT_NUM_WRITERS_PER_PARTICIPANT >=
                  kWriters + kReliableWriters + kSedpEndpoints,
              "raise CONFIG_RTPS_LIMIT_NUM_WRITERS_PER_PARTICIPANT with the axis table");
static_assert(CONFIG_RTPS_LIMIT_NUM_READERS_PER_PARTICIPANT >=
                  kReaders + kReliableReaders + kSedpEndpoints,
              "raise CONFIG_RTPS_LIMIT_NUM_READERS_PER_PARTICIPANT with the axis table");
static_assert(CONFIG_RTPS_LIMIT_NUM_STATEFUL_WRITERS >= kReliableWriters + kSedpEndpoints,
              "raise CONFIG_RTPS_LIMIT_NUM_STATEFUL_WRITERS for the reliable writers");
static_assert(CONFIG_RTPS_LIMIT_NUM_STATEFUL_READERS >= kReliableReaders + kSedpEndpoints,
              "raise CONFIG_RTPS_LIMIT_NUM_STATEFUL_READERS for the reliable readers");
// SEDP announces every endpoint from one stateful history, one sample each.
static_assert(CONFIG_RTPS_LIMIT_HISTORY_SIZE_STATEFUL >= kWriters + kReliableWriters &&
                  CONFIG_RTPS_LIMIT_HISTORY_SIZE_STATEFUL >= kReaders + kReliableReaders,
              "raise CONFIG_RTPS_LIMIT_HISTORY_SIZE_STATEFUL with the endpoint count");
// The builtin discovery endpoints hold one proxy per remote participant.
static_assert(
    CONFIG_RTPS_LIMIT_NUM_READER_PROXIES_PER_WRITER >=
            CONFIG_RTPS_LIMIT_SPDP_MAX_NUMBER_FOUND_PARTICIPANTS &&
        CONFIG_RTPS_LIMIT_NUM_WRITER_PROXIES_PER_READER >=
            CONFIG_RTPS_LIMIT_SPDP_MAX_NUMBER_FOUND_PARTICIPANTS,
    "raise the RTPS proxy pools with CONFIG_RTPS_LIMIT_SPDP_MAX_NUMBER_FOUND_PARTICIPANTS");
// Past 24 participants or proxies rtps::Domain outgrows what internal RAM can spare (~120 KB at
// 24, ~260 KB at sdkconfig.defaults' 64): it has to be able to land in PSRAM.
#if (CONFIG_RTPS_LIMIT_SPDP_MAX_NUMBER_FOUND_PARTICIPANTS > 24 ||                                  \
     CONFIG_RTPS_LIMIT_NUM_READER_PROXIES_PER_WRITER > 24 ||                                       \
     CONFIG_RTPS_LIMIT_NUM_WRITER_PROXIES_PER_READER > 24) &&                                      \
    !defined(CONFIG_SPIRAM_USE_MALLOC)
#error "RTPS pools past 24 participants or proxies need CONFIG_SPIRAM and CONFIG_SPIRAM_USE_MALLOC"
#endif

MibSystem::MibSystem()
    : BaseComponent("RAMMP_MIB", espp::Logger::Verbosity::INFO)
    , mib_(mib::bsp::MIB::instance())
    , drive_controller_()
    , arbiter_({.mode = mib::config::arbitration_mode,
                .on_halt = [this](mib::HaltReason reason) { on_arbiter_halt(reason); }})
    , latch_({.watched = mib::config::estop_watch_hmi
                             ? std::span<const std::string_view>(estop::kDefaultWatched)
                             : std::span<const std::string_view>(kNoWatchedNodes, 0),
              .clear_input = {.gpio_num = mib::config::estop_clear_gpio},
              .policy = mib::config::estop_policy})
    , odometry_({
          .wheel_diameter_m = mib::config::differential_drive.wheel_diameter_m,
          .wheel_separation_m = mib::config::differential_drive.wheel_separation_m,
          .invert_left = mib::config::differential_drive.invert_left,
          .invert_right = mib::config::differential_drive.invert_right,
      })
    , left_wheel_angle_(mib::config::wheel_angle_filter)
    , right_wheel_angle_(mib::config::wheel_angle_filter) {}

void MibSystem::start() {
  latch_.start();       // first: it starts latched, so nothing moves until a clear succeeds
  mib::health::record_boot();
  logger_.info("Health: {}", mib::health::boot_summary());
#ifdef CONFIG_ESP_TASK_WDT_PANIC
  watchdog_panics_.store(true); // as configured, until a firmware update turns it off
#endif
  start_service_link(); // before INIT, which waits on the Ethernet link
  state_task_ = std::make_unique<espp::Task>(espp::Task::Config{
      .callback = [this](std::mutex &mutex, std::condition_variable &condition_variable) -> bool {
        run_state_step();

        std::unique_lock<std::mutex> lock(mutex);
        condition_variable.wait_for(lock, mib::config::state_task_interval);
        return false;
      },
      .task_config = {.name = "MIB system state", .stack_size_bytes = 8 * 1024},
  });
  state_task_->start();

  // Publishing is only meaningful once RTPS and the endpoints exist, so wait out INIT.
  while (state_.load() == SystemState::INIT) {
    std::this_thread::sleep_for(10ms);
  }

  if (state_.load() == SystemState::ERROR) {
    return;
  }

  publication_task_ = std::make_unique<espp::Task>(espp::Task::Config{
      .callback = [this](std::mutex &mutex, std::condition_variable &condition_variable) -> bool {
        publish_system_state();
        publish_seat_state();
        publish_diagnostics();
        publish_battery_state();
        log_drive_status();
        mib::health::tick();

        std::unique_lock<std::mutex> lock(mutex);
        condition_variable.wait_for(lock, mib::config::publication_task_interval);
        return false;
      },
      // 6 KB: also builds and publishes Diagnostics.
      .task_config = {.name = "MIB state publication", .stack_size_bytes = 6 * 1024},
  });
  publication_task_->start();

  motor_command_task_ = std::make_unique<espp::Task>(espp::Task::Config{
      .callback = [this](std::mutex &mutex, std::condition_variable &condition_variable) -> bool {
        publish_motor_commands();
        if (std::chrono::steady_clock::now() - last_motor_state_publish_timestamp_ >=
            mib::config::motor_states_publish_interval) {
          publish_motor_states();
        }

        std::unique_lock<std::mutex> lock(mutex);
        condition_variable.wait_for(lock, mib::config::motor_command_task_interval);
        return false;
      },
      .task_config =
          {
              .name = "MIB motor commands",
              .stack_size_bytes = 6 * 1024, // Motors serializes a string per board
              .priority = 2,
          },
  });
  motor_command_task_->start();

  odometry_task_ = std::make_unique<espp::Task>(espp::Task::Config{
      .callback = [this](std::mutex &mutex, std::condition_variable &condition_variable) -> bool {
        publish_odometry();

        std::unique_lock<std::mutex> lock(mutex);
        condition_variable.wait_for(lock, mib::config::odometry_task_interval);
        return false;
      },
      .task_config = {.name = "MIB odometry", .stack_size_bytes = 8 * 1024},
  });
  odometry_task_->start();

  watch_tasks();

  while (true) {
    std::this_thread::sleep_for(2s);
  }
}

void MibSystem::watch_tasks() {
  // Each of these finishes a period in about a second at most, whatever the bus or the network
  // does (the slowest is the motor command task behind a panel reply's 300 ms send timeout).
  //
  // Not watched: the leg task. With the leg controllers unpowered in the middle of a group
  // move, each of its ticks retries a disable on three legs, 8 attempts of 100 ms each, behind
  // the CAN heartbeat for the same transmit mutex: 4 to 8 s a tick by the timeouts, and not
  // measured. Add it once that case has been timed on the bench. Nor the IMU task
  // (re-initialising the sensor takes seconds), telemetry (waits on the panel's socket) or the
  // service link's workers (a flash erase takes seconds).
  for (auto *task : {state_task_.get(), publication_task_.get(), motor_command_task_.get(),
                     odometry_task_.get()}) {
    // espp::Task learns its handle in the new thread: give a task just started a moment.
    bool watched = false;
    for (int attempt = 0; attempt < 50 && !watched; attempt++) {
      if (espp::Task::get_freertos_handle(*task) != nullptr) {
        watched = task->start_watchdog();
        break;
      }
      std::this_thread::sleep_for(10ms);
    }
    if (watched) {
      watched_tasks_++;
    } else {
      logger_.error("A task could not be subscribed to the task watchdog");
    }
  }
  logger_.info("Task watchdog: {} tasks watched, {} s, {}", watched_tasks_.load(),
               CONFIG_ESP_TASK_WDT_TIMEOUT_S, watchdog_panics_.load() ? "panics" : "prints only");
}

void MibSystem::set_watchdog_panic(bool panic) {
#ifdef CONFIG_ESP_TASK_WDT_PANIC
  uint32_t idle_cores = 0;
#ifdef CONFIG_ESP_TASK_WDT_CHECK_IDLE_TASK_CPU0
  idle_cores |= 1U << 0;
#endif
#ifdef CONFIG_ESP_TASK_WDT_CHECK_IDLE_TASK_CPU1
  idle_cores |= 1U << 1;
#endif
  // The timeout and the idle tasks as sdkconfig has them; the subscribed tasks stay.
  const esp_task_wdt_config_t config = {
      .timeout_ms = CONFIG_ESP_TASK_WDT_TIMEOUT_S * 1000,
      .idle_core_mask = idle_cores,
      .trigger_panic = panic,
  };
  if (esp_task_wdt_reconfigure(&config) == ESP_OK) {
    watchdog_panics_.store(panic);
  } else {
    logger_.error("Task watchdog: could not set panic {}", panic ? "on" : "off");
  }
#else
  (void)panic; // the watchdog only prints in this configuration
#endif
}

bool MibSystem::initialize_pubsub() {
  using Reliability = espp::RtpsParticipant::Reliability;

  push_assist_subscriber_ = std::make_unique<espp::Subscriber<rammp::HandleForce>>(
      mib_.rtps_participant(),
      espp::Subscriber<rammp::HandleForce>::Config{
          .topic = rammp::kPushAssistHandleForce.name,     // "rammp/push_assist/handle_force"
          .type_name = rammp::kPushAssistHandleForce.type, // "rammp/msg/HandleForce"
          .reliability = Reliability::BEST_EFFORT,
          .on_message = [this](const rammp::HandleForce &force) {
            handle_push_assist_force(force);
          }});

  if (!push_assist_subscriber_->is_valid()) {
    logger_.error("Failed to create MIB RTPS push-assist handle force subscriber");
    return false;
  }

  joystick_subscriber_ = std::make_unique<espp::Subscriber<rammp::XYTwist>>(
      mib_.rtps_participant(),
      espp::Subscriber<rammp::XYTwist>::Config{
          .topic = rammp::kJoystickXYTwist.name,
          .type_name = rammp::kJoystickXYTwist.type,
          .reliability = Reliability::BEST_EFFORT,
          .on_message = [this](const rammp::XYTwist &sample) { handle_joystick_message(sample); }});

  if (!joystick_subscriber_->is_valid()) {
    logger_.error("Failed to create MIB RTPS joystick subscriber");
    return false;
  }

  // Seat requests: under the ROS 2 names (rt/rammp/seat_command), which the Jetson and a
  // moved joystick send, and under the joystick's old raw-DDS names until pace-hmi-fw moves.
  // Same struct, same handler. Best-effort, so a default (reliable) ROS 2 publisher matches.
  auto seat_subscriber = [this](const rammp::Topic<rammp::SeatCommand> &topic) {
    return std::make_unique<espp::Subscriber<rammp::SeatCommand>>(
        mib_.rtps_participant(), espp::Subscriber<rammp::SeatCommand>::Config{
                                     .topic = topic.name,
                                     .type_name = topic.type,
                                     .reliability = Reliability::BEST_EFFORT,
                                     .on_message = [this](const rammp::SeatCommand &command) {
                                       handle_seat_control_command(command);
                                     }});
  };
  seat_command_subscriber_ = seat_subscriber(rammp::kSeatCommand);
  joystick_seat_command_subscriber_ = seat_subscriber(rammp::kJoystickSeatCommand);
  if (!seat_command_subscriber_->is_valid() || !joystick_seat_command_subscriber_->is_valid()) {
    logger_.error("Failed to create MIB RTPS seat command subscribers");
    return false;
  }

  drive_command_subscriber_ = std::make_unique<espp::Subscriber<rammp::DriveCommand>>(
      mib_.rtps_participant(), espp::Subscriber<rammp::DriveCommand>::Config{
                                   .topic = rammp::kDriveCommand.name,
                                   .type_name = rammp::kDriveCommand.type,
                                   .reliability = Reliability::BEST_EFFORT,
                                   .on_message = [this](const rammp::DriveCommand &command) {
                                     handle_drive_command(command);
                                   }});

  if (!drive_command_subscriber_->is_valid()) {
    logger_.error("Failed to create MIB RTPS drive command subscriber");
    return false;
  }

  twist_subscriber_ = std::make_unique<espp::Subscriber<rammp::TwistSetpoint>>(
      mib_.rtps_participant(), espp::Subscriber<rammp::TwistSetpoint>::Config{
                                   .topic = rammp::kBaseTwistSetpoint.name,
                                   .type_name = rammp::kBaseTwistSetpoint.type,
                                   .reliability = Reliability::BEST_EFFORT,
                                   .on_message = [this](const rammp::TwistSetpoint &setpoint) {
                                     // A setpoint without the live token is dropped here, so
                                     // it neither drives nor refreshes the lapse deadline.
                                     arbiter_.run_if_admitted(setpoint.token, [&] {
                                       handle_autonomy_setpoint(setpoint.twist.linear.x,
                                                                setpoint.twist.angular.z);
                                     });
                                   }});

  if (!twist_subscriber_->is_valid()) {
    logger_.error("Failed to create MIB RTPS twist setpoint subscriber");
    return false;
  }

  status_publisher_ = std::make_unique<espp::Publisher<rammp::MibStatus>>(
      mib_.rtps_participant(),
      espp::Publisher<rammp::MibStatus>::Config{.topic = rammp::kMibStatus.name,
                                                .type_name = rammp::kMibStatus.type,
                                                .reliability = Reliability::BEST_EFFORT});

  if (!status_publisher_->is_valid()) {
    logger_.error("Failed to create MIB status publisher");
    return false;
  }

  diagnostics_publisher_ = std::make_unique<espp::Publisher<rammp::Diagnostics>>(
      mib_.rtps_participant(),
      espp::Publisher<rammp::Diagnostics>::Config{.topic = rammp::kMcbDiagnostics.name,
                                                  .type_name = rammp::kMcbDiagnostics.type,
                                                  .reliability = Reliability::BEST_EFFORT});

  if (!diagnostics_publisher_->is_valid()) {
    logger_.error("Failed to create MIB diagnostics publisher");
    return false;
  }

  for (size_t i = 0; i < rammp::kAxisCount; i++) {
    const rammp::AxisSpec &axis = rammp::kAxes[i];
    motor_publishers_[i] = std::make_unique<espp::Publisher<rammp::MotorCommand>>(
        mib_.rtps_participant(),
        espp::Publisher<rammp::MotorCommand>::Config{.topic = axis.command.name,
                                                     .type_name = axis.command.type,
                                                     .reliability = Reliability::BEST_EFFORT});
    motor_state_subscribers_[i] = std::make_unique<espp::Subscriber<rammp::MotorState>>(
        mib_.rtps_participant(), espp::Subscriber<rammp::MotorState>::Config{
                                     .topic = axis.state.name,
                                     .type_name = axis.state.type,
                                     .reliability = Reliability::BEST_EFFORT,
                                     .on_message = [this, i](const rammp::MotorState &state) {
                                       handle_motor_state(i, state);
                                     }});
    // The control panel's gains (MotorTuning), resent by publish_motor_commands().
    axes_[i].tuning_publisher = std::make_unique<espp::Publisher<rammp::MotorTuning>>(
        mib_.rtps_participant(),
        espp::Publisher<rammp::MotorTuning>::Config{.topic = axis.tuning.name,
                                                    .type_name = axis.tuning.type,
                                                    .reliability = Reliability::BEST_EFFORT});
    if (!motor_publishers_[i]->is_valid() || !motor_state_subscribers_[i]->is_valid() ||
        !axes_[i].tuning_publisher->is_valid()) {
      logger_.error("Failed to create the {} motor endpoints", axis.label);
      return false;
    }
  }

  motor_states_publisher_ = std::make_unique<espp::Publisher<rammp::Motors>>(
      mib_.rtps_participant(),
      espp::Publisher<rammp::Motors>::Config{.topic = rammp::kMibMotors.name,
                                             .type_name = rammp::kMibMotors.type,
                                             .reliability = Reliability::BEST_EFFORT});
  motor_jog_subscriber_ = std::make_unique<espp::Subscriber<rammp::MotorJog>>(
      mib_.rtps_participant(),
      espp::Subscriber<rammp::MotorJog>::Config{
          .topic = rammp::kJoystickMotorJog.name,
          .type_name = rammp::kJoystickMotorJog.type,
          .reliability = Reliability::BEST_EFFORT,
          .on_message = [this](const rammp::MotorJog &jog) { handle_motor_jog(jog); }});
  if (!motor_states_publisher_->is_valid() || !motor_jog_subscriber_->is_valid()) {
    logger_.error("Failed to create the motor debug endpoints");
    return false;
  }

  // RELIABLE: tf2 listeners subscribe reliable, and a best-effort writer never
  // matches a reliable reader. A reliable writer still serves best-effort readers.
  odometry_publisher_ = std::make_unique<espp::Publisher<rammp::Odometry>>(
      mib_.rtps_participant(),
      espp::Publisher<rammp::Odometry>::Config{.topic = rammp::kBaseOdom.name,
                                               .type_name = rammp::kBaseOdom.type,
                                               .reliability = Reliability::RELIABLE});

  tf_publisher_ = std::make_unique<espp::Publisher<rammp::TFMessage>>(
      mib_.rtps_participant(),
      espp::Publisher<rammp::TFMessage>::Config{.topic = rammp::kTf.name,
                                                .type_name = rammp::kTf.type,
                                                .reliability = Reliability::RELIABLE});

  if (!odometry_publisher_->is_valid() || !tf_publisher_->is_valid()) {
    logger_.error("Failed to create odometry publisher");
    return false;
  }

  // RELIABLE, like /base/odom: a ROS 2 subscriber's default QoS is reliable.
  battery_publisher_ = std::make_unique<espp::Publisher<rammp::BatteryState>>(
      mib_.rtps_participant(),
      espp::Publisher<rammp::BatteryState>::Config{.topic = rammp::kBaseBatteryState.name,
                                                   .type_name = rammp::kBaseBatteryState.type,
                                                   .reliability = Reliability::RELIABLE});
  if (!battery_publisher_->is_valid()) {
    logger_.error("Failed to create the battery state publisher");
    return false;
  }

  // RELIABLE: robot_state_publisher subscribes reliable.
  joint_state_publisher_ = std::make_unique<espp::Publisher<rammp::JointState>>(
      mib_.rtps_participant(),
      espp::Publisher<rammp::JointState>::Config{.topic = rammp::kBaseJointStates.name,
                                                 .type_name = rammp::kBaseJointStates.type,
                                                 .reliability = Reliability::RELIABLE});
  if (!joint_state_publisher_->is_valid()) {
    logger_.error("Failed to create the joint state publisher");
    return false;
  }

  // RELIABLE, like /base/odom: a ROS 2 subscriber's default QoS is reliable, and a reliable
  // writer still serves sensor-data (best-effort) readers.
  imu_publisher_ = std::make_unique<espp::Publisher<rammp::Imu>>(
      mib_.rtps_participant(),
      espp::Publisher<rammp::Imu>::Config{.topic = rammp::kBaseImu.name,
                                          .type_name = rammp::kBaseImu.type,
                                          .reliability = Reliability::RELIABLE});
  if (!imu_publisher_->is_valid()) {
    logger_.error("Failed to create the IMU publisher");
    return false;
  }

  // The Arbiter's services and status topic (all reliable; see the counts above).
  arbitration_server_ = std::make_unique<mib::ArbitrationServer>(
      mib::ArbitrationServer::Config{.arbiter = arbiter_, .participant = mib_.rtps_participant()});
  if (!arbitration_server_->is_valid()) {
    logger_.error("Failed to create the base arbitration endpoints");
    return false;
  }

  endpoints_ready_.store(true);
  return true;
}

void MibSystem::handle_push_assist_force(const rammp::HandleForce &force) {
  std::lock_guard<std::mutex> lock(twist_mutex_);
  if (state_.load() != SystemState::PUSH_ASSIST) {
    logger_.debug("Ignoring push-assist handle force outside PUSH_ASSIST state");
    return;
  }

  constexpr uint8_t kNeedOk = rammp::kHandleForceLeftOk | rammp::kHandleForceRightOk;
  constexpr uint8_t kNoDrive = rammp::kHandleForceLeftZeroAtLimit |
                               rammp::kHandleForceRightZeroAtLimit | rammp::kHandleForceUpdating;
  if ((force.flags & kNeedOk) != kNeedOk || (force.flags & kNoDrive) != 0) {
    // A flagged sample stops the chair but the board is still heard: stay in PUSH_ASSIST.
    twist_until_ = std::chrono::steady_clock::now() + mib::config::twist_setpoint_timeout;
    drive_controller_.stop();
    return;
  }

  // left_n, right_n: HandleForce fields, push +.
  // Returns {linear, angular} in [-1, 1] for DriveController::set_target(),
  // angular counter-clockwise + (REP 103).

  //--------------------------------placeholder until Alex's conversion code is
  // implemented--------------------------------
  float left_n = force.left_n;
  float right_n = force.right_n;
  auto band = [&](float f) { // remove the dead band, keep the sign
    return std::fabs(f) <= mib::config::push_assist_gains.dead_band_n
               ? 0.0f
               : f - std::copysign(mib::config::push_assist_gains.dead_band_n, f);
  };
  const float l = band(left_n), r = band(right_n);
  float linear = (l + r) / mib::config::push_assist_gains.forward_full_n;
  float angular =
      -(l - r) /
      mib::config::push_assist_gains.turn_full_n; // left harder = clockwise = negative in REP 103
  linear = std::max(linear, -mib::config::push_assist_gains.reverse_max);
  // Over full scale: scale both down together, so the turn radius holds
  // (as DriveController::set_velocity does).
  const float scale = std::max({1.0f, std::fabs(linear), std::fabs(angular)});
  // The same rule as the stick: never one wheel on its own.
  if (drive_boards_ready()) {
    drive_controller_.set_target(linear / scale, angular / scale);
  } else {
    drive_controller_.stop();
  }
  //--------------------------------placeholder until Alex's conversion code is
  // implemented--------------------------------

  twist_until_ = std::chrono::steady_clock::now() + mib::config::twist_setpoint_timeout;
}

void MibSystem::handle_joystick_message(const rammp::XYTwist &sample) {
  // How late this sample was handled, for the log and the health record. The HMI sends one
  // every 33 ms and this runs on an RTPS receive worker, as the e-stop latch's reader does:
  // a gap here is the same silence the latch's deadman times. The samples handled right
  // after it tell late from lost: more than the stream's own rate means they were waiting.
  uint32_t report_gap_ms = 0;
  uint32_t report_burst = 0;
  {
    std::lock_guard<std::mutex> lock(joystick_mutex_);
    const auto now = std::chrono::steady_clock::now();
    latest_joystick_ = sample;
    hmi_stick_until_ = now + mib::config::joystick_timeout;
    if (hmi_gap_ms_ != 0) {
      if (now - hmi_gap_end_ <= kHmiGapBurstWindow) {
        hmi_gap_burst_++;
      } else {
        report_gap_ms = hmi_gap_ms_;
        report_burst = hmi_gap_burst_;
        hmi_gap_ms_ = 0;
      }
    }
    if (hmi_stick_last_.time_since_epoch().count() != 0 && now - hmi_stick_last_ >= kHmiGapLog) {
      const auto gap_ms = static_cast<uint32_t>(
          std::chrono::duration_cast<std::chrono::milliseconds>(now - hmi_stick_last_).count());
      hmi_gap_ms_ = gap_ms;
      hmi_gap_end_ = now;
      hmi_gap_burst_ = 0;
      hmi_stick_gaps_++;
      if (gap_ms > hmi_stick_gap_max_ms_.load()) {
        hmi_stick_gap_max_ms_ = gap_ms;
      }
    }
    hmi_stick_last_ = now;
  }
  if (report_gap_ms != 0) {
    logger_.warn("HMI stick: no sample handled for {} ms (one is due every 33 ms), then {} in "
                 "the next {} ms (about 3 is the stream's rate; more were waiting here)",
                 report_gap_ms, report_burst, kHmiGapBurstWindow.count());
  }

  logger_.debug("Joystick x={} y={} twist={} buttons={}", sample.x, sample.y, sample.twist,
                static_cast<uint32_t>(sample.buttons));

  {
    // The control panel's stick, while it is live, drives instead of the HMI's.
    std::lock_guard<std::mutex> lock(joystick_mutex_);
    if (std::chrono::steady_clock::now() < panel_stick_until_) {
      return;
    }
  }
  apply_stick(sample);
}

void MibSystem::apply_stick(const rammp::XYTwist &sample) {
  switch (state_.load()) {
  case SystemState::DRIVE_ENABLED:
    // y is linear velocity. x becomes angular velocity with its sign flipped: XYTwist
    // defines x as positive to the right, and the drive maths follows REP 103, where
    // positive angular is counter-clockwise (a left turn). This is the only place the
    // stick frame is converted to the base frame. If the chair turns the wrong way, the
    // cause is on the chair (the HMI's "Stick left/right" mirror, which must stay off, a
    // swapped drive board, or the wheel invert flags), not this sign. See #59.
    if (drive_boards_ready()) {
      drive_controller_.set_target(sample.y, -sample.x);
    } else {
      drive_controller_.stop();
    }
    break;
  case SystemState::AUTONOMOUS:
    // Touching the joystick ends autonomy and hands control back to the joystick.
    if (joystick_touched(sample)) {
      leave_autonomy("joystick touched in AUTONOMOUS");
    }
    break;
  case SystemState::SHARED:
    // The joystick commands nothing in shared mode, even when touched. Drive input
    // comes from the Jetson through handle_autonomy_setpoint().
    break;
  case SystemState::PUSH_ASSIST:
    // Left blank until the HMI passes the stick through in PUSH_ASSIST;
    // then a stick touch ends it (rammp-rtps#24), as in AUTONOMOUS above.
    break;
  case SystemState::CALIBRATE:
    // The joystick is ignored while calibrating.
    break;
  case SystemState::INIT:
  case SystemState::IDLE:
  case SystemState::ESTOP:
  case SystemState::ERROR:
    drive_controller_.stop();
    break;
  }
}

bool MibSystem::enter_autonomy(SystemState autonomy_state, const char *name) {
  {
    // A lapse deadline left over from the last autonomy session would fire at once.
    std::lock_guard<std::mutex> lock(twist_mutex_);
    twist_until_ = {};
    drive_controller_.stop();
  }
  state_.store(autonomy_state);
  logger_.info("Entering {} - placeholder", name);
  return true;
}

void MibSystem::leave_autonomy(const char *reason) {
  {
    std::lock_guard<std::mutex> lock(twist_mutex_);
    drive_controller_.stop();
    state_.store(SystemState::IDLE);
  }
  logger_.info("Autonomy ended ({}) - back to IDLE", reason);
  // Take the base from the Jetson: it sees owned=false and a generation bump in
  // control_status. Outside twist_mutex_, which on_arbiter_halt() takes.
  arbiter_.revoke();
  publish_control_status();
}

void MibSystem::on_arbiter_halt(mib::HaltReason reason) {
  // Runs on whichever task changed ownership, sometimes under the Arbiter's mutex: stop,
  // settle the state, and never call back into arbiter_ (arbiter.hpp's rules).
  std::lock_guard<std::mutex> lock(twist_mutex_);
  drive_controller_.stop();
  switch (reason) {
  case mib::HaltReason::OWNERSHIP_REVOKED: {
    // Nobody holds the base now: the Jetson released it, or an operator revoked it. An
    // autonomy state has nothing left to drive it, so back to IDLE, as a stick touch
    // does. leave_autonomy() moves the state before it revokes, and sees no change here.
    // The stick's own states carry no token and are not the Arbiter's: untouched.
    auto state = state_.load();
    if (state == SystemState::AUTONOMOUS || state == SystemState::SHARED) {
      state_.store(SystemState::IDLE);
      logger_.warn("Base ownership revoked in autonomy - back to IDLE");
    }
    break;
  }
  case mib::HaltReason::OWNERSHIP_SEIZED:
    // Another client took the base; the chair has stopped and the state stays, so the
    // new owner's setpoints drive it.
    break;
  case mib::HaltReason::EMERGENCY_STOP:
    // enter_estop() moved the state before latching the Arbiter.
    break;
  }
}

void MibSystem::publish_control_status() {
  if (arbitration_server_) {
    arbitration_server_->publish_status_if_changed();
  }
}

void MibSystem::handle_autonomous_request() {
  enter_autonomy(SystemState::AUTONOMOUS, "AUTONOMOUS");
}

void MibSystem::handle_autonomous_stop() {
  if (state_.load() != SystemState::AUTONOMOUS) {
    logger_.warn("Ignoring autonomous stop outside AUTONOMOUS state");
    return;
  }
  leave_autonomy("AutonomousStop");
}

void MibSystem::handle_shared_request() { enter_autonomy(SystemState::SHARED, "SHARED"); }

void MibSystem::handle_shared_stop() {
  if (state_.load() != SystemState::SHARED) {
    logger_.warn("Ignoring shared stop outside SHARED state");
    return;
  }
  leave_autonomy("SharedStop");
}

void MibSystem::handle_autonomy_setpoint(float linear_mps, float angular_radps) {
  // Leaving autonomy takes this lock too, so no setpoint lands after it.
  std::lock_guard<std::mutex> lock(twist_mutex_);
  switch (state_.load()) {
  case SystemState::AUTONOMOUS:
  case SystemState::SHARED: {
    // The Jetson setpoint drives the base in both autonomy states.
    if (!std::isfinite(linear_mps) || !std::isfinite(angular_radps)) {
      logger_.warn("Dropping non-finite twist setpoint");
      break;
    }
    // The same rule as the stick: never one wheel on its own.
    if (drive_boards_ready()) {
      drive_controller_.set_velocity(linear_mps, angular_radps);
    } else {
      drive_controller_.stop();
    }
    twist_until_ = std::chrono::steady_clock::now() + mib::config::twist_setpoint_timeout;
    break;
  }
  default:
    break;
  }
}

void MibSystem::stop_if_twist_lapsed() {
  std::lock_guard<std::mutex> lock(twist_mutex_);
  if (twist_until_.time_since_epoch().count() != 0 &&
      std::chrono::steady_clock::now() >= twist_until_) {
    twist_until_ = {};
    drive_controller_.stop();
    logger_.warn("Twist setpoints went quiet: stopping");
  }
}

void MibSystem::leave_push_assist_if_lapsed() {
  std::lock_guard<std::mutex> lock(twist_mutex_);
  if (state_.load() != SystemState::PUSH_ASSIST ||
      std::chrono::steady_clock::now() < twist_until_) {
    return;
  }
  twist_until_ = {};
  drive_controller_.stop();
  state_.store(SystemState::IDLE);
  logger_.warn("Handle forces went quiet: leaving PUSH_ASSIST - back to IDLE");
}

namespace {
using Leg = mib::config::Leg;
constexpr std::array kSeatLegs{Leg::MAIN_LEFT, Leg::MAIN_RIGHT, Leg::REAR_CASTER};

const std::optional<mib::SeatLegMap> &seat_map() {
  constexpr auto &ends = mib::config::seat_count_ends;
  static const auto map = mib::SeatLegMap::create(
      mib::config::seat_geometry, mib::config::seat_leg_calibration, {ends[0].min, ends[0].max},
      {ends[1].min, ends[1].max}, {ends[2].min, ends[2].max});
  return map;
}
} // namespace

bool MibSystem::seat_motion_allowed() const {
  return state_.load() == SystemState::IDLE && !latch_.is_active() && !ota_active_.load();
}

bool MibSystem::legs_idle_for_elevation() {
  if (!leg_task_ready_)
    return false;
  for (const auto &row : mib::config::actuators) {
    auto &leg = mib_.actuator(row.leg);
    if (leg.moving() || leg.calibration_mode())
      return false;
  }
  for (auto id : kSeatLegs) {
    const auto &leg = mib_.actuator(id);
    const auto limits = leg.range();
    const auto &profile = leg.config().profile;
    if (!leg.ready() || limits.min >= limits.max || !profile.velocity || !profile.acceleration)
      return false;
  }
  return true;
}

std::optional<std::array<mib::SeatAxisProfile, 3>>
MibSystem::elevation_profile(const std::array<int32_t, 3> &from, const std::array<int32_t, 3> &to) {
  std::array<mib::SeatAxisTravel, 3> travel{};
  for (size_t i = 0; i < travel.size(); ++i) {
    const auto &leg = mib_.actuator(kSeatLegs[i]);
    const auto range = leg.range();
    const auto &config = leg.config();
    travel[i] = {from[i],
                 to[i],
                 range.min,
                 range.max,
                 config.tolerance,
                 config.profile.velocity,
                 config.profile.acceleration};
  }
  return mib::seat_group_profile(travel);
}

std::optional<mib::SeatPose>
MibSystem::measured_seat(std::array<int32_t, 3> *counts,
                         std::chrono::steady_clock::time_point *oldest) {
  // The three-leg model assumes the carriages stay at their verified zero.
  if (!leg_task_ready_ || !mib::config::seat_carriages_fixed_at_zero ||
      mib::config::actuator_config(Leg::LEFT_CARRIAGE).commissioned ||
      mib::config::actuator_config(Leg::RIGHT_CARRIAGE).commissioned || !seat_map())
    return std::nullopt;
  std::array<int32_t, 3> samples{};
  auto oldest_sample = std::chrono::steady_clock::time_point::max();
  // One idle encoder per refresh. Allow one slot of scheduling slack.
  constexpr auto max_age = mib::config::leg_position_refresh * (mib::config::leg_count + 1);
  for (size_t i = 0; i < samples.size(); ++i) {
    auto &leg = mib_.actuator(kSeatLegs[i]);
    const auto sample = leg.fresh_position(max_age);
    if (!sample)
      return std::nullopt;
    samples[i] = sample->counts;
    oldest_sample = std::min(oldest_sample, sample->acquired);
  }
  const auto pose = seat_map()->pose_at({samples[0], samples[1], samples[2]}, 0.0f);
  if (!pose || !std::isfinite(pose->elevation_mm) || !std::isfinite(pose->pitch_deg) ||
      !std::isfinite(pose->roll_deg))
    return std::nullopt;
  if (std::chrono::steady_clock::now() - oldest_sample > max_age)
    return std::nullopt;
  if (counts)
    *counts = samples;
  if (oldest)
    *oldest = oldest_sample;
  return pose;
}

bool MibSystem::fresh_seat_counts(std::array<int32_t, 3> *counts) {
  if (!leg_task_ready_)
    return false;
  constexpr auto max_age = mib::config::leg_position_refresh * (mib::config::leg_count + 1);
  for (size_t i = 0; i < kSeatLegs.size(); ++i) {
    const auto sample = mib_.actuator(kSeatLegs[i]).fresh_position(max_age);
    if (!sample)
      return false;
    (*counts)[i] = sample->counts;
  }
  return true;
}

bool MibSystem::request_seat_counts(const mib::SeatLegCounts &target, std::string *reason) {
  auto refuse = [&](const char *why) {
    if (reason)
      *reason = why;
    logger_.warn("Seat counts request refused: {}", why);
    return false;
  };
  if (!seat_motion_allowed())
    return refuse("seat requires IDLE, clear e-stop and no OTA");
  // The three-leg group assumes the carriages hold still.
  if (mib::config::actuator_config(Leg::LEFT_CARRIAGE).commissioned ||
      mib::config::actuator_config(Leg::RIGHT_CARRIAGE).commissioned)
    return refuse("carriages must be uncommissioned for a three-leg group move");
  std::unique_lock lock(leg_command_mutex_, std::try_to_lock);
  if (!lock || elevation_reserved_ || !legs_idle_for_elevation())
    return refuse("legs unavailable or busy");
  std::array<int32_t, 3> from{};
  if (!fresh_seat_counts(&from))
    return refuse("needs fresh ML/MR/RC feedback");
  if (!elevation_profile(from, {target.main_left, target.main_right, target.rear_caster}))
    return refuse("seat travel exceeds installed limits");
  elevation_request_ = target;
  elevation_outcome_ = mib::Actuator::Outcome::MOVING;
  elevation_reserved_ = true;
  return true;
}

rammp::SeatState MibSystem::measured_seat_state(bool *valid, bool *ready) {
  const auto pose = measured_seat();
  if (valid)
    *valid = pose.has_value();
  if (ready)
    *ready = pose && seat_motion_allowed() && !elevation_reserved_ && legs_idle_for_elevation();
  if (!pose) {
    constexpr float missing = std::numeric_limits<float>::quiet_NaN();
    return {missing, missing, missing, missing};
  }
  return {pose->pitch_deg, pose->roll_deg, pose->elevation_mm, pose->translation_mm};
}

bool MibSystem::handle_seat_control_command(const rammp::SeatCommand &command,
                                            std::string *reason) {
  auto refuse = [&](const char *why) {
    if (reason)
      *reason = why;
    logger_.warn("Seat request refused: {}", why);
    return false;
  };
  if (!seat_motion_allowed())
    return refuse("seat requires IDLE, clear e-stop and no OTA");
  if (!std::isfinite(command.target))
    return refuse("non-finite seat target");
  if (command.axis != rammp::SeatAxis::ELEVATION) {
    switch (command.axis) {
    case rammp::SeatAxis::FRONT_BACK_TILT:
    case rammp::SeatAxis::LATERAL_TILT:
    case rammp::SeatAxis::TRANSLATION:
      drive_controller_.set_seat_target(static_cast<uint8_t>(command.axis), command.target);
      return true;
    default:
      return refuse("unknown seat axis");
    }
  }
  if (command.target < mib::config::seat_min_elevation_mm ||
      command.target > mib::config::seat_max_elevation_mm)
    return refuse("elevation outside the surveyed range");
  std::unique_lock lock(leg_command_mutex_, std::try_to_lock);
  if (!lock || elevation_reserved_ || !legs_idle_for_elevation())
    return refuse("legs unavailable or busy");
  std::array<int32_t, 3> from{};
  if (!measured_seat(&from))
    return refuse("seat needs verified calibration and fresh ML/MR/RC feedback");
  const auto target = seat_map()->counts_for({.elevation_mm = command.target});
  if (!target)
    return refuse("height unreachable with seat level");
  if (!elevation_profile(from, {target->main_left, target->main_right, target->rear_caster}))
    return refuse("seat travel exceeds installed limits");
  elevation_request_ = *target;
  elevation_outcome_ = mib::Actuator::Outcome::MOVING;
  elevation_reserved_ = true;
  return true;
}

// The leg task owns group startup and rollback. No actuator is polled between
// individual starts, so a refused start cannot release a partial group to run.
void MibSystem::stop_elevation() {
  elevation_request_.reset();
  bool stopped = true;
  for (size_t i = 0; i < kSeatLegs.size(); ++i) {
    if (!elevation_started_[i])
      continue;
    if (mib_.actuator(kSeatLegs[i]).stop())
      elevation_started_[i] = false;
    else
      stopped = false;
  }
  if (stopped) elevation_outcome_ = mib::Actuator::Outcome::STOPPED;
  elevation_stopping_ = !stopped;
  elevation_reserved_ = !stopped;
}

void MibSystem::step_elevation() {
  if (!elevation_reserved_)
    return;
  std::lock_guard<std::mutex> lock(leg_command_mutex_);
  std::array<int32_t, 3> from{};
  if (elevation_stopping_ || !seat_motion_allowed() || !fresh_seat_counts(&from)) {
    stop_elevation();
    return;
  }
  if (elevation_request_) {
    const auto target = *elevation_request_;
    elevation_request_.reset();
    const std::array to{target.main_left, target.main_right, target.rear_caster};
    if (!legs_idle_for_elevation()) {
      stop_elevation();
      return;
    }
    // Fresh, stationary samples for planning, before any drive can enable.
    for (auto id : kSeatLegs) {
      int32_t median, spread;
      auto &leg = mib_.actuator(id);
      if (!seat_motion_allowed() || !leg.read_position_median(median, spread) ||
          spread > leg.config().max_start_spread) {
        stop_elevation();
        return;
      }
    }
    const auto plan = fresh_seat_counts(&from) ? elevation_profile(from, to) : std::nullopt;
    if (!plan) {
      stop_elevation();
      return;
    }
    for (size_t i = 0; i < to.size(); ++i) {
      const auto profile = (*plan)[i];
      if (!profile.velocity)
        continue;
      auto &leg = mib_.actuator(kSeatLegs[i]);
      if (!seat_motion_allowed() ||
          !leg.move_absolute(to[i], {profile.velocity, profile.acceleration})) {
        stop_elevation();
        return;
      }
      elevation_started_[i] = true;
    }
    elevation_deadline_ = std::chrono::steady_clock::now() + 30s;
  }
  if (std::chrono::steady_clock::now() >= elevation_deadline_) {
    stop_elevation();
    return;
  }
  bool complete = true;
  for (size_t i = 0; i < kSeatLegs.size(); ++i) {
    if (!elevation_started_[i])
      continue;
    auto &leg = mib_.actuator(kSeatLegs[i]);
    if (!seat_motion_allowed() || !leg.poll()) {
      stop_elevation();
      return;
    }
    const auto outcome = leg.move_result().outcome;
    if (outcome == mib::Actuator::Outcome::MOVING)
      complete = false;
    else if (outcome != mib::Actuator::Outcome::ARRIVED) {
      stop_elevation();
      return;
    }
  }
  if (complete) {
    elevation_outcome_ = mib::Actuator::Outcome::ARRIVED;
    elevation_started_.fill(false);
    elevation_reserved_ = false;
  } else if (!seat_motion_allowed()) {
    stop_elevation();
  }
}

bool MibSystem::handle_drive_command(const rammp::DriveCommand &command) {
  const auto current_state = state_.load();
  if (drive_enable_requested(command)) {
    // In DRIVE_ENABLED this is profile_change_requested(): same request, profile only.
    if (current_state != SystemState::IDLE && current_state != SystemState::DRIVE_ENABLED) {
      logger_.warn("Ignoring drive enable command outside IDLE state");
      return false;
    }
    if (any_override_active()) {
      logger_.warn("Ignoring drive enable while the control panel overrides a motor");
      return false;
    }
    if (ota_active_.load()) {
      logger_.warn("Ignoring drive enable during a firmware update");
      return false;
    }
    if (!drive_controller_.update_drive_profile(command.profile)) {
      logger_.error("Failed to update drive profile");
      return false;
    }
    drive_profile_.store(command.profile);
    if (current_state == SystemState::IDLE) {
      state_.store(SystemState::DRIVE_ENABLED);
      logger_.info("Drive enabled with profile={}", static_cast<uint8_t>(command.profile));
    } else {
      logger_.info("Drive profile updated to {}", static_cast<uint8_t>(command.profile));
    }
  } else if (drive_disable_requested(command)) {
    if (current_state != SystemState::IDLE && current_state != SystemState::DRIVE_ENABLED &&
        current_state != SystemState::AUTONOMOUS && current_state != SystemState::SHARED &&
        current_state != SystemState::PUSH_ASSIST) {
      logger_.warn("Ignoring drive disable command outside an operational state");
      return false;
    }
    if (command.push_assist) {
      if (current_state == SystemState::PUSH_ASSIST) {
        return true; // a repeat: MibStatus already answers it
      }
      if (any_override_active()) {
        logger_.warn("Ignoring push assist request while the control panel overrides a motor");
        return false;
      }
      if (ota_active_.load()) {
        logger_.warn("Ignoring push assist request during a firmware update");
        return false;
      }

      if (!drive_controller_.update_drive_profile(rammp::DriveProfile::NORMAL)) {
        logger_.error("Failed to update drive profile");
        return false;
      }
      drive_profile_.store(rammp::DriveProfile::NORMAL);
    } else if (current_state == SystemState::IDLE) {
      return true; // already stopped
    }
    {
      std::lock_guard<std::mutex> lock(twist_mutex_);
      // Push assist starts its deadline here, so a board that never answers also ends it.
      twist_until_ = command.push_assist
                         ? std::chrono::steady_clock::now() + mib::config::twist_setpoint_timeout
                         : std::chrono::steady_clock::time_point{};
      drive_controller_.stop();
      state_.store(command.push_assist ? SystemState::PUSH_ASSIST : SystemState::IDLE);
    }
    logger_.info(command.push_assist ? "Entering PUSH_ASSIST" : "Drive disabled");
    // Ending autonomy takes the base from the Jetson, as leave_autonomy() does. After the
    // state change, so the halt finds nothing left to drop to IDLE.
    if (current_state == SystemState::AUTONOMOUS || current_state == SystemState::SHARED) {
      arbiter_.revoke();
      publish_control_status();
    }

  } else if (autonomy_requested(command)) {
    // The Jetson's request (rammp-rtps#18): AUTONOMOUS or SHARED from IDLE or DRIVE_ENABLED,
    // driving with the profile it asked for. enter_autonomy() stops the drive first.
    if (current_state != SystemState::IDLE && current_state != SystemState::DRIVE_ENABLED &&
        current_state != SystemState::PUSH_ASSIST) {
      logger_.warn("Ignoring autonomy request outside IDLE or DRIVE_ENABLED or PUSH_ASSIST");
      return false;
    }
    if (any_override_active()) {
      logger_.warn("Ignoring autonomy request while the control panel overrides a motor");
      return false;
    }
    if (ota_active_.load()) {
      logger_.warn("Ignoring autonomy request during a firmware update");
      return false;
    }
    if (!drive_controller_.update_drive_profile(command.profile)) {
      logger_.error("Failed to update drive profile");
      return false;
    }
    drive_profile_.store(command.profile);
    if (command.request == rammp::DriveRequest::AUTONOMOUS) {
      return enter_autonomy(SystemState::AUTONOMOUS, "AUTONOMOUS");
    }
    return enter_autonomy(SystemState::SHARED, "SHARED");
  } else {
    logger_.warn("Ignoring unknown drive request {}", static_cast<uint8_t>(command.request));
    return false;
  }
  return true;
}

void MibSystem::handle_motor_state(size_t index, const rammp::MotorState &state) {
  bool changed = false;
  auto wheel_step = mib::WheelAngleFilter::Step::TRACKED;
  {
    std::lock_guard<std::mutex> lock(motor_state_mutex_);
    const rammp::MotorState &previous = motor_states_[index];
    const bool first_report = motor_state_times_[index] == std::chrono::steady_clock::time_point{};
    changed =
        first_report || state.state != previous.state || state.fault_code != previous.fault_code;
    const rammp::AxisId id = rammp::kAxes[index].id;
    if (id == rammp::AxisId::DRIVE_LEFT || id == rammp::AxisId::DRIVE_RIGHT) {
      auto &wheel = id == rammp::AxisId::DRIVE_LEFT ? left_wheel_angle_ : right_wheel_angle_;
      wheel_step = wheel.update(state.uptime_ms, state.position, state.velocity);
      // A board counts its shaft angle from boot, so a first report or a reboot restarts
      // the angle. A gap or a diverged filter only moves it to the hall angle, which the
      // odometry integrates as motion.
      if (wheel_step == mib::WheelAngleFilter::Step::STARTED ||
          wheel_step == mib::WheelAngleFilter::Step::RESTARTED) {
        odometry_resync_ = true;
      }
      drive_state_updated_ = true;
    }
    motor_states_[index] = state;
    motor_state_times_[index] = std::chrono::steady_clock::now();
    // The 2 Hz drive status prints and resets these: the boards publish at 50 Hz, so a
    // current spike between two status lines would otherwise never reach the log.
    motor_peak_iq_[index] = std::max(motor_peak_iq_[index], std::fabs(state.iq));
    // A board that turns or pushes draws on the battery: its voltage reads low until it has
    // rested (battery_rest_after).
    if (std::fabs(state.velocity) > mib::config::battery_load_velocity_radps ||
        std::fabs(state.iq) > mib::config::battery_load_current_a) {
      battery_load_seen_.store(motor_state_times_[index].time_since_epoch().count());
    }
  }
  // Every board state or fault change, so a trip is in the log next to the drive status
  // lines that led up to it.
  if (changed) {
    const std::string line = fmt::format(
        "Motor {} state={} fault={} iq={:.1f} A vel={:.2f} rad/s vbus={:.1f} V drv=0x{:04x} "
        "fw={}.{}.{}",
        rammp::kAxes[index].segment, mib::board_state_name(state.state),
        mib::fault_name(state.fault_code), state.iq, state.velocity, state.vbus, state.drv_status,
        state.fw_version >> 24, (state.fw_version >> 16) & 0xFF, state.fw_version & 0xFFFF);
    if (state.fault_code == rammp::FaultCode::NONE) {
      logger_.info("{}", line);
    } else {
      logger_.warn("{}", line);
    }
  }
  // Rare, and the only time the odometry pose can jump.
  if (const char *reason = wheel_reset_reason(wheel_step)) {
    logger_.warn("Motor {} odometry angle {}", rammp::kAxes[index].segment, reason);
  }
}

bool MibSystem::update_rest_mode(bool at_rest, float fastest_wheel_radps,
                                 const std::array<float, 2> &positions) {
  const RestMode before = rest_mode_;
  float travel = 0.0f;
  if (!at_rest) {
    rest_mode_ = RestMode::DRIVING;
    rest_ticks_ = 0;
  } else if (rest_mode_ == RestMode::DRIVING) {
    // Still slowing under power, but not long enough for the boards' hold to start rocking.
    if (fastest_wheel_radps < mib::config::drive_coast_enter_radps ||
        ++rest_ticks_ >= mib::config::drive_coast_enter_ticks) {
      rest_mode_ = RestMode::COASTING;
      coast_start_positions_ = positions;
    }
  } else if (rest_mode_ == RestMode::COASTING) {
    travel = std::max(std::fabs(positions[0] - coast_start_positions_[0]),
                      std::fabs(positions[1] - coast_start_positions_[1]));
    if (travel > mib::config::drive_roll_guard_travel_rad) {
      rest_mode_ = RestMode::HOLDING;
    }
  }
  if (rest_mode_ != before) {
    if (rest_mode_ == RestMode::HOLDING) {
      logger_.warn("Roll guard: a wheel rolled {:.2f} rad while coasting; holding until the "
                   "stick moves",
                   travel);
    } else {
      logger_.info("Drive at rest: {} (fastest wheel {:.2f} rad/s)",
                   rest_mode_ == RestMode::COASTING ? "coasting" : "driving", fastest_wheel_radps);
    }
  }
  return rest_mode_ == RestMode::COASTING;
}

std::string MibSystem::drive_boards_summary() const {
  const auto now = std::chrono::steady_clock::now();
  std::string out;
  std::lock_guard<std::mutex> lock(motor_state_mutex_);
  for (size_t i = 0; i < rammp::kAxisCount; i++) {
    const rammp::AxisId id = rammp::kAxes[i].id;
    if (id != rammp::AxisId::DRIVE_LEFT && id != rammp::AxisId::DRIVE_RIGHT) {
      continue;
    }
    const bool fresh = motor_state_times_[i] != std::chrono::steady_clock::time_point{} &&
                       now - motor_state_times_[i] < mib::config::motor_state_timeout;
    out += fmt::format("{}{} {}", out.empty() ? "" : ", ", rammp::kAxes[i].segment,
                       !fresh ? "silent"
                              : (motor_states_[i].state == rammp::BoardState::FAULT
                                     ? mib::fault_name(motor_states_[i].fault_code)
                                     : "ok"));
  }
  return out;
}

bool MibSystem::drive_boards_ready() const {
  if (!mib::config::drive_requires_both_boards) {
    return true;
  }
  const auto now = std::chrono::steady_clock::now();
  std::lock_guard<std::mutex> lock(motor_state_mutex_);
  for (size_t i = 0; i < rammp::kAxisCount; i++) {
    const rammp::AxisId id = rammp::kAxes[i].id;
    if (id != rammp::AxisId::DRIVE_LEFT && id != rammp::AxisId::DRIVE_RIGHT) {
      continue;
    }
    const bool fresh = motor_state_times_[i] != std::chrono::steady_clock::time_point{} &&
                       now - motor_state_times_[i] < mib::config::motor_state_timeout;
    if (!fresh || motor_states_[i].state == rammp::BoardState::FAULT) {
      return false;
    }
  }
  return true;
}

void MibSystem::handle_motor_jog(const rammp::MotorJog &jog) {
  if (jog.axis_id >= rammp::kAxisCount) {
    logger_.warn("Ignoring motor jog for unknown axis {}", jog.axis_id);
    return;
  }
  std::lock_guard<std::mutex> lock(jog_mutex_);
  latest_jog_ = jog;
  latest_jog_time_ = std::chrono::steady_clock::now();
}

void MibSystem::publish_system_state() {
  rammp::MibStatus status{};
  status.active_profile = drive_profile_.load();
  const auto current_state = state_.load();
  switch (current_state) {
  case SystemState::INIT:
  case SystemState::CALIBRATE: // TODO: Handle calibration state separately if needed.
    status.system_state = rammp::MibSystemState::INITIALIZING;
    break;
  case SystemState::IDLE:
    status.system_state = rammp::MibSystemState::IDLE;
    break;
  case SystemState::DRIVE_ENABLED:
    status.system_state = rammp::MibSystemState::ENABLED;
    break;
  case SystemState::AUTONOMOUS:
    status.system_state = rammp::MibSystemState::AUTONOMOUS;
    break;
  case SystemState::SHARED:
    status.system_state = rammp::MibSystemState::SHARED;
    break;
  case SystemState::PUSH_ASSIST:
    status.system_state = rammp::MibSystemState::PUSH_ASSIST;
    break;
  case SystemState::ESTOP:
    status.system_state = rammp::MibSystemState::ESTOP;
    // The latch's cause, e.g. "hmi: engage" or "hmi: silent (deadman)". The joystick
    // shows its own e-stop banner instead; this is for the Jetson and the logs.
    status.error_message = std::string("E-stop: ") + latch_.status().cause;
    break;
  case SystemState::ERROR:
    status.system_state = rammp::MibSystemState::ERROR;
    status.error_message = "MIB system error";
    break;
  }

  status.current_seat_state = measured_seat_state();

  // Speed is the average of the commanded wheel speeds, matching what
  // publish_motor_commands() sends: zero unless the chair is driving.
  if (current_state == SystemState::DRIVE_ENABLED || current_state == SystemState::AUTONOMOUS ||
      current_state == SystemState::SHARED || current_state == SystemState::PUSH_ASSIST) {
    const auto wheel_speeds = drive_controller_.wheel_speeds();
    const auto &drive = mib::config::differential_drive;
    // wheel_speeds() carries each motor's mounting inversion; undo it so both
    // wheels are positive when the chassis moves forward.
    const float left_rpm = drive.invert_left ? -wheel_speeds.left_rpm : wheel_speeds.left_rpm;
    const float right_rpm = drive.invert_right ? -wheel_speeds.right_rpm : wheel_speeds.right_rpm;
    const float rpm_to_mps = 3.14159265358979323846f * drive.wheel_diameter_m / 60.0f;
    // Ground speed has no direction; the joystick shows 0.0 for negative values.
    status.speed = std::fabs((left_rpm + right_rpm) / 2.0f * rpm_to_mps);
  }

  // UTC and the local offset; 0 until SNTP has set the clock, which the joystick reads as
  // "time not known" rather than 1970.
  if (mib_.time_synced()) {
    const time_t now = std::time(nullptr);
    status.epoch_s = static_cast<int64_t>(now);
    status.utc_offset_min = utc_offset_minutes(now);
  }

  status.seq = ++status_sequence_;
  if (!status_publisher_->publish(status)) {
    logger_.warn("Failed to publish MIB status");
  }
}

void MibSystem::publish_seat_state() { logger_.debug("Publishing seat state - placeholder"); }

void MibSystem::log_drive_status() {
  rammp::XYTwist joystick{};
  {
    std::lock_guard<std::mutex> lock(joystick_mutex_);
    joystick = latest_joystick_;
  }

  const auto current_state = state_.load();
  const char *state_name = "UNKNOWN";
  switch (current_state) {
  case SystemState::INIT:
    state_name = "INIT";
    break;
  case SystemState::IDLE:
    state_name = "IDLE";
    break;
  case SystemState::CALIBRATE:
    state_name = "CALIBRATE";
    break;
  case SystemState::DRIVE_ENABLED:
    state_name = "DRIVE_ENABLED";
    break;
  case SystemState::AUTONOMOUS:
    state_name = "AUTONOMOUS";
    break;
  case SystemState::SHARED:
    state_name = "SHARED";
    break;
  case SystemState::PUSH_ASSIST:
    state_name = "PUSH_ASSIST";
    break;
  case SystemState::ESTOP:
    state_name = "ESTOP";
    break;
  case SystemState::ERROR:
    state_name = "ERROR";
    break;
  }

  float left_rad_per_second = 0.0f;
  float right_rad_per_second = 0.0f;
  if (current_state == SystemState::DRIVE_ENABLED || current_state == SystemState::AUTONOMOUS ||
      current_state == SystemState::SHARED || current_state == SystemState::PUSH_ASSIST) {
    const auto wheel_speeds = drive_controller_.wheel_speeds();
    constexpr float kRpmToRadPerSecond = 2.0f * 3.14159265358979323846f / 60.0f;
    left_rad_per_second = wheel_speeds.left_rpm * kRpmToRadPerSecond;
    right_rad_per_second = wheel_speeds.right_rpm * kRpmToRadPerSecond;
  }

  // What the drive boards report back: measured wheel speed and the largest |iq| since
  // the last status line. "none" means no MotorState has arrived from that board.
  std::string measured;
  {
    std::lock_guard<std::mutex> lock(motor_state_mutex_);
    for (size_t i = 0; i < rammp::kAxisCount; i++) {
      const rammp::AxisId id = rammp::kAxes[i].id;
      if (id != rammp::AxisId::DRIVE_LEFT && id != rammp::AxisId::DRIVE_RIGHT) {
        continue;
      }
      if (motor_state_times_[i] == std::chrono::steady_clock::time_point{}) {
        measured += fmt::format(" {}=none", rammp::kAxes[i].segment);
      } else {
        const rammp::MotorState &m = motor_states_[i];
        measured += fmt::format(" {}={:.2f} rad/s iq_peak={:.1f} A {}", rammp::kAxes[i].segment,
                                m.velocity, motor_peak_iq_[i], mib::fault_name(m.fault_code));
      }
      motor_peak_iq_[i] = 0.0f;
    }
  }

  logger_.info("Drive status: state={} joystick x={} y={} twist={} motor left={} rad/s right={} "
               "rad/s measured{}",
               state_name, joystick.x, joystick.y, joystick.twist, left_rad_per_second,
               right_rad_per_second, measured);
}

void MibSystem::start_leg_task() {
  if (!mib_.init_actuators()) {
    logger_.warn("Leg actuators unavailable: the CAN bus did not come up");
    return;
  }
  {
    std::lock_guard<std::mutex> lock(battery_mutex_);
    battery_readings_.assign(mib_.controller_count(), BatteryReading{});
  }
  leg_task_ = std::make_unique<espp::Task>(espp::Task::Config{
      .callback = [this](std::mutex &mutex, std::condition_variable &condition_variable) -> bool {
        run_leg_step();
        // Fixed-period schedule (Actuator's class comment): deadline += period. espp::Task
        // copies the callback every iteration, so the deadline lives in a member.
        const auto now = std::chrono::steady_clock::now();
        leg_next_wake_ += mib::Actuator::kTickPeriod;
        if (leg_next_wake_ < now) {
          leg_next_wake_ = now; // overran: restart the schedule instead of bursting
        }
        std::unique_lock<std::mutex> lock(mutex);
        condition_variable.wait_until(lock, leg_next_wake_);
        return false;
      },
      // Above the motor command task: the set-point handshake holds each level one tick.
      .task_config = {.name = "MIB legs", .stack_size_bytes = 6 * 1024, .priority = 5},
  });
  leg_next_wake_ = std::chrono::steady_clock::now();
  leg_task_->start();
  leg_task_ready_ = true;
}

void MibSystem::run_leg_step() {
  // Legs move only in IDLE with the e-stop clear, and not during a firmware update. The latch is
  // read here, not through the state (the state task sees it up to one state_task_interval later),
  // so an e-stop stops a leg within one tick. Stopping is disabling voltage: the EHAs cannot be
  // back-driven, and the streamed target ends with the move, so nothing resumes when the drive is
  // enabled.
  const bool group_tick = elevation_reserved_.load();
  if (group_tick) step_elevation();
  const bool may_move = seat_motion_allowed();
  if (!may_move) {
    for (size_t i = 0; i < mib::config::leg_count; i++) {
      auto &actuator = mib_.actuator(static_cast<mib::config::Leg>(i));
      if (actuator.moving()) {
        const bool stopped = actuator.stop();
        logger_.warn("{}: stopped, legs move only in IDLE with the e-stop clear{}", actuator.name(),
                     stopped ? "" : " (the stop was not acknowledged)");
      }
    }
  }
  if (!group_tick) mib_.poll_actuators();
  mib_.save_actuator_positions();

  // One idle leg's encoder at a time, for the status JSON (a moving leg's ticks read it).
  const auto now = std::chrono::steady_clock::now();
  if (now - leg_last_refresh_ >= mib::config::leg_position_refresh) {
    leg_last_refresh_ = now;
    auto &actuator = mib_.actuator(static_cast<mib::config::Leg>(leg_refresh_index_));
    leg_refresh_index_ = (leg_refresh_index_ + 1) % mib::config::leg_count;
    if (!actuator.moving()) {
      int32_t counts = 0;
      actuator.read_position(counts); // an SDO upload; skipped while the node is offline
    }
  }

  read_battery();
}

void MibSystem::read_battery() {
  const auto now = std::chrono::steady_clock::now();
  const size_t controllers = mib_.controller_count();
  if (controllers == 0 || now - battery_last_read_ < mib::config::battery_read_interval) {
    return;
  }
  // Not while a leg moves: a silent controller holds this task for can_sdo_timeout, two of
  // the move's ticks. Its voltage also sags under the move.
  for (size_t i = 0; i < mib::config::leg_count; i++) {
    if (mib_.actuator(static_cast<mib::config::Leg>(i)).moving()) {
      battery_load_seen_.store(now.time_since_epoch().count());
      return;
    }
  }
  battery_last_read_ = now;
  const size_t index = battery_read_index_;
  battery_read_index_ = (battery_read_index_ + 1) % controllers;
  {
    // A controller that did not answer is left alone for battery_retry_after: each try holds
    // this task for can_sdo_timeout and CanopenClient logs the timeout.
    std::lock_guard<std::mutex> lock(battery_mutex_);
    const auto failed_at = battery_readings_[index].failed_at;
    if (failed_at != std::chrono::steady_clock::time_point{} &&
        now - failed_at < mib::config::battery_retry_after) {
      return;
    }
  }

  uint8_t node_id = 0;
  float volts = 0.0f;
  const bool ok = mib_.read_main_battery_voltage(index, node_id, volts);
  bool was_answering;
  bool was_tried;
  float logged_percent = -1.0f;
  float logged_volts = 0.0f;
  bool logged_rested = false;
  {
    std::lock_guard<std::mutex> lock(battery_mutex_);
    auto &reading = battery_readings_[index];
    was_answering = reading.answering;
    was_tried = reading.tried;
    reading.answering = ok;
    reading.tried = true;
    if (ok) {
      reading.volts = volts;
      reading.stamp = ros_time_now();
      reading.read_at = now;
      reading.failed_at = {};
    } else {
      reading.failed_at = now;
    }
    // The gauge takes what is published, the lowest fresh reading, once per read: at rest
    // when nothing has drawn current for battery_rest_after.
    if (const auto *lowest = lowest_fresh_battery_reading(now); lowest != nullptr) {
      const std::chrono::steady_clock::time_point load_seen{
          std::chrono::steady_clock::duration{battery_load_seen_.load()}};
      const bool rested = now - load_seen >= mib::config::battery_rest_after;
      battery_gauge_.add(lowest->volts, rested, now);
      if (const auto percent = battery_gauge_.percent(now); percent) {
        logged_percent = *percent;
        logged_volts = battery_gauge_.volts(now).value_or(0.0f);
        logged_rested = battery_gauge_.rested(now);
      }
    }
  }
  // The first estimate, and then each time it has moved 10 points (not at a band edge, so
  // a reading sitting on one does not log every second).
  if (logged_percent >= 0.0f) {
    if (battery_logged_percent_ < 0.0f ||
        std::fabs(logged_percent - battery_logged_percent_) >= 10.0f) {
      battery_logged_percent_ = logged_percent;
      logger_.info("Battery: ~{:.0f} % ({:.1f} V, {})", logged_percent, logged_volts,
                   logged_rested ? "at rest" : "under load");
    }
  }
  if (ok && !was_answering) {
    logger_.info("Battery: MCP266 node {} reads {:.1f} V", node_id, volts);
  } else if (!ok && (was_answering || !was_tried)) {
    logger_.warn("Battery: MCP266 node {} stopped answering the voltage read; retrying in {} s",
                 node_id, mib::config::battery_retry_after.count());
  }
}

const MibSystem::BatteryReading *
MibSystem::lowest_fresh_battery_reading(std::chrono::steady_clock::time_point now) const {
  const BatteryReading *lowest = nullptr;
  // The controllers share the battery; the lowest fresh reading is the conservative one
  // (wiring drop only lowers what a controller sees).
  for (const auto &reading : battery_readings_) {
    if (!reading.answering || now - reading.read_at >= mib::config::battery_stale_after) {
      continue;
    }
    if (lowest == nullptr || reading.volts < lowest->volts) {
      lowest = &reading;
    }
  }
  return lowest;
}

void MibSystem::publish_battery_state() {
  const auto now = std::chrono::steady_clock::now();
  BatteryReading chosen{};
  std::optional<float> percent;
  {
    std::lock_guard<std::mutex> lock(battery_mutex_);
    const BatteryReading *lowest = lowest_fresh_battery_reading(now);
    if (lowest == nullptr) {
      return;
    }
    chosen = *lowest;
    percent = battery_gauge_.percent(now);
  }

  // The voltage is measured; the percentage is the gauge's estimate from the readings at
  // rest; technology and design capacity are the pack's spec (MIBconfig.hpp). Nothing else is
  // known (no current sensing, so no charge, capacity left or charging status):
  // sensor_msgs/BatteryState wants NaN for those floats and UNKNOWN for those enums.
  constexpr float kNotMeasured = std::numeric_limits<float>::quiet_NaN();
  rammp::BatteryState battery{
      .header = {.stamp = chosen.stamp, .frame_id = ""},
      .voltage = chosen.volts,
      .temperature = kNotMeasured,
      .current = kNotMeasured,
      .charge = kNotMeasured,
      .capacity = kNotMeasured,
      .design_capacity = mib::config::battery_design_capacity_ah,
      .percentage = percent ? *percent / 100.0f : kNotMeasured,
      .power_supply_status = rammp::kPowerSupplyStatusUnknown,
      .power_supply_health = rammp::kPowerSupplyHealthUnknown,
      .power_supply_technology = mib::config::battery_technology,
      .present = true,
      .cell_voltage = {},
      .cell_temperature = {},
      .location = "base",
      .serial_number = "",
  };
  if (!battery_publisher_->publish(battery)) {
    logger_.warn("Failed to publish battery state");
  }
}

mib::Actuator *MibSystem::leg_for_command(uint8_t leg, bool needs_motion, const char *what,
                                          std::string &why) {
  if (elevation_reserved_) {
    why = "seat elevation in progress";
    return nullptr;
  }
  if (!leg_task_ready_) {
    why = "leg actuators are not up (CAN)";
    return nullptr;
  }
  if (leg >= mib::config::leg_count) {
    why = "no such leg";
    return nullptr;
  }
  auto &actuator = mib_.actuator(static_cast<mib::config::Leg>(leg));
  if (!actuator.commissioned()) {
    why = fmt::format("{} is not commissioned: the MIB never writes to it", actuator.name());
    return nullptr;
  }
  if (state_.load() != SystemState::IDLE) {
    why = fmt::format("{} only in IDLE", what);
    return nullptr;
  }
  if (needs_motion && latch_.is_active()) {
    why = "e-stop is latched";
    return nullptr;
  }
  if (ota_active_.load()) {
    why = "a firmware update is being written";
    return nullptr;
  }
  return &actuator;
}

bool MibSystem::move_leg(uint8_t leg, int32_t counts, bool relative, std::string &why) {
  std::unique_lock lock(leg_command_mutex_, std::try_to_lock);
  if (!lock) {
    why = "another leg command is in progress";
    return false;
  }
  auto *actuator = leg_for_command(leg, true, "legs move", why);
  if (!actuator) {
    return false;
  }
  if (!(relative ? actuator->move_relative(counts) : actuator->move_absolute(counts))) {
    why = fmt::format("{} refused the move: see the log", actuator->name());
    return false;
  }
  logger_.info("{}: {} {} from the control panel", actuator->name(),
               relative ? "move by" : "move to", counts);
  return true;
}

bool MibSystem::jog_leg(uint8_t leg, int32_t delta, std::string &why) {
  std::unique_lock lock(leg_command_mutex_, std::try_to_lock);
  if (!lock) {
    why = "another leg command is in progress";
    return false;
  }
  auto *actuator = leg_for_command(leg, true, "legs jog", why);
  if (!actuator) {
    return false;
  }
  if (!actuator->jog(delta)) {
    why = fmt::format("{} refused the jog: see the log", actuator->name());
    return false;
  }
  return true;
}

bool MibSystem::set_leg_calibration(uint8_t leg, bool on, std::string &why) {
  std::unique_lock lock(leg_command_mutex_, std::try_to_lock);
  if (!lock) {
    why = "another leg command is in progress";
    return false;
  }
  auto *actuator = leg_for_command(leg, false, "calibration mode changes", why);
  if (!actuator) {
    return false;
  }
  if (!actuator->set_calibration_mode(on)) {
    why = fmt::format("{} did not take the clamp change: see the log", actuator->name());
    return false;
  }
  logger_.info("{}: calibration mode {} from the control panel", actuator->name(),
               on ? "on, range clamp lifted" : "off, range clamp restored");
  return true;
}

bool MibSystem::set_leg_range(uint8_t leg, int32_t min_counts, int32_t max_counts,
                              std::string &why) {
  if (min_counts >= max_counts) {
    why = "min must be below max";
    return false;
  }
  std::unique_lock lock(leg_command_mutex_, std::try_to_lock);
  if (!lock) {
    why = "another leg command is in progress";
    return false;
  }
  auto *actuator = leg_for_command(leg, false, "leg ranges change", why);
  if (!actuator) {
    return false;
  }
  if (!mib_.set_actuator_range(static_cast<mib::config::Leg>(leg), {min_counts, max_counts})) {
    why = fmt::format("{} did not take the range: see the log", actuator->name());
    return false;
  }
  logger_.info("{}: range set to [{}, {}] from the control panel and saved", actuator->name(),
               min_counts, max_counts);
  return true;
}

void MibSystem::start_imu_task() {
  if (!mib_.init_imu()) {
    logger_.warn("IMU unavailable; continuing without it");
    return;
  }
  imu_reading_ok_.store(true);

  imu_task_ = std::make_unique<espp::Task>(espp::Task::Config{
      .callback = [this](std::mutex &mutex, std::condition_variable &condition_variable) -> bool {
        const bool ok = update_imu();

        // Fixed-period schedule: waiting a full interval after each read would
        // stretch the period by the read time. espp::Task copies the callback
        // every iteration, so the deadline lives in a member, not the lambda.
        const auto now = std::chrono::steady_clock::now();
        imu_next_wake_ += ok ? mib::config::imu_task_interval : mib::config::imu_retry_interval;
        if (imu_next_wake_ < now) {
          imu_next_wake_ = now; // fell behind; skip the missed periods instead of bursting
        }
        std::unique_lock<std::mutex> lock(mutex);
        condition_variable.wait_until(lock, imu_next_wake_);
        return false;
      },
      // 6 KB: the IMU log line left 508 B free of 4 KB on the bench.
      .task_config = {.name = "MIB IMU", .stack_size_bytes = 6 * 1024},
  });
  imu_next_wake_ = std::chrono::steady_clock::now();
  imu_task_->start();
}

void MibSystem::publish_imu(const espp::Bno055::Data &data) {
  // The IMU task starts before Ethernet and RTPS; the publisher exists once this is set.
  if (!endpoints_ready_.load()) {
    return;
  }
  // The BNO055's own axes (frame kBaseImuFrame); its fusion runs in IMU mode (accelerometer
  // and gyro, no magnetometer), so yaw is relative to where it started. The datasheet gives no
  // fusion accuracy as a covariance: all zeros, which sensor_msgs/Imu reads as "not known".
  rammp::Imu sample{};
  sample.header = {.stamp = ros_time_now(), .frame_id = rammp::kBaseImuFrame};
  sample.orientation = {.x = data.orientation.x,
                        .y = data.orientation.y,
                        .z = data.orientation.z,
                        .w = data.orientation.w};
  sample.angular_velocity = {.x = data.gyro_radps.x, .y = data.gyro_radps.y, .z = data.gyro_radps.z};
  sample.linear_acceleration = {
      .x = data.accel_mps2.x, .y = data.accel_mps2.y, .z = data.accel_mps2.z};
  if (!imu_publisher_->publish(sample)) {
    logger_.warn("Failed to publish the IMU");
  }
}

bool MibSystem::update_imu() {
  // An OTA erases and writes flash for seconds: the bus stalls, the read fails, and the
  // recovery below is the risky part. The MIB reboots after the update anyway.
  if (ota_active_.load()) {
    return true;
  }
  auto *imu = mib_.imu();
  std::error_code ec;
  // A BNO055 that lost power comes back in CONFIG mode and reads all zeros
  // without a bus error, so after any failed read, run init() again first.
  // No probe() first: espp's I2c::probe_device() after a failed transfer on this bus
  // corrupted the I2c mutex and panicked the MIB (Load access fault in
  // pthread_mutex_unlock, 2026-11-01). init() reads the chip ID itself; an unplugged IMU
  // costs its I2C error lines once per imu_retry_interval.
  bool ok = imu_reading_ok_.load();
  if (!ok) {
    ok = imu->init(ec);
  }
  if (ok) {
    ok = imu->update(ec);
  }
  imu_reading_ok_.store(ok);

  // Counted in reads, not in elapsed time: the reads are 10 ms apart give or take the
  // scheduler, and a read a moment early would put the sample off by a whole read.
  constexpr int reads_per_publish =
      mib::config::imu_publish_interval / mib::config::imu_task_interval;
  static_assert(reads_per_publish >= 1 &&
                mib::config::imu_publish_interval % mib::config::imu_task_interval ==
                    std::chrono::milliseconds{0},
                "the IMU publish interval is a whole number of reads");
  if (ok && ++imu_reads_since_publish_ >= reads_per_publish) {
    imu_reads_since_publish_ = 0;
    publish_imu(imu->data());
  }

  const auto now = std::chrono::steady_clock::now();

  // Logging shares the publication rate so a failing bus does not flood the console.
  if (now - last_imu_log_ < mib::config::publication_task_interval) {
    return ok;
  }
  last_imu_log_ = now;

  if (!ok) {
    logger_.warn("IMU read failed: {}", ec.message());
    return false;
  }

  const auto data = imu->data();
  constexpr float kRadToDeg = 180.0f / 3.14159265358979323846f;
  logger_.info("IMU: heading={:.1f} roll={:.1f} pitch={:.1f} deg gyro=({:.2f}, {:.2f}, {:.2f}) "
               "rad/s accel=({:.2f}, {:.2f}, {:.2f}) m/s^2 calib sys={} gyr={} acc={} mag={}",
               data.euler.heading * kRadToDeg, data.euler.roll * kRadToDeg,
               data.euler.pitch * kRadToDeg, data.gyro_radps.x, data.gyro_radps.y,
               data.gyro_radps.z, data.accel_mps2.x, data.accel_mps2.y, data.accel_mps2.z,
               data.calibration.system, data.calibration.gyro, data.calibration.accel,
               data.calibration.mag);
  return true;
}

void MibSystem::publish_diagnostics() {
  // Raw readings are integers in 10^-decimals of the row's unit (RAMMP_DIAG_TABLE).
  auto to_raw = [](float value, rammp::DiagId id, size_t field) {
    const auto decimals = rammp::kDiagItems[static_cast<size_t>(id)].decimals[field];
    return static_cast<int32_t>(std::lround(value * std::pow(10.0f, decimals)));
  };

  rammp::Diagnostics diagnostics{};
  diagnostics.seq = ++diagnostics_sequence_;
  diagnostics.items.resize(rammp::kDiagCount);

  // A failed read leaves the last good sample in the driver; send nothing rather than stale data.
  auto *imu = mib_.imu();
  if (imu != nullptr && imu_reading_ok_.load()) {
    const auto data = imu->data();
    constexpr float kRadToDeg = 180.0f / 3.14159265358979323846f;
    diagnostics.items[static_cast<size_t>(rammp::DiagId::IMU_TILT)].values = {
        to_raw(data.euler.roll * kRadToDeg, rammp::DiagId::IMU_TILT, 0),
        to_raw(data.euler.pitch * kRadToDeg, rammp::DiagId::IMU_TILT, 1),
        to_raw(data.euler.heading * kRadToDeg, rammp::DiagId::IMU_TILT, 2),
    };
    diagnostics.items[static_cast<size_t>(rammp::DiagId::IMU_STATUS)].values = {
        to_raw(data.gyro_radps.z * kRadToDeg, rammp::DiagId::IMU_STATUS, 0),
        to_raw(data.calibration.gyro, rammp::DiagId::IMU_STATUS, 1),
        to_raw(data.temperature_c, rammp::DiagId::IMU_STATUS, 2),
    };
  }

  // The drive wheels: hottest board sensor, torque current and the latched fault (0 = none).
  // A board not heard from within motor_state_timeout sends nothing, like a failed IMU read.
  constexpr std::pair<rammp::DiagId, rammp::AxisId> kDriveRows[] = {
      {rammp::DiagId::DRIVE_LEFT, rammp::AxisId::DRIVE_LEFT},
      {rammp::DiagId::DRIVE_RIGHT, rammp::AxisId::DRIVE_RIGHT},
  };
  {
    const auto now = std::chrono::steady_clock::now();
    std::lock_guard<std::mutex> lock(motor_state_mutex_);
    for (const auto &[diag, axis] : kDriveRows) {
      const auto index = static_cast<size_t>(axis);
      const auto heard = motor_state_times_[index];
      if (heard == std::chrono::steady_clock::time_point{} ||
          now - heard >= mib::config::motor_state_timeout) {
        continue;
      }
      const rammp::MotorState &state = motor_states_[index];
      const auto fault = state.state == rammp::BoardState::FAULT ? state.fault_code
                                                                 : rammp::FaultCode::NONE;
      diagnostics.items[static_cast<size_t>(diag)].values = {
          to_raw(hottest_temp(state), diag, 0),
          to_raw(state.iq, diag, 1),
          static_cast<int32_t>(fault),
      };
    }
  }

  if (!diagnostics_publisher_->publish(diagnostics)) {
    logger_.warn("Failed to publish diagnostics");
  }
}

void MibSystem::publish_motor_commands() {
  if (!endpoints_ready_.load()) {
    return;
  }
  const auto now = std::chrono::steady_clock::now();
  const auto current_state = state_.load();
  // The e-stop puts state_ in ESTOP; latch_.is_active() is a backstop until #37:
  // state_ has two writers, so an RTPS ENABLE can overwrite ESTOP for one state step.
  const bool stopped = latch_.is_active();
  const bool drive =
      (current_state == SystemState::DRIVE_ENABLED || current_state == SystemState::AUTONOMOUS ||
       current_state == SystemState::SHARED || current_state == SystemState::PUSH_ASSIST) &&
      !stopped;
  // Panel overrides run only while the chair is IDLE: never alongside the stick.
  const bool service = current_state == SystemState::IDLE && !stopped;

  rammp::MotorJog jog{};
  bool jog_fresh = false;
  {
    std::lock_guard<std::mutex> lock(jog_mutex_);
    jog = latest_jog_;
    jog_fresh = now - latest_jog_time_ < mib::config::motor_jog_timeout;
  }
  // A jog moves one board, only while IDLE: never while driving, never through the e-stop.
  const bool jog_requested = jog_fresh && jog.direction != 0;
  const bool jogging = jog_requested && current_state == SystemState::IDLE && !stopped;
  if (jog_requested != jog_requested_) {
    jog_requested_ = jog_requested;
    if (jog_requested) {
      logger_.info("Motor jog {} {}: {}", rammp::kAxes[jog.axis_id].label,
                   jog.direction > 0 ? "+" : "-",
                   jogging ? "moving" : "refused (not IDLE, or the e-stop is active)");
    } else {
      logger_.info("Motor jog stopped");
    }
  }

  mib::DifferentialDrive::WheelSpeeds wheel_speeds{};
  if (drive) {
    wheel_speeds = drive_controller_.wheel_speeds();
  }
  constexpr float kRpmToRadPerSecond = 2.0f * 3.14159265358979323846f / 60.0f;
  // The board ramps its speed reference at this rate between our 20 Hz commands
  // instead of stepping to each one; the planner already keeps inside it.
  const float wheel_accel_limit = mib::config::drive_wheel_accel_limit_margin *
                                  drive_controller_.max_wheel_acceleration_radps2();
  // Inside wheel of a tight turn: the slower wheel, under a third of the other's speed.
  const float left_radps = std::fabs(wheel_speeds.left_rpm * kRpmToRadPerSecond);
  const float right_radps = std::fabs(wheel_speeds.right_rpm * kRpmToRadPerSecond);
  const auto inside = [](float self, float other) {
    return mib::config::drive_inside_wheel_torque_limit_nm > 0.0f &&
           other >= mib::config::drive_inside_wheel_min_outer_radps &&
           self < mib::config::drive_inside_wheel_speed_ratio * other;
  };
  const bool cap_left = drive && inside(left_radps, right_radps);
  const bool cap_right = drive && inside(right_radps, left_radps);

  // Coast at rest, with a roll guard (MIBconfig drive_coast_at_rest).
  bool coast = false;
  if (drive && mib::config::drive_coast_at_rest) {
    float fastest_wheel = 0.0f;
    std::array<float, 2> positions{}; // left, right
    {
      std::lock_guard<std::mutex> lock(motor_state_mutex_);
      for (size_t i = 0; i < rammp::kAxisCount; i++) {
        const rammp::AxisId id = rammp::kAxes[i].id;
        if (id == rammp::AxisId::DRIVE_LEFT || id == rammp::AxisId::DRIVE_RIGHT) {
          fastest_wheel = std::max(fastest_wheel, std::fabs(motor_states_[i].velocity));
          positions[id == rammp::AxisId::DRIVE_LEFT ? 0 : 1] = motor_states_[i].position;
        }
      }
    }
    coast = update_rest_mode(drive_controller_.at_rest(), fastest_wheel, positions);
  } else {
    update_rest_mode(false, 0.0f, {});
  }

  // Each board's last tuning echo, to stop resending a MotorTuning it has applied.
  std::array<uint8_t, rammp::kAxisCount> tuning_acks{};
  {
    std::lock_guard<std::mutex> lock(motor_state_mutex_);
    for (size_t i = 0; i < rammp::kAxisCount; i++) {
      tuning_acks[i] = motor_states_[i].tuning_ack;
    }
  }

  const uint8_t seq = ++motor_command_sequence_;
  for (size_t i = 0; i < rammp::kAxisCount; i++) {
    const rammp::AxisId id = rammp::kAxes[i].id;
    rammp::MotorCommand command{};
    command.seq = seq;
    command.mode = rammp::ControlMode::VELOCITY;
    command.requested_state = rammp::RequestedState::DISARMED;
    bool tuning_due = false;
    rammp::MotorTuning tuning{};
    {
      std::lock_guard<std::mutex> lock(axes_mutex_);
      auto &axis = axes_[i];
      if (service && now < axis.override_until) {
        command = axis.override_command;
        command.seq = seq;
      } else if (drive && id == rammp::AxisId::DRIVE_LEFT) {
        command.requested_state = rammp::RequestedState::ARMED;
        command.velocity = wheel_speeds.left_rpm * kRpmToRadPerSecond;
        command.accel_limit = wheel_accel_limit;
        if (cap_left) {
          command.torque_limit = mib::config::drive_inside_wheel_torque_limit_nm;
        }
        if (coast) {
          command.mode = rammp::ControlMode::COAST;
          command.velocity = 0.0f;
        }
      } else if (drive && id == rammp::AxisId::DRIVE_RIGHT) {
        command.requested_state = rammp::RequestedState::ARMED;
        command.velocity = wheel_speeds.right_rpm * kRpmToRadPerSecond;
        command.accel_limit = wheel_accel_limit;
        if (cap_right) {
          command.torque_limit = mib::config::drive_inside_wheel_torque_limit_nm;
        }
        if (coast) {
          command.mode = rammp::ControlMode::COAST;
          command.velocity = 0.0f;
        }
      } else if (jogging && jog.axis_id == i) {
        command.requested_state = rammp::RequestedState::ARMED;
        command.velocity = jog.direction > 0 ? mib::config::motor_jog_velocity_radps
                                             : -mib::config::motor_jog_velocity_radps;
      }
      command.clear_fault_req_id = axis.clear_fault_req;
      axis.last_command = command;
      // Tuning is a one-shot by req id over best-effort transport: resend until echoed.
      if (axis.tuning.tuning_req_id != 0 && now < axis.tuning_until &&
          tuning_acks[i] != axis.tuning.tuning_req_id) {
        tuning_due = true;
        tuning = axis.tuning;
      }
    }
    if (!motor_publishers_[i]->publish(command)) {
      logger_.warn("Failed to publish {} motor command", rammp::kAxes[i].label);
    }
    if (tuning_due && !axes_[i].tuning_publisher->publish(tuning)) {
      logger_.warn("Failed to publish {} motor tuning", rammp::kAxes[i].label);
    }
  }
  // The inside-wheel cap engaging and releasing, so the logs show how often it bites.
  if (cap_left != inside_cap_left_ || cap_right != inside_cap_right_) {
    inside_cap_left_ = cap_left;
    inside_cap_right_ = cap_right;
    logger_.info(
        "Inside-wheel torque cap: drive_left {} drive_right {} (cmd {:.2f} / {:.2f} rad/s)",
        cap_left ? "CAPPED" : "full", cap_right ? "CAPPED" : "full", left_radps, right_radps);
  }
}

void MibSystem::publish_motor_states() {
  const auto now = std::chrono::steady_clock::now();
  last_motor_state_publish_timestamp_ = now;
  rammp::Motors message{};
  message.seq = ++motor_states_sequence_;
  message.motors.reserve(rammp::kAxisCount);
  {
    std::lock_guard<std::mutex> lock(motor_state_mutex_);
    for (size_t i = 0; i < rammp::kAxisCount; i++) {
      const rammp::MotorState &state = motor_states_[i];
      const bool online = motor_state_times_[i] != std::chrono::steady_clock::time_point{} &&
                          now - motor_state_times_[i] < mib::config::motor_state_timeout;
      if (online != motor_online_[i]) {
        motor_online_[i] = online;
        logger_.info("Motor {} {}", rammp::kAxes[i].label, online ? "online" : "offline");
      }
      // A fault and its clearing are logged once each (serial console and the control
      // panel's ServiceLink), with what the board saw: its hottest sensor, the bus voltage,
      // iq and the gate driver's bits.
      const auto fault = online && state.state == rammp::BoardState::FAULT ? state.fault_code
                                                                           : rammp::FaultCode::NONE;
      if (fault != motor_fault_[i]) {
        if (fault != rammp::FaultCode::NONE) {
          logger_.error("Motor {} fault {}: hottest {:.1f} C, vbus {:.1f} V, iq {:.2f} A, "
                        "drv_status 0x{:04x}",
                        rammp::kAxes[i].label, mib::fault_name(fault), hottest_temp(state),
                        state.vbus, state.iq, state.drv_status);
        } else if (online) {
          logger_.info("Motor {} fault {} cleared", rammp::kAxes[i].label,
                       mib::fault_name(motor_fault_[i]));
        }
        motor_fault_[i] = fault;
      }
      message.motors.push_back(rammp::MotorSummary{
          .axis_id = static_cast<uint8_t>(i),
          .online = static_cast<uint8_t>(online ? 1 : 0),
          .state = state.state,
          .fault_code = state.fault_code,
          .position = state.position,
          .velocity = state.velocity,
          .label = rammp::kAxes[i].segment,
      });
    }
  }
  if (!motor_states_publisher_->publish(message)) {
    logger_.warn("Failed to publish Motors");
  }
}

void MibSystem::publish_odometry() {
  {
    std::array<int32_t, 3> counts{};
    std::chrono::steady_clock::time_point oldest{};
    const auto seat = measured_seat(&counts, &oldest);
    const auto now = std::chrono::steady_clock::now();
    const auto joints =
        seat ? seat_map()->urdf_joints_at({counts[0], counts[1], counts[2]}) : std::nullopt;
    const auto joint_states = mib::seat_joint_states(joints, oldest, last_joint_states_, now,
                                                     std::chrono::system_clock::now());
    if (joint_states) {
      if (joint_state_publisher_->publish(*joint_states)) {
        last_joint_states_ = oldest;
      } else {
        logger_.warn("Failed to publish joint states");
      }
    }
  }
  if constexpr (mib::publish_seat_tf) {
    std::chrono::steady_clock::time_point oldest{};
    const auto seat = measured_seat(nullptr, &oldest);
    const auto now = std::chrono::steady_clock::now();
    const auto transform = mib::seat_transform(seat, oldest, last_seat_tf_, now,
                                               std::chrono::system_clock::now());
    if (transform) {
      rammp::TFMessage tf{};
      tf.transforms.push_back(*transform);
      if (tf_publisher_->publish(tf)) {
        last_seat_tf_ = oldest;
      } else {
        logger_.warn("Failed to publish measured chassis transform");
      }
    }
  }

  rammp::MotorState left{};
  rammp::MotorState right{};
  double left_rad = 0.0;
  double right_rad = 0.0;
  std::chrono::steady_clock::time_point measured{};
  {
    std::lock_guard<std::mutex> lock(motor_state_mutex_);
    constexpr auto kLeft = static_cast<size_t>(rammp::AxisId::DRIVE_LEFT);
    constexpr auto kRight = static_cast<size_t>(rammp::AxisId::DRIVE_RIGHT);
    constexpr std::chrono::steady_clock::time_point kNever{};
    // Publish nothing until both wheels have reported, and nothing new while
    // neither has, so ROS sees /odom go quiet rather than a stale velocity.
    if (motor_state_times_[kLeft] == kNever || motor_state_times_[kRight] == kNever ||
        !drive_state_updated_) {
      return;
    }
    left = motor_states_[kLeft];
    right = motor_states_[kRight];
    if (std::exchange(odometry_resync_, false)) {
      odometry_.resync();
    }
    drive_state_updated_ = false;
    // Both wheels at the newer report's arrival: the older wheel's angle advances at its
    // reported speed to meet it. The pose is stamped with that time, not the publish time.
    measured = std::max(motor_state_times_[kLeft], motor_state_times_[kRight]);
    using Seconds = std::chrono::duration<double>;
    left_rad = left_wheel_angle_.angle_at(Seconds(measured - motor_state_times_[kLeft]).count());
    right_rad = right_wheel_angle_.angle_at(Seconds(measured - motor_state_times_[kRight]).count());
  }

  odometry_.update(left_rad, right_rad);
  const auto &pose = odometry_.pose();
  const auto velocity = odometry_.velocity(left.velocity, right.velocity);

  // Planar base: the only rotation is yaw about z.
  const rammp::Quaternion orientation{
      .x = 0.0,
      .y = 0.0,
      .z = std::sin(pose.yaw_rad / 2.0),
      .w = std::cos(pose.yaw_rad / 2.0),
  };
  const rammp::Header header{
      .stamp = mib::encoder_stamp(measured, std::chrono::steady_clock::now(),
                                  std::chrono::system_clock::now()),
      .frame_id = rammp::kOdomFrame,
  };

  rammp::Odometry odometry{};
  odometry.header = header;
  odometry.child_frame_id = mib::planar_child_frame;
  odometry.pose.pose.position = {.x = pose.x_m, .y = pose.y_m, .z = 0.0};
  odometry.pose.pose.orientation = orientation;
  odometry.twist.twist.linear.x = velocity.linear_mps;
  odometry.twist.twist.angular.z = velocity.angular_radps;
  for (size_t i = 0; i < 6; i++) {
    odometry.pose.covariance[i * 7] = mib::config::odometry_pose_covariance_diagonal[i];
    odometry.twist.covariance[i * 7] = mib::config::odometry_twist_covariance_diagonal[i];
  }
  if (!odometry_publisher_->publish(odometry)) {
    logger_.warn("Failed to publish odometry");
  }

  rammp::TFMessage tf{};
  tf.transforms.push_back({
      .header = header,
      .child_frame_id = mib::planar_child_frame,
      .transform = {.translation = {.x = pose.x_m, .y = pose.y_m, .z = 0.0},
                    .rotation = orientation},
  });
  if (!tf_publisher_->publish(tf)) {
    logger_.warn("Failed to publish planar odometry transform");
  }
}

void MibSystem::run_state_step() {
  // E-stop: the latch has no callback, so check it every step. ESTOP while it is active.
  // Not from INIT (it enters ESTOP itself for the boot latch) or ERROR (not operational).
  const auto state = state_.load();
  if (latch_.is_active() && state != SystemState::ESTOP && state != SystemState::INIT &&
      state != SystemState::ERROR) {
    enter_estop();
  }
  if (state_.load() != SystemState::DRIVE_ENABLED) {
    // An HMI that went quiet outside DRIVE_ENABLED is not a lapse there: without this, a
    // drive the control panel enables later would end on the old deadline.
    std::lock_guard<std::mutex> lock(joystick_mutex_);
    if (std::chrono::steady_clock::now() >= hmi_stick_until_) {
      hmi_stick_until_ = {};
    }
  }
  switch (state_.load()) {
  case SystemState::INIT:
    logger_.info("System state: INIT - initializing MIB");
    if (!mib_.init()) {
      logger_.error("Failed to initialize ESP32-P4-ETH board");
      state_.store(SystemState::ERROR);
      return;
    }

    start_imu_task();
    // The legs need only the CAN bus. Settings are written to commissioned legs; nothing
    // moves, and nothing is sent to a leg that is not commissioned.
    start_leg_task();

    // The TCP/IP stack is up: open the panel's Ethernet port (it listens without a link).
    if (service_) {
      service_->start_tcp();
    }

    // RTPS discovery multicast fails on an interface with no carrier.
    logger_.info("Waiting for Ethernet link...");
    while (!mib_.ethernet_connected()) {
      std::this_thread::sleep_for(100ms);
    }

    logger_.info("ESP32-P4-ETH init complete");
    logger_.info("Board Ethernet status: connected={}", mib_.ethernet_connected());
    logger_.info("Board IP: {}", mib_.ethernet_ip_string());
    // Stamps fall back to time since boot without a synced clock, so this is not fatal.
    if (!mib_.init_time_sync()) {
      logger_.warn("Clock will not be synced to the ROS host");
    }
    if (!mib_.init_rtps()) {
      logger_.error("Failed to initialize RTPS");
      state_.store(SystemState::ERROR);
      return;
    }
    // The participant's RTPS pools are one heap object (rtps::Domain, ~260 KB with
    // sdkconfig.defaults' limits), which malloc() puts in PSRAM. Where memory stands:
    logger_.info("Heap with RTPS up: internal {} KB free (largest block {} KB), PSRAM {} KB free",
                 heap_caps_get_free_size(MALLOC_CAP_INTERNAL) / 1024,
                 heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL) / 1024,
                 heap_caps_get_free_size(MALLOC_CAP_SPIRAM) / 1024);
    if (!latch_.attach(mib_.rtps_participant())) {
      logger_.error("Failed to attach the e-stop latch");
      state_.store(SystemState::ERROR);
      return;
    }
    if (!mib::config::estop_watch_hmi) {
      // Bench mode (MIBconfig.hpp): no HMI deadman, so clear the boot latch here.
      logger_.warn("E-stop: not watching the HMI (estop_watch_hmi = false); clearing the boot "
                   "latch");
      latch_.start_clear_attempt();
    }
    if (!initialize_pubsub()) {
      state_.store(SystemState::ERROR);
      return;
    }
    // RTPS and the endpoints are up: a new image that got this far is a keeper.
    if (service_) {
      service_->confirm_image_after(std::chrono::seconds{20});
    }
    // The latch starts latched ("boot"): straight to ESTOP, with no hold, until it clears.
    state_.store(latch_.is_active() ? SystemState::ESTOP : SystemState::IDLE);
    break;
  case SystemState::IDLE:
    logger_.debug("System state: IDLE - running idle placeholder");
    break;
  case SystemState::CALIBRATE:
    // Placeholder routine: completes at once. A real calibration stays here until done.
    logger_.info("System state: CALIBRATE - calibration placeholder done, returning to IDLE");
    state_.store(SystemState::IDLE);
    break;
  case SystemState::DRIVE_ENABLED: {
    logger_.debug("System state: DRIVE_ENABLED - running drive placeholder");
    // A panel stick that went quiet (tab closed, cable pulled) stops the chair.
    bool lapsed = false;
    // The HMI's stick went quiet with no panel stick driving in its place. The last target
    // would otherwise hold for good: an HMI that lost power or its cable sends no zero.
    bool hmi_lapsed = false;
    {
      std::lock_guard<std::mutex> lock(joystick_mutex_);
      const auto now = std::chrono::steady_clock::now();
      if (panel_stick_until_.time_since_epoch().count() != 0 && now >= panel_stick_until_) {
        panel_stick_until_ = {};
        lapsed = true;
      }
      hmi_lapsed = hmi_stick_until_.time_since_epoch().count() != 0 &&
                   now >= hmi_stick_until_ && now >= panel_stick_until_;
    }
    if (lapsed) {
      drive_controller_.stop();
      logger_.warn("Control panel stick went quiet: stopping");
    }
    if (hmi_lapsed) {
      // Out of DRIVE_ENABLED, as after an e-stop: a stick that comes back deflected must
      // not drive until the drive is enabled again.
      drive_controller_.stop();
      state_.store(SystemState::IDLE);
      logger_.warn("Joystick went quiet in DRIVE_ENABLED: stopping, back to IDLE (drive must "
                   "be re-enabled)");
      break;
    }
    // One wheel can't drive the chair: it drags the other and runs into its own current
    // limit (2026-11-01, Drive R at 30 A in reverse while Drive L sat stale). Stop both
    // when either board is faulted or silent, and log the change once each way.
    // The healthy board brakes under power first; once the planner is at rest the MIB
    // leaves DRIVE_ENABLED so the joystick shows the drive dropped out. The fault stays
    // latched on the board: clear it on purpose (control panel) before driving again.
    const bool ready = drive_boards_ready();
    if (!ready) {
      drive_controller_.stop();
      if (drive_boards_were_ready_) {
        drive_boards_were_ready_ = false;
        logger_.warn("A drive board is faulted or silent ({}): stopping both wheels",
                     drive_boards_summary());
      }
      if (drive_controller_.at_rest()) {
        state_.store(SystemState::IDLE);
        drive_boards_were_ready_ = true;
        logger_.warn("Drive disabled: a drive board is faulted or silent ({}). Clear the fault "
                     "before enabling the drive again",
                     drive_boards_summary());
      }
    }
    break;
  }
  case SystemState::AUTONOMOUS:
    logger_.debug("System state: AUTONOMOUS - running autonomous placeholder");
    stop_if_twist_lapsed();
    break;
  case SystemState::SHARED:
    logger_.debug("System state: SHARED - running shared control placeholder");
    stop_if_twist_lapsed();
    break;
  case SystemState::PUSH_ASSIST:
    logger_.debug("System state: PUSH_ASSIST - running push-assist placeholder");
    leave_push_assist_if_lapsed();
    break;
  case SystemState::ESTOP:
    run_estop_step();
    break;
  case SystemState::ERROR:
    // Once per entry into ERROR: this runs every 20 ms.
    if (!error_reported_.exchange(true)) {
      logger_.error("System state: ERROR - not operational; see the first error above");
    }
    break;
  }
  if (state_.load() != SystemState::ERROR) {
    error_reported_.store(false);
  }
}

void MibSystem::enter_estop() {
  const auto current_state = state_.load();
  if (current_state == SystemState::INIT || current_state == SystemState::ERROR) {
    logger_.warn("Ignoring e-stop while system is in INIT or ERROR");
    return;
  }

  {
    std::lock_guard<std::mutex> lock(twist_mutex_);
    drive_controller_.stop();
    estop_hold_until_ = std::chrono::steady_clock::now() + mib::config::estop_hold_duration;
    state_.store(SystemState::ESTOP);
  }
  logger_.warn(
      "E-stop: entering ESTOP, asking the latch to clear after {} ms",
      std::chrono::duration_cast<std::chrono::milliseconds>(mib::config::estop_hold_duration)
          .count());
  // Latch the Arbiter too: the grant is dropped, control_status reports estopped=true, and
  // no token is admitted until run_estop_step() clears it with the latch.
  arbiter_.estop();
  publish_control_status();
}

void MibSystem::enter_calibrate() {
  if (state_.load() != SystemState::IDLE) {
    logger_.warn("Ignoring calibrate request outside IDLE state");
    return;
  }
  drive_controller_.stop();
  state_.store(SystemState::CALIBRATE);
  logger_.info("Entering CALIBRATE - placeholder");
}

void MibSystem::run_estop_step() {
  if (!latch_.is_active()) {
    state_.store(SystemState::IDLE);
    arbiter_.estop_clear(); // to "no owner": the Jetson must acquire again
    publish_control_status();
    logger_.info("E-stop: latch cleared - back to IDLE (drive must be re-enabled)");
    return;
  }
  const auto now = std::chrono::steady_clock::now();
  if (now < estop_hold_until_) {
    return;
  }
  // Hold elapsed: ask the latch to clear. The latch refuses while a node's switch is held
  // or a watched node has not been heard (the boot latch, before the joystick is discovered),
  // so keep asking; the state leaves ESTOP once the latch has cleared.
  if (latch_.status().clear_attempt_running ||
      now - estop_last_clear_attempt_ < mib::config::estop_clear_retry) {
    return;
  }
  estop_last_clear_attempt_ = now;
  latch_.start_clear_attempt();
  logger_.info("E-stop: hold elapsed, asking the latch to clear");
}
