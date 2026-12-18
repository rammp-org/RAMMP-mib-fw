#pragma once

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>

#include "arbiter.hpp"
#include "battery_gauge.hpp"
#include "driver/gpio.h"
#include "messages/battery_message.hpp"
#include "messages/estop_message.hpp"
#include "seat_geometry.hpp"
#include "seat_model.hpp"
#include "wheel_angle_filter.hpp"

namespace mib::config {

/// @brief State-machine task period.
inline constexpr auto state_task_interval = std::chrono::milliseconds{20};

/// @brief System, seat status, and drive diagnostic publication task period.
inline constexpr auto publication_task_interval = std::chrono::milliseconds{500};

/// @brief Motor command publication task period.
inline constexpr auto motor_command_task_interval = std::chrono::milliseconds{50};

/// @brief Wheel odometry update and /base/odom, /tf publication period: 50 Hz, the rate the
///        drive boards report their state at (MotorState, motor::kStateHz in pace-racer-fw).
///        Faster than that would publish the same reports twice over. The task waits this
///        long after each publication, so the delivered rate is a little under 50 Hz. The
///        wheel-angle filter runs on each report with the board's own timestamps and does
///        not depend on this period.
inline constexpr auto odometry_task_interval = std::chrono::milliseconds{20};

/// @brief Telemetry sample period of the service link (the control panel's plots).
inline constexpr auto service_telemetry_interval = std::chrono::milliseconds{20};

/// @brief Serve the control panel over WebUSB on the P4's USB 2.0 HS port.
/// The ESP32-P4-ETH routes that port to J3, the 4-pin header, not to the USB-C.
inline constexpr bool service_usb_enabled = true;

/// @brief Serve the control panel over the console UART (the USB-C, through the CH343).
inline constexpr bool service_uart_enabled = true;

/// @brief Serve the control panel over Ethernet on this TCP port (0 = off): the panel
/// reaches it through tools/mib_panel/eth_bridge.py.
inline constexpr std::uint16_t service_tcp_port = 5555;

/// @brief Telemetry is decimated to every Nth sample while the UART runs at its 115200-baud
/// default. The panel raises the rate to 921600 while connected, and then gets every one.
inline constexpr int service_uart_telemetry_divider = 5;

/// @brief The control panel, without a scheme (https): Chrome offers it when the WebUSB port
/// is plugged in, and the console prints it at boot and every 30 s until a panel connects.
inline constexpr const char *service_landing_page_url = "rammp-org.github.io/RAMMP-mib-fw/";

/// @brief A panel motor override or panel drive input lapses this long after its last frame.
inline constexpr auto service_override_timeout = std::chrono::milliseconds{300};

/// @brief External controller TwistSetpoints stop the chair this long after the last admitted one.
inline constexpr auto twist_setpoint_timeout = std::chrono::milliseconds{300};

/// @brief The chair stops and leaves DRIVE_ENABLED for IDLE this long after the HMI's last
/// XYTwist, unless the control panel's stick is live. The HMI sends one every 33 ms, so this
/// is 21 in a row not handled. Until then the chair keeps driving on the last stick sample.
/// Shorter than the e-stop deadman (estop_policy.timeout, 3 s), so a driven chair stops on a
/// silent HMI 700 ms after its last stick sample, before the latch.
///
/// 700 ms, not 300: when a ROS 2 participant leaves the chair network the MIB goes up to
/// about 0.7 s without handling the HMI's samples, with the HMI alive and sending (the MIB's
/// own count on the chair, 2026-12-05: 76 gaps of 150 ms or more in 51 minutes of arm tests,
/// the longest 653 ms). At 300 ms those ended drives. The cost is the other case: an HMI that
/// really has gone (power, cable, crash) drives the chair on its last sample for 700 ms
/// before the stop begins, where it was 300.
inline constexpr auto joystick_timeout = std::chrono::milliseconds{700};

/// @brief Which external controller may drive the base (docs/arbitration.md). ENFORCED: a
/// TwistSetpoint drives only with the token its sender was granted through
/// /base/acquire_control. DISABLED: every setpoint is admitted; ownership is still tracked and
/// reported on /base/control_status, and the e-stop still refuses everything. The joystick and
/// the push-assist board carry no token and are not arbitrated in either mode.
///
/// Compile-time, like the arm driver's read-only arbitration_mode launch parameter, and with
/// the same default: DISABLED until the orchestrator acquires the base for the task nodes.
/// idf.py -DMIB_ARBITRATION=enforced build turns the token check on; the mode in force is
/// reported as arbitration_enabled on /base/control_status.
#if defined(MIB_ARBITRATION_ENFORCED)
inline constexpr mib::ArbitrationMode arbitration_mode = mib::ArbitrationMode::ENFORCED;
#else
inline constexpr mib::ArbitrationMode arbitration_mode = mib::ArbitrationMode::DISABLED;
#endif

/// @brief Ceilings on panel motor overrides; a limit of 0 from the panel means this value.
inline constexpr float service_max_velocity_radps = 8.0f;
inline constexpr float service_max_torque_nm = 20.0f;

/// @brief Time an unacknowledged MotorTuning is resent before the MIB gives up.
inline constexpr auto tuning_resend_timeout = std::chrono::milliseconds{2000};

/// @brief How long ESTOP holds before the MIB asks the e-stop latch to clear.
inline constexpr auto estop_hold_duration = std::chrono::seconds{3};

/// @brief How often that clear is re-requested while the latch refuses it (a switch still
/// held, or the joystick not heard yet). An attempt still running (estop_policy.clear_window,
/// 4 s) is not restarted.
inline constexpr auto estop_clear_retry = std::chrono::seconds{1};

/// @brief Motor debug list (rammp::Motors) publication period.
inline constexpr auto motor_states_publish_interval = std::chrono::milliseconds{200};

/// @brief A board whose last MotorState is older than this is reported offline.
inline constexpr auto motor_state_timeout = std::chrono::milliseconds{500};

/// @brief A jog stops this long after the last MotorJog (rammp::MotorJog's contract).
inline constexpr auto motor_jog_timeout = std::chrono::milliseconds{300};

/// @brief Output-shaft speed of a motor debug jog, in rad/s.
inline constexpr float motor_jog_velocity_radps = 1.0f;

/// @brief Joystick driving needs both drive boards reporting MotorState and neither in
/// FAULT; otherwise the MIB stops both wheels. false drives on whatever answers (bench use).
inline constexpr bool drive_requires_both_boards = true;
/// @brief IMU read task period.
inline constexpr auto imu_task_interval = std::chrono::milliseconds{10};

/// @brief IMU read retry period after a failed read, so a missing IMU does not flood the log.
inline constexpr auto imu_retry_interval = std::chrono::milliseconds{1000};

/// @brief How often the IMU is published on /base/imu (sensor_msgs/Imu): every other read.
inline constexpr auto imu_publish_interval = std::chrono::milliseconds{20};

/// @brief I2C address of the BNO055 IMU on the internal I2C bus (SDA=GPIO7, SCL=GPIO8).
inline constexpr std::uint8_t imu_i2c_address = 0x28;

/// @brief Enable DHCP server mode for the MIB Ethernet interface.
inline constexpr bool ethernet_dhcp_server = true;

/// @brief IPv4 address assigned to the MIB Ethernet interface.
inline constexpr std::uint8_t ethernet_ip[4] = {192, 168, 4, 1};

/// @brief IPv4 netmask used by the MIB Ethernet interface.
inline constexpr std::uint8_t ethernet_netmask[4] = {255, 255, 255, 0};

/// @brief IPv4 gateway of the MIB Ethernet interface, also offered to DHCP clients as their router.
/// @details 0.0.0.0 means no gateway: the robot LAN has no uplink, and ESP-IDF's DHCP server only
/// sends the router option when this is nonzero. Advertising the MIB as a router makes hosts that
/// also have Wi-Fi send their internet traffic here whenever Wi-Fi drops (#73).
inline constexpr std::uint8_t ethernet_gateway[4] = {0, 0, 0, 0};

/// @brief Lease the MIB's DHCP server gives out: one week, 10080 minutes (ESP-IDF's default: 120).
/// @details The server's lease table is RAM-only, so after a MIB restart a client that renews
/// is refused and takes a new address, which strands RTPS locators and the HMI (#75). A client
/// renews at half its lease, so with a week nobody renews during a session. The BSP converts
/// this to CONFIG_LWIP_DHCPS_LEASE_UNIT (minutes by default) and reads it back at boot.
inline constexpr std::chrono::minutes dhcp_lease_time{std::chrono::hours{24 * 7}};

// lwIP sends the lease in seconds as a u32 (unit count times the unit, unchecked).
static_assert(std::chrono::seconds{dhcp_lease_time}.count() <= UINT32_MAX,
              "the DHCP lease must fit in a u32 count of seconds");

/// @brief NTP server the MIB syncs its clock to: the ROS host, resolved over mDNS.
inline constexpr const char *ntp_server = "snorlax.local";

/// @brief Where the chair is, as a POSIX TZ string: MibStatus carries UTC plus this zone's
/// offset (daylight saving included), and the joystick's clock shows the local time.
inline constexpr const char *timezone = "EST5EDT,M3.2.0,M11.1.0"; // US Eastern

/// @brief SNTP client restart period until the first sync. A ROS host that comes up after the MIB
/// is found within one period, not after lwIP's retry backoff (15 s doubling to 150 s).
inline constexpr auto time_sync_retry_interval = std::chrono::seconds{15};

/// @brief E-stop clear button: normally open to GND, held 2 s. Any GPIO the board leaves free.
/// GPIO_NUM_NC: no button wired, so only MibSystem calling latch_.start_clear_attempt() clears it.
inline constexpr gpio_num_t estop_clear_gpio = GPIO_NUM_NC;

/// @brief true on the chair. false only for bench testing without the HMI.
/// true: the latch watches the HMI as a deadman (estop-core's default): a silent HMI latches
/// the e-stop, and a clear needs the HMI heard. false: nothing is watched, and the MIB starts
/// a clear attempt once at boot, so it reaches IDLE on its own. Any node that sends ENGAGED
/// (an HMI's e-stop button, the control panel's E-STOP) still latches it either way; clear
/// it from the HMI or the panel's "Hold to clear".
inline constexpr bool estop_watch_hmi = false; // BENCH 2026-12-18: no HMI on the chair; restore true before it has one

/// @brief The e-stop latch's timing: the shared rammp::kEStopPolicy, except a 3 s deadman
/// (timeout) instead of 300 ms, and the clear window that goes with it.
///
/// The deadman is how long the latch goes without hearing the HMI's heartbeat before it
/// stops the robot. The HMI still sends one every period (100 ms); only how long the latch
/// waits changes. On the chair the MIB stops handling the HMI's messages for a second or
/// more when a ROS 2 participant leaves the network (issue #108): 300 ms latched on those
/// stalls constantly, and 1 s still did (2026-12-06: two latches while one node took 10 s to
/// shut down, and a 1306 ms gap in the HMI's stick stream). 3 s is above every stall seen.
///
/// The cost: an HMI that has really gone (power, cable, crash) latches the e-stop after up
/// to 3 s. A chair the stick is driving stops sooner, on joystick_timeout. With the Jetson
/// driving (AUTONOMOUS) or the chair idle, the e-stop is the only thing that reacts to a
/// silent HMI, and it now takes 3 s. A press of the HMI's e-stop switch is not delayed.
///
/// The same timeout is how fresh the HMI's answer to a clear attempt must be. clear_window
/// is raised with it, to keep the shared spec's rule that a clear attempt outlasts the
/// timeout. Only the latch reads this.
inline constexpr rammp::EStopPolicy estop_policy{
    .period = rammp::kEStopPolicy.period,
    .timeout = std::chrono::milliseconds{3000},
    .deadman = rammp::kEStopPolicy.deadman,
    .clear_window = std::chrono::milliseconds{4000},
};
// The shared spec's rules for kEStopPolicy (messages/estop_message.hpp), kept for this one.
static_assert(estop_policy.timeout >= 2 * estop_policy.period,
              "one lost message must not trip the deadman");
static_assert(estop_policy.clear_window > estop_policy.timeout,
              "a clear attempt must outlast a round trip and a lost message");

/// @brief Differential-drive geometry and motor direction configuration.
struct DifferentialDriveConfig {
  float wheel_diameter_m;
  float wheel_separation_m;
  bool invert_left;
  bool invert_right;
  int hall_steps_per_rev; ///< Hall states per wheel turn, 6 x pole pairs: a board's position step.
};

/// Compile-time per robot: idf.py -DMIB_ROBOT=flatbot build. The default is the chair.
#if defined(MIB_ROBOT_FLATBOT)
/// The office rover: 9 in wheels, 28 in between the drive wheels. Its caster is 19.5 in
/// from them, which the differential drive maths does not use.
inline constexpr DifferentialDriveConfig differential_drive{
    .wheel_diameter_m = 0.2286f,
    .wheel_separation_m = 0.7112f,
    .invert_left = false,
    .invert_right = true,
    .hall_steps_per_rev = 90, // NineBot S, 15 pole pairs
};
#else
inline constexpr DifferentialDriveConfig differential_drive{
    // 10 in wheels (2026-12-18): same hub20 motor bonded to a smaller wheel; nominal
    // diameter, not yet measured under load. Was 0.355 m (14 in).
    .wheel_diameter_m = 0.254f,
    .wheel_separation_m = 0.6096f,
    .invert_left = false,
    .invert_right = true,
    .hall_steps_per_rev = 120, // hub20, 20 pole pairs: 3 deg, 6.6 mm at the rim
};
#endif

/// @brief Diagonal of the published pose covariance: x, y, z, roll, pitch, yaw.
///        A planar base cannot observe z, roll, or pitch, so they carry a large variance.
inline constexpr std::array<double, 6> odometry_pose_covariance_diagonal{0.001, 0.001, 1e6,
                                                                         1e6,   1e6,   0.03};

/// @brief Diagonal of the published twist covariance: vx, vy, vz, wx, wy, wz.
inline constexpr std::array<double, 6> odometry_twist_covariance_diagonal{0.001, 0.001, 1e6,
                                                                          1e6,   1e6,   0.03};

/// @brief The wheel angle behind the /base/odom pose. Each drive board reports its angle in
/// whole hall steps, which made the pose a staircase at walking pace: one step is 4.6 mm of
/// travel or 0.87 deg of heading on the chair, and at 0.05 m/s most odometry samples (20 Hz
/// then, 50 Hz now) saw no step. Each wheel's angle now advances at the board's reported
/// speed between reports and is pulled toward the hall angle (mib::WheelAngleFilter); the
/// twist is unchanged. Tuned in simulation, docs/wheel-odometry/make_figures.py.
inline constexpr WheelAngleFilter::Config wheel_angle_filter{
    .step_rad = 2.0f * 3.14159265358979323846f / differential_drive.hall_steps_per_rev,
    // Within one step: the hall angle's pull, error / time_constant_s. Long enough to
    // smooth the steps at a crawl, short enough to take out the boards' speed lag.
    .time_constant_s = 1.5f,
    // Past one step the pull grows with the square of the excess, so an error the board's
    // speed lag builds while accelerating stays within a few steps.
    .far_gain = 4.0f,
    // MotorState arrives at 50 Hz: half a second without one restarts from the hall angle.
    .gap_s = 0.5f,
    // A safety net: further from the hall angle than any lag the boards can build.
    .reset_error_steps = 20.0f,
    // The odometry task brings the older wheel up to the newer report's time; a wheel that
    // has gone quiet stops advancing after this long.
    .max_extrapolation_s = 0.1f,
};

/// @brief Trajectory limits for one MIB drive response profile.
///
/// The planner limits linear and angular acceleration separately, but a wheel sees their
/// sum: a / r + alpha * (separation / 2) / r. Slowing from straight driving into a sharp
/// turn asks the inside wheel for both at once, and that is where the hub boards tripped
/// on overcurrent (2026-11-01). Jerk limits shape the start of each ramp (S-curve, espp
/// trajectory_planner >= 1.3.9); 0 keeps that axis trapezoidal. Stopping stays
/// trapezoidal so a stop lands without overshoot.
struct DriveProfileConfig {
  float max_linear_velocity_mps;
  float max_angular_velocity_radps;
  float max_linear_acceleration_mps2;
  float max_angular_acceleration_radps2;
  float max_linear_jerk_mps3{0.0f};
  float max_angular_jerk_radps3{0.0f};
  /// Stick released: decelerations toward (0, 0). 0 = the driving accelerations.
  float stopping_linear_acceleration_mps2{0.0f};
  float stopping_angular_acceleration_radps2{0.0f};
  /// |v * w| ceiling. Over it the planner scales v and w down together, so steering while
  /// driving also cuts forward speed. 0.1 is espp's default, which LOW and HIGH keep.
  float max_centripetal_acceleration_mps2{0.1f};
  /// Speed at full reverse stick. 0 = the same as max_linear_velocity_mps.
  float max_reverse_linear_velocity_mps{0.0f};
};

/// @brief MotorCommand.accel_limit sent to each drive board, as a multiple of the
/// profile's worst-case wheel acceleration. Above 1 so the board's ramp keeps up with
/// the planner and only smooths the 20 Hz command steps; 0 sends no limit (the board
/// steps its speed reference to every new command).
inline constexpr float drive_wheel_accel_limit_margin = 1.25f;

/// @brief Coast at rest (TEST 2026-11-01). With the stick centred and the planner stopped,
/// the MIB sends ControlMode::COAST (boards Hi-Z, no current) once both wheels are under
/// drive_coast_enter_radps or drive_coast_enter_ticks have passed, whichever is first. The
/// boards' position hold at rest rocked the chair (+-0.5 rad/s, +-5 A, 0.65 s period), and
/// waiting for the wheels to settle let it start. Roll guard: a wheel that travels more than
/// drive_roll_guard_travel_rad since coasting began (a slope, a push) switches to a
/// zero-speed hold until the stick moves. Distance, not speed: the chair springs back up to
/// ~0.5 rad/s right after a stop, which a speed guard mistook for rolling away.
inline constexpr bool drive_coast_at_rest = true;
inline constexpr float drive_coast_enter_radps = 0.2f;
inline constexpr int drive_coast_enter_ticks = 8; // x 50 ms: coast after 0.4 s at rest anyway
inline constexpr float drive_roll_guard_travel_rad = 1.0f; // ~18 cm at the rim

/// @brief Inside-wheel torque cap for tight turns (TEST 2026-11-01). In a tight arc the
/// planner asks the inside wheel for a crawl (0.4 rad/s against 2.7 outside); scrub holds it
/// still and the board's speed loop wound up to 20-30 A trying to move it. A wheel commanded
/// below drive_inside_wheel_speed_ratio of the other wheel's speed, with the other wheel at
/// least drive_inside_wheel_min_outer_radps, is sent this torque_limit instead of 0 (the
/// board's 30 A burst ceiling): 23.4 N.m is 15 A on the hub20 (Kt 1.56), the boards'
/// continuous rating. It lets that wheel stall and the chair pivot round it. Straight
/// driving and spins (equal wheel speeds) are never capped. 0 turns the cap off.
inline constexpr float drive_inside_wheel_torque_limit_nm = 23.4f;
inline constexpr float drive_inside_wheel_speed_ratio = 0.33f;
inline constexpr float drive_inside_wheel_min_outer_radps = 0.5f;

inline constexpr DriveProfileConfig drive_profile_low{
    .max_linear_velocity_mps = 0.35f,
    .max_angular_velocity_radps = 1.0f,
    .max_linear_acceleration_mps2 = 0.5f,
    .max_angular_acceleration_radps2 = 1.0f,
};

/// NORMAL was 0.75 m/s, 2.0 rad/s, 1.0 m/s^2 and 2.0 rad/s^2: up to 12.3 rad/s^2 at one
/// wheel. TEST 2026-11-01, second step: steady turning costs ~11 A of scrub plus ~2.5 A per
/// rad/s of wheel turn speed, and accelerating out of a turn stacked ~10 A on top of that
/// (drive_left tripped at 25 A of iq). So the turn rate is halved (wheel turn component at
/// most 2.2 rad/s, ~13 A steady) and both accelerations halved again: at most 3.7 rad/s^2
/// per wheel while driving. Jerk keeps the 0.2 s ramp-in. Stopping keeps the first step's
/// 0.6 m/s^2 and 1.2 rad/s^2, which ran clean, so releasing the stick still stops briskly.
/// Third step: the turn rate back up to 1.5 rad/s (spins ~16 A), and the centripetal limit
/// set to 1.0 m/s^2. Left at espp's 0.1 it allowed 0.2 rad/s at 0.5 m/s and halved the
/// command 938 times in an 81 s drive: steering felt dead and adding a little made the
/// chair lurch, because the limit cuts v together with w.
/// Fourth step: angular accel 0.6 -> 1.5 rad/s^2 (jerk keeps the 0.2 s ramp). The planner
/// uses the same limit to take a turn away, so at 0.6 the turn rate took 0.6-1.3 s to die
/// after the stick came back to centre, plus ~0.3 s of wheel lag: the chair overshot and
/// fishtailed lining up with a door. Per wheel that is still at most 5.7 rad/s^2 driving.
/// Reverse capped at 0.4 m/s: a full-speed reverse arc tripped drive_left (24 A of iq, ~35 A
/// of phase current at 63 rpm on the 16 V current-loop limit).
/// Fifth step, from the driver: spinning in place at 1.5 rad/s was dizzying and fast big
/// circles flung him outward. Turn rate 1.0 rad/s, angular accel 1.0 rad/s^2 (a turn still
/// dies in ~0.5 s; stick fully released stops it at 1.5), centripetal cap 0.5 m/s^2. With
/// the HMI's circular stick, |v*w| peaks at 0.75 * 1.0 / 2 = 0.375 m/s^2 on the diagonal,
/// so the cap is a backstop and does not cut commands (no lurch). The 1.5 rad/s^2 turn-in
/// also had drive_left's outside wheel at its 30 A ceiling for a second, and it tripped.
inline constexpr DriveProfileConfig drive_profile_normal{
    .max_linear_velocity_mps = 0.75f,
    .max_angular_velocity_radps = 1.0f,
    .max_linear_acceleration_mps2 = 0.3f,
    .max_angular_acceleration_radps2 = 1.0f,
    .max_linear_jerk_mps3 = 1.5f,
    .max_angular_jerk_radps3 = 5.0f,
    .stopping_linear_acceleration_mps2 = 0.6f,
    .stopping_angular_acceleration_radps2 = 1.5f,
    .max_centripetal_acceleration_mps2 = 0.5f,
    .max_reverse_linear_velocity_mps = 0.4f,
};

inline constexpr DriveProfileConfig drive_profile_high{
    .max_linear_velocity_mps = 1.0f,
    .max_angular_velocity_radps = 3.14159f,
    .max_linear_acceleration_mps2 = 2.0f,
    .max_angular_acceleration_radps2 = 4.0f,
};

/// @brief Gains for the push-assist system.
struct PushAssistGains {
  float dead_band_n;    // per handle; below this a handle reads as 0
  float forward_full_n; // forward force past the dead bands for linear = 1
  float turn_full_n;    // left - right past the dead bands for |angular| = 1
  float reverse_max;    // cap on backing up when the handles are pulled, 0..1
};

//---Stand-in for Alex's code---
inline constexpr PushAssistGains push_assist_gains{
    .dead_band_n = 5.0f,
    .forward_full_n = 40.0f,
    .turn_full_n = 20.0f,
    .reverse_max = 0.3f,
};
//--------------------------------

/// @brief CAN bus to the MCP266 motor controllers (TWAI peripheral).
inline constexpr int can_tx_gpio = 17;
inline constexpr int can_rx_gpio = 16;
inline constexpr std::uint32_t can_bitrate = 1000000;

/// @brief How long an SDO waits for the controller's reply. Replies take under 2 ms; a
/// short timeout keeps one lost reply (about one a minute on the chair) to two ticks of a
/// move instead of ten.
inline constexpr auto can_sdo_timeout = std::chrono::milliseconds{20};

/// @brief The MIB's CANopen heartbeat (COB-ID 0x700 + node id, state operational), sent
/// from boot for as long as the firmware runs. Each commissioned controller's heartbeat
/// consumer watches it: if it stops for can_heartbeat_timeout, an enabled drive faults
/// (measured: ~450 ms). It cannot be switched off again (writing 0 to the consumer does not
/// stop the controller watching), so the heartbeat never stops on purpose.
inline constexpr std::uint8_t can_heartbeat_node_id = 127;
inline constexpr auto can_heartbeat_period = std::chrono::milliseconds{100};
inline constexpr auto can_heartbeat_timeout = std::chrono::milliseconds{500};

/// @brief How often MibSystem's leg task reads one idle leg's encoder for the control
/// panel's status (round robin, so each of the leg_count legs every leg_count x this).
/// A moving leg's count comes from its move ticks instead.
inline constexpr auto leg_position_refresh = std::chrono::milliseconds{250};

/// @brief How often the leg task reads one MCP266's main battery voltage (Basicmicro command
/// 24, object 0x2018) for /base/battery_state, round robin over the controllers. Skipped while
/// any leg moves: a silent controller holds the leg task for can_sdo_timeout, two move ticks.
inline constexpr auto battery_read_interval = std::chrono::milliseconds{1000};

/// @brief A controller whose voltage read got no answer is not asked again for this long, so a
/// silent one costs the leg task can_sdo_timeout (and CanopenClient an error log) only this often.
/// Its reading stops being published at once.
inline constexpr auto battery_retry_after = std::chrono::seconds{30};

/// @brief A reading older than this is not published: /base/battery_state goes quiet rather than
/// repeat it. Longer than any leg move (homing allows 60 s), during which reads are skipped.
inline constexpr auto battery_stale_after = std::chrono::seconds{90};

/// @brief The chair battery, from the manufacturer listing (VISET 48V 20Ah 13S6P, charger
/// 54.6V): a 48 V nominal, 20 Ah lithium-ion e-bike pack, 13 cells in series by 6 in parallel,
/// a 30 A BMS, charged to 54.6 V (4.20 V a cell) at 2 A in about 8 h.
/// /base/battery_state reports its technology (LION) and design capacity from these.
inline constexpr std::uint8_t battery_technology = rammp::kPowerSupplyTechnologyLion;
inline constexpr float battery_design_capacity_ah = 20.0f;

/// @brief The cells' resting voltage against their own charge: a generic curve for NMC-type
/// lithium-ion cells, per cell, times the pack's 13 in series, so each point reads against the
/// datasheet's cell voltages. Full is the charger's 4.20 V a cell (54.6 V); the cells' own
/// empty is taken at 3.00 V (39.0 V). Not measured on this pack, so its middle may be off by
/// several percent. battery_curve is this with its bottom moved up to battery_empty_volts.
///
/// To replace it: any table of rested pack voltage (ascending) against charge works, as many
/// points as needed; the gauge interpolates linearly. Best is one measured on this pack:
/// charge it full, let it rest an hour, then log /base/battery_state through a discharge at a
/// steady load and read the voltage at each 10 % of the 20 Ah used.
inline constexpr float battery_series_cells = 13.0f;
inline constexpr std::array<BatteryCurvePoint, 12> battery_cell_curve{{
    {battery_series_cells * 3.00f, 0.0f},
    {battery_series_cells * 3.45f, 5.0f},
    {battery_series_cells * 3.55f, 10.0f},
    {battery_series_cells * 3.62f, 20.0f},
    {battery_series_cells * 3.67f, 30.0f},
    {battery_series_cells * 3.72f, 40.0f},
    {battery_series_cells * 3.77f, 50.0f},
    {battery_series_cells * 3.84f, 60.0f},
    {battery_series_cells * 3.92f, 70.0f},
    {battery_series_cells * 4.00f, 80.0f},
    {battery_series_cells * 4.08f, 90.0f},
    {battery_series_cells * 4.20f, 100.0f},
}};
static_assert(battery_curve_valid(battery_cell_curve),
              "battery_cell_curve: volts must rise, percent must not fall and stay in 0..100");

/// @brief The pack voltage at rest that reads 0 %: an operating floor Alex chose, not the BMS
/// cutoff (which the listing does not give). The chair ran down to 46.4-46.8 V on 2026-11-30.
/// 46.5 V is 3.58 V a cell, about 14 % of the cells' own charge. Change it here; battery_curve
/// follows.
inline constexpr float battery_empty_volts = 46.5f;

/// @brief The chair battery's voltage-to-charge curve, for /base/battery_state's percentage:
/// battery_cell_curve rescaled so battery_empty_volts is 0 % and 54.6 V is 100 %, the same
/// shape between. The gauge clamps to 0..100 % outside.
inline constexpr auto battery_curve =
    battery_curve_floored<battery_points_above(battery_cell_curve, battery_empty_volts) + 1>(
        battery_cell_curve, battery_empty_volts);
static_assert(battery_curve_valid(battery_curve),
              "battery_curve: battery_empty_volts must sit below the full point");

/// @brief A battery reading counts as at rest once no drive board and no leg has drawn
/// current for this long: the voltage has come back up from the sag. While it has not,
/// the charge holds what the last readings at rest said.
inline constexpr auto battery_rest_after = std::chrono::seconds{20};

/// @brief A drive board (any rammp::kAxes axis) draws current while its velocity or its
/// torque current is above these.
inline constexpr float battery_load_velocity_radps = 0.2f;
inline constexpr float battery_load_current_a = 2.0f;

/// @brief The charge is the median of this many readings at rest (one a second, so ~15 s).
inline constexpr std::size_t battery_median_window = 15;

/// @brief Driving this long with no pause of battery_rest_after, the charge stops holding and
/// follows the median of the readings under load: low by the sag, but not stale.
inline constexpr auto battery_rest_hold = std::chrono::minutes{10};

/// @brief The legs whose joint is positioned by a linear actuator (an EHA) on one channel of
/// a Basicmicro MCP266. Indices are part of the panel protocol.
enum class Leg : std::uint8_t {
  MAIN_RIGHT = 0,
  MAIN_LEFT,
  LEFT_CARRIAGE,
  RIGHT_CARRIAGE,
  REAR_CASTER,
};
inline constexpr std::size_t leg_count = 5;

/// @brief What the MIB writes to a leg's controller channel at boot (controller RAM only; its
/// flash keeps Motion Studio's values, which return at the next power cycle). Raw controller
/// units. What the gains mean is in components/Actuator/DESIGN.md.
struct ActuatorTuning {
  std::uint32_t position_window; ///< CiA 402 0x6067, counts. Stored: 100.
  std::uint32_t position_p;      ///< x1024: counts/s of speed command per count of error.
  std::uint32_t position_i;      ///< x1024.
  std::uint32_t position_d;      ///< x1024.
  std::uint32_t position_max_i;
  std::uint32_t position_deadband; ///< Counts.
  std::uint32_t velocity_p;        ///< 16.16.
  std::uint32_t velocity_i;        ///< 16.16.
  std::uint32_t velocity_d;        ///< 16.16.
  std::uint32_t velocity_qpps;     ///< Counts/s the velocity loop takes as full output.
  std::uint32_t profile_velocity;  ///< CiA 402 0x6081: caps the speed command; set high.
};

/// @brief One leg actuator: where it is on the bus, whether the MIB may drive it, and how.
///
/// Positions are the joint encoder's counts. The range is the travel, written to the
/// controller as its clamp; a range saved to NVS by the calibration routine overrides it at
/// boot. Kinematics (counts to wheel height) do not belong here.
struct ActuatorConfig {
  Leg leg;
  const char *name;     ///< Short name, also the NVS key prefix (11 characters max).
  std::uint8_t node_id; ///< CANopen node id of the MCP266.
  std::uint8_t channel; ///< 0 = M1, 1 = M2.
  /// False: the MIB never writes to this channel (no settings, no heartbeat consumer, no
  /// enable, no move, no stop) and refuses every move. Only explicit reads reach it.
  bool commissioned;
  std::int32_t min_counts; ///< Travel, inclusive: the controller's clamp.
  std::int32_t max_counts;
  /// Which way the EHA's stroke goes for increasing counts: +1 extends, -1 retracts, 0 not
  /// established. The two main legs are mounted mirrored and have OPPOSITE signs.
  std::int8_t stroke_sign;
  std::uint32_t max_speed;    ///< Streamed cruise speed, counts/s.
  std::uint32_t acceleration; ///< Counts/s^2, up and down.
  std::uint32_t lead_ms;      ///< Target lead: 1 / position P (P 4.0 -> 250 ms).
  std::int32_t tolerance;     ///< Counts within which the median count must settle.
  std::int32_t jog_step;      ///< Counts per increment() / decrement().
  ActuatorTuning tuning;
  bool hardware_limits;       ///< Limit switches wired to the controller.
  bool incremental_encoder;   ///< AB encoder: arbitrary count at power-up, must be homed.
  std::int8_t home_direction; ///< +1 or -1: which way the home switch lies (incremental only).
  std::int32_t home_count;    ///< Count installed at the home switch (incremental only).
};

/// @brief The right main leg's controller settings, proven on the chair on 2026-11-17
/// (docs/actuator-revamp/bench-findings.md: "1,000-count moves at 800 counts/s" and the
/// full-range check): window 10, position P 4.0 with no I/D/deadband, velocity P 1.0,
/// I 1701, QPPS 7143.
inline constexpr ActuatorTuning main_leg_tuning{
    .position_window = 10,
    .position_p = 4096,
    .position_i = 0,
    .position_d = 0,
    .position_max_i = 0,
    .position_deadband = 0,
    .velocity_p = 65536,
    .velocity_i = 1701,
    .velocity_d = 0,
    .velocity_qpps = 7143,
    .profile_velocity = 20000,
};

/// @brief NEW CHAIR BRING-UP (2026-11-19): deliberately gentle first settings for its main legs.
/// The chair's stored values (velocity P ~78,000-82,000 with QPPS 119-165, so ~1 % PWM per
/// count/s of speed error, position P ~0.1-0.15, window 100) would slam a step. These give
/// PWM = (65536/65536) / 7143 x (1.0 x error - speed): ~1.4 % per 100 counts of error, so a
/// leg may not move at all before the gains are raised on the chair.
inline constexpr ActuatorTuning bringup_tuning{
    .position_window = 10,
    .position_p = 1024,
    .position_i = 0,
    .position_d = 0,
    .position_max_i = 0,
    .position_deadband = 0,
    .velocity_p = 65536,
    .velocity_i = 1701,
    .velocity_d = 0,
    .velocity_qpps = 7143,
    .profile_velocity = 20000,
};

// Loaded new-chair legs stick-slip near the target: RC needed ~6.5 % PWM to break away while
// position P 1.5 asked ~1 % at 54 counts of error, and the velocity integral took 0.6-1 s per
// 20-40-count lurch (snorlax bench, 2026-12-02). ML stalled on sub-100-count jogs at 13.6 %
// PWM. Raise position P and triple the velocity integral so the push builds faster.
inline constexpr std::uint32_t new_chair_velocity_i = 3 * 1701;
inline constexpr auto new_chair_main_tuning = [] {
  auto tuning = bringup_tuning;
  tuning.position_p = 3072; // 3.0
  tuning.velocity_i = new_chair_velocity_i;
  return tuning;
}();
inline constexpr std::uint32_t new_chair_main_lead_ms = 333; // 1 / position P
#ifdef MIB_SNORLAX_RC_BENCH
inline constexpr std::uint32_t new_chair_main_speed = 800;
inline constexpr std::uint32_t new_chair_main_acceleration = 1000;
inline constexpr auto snorlax_rear_tuning = [] {
  auto tuning = bringup_tuning;
  tuning.position_p = 2560; // 2.5
  tuning.velocity_i = new_chair_velocity_i;
  return tuning;
}();
#else
inline constexpr std::uint32_t new_chair_main_speed = 200;
inline constexpr std::uint32_t new_chair_main_acceleration = 400;
#endif

/// @brief Placeholder for legs never tuned: all gains 0, so a leg commissioned by mistake
/// produces no output. Tune a leg (Motion Studio or the Actuator example) before
/// commissioning it.
inline constexpr ActuatorTuning untuned{
    .position_window = 10,
    .position_p = 0,
    .position_i = 0,
    .position_d = 0,
    .position_max_i = 0,
    .position_deadband = 0,
    .velocity_p = 0,
    .velocity_i = 0,
    .velocity_d = 0,
    .velocity_qpps = 7143,
    .profile_velocity = 20000,
};

// Wiring read on the chair (bench-findings.md, "Wiring and identity"): node 3 M1 = right
// main leg, node 3 M2 = left main leg, node 2 = the carriages (which channel is which is
// not yet confirmed). The main legs carry absolute encoders; the carriages incremental
// (AB) encoders on the rail and limit switches.
inline constexpr ActuatorConfig actuators[leg_count] = {
    // NEW CHAIR BRING-UP (2026-11-19). Node 3 M1 / M2 as read over Ethernet: counts ~59,580 and
    // ~60,290; stored clamps 58,000..64,000 and 60,000..66,000. Which leg each is and which way
    // +counts goes are NOT known yet: stroke_sign 0. The range is the count read +-300 (inside
    // the stored clamp) so a leg that runs the wrong way leaves it within ~300 counts. Speed
    // starts at 200 counts/s in the normal build. Widen the range through calibration.
    {.leg = Leg::MAIN_RIGHT,
     .name = "MR",
     .node_id = 3,
     .channel = 0,
     .commissioned = true,
     .min_counts = 59280,
     .max_counts = 59880,
     .stroke_sign = 0,
     .max_speed = new_chair_main_speed,
     .acceleration = new_chair_main_acceleration,
     .lead_ms = new_chair_main_lead_ms,
     .tolerance = 50,
     .jog_step = 50,
     .tuning = new_chair_main_tuning,
     .hardware_limits = false,
     .incremental_encoder = false,
     .home_direction = 0,
     .home_count = 0},
    {.leg = Leg::MAIN_LEFT,
     .name = "ML",
     .node_id = 3,
     .channel = 1,
     .commissioned = true,
     .min_counts = 60000,
     .max_counts = 60600,
     .stroke_sign = 0,
     .max_speed = new_chair_main_speed,
     .acceleration = new_chair_main_acceleration,
     .lead_ms = new_chair_main_lead_ms,
     .tolerance = 50,
     .jog_step = 50,
     .tuning = new_chair_main_tuning,
     .hardware_limits = false,
     .incremental_encoder = false,
     .home_direction = 0,
     .home_count = 0},
    // Carriages: NOT commissioned, and must never move by accident. Nothing at boot writes
    // to node 2, and homing is never automatic. Ranges and homing are placeholders.
    {.leg = Leg::LEFT_CARRIAGE,
     .name = "LCarr",
     .node_id = 2,
     .channel = 0,
     .commissioned = false,
     .min_counts = 0,
     .max_counts = 20000,
     .stroke_sign = 0,
     .max_speed = 500,
     .acceleration = 1000,
     .lead_ms = 250,
     .tolerance = 40,
     .jog_step = 100,
     .tuning = untuned,
     .hardware_limits = true,
     .incremental_encoder = true,
     .home_direction = -1,
     .home_count = 0},
    {.leg = Leg::RIGHT_CARRIAGE,
     .name = "RCarr",
     .node_id = 2,
     .channel = 1,
     .commissioned = false,
     .min_counts = 0,
     .max_counts = 20000,
     .stroke_sign = 0,
     .max_speed = 500,
     .acceleration = 1000,
     .lead_ms = 250,
     .tolerance = 40,
     .jog_step = 100,
     .tuning = untuned,
     .hardware_limits = true,
     .incremental_encoder = true,
     .home_direction = -1,
     .home_count = 0},
    // Production caster address. The default build leaves this channel read-only.
    {.leg = Leg::REAR_CASTER,
     .name = "RC",
     .node_id = 1,
     .channel = 1,
#ifdef MIB_SNORLAX_RC_BENCH
     // Snorlax only. 11,875 was the lowest of 40 released encoder samples.
     // This operating bound does not supply a count/angle calibration pair.
     .commissioned = true,
     .min_counts = 11875,
     .max_counts = 24500,
     .stroke_sign = 0,
     .max_speed = 500,
     .acceleration = 160,
     .lead_ms = 250,
     .tolerance = 25, // Counts for settling; survey level is evaluated separately by IMU.
     .jog_step = 20,
     .tuning = snorlax_rear_tuning,
#else
     .commissioned = false,
     .min_counts = 0,
     .max_counts = 0,
     .stroke_sign = 0,
     .max_speed = 0,
     .acceleration = 0,
     .lead_ms = 0,
     .tolerance = 0,
     .jog_step = 0,
     .tuning = untuned,
#endif
     .hardware_limits = false,
     .incremental_encoder = false,
     .home_direction = 0,
     .home_count = 0},
};

static_assert(
    [] {
      for (std::size_t i = 0; i < leg_count; ++i) {
        if (static_cast<std::size_t>(actuators[i].leg) != i) {
          return false;
        }
      }
      return true;
    }(),
    "actuators[] must be in Leg order: actuator_config() indexes it by Leg");

inline constexpr const ActuatorConfig &actuator_config(Leg leg) {
  return actuators[static_cast<std::size_t>(leg)];
}

/// @brief How often the seat task checks for a new seat target and, while the seat legs move,
/// reports where the seat is.
inline constexpr auto seat_task_interval = std::chrono::milliseconds{100};
inline constexpr auto seat_report_interval = std::chrono::milliseconds{500};

/// @brief A seat move that has not reached its target in this long is stopped.
inline constexpr auto seat_move_timeout = std::chrono::seconds{30};

/// @brief Floor on a seat leg's speed, as a fraction of its profile velocity, when its speed is
/// scaled down so the three legs arrive together. Too slow a speed makes the controller's
/// velocity loop cog.
inline constexpr float seat_min_speed_fraction = 0.25f;

// A zero gear ratio would make actuator degrees -> joint position divide by zero.
static_assert(seat_geometry.main_left_transmission.deg_per_unit != 0.0f);
static_assert(seat_geometry.main_right_transmission.deg_per_unit != 0.0f);
static_assert(seat_geometry.rear_caster_transmission.deg_per_unit != 0.0f);
static_assert(seat_geometry.left_carriage_transmission.deg_per_unit != 0.0f);
static_assert(seat_geometry.right_carriage_transmission.deg_per_unit != 0.0f);
} // namespace mib::config
