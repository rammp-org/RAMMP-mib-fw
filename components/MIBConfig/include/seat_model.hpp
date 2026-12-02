#pragma once

#include <array>
#include <cstdint>

#include "seat_geometry.hpp"

namespace mib::config {

/// @brief Seat kinematics geometry (millimetres, degrees).
///
/// Derived from the Demo-Software URDF
/// (core/rammp_prototype_description/urdf/rammp_prototype_base.urdf), converted to millimetres.
/// Chassis frame = rammp base frame (URDF root link): x forward, y left, z up.
/// Each comment names the URDF joint(s) a number comes from.
inline constexpr SeatGeometry seat_geometry{
    .main_left =
        {
            // dw_main_plate_l origin + motor_swing_arm_l origin
            .pivot_mm = {.x_mm = 166.82f, .y_mm = 182.00f, .z_mm = 113.42f},
            // drive_motor_l origin + drive_wheel_l origin
            .pivot_to_wheel_mm = {.x_mm = 318.77f, .y_mm = 119.54f, .z_mm = -13.80f},
            .wheel_radius_mm = 184.06f, // drive_wheel_l collision cylinder
            .min_arm_deg = -45.0f,      // motor_swing_arm_l limits
            .max_arm_deg = 45.0f,
        },
    .main_right =
        {
            // dw_main_plate_r origin + motor_swing_arm_r origin
            .pivot_mm = {.x_mm = 166.82f, .y_mm = -187.12f, .z_mm = 113.42f},
            // drive_motor_r origin + drive_wheel_r origin
            .pivot_to_wheel_mm = {.x_mm = 318.77f, .y_mm = -119.55f, .z_mm = -13.80f},
            .wheel_radius_mm = 184.06f, // drive_wheel_r collision cylinder
            .min_arm_deg = -45.0f,      // motor_swing_arm_r limits
            .max_arm_deg = 45.0f,
        },
    .rear_caster =
        {
            // rear_caster_arm_mount origin + rear_caster_swing_arm origin
            .pivot_mm = {.x_mm = -31.75f, .y_mm = 0.11f, .z_mm = 8.89f},
            // rear_casteer_wheel_l / rear_caster_wheel_r origins, y averaged to one wheel
            .pivot_to_wheel_mm = {.x_mm = -209.55f, .y_mm = 0.0f, .z_mm = 12.70f},
            .wheel_radius_mm = 101.07f, // rear_caster_wheel_r collision cylinder
            .min_arm_deg = -45.0f,      // rear_caster_swing_arm limits
            .max_arm_deg = 45.0f,
        },

    // Pins relative to the swing-arm pivot, in the arm's (x, z) plane.
    // Arm pin: motor_elevator_l origin. Plate pin: motor_elevator_pivot_l origin.
    // TODO(bench): confirm the plate pin from CAD. motor_elevator_rod_link_l is the other
    // candidate (50.8 mm higher) and changes stroke by up to ~13 mm at the ends of travel.
    // TODO(bench): retracted length. Placeholder = pin-to-pin length at arm angle −45°,
    // to 0.01 mm (287.5836).
    .main_left_linkage =
        {
            .arm_pin_x_mm = -103.72f,
            .arm_pin_z_mm = 126.68f,
            .plate_pin_x_mm = 298.85f,
            .plate_pin_z_mm = 109.69f,
            .retracted_length_mm = 287.58f,
        },
    .main_right_linkage =
        {
            .arm_pin_x_mm = -103.72f,
            .arm_pin_z_mm = 126.68f,
            .plate_pin_x_mm = 298.85f,
            .plate_pin_z_mm = 109.69f,
            .retracted_length_mm = 287.58f,
        },

    // dw_main_plate_l / dw_main_plate_r limits.
    // TODO(bench): Demo-Software's calibrated carriage range was 0–300 mm.
    .min_carriage_mm = -400.0f,
    .max_carriage_mm = 400.0f,

    // Ground clearance of the swing-arm pivots, from the pivot heights above. 0 only keeps the
    // pivots themselves out of the floor (with a level seat, elevation down to -8.89 mm, the rear
    // caster pivot's height).
    // TODO(bench): measure the lowest chassis / carriage-plate point below each pivot and the
    // margin wanted, and raise this to match.
    .min_pivot_clearance_mm = 0.0f,

    // TODO(bench): every transmission below is a placeholder (1 mm per rev, 1:1, no offset)
    // until the actuator lead, gear ratios and directions are measured.
    .main_left_transmission = Transmission::linear(1.0f, 1.0f),
    .main_right_transmission = Transmission::linear(1.0f, 1.0f),
    // Encoder sits after the shock, on the swing arm: 1:1 is real; sign and offset are not.
    .rear_caster_transmission = Transmission::rotary(1.0f),
    .left_carriage_transmission = Transmission::linear(1.0f, 1.0f),
    .right_carriage_transmission = Transmission::linear(1.0f, 1.0f),
};

// Snorlax seat calibration, fitted to the 8-row level-height survey of 2026-12-02
// (docs/new-chair-bringup/data/snorlax-level-height-table-2026-12-02.json, fit by
// tools/mib_panel/bench/fit_seat_calibration.py). For each level row the geometry above gives
// each leg's arm angle at the measured base_link height (arm base - 355.6 mm); counts fit a
// line in arm angle per leg (~4.4-4.7 deg per 1000 counts on all three pivot encoders). Over the
// rows: ML residual <= 55 counts, MR <= 98, RC <= 324 (the IMU levelling noise, ~0.3 deg);
// height from ML within 1.5 mm. Tilted poses are extrapolated, not measured.
// Ends are the legs' installed ranges (NVS), so the arms' travel is the installed travel.
struct SeatCountEnds { std::int32_t min{}, max{}; };
inline constexpr std::array<SeatCountEnds, 3> seat_count_ends{{
    {55000, 61500}, // ML
    {57500, 64500}, // MR
    {11875, 24500}, // RC
}};
inline constexpr SeatLegCalibration seat_leg_calibration{
    .main_left = {-24.85f, 5.62f},
    .main_right = {4.67f, -26.47f},
    .rear_caster = {5.18f, 60.92f},
    .main_leg_encoder_on_actuator = false,
};
// The carriages (node 2) are never commissioned and were wherever they sit during the survey.
// A carriage offset does not change a level pose's heights, so the fit absorbs it; it only
// skews tilted poses, which are approximate anyway.
inline constexpr bool seat_carriages_fixed_at_zero = true;

/// @brief Elevation commands are limited to the surveyed span (base_link above the floor).
inline constexpr float seat_min_elevation_mm = 101.6f;
inline constexpr float seat_max_elevation_mm = 190.5f;

} // namespace mib::config
