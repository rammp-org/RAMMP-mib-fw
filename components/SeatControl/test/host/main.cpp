// Host-side checks for SeatLegMap. No ESP-IDF needed. Run: ./run.sh
#include <cstdio>
#include <cstdlib>

#include "seat_model.hpp"
#include "check_reporter.hpp"
#include "seat_leg_map.hpp"
#include "seat_group_profile.hpp"

namespace {

using mib::CountRange;
using mib::SeatLegCalibration;
using mib::SeatLegCounts;
using mib::SeatLegMap;
using mib::SeatPose;
using mib::test::near;

// The URDF arm limits, lower count at the seat-low end (wheel up): the MIBconfig.hpp default.
constexpr SeatLegCalibration urdf_ends{
    .main_left = {.arm_deg_at_min_counts = 45.0f, .arm_deg_at_max_counts = -45.0f},
    .main_right = {.arm_deg_at_min_counts = 45.0f, .arm_deg_at_max_counts = -45.0f},
    .rear_caster = {.arm_deg_at_min_counts = -45.0f, .arm_deg_at_max_counts = 45.0f},
    .main_leg_encoder_on_actuator = true,
};
constexpr CountRange range{1000, 81000};

SeatPose level(float elevation_mm) {
  return {.pitch_deg = 0.0f, .roll_deg = 0.0f, .elevation_mm = elevation_mm,
          .translation_mm = 0.0f};
}

bool within(const SeatLegCounts &c, CountRange r) {
  auto in = [&](int32_t v) { return v >= r.min && v <= r.max; };
  return in(c.main_left) && in(c.main_right) && in(c.rear_caster);
}

} // namespace

int main() {
  mib::test::CheckReporter check([](const char *line) { std::printf("%s\n", line); });
  const auto &geometry = mib::config::seat_geometry;

  auto map = SeatLegMap::create(geometry, urdf_ends, range, range, range);
  check(map.has_value(), "the URDF-limit calibration builds a map");
  if (!map) {
    std::printf("%d failure(s)\n", check.failures());
    return 1;
  }

  {
    // Level seat, 20 to 220 mm: counts stay in range and read back to the same pose.
    bool ok = true;
    for (float elevation = 20.0f; elevation <= 220.0f; elevation += 10.0f) {
      const auto counts = map->counts_for(level(elevation));
      const auto pose = counts ? map->pose_at(*counts, 0.0f) : std::nullopt;
      if (!counts || !within(*counts, range) || !pose || !near(pose->elevation_mm, elevation, 0.1f) ||
          !near(pose->pitch_deg, 0.0f, 0.01f) || !near(pose->roll_deg, 0.0f, 0.01f)) {
        std::printf("  at %.0f mm\n", elevation);
        ok = false;
      }
    }
    check(ok, "level elevation 20..220 mm: counts in range, read back within 0.1 mm");
  }

  {
    // Raising the seat lowers every wheel: toward the seat-high end of each leg's range, which
    // this calibration puts at the higher count.
    const auto low = map->counts_for(level(60.0f));
    const auto high = map->counts_for(level(160.0f));
    check(low && high && high->main_left > low->main_left && high->main_right > low->main_right &&
              high->rear_caster > low->rear_caster,
          "elevation 60 -> 160 mm: every leg's counts rise toward the seat-high end");
    check(low && high && low->main_left == low->main_right && high->main_left == high->main_right,
          "level seat: the two main legs get the same counts");
  }

  {
    // Swapping which end has the lower count mirrors the counts in the range.
    SeatLegCalibration flipped = urdf_ends;
    std::swap(flipped.main_left.arm_deg_at_min_counts, flipped.main_left.arm_deg_at_max_counts);
    const auto flipped_map = SeatLegMap::create(geometry, flipped, range, range, range);
    const auto a = map->counts_for(level(120.0f));
    const auto b = flipped_map ? flipped_map->counts_for(level(120.0f)) : std::nullopt;
    check(a && b && std::abs((a->main_left - range.min) - (range.max - b->main_left)) <= 1 &&
              a->main_right == b->main_right,
          "swapped main-left ends mirror only main left's counts");
  }

  {
    // Counts follow stroke, not arm angle, for an encoder on the linear actuator: half the
    // count span is half the stroke, which is not the middle arm angle (0 deg).
    const auto joints = map->joints_at({.main_left = 41000, .main_right = 41000, .rear_caster = 41000},
                                       0.0f);
    SeatLegCalibration on_arm = urdf_ends;
    on_arm.main_leg_encoder_on_actuator = false;
    const auto arm_map = SeatLegMap::create(geometry, on_arm, range, range, range);
    const auto arm_joints = arm_map ? arm_map->joints_at({41000, 41000, 41000}, 0.0f) : std::nullopt;
    check(joints && arm_joints && near(arm_joints->main_left_arm_deg, 0.0f, 0.01f) &&
              !near(joints->main_left_arm_deg, 0.0f, 0.5f) &&
              near(joints->rear_caster_arm_deg, 0.0f, 0.01f),
          "mid-range counts: arm 0 deg for an encoder on the arm, not for one on the actuator");
  }

  {
    // Narrower calibrated ends narrow the reachable elevations.
    SeatLegCalibration narrow = urdf_ends;
    narrow.main_left = {.arm_deg_at_min_counts = 10.0f, .arm_deg_at_max_counts = -10.0f};
    const auto narrow_map = SeatLegMap::create(geometry, narrow, range, range, range);
    const auto full = map->counts_for(level(200.0f));
    const auto refused = narrow_map ? narrow_map->counts_for(level(200.0f)) : std::nullopt;
    check(full && narrow_map && !refused,
          "an elevation past a leg's calibrated end is refused, though the URDF limits allow it");
  }

  {
    // URDF joints: arm angles in radians; each main rod is 0 at arm 0 and shorter as the arm
    // drops the wheel (arm angle down): the arm pin, behind and above the pivot, swings toward
    // the plate pin.
    const auto mid = map->counts_for(level(120.0f));
    const auto mid_joints = mid ? map->joints_at(*mid, 0.0f) : std::nullopt;
    const auto urdf = mid ? map->urdf_joints_at(*mid) : std::nullopt;
    check(mid_joints && urdf &&
              near(static_cast<float>(urdf->main_left_arm_rad),
                   mid_joints->main_left_arm_deg * 3.14159265f / 180.0f, 1e-5f) &&
              near(static_cast<float>(urdf->rear_caster_arm_rad),
                   mid_joints->rear_caster_arm_deg * 3.14159265f / 180.0f, 1e-5f),
          "URDF joints: arm angles are joints_at()'s, in radians");

    const auto low = map->counts_for(level(20.0f));
    const auto high = map->counts_for(level(220.0f));
    const auto urdf_low = low ? map->urdf_joints_at(*low) : std::nullopt;
    const auto urdf_high = high ? map->urdf_joints_at(*high) : std::nullopt;
    check(urdf_low && urdf_high && urdf_high->main_left_rod_m < urdf_low->main_left_rod_m &&
              urdf_high->main_left_rod_m == urdf_high->main_right_rod_m &&
              urdf_low->main_left_rod_m > -0.1 && urdf_high->main_left_rod_m < 0.1,
          "URDF joints: the main rods retract as the seat rises, inside the URDF's +-0.1 m");
    if (urdf_low && urdf_high) {
      std::printf("  main rod at 20 mm: %.4f m (arm %.3f rad); at 220 mm: %.4f m (arm %.3f rad)\n",
                  urdf_low->main_left_rod_m, urdf_low->main_left_arm_rad,
                  urdf_high->main_left_rod_m, urdf_high->main_left_arm_rad);
    }
  }

  check(!map->counts_for(level(1000.0f)), "elevation 1000 mm is refused");
  check(!SeatLegMap::create(geometry, urdf_ends, {5000, 5000}, range, range),
        "an empty range is refused");
  {
    SeatLegCalibration same = urdf_ends;
    same.rear_caster = {.arm_deg_at_min_counts = 0.0f, .arm_deg_at_max_counts = 0.0f};
    check(!SeatLegMap::create(geometry, same, range, range, range),
          "equal end angles are refused");
  }
  check(SeatLegMap::create(geometry, mib::config::seat_leg_calibration, range, range, range)
            .has_value(),
        "the configured angle pairs build a map with valid count endpoints");

  {
    // Snorlax's 8 level rows (docs/new-chair-bringup/data/snorlax-level-height-table-2026-12-02):
    // counts as surveyed, base_link height = arm base - 355.6 mm. The configured calibration
    // must reproduce them: the firmware's height commands go to these poses.
    struct Row {
      SeatLegCounts counts;
      float elevation_mm;
    };
    constexpr Row rows[] = {
        {{56118, 62867, 17669}, 190.5f}, {{56599, 62502, 17263}, 177.8f},
        {{57180, 61895, 16128}, 165.1f}, {{57590, 61438, 15339}, 155.6f},
        {{58249, 60751, 14226}, 137.2f}, {{58667, 60192, 13456}, 127.0f},
        {{59228, 59636, 12665}, 111.1f}, {{59665, 59257, 12240}, 101.6f},
    };
    const auto &ends = mib::config::seat_count_ends;
    const auto snorlax =
        SeatLegMap::create(geometry, mib::config::seat_leg_calibration, {ends[0].min, ends[0].max},
                           {ends[1].min, ends[1].max}, {ends[2].min, ends[2].max});
    check(snorlax.has_value(), "the configured seat calibration builds a map");
    bool counts_ok = true, pose_ok = true;
    for (const auto &row : rows) {
      const auto counts = snorlax ? snorlax->counts_for(level(row.elevation_mm)) : std::nullopt;
      // The surveyed rows' scatter about the fit (levelled by IMU to ~0.3 deg).
      if (!counts || std::abs(counts->main_left - row.counts.main_left) > 75 ||
          std::abs(counts->main_right - row.counts.main_right) > 120 ||
          std::abs(counts->rear_caster - row.counts.rear_caster) > 350) {
        counts_ok = false;
      }
      // Reported height uses all three wheels, so RC's scatter (row 2: +324 counts) shows here.
      const auto pose = snorlax ? snorlax->pose_at(row.counts, 0.0f) : std::nullopt;
      if (!pose || !near(pose->elevation_mm, row.elevation_mm, 4.0f) ||
          !near(pose->pitch_deg, 0.0f, 0.6f) || !near(pose->roll_deg, 0.0f, 0.6f)) {
        pose_ok = false;
      }
      std::printf("  %.1f mm: counts %d/%d/%d (surveyed %d/%d/%d); surveyed counts read "
                  "%.1f mm pitch %.2f roll %.2f\n",
                  row.elevation_mm, counts ? counts->main_left : 0, counts ? counts->main_right : 0,
                  counts ? counts->rear_caster : 0, row.counts.main_left, row.counts.main_right,
                  row.counts.rear_caster, pose ? pose->elevation_mm : 0.0f,
                  pose ? pose->pitch_deg : 0.0f, pose ? pose->roll_deg : 0.0f);
    }
    check(counts_ok, "each surveyed height maps to its row's counts (75/120/350)");
    check(pose_ok,
          "each row's counts read back its height within 4 mm (RC scatter), level within 0.6 deg");
    check(snorlax && !snorlax->counts_for(level(300.0f)),
          "a height past the legs' travel is refused");
  }

  check(!map->pose_at({range.min - 1, range.min, range.max}, 0),
        "out-of-calibration encoder count cannot produce measured height");
  check(!map->counts_for(level(std::numeric_limits<float>::infinity())),
        "non-finite elevation cannot produce a group target");

  std::array<mib::SeatAxisTravel, 3> axes{{
      {0, 100, -200, 200, 2, 20, 400},
      {0, -50, -200, 200, 2, 100, 50},
      {2, 3, -200, 200, 2, 10, 10},
  }};
  const auto plan = mib::seat_group_profile(axes);
  check(plan && (*plan)[0].velocity == 20 && (*plan)[1].velocity == 10 &&
            (*plan)[0].acceleration == 100 && (*plan)[1].acceleration == 50,
        "common normalized profile honors independent speed and acceleration limits");
  check(plan && (*plan)[2].velocity == 0, "axis already within tolerance stays disabled");
  axes[0].to = 201;
  check(!mib::seat_group_profile(axes), "any target outside its live clamp refuses the group");
  axes[0].to = axes[0].from;
  axes[1].to = axes[1].from;
  const auto hold = mib::seat_group_profile(axes);
  check(hold && (*hold)[0].velocity == 0 && (*hold)[1].velocity == 0 && (*hold)[2].velocity == 0,
        "all axes at target complete without enabling");
  axes[2].max_acceleration = 0;
  check(!mib::seat_group_profile(axes), "incomplete profile refuses the entire group");

  std::printf("%d failure(s)\n", check.failures());
  return check.failures() == 0 ? 0 : 1;
}
