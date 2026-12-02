"""Fit the seat legs' count <-> arm-angle calibration to a level-height survey.

    python3 fit_seat_calibration.py docs/new-chair-bringup/data/snorlax-level-height-table-2026-12-02.json

Each survey row is a level pose: ML/MR/RC counts and the arm-base height above the floor.
base_link sits ARM_BASE_ABOVE_BASE_LINK_MM below the arm base. For a level pose each leg's arm
angle follows from the seat geometry alone (SeatKinematics' arm_deg_on_ground with up = +z):

    wheel.x * sin q + wheel.z * cos q = radius - elevation - pivot.z

The main and rear encoders sit on the swing-arm pivots, so counts are linear in arm angle; this
fits that line per leg and prints seat_count_ends / seat_leg_calibration for seat_model.hpp.
The geometry below must match mib::config::seat_geometry; the SeatControl host test checks the
result against the same rows through the C++ model.
"""
import json
import math
import sys

import numpy as np

ARM_BASE_ABOVE_BASE_LINK_MM = 355.6  # 14.0 in, Alex, 2026-12-02
# pivot z, pivot-to-wheel x, z, wheel radius (mm), from seat_model.hpp
LEGS = {
    "ML": (113.42, 318.77, -13.80, 184.06),
    "MR": (113.42, 318.77, -13.80, 184.06),
    "RC": (8.89, -209.55, 12.70, 101.07),
}
# The legs' installed count ranges (NVS on snorlax): the calibration's ends.
ENDS = {"ML": (55000, 61500), "MR": (57500, 64500), "RC": (11875, 24500)}


def level_arm_deg(leg, elevation_mm):
    pivot_z, wx, wz, radius = LEGS[leg]
    c = radius - elevation_mm - pivot_z
    r, phi = math.hypot(wx, wz), math.atan2(wz, wx)  # wx sin q + wz cos q = r sin(q + phi)
    a = math.asin(c / r)
    candidates = [((math.degrees(q) + 180) % 360) - 180 for q in (a - phi, math.pi - a - phi)]
    return min(candidates, key=abs)


def main(path):
    rows = sorted(json.load(open(path))["rows"], key=lambda r: r["counts"]["ML"])
    elevation = [r["height_mm"] - ARM_BASE_ABOVE_BASE_LINK_MM for r in rows]
    print(f"{len(rows)} rows, base_link {min(elevation):.1f}..{max(elevation):.1f} mm")
    angles = {}
    for leg in LEGS:
        q = np.array([level_arm_deg(leg, e) for e in elevation])
        counts = np.array([r["counts"][leg] for r in rows], float)
        slope, offset = np.polyfit(q, counts, 1)
        residual = counts - (offset + slope * q)
        lo, hi = ENDS[leg]
        angles[leg] = ((lo - offset) / slope, (hi - offset) / slope)
        print(f"{leg}: {slope:+.2f} counts/deg, arm {q.min():.1f}..{q.max():.1f} deg over the rows, "
              f"residual max {abs(residual).max():.0f} counts "
              f"[{', '.join(f'{x:+.0f}' for x in residual)}]")
    print("\nseat_count_ends:")
    for leg in LEGS:
        print(f"    {{{ENDS[leg][0]}, {ENDS[leg][1]}}}, // {leg}")
    print("seat_leg_calibration:")
    for name, leg in (("main_left", "ML"), ("main_right", "MR"), ("rear_caster", "RC")):
        print(f"    .{name} = {{{angles[leg][0]:.2f}f, {angles[leg][1]:.2f}f}},")


if __name__ == "__main__":
    main(sys.argv[1])
