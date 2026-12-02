"""Figures for the snorlax seat calibration (PR #97). Run from the repo root:

    python3 docs/new-chair-bringup/figures/seat-calibration/make_figures.py <path to alex_style dir>

Reads the survey JSON, fits as tools/mib_panel/bench/fit_seat_calibration.py does, runs the
SeatControl host test for the C++ map's readback, and writes PNGs and the plotted numbers as CSV
next to this script.
"""
import csv
import json
import re
import subprocess
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, sys.argv[1])
sys.path.insert(0, "tools/mib_panel/bench")
import alex_style as ax  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402
from fit_seat_calibration import ARM_BASE_ABOVE_BASE_LINK_MM, LEGS, level_arm_deg  # noqa: E402

OUT = Path(__file__).parent
SURVEY = "docs/new-chair-bringup/data/snorlax-level-height-table-2026-12-02.json"
rows = sorted(json.load(open(SURVEY))["rows"], key=lambda r: r["counts"]["ML"])
elev = np.array([r["height_mm"] - ARM_BASE_ABOVE_BASE_LINK_MM for r in rows])
fit = {}
for leg in LEGS:
    q = np.array([level_arm_deg(leg, e) for e in elev])
    n = np.array([r["counts"][leg] for r in rows], float)
    slope, offset = np.polyfit(q, n, 1)
    fit[leg] = (slope, offset, n - (offset + slope * q))

# C++ readback: the SeatControl host test prints each row through the configured SeatLegMap.
test = subprocess.run(["bash", "components/SeatControl/test/host/run.sh"], capture_output=True,
                      text=True, check=True).stdout
pat = re.compile(r"\s+([\d.]+) mm: counts (\d+)/(\d+)/(\d+) \(surveyed (\d+)/(\d+)/(\d+)\); "
                 r"surveyed counts read ([\d.-]+) mm pitch ([\d.-]+) roll ([\d.-]+)")
readback = {float(m[1]): m for m in pat.finditer(test)}

with open(OUT / "seat-calibration.csv", "w", newline="") as f:
    w = csv.writer(f)
    w.writerow(["row", "ml", "mr", "rc", "arm_base_mm", "base_link_mm", "ml_resid_counts",
                "mr_resid_counts", "rc_resid_counts", "cpp_cmd_ml", "cpp_cmd_mr", "cpp_cmd_rc",
                "cpp_read_mm", "cpp_read_pitch_deg", "cpp_read_roll_deg"])
    for i, r in enumerate(rows):
        m = readback[round(float(elev[i]), 1)]
        w.writerow([r["label"], r["counts"]["ML"], r["counts"]["MR"], r["counts"]["RC"],
                    r["height_mm"], round(elev[i], 1)] +
                   [round(fit[leg][2][i]) for leg in LEGS] +
                   [m[2], m[3], m[4], m[8], m[9], m[10]])

ax.use("dark")
p = ax.colors()

# 1. Height against ML: measured rows and the fitted model.
fig, a = plt.subplots(figsize=(7.5, 4.2))
slope, offset, _ = fit["ML"]
e_line = np.linspace(95, 200, 200)
ml_line = offset + slope * np.array([level_arm_deg("ML", e) for e in e_line])
a.plot(ml_line, e_line, color=p["series"][0], label="Fitted model")
a.plot([r["counts"]["ML"] for r in rows], elev, "o", color=p["series"][1], markersize=6,
       label="Tape measured")
a.set_xlabel("Left main leg (ML) encoder, counts")
a.set_ylabel("base_link above floor, mm")
a.legend(loc="upper right", frameon=False)
ax.title(a, "Seat height against ML counts",
         "8 level rows, snorlax, 2026-12-02. Model: URDF geometry plus a fitted line per leg.")
ax.save(fig, OUT / "height-vs-ml.png")

# 2. Fit residual per row, per leg.
fig, a = plt.subplots(figsize=(7.5, 4.2))
order = np.argsort(elev)  # left to right, so labels sit at the right end
for i, leg in enumerate(LEGS):
    a.plot(elev[order], fit[leg][2][order], "-o", color=p["series"][i], markersize=4, label=leg)
a.axhline(0, color=p["muted"], linewidth=1)
a.set_xlabel("base_link above floor, mm")
a.set_ylabel("Surveyed minus fitted, counts")
ax.label_lines(a)
ax.title(a, "Fit residual per row",
         "About 225 counts per degree of arm. RC carries the IMU levelling noise (~0.3 deg).")
ax.save(fig, OUT / "fit-residuals.png")

# 3. What the firmware's C++ map reads back from each row's surveyed counts.
fig, a = plt.subplots(figsize=(7.5, 4.2))
rb = [readback[round(float(e), 1)] for e in elev[order]]
a.plot(elev[order], [float(m[8]) - float(m[1]) for m in rb], "-o", color=p["series"][0], markersize=4,
       label="Height error, mm")
a.axhline(0, color=p["muted"], linewidth=1)
a.set_xlabel("base_link above floor, mm")
a.set_ylabel("Reported minus measured height, mm")
ax.ref_line(a, 4.0, "host test limit 4 mm")
ax.ref_line(a, -4.0, "host test limit -4 mm")
ax.title(a, "Firmware readback of the surveyed rows",
         "SeatLegMap::pose_at on each row's counts. Pitch and roll read within 0.26 deg.")
ax.save(fig, OUT / "readback-height-error.png")
print("wrote", sorted(x.name for x in OUT.iterdir()))

# 4. The ROS 2 command: /rammp/seat_command to 137.2 mm, as the MIB reported it.
ros = list(csv.DictReader(open("docs/new-chair-bringup/data/ros-seat-command-137mm-2026-12-02.csv")))
fig, a = plt.subplots(figsize=(7.5, 4.2))
a.plot([float(r["t_s"]) for r in ros], [float(r["reported_elevation_mm"]) for r in ros],
       color=p["series"][0], label="Reported by the MIB")
ax.ref_line(a, 137.2, "commanded 137.2 mm, tape 19.4 in at the arm base", status="good")
a.set_xlabel("Time from the first ROS 2 message, s")
a.set_ylabel("base_link above floor, mm")
ax.title(a, "Seat height from a ROS 2 SeatCommand",
         "ros2 topic pub /rammp/seat_command at 1 Hz; the move starts at the first matched message.")
ax.save(fig, OUT / "ros-seat-command.png")
