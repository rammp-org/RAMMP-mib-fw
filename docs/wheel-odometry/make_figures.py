"""Wheel odometry pose: raw hall angle against WheelAngleFilter, in simulation.

Run from the repo root, after `idf.py reconfigure` (or any build) has fetched the espp headers:

    python3 docs/wheel-odometry/make_figures.py <alex_style dir> <espp checkout>

The espp checkout supplies components/filters (KalmanFilter, the prior art compared here),
which the firmware does not depend on. Builds sim/odom_sim.cpp against the firmware's own
DiffDriveOdometry, WheelAngleFilter and MIBconfig.hpp, runs the walking-pace and HIGH
profile scenarios, sweeps the filter's time constant and far gain, and writes the figures
(PNG) and the plotted numbers (CSV) next to this script.
"""
import csv
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
FIG = HERE / "figures"
DATA = HERE / "data"


def build(espp: Path, out: Path) -> Path:
    m = ROOT / "managed_components"
    if not (m / "espp__logger").is_dir():
        sys.exit("espp headers not found; run 'idf.py reconfigure' in the repo root")
    comp = ROOT / "components"
    inc = ["DifferentialDrive", "MIBConfig", "Arbiter", "BatteryGauge"]
    cmd = ["c++", "-std=c++20", "-O2", "-Wall", "-Wextra", "-Wshadow", "-Werror",
           "-DSIM_ESPP_KALMAN"]
    cmd += [f"-I{comp / c / 'include'}" for c in inc]
    cmd += [f"-I{ROOT / 'external/rammp-rtps/components/rammp_rtps_messages/include'}",
            f"-I{comp / 'BatteryGauge/test/host/stub'}",
            f"-I{m / 'espp__base_component/include'}", f"-I{m / 'espp__logger/include'}",
            f"-I{m / 'espp__format/include'}", "-isystem", str(m / "espp__format/detail/fmt/include"),
            f"-I{espp / 'components/filters/include'}", f"-I{espp / 'components/math/include'}",
            str(HERE / "sim/odom_sim.cpp"),
            str(comp / "DifferentialDrive/src/diff_drive_odometry.cpp"),
            str(comp / "DifferentialDrive/src/wheel_angle_filter.cpp"), "-o", str(out)]
    subprocess.run(cmd, check=True)
    return out


def load(path: Path) -> dict:
    with open(path) as f:
        rows = list(csv.reader(f))
    head, body = rows[0], np.array(rows[1:], float)
    return {h: body[:, i] for i, h in enumerate(head)}


def run(sim: Path, scenario: str, tmp: Path, tau=None, gain=None, reports=False) -> dict:
    ticks = tmp / f"{scenario}-ticks.csv"
    rep = tmp / f"{scenario}-reports.csv" if reports else "-"
    args = [str(sim), scenario, str(ticks), str(rep)]
    if tau is not None:
        args += [str(tau), str(gain)]
    subprocess.run(args, check=True)
    d = load(ticks)
    if reports:
        d["reports"] = load(rep)
    return d


def wrap(a):
    return np.remainder(a + np.pi, 2 * np.pi) - np.pi


def pose_rate(t, x, y, yaw):
    """Forward speed along the heading and yaw rate, from consecutive published poses."""
    dt = np.diff(t)
    v = (np.diff(x) * np.cos(yaw[1:]) + np.diff(y) * np.sin(yaw[1:])) / dt
    return v, wrap(np.diff(yaw)) / dt


def metrics(d: dict, name: str) -> dict:
    """name: raw, fused, kalman. Each against the truth at its own stamp."""
    if name == "raw":
        t, tx, ty, tyaw = d["raw_stamp_s"], d["truth_raw_x"], d["truth_raw_y"], d["truth_raw_yaw"]
        tv, tw = d["truth_raw_v"], d["truth_raw_w"]
    else:
        t, tx, ty, tyaw = d["fused_stamp_s"], d["truth_x"], d["truth_y"], d["truth_yaw"]
        tv, tw = d["truth_v"], d["truth_w"]
    x, y, yaw = d[f"{name}_x"], d[f"{name}_y"], d[f"{name}_yaw"]
    v, w = pose_rate(t, x, y, yaw)
    moving = (np.abs(tv[1:]) > 1e-3) | (np.abs(tw[1:]) > 1e-3)
    still = (np.diff(x) == 0) & (np.diff(y) == 0) & (np.diff(yaw) == 0)
    return {
        "still_pct": 100 * np.mean(still[moving]),
        "pos_err_mm": 1000 * np.max(np.hypot(x - tx, y - ty)),
        "yaw_err_deg": np.degrees(np.max(np.abs(wrap(yaw - tyaw)))),
        "rate_jump_mps": np.max(np.abs(np.diff(v))),
        "yaw_rate_jump_degps": np.degrees(np.max(np.abs(np.diff(w)))),
        "rate_rms_mps": np.sqrt(np.mean((v - tv[1:])[moving] ** 2)),
        "yaw_rate_rms_degps": np.degrees(np.sqrt(np.mean((w - tw[1:])[moving] ** 2))),
    }


def reference(d: dict) -> dict:
    """The twist as published, and the truth's own sample-to-sample change."""
    moving = (np.abs(d["truth_v"]) > 1e-3) | (np.abs(d["truth_w"]) > 1e-3)
    return {
        "twist_jump_mps": np.max(np.abs(np.diff(d["twist_v"]))),
        "twist_yaw_jump_degps": np.degrees(np.max(np.abs(np.diff(d["twist_w"])))),
        "twist_rms_mps": np.sqrt(np.mean((d["twist_v"] - d["truth_v"])[moving] ** 2)),
        "truth_jump_mps": np.max(np.abs(np.diff(d["truth_v"]))),
        "truth_yaw_jump_degps": np.degrees(np.max(np.abs(np.diff(d["truth_w"])))),
    }


def write_csv(path: Path, columns: dict):
    keys = list(columns)
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(keys)
        for row in zip(*(columns[k] for k in keys)):
            w.writerow([f"{v:.6g}" if isinstance(v, (float, np.floating)) else v for v in row])


def main():
    sys.path.insert(0, sys.argv[1])
    import alex_style as ax
    import matplotlib.pyplot as plt

    espp = Path(sys.argv[2])
    tmp = Path(tempfile.mkdtemp())
    sim = build(espp, tmp / "odom_sim")
    FIG.mkdir(exist_ok=True)
    DATA.mkdir(exist_ok=True)

    # 1. Tuning: sweep the time constant and far gain over both scenarios.
    taus = (0.25, 0.5, 0.75, 1.0, 1.5, 2.0, 3.0)
    gains = (0.0, 4.0, 16.0)
    sweep = []
    for scenario in ("walk", "high"):
        for tau in taus:
            for gain in gains:
                m = metrics(run(sim, scenario, tmp, tau, gain), "fused")
                sweep.append({"scenario": scenario, "tau_s": tau, "far_gain": gain, **m})
    write_csv(DATA / "tuning-sweep.csv", {k: [r[k] for r in sweep] for k in sweep[0]})

    # 2. The shipped constants, raw against fused, and espp's KalmanFilter for comparison.
    walk = run(sim, "walk", tmp)
    high = run(sim, "high", tmp)
    summary = []
    for scenario, d in (("walk", walk), ("high", high)):
        for name in ("raw", "fused", "kalman"):
            summary.append({"scenario": scenario, "estimate": name, **metrics(d, name)})
        ref = reference(d)
        summary.append({"scenario": scenario, "estimate": "twist",
                        "rate_jump_mps": ref["twist_jump_mps"],
                        "yaw_rate_jump_degps": ref["twist_yaw_jump_degps"],
                        "rate_rms_mps": ref["twist_rms_mps"]})
        summary.append({"scenario": scenario, "estimate": "truth",
                        "rate_jump_mps": ref["truth_jump_mps"],
                        "yaw_rate_jump_degps": ref["truth_yaw_jump_degps"]})
    cols = ["scenario", "estimate", "still_pct", "pos_err_mm", "yaw_err_deg", "rate_jump_mps",
            "yaw_rate_jump_degps", "rate_rms_mps", "yaw_rate_rms_degps"]
    write_csv(DATA / "summary.csv", {c: [r.get(c, "") for r in summary] for c in cols})
    for r in summary:
        print(" ".join(f"{k}={v:.4g}" if isinstance(v, float) else f"{k}={v}"
                       for k, v in r.items()))
    for name, d in (("walk", walk), ("high", high)):
        write_csv(DATA / f"{name}-ticks.csv", d)

    ax.use("dark")
    p = ax.colors()
    c_truth, c_raw, c_fused, c_other = p["series"][0], p["series"][1], p["series"][2], p["series"][3]

    def window(d, key, lo, hi):
        t = d[key]
        return (t >= lo) & (t <= hi)

    # Pose x at a crawl.
    fig, a = plt.subplots(figsize=(7.5, 4.2))
    lo, hi = 2.0, 4.0
    k = window(walk, "raw_stamp_s", lo, hi)
    a.plot(walk["raw_stamp_s"][k], 1000 * walk["truth_raw_x"][k], color=c_truth, label="Truth")
    a.step(walk["raw_stamp_s"][k], 1000 * walk["raw_x"][k], where="post", color=c_raw,
           label="Raw hall angle")
    k = window(walk, "fused_stamp_s", lo, hi)
    a.step(walk["fused_stamp_s"][k], 1000 * walk["fused_x"][k], where="post", color=c_fused,
           label="Filtered")
    ax.label_lines(a)
    a.set_xlabel("Time, s")
    a.set_ylabel("Pose x, mm")
    ax.title(a, "Pose at 0.05 m/s", "/base/odom x at each 19.5 Hz sample, against the true path")
    ax.save(fig, FIG / "pose-x-crawl.png", dpi=160, bbox_inches="tight")
    plt.close(fig)

    # Yaw in the turn.
    fig, a = plt.subplots(figsize=(7.5, 4.2))
    lo, hi = 17.0, 21.0
    k = window(walk, "raw_stamp_s", lo, hi)
    a.plot(walk["raw_stamp_s"][k], np.degrees(walk["truth_raw_yaw"][k]), color=c_truth,
           label="Truth")
    a.step(walk["raw_stamp_s"][k], np.degrees(walk["raw_yaw"][k]), where="post", color=c_raw,
           label="Raw hall angle")
    k = window(walk, "fused_stamp_s", lo, hi)
    a.step(walk["fused_stamp_s"][k], np.degrees(walk["fused_yaw"][k]), where="post",
           color=c_fused, label="Filtered")
    ax.label_lines(a)
    a.set_xlabel("Time, s")
    a.set_ylabel("Yaw, deg")
    ax.title(a, "Heading turning in place at 0.12 rad/s",
             "/base/odom yaw at each sample; one hall step is 0.87 deg of heading")
    ax.save(fig, FIG / "yaw-turn.png", dpi=160, bbox_inches="tight")
    plt.close(fig)

    # Pose rate against twist: forward speed, then yaw rate.
    raw_v, raw_w = pose_rate(walk["raw_stamp_s"], walk["raw_x"], walk["raw_y"], walk["raw_yaw"])
    fus_v, fus_w = pose_rate(walk["fused_stamp_s"], walk["fused_x"], walk["fused_y"],
                             walk["fused_yaw"])
    write_csv(DATA / "walk-pose-rate.csv", {
        "raw_stamp_s": walk["raw_stamp_s"][1:], "raw_v": raw_v, "raw_w": raw_w,
        "fused_stamp_s": walk["fused_stamp_s"][1:], "fused_v": fus_v, "fused_w": fus_w,
        "twist_v": walk["twist_v"][1:], "twist_w": walk["twist_w"][1:],
        "truth_v": walk["truth_v"][1:], "truth_w": walk["truth_w"][1:]})
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(7.5, 7.2))
    tr, tf = walk["raw_stamp_s"][1:], walk["fused_stamp_s"][1:]
    for a, raw_r, fus_r, twist, truth, lo, hi, unit, scale in (
            (a1, raw_v, fus_v, walk["twist_v"][1:], walk["truth_v"][1:], 0.5, 16.5,
             "Forward speed, m/s", 1.0),
            (a2, raw_w, fus_w, walk["twist_w"][1:], walk["truth_w"][1:], 16.5, 27.0,
             "Yaw rate, deg/s", 180 / np.pi)):
        kr, kf = (tr >= lo) & (tr <= hi), (tf >= lo) & (tf <= hi)
        a.plot(tr[kr], scale * raw_r[kr], color=c_raw, linewidth=1.0, label="Raw pose rate")
        a.plot(tf[kf], scale * twist[kf], color=c_other, label="Twist")
        a.plot(tf[kf], scale * fus_r[kf], color=c_fused, label="Filtered pose rate")
        a.plot(tf[kf], scale * truth[kf], color=c_truth, linestyle=(0, (4, 3)), label="Truth")
        a.set_xlabel("Time, s")
        a.set_ylabel(unit)
        ax.label_lines(a)
    ax.title(a1, "Pose rate against twist",
             "Pose differenced between consecutive /base/odom samples; the filtered rate "
             "lies on the twist")
    ax.title(a2, "Yaw rate in the turn", "Same, for heading")
    fig.tight_layout()
    ax.save(fig, FIG / "pose-rate.png", dpi=160, bbox_inches="tight")
    plt.close(fig)

    # Error against truth, whole walk.
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(7.5, 7.2))
    for name, color, label, tkey, xkey in (
            ("raw", c_raw, "Raw hall angle", "raw_stamp_s", "truth_raw"),
            ("fused", c_fused, "Filtered", "fused_stamp_s", "truth")):
        t = walk[tkey]
        err = np.hypot(walk[f"{name}_x"] - walk[f"{xkey}_x"], walk[f"{name}_y"] - walk[f"{xkey}_y"])
        yaw = np.degrees(wrap(walk[f"{name}_yaw"] - walk[f"{xkey}_yaw"]))
        a1.plot(t, 1000 * err, color=color, label=label, linewidth=1.5)
        a2.plot(t, yaw, color=color, label=label, linewidth=1.5)
    for a, unit in ((a1, "Position error, mm"), (a2, "Yaw error, deg")):
        a.set_xlabel("Time, s")
        a.set_ylabel(unit)
        ax.label_lines(a)
    ax.title(a1, "Error against truth", "Walking-pace run: 0.05, 0.15 m/s, stop, turn 0.12 rad/s, "
             "reverse")
    ax.title(a2, "Heading error", "Each estimate against the truth at its own stamp")
    fig.tight_layout()
    ax.save(fig, FIG / "error.png", dpi=160, bbox_inches="tight")
    plt.close(fig)

    # HIGH profile: the far gain against a linear filter (espp KalmanFilter).
    fig, a = plt.subplots(figsize=(7.5, 4.2))
    for name, color, label, tkey, xkey in (
            ("raw", c_raw, "Raw hall angle", "raw_stamp_s", "truth_raw"),
            ("kalman", c_other, "espp KalmanFilter", "fused_stamp_s", "truth"),
            ("fused", c_fused, "Filtered", "fused_stamp_s", "truth")):
        err = np.hypot(high[f"{name}_x"] - high[f"{xkey}_x"], high[f"{name}_y"] - high[f"{xkey}_y"])
        a.plot(high[tkey], 1000 * err, color=color, label=label, linewidth=1.5)
    ax.label_lines(a)
    a.set_xlabel("Time, s")
    a.set_ylabel("Position error, mm")
    ax.title(a, "HIGH profile: 2 m/s^2 to 1 m/s, then a 3.14 rad/s spin",
             "The boards' speed lags hard acceleration. espp's KalmanFilter at the same 1.5 s "
             "has no far term")
    ax.save(fig, FIG / "high-profile-error.png", dpi=160, bbox_inches="tight")
    plt.close(fig)

    # Tuning.
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(7.5, 7.2))
    for gain, color in zip(gains, (c_truth, c_fused, c_raw)):
        rows = [r for r in sweep if r["far_gain"] == gain]
        walk_rows = [r for r in rows if r["scenario"] == "walk"]
        high_rows = [r for r in rows if r["scenario"] == "high"]
        a1.plot(taus, [r["yaw_rate_rms_degps"] for r in walk_rows], color=color,
                marker="o", markersize=4, label=f"far gain {gain:g}")
        a2.plot(taus, [r["pos_err_mm"] for r in high_rows], color=color, marker="o",
                markersize=4, label=f"far gain {gain:g}")
    for a in (a1, a2):
        a.axvline(1.5, color=p["muted"], linestyle=(0, (2, 4)), linewidth=1)
        a.set_xlabel("Time constant, s")
        ax.label_lines(a)
    a1.set_ylabel("Yaw rate error RMS, deg/s")
    a2.set_ylabel("Max position error, mm")
    ax.title(a1, "Smoothness at walking pace", "Pose yaw rate against truth while moving; "
             "dotted: the shipped 1.5 s")
    ax.title(a2, "Accuracy on the HIGH profile", "Worst position error against truth")
    fig.tight_layout()
    ax.save(fig, FIG / "tuning.png", dpi=160, bbox_inches="tight")
    plt.close(fig)


if __name__ == "__main__":
    main()
