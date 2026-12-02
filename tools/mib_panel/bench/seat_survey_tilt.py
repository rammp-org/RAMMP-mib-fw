"""Estimate near-level signed chassis inclination from saved stationary survey records.

The vertically mounted BNO055 reports gravity mainly on +Y. Main-leg tests link
increasing atan2(Z,Y) to left-up roll; Alex observed nose-down pitch for an RC
step that increased atan2(X,hypot(Y,Z)). Subtract both sensor angles at the
independently measured reference and apply those signs. These local projections
do not compensate for arbitrary sensor-to-chassis rotation or changing axis
coupling. Physical tilt measurements at an additional pose check that assumption.
"""

import argparse
import json
import math
from pathlib import Path
from statistics import median


def sensor_angles(gravity):
    x, y, z = gravity
    if not all(math.isfinite(v) for v in gravity) or y <= 0:
        raise ValueError("expected finite gravity in the survey's upright +Y mounting")
    return math.degrees(math.atan2(z, y)), math.degrees(math.atan2(x, math.hypot(y, z)))


def angles(record):
    if isinstance(record, list):
        # point20 settled capture: time, MR direct sample, ML direct sample, gravity.
        if not all(len(row) == 4 and all(len(s) == 4 and s[1] == 0 and not (s[3] & 4)
                                         for s in row[1:3]) for row in record):
            raise ValueError("expected two released main-leg samples per settled row")
        gravity = [row[3] for row in record]
    else:
        gravity = [s["imu"]["g"] for s in record["samples"]]
    if not gravity:
        raise ValueError("empty capture")
    return tuple(median(axis) for axis in zip(*(sensor_angles(g) for g in gravity)))


def signed_tilt(reference, observation):
    reference_roll, reference_pitch = angles(reference)
    roll, pitch = angles(observation)
    physical = reference["physical"]
    axes = ("roll_left_up_deg", "pitch_nose_up_deg")
    if not all(isinstance(physical.get(k), (int, float)) and math.isfinite(physical[k])
               for k in axes):
        raise ValueError("reference requires independently measured roll and pitch")
    result = dict(zip(axes, (physical[axes[0]] + roll - reference_roll,
                             physical[axes[1]] - (pitch - reference_pitch))))
    observed = observation.get("physical", {}) if isinstance(observation, dict) else {}
    residual = {k: result[k] - observed[k] for k in axes if observed.get(k) is not None}
    return {"estimated_level_error_deg": result, "estimate_minus_physical_deg": residual}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("reference", type=Path, help="seat_pose_record with physical inclinations")
    parser.add_argument("observations", type=Path, nargs="+", help="stationary survey captures")
    args = parser.parse_args()
    try:
        reference = json.loads(args.reference.read_text())
        for path in args.observations:
            result = signed_tilt(reference, json.loads(path.read_text()))
            print(json.dumps({"observation": str(path), **result}, allow_nan=False))
    except (OSError, KeyError, ValueError, TypeError) as error:
        parser.exit(1, f"{error}\n")


if __name__ == "__main__":
    main()
