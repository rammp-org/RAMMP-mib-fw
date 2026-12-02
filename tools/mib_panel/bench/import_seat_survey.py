"""Import one stationary seat_pose_record capture into the 30-point ML survey offline.

The signed estimates assume the sensor mounting documented in seat_survey_tilt.
An independent level measurement on the candidate itself is required for the
physical-level label; verifying a different pose never transfers that label.
"""
import argparse
import csv
from datetime import datetime
import fcntl
import json
import math
import os
from pathlib import Path
from statistics import median
import tempfile

from seat_survey_tilt import sensor_angles, signed_tilt

AXES = {"ML": (3, 1), "MR": (3, 0), "RC": (1, 1), "LCarr": (2, 0), "RCarr": (2, 1)}
COUNT_FIELDS = ("ml_settled_counts", "mr_settled_counts", "rc_settled_counts",
                "left_carriage_counts", "right_carriage_counts")
ANGLE_FIELDS = ("pitch_nose_up_deg", "roll_left_up_deg")


def stationary(record, tolerance):
    samples = record["samples"]
    if len(samples) < 3 or record["imu_frame"] != "BNO055 sensor axes":
        raise ValueError("need at least three samples from the survey IMU mounting")
    counts = {name: [] for name in AXES}
    acquisition = {name: [] for name in AXES}
    gravity = []
    previous = None
    for s in samples:
        reply = s["status_reply"]
        received = datetime.fromisoformat(reply["received_utc"]).timestamp()
        if previous is not None and received <= previous:
            raise ValueError("capture timestamps must increase")
        previous = received
        status = json.loads(reply["payload_utf8"])
        elapsed = reply["round_trip_ms"]
        if (not 0 <= elapsed <= 500 or status["state"] not in ("ESTOP", "IDLE")
                or status["seat_elevation_outcome"] == "moving" or not status["axes"]
                or any(axis["cmd"]["vel"] != 0 for axis in status["axes"])):
            raise ValueError("unstable status or acquisition latency")
        if any(row["moving"] is not False for row in status["legs"]):
            raise ValueError("active leg in capture")
        legs = {row["name"]: row for row in status["legs"]}
        if len(legs) != len(status["legs"]):
            raise ValueError("duplicate leg identity")
        for name, address in AXES.items():
            row = legs[name]
            age = row["pos_age_ms"]
            if ((row["node_id"], row["channel"]) != address or row["online"] is not True
                    or type(row["pos"]) != int or type(age) != int or not 0 <= age <= 2000 - elapsed
                    or any(s["axes"][name][k] != row[k] for k in ("pos", "pos_age_ms", "node_id", "channel"))):
                raise ValueError(f"invalid {name} feedback")
            counts[name].append(row["pos"])
            acquisition[name].append(received - age / 1000)
        imu = status["imu"]
        if (any(imu[k] != s["imu"][k] for k in ("g", "gyro")) or len(imu["gyro"]) != 3
                or not math.hypot(*imu["gyro"]) <= 0.02
                or not 9 <= math.hypot(*imu["g"]) <= 11
                or ("age_ms" in imu and not 0 <= imu["age_ms"] <= 2000 - elapsed)):
            raise ValueError("unstable or invalid IMU feedback")
        gravity.append(imu["g"])
    for name, values in counts.items():
        # Allow known main-leg encoder noise while requiring repeated observations.
        if max(values) - min(values) > 100 or max(acquisition[name]) - min(acquisition[name]) < 0.1:
            raise ValueError(f"{name} unstable or sampled only once")
    for axis in zip(*(sensor_angles(g) for g in gravity)):
        if max(axis) - min(axis) > tolerance:
            raise ValueError("inclination varied within capture")
    return [median(counts[name]) for name in AXES], [median(v) for v in zip(*gravity)]


def import_row(table, point, reference_path, capture_path, *, tolerance=0.1, replace=False):
    if not math.isfinite(tolerance) or tolerance <= 0:
        raise ValueError("tilt tolerance must be positive and finite")
    reference, capture = [json.loads(p.read_text()) for p in (reference_path, capture_path)]
    stationary(reference, tolerance)
    counts, gravity = stationary(capture, tolerance)
    estimate = signed_tilt(reference, capture)["estimated_level_error_deg"]
    if any(abs(estimate[key]) > tolerance for key in ANGLE_FIELDS):
        raise ValueError("estimated tilt outside level tolerance")
    independent = [capture["physical"][key] for key in ANGLE_FIELDS]
    if any(v is not None and (not math.isfinite(v) or abs(v) > tolerance) for v in independent):
        raise ValueError("independent measurement outside level tolerance")
    confirmed = all(v is not None for v in independent) and bool(
        (capture["physical"].get("reference") or "").strip())
    height = capture["physical"]["floor_to_reference_mm"]
    if height is not None and (not math.isfinite(height) or height < 0 or
                               not (capture["physical"].get("reference") or "").strip()):
        raise ValueError("height requires a named measurement point")
    # Lock the directory because atomic replacement changes the table's inode.
    directory = os.open(table.parent, os.O_RDONLY)
    try:
        fcntl.flock(directory, fcntl.LOCK_EX)
        with table.open(newline="") as stream:
            reader = csv.DictReader(stream)
            fields = reader.fieldnames
            rows = list(reader)
        if [int(r["point"]) for r in rows] != list(range(1, 31)) or not 1 <= point <= 30:
            raise ValueError("expected one row for each of points 1..30")
        row = rows[point - 1]
        if not replace and (row["result"] != "pending" or any(
                v for k, v in row.items() if k not in ("point", "ml_target_counts", "result"))):
            raise ValueError("populated row requires explicit replacement")
        if abs(counts[0] - int(row["ml_target_counts"])) > 50:
            raise ValueError("median ML is outside the requested row's 50-count tolerance")
        row.update(zip(COUNT_FIELDS, counts))
        row.update(zip(("gravity_x_m_s2", "gravity_y_m_s2", "gravity_z_m_s2"), gravity))
        row.update(result="physical level verified" if confirmed else "IMU level estimate",
                   pitch_error_deg=round(estimate[ANGLE_FIELDS[0]], 5),
                   roll_error_deg=round(estimate[ANGLE_FIELDS[1]], 5),
                   measured_height_mm=height if height is not None else "",
                   interpolated_height_mm="", trace=os.path.relpath(capture_path, table.parent))
        temp = None
        try:
            with tempfile.NamedTemporaryFile("w", newline="", dir=table.parent, delete=False) as out:
                temp = Path(out.name)
                os.fchmod(out.fileno(), table.stat().st_mode & 0o777)
                writer = csv.DictWriter(out, fields, lineterminator="\n")
                writer.writeheader()
                writer.writerows(rows)
                out.flush()
                os.fsync(out.fileno())
            os.replace(temp, table)
        finally:
            if temp:
                temp.unlink(missing_ok=True)
    finally:
        os.close(directory)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("table", type=Path)
    parser.add_argument("point", type=int)
    parser.add_argument("reference", type=Path)
    parser.add_argument("capture", type=Path)
    parser.add_argument("--tolerance", type=float, default=0.1)
    parser.add_argument("--replace", action="store_true")
    args = parser.parse_args()
    try:
        import_row(args.table, args.point, args.reference, args.capture,
                   tolerance=args.tolerance, replace=args.replace)
    except (OSError, ValueError, TypeError, KeyError) as error:
        parser.exit(1, f"{error}\n")
