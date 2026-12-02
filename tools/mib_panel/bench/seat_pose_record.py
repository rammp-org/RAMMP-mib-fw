#!/usr/bin/env python3
"""Record one stationary seat pose. Issues firmware-info and panel-status reads only.

Example: python3 seat_pose_record.py low --out-dir runs --reference "rear pivot center" \
    --height-mm 155 --pitch-deg 0 --roll-deg 0

Use an independent level reference for angles: positive pitch = nose up, positive
roll = left up. Omitted physical values are recorded as null. The BNO055 vectors
remain in the sensor frame. Current firmware omits an IMU sample timestamp.
"""
import argparse
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import tempfile
import time

from mibnet import Link
from newchair_leg import MAX_POS_AGE_MS, ReadbackError, mappings, support_sample


AXES = {"MR", "ML", "RC", "LCarr", "RCarr"}


def read_json(link, module, request, reply):
    start = time.monotonic()
    received, payload = link.request(request, mod=module, want=(reply,), timeout=0.5)
    elapsed_ms = (time.monotonic() - start) * 1000
    stamp = datetime.now(timezone.utc).isoformat()
    if received != reply or not payload or elapsed_ms > 500:
        raise ReadbackError(f"missing or late reply for module {module:#x} request {request:#x}")
    raw = payload.decode("utf-8")
    parsed = json.loads(raw)
    if not isinstance(parsed, dict):
        raise ReadbackError("expected a JSON object")
    return parsed, {"received_utc": stamp, "round_trip_ms": elapsed_ms, "payload_utf8": raw}


def capture(link, pose, *, reference=None, height_mm=None, pitch_deg=None, roll_deg=None,
            samples=3, interval_s=1.0, max_gyro_rad_s=0.02):
    if not pose.strip() or samples < 1 or interval_s < 0 or not math.isfinite(interval_s):
        raise ValueError("expected a named pose, positive sample count and finite interval")
    if not math.isfinite(max_gyro_rad_s) or max_gyro_rad_s <= 0:
        raise ValueError("expected a positive finite gyro threshold")
    if height_mm is not None and (not (reference or "").strip() or height_mm < 0):
        raise ValueError("floor height requires a named reference point and nonnegative height")
    for value in (height_mm, pitch_deg, roll_deg):
        if value is not None and not math.isfinite(value):
            raise ValueError("physical measurements must be finite")
    fw, firmware_reply = read_json(link, 0x20, 2, 0x82)
    if not all(isinstance(fw.get(k), str) and fw[k] for k in ("version", "partition")):
        raise ReadbackError("missing firmware version or partition")
    record = {
        "pose": pose, "firmware_reply": firmware_reply,
        "physical": {"reference": reference, "floor_to_reference_mm": height_mm,
                     "pitch_nose_up_deg": pitch_deg, "roll_left_up_deg": roll_deg},
        "units": {"pos": "encoder counts", "pos_age_ms": "ms", "g": "m/s²", "gyro": "rad/s"},
        "imu_frame": "BNO055 sensor axes", "max_gyro_rad_s": max_gyro_rad_s,
        "samples": [],
    }
    initial_mapping = None
    for index in range(samples):
        if index:
            time.sleep(interval_s)
        st, reply = read_json(link, 0x40, 9, 0x89)
        addresses = mappings(st)
        rows = st["legs"]
        if st.get("seat_elevation_outcome") == "moving" or any(r.get("moving") is not False for r in rows):
            raise ReadbackError("active or unknown leg motion")
        wheel_axes = st.get("axes")
        if (st.get("state") not in ("IDLE", "ESTOP") or not isinstance(wheel_axes, list)
                or not wheel_axes or any(axis.get("cmd", {}).get("vel") != 0 for axis in wheel_axes)):
            raise ReadbackError("drive state or wheel command incompatible with stationary pose")
        axes = {}
        for row, address in zip(rows, addresses):
            name = row.get("name")
            if name not in AXES:
                continue
            age = row.get("pos_age_ms")
            if (name in axes or row.get("online") is not True or type(row.get("pos")) != int or
                    type(age) != int or age < 0 or age + reply["round_trip_ms"] > MAX_POS_AGE_MS):
                raise ReadbackError(f"duplicate, invalid or stale {name} sample")
            axes[name] = {"node_id": address[0], "channel": address[1], "pos": row["pos"],
                          "pos_age_ms": age}
        if set(axes) != AXES:
            raise ReadbackError("missing support or carriage")
        mapping = {name: (row["node_id"], row["channel"]) for name, row in axes.items()}
        if initial_mapping is not None and mapping != initial_mapping:
            raise ReadbackError("axis mapping changed during capture")
        initial_mapping = mapping
        imu = support_sample(st, time.monotonic())["imu"]
        if math.hypot(*imu["g"]) == 0:
            raise ReadbackError("missing gravity direction")
        if math.hypot(*imu["gyro"]) > max_gyro_rad_s:
            raise ReadbackError("gyro reports chassis rotation")
        if "age_ms" in imu and (type(imu["age_ms"]) != int or imu["age_ms"] < 0 or
                               imu["age_ms"] + reply["round_trip_ms"] > MAX_POS_AGE_MS):
            raise ReadbackError("stale IMU sample")
        record["samples"].append({"status_reply": reply, "axes": axes, "imu": imu,
                                  "imu_sample_age_ms": imu.get("age_ms")})
    return record


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("pose")
    parser.add_argument("--out-dir", type=Path, default=Path("runs"))
    parser.add_argument("--host", default="192.168.4.1")
    parser.add_argument("--reference")
    parser.add_argument("--height-mm", type=float)
    parser.add_argument("--pitch-deg", type=float)
    parser.add_argument("--roll-deg", type=float)
    parser.add_argument("--samples", type=int, default=3)
    parser.add_argument("--interval-s", type=float, default=1.0)
    parser.add_argument("--max-gyro-rad-s", type=float, default=0.02,
                        help="reject captures above this sensor angular speed (default 0.02 rad/s)")
    args = parser.parse_args()
    link = Link(args.host)
    try:
        record = capture(link, args.pose, reference=args.reference, height_mm=args.height_mm,
                         pitch_deg=args.pitch_deg, roll_deg=args.roll_deg, samples=args.samples,
                         interval_s=args.interval_s, max_gyro_rad_s=args.max_gyro_rad_s)
    finally:
        link.s.close()
    record["host"] = args.host
    data = json.dumps(record, indent=2, allow_nan=False) + "\n"
    args.out_dir.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(mode="w", dir=args.out_dir, prefix="seat-pose-",
                                     suffix=".partial", delete=False) as out:
        pending = Path(out.name)
        try:
            out.write(data)
            out.flush()
        except BaseException:
            pending.unlink(missing_ok=True)
            raise
    print(pending.rename(pending.with_suffix(".json")))


if __name__ == "__main__":
    main()
