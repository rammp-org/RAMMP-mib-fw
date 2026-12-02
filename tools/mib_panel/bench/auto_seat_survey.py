#!/usr/bin/env python3
"""Survey level poses experimentally. The default run uses a simulated chair."""
import argparse
import json
import math
import os
import sys
import time
from statistics import median
from urllib.error import HTTPError
from urllib.request import Request, urlopen

from seat_survey_tilt import sensor_angles

SUPPORTS = ("ML", "MR", "RC")
JOG_LIMIT = 400
ML_TOLERANCE = 90
PROBES = {"MR": 180, "RC": 350}
# Tilt comes from the IMU accelerometer ("a"). The fusion's gravity ("g") held still through
# slow RC jogs on the bench (2026-12-01), so a sweep levelled on it could save tilted poses.
SAMPLES = 9
LEVEL_MARGIN = 0.7  # Fraction of the tilt tolerance the sweep levels to before saving.


def clamp(value, low, high):
    return max(low, min(value, high))


class Refused(ValueError):
    """The panel answered with an error, so it did not act on the request."""


class Panel:
    def __init__(self, url, tolerance):
        self.url = url.rstrip("/")
        self.tolerance = tolerance
        self.release = None
        s = self.state()
        self.release = s["estop"]["releases"]
        if s.get("survey_record_limits") is not True:
            raise ValueError("Update the bench panel before running an automated survey")
        if "a" not in s.get("imu", {}):
            raise ValueError("Flash firmware that reports the IMU accelerometer first")
        self.reference = s["survey"].get("reference_accel")
        if self.reference is None:
            raise ValueError("Save a level baseline in the panel first")
        self.bounds = {n: (s["legs"][n]["min"], s["legs"][n]["max"]) for n in SUPPORTS}
        self.saved_targets = {
            int(row["label"].split()[-1]) for row in s["survey"]["rows"]
            if row["label"].startswith("Auto ML ") and row["label"].split()[-1].isdigit()
        }

    def request(self, path, body=None):
        payload = json.dumps(body).encode() if body is not None else None
        headers = {"Content-Type": "application/json"}
        if token := os.environ.get("MIB_SURVEY_SWEEP_TOKEN"):
            headers["X-Survey-Sweep"] = token
        request = Request(self.url + path, payload, headers)
        try:
            with urlopen(request, timeout=5) as reply:
                return json.load(reply)
        except HTTPError as error:
            raise Refused(json.load(error)["error"]) from error

    def state(self):
        s = self.request("/api/state")
        if s.get("motion_paused") is not False:
            raise ValueError("The bench panel has powered jogs paused")
        if s["state"] != "IDLE" or s["estop"]["latched"]:
            raise ValueError("Panel stopped or left IDLE")
        if self.release is not None and s["estop"]["releases"] != self.release:
            raise ValueError("E-stop state changed during the survey")
        return s

    def sample(self):
        snapshots = []
        for i in range(SAMPLES):
            if i:
                time.sleep(0.2)
            s = self.state()
            if s["busy"] or any(row["moving"] for row in s["legs"].values()):
                raise ValueError("Another jog is active")
            snapshots.append(s)
        counts = {n: round(median(s["legs"][n]["pos"] for s in snapshots)) for n in SUPPORTS}
        axes = [sensor_angles(s["imu"]["a"]) for s in snapshots]
        roll, pitch = (median(values) for values in zip(*axes))
        reference_roll, reference_pitch = sensor_angles(self.reference)
        return counts, (roll - reference_roll, reference_pitch - pitch)

    def move(self, leg, step):
        s = self.state()
        cooldown_deadline = time.monotonic() + 5
        while s["cool"].get(leg):
            if time.monotonic() >= cooldown_deadline:
                raise ValueError(f"{leg} stayed in cooldown")
            time.sleep(0.2)
            s = self.state()
        if s["busy"] or any(row["moving"] for row in s["legs"].values()):
            raise ValueError("Another jog is active")
        # The panel answers "Wait for the current operation" while any /api/state request (the
        # browser tab polls too) holds its lock for an MIB read. A refusal starts no motion, so
        # retry it instead of e-stopping.
        submitted = False
        try:
            for attempt in range(10):
                # A request without a reply (timeout, dropped tunnel) may have started a move.
                submitted = True
                try:
                    self.request("/api/move", {"leg": leg, "counts": step})
                    break
                except Refused as error:
                    submitted = False
                    if str(error) != "Wait for the current operation" or attempt == 9:
                        raise
                    time.sleep(0.1)
            deadline = time.monotonic() + 30
            while time.monotonic() < deadline:
                s = self.state()
                if not s["busy"] and not any(row["moving"] for row in s["legs"].values()):
                    jog = s["last_jog"].get(leg)
                    if jog is None or jog["requested"] != step:
                        raise ValueError(f"{leg} jog did not finish cleanly")
                    submitted = False
                    moved = jog["moved"]
                    if moved * step < 0 and abs(moved) > 20:
                        raise ValueError(f"{leg} moved {moved:+} counts for a {step:+} request")
                    if abs(moved) < min(abs(step) / 4, 20):
                        # Loaded legs often stall on short jogs. The sweep re-samples and its
                        # attempt limits decide; the panel guards cover any real fault.
                        print(f"{leg} moved only {moved:+} counts for a {step:+} request", flush=True)
                    return
                time.sleep(0.2)
            raise ValueError(f"{leg} jog timed out")
        except (OSError, ValueError, KeyboardInterrupt) as error:
            if submitted:
                # Print first: the panel terminates this process when it receives the e-stop.
                print(f"Survey stopping after {leg} {step:+}: {error or 'interrupted'}", flush=True)
                try:
                    self.request("/api/estop", {})
                except (OSError, ValueError):
                    print("Panel e-stop delivery could not be confirmed", file=sys.stderr)
            raise

    def save(self, target):
        self.request("/api/record", {"label": f"Auto ML {target}", "target_ml": target,
                                     "max_ml_error": ML_TOLERANCE,
                                     "max_tilt_deg": self.tolerance})


class Simulation:
    bounds = {"ML": (55000, 61500), "MR": (57500, 64500), "RC": (11875, 24500)}
    saved_targets = frozenset()

    def __init__(self):
        self.origin = {"ML": 59249, "MR": 59733, "RC": 12605}
        self.counts = self.origin.copy()

    def sample(self):
        ml, mr, rc = (self.counts[n] - self.origin[n] for n in SUPPORTS)
        return self.counts.copy(), (-0.0018 * ml - 0.0019 * mr + 0.0001 * rc,
                                    -0.0008 * ml + 0.0009 * mr - 0.0009 * rc)

    def move(self, leg, step):
        self.counts[leg] += round(step * 0.90)

    def save(self, target):
        pass


def jog(chair, pose, leg, delta):
    low, high = chair.bounds[leg]
    start = pose[leg]
    step = round(clamp(delta, max(-JOG_LIMIT, low - start), min(JOG_LIMIT, high - start)))
    if step:
        chair.move(leg, step)
    return step


def measure_response(chair, pose, angles, leg):
    low, high = chair.bounds[leg]
    direction = 1 if high - pose[leg] >= pose[leg] - low else -1
    if not jog(chair, pose, leg, direction * PROBES[leg]):
        raise ValueError(f"{leg} cannot move within its installed range")
    new_pose, new_angles = chair.sample()
    travel = new_pose[leg] - pose[leg]
    if travel * direction < 40:
        raise ValueError(f"{leg} response probe moved only {travel:+} counts")
    slope = tuple((after - before) / travel for before, after in zip(angles, new_angles))
    return new_pose, new_angles, slope


def correction(angles, response):
    (mr_roll, mr_pitch), (rc_roll, rc_pitch) = response
    determinant = mr_roll * rc_pitch - rc_roll * mr_pitch
    if abs(determinant) < 1e-7:
        raise ValueError("MR/RC probes did not produce distinguishable tilt changes")
    roll, pitch = angles
    return {"MR": (rc_roll * pitch - rc_pitch * roll) / determinant,
            "RC": (mr_pitch * roll - mr_roll * pitch) / determinant}


def sweep(chair, targets, tolerance):
    response = []
    pose, angles = chair.sample()
    for target in targets:
        if target in chair.saved_targets:
            continue
        for _ in range(6):
            delta = target - pose["ML"]
            if abs(delta) <= ML_TOLERANCE:
                break
            jog(chair, pose, "ML", delta)
            pose, angles = chair.sample()
        else:
            if abs(target - pose["ML"]) > ML_TOLERANCE:
                raise ValueError(f"ML did not reach {target}, settled at {pose['ML']}")

        for _ in range(12):
            # Level inside a margin: the panel re-measures when saving, and repeat captures differ
            # by ~0.2 deg, so a pose levelled right at the tolerance can be refused.
            if max(map(abs, angles)) <= tolerance * LEVEL_MARGIN:
                if abs(target - pose["ML"]) > ML_TOLERANCE:
                    raise ValueError("ML drifted away from the survey target during leveling")
                try:
                    chair.save(target)
                except Refused as error:
                    if "outside the survey tolerance" not in str(error):
                        raise
                    print(f"Save refused at ML {target} ({error}); levelling again", flush=True)
                    pose, angles = chair.sample()
                    continue
                print(json.dumps({"target_ml": target, **pose, "roll_deg": round(angles[0], 2),
                                  "pitch_deg": round(angles[1], 2)}), flush=True)
                break
            if not response:
                for leg in PROBES:
                    pose, angles, slope = measure_response(chair, pose, angles, leg)
                    response.append(slope)
                continue
            deltas = correction(angles, response)
            # Apply both parts before replanning, because each support affects both angles.
            moved = False
            for leg, delta in deltas.items():
                if abs(delta) >= 40 and jog(chair, pose, leg, 0.8 * delta):
                    moved = True
                    pose, angles = chair.sample()
            if not moved:
                raise ValueError(f"Cannot correct tilt at ML {target} within installed travel")
        else:
            raise ValueError(f"ML {target} did not level: roll {angles[0]:+.2f}°, pitch {angles[1]:+.2f}°")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run", action="store_true", help="use an enabled bench panel")
    parser.add_argument("--panel", default="http://127.0.0.1:8793")
    parser.add_argument("--start", type=int, help="first absolute ML target (default: near current pose)")
    parser.add_argument("--points", type=int, default=5)
    parser.add_argument("--spacing", type=int, default=-600, help="signed ML counts between rows (default: -600)")
    parser.add_argument("--tilt-deg", type=float, default=0.5)
    args = parser.parse_args()
    if args.points < 1 or args.spacing == 0 or not math.isfinite(args.tilt_deg) or args.tilt_deg <= 0:
        parser.error("expected positive points and tilt tolerance, and nonzero spacing")
    try:
        chair = Panel(args.panel, args.tilt_deg) if args.run else Simulation()
        if not args.run:
            print("Simulation only", file=sys.stderr)
        low, high = chair.bounds["ML"]
        offset = (args.points - 1) * args.spacing
        start = args.start
        if start is None:
            start = clamp(chair.sample()[0]["ML"], low - min(offset, 0), high - max(offset, 0))
        targets = [start + index * args.spacing for index in range(args.points)]
        if any(not low <= target <= high for target in targets):
            raise ValueError(f"Survey targets {targets} exceed ML range {low}–{high}")
        sweep(chair, targets, args.tilt_deg)
    except (OSError, ValueError, KeyboardInterrupt) as error:
        parser.exit(1, f"Survey stopped: {error or 'interrupted'}\n")


if __name__ == "__main__":
    main()
