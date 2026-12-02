"""Operator-controlled seat survey. Run on the MIB Ethernet host, then SSH-forward 8793."""
import argparse
import contextlib
import csv
from datetime import datetime, timezone
import io
import json
import math
import os
from pathlib import Path
import secrets
from statistics import median
import subprocess
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
import newchair_leg as N
from seat_survey_tilt import sensor_angles

PANEL = HERE.parent.parent
SURVEY = Path("runs/quick-seat-survey.json")
SUPPORTS = {"ML": (3, 1), "MR": (3, 0), "RC": (1, 1)}
STEPS = {"ML": 400, "MR": 400, "RC": 400}
TOLERANCE = {"ML": 100, "MR": 100, "RC": 40}
# Table moves correct a leg only beyond AIM. The firmware skips legs within its own tolerance
# (50 main, 25 RC), and ML's ~50-count encoder noise made a 50-count aim send group moves that
# moved nothing. AIM stays inside TOLERANCE so a settled pose still passes.
AIM = {"ML": 75, "MR": 75, "RC": 30}
CAPTURE_SAMPLES = 9
# Tilt comes from the accelerometer ("a"), referenced to survey["reference_accel"]. The older
# survey["reference"] is a fusion-gravity vector; that output held still through slow RC jogs
# (2026-12-01), so it no longer enables saving or sweeps.
busy_lock = threading.Lock()
cancel_move = threading.Event()
logs = []
busy = None
latest = None
cool_until = {}
last_jog = {}
survey = json.loads(SURVEY.read_text()) if SURVEY.exists() else {"reference": None, "rows": []}
motion_paused = False
sweep_process = None
sweep_token = None


def support(st, name):
    matches = [i for i, leg in enumerate(st["legs"]) if leg["name"] == name]
    if len(matches) != 1:
        raise N.ReadbackError(f"Expected one {name} axis")
    index = matches[0]
    return index, N.verify_feedback(st, index, SUPPORTS[name])


def update_display(st):
    global latest
    legs = {row["name"]: row for row in st["legs"] if row["name"] in SUPPORTS}
    latest = {"legs": legs, "imu": st["imu"], "state": st["state"], "estop": st["estop"]}


def status():
    st = N.status()
    for name in SUPPORTS:
        support(st, name)
    update_display(st)
    return st


def log(message):
    logs.extend(message.splitlines())
    del logs[:-24]


def watch_sweep(process):
    global sweep_process, sweep_token
    for line in process.stdout:
        log(line.rstrip())
    result = process.wait()
    log("Sweep finished" if result == 0 else f"Sweep stopped (exit {result})")
    with busy_lock:
        sweep_process = None
        sweep_token = None


def start_sweep(body):
    global sweep_process, sweep_token
    check_idle()
    if survey.get("reference_accel") is None:
        raise ValueError("Save a level baseline first")
    points = int(body["points"])
    spacing = int(body["spacing"])
    if not 1 <= points <= 20 or not 100 <= abs(spacing) <= 1000:
        raise ValueError("Choose 1–20 points and 100–1000 counts of signed spacing")
    command = [sys.executable, "-u", str(HERE.parent / "auto_seat_survey.py"),
               "--run", "--points", str(points), "--spacing", str(spacing)]
    if body.get("start") not in (None, ""):
        command += ["--start", str(int(body["start"]))]
    token = secrets.token_urlsafe()
    process = subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                               text=True, env={**os.environ, "MIB_SURVEY_SWEEP_TOKEN": token})
    sweep_process, sweep_token = process, token
    log("Sweep started")
    threading.Thread(target=watch_sweep, args=(process,), daemon=True).start()


def save_survey(updated):
    global survey
    SURVEY.parent.mkdir(parents=True, exist_ok=True)
    pending = SURVEY.with_suffix(".tmp")
    pending.write_text(json.dumps(updated, indent=2, allow_nan=False) + "\n")
    pending.replace(SURVEY)
    survey = updated


def capture():
    samples = []
    # Raw accelerometer samples are noisier than the fusion output; take more of them.
    for i in range(CAPTURE_SAMPLES):
        if i:
            time.sleep(0.2)
        st = status()
        if st["state"] not in ("IDLE", "ESTOP") or any(leg["moving"] for leg in st["legs"]):
            raise ValueError("Wait for the chair to stop")
        samples.append(N.support_sample(st, time.monotonic()))
    counts = {name: round(median(sample["supports"][name]["pos"] for sample in samples))
              for name in SUPPORTS}
    gravity = [median(sample["imu"]["g"][axis] for sample in samples) for axis in range(3)]
    if any("a" not in sample["imu"] for sample in samples):
        raise ValueError("Flash firmware that reports the IMU accelerometer before saving poses")
    accel = [median(sample["imu"]["a"][axis] for sample in samples) for axis in range(3)]
    return {"utc": datetime.now(timezone.utc).isoformat(), "counts": counts, "gravity": gravity,
            "accel": accel}


def tilt(gravity, reference):
    roll, pitch = sensor_angles(gravity)
    zero_roll, zero_pitch = sensor_angles(reference)
    return {"pitch": round(zero_pitch - pitch, 2), "roll": round(roll - zero_roll, 2)}


def record(body, baseline=False):
    label = str(body.get("label", "")).strip()
    if baseline and survey.get("reference_accel") is not None:
        raise ValueError("A survey baseline is already saved")
    row = capture()
    if not label:
        label = "Center" if baseline else f"ML {row['counts']['ML']}"
        if baseline and any(saved["label"] == label for saved in survey["rows"]):
            label = "Center (accel)"
    if any(row["label"] == label for row in survey["rows"]):
        raise ValueError("That point already has a saved row. Choose another label to record a return.")
    reference = row["accel"] if baseline else survey.get("reference_accel")
    if reference is None:
        raise ValueError("Set a level baseline first")
    row.update(label=label, tilt=tilt(row["accel"], reference), height_mm=None)
    if "target_ml" in body:
        count_error = abs(row["counts"]["ML"] - int(body["target_ml"]))
        angle_limit = float(body["max_tilt_deg"])
        if (count_error > int(body["max_ml_error"]) or not math.isfinite(angle_limit)
                or max(map(abs, row["tilt"].values())) > angle_limit):
            raise ValueError("Settled pose moved outside the survey tolerance during capture")
    rows = sorted([*survey["rows"], row], key=lambda row: row["counts"]["ML"])
    save_survey({**survey, "reference_accel": reference, "rows": rows})
    return row


def set_height(body):
    height = float(body["height_mm"])
    if not math.isfinite(height) or height < 0:
        raise ValueError("Enter a nonnegative floor height in mm")
    datum = str(body["datum"]).strip()
    if not datum:
        raise ValueError("Name the chassis point you measured to")
    if not any(row["label"] == body["label"] for row in survey["rows"]):
        raise ValueError("Choose a saved row")
    if survey.get("datum", datum) != datum:
        raise ValueError(f"Use the same height datum ({survey['datum']})")
    rows = [dict(row, height_mm=height) if row["label"] == body["label"] else row
            for row in survey["rows"]]
    save_survey({**survey, "rows": rows, "datum": datum})


def height_model(rows):
    anchors = [(row["counts"]["ML"], row["height_mm"]) for row in rows
               if row["height_mm"] is not None]
    if len(anchors) < 2:
        raise ValueError("Measure the height at two distinct saved points")
    if any(a[0] == b[0] for a, b in zip(anchors, anchors[1:])):
        raise ValueError("Measured points must have distinct ML counts")
    slopes = [b[1] - a[1] for a, b in zip(anchors, anchors[1:])]
    if not (all(s > 0 for s in slopes) or all(s < 0 for s in slopes)):
        raise ValueError("Measured heights must change in one direction as ML changes")
    return anchors


def interpolate(x, points):
    for (x0, y0), (x1, y1) in zip(points, points[1:]):
        if x == x0:
            return y0
        if x0 < x <= x1:
            return y0 + (y1 - y0) * (x - x0) / (x1 - x0)
    raise ValueError("Target is outside the measured range")


def height_range(rows):
    try:
        anchors = height_model(rows)
    except ValueError:
        return None
    return sorted([anchors[0][1], anchors[-1][1]])


def height_to_ml(height, rows):
    anchors = height_model(rows)
    if not math.isfinite(height):
        raise ValueError("Enter a finite height in mm")
    return interpolate(height, sorted((mm, ml) for ml, mm in anchors))


def counts_at_ml(ml, rows):
    if len(rows) == 1 and rows[0]["counts"]["ML"] == ml:
        return rows[0]["counts"]
    return {name: round(interpolate(ml, [(row["counts"]["ML"], row["counts"][name])
                                         for row in rows])) for name in SUPPORTS}


def check_idle():
    if cancel_move.is_set():
        raise ValueError("Move stopped by the panel e-stop")
    st = status()
    if st["state"] != "IDLE" or st["estop"]["latched"] or any(leg["moving"] for leg in st["legs"]):
        raise ValueError("Motion requires IDLE, released e-stop and stationary legs")
    return st


def jog(name, counts, *, absolute=False):
    index, leg = support(check_idle(), name)
    if not leg["ready"] or leg["cal"]:
        raise ValueError(f"{name} is unavailable")
    if name == "RC":
        # Match the firmware release check's ±0.30 A allowance for sensor offset.
        return N.rc_step(counts, str(SURVEY.parent / "quick-seat-moves"),
                         absolute=absolute, release_current_limit=30,
                         arrival_tolerance=TOLERANCE[name], on_status=update_display,
                         max_step=STEPS[name], fast_panel_feedback=True)
    target = counts
    if not absolute:
        # Use a bounded absolute target so a noisy relative read cannot move past a clamp.
        node, channel = SUPPORTS[name]
        pos = median(N.sdo(node, 0x6064 + channel * 0x800, signed=True) for _ in range(5))
        target = min(leg["max"], max(leg["min"], pos + counts))
        if pos == target:
            print(f"{name} is at its travel limit")
            return None
    result = N.move(index, target, absolute=True, on_status=update_display, fast_panel_feedback=True)
    if result and result["peak_current_a"] > 20:  # brief rest after a hard jog
        cool_until[name] = time.monotonic() + 1
    if result and not absolute:
        result["start"] = pos
    return result


def manual_jog(name, counts):
    last_jog.pop(name, None)
    result = jog(name, counts)
    if result:
        last_jog[name] = {"requested": counts, "moved": result["final"] - result["start"],
                          "peak_a": result["peak_current_a"]}


def level_rows():
    """Rows levelled from the accelerometer. Older rows used the fused gravity, which froze."""
    return [row for row in survey["rows"] if "accel" in row]


def move_along_table(target_ml):
    rows = level_rows()
    if len(rows) < 2:
        raise ValueError("Save at least two accelerometer-levelled points first")
    ml_points = [row["counts"]["ML"] for row in rows]
    actual = capture()["counts"]
    start_ml = min(ml_points[-1], max(ml_points[0], actual["ML"]))
    start = counts_at_ml(start_ml, rows)
    if any(abs(actual[name] - start[name]) > STEPS[name] for name in SUPPORTS):
        raise ValueError("Jog back near a saved level pose first")
    waypoints = [ml for ml in ml_points if min(start_ml, target_ml) < ml < max(start_ml, target_ml)]
    if target_ml < start_ml:
        waypoints.reverse()
    st = check_idle()
    for ml in [*waypoints, target_ml]:
        target = counts_at_ml(ml, rows)
        for name in SUPPORTS:
            leg = support(st, name)[1]
            if not leg["min"] <= target[name] <= leg["max"]:
                raise ValueError(f"Survey target exceeds {name} travel limit")
    for ml in [*waypoints, target_ml]:
        target = counts_at_ml(ml, rows)
        # One firmware group move per table row: all three legs start and arrive together, on a
        # straight line in count space, which is the table's own interpolation between rows.
        for attempt in range(3):
            check_idle()
            result = N.group_move(target, str(SURVEY.parent / "quick-seat-moves"),
                                  on_status=update_display)
            actual = capture()["counts"]
            if all(abs(actual[name] - target[name]) <= AIM[name] for name in SUPPORTS):
                break
            print(f"Group {result['outcome']} at {actual}; correcting toward {target}")
        if any(abs(actual[name] - target[name]) > TOLERANCE[name] for name in SUPPORTS):
            raise ValueError("Settled counts missed the target. Height move stopped.")
    print(f"Arrived at {actual}")


def run_action(action, *args):
    global busy
    output = io.StringIO()
    try:
        with contextlib.redirect_stdout(output):
            action(*args)
    except (ValueError, N.ReadbackError, N.MoveRefused, OSError) as exc:
        output.write(f"{busy}: {exc}\n")
    finally:
        move_log = output.getvalue()
        log(move_log.strip())
        busy = None
        busy_lock.release()


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def send_payload(self, data, content_type, status_code=200):
        self.send_response(status_code)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(data)

    def reply(self, obj, status_code=200):
        self.send_payload(json.dumps(obj).encode(), "application/json", status_code)

    def loopback_host(self):
        return self.headers.get("Host") in ("127.0.0.1:8793", "localhost:8793")

    def do_GET(self):
        if not self.loopback_host():
            return self.reply({"error": "Open the panel through localhost"}, 403)
        try:
            if self.path == "/":
                return self.send_payload((HERE / "index.html").read_bytes(), "text/html")
            if self.path == "/ax-tokens.css":
                return self.send_payload((PANEL / "ax-tokens.css").read_bytes(), "text/css")
            if self.path == "/api/state":
                if busy_lock.acquire(blocking=False):
                    try:
                        status()
                    finally:
                        busy_lock.release()
                return self.reply({**(latest or {}), "busy": busy, "logs": logs,
                                   "survey": survey, "height_range": height_range(survey["rows"]),
                                   "motion_paused": motion_paused,
                                   "sweep_running": sweep_process is not None,
                                   "survey_record_limits": True,
                                   "last_jog": last_jog.copy(),
                                   "cool": {name: end > time.monotonic()
                                                              for name, end in cool_until.items()}})
            if self.path == "/survey.csv":
                csv_data = io.StringIO()
                writer = csv.writer(csv_data)
                writer.writerow(("point", "utc", "ml", "mr", "rc", "pitch_deg", "roll_deg",
                                 "height_mm_measured", "height_mm_estimated", "height_datum"))
                try:
                    anchors = height_model(survey["rows"])
                except ValueError:
                    anchors = []
                for row in survey["rows"]:
                    height = row["height_mm"]
                    ml = row["counts"]["ML"]
                    estimate = None
                    if height is None and anchors and anchors[0][0] <= ml <= anchors[-1][0]:
                        estimate = round(interpolate(ml, anchors), 1)
                    writer.writerow((row["label"], row["utc"], *(row["counts"][name] for name in SUPPORTS),
                                     row["tilt"]["pitch"], row["tilt"]["roll"], height, estimate,
                                     survey.get("datum") if height is not None or estimate is not None else None))
                return self.send_payload(csv_data.getvalue().encode(), "text/csv")
        except (ValueError, N.ReadbackError, OSError) as exc:
            return self.reply({"error": str(exc)}, 503)
        self.reply({"error": "Unknown path"}, 404)

    def do_POST(self):
        if not self.loopback_host():
            return self.reply({"error": "Open the panel through localhost"}, 403)
        # A third-party page cannot send application/json to this local panel without CORS.
        if self.headers.get("Content-Type") != "application/json":
            return self.reply({"error": "Expected JSON"}, 415)
        try:
            length = int(self.headers.get("Content-Length", 0))
            if not 0 < length <= 4096:
                raise ValueError("Invalid request size")
            body = json.loads(self.rfile.read(length))
            if self.path == "/api/estop":
                cancel_move.set()
                process = sweep_process
                try:
                    N.estop()
                finally:
                    if process is not None:
                        process.terminate()
                log("E-STOP sent")
                return self.reply({"ok": True})
            if not busy_lock.acquire(blocking=False):
                return self.reply({"error": "Wait for the current operation"}, 409)
            worker_started = False
            try:
                worker_started = self.action(body)
            finally:
                if not worker_started:
                    busy_lock.release()
            return self.reply({"ok": True})
        except (KeyError, TypeError, ValueError, N.ReadbackError, OSError) as exc:
            return self.reply({"error": str(exc)}, 400)

    def action(self, body):
        global busy
        if motion_paused and self.path in ("/api/move", "/api/go-height", "/api/go-point", "/api/clear", "/api/sweep"):
            raise ValueError("Powered jogs paused after the unexpected MR movement")
        if sweep_process is not None:
            if (self.headers.get("X-Survey-Sweep") != sweep_token or cancel_move.is_set()
                    or self.path not in ("/api/move", "/api/record")):
                raise ValueError("An automated sweep owns the motion controls")
        elif self.headers.get("X-Survey-Sweep"):
            raise ValueError("The automated sweep has ended")
        else:
            cancel_move.clear()
        if self.path == "/api/sweep":
            start_sweep(body)
            return False
        if self.path == "/api/move":
            name, counts = body["leg"], body["counts"]
            if name not in STEPS or type(counts) is not int or not 1 <= abs(counts) <= STEPS[name]:
                raise ValueError("Select one support and a bounded jog")
            if cool_until.get(name, 0) > time.monotonic():
                raise ValueError(f"{name} is resting")
            busy = f"{name} {counts:+d}"
            threading.Thread(target=run_action, args=(manual_jog, name, counts), daemon=True).start()
            return True
        if self.path == "/api/go-height":
            height = float(body["height_mm"])
            ml = height_to_ml(height, survey["rows"])
            busy = f"Moving to {height:g} mm"
            threading.Thread(target=run_action, args=(move_along_table, ml), daemon=True).start()
            return True
        if self.path == "/api/go-point":
            row = next((row for row in survey["rows"] if row["label"] == body["label"]), None)
            if row is None:
                raise ValueError("Choose a saved point")
            if "accel" not in row:
                raise ValueError(f"{row['label']} was levelled from the frozen fused gravity; choose another point")
            busy = f"Moving to {row['label']}"
            threading.Thread(target=run_action, args=(move_along_table, row["counts"]["ML"]),
                             daemon=True).start()
            return True
        if self.path == "/api/baseline":
            record(body, baseline=True)
        elif self.path == "/api/record":
            record(body)
        elif self.path == "/api/height":
            set_height(body)
        elif self.path == "/api/clear":
            result = N.req(0x08, bytes([2]))
            if result != "OK":
                raise ValueError(result)
        else:
            raise ValueError("Unknown action")
        return False


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--read-only", action="store_true", help="serve telemetry and pose capture only")
    motion_paused = parser.parse_args().read_only
    status()
    print("Seat survey on http://127.0.0.1:8793/", flush=True)
    ThreadingHTTPServer(("127.0.0.1", 8793), Handler).serve_forever()
