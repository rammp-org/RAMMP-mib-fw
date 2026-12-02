"""Guarded leg moves on the new chair over Ethernet (MIB service link, tcp :5555).

    newchair_leg.py status
    newchair_leg.py move <leg index> <counts> [abs]      relative by default
    newchair_leg.py rc-step <signed counts> <run directory>   one traced RC step, max 150 counts
    newchair_leg.py range <leg> <min> <max>
    newchair_leg.py read <leg>                        position, PWM, current, statusword
    newchair_leg.py estop                            latch the panel E-STOP (legs stop within a tick)
    newchair_leg.py clear                            start an E-STOP clear attempt

Legs: 0 = MR (right, node 3 M1): -counts LOWERS, +counts lifts.
      1 = ML (left,  node 3 M2): +counts LOWERS, -counts lifts.
      Use status to identify RC and other legs by index. All addresses come from status.

While a leg moves, its count, PWM and current are read over SDO every ~50 ms and the panel
E-STOP is sent at once if: speed > 1200 counts/s over 0.3 s, > 200 counts the wrong way,
|PWM| > 40 %, current > 25 A, or the count leaves the leg's range by > 100. Every move's trace
is saved. Relaxed 2026-12-02 at Alex's request: ML's encoder jumps ~50 counts between 40 ms
reads, which tripped the old 0.1 s speed and 80-count wrong-way limits on ordinary jogs.
"""
import sys, time, json, struct, os, math
from datetime import datetime, timezone
from pathlib import Path
import tempfile
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from mibnet import Link, frame

GUARD_SPEED, GUARD_WRONG, GUARD_PWM, GUARD_AMPS, GUARD_OUT = 1200, 200, 0.40, 25.0, 100
SPEED_WINDOW_S = 0.3  # Speed is measured over this span so encoder noise does not read as speed.
RC_STEP_MARGIN = 80  # Counts beyond either end of this step. RC lurches 12-32 past small lowering steps.
RELEASE_DRIFT = 60  # Counts a released drive may creep under the chair's load (RC crept 19, 2026-12-02).
# RC needs ~6.5 % PWM just to break away, so a stall is only declared well above that.
STALL_PWM, STALL_COUNTS, STALL_S = 0.10, 15, 4.0
# Firmware reasons that only mean "ended short of the target": the settle window, and the
# release check finding the stopped count outside the arrival tolerance.
SHORTFALL_REASONS = ("not within ", "released position outside target tolerance")
OUT = "/tmp/newchair_moves"
L = None
SAMPLE_TIMEOUT = 0.5  # Four SDO reads normally complete within one polling interval.
MAX_POS_AGE_MS = 2000  # Includes a full round of idle-leg refreshes.


class ReadbackError(RuntimeError):
    pass


class MoveRefused(RuntimeError):
    """The MIB explicitly rejected the command before movement."""


def link():
    global L
    if L is None:
        L = Link()
    return L


def sdo(node, idx, sub=0, nb=4, signed=False, timeout=SAMPLE_TIMEOUT):
    address = struct.pack("<BHB", node, idx, sub)
    t, p = link().request(0x0E, address + bytes([nb]), want=(0x8E,), timeout=timeout)
    if t != 0x8E or not p or len(p) != 8 or p[:4] != address:
        raise ReadbackError(f"missing or invalid SDO reply for node {node} 0x{idx:04x}:{sub}")
    return int.from_bytes(p[4:4 + nb], "little", signed=signed)


def status():
    t, p = link().request(0x09, want=(0x89,), timeout=SAMPLE_TIMEOUT)
    if t != 0x89:
        raise ReadbackError("missing MIB status")
    st = json.loads(p)
    if not isinstance(st, dict):
        raise ReadbackError("invalid MIB status")
    return st


def estop():
    link().s.sendall(frame(0x40, 0x08, bytes([1])))


def req(typ, payload):
    t, p = link().request(typ, payload, want=(0x81,), timeout=3)
    if t == 0x8F and p and p[0] == typ:
        return "ERROR: " + p[1:].decode(errors="replace")
    if t != 0x81 or not p or len(p) != 2 or p[0] != typ or (typ in (0x0A, 0x0B) and p[1] != payload[0]):
        raise ReadbackError("missing or mismatched command acknowledgement")
    return "OK"


def mappings(st):
    rows = st.get("legs")
    if not isinstance(rows, list) or not rows:
        raise ReadbackError("missing leg mappings in MIB status")
    addresses = []
    for i, row in enumerate(rows):
        if not isinstance(row, dict):
            raise ReadbackError(f"missing mapping at leg {i}")
        node, channel = row.get("node_id"), row.get("channel")
        if type(node) != int or not 1 <= node <= 127 or type(channel) != int or channel not in (0, 1):
            raise ReadbackError(f"leg {i} has invalid node_id/channel: {node!r}/{channel!r}")
        if (node, channel) in addresses:
            raise ReadbackError(f"duplicate mapping at leg {i}: {node}/M{channel + 1}")
        addresses.append((node, channel))
    return addresses


def address_for(st, leg):
    addresses = mappings(st)
    if not 0 <= leg < len(addresses):
        raise ReadbackError(f"unknown leg index {leg}")
    return addresses[leg]


def verify_feedback(st, leg, expected):
    if address_for(st, leg) != expected:
        raise ReadbackError(f"leg {leg} mapping changed")
    row = st["legs"][leg]
    age = row.get("pos_age_ms")
    if (row.get("online") is not True or type(row.get("pos")) != int or
            type(age) != int or not 0 <= age <= MAX_POS_AGE_MS):
        raise ReadbackError(f"leg {leg} has stale or invalid position feedback")
    return row


def read_address(node, channel):
    offset, sub = channel * 0x800, channel + 1
    deadline = time.monotonic() + SAMPLE_TIMEOUT
    sample = []
    for index, subindex, size, signed in (
            (0x6064 + offset, 0, 4, True), (0x2030, sub, 2, True),
            (0x2031, sub, 2, True), (0x6041 + offset, 0, 2, False)):
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise ReadbackError("stale SDO sample")
        sample.append(sdo(node, index, subindex, size, signed, remaining))
    if time.monotonic() > deadline:
        raise ReadbackError("stale SDO sample")
    return tuple(sample)


def read(leg):
    return read_address(*address_for(status(), leg))


def support_sample(st, t0):
    supports = {}
    for row in st["legs"]:
        name = row.get("name")
        if name in ("ML", "MR", "RC"):
            if name in supports:
                raise ReadbackError(f"duplicate support {name}")
            supports[name] = {key: row.get(key) for key in
                              ("node_id", "channel", "pos", "pos_age_ms", "online", "moving")}
    if set(supports) != {"ML", "MR", "RC"}:
        raise ReadbackError("missing support feedback")
    for name, row in supports.items():
        age = row["pos_age_ms"]
        if (row["online"] is not True or type(row["pos"]) != int or type(age) != int
                or not 0 <= age <= MAX_POS_AGE_MS):
            raise ReadbackError(f"{name} support feedback stale or invalid")
        if name != "RC" and row["moving"] is not False:
            raise ReadbackError(f"unexpected motion state for {name}")
    imu = st.get("imu") or {}
    # Firmware before 2026-12-02 does not send "a" (accelerometer); check it whenever present.
    for key in ("g", "gyro", "a"):
        values = imu.get(key)
        if key == "a" and values is None:
            continue
        if not isinstance(values, list) or len(values) != 3 or not all(
                type(v) in (int, float) and math.isfinite(v) for v in values):
            raise ReadbackError(f"missing or invalid IMU {key}")
    return {"t": round(time.monotonic() - t0, 3), "supports": supports, "imu": imu}


def observe_after_stop(address, move_start):
    # Read-only. Keep each failed read in the trace and bound retries by wall time.
    started = time.monotonic()
    samples = []
    first_sample_s = None
    zero_since = None
    zero_duration = 0.0
    while not samples or time.monotonic() - started < 4.0:
        sample = {}
        try:
            pos, pwm, current, sw = read_address(*address)
            sample["motor"] = (pos, pwm, current, sw)
        except Exception as exc:
            sample["motor_error"] = str(exc)
        elapsed = time.monotonic() - started
        sample["t"] = round(elapsed, 4)
        if first_sample_s is None:
            first_sample_s = elapsed
        if "motor" in sample and pwm == 0 and current == 0 and sw & 0x4f == 0x40:
            if zero_since is None:
                zero_since = elapsed
            zero_duration = elapsed - zero_since
        else:
            zero_since = None
            zero_duration = 0.0
        try:
            st = status()
            sample["estop"] = st.get("estop")
            sample["panel"] = support_sample(st, move_start)
        except Exception as exc:
            sample["panel_error"] = str(exc)
        samples.append(sample)
        if elapsed - first_sample_s >= 2.5:
            break
        time.sleep(0.03)
    return {"start_move_s": round(started - move_start, 4), "samples": samples,
            "zero_since_s": round(zero_since, 4) if zero_duration >= 0.5 else None,
            "zero_tail_s": round(zero_duration, 4)}


def rc_step(counts, run_dir, *, absolute=False, release_current_limit=0, arrival_tolerance=0,
            on_status=None, max_step=150, fast_panel_feedback=False):
    if not absolute and not 1 <= abs(counts) <= max_step:
        raise ValueError(f"rc-step requires a signed increment with magnitude 1 to {max_step} counts")
    st = status()
    indexes = [i for i, row in enumerate(st["legs"]) if row.get("name") == "RC"]
    if len(indexes) != 1 or address_for(st, indexes[0]) != (1, 1):
        raise ReadbackError("expected rear caster on node 1 M2")
    Path(run_dir).mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(mode="w", dir=run_dir, prefix="rc-step-", suffix=".json",
                                     delete=False) as output:
        print(f"RC step trace: {output.name}", flush=True)
        try:
            return move(indexes[0], counts, absolute=absolute, rc_output=output,
                        release_current_limit=release_current_limit, arrival_tolerance=arrival_tolerance,
                        on_status=on_status, rc_max_step=max_step,
                        fast_panel_feedback=fast_panel_feedback)
        except Exception as exc:
            if output.tell() == 0:
                json.dump({"error": str(exc), "requested_increment": counts}, output)
            raise


def move(leg, counts, absolute=False, rc_output=None, release_current_limit=0, arrival_tolerance=0,
         on_status=None, rc_max_step=150, fast_panel_feedback=False):
    st = status()
    address = address_for(st, leg)
    lg = verify_feedback(st, leg, address)
    g0 = st.get("imu", {}).get("g")
    lo, hi = lg["min"], lg["max"]
    t0 = time.monotonic()
    started_utc = datetime.now(timezone.utc).isoformat()
    support_trace = []
    baseline = read_address(*address)
    p0 = baseline[0]
    if rc_output is not None:
        if lg["name"] != "RC" or address != (1, 1) or not lg.get("commissioned") or not lg.get("ready"):
            raise ReadbackError("RC must be commissioned and ready on node 1 M2")
        if st.get("state") != "IDLE" or st.get("estop", {}).get("latched") is not False:
            raise ReadbackError("RC step requires idle MIB and released e-stop")
        if any(row.get("moving") is not False for row in st["legs"]):
            raise ReadbackError("a leg is moving or its state is unknown")
        if baseline[1] or abs(baseline[2]) > release_current_limit or baseline[3] & 0x4f != 0x40:
            raise ReadbackError("RC must start released with zero PWM and current within release tolerance")
        support_trace.append(support_sample(st, t0))
    if not lo <= p0 <= hi:
        raise ReadbackError(f"start count {p0} outside installed limits [{lo}, {hi}]")
    target = counts if absolute else p0 + counts
    if rc_output is not None and not lo <= target <= hi:
        raise ReadbackError("RC step target outside installed limits")
    distance = abs(target - p0)
    if rc_output is not None and not 1 <= distance <= rc_max_step:
        raise ReadbackError(f"RC target must be 1 to {rc_max_step} counts from actual position")
    step_lo, step_hi = sorted((p0, target))
    want = 1 if target > p0 else -1
    print(f"{lg['name']}: at {p0}, range [{lo}, {hi}], target {target} ({'abs' if absolute else f'{counts:+d}'})")
    trace, tripped, last_status = [], None, 0
    current_limit = GUARD_AMPS  # Same limit for RC and the main legs (Alex, 2026-12-02)
    arrival_reported = False
    within_survey_tolerance = False
    # The MIB ended the move short of the target and released the drive. Not a fault: report it
    # and let the caller re-plan from the actual count. Overshoot is never "short".
    stopped_short = False
    released_at = None
    saw_moving = False
    last_result = None
    monitor_timeout = 20 if rc_output is None else max(20, distance / 25 + 8)
    try:
        r = req(0x0A, bytes([leg, 0 if absolute or rc_output is not None else 1]) +
                struct.pack("<i", target if rc_output is not None else counts))
        if r != "OK":
            if rc_output is not None:
                json.dump({"started_utc": started_utc, "baseline": baseline, "target": target,
                           "support_trace": support_trace, "refusal": r}, rc_output)
                raise MoveRefused(r)
            print("move refused:", r)
            return
        while time.monotonic() - t0 < monitor_timeout:
            pos, pwm, cur, sw = read_address(*address)
            t = time.monotonic() - t0
            trace.append((round(t, 3), pos, pwm, cur, sw))
            back = [x for x in trace if x[0] <= t - SPEED_WINDOW_S]
            speed = (pos - back[-1][1]) / (t - back[-1][0]) if back else 0
            why = None
            if abs(speed) > GUARD_SPEED: why = f"speed {speed:.0f} counts/s"
            elif rc_output is not None and not step_lo - RC_STEP_MARGIN <= pos <= step_hi + RC_STEP_MARGIN:
                why = f"count {pos} outside step [{step_lo}, {step_hi}] with {RC_STEP_MARGIN}-count margin"
            elif want * (pos - p0) < -GUARD_WRONG: why = f"{pos - p0:+d} counts the wrong way"
            elif pwm is not None and abs(pwm) > GUARD_PWM * 32767: why = f"PWM {pwm * 100 / 32767:.1f} %"
            elif cur is not None and abs(cur) / 100 > current_limit: why = f"current {cur / 100:.1f} A"
            elif pos < lo - GUARD_OUT or pos > hi + GUARD_OUT: why = f"count {pos} outside [{lo}, {hi}]"
            else:
                win = [x for x in trace if x[0] >= t - STALL_S]
                if t > STALL_S and win and trace[0][0] <= t - STALL_S:
                    busy = sum(1 for x in win if x[2] is not None and abs(x[2]) > STALL_PWM * 32767)
                    span = max(x[1] for x in win) - min(x[1] for x in win)
                    if busy >= len(win) / 2 and span < STALL_COUNTS:
                        why = f"stall: PWM > {STALL_PWM * 100:.0f} % for {STALL_S} s with {span} counts of motion"
            if why:
                estop(); tripped = why
                print(f"  GUARD at {t:.2f} s: {why} -> E-STOP sent")
                break
            # Only a direct sample taken after the arrival reply can verify release.
            if arrival_reported:
                if pwm or abs(cur) > release_current_limit or sw & 0x4f != 0x40:
                    raise ReadbackError("RC still energized after reported move completion")
                if within_survey_tolerance and abs(pos - target) > arrival_tolerance:
                    raise ReadbackError("RC moved outside the survey tolerance during release")
                if stopped_short and abs(pos - last_result["final"]) > RELEASE_DRIFT:
                    raise ReadbackError("RC moved after stopping short")
                if released_at is None:
                    released_at = t
            if t - last_status > 0.25:
                last_status = t
                st_move = status()
                if on_status:
                    on_status(st_move)
                m = verify_feedback(st_move, leg, address)
                if rc_output is not None:
                    support_trace.append(support_sample(st_move, t0))
                    last_result = m["last_move"]
                    saw_moving |= m["moving"] is True and last_result.get("target") == target
                if m["moving"] is False and m["last_move"]["outcome"].lower() not in ("moving", "none") and t > 0.5:
                    if rc_output is None:
                        break
                    if last_result.get("target") != target:
                        raise ReadbackError("terminal result target differs from commanded RC target")
                    if (arrival_tolerance and last_result.get("reason", "").startswith("not within ")
                            and abs(last_result["final"] - target) <= arrival_tolerance):
                        within_survey_tolerance = True
                    final = last_result.get("final")
                    if (not within_survey_tolerance and last_result["outcome"].lower() != "arrived"
                            and last_result.get("reason", "").startswith(SHORTFALL_REASONS)
                            and type(final) is int and want * (final - p0) >= 0
                            and want * (target - final) > 0):
                        stopped_short = True
                    if (last_result["outcome"].lower() != "arrived" and not within_survey_tolerance
                            and not stopped_short):
                        raise ReadbackError(f"RC move {last_result['outcome']}: {last_result.get('reason', '')}")
                    if not saw_moving and last_result == lg.get("last_move"):
                        raise ReadbackError("RC terminal result unchanged since before command")
                    if not arrival_reported:
                        arrival_reported = True
                        continue  # Sample directly after the arrival reply.
                    release_tail = 0 if fast_panel_feedback and not (within_survey_tolerance or stopped_short) else 1
                    if released_at is not None and t - released_at >= release_tail:
                        break
            time.sleep(0.03)
        else:
            raise ReadbackError("move monitoring timed out")
    except MoveRefused:
        raise
    except Exception as exc:
        estop()
        tripped = str(exc)
        print(f"  GUARD: {exc} -> E-STOP sent")
    except KeyboardInterrupt:
        estop(); tripped = "keyboard"; print("  interrupted -> E-STOP sent")
    if rc_output is None:
        time.sleep(0.1 if fast_panel_feedback else 1.0)
    m, g1 = {"last_move": last_result}, None
    release_check = None
    observation = None
    if rc_output is not None and tripped and arrival_reported:
        observation = observe_after_stop(address, t0)
        first = observation["samples"][0]
        release_check = first.get("motor") or {"error": first.get("motor_error")}
        if observation["zero_since_s"] is None:
            print("  Post-stop observation did not establish a 0.5 s released zero-current tail")
        else:
            print(f"  Post-stop sustained zero began at {observation['zero_since_s']} s "
                  f"from observation start (zero tail {observation['zero_tail_s']} s)")
    elif rc_output is not None and tripped:
        try:
            release_check = read_address(*address)
            support_trace.append(support_sample(status(), t0))
        except Exception as exc:
            release_check = {"error": str(exc)}
    if not tripped:
        try:
            st1 = status()
            if on_status:
                on_status(st1)
            m = verify_feedback(st1, leg, address)
            if rc_output is not None:
                support_trace.append(support_sample(st1, t0))
                if m["moving"] is not False or m["last_move"] != last_result:
                    raise ReadbackError("RC terminal result changed during release confirmation")
            g1 = st1.get("imu", {}).get("g")
        except Exception as exc:
            estop()
            tripped = str(exc)
    if g0 and g1 and math.hypot(*g0) and math.hypot(*g1):
        dg = [b - a for a, b in zip(g0, g1)]
        ang = math.degrees(math.acos(max(-1, min(1, sum(a * b for a, b in zip(g0, g1)) / (math.hypot(*g0) * math.hypot(*g1))))))
        print(f"  IMU gravity {[round(x, 3) for x in g0]} -> {[round(x, 3) for x in g1]}: change {[round(x, 3) for x in dg]}, tilt {ang:.2f} deg")
    else:
        dg = None
    pwms = [abs(x[2]) for x in trace if x[2] is not None]; curs = [abs(x[3]) for x in trace if x[3] is not None]
    ps = [x[1] for x in trace]
    sp = [abs((trace[i][1] - trace[i - 3][1]) / (trace[i][0] - trace[i - 3][0])) for i in range(3, len(trace)) if trace[i][0] > trace[i - 3][0]]
    if trace:
        print(f"  end {ps[-1]} ({ps[-1] - p0:+d} from start, {ps[-1] - target:+d} from target); moved {min(ps)}..{max(ps)}; "
          f"max PWM {max(pwms) * 100 / 32767:.1f} %, max current {max(curs) / 100:.2f} A, max speed {max(sp) if sp else 0:.0f} counts/s")
    print(f"  MIB: {m['last_move']}{'  GUARD: ' + tripped if tripped else ''}")
    if within_survey_tolerance and not tripped:
        print(f"  Released within survey tolerance ({arrival_tolerance} counts)")
    if stopped_short and not tripped:
        print(f"  Stopped short at {m['last_move'].get('final')} and released; no e-stop")
    name = time.strftime("%H%M%S") + f"_leg{leg}_{'abs' if absolute else 'rel'}{counts:+d}.json"
    record = {"leg": leg, "node_id": address[0], "channel": address[1], "counts": counts,
              "absolute": absolute, "start": p0, "target": target, "range": [lo, hi],
              "trace": trace, "result": m["last_move"], "guard": tripped, "g0": g0, "g1": g1}
    if rc_output is not None:
        record.update(started_utc=started_utc, baseline=baseline, support_trace=support_trace,
                      release_first_seen_s=released_at, after_guard=release_check, command_absolute=True,
                      post_stop_observation=observation,
                      step_margin_counts=RC_STEP_MARGIN, current_limit_a=current_limit,
                      within_survey_tolerance=within_survey_tolerance and not tripped,
                      stopped_short=stopped_short and not tripped)
        json.dump(record, rc_output)
    else:
        os.makedirs(OUT, exist_ok=True)
        with open(os.path.join(OUT, name), "w") as output:
            json.dump(record, output)
    if tripped:
        raise ReadbackError(tripped)
    return {**m["last_move"], "peak_current_a": max(curs, default=0) / 100,
            "within_survey_tolerance": within_survey_tolerance, "stopped_short": stopped_short,
            "start": p0}


GROUP_LEGS = ("ML", "MR", "RC")  # SEAT_COUNTS payload order
GROUP_STALE_S = 0.5


def group_move(target, run_dir=None, on_status=None):
    """Move ML, MR and RC together (firmware SEAT_COUNTS group move) to absolute counts.

    Each leg's count, PWM and current are read over SDO while the group moves, with the same
    limits as single-leg moves; any trip sends the panel E-STOP. Returns the final outcome and
    counts. A group the firmware stopped (a leg ended short) is a result, not a fault.
    """
    st = status()
    legs = {row["name"]: (i, row) for i, row in enumerate(st["legs"]) if row.get("name") in GROUP_LEGS}
    if set(legs) != set(GROUP_LEGS):
        raise ReadbackError("missing ML, MR or RC")
    addresses = {name: address_for(st, i) for name, (i, _) in legs.items()}
    start = {name: verify_feedback(st, i, addresses[name])["pos"] for name, (i, _) in legs.items()}
    bounds = {name: (row["min"], row["max"]) for name, (_, row) in legs.items()}
    want = {name: (target[name] > start[name]) - (target[name] < start[name]) for name in GROUP_LEGS}
    print(f"Group move {start} -> {target}", flush=True)
    t0 = time.monotonic()
    trace, tripped, outcome = [], None, None
    r = req(0x10, struct.pack("<iii", *(target[name] for name in GROUP_LEGS)))
    if r != "OK":
        raise MoveRefused(r)
    try:
        last_status, saw_moving = 0.0, False
        # The bus drops the odd SDO frame (~1.6/s on the TWAI driver). A missed read reuses the
        # leg's last good sample; only feedback older than GROUP_STALE_S trips the guard.
        last_good = {name: (0.0, (start[name], 0, 0, 0)) for name in GROUP_LEGS}
        while time.monotonic() - t0 < 45:
            t = time.monotonic() - t0
            row = {"t": round(t, 3)}
            for name in GROUP_LEGS:
                try:
                    last_good[name] = (t, read_address(*addresses[name]))
                except ReadbackError:
                    row.setdefault("missed", []).append(name)
                    if t - last_good[name][0] > GROUP_STALE_S:
                        tripped = f"{name} feedback stale for {t - last_good[name][0]:.2f} s"
                        raise ReadbackError(tripped)
                pos, pwm, cur, sw = last_good[name][1]
                row[name] = (pos, pwm, cur, sw)
                back = [x for x in trace if x["t"] <= t - SPEED_WINDOW_S]
                speed = (pos - back[-1][name][0]) / (t - back[-1]["t"]) if back else 0
                lo, hi = bounds[name]
                if abs(speed) > GUARD_SPEED: tripped = f"{name} speed {speed:.0f} counts/s"
                elif want[name] * (pos - start[name]) < -GUARD_WRONG: tripped = f"{name} {pos - start[name]:+d} counts the wrong way"
                elif pwm is not None and abs(pwm) > GUARD_PWM * 32767: tripped = f"{name} PWM {pwm * 100 / 32767:.1f} %"
                elif cur is not None and abs(cur) / 100 > GUARD_AMPS: tripped = f"{name} current {cur / 100:.1f} A"
                elif pos < lo - GUARD_OUT or pos > hi + GUARD_OUT: tripped = f"{name} count {pos} outside [{lo}, {hi}]"
                if tripped:
                    raise ReadbackError(tripped)
            trace.append(row)
            if t - last_status > 0.25:
                last_status = t
                st = status()
                if on_status:
                    on_status(st)
                if st.get("estop", {}).get("latched"):
                    raise ReadbackError("e-stop latched during the group move")
                outcome = st.get("seat_elevation_outcome")
                saw_moving |= outcome == "moving"
                if outcome in ("arrived", "stopped") and (saw_moving or t > 1.0):
                    break
            time.sleep(0.02)
        else:
            raise ReadbackError("group move monitoring timed out")
    except Exception as exc:
        estop()
        tripped = tripped or str(exc)
        print(f"  GUARD: {tripped} -> E-STOP sent", flush=True)
    final = {}
    try:
        final = {name: read_address(*addresses[name])[0] for name in GROUP_LEGS}
    except Exception:
        pass
    peaks = {name: max((abs(x[name][2] or 0) for x in trace), default=0) / 100 for name in GROUP_LEGS}
    print(f"  {outcome or 'no outcome'}: end {final}; peak current {peaks}", flush=True)
    if run_dir:
        Path(run_dir).mkdir(parents=True, exist_ok=True)
        name = os.path.join(run_dir, time.strftime("group-%H%M%S.json"))
        with open(name, "w") as output:
            json.dump({"start": start, "target": target, "outcome": outcome, "final": final,
                       "guard": tripped, "trace": trace}, output)
    if tripped:
        raise ReadbackError(tripped)
    return {"outcome": outcome, "final": final, "start": start, "peak_current_a": peaks}


if __name__ == "__main__":
    cmd = sys.argv[1]
    if cmd == "status":
        st = status(); print(st["state"], "estop", st["estop"]["latched"])
        for i, lg in enumerate(st["legs"]): print(i, json.dumps(lg))
    elif cmd == "rc-step":
        rc_step(int(sys.argv[2]), sys.argv[3])
    elif cmd == "read":
        print(read(int(sys.argv[2])))
    elif cmd == "range":
        address_for(status(), int(sys.argv[2]))
        print(req(0x0B, bytes([int(sys.argv[2])]) + struct.pack("<ii", int(sys.argv[3]), int(sys.argv[4]))))
    elif cmd == "estop":
        estop(); time.sleep(0.3); print("E-STOP latched:", status()["estop"]["latched"])
    elif cmd == "clear":
        print(req(0x08, bytes([2])))
    elif cmd == "move":
        move(int(sys.argv[2]), int(sys.argv[3]), len(sys.argv) > 4 and sys.argv[4] == "abs")
