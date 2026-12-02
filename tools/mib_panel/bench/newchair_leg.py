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
E-STOP is sent at once if: speed > 900 counts/s, > 80 counts the wrong way, |PWM| > 30 %,
current > 20 A, or the count leaves the leg's range by > 100. Every move's trace is saved.
"""
import sys, time, json, struct, os, math
from datetime import datetime, timezone
from pathlib import Path
import tempfile
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from mibnet import Link, frame

GUARD_SPEED, GUARD_WRONG, GUARD_PWM, GUARD_AMPS, GUARD_OUT = 900, 80, 0.30, 20.0, 100
RC_STEP_MARGIN = 5  # Counts beyond either end of this single step.
STALL_PWM, STALL_COUNTS, STALL_S = 0.05, 15, 2.5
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
    for key in ("g", "gyro"):
        values = imu.get(key)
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


def rc_step(counts, run_dir):
    if not 1 <= abs(counts) <= 150:
        raise ValueError("rc-step requires a signed increment with magnitude 1 to 150 counts")
    st = status()
    indexes = [i for i, row in enumerate(st["legs"]) if row.get("name") == "RC"]
    if len(indexes) != 1 or address_for(st, indexes[0]) != (1, 1):
        raise ReadbackError("expected rear caster on node 1 M2")
    Path(run_dir).mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(mode="w", dir=run_dir, prefix="rc-step-", suffix=".json",
                                     delete=False) as output:
        print(f"RC step trace: {output.name}", flush=True)
        try:
            move(indexes[0], counts, rc_output=output)
        except Exception as exc:
            if output.tell() == 0:
                json.dump({"error": str(exc), "requested_increment": counts}, output)
            raise


def move(leg, counts, absolute=False, rc_output=None):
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
        if baseline[1:3] != (0, 0) or baseline[3] & 0x4f != 0x40:
            raise ReadbackError("RC must start released with zero PWM and current")
        support_trace.append(support_sample(st, t0))
    if not lo <= p0 <= hi:
        raise ReadbackError(f"start count {p0} outside installed limits [{lo}, {hi}]")
    target = counts if absolute else p0 + counts
    if rc_output is not None and not lo <= target <= hi:
        raise ReadbackError("RC step target outside installed limits")
    step_lo, step_hi = sorted((p0, target))
    want = 1 if target > p0 else -1
    print(f"{lg['name']}: at {p0}, range [{lo}, {hi}], target {target} ({'abs' if absolute else f'{counts:+d}'})")
    trace, tripped, last_status = [], None, 0
    current_limit = 10.0 if rc_output is not None else GUARD_AMPS
    arrival_reported = False
    released_at = None
    saw_moving = False
    last_result = None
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
        while time.monotonic() - t0 < 20:
            pos, pwm, cur, sw = read_address(*address)
            t = time.monotonic() - t0
            trace.append((round(t, 3), pos, pwm, cur, sw))
            back = [x for x in trace if x[0] <= t - 0.1]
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
                if pwm or cur or sw & 0x4f != 0x40:
                    raise ReadbackError("RC still energized after reported move completion")
                if released_at is None:
                    released_at = t
            if t - last_status > 0.25:
                last_status = t
                st_move = status()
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
                    if last_result["outcome"].lower() != "arrived":
                        raise ReadbackError(f"RC move {last_result['outcome']}: {last_result.get('reason', '')}")
                    if not saw_moving and last_result == lg.get("last_move"):
                        raise ReadbackError("RC terminal result unchanged since before command")
                    if not arrival_reported:
                        arrival_reported = True
                        continue  # Sample directly after the arrival reply.
                    if released_at is not None and t - released_at >= 1:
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
        time.sleep(1.0)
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
    name = time.strftime("%H%M%S") + f"_leg{leg}_{'abs' if absolute else 'rel'}{counts:+d}.json"
    record = {"leg": leg, "node_id": address[0], "channel": address[1], "counts": counts,
              "absolute": absolute, "start": p0, "target": target, "range": [lo, hi],
              "trace": trace, "result": m["last_move"], "guard": tripped, "g0": g0, "g1": g1}
    if rc_output is not None:
        record.update(started_utc=started_utc, baseline=baseline, support_trace=support_trace,
                      release_first_seen_s=released_at, after_guard=release_check, command_absolute=True,
                      post_stop_observation=observation,
                      step_margin_counts=RC_STEP_MARGIN, current_limit_a=current_limit)
        json.dump(record, rc_output)
    else:
        os.makedirs(OUT, exist_ok=True)
        with open(os.path.join(OUT, name), "w") as output:
            json.dump(record, output)
    if tripped:
        raise ReadbackError(tripped)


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
