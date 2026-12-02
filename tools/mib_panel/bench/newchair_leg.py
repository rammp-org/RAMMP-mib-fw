"""Guarded leg moves on the new chair over Ethernet (MIB service link, tcp :5555).

    newchair_leg.py status
    newchair_leg.py move <leg index> <counts> [abs]      relative by default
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
import sys, time, json, struct, os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from mibnet import Link, frame

GUARD_SPEED, GUARD_WRONG, GUARD_PWM, GUARD_AMPS, GUARD_OUT = 900, 80, 0.30, 20.0, 100
STALL_PWM, STALL_COUNTS, STALL_S = 0.05, 15, 2.5
OUT = "/tmp/newchair_moves"
L = None
SAMPLE_TIMEOUT = 0.5  # Four SDO reads normally complete within one polling interval.
MAX_POS_AGE_MS = 2000  # Includes a full round of idle-leg refreshes.


class ReadbackError(RuntimeError):
    pass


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


def move(leg, counts, absolute=False):
    st = status()
    address = address_for(st, leg)
    lg = verify_feedback(st, leg, address)
    g0 = st.get("imu", {}).get("g")
    lo, hi = lg["min"], lg["max"]
    p0 = read_address(*address)[0]
    if not lo <= p0 <= hi:
        raise ReadbackError(f"start count {p0} outside installed limits [{lo}, {hi}]")
    target = counts if absolute else p0 + counts
    want = 1 if target > p0 else -1
    print(f"{lg['name']}: at {p0}, range [{lo}, {hi}], target {target} ({'abs' if absolute else f'{counts:+d}'})")
    trace, t0, tripped, last_status = [], time.monotonic(), None, 0
    try:
        r = req(0x0A, bytes([leg, 0 if absolute else 1]) + struct.pack("<i", counts))
        if r != "OK":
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
            elif want * (pos - p0) < -GUARD_WRONG: why = f"{pos - p0:+d} counts the wrong way"
            elif pwm is not None and abs(pwm) > GUARD_PWM * 32767: why = f"PWM {pwm * 100 / 32767:.1f} %"
            elif cur is not None and abs(cur) / 100 > GUARD_AMPS: why = f"current {cur / 100:.1f} A"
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
            if t - last_status > 0.25:
                last_status = t
                m = verify_feedback(status(), leg, address)
                if m["moving"] is False and m["last_move"]["outcome"].lower() not in ("moving", "none") and t > 0.5:
                    break
            time.sleep(0.03)
        else:
            raise ReadbackError("move monitoring timed out")
    except Exception as exc:
        estop()
        tripped = str(exc)
        print(f"  GUARD: {exc} -> E-STOP sent")
    except KeyboardInterrupt:
        estop(); tripped = "keyboard"; print("  interrupted -> E-STOP sent")
    time.sleep(1.0)
    m, g1 = {"last_move": None}, None
    if not tripped:
        try:
            st1 = status()
            m = verify_feedback(st1, leg, address)
            g1 = st1.get("imu", {}).get("g")
        except Exception as exc:
            estop()
            tripped = str(exc)
    import math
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
    os.makedirs(OUT, exist_ok=True)
    with open(os.path.join(OUT, name), "w") as output:
        json.dump({"leg": leg, "node_id": address[0], "channel": address[1], "counts": counts, "absolute": absolute, "start": p0, "target": target, "range": [lo, hi],
               "trace": trace, "result": m["last_move"], "guard": tripped, "g0": g0, "g1": g1}, output)
    if tripped:
        raise ReadbackError(tripped)


if __name__ == "__main__":
    cmd = sys.argv[1]
    if cmd == "status":
        st = status(); print(st["state"], "estop", st["estop"]["latched"])
        for i, lg in enumerate(st["legs"]): print(i, json.dumps(lg))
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
