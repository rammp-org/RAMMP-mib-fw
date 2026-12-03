#!/usr/bin/env python3
"""Read the MIB's health record over UDP :5556, without touching the panel's TCP session.

    python3 mib_health.py                 one read: INFO with its "health" object
    python3 mib_health.py --tasks         the task table: stack never used and run time
    python3 mib_health.py --every 10      a JSON line every 10 s (append to a log), with the
                                          host's time; a read that gets no answer is logged too

The MIB answers "MIB?" and "MIB?tasks" with one datagram to the asker. It sends nothing on its
own, and a read changes nothing on the MIB. Python standard library only.
"""
import argparse
import json
import socket
import sys
import time


def query(host, port, what, timeout):
    """One question, one answer: the reply as a dict, or None when none came in time."""
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.settimeout(timeout)
        s.connect((host, port))  # unicast only, and replies from anyone else are dropped
        try:
            s.send(what)
            return json.loads(s.recv(65535).decode())
        except (OSError, ValueError):
            return None


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--host", default="192.168.4.1")
    ap.add_argument("--port", type=int, default=5556)
    ap.add_argument("--tasks", action="store_true", help="the task table instead of INFO")
    ap.add_argument("--every", type=float, metavar="S", help="repeat every S seconds (>= 1)")
    ap.add_argument("--timeout", type=float, default=1.0)
    args = ap.parse_args()
    what = b"MIB?tasks" if args.tasks else b"MIB?"
    if args.every is None:
        reply = query(args.host, args.port, what, args.timeout)
        if reply is None:
            sys.exit(f"no answer from {args.host}:{args.port}")
        print(json.dumps(reply, indent=1))
        return
    period = max(1.0, args.every)
    while True:
        started = time.time()
        reply = query(args.host, args.port, what, args.timeout)
        print(json.dumps({"host_time": round(started, 3), "reply": reply}), flush=True)
        time.sleep(max(0.0, period - (time.time() - started)))


if __name__ == "__main__":
    main()
