"""MIB reliability: the chair stress run of 2026-12-02/03, before and after.

Before = the image the chair ran, f232192 (espp 1.4.9). After = the soak image: the health
record, the fixes and espp 1.5.0, built with -DMIB_SOAK_INHIBIT=ON so that no actuator output
could leave the MIB. Same suite, same parameters, same runner, one host on the chair LAN.

    python3 docs/mib-reliability/make_figures.py <alex_style dir>

draws figures/ from the numbers in data/. To rebuild data/ from the run's own logs (not in the
repo: the soak logger's ping.csv and mib_health.csv, and the runner's stress-run-after-mib.json):

    python3 docs/mib-reliability/make_figures.py <alex_style dir> \
        --ping ping.csv --health mib_health.csv --after stress-run-after-mib.json

data/ping-per-test.csv    MIB ping (1 Hz, from the host) inside each test's window, both runs
data/test-windows.csv     when each test ran, and what it sent
data/mib-health.csv       the health record, read with "MIB?" on UDP :5556 every 10 s (after only)
"""
import argparse
import csv
import json
import statistics
import sys
from datetime import datetime, timedelta
from pathlib import Path

HERE = Path(__file__).resolve().parent
FIG = HERE / "figures"
DATA = HERE / "data"

# What each test sends (the runner's parameters), for the figure's row labels.
TESTS = {
    "T1a": "T1a participant churn, 4",
    "T2a": "T2a 7 participants held",
    "T2b": "T2b 11 participants held",
    "T3": "T3 endpoint churn, 3 x 20",
    "T5": "T5 malformed discovery, 20/s",
    "T4a": "T4a INFO_TS flood, to 5000/s",
    "T4b": "T4b junk flood, to 5000/s",
    "T4c": "T4c 4 and 8 KB fragments",
    "T6": "T6 same-GUID restart, 6",
    "T2c": "T2c 25 participants held",
    "T1b": "T1b participant churn, 12",
    "T7": "T7 8 stuck TCP clients",
}
# The record of each test that is compared: the other users' DDS participants on the chair's
# Jetson stopped announcing on the chair LAN at 02:06:20, inside the first T2b, so T2b was run
# again; T2a was run again at the end to measure what that change did.
COMPARED = {"T2a": "T2a 1st run", "T2b": "T2b re-run"}
SAME_BACKGROUND = ("T1a", "T2a")
RUN_END = "2026-12-03T03:03:20"  # the after run's last snapshot; later rows are another test

HEALTH_COLUMNS = [
    "iso", "uptime_s", "version", "boots", "reset_reason", "heap_int_free", "heap_int_min",
    "heap_int_largest", "psram_min", "tasks", "stack_min_task", "stack_min_free",
    "sfr_unexpected_sn", "history_overwrite_drops", "dl_readers", "dl_writers", "dr_readers",
    "dr_writers", "can_state", "can_tx_err", "can_rx_err", "can_bus_errors", "can_hb_failures",
    "console_dropped", "twdt_panic", "twdt_watched",
]


def iso_add(iso: str, seconds: float) -> str:
    return (datetime.fromisoformat(iso) + timedelta(seconds=seconds)).isoformat(timespec="seconds")


def rebuild_data(ping_csv: Path, health_csv: Path, after_json: Path) -> None:
    DATA.mkdir(exist_ok=True)
    comparison = json.loads(after_json.read_text())["comparison"]

    mib = []  # (iso, ok, rtt_ms) of every echo to the MIB
    with ping_csv.open() as f:
        for r in csv.DictReader(f):
            if r["label"] == "mib":
                mib.append((r["iso"], r["ok"] == "1", float(r["rtt_ms"]) if r["rtt_ms"] else None))

    def window(t0: str, seconds: int) -> dict:
        end = iso_add(t0, seconds)
        rows = [m for m in mib if t0 <= m[0] < end]
        rtt = sorted(m[2] for m in rows if m[1])
        return {"start": t0, "window_s": seconds, "echoes": len(rows),
                "lost": sum(1 for m in rows if not m[1]),
                "median_ms": round(statistics.median(rtt), 2),
                "p99_ms": round(rtt[min(len(rtt) - 1, int(0.99 * len(rtt)))], 2),
                "max_ms": round(rtt[-1], 2)}

    ping_rows, window_rows = [], []
    for c in comparison:
        label = c["label"]
        test = label.split()[0]
        compared = COMPARED.get(test, label) == label
        for run, image in (("before", "f232192"), ("after", "b714554")):
            rec = c[run]
            w = window(rec["t0_iso"], rec["window_s"])
            # The runner's own figures for the same window must agree with the log.
            theirs = rec["ping"]["mib"]
            assert (w["lost"], w["max_ms"]) == (theirs["lost"], theirs["rtt_max_ms"]), (label, w, theirs)
            if run == "before" and not compared:
                continue  # the before run has one record per test
            ping_rows.append({"test": test, "record": label if run == "after" else test, "run": run,
                              "image": image, "compared": "yes" if compared else "no",
                              "same_background": "yes" if test in SAME_BACKGROUND else "no", **w})
            window_rows.append({"test": test, "record": label if run == "after" else test,
                                "run": run, "image": image, "start": rec["t0_iso"],
                                "end": iso_add(rec["t0_iso"], rec["window_s"]),
                                "sends": TESTS[test], "runner_rc": rec["rc"]})

    write_csv(DATA / "ping-per-test.csv", ping_rows)
    write_csv(DATA / "test-windows.csv", window_rows)

    with health_csv.open() as f:
        health = [{k: r[k] for k in HEALTH_COLUMNS} for r in csv.DictReader(f)
                  if r["ok"] == "1" and r["iso"] <= RUN_END]
    write_csv(DATA / "mib-health.csv", health)


def write_csv(path: Path, rows: list) -> None:
    with path.open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]), lineterminator="\n")
        w.writeheader()
        w.writerows(rows)


def read_csv(path: Path) -> list:
    with path.open() as f:
        return list(csv.DictReader(f))


def fig_ping(ax, plt) -> None:
    p = ax.colors()
    rows = [r for r in read_csv(DATA / "ping-per-test.csv") if r["compared"] == "yes"]
    tests = list(TESTS)
    before = {r["test"]: float(r["max_ms"]) for r in rows if r["run"] == "before"}
    after = {r["test"]: float(r["max_ms"]) for r in rows if r["run"] == "after"}
    # Like-for-like rows first, then the order the tests ran in.
    order = list(SAME_BACKGROUND) + [t for t in tests if t not in SAME_BACKGROUND]

    fig, a = plt.subplots(figsize=(9.2, 7.2))
    h = 0.36
    for i, t in enumerate(order):
        for dy, values, color in ((-h / 2, before, p["series"][0]), (h / 2, after, p["series"][1])):
            a.barh(i + dy, values[t], height=h, color=color)
            a.annotate(f"{values[t]:.1f}", xy=(values[t], i + dy), xytext=(5, 0),
                       textcoords="offset points", va="center", color=p["muted"], fontsize=8,
                       fontfamily="Roboto Mono")
    a.set_yticks(range(len(order)), [TESTS[t] for t in order])
    a.invert_yaxis()
    a.grid(axis="y", visible=False)
    a.grid(axis="x", visible=True)
    a.tick_params(axis="y", colors=p["ink"], length=0)
    a.set_xlim(0, 40)
    split = len(SAME_BACKGROUND) - 0.5
    a.axhline(split, color=p["warning"], linestyle=(0, (4, 3)), linewidth=1)
    a.annotate("above this line: the same background DDS traffic in both runs\n"
               "below: the Jetson's other participants had gone quiet in the after run",
               xy=(1, split), xycoords=("axes fraction", "data"), xytext=(-4, 5),
               textcoords="offset points", ha="right", va="bottom", color=p["muted"], fontsize=8,
               linespacing=1.5)
    a.set_xlabel("Largest ping round trip to the MIB during the test, ms")
    a.set_ylabel("Test")
    handles = [plt.Rectangle((0, 0), 1, 1, color=p["series"][0]),
               plt.Rectangle((0, 0), 1, 1, color=p["series"][1])]
    a.legend(handles, ["Before: f232192, espp 1.4.9", "After: soak image, espp 1.5.0"],
             loc="lower left", bbox_to_anchor=(0, 1.085), ncol=2, frameon=False, fontsize=8.5,
             handlelength=1, handleheight=1, borderaxespad=0)
    ax.title(a, "MIB ping under the stress suite, before and after",
             "1 Hz echoes from the chair's Jetson. No echo was lost in either run; the median is "
             "0.72 ms in both.")
    fig.subplots_adjust(left=0.27, right=0.96, top=0.86, bottom=0.08)
    ax.save(fig, FIG / "ping-max-rtt.png", dpi=170)
    plt.close(fig)


def fig_heap(ax, plt) -> None:
    import matplotlib.dates as mdates

    p = ax.colors()
    health = read_csv(DATA / "mib-health.csv")
    windows = [w for w in read_csv(DATA / "test-windows.csv") if w["run"] == "after"]
    t = [datetime.fromisoformat(r["iso"]) for r in health]

    fig, a = plt.subplots(figsize=(11, 5.2))
    for key, label, color in (("heap_int_free", "free", p["series"][0]),
                              ("heap_int_largest", "largest free block", p["series"][2]),
                              ("heap_int_min", "lowest free since boot", p["series"][1])):
        a.plot(t, [int(r[key]) / 1000 for r in health], label=label, color=color)
    a.set_ylim(0, 180)
    for i, w in enumerate(windows):
        s, e = datetime.fromisoformat(w["start"]), datetime.fromisoformat(w["end"])
        a.axvspan(s, e, color=p["grid"], alpha=0.75 if i % 2 == 0 else 0.4, linewidth=0)
        a.annotate(w["test"], xy=(s + (e - s) / 2, 180), xytext=(0, -4 - 10 * (i % 2)),
                   textcoords="offset points", ha="center", va="top", color=p["muted"],
                   fontsize=7.5, fontfamily="Roboto Mono")
    a.xaxis.set_major_formatter(mdates.DateFormatter("%H:%M"))
    a.xaxis.set_major_locator(mdates.MinuteLocator(byminute=range(0, 60, 10)))
    a.set_xlim(t[0], datetime.fromisoformat(RUN_END) + timedelta(minutes=1))
    a.set_xlabel("Time on 2026-12-03, hh:mm")
    a.set_ylabel("Internal heap, kB")
    ax.label_lines(a)
    ax.title(a, "MIB internal heap across the after run",
             "Health record read every 10 s over UDP. Shaded: the tests. Boot at 01:02; the "
             "floods are T4a to T4c.")
    fig.subplots_adjust(left=0.07, right=0.84, top=0.88, bottom=0.12)
    ax.save(fig, FIG / "heap-after-run.png", dpi=170)
    plt.close(fig)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("alex_style", type=Path, help="the alex-style guide's matplotlib directory")
    ap.add_argument("--ping", type=Path)
    ap.add_argument("--health", type=Path)
    ap.add_argument("--after", type=Path)
    args = ap.parse_args()
    if args.ping or args.health or args.after:
        if not (args.ping and args.health and args.after):
            sys.exit("--ping, --health and --after go together")
        rebuild_data(args.ping, args.health, args.after)

    sys.path.insert(0, str(args.alex_style))
    import alex_style as ax
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    ax.use("dark")
    FIG.mkdir(exist_ok=True)
    fig_ping(ax, plt)
    fig_heap(ax, plt)


if __name__ == "__main__":
    main()
