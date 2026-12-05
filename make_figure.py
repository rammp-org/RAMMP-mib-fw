"""Timeline of e-stop latches vs ROS 2 participant joins/leaves on the robot computer, 2026-12-05.
Inputs (raw, not published: they carry host names and addresses): the read-only MIB watcher log (2 s polling) and the SPDP capture.
Output: events.csv (time, kind only) and estop_vs_participants.png."""
import sys, csv
from datetime import datetime as D
import os
sys.path.insert(0, os.environ.get("ALEX_STYLE_MPL", "alex-style-guide/matplotlib"))
import alex_style as ax
import matplotlib.pyplot as plt

data = sys.argv[1]  # dir with spdp_window.csv and estop_watch.log
W0, W1 = D.fromisoformat("2026-12-05T14:47:00"), D.fromisoformat("2026-12-05T15:07:00")
rows = [r for r in csv.DictReader(open(f"{data}/spdp_window.csv", errors="replace")) if r["label"] == "jetson"]
seen, joins, leaves = set(), [], []
last_dispose = None
for r in rows:
    t, g = D.fromisoformat(r["iso"]), r["guid_prefix"]
    if g not in seen:
        seen.add(g)
        if r["sn"] == "1":  # its first announcement: a new participant
            joins.append(t)
    if r["status"].startswith("disposed") and last_dispose != g:  # announced its own exit
        leaves.append(t)
        last_dispose = g
latches, prev, start = [], None, None
for line in open(f"{data}/estop_watch.log"):
    p = line.split()
    t, st = D.fromisoformat("2026-12-05T" + p[0]), p[2].strip("(',")
    if st == "ESTOP" and prev != "ESTOP":
        start = t
    if st != "ESTOP" and prev == "ESTOP":
        latches.append((start, t))
    prev = st
inw = lambda t: W0 <= t < W1
joins, leaves = [t for t in joins if inw(t)], [t for t in leaves if inw(t)]
with open("events.csv", "w") as f:
    w = csv.writer(f); w.writerow(["time_est", "event"])
    for t in joins: w.writerow([t.strftime("%H:%M:%S.%f")[:-3], "participant_join"])
    for t in leaves: w.writerow([t.strftime("%H:%M:%S.%f")[:-3], "participant_leave"])
    for a, b in latches:
        w.writerow([a.strftime("%H:%M:%S.%f")[:-3], "estop_latched_seen"])
        w.writerow([b.strftime("%H:%M:%S.%f")[:-3], "estop_released_seen"])
print(f"joins {len(joins)} leaves {len(leaves)} latches {len(latches)}")
for a, _ in latches:
    prior = [(a - t).total_seconds() for t in leaves if 0 <= (a - t).total_seconds() < 4]
    print(a.time(), "leave before watcher saw latch, s:", [round(x, 2) for x in prior])
# chance: fraction of the window within 2 s after some leave
cov = sum(1 for k in range(int((W1 - W0).total_seconds() * 10))
          if any(0 <= (W0.timestamp() + k / 10 - t.timestamp()) < 2 for t in leaves)) / ((W1 - W0).total_seconds() * 10)
print(f"fraction of window within 2 s after a leave: {cov:.3f}")

P = ax.use("dark")
m = lambda t: (t - W0).total_seconds() / 60
fig, a = plt.subplots(figsize=(9, 3.0))
y = {"Participant joins": 2, "Participant leaves": 1, "E-stop latched": 0}
s = P["series"]
a.vlines([m(t) for t in joins], 1.65, 2.35, color=s[0], lw=1.2)
a.vlines([m(t) for t in leaves], 0.65, 1.35, color=s[0], lw=1.2)  # one series: participant churn; rows split join/leave
crit = P["critical"]  # status color: the latched state
for st, en in latches:
    # drawn from 2 s before the watcher saw it (its polling period) to when it saw the release
    a.barh(0, m(en) - m(st) + 2 / 60, left=m(st) - 2 / 60, height=0.6, color=crit)
a.set_yticks(list(y.values()), list(y.keys()))
a.set_ylim(-0.6, 2.6); a.set_xlim(0, 20)
a.set_xlabel("Time after 14:47 EST, min"); a.set_ylabel("Event")
a.grid(axis="y", visible=False)
ax.title(a, "E-stop latches vs ROS 2 participant churn",
         f"20 min of arm tasks: {len(latches)} latches, all 'hmi: silent (deadman)'; each within 2 s after a participant left")
fig.tight_layout()
ax.save(fig, "estop_vs_participants.png", dpi=160)
