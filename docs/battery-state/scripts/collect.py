"""Subscribe to the MIB's /base/battery_state (reliable and best-effort) and /base/odom for
--seconds; write every battery sample to CSV and print a summary."""
import argparse, csv, math, time, rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from sensor_msgs.msg import BatteryState
from nav_msgs.msg import Odometry

ap = argparse.ArgumentParser()
ap.add_argument("--seconds", type=float, default=120)
ap.add_argument("--csv", required=True)
ap.add_argument("--label", default="")
a = ap.parse_args()
rclpy.init()
n = rclpy.create_node("battery_collect")
rows, counts = [], {}
t0 = time.time()
def battery_cb(rel):
    def f(m):
        counts[f"battery/{rel}"] = counts.get(f"battery/{rel}", 0) + 1
        rows.append([f"{time.time() - t0:.3f}", rel, m.header.stamp.sec, m.header.stamp.nanosec,
                     f"{m.voltage:.2f}", m.percentage, m.present, m.location,
                     m.power_supply_status, m.power_supply_health, m.power_supply_technology])
    return f
def odom_cb(rel):
    def f(m):
        counts[f"odom/{rel}"] = counts.get(f"odom/{rel}", 0) + 1
    return f
for rel in (ReliabilityPolicy.RELIABLE, ReliabilityPolicy.BEST_EFFORT):
    q = QoSProfile(depth=10, reliability=rel, durability=DurabilityPolicy.VOLATILE)
    n.create_subscription(BatteryState, "/base/battery_state", battery_cb(rel.name.lower()), q)
    n.create_subscription(Odometry, "/base/odom", odom_cb(rel.name.lower()), q)
while time.time() - t0 < a.seconds:
    rclpy.spin_once(n, timeout_sec=0.1)
with open(a.csv, "w", newline="") as f:
    w = csv.writer(f)
    w.writerow(["recv_s", "qos", "stamp_sec", "stamp_nanosec", "voltage_v", "percentage",
                "present", "location", "power_supply_status", "power_supply_health",
                "power_supply_technology"])
    w.writerows(rows)
be = [r for r in rows if r[1] == "best_effort"]
first = next((r for r in rows), None)
volts = sorted({r[4] for r in rows})
print(f"{a.label}: {a.seconds:.0f} s; " + ", ".join(f"{k} {v}" for k, v in sorted(counts.items())))
if be:
    span = float(be[-1][0]) - float(be[0][0])
    print(f"  best-effort rate {(len(be) - 1) / span:.2f} Hz; first sample at {first[0]} s; voltages seen {volts}")
else:
    print("  NO battery samples")
