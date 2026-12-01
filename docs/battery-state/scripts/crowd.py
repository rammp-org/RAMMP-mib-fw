"""One idle ROS 2 participant per process: a node that only exists, to fill the MIB's
discovery pools the way a full robot stack does."""
import sys, time, rclpy
rclpy.init()
n = rclpy.create_node(f"crowd_{sys.argv[1]}")
end = time.time() + float(sys.argv[2])
while time.time() < end:
    rclpy.spin_once(n, timeout_sec=0.5)
