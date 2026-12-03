import time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan

rclpy.init()
n = Node("g1_sync_check")
v = {}

def sec(t):
    return t.sec + t.nanosec * 1e-9

n.create_subscription(
    Clock, "/clock",
    lambda m: v.update(clock=sec(m.clock)),
    qos_profile_sensor_data
)
n.create_subscription(
    Odometry, "/odom",
    lambda m: v.update(odom=sec(m.header.stamp)),
    qos_profile_sensor_data
)
n.create_subscription(
    LaserScan, "/scan",
    lambda m: v.update(scan=sec(m.header.stamp)),
    qos_profile_sensor_data
)

end = time.monotonic() + 20
last = 0
good = 0

try:
    while time.monotonic() < end:
        rclpy.spin_once(n, timeout_sec=0.1)
        if time.monotonic() - last < 1:
            continue
        last = time.monotonic()

        if len(v) != 3:
            print("WAIT:", v, flush=True)
            continue

        lag = abs(v["clock"] - v["odom"])
        diff = abs(v["scan"] - v["odom"])

        print(
            f"clock={v['clock']:.3f} "
            f"odom={v['odom']:.3f} "
            f"scan={v['scan']:.3f} "
            f"lag={lag:.3f}s "
            f"scan_diff={diff:.3f}s",
            flush=True
        )

        if lag < 0.3 and diff < 0.3:
            good += 1
        else:
            good = 0

    if good >= 5:
        print("PASS: clock synchronization")
        result = 0
    else:
        print("STOP: clock synchronization unstable")
        result = 1
finally:
    n.destroy_node()
    rclpy.try_shutdown()

raise SystemExit(result)
