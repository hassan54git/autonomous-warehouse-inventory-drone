import rclpy, math, statistics
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from rclpy.qos import qos_profile_sensor_data
rclpy.init(); n = Node('diag'); out = {}
n.create_subscription(LaserScan, '/scan', lambda s: out.setdefault('s', s), qos_profile_sensor_data)
for _ in range(10):
    rclpy.spin_once(n, timeout_sec=1)
    if 's' in out: break
s = out.get('s')
if not s: print('NO SCANS'); raise SystemExit
r = list(s.ranges); ok = [x for x in r if math.isfinite(x) and x > 0]
print(f"points {len(r)}  scan_time {s.scan_time:.3f} s  range_min {s.range_min}  range_max {s.range_max}")
print(f"inf/nan {sum(1 for x in r if not math.isfinite(x))}  zero {sum(1 for x in r if x == 0)}  under 0.15 m {sum(1 for x in ok if x < 0.15)}  valid {len(ok)}")
if ok: print(f"valid distances: min {min(ok):.2f}  median {statistics.median(ok):.2f}  max {max(ok):.2f} m")
