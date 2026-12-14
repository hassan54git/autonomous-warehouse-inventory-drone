import rclpy, math, time
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from rclpy.qos import qos_profile_sensor_data
rclpy.init(); n = Node('lh'); buf = []
n.create_subscription(LaserScan, '/scan', lambda s: buf.append(s), qos_profile_sensor_data)
t0 = time.time(); bad = 0; total = 0
while rclpy.ok():
    end = time.time() + 1.0
    while time.time() < end: rclpy.spin_once(n, timeout_sec=0.05)
    k = len(buf); total += 1
    if k == 0:
        bad += 1; print(f"{time.time()-t0:6.0f}s  NO SCANS   <<< BAD  ({bad}/{total} bad)", flush=True); continue
    st = sum(s.scan_time for s in buf) / k
    ok = sum(sum(1 for r in s.ranges if math.isfinite(r) and r > 0) for s in buf) / k
    flag = "" if (5 <= k <= 9 and 0.10 <= st <= 0.19 and ok > 300) else "   <<< BAD"
    if flag: bad += 1
    print(f"{time.time()-t0:6.0f}s  {k} scans/s  scan_time {st:.3f}  valid {ok:4.0f}{flag}  ({bad}/{total} bad)", flush=True)
    buf.clear()
