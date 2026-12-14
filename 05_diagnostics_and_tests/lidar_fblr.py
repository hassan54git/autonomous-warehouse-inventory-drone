import rclpy, math, time, statistics
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from rclpy.qos import qos_profile_sensor_data
DIRS = [('FRONT', 0), ('LEFT', 90), ('BACK', 180), ('RIGHT', -90)]
rclpy.init(); n = Node('fblr'); last = {}
n.create_subscription(LaserScan, '/scan', lambda s: last.update(s=s), qos_profile_sensor_data)
wrap = lambda a: (a + 180) % 360 - 180
while rclpy.ok():
    end = time.time() + 0.5
    while time.time() < end: rclpy.spin_once(n, timeout_sec=0.05)
    s = last.get('s')
    if not s: print("no scans"); continue
    out = []
    for name, c in DIRS:
        v = [r for i, r in enumerate(s.ranges)
             if math.isfinite(r) and s.range_min < r < s.range_max
             and abs(wrap(math.degrees(s.angle_min + i * s.angle_increment) - c)) <= 5]
        out.append(f"{name} {statistics.median(v):5.2f} m ({len(v):2d})" if v else f"{name}   --   ( 0)")
    print("   ".join(out), flush=True)
