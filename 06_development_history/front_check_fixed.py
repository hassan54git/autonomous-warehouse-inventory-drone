import rclpy, math, statistics
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
class R(Node):
    def __init__(s):
        super().__init__('front_check'); s.n = 0
        s.create_subscription(LaserScan, '/scan_fixed', s.cb, qos_profile_sensor_data)
    def cb(s, m):
        s.n += 1
        if s.n % 7: return
        pts = []
        for i, r in enumerate(m.ranges):
            a = math.degrees(m.angle_min + i * m.angle_increment)
            d = (a + 180) % 360 - 180
            if abs(d) <= 10 and math.isfinite(r) and r > 0.15: pts.append((r, d))
        if not pts: print("nothing in front"); return
        mn = min(pts); mid = statistics.median([r for r, d in pts if abs(d) <= 2] or [mn[0]])
        print(f"FRONT 0deg {mid:.3f}   closest {mn[0]:.3f} @ {mn[1]:+.0f}deg", flush=True)
rclpy.init(); rclpy.spin(R())
