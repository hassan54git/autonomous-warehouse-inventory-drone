import rclpy, math, statistics
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
class R(Node):
    def __init__(s):
        super().__init__('range_check'); s.n = 0
        s.create_subscription(LaserScan, '/scan', s.cb, qos_profile_sensor_data)
    def cb(s, m):
        s.n += 1
        if s.n % 7: return
        out = []
        for name, d in (('FRONT', 0), ('LEFT', 90), ('BACK', 180), ('RIGHT', 270)):
            a = math.radians(d); v = []
            for i, r in enumerate(m.ranges):
                ang = m.angle_min + i * m.angle_increment
                if abs(math.atan2(math.sin(ang - a), math.cos(ang - a))) < math.radians(2) and math.isfinite(r) and r > 0:
                    v.append(r)
            out.append(f"{name} {statistics.median(v):.3f}" if v else f"{name} --")
        print("   ".join(out), flush=True)
rclpy.init(); rclpy.spin(R())
