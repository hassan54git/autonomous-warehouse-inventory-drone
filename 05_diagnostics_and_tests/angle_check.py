import rclpy, math
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
class R(Node):
    def __init__(s):
        super().__init__('angle_check'); s.n = 0; s.t0 = None
        s.create_subscription(LaserScan, '/scan', s.cb, qos_profile_sensor_data)
    def cb(s, m):
        s.n += 1
        if s.n == 1:
            s.t0 = s.get_clock().now()
            print(f"points/scan={len(m.ranges)}  angle_min={math.degrees(m.angle_min):.1f}  "
                  f"angle_max={math.degrees(m.angle_max):.1f}  increment={math.degrees(m.angle_increment):.3f}  "
                  f"scan_time={m.scan_time:.3f}s", flush=True)
        if s.n % 7: return
        hz = s.n / max(1e-3, (s.get_clock().now() - s.t0).nanoseconds * 1e-9)
        out = []
        for name, c in (('FRONT', 0), ('LEFT', 90), ('BACK', 180), ('RIGHT', 270)):
            best = None
            for i, r in enumerate(m.ranges):
                if not (math.isfinite(r) and r > 0.15): continue
                a = math.degrees(m.angle_min + i * m.angle_increment)
                d = (a - c + 180) % 360 - 180
                if abs(d) <= 40 and (best is None or r < best[0]): best = (r, c + d)
            out.append(f"{name} min {best[0]:.2f} @ {best[1] % 360:5.1f}°" if best else f"{name} --")
        print(f"[{hz:4.1f} Hz]  " + "   ".join(out), flush=True)
rclpy.init(); rclpy.spin(R())
