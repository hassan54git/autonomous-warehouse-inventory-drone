import rclpy, math
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener
class P(Node):
    def __init__(s):
        super().__init__('push_check'); s.board = None; s.x0 = None; s.b0 = None
        s.buf = Buffer(); s.tl = TransformListener(s.buf, s)
        s.create_subscription(LaserScan, '/scan_fixed', s.cb, qos_profile_sensor_data)
        s.create_timer(0.5, s.tick)
    def cb(s, m):
        v = [r for i, r in enumerate(m.ranges)
             if abs((math.degrees(m.angle_min + i*m.angle_increment) + 180) % 360 - 180) <= 5
             and math.isfinite(r) and r > 0.15]
        s.board = min(v) if v else None
    def tick(s):
        try: t = s.buf.lookup_transform('map', 'base_link', Time()).transform.translation
        except Exception: print("waiting for localization..."); return
        if s.board is None: print("no board ahead"); return
        if s.x0 is None: s.x0, s.y0, s.b0 = t.x, t.y, s.board
        loc = math.hypot(t.x - s.x0, t.y - s.y0); lid = s.b0 - s.board
        print(f"LOCALIZATION moved {loc:5.2f} m   |   LIDAR (board) moved {lid:5.2f} m   |   board {s.board:4.2f} m", flush=True)
rclpy.init(); rclpy.spin(P())
