import rclpy, math
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped
from tf2_ros import Buffer, TransformListener
def yaw(q): return math.degrees(math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z)))
class C(Node):
    def __init__(s):
        super().__init__('fc_check'); s.fc = None
        s.buf = Buffer(); s.tl = TransformListener(s.buf, s)
        s.create_subscription(PoseStamped, '/mavros/local_position/pose', lambda m: setattr(s, 'fc', m.pose), qos_profile_sensor_data)
        s.create_timer(0.5, s.tick)
    def tick(s):
        try: t = s.buf.lookup_transform('map', 'base_link', Time()).transform
        except Exception: print('waiting for localization...'); return
        if s.fc is None: print('waiting for FC position (EKF not using lidar yet)'); return
        p = s.fc.position
        print(f"LIDAR x {t.translation.x:6.2f} y {t.translation.y:6.2f} yaw {yaw(t.rotation):6.1f}  |  "
              f"FC x {p.x:6.2f} y {p.y:6.2f} z {p.z:5.2f} yaw {yaw(s.fc.orientation):6.1f}", flush=True)
rclpy.init(); rclpy.spin(C())
