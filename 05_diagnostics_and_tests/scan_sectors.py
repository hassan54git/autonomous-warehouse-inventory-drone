import rclpy, math
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from rclpy.qos import qos_profile_sensor_data
rclpy.init(); n = Node('sec'); out = {}
def cb(s):
    c = [0]*8
    for i, r in enumerate(s.ranges):
        if math.isfinite(r) and r > 0.1:
            c[int(((math.degrees(s.angle_min + i*s.angle_increment) + 360) % 360) // 45)] += 1
    out['c'] = c
n.create_subscription(LaserScan, '/scan', cb, qos_profile_sensor_data)
for _ in range(10):
    rclpy.spin_once(n, timeout_sec=1)
    if 'c' in out: break
if 'c' not in out: print('NO SCANS - lidar not publishing')
else:
    for k, v in enumerate(out['c']): print(f'{k*45:3d}-{k*45+45:3d} deg: {v}')
