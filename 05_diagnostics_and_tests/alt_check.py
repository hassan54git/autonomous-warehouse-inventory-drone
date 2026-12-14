import time, rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Range
from geometry_msgs.msg import PoseStamped
rclpy.init(); n = Node('alt_check'); v = {'rf': None, 'ekf': None}
n.create_subscription(Range, '/mavros/rangefinder_pub', lambda m: v.update(rf=m.range), qos_profile_sensor_data)
n.create_subscription(PoseStamped, '/mavros/local_position/pose', lambda m: v.update(ekf=m.pose.position.z), qos_profile_sensor_data)
while rclpy.ok():
    t = time.time() + 0.5
    while time.time() < t: rclpy.spin_once(n, timeout_sec=0.05)
    f = lambda x: f"{x:6.2f}" if x is not None else "  none"
    print(f"rangefinder {f(v['rf'])} m   |   EKF altitude {f(v['ekf'])} m", flush=True)
