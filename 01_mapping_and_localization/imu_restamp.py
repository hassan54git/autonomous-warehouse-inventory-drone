#!/usr/bin/env python3
# Re-stamps /mavros/imu/data with the Pi clock -> /imu_pi (no backward time jumps)
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu

class Restamp(Node):
    def __init__(self):
        super().__init__('imu_restamp')
        self.pub = self.create_publisher(Imu, '/imu_pi', 50)
        self.create_subscription(Imu, '/mavros/imu/data', self.cb, qos_profile_sensor_data)
        self.last = None; self.n = 0; self.dropped = 0
        self.create_timer(5.0, self.report)

    def cb(self, m):
        now = self.get_clock().now()
        if self.last is not None and now.nanoseconds <= self.last:
            self.dropped += 1
            return
        self.last = now.nanoseconds
        m.header.stamp = now.to_msg()
        m.header.frame_id = 'base_link'
        self.pub.publish(m); self.n += 1

    def report(self):
        self.get_logger().info(f'/imu_pi {self.n/5:.1f} Hz, dropped {self.dropped}')
        self.n = 0

rclpy.init(); rclpy.spin(Restamp())
