#!/usr/bin/env python3
"""Cartographer TF map->base_link -> /mavros/vision_pose/pose (ArduPilot ExternalNav via MAVROS). EE499 Team 13"""
import math, rclpy
from rclpy.node import Node
from rclpy.time import Time
from geometry_msgs.msg import PoseStamped
from tf2_ros import Buffer, TransformListener

class Bridge(Node):
    def __init__(self):
        super().__init__('lidar_to_fc')
        self.declare_parameter('yaw_offset_deg', 0.0)
        self.off = math.radians(self.get_parameter('yaw_offset_deg').value)
        self.buf = Buffer(); self.tl = TransformListener(self.buf, self)
        self.pub = self.create_publisher(PoseStamped, '/mavros/vision_pose/pose', 10)
        self.last, self.n, self.w = None, 0, 0
        self.create_timer(1 / 30.0, self.tick)

    def tick(self):
        try:
            t = self.buf.lookup_transform('map', 'base_link', Time())
        except Exception as e:
            if self.w % 60 == 0: self.get_logger().warn(f'waiting for map->base_link: {e}')
            self.w += 1; return
        if t.header.stamp == self.last: return
        self.last = t.header.stamp
        q = t.transform.rotation
        yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z)) - self.off
        m = PoseStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'map'
        m.pose.position.x = t.transform.translation.x
        m.pose.position.y = t.transform.translation.y
        m.pose.position.z = 0.0
        m.pose.orientation.z, m.pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
        self.pub.publish(m); self.n += 1
        if self.n % 50 == 0:
            self.get_logger().info(f'sent {self.n}: x={m.pose.position.x:.2f} y={m.pose.position.y:.2f} yaw={math.degrees(yaw):.1f}')

def main():
    rclpy.init(); n = Bridge()
    try: rclpy.spin(n)
    except KeyboardInterrupt: pass

if __name__ == '__main__': main()
