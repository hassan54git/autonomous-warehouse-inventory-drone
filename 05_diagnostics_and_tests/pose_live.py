#!/usr/bin/env python3
import math, time, rclpy
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener
rclpy.init(); n = Node('pose_live'); buf = Buffer(); TransformListener(buf, n)
last = None; t0 = time.time()
while rclpy.ok():
    end = time.time() + 0.5
    while time.time() < end: rclpy.spin_once(n, timeout_sec=0.05)
    try:
        t = buf.lookup_transform('map', 'base_link', rclpy.time.Time())
    except Exception:
        print("waiting for map->base_link ..."); continue
    q = t.transform.rotation; x = t.transform.translation.x; y = t.transform.translation.y
    yaw = math.degrees(math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z)))
    flag = ""
    if last and (math.hypot(x-last[0], y-last[1]) > 0.20 or abs((yaw-last[2]+180)%360-180) > 10): flag = "   <<< JUMP"
    print(f"{time.time()-t0:6.1f}s  x={x:+.3f}  y={y:+.3f}  yaw={yaw:+6.1f}  dist={math.hypot(x,y):.3f} m{flag}")
    last = (x, y, yaw)
