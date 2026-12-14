#!/usr/bin/env python3
# usage: python3 ~/pose.py [true_x true_y]   -> averages 2 s of map->base_link
import sys, math, time, rclpy
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener
rclpy.init(); n = Node('pose_read'); buf = Buffer(); TransformListener(buf, n)
xs, ys, yaws = [], [], []; t0 = time.time()
while time.time() - t0 < 3.0:
    rclpy.spin_once(n, timeout_sec=0.05)
    try:
        t = buf.lookup_transform('map', 'base_link', rclpy.time.Time())
        q = t.transform.rotation
        xs.append(t.transform.translation.x); ys.append(t.transform.translation.y)
        yaws.append(math.degrees(math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))))
    except Exception: pass
if not xs: print("no map->base_link (localization not running?)"); sys.exit(1)
x, y, yw = sum(xs)/len(xs), sum(ys)/len(ys), sum(yaws)/len(yaws)
print(f"loc  x={x:+.3f}  y={y:+.3f}  yaw={yw:+.1f} deg")
if len(sys.argv) == 3:
    tx, ty = float(sys.argv[1]), float(sys.argv[2])
    d, td = math.hypot(x, y), math.hypot(tx, ty)
    print(f"true x={tx:+.3f}  y={ty:+.3f}")
    print(f"error {math.hypot(x-tx, y-ty)*100:.1f} cm" + (f"   distance from START: loc {d:.3f} vs true {td:.3f} m ({(d/td-1)*100:+.1f}%)" if td > 0.05 else ""))
