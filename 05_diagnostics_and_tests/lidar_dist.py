#!/usr/bin/env python3
# Lidar distance test: F/B/L/R from the lidar centre vs tape measurements
# usage: python3 ~/lidar_dist.py            (one measurement, 40 scans)
#        python3 ~/lidar_dist.py --live     (repeats every 2 s, Ctrl+C to stop)
import sys, math, statistics, rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

TAPE = {'F': 4.70, 'B': 3.94, 'L': 3.05, 'R': 3.25}
for _k in 'FBLR':
    if _k in sys.argv: TAPE[_k] = float(sys.argv[sys.argv.index(_k)+1])
DIRS = {'F': 0.0, 'L': 90.0, 'B': 180.0, 'R': -90.0}     # ROS: +angle = left
N = 40

def wrap(a): return (a + 180.0) % 360.0 - 180.0

class Dist(Node):
    def __init__(self):
        super().__init__('lidar_dist')
        self.create_subscription(LaserScan, '/scan', self.cb, qos_profile_sensor_data)
        self.reset()
    def reset(self):
        self.beam = {k: [] for k in DIRS}; self.perp = {k: [] for k in DIRS}; self.ang = {k: [] for k in DIRS}; self.n = 0
    def cb(self, s):
        pts = []
        for i, r in enumerate(s.ranges):
            if math.isfinite(r) and s.range_min < r < s.range_max:
                pts.append((wrap(math.degrees(s.angle_min + i * s.angle_increment)), r))
        for k, c in DIRS.items():
            b = [r for a, r in pts if abs(wrap(a - c)) <= 2.0]
            w = [(r, a) for a, r in pts if abs(wrap(a - c)) <= 15.0]
            if b: self.beam[k].append(statistics.median(b))
            if w:
                r, a = min(w); self.perp[k].append(r); self.ang[k].append(wrap(a - c))
        self.n += 1

def report(node):
    print(f"\n{node.n} scans averaged")
    print(f"{'dir':<4}{'beam':>8}{'perp':>8}{'at':>8}{'tape':>8}{'err':>9}{'err%':>8}")
    for k in ('F', 'B', 'L', 'R'):
        if not node.perp[k]: print(f"{k:<4}  no data"); continue
        b = statistics.median(node.beam[k]) if node.beam[k] else float('nan')
        p = statistics.median(node.perp[k]); a = statistics.median(node.ang[k])
        e = p - TAPE[k]
        print(f"{k:<4}{b:8.3f}{p:8.3f}{a:+7.1f}°{TAPE[k]:8.2f}{e*100:+8.1f}cm{e/TAPE[k]*100:+7.1f}%")
    L = statistics.median(node.perp['F']) + statistics.median(node.perp['B']) if node.perp['F'] and node.perp['B'] else None
    W = statistics.median(node.perp['L']) + statistics.median(node.perp['R']) if node.perp['L'] and node.perp['R'] else None
    if L: print(f"Length F+B: lidar {L:.3f} m  tape {TAPE['F']+TAPE['B']:.2f} m  ({(L/(TAPE['F']+TAPE['B'])-1)*100:+.1f}%)")
    if W: print(f"Width  L+R: lidar {W:.3f} m  tape {TAPE['L']+TAPE['R']:.2f} m  ({(W/(TAPE['L']+TAPE['R'])-1)*100:+.1f}%)")

rclpy.init(); node = Dist()
live = '--live' in sys.argv
try:
    while True:
        node.reset()
        while node.n < (14 if live else N): rclpy.spin_once(node, timeout_sec=1.0)
        report(node)
        if not live: break
except KeyboardInterrupt:
    pass
