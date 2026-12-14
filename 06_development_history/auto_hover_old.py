#!/usr/bin/env python3
"""EE499 T13 - autonomous hover: GUIDED -> arm -> takeoff 0.6 m -> hold 15 s -> LAND.
Pilot override: flip mode switch (leaves GUIDED -> script stops). Kill: SD = HIGH."""
import math, time, threading, rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from mavros_msgs.msg import State
from mavros_msgs.srv import SetMode, CommandBool, CommandTOL
from geometry_msgs.msg import PoseStamped
from tf2_ros import Buffer, TransformListener

ALT, HOLD = 0.6, 15.0
MAX_DRIFT, MAX_ALT = 0.5, 1.2
POSE_TIMEOUT = 1.0

class Hover(Node):
    def __init__(s):
        super().__init__('auto_hover')
        s.state, s.pose, s.pose_t = State(), None, 0.0
        s.create_subscription(State, '/mavros/state', lambda m: setattr(s, 'state', m), 10)
        s.create_subscription(PoseStamped, '/mavros/local_position/pose', s.on_pose, qos_profile_sensor_data)
        s.buf = Buffer(); s.tl = TransformListener(s.buf, s)
        s.mode_cli = s.create_client(SetMode, '/mavros/set_mode')
        s.arm_cli = s.create_client(CommandBool, '/mavros/cmd/arming')
        s.tol_cli = s.create_client(CommandTOL, '/mavros/cmd/takeoff')
    def on_pose(s, m): s.pose, s.pose_t = m.pose.position, time.time()
    def loc_age(s):
        try:
            st = s.buf.lookup_transform('map', 'base_link', Time()).header.stamp
            return time.time() - (st.sec + st.nanosec * 1e-9)
        except Exception: return 99.0
    def call(s, cli, req, timeout=5.0):
        if not cli.wait_for_service(timeout_sec=timeout): return None
        f = cli.call_async(req); t0 = time.time()
        while not f.done() and time.time() - t0 < timeout: time.sleep(0.05)
        return f.result() if f.done() else None
    def set_mode(s, m):
        r = s.call(s.mode_cli, SetMode.Request(custom_mode=m)); return bool(r and r.mode_sent)
    def land(s, why):
        print(f'\n>>> LAND: {why}')
        for _ in range(3):
            if s.set_mode('LAND'): return

def run(n):
    print('Checking MAVROS, localization and FC position...')
    t0 = time.time()
    while time.time() - t0 < 20:
        if n.state.connected and n.pose is not None and n.loc_age() < POSE_TIMEOUT: break
        time.sleep(0.2)
    else:
        print(f'NOT READY: connected={n.state.connected} fc_pose={n.pose is not None} loc_age={n.loc_age():.1f}s'); return
    if n.state.armed: print('Already armed - abort.'); return
    x0, y0, z0 = n.pose.x, n.pose.y, n.pose.z
    print(f'READY. FC position x={x0:.2f} y={y0:.2f}   mode={n.state.mode}')
    print(f'Plan: GUIDED -> arm -> takeoff {ALT} m -> hold {HOLD:.0f} s -> LAND')
    print('PILOT: SD=LOW, throttle BOTTOM (raise to middle after takeoff), mode switch on AltHold. Take over = flip to Loiter. Kill = SD HIGH.')
    if input('Type GO and press Enter: ').strip() != 'GO': print('Cancelled.'); return
    if not n.set_mode('GUIDED'): print('GUIDED rejected.'); return
    t = time.time()
    while n.state.mode != 'GUIDED' and time.time() - t < 3: time.sleep(0.1)
    if n.state.mode != 'GUIDED': print(f'Mode is {n.state.mode} - abort.'); return
    n.call(n.arm_cli, CommandBool.Request(value=True))
    t = time.time()
    while not n.state.armed and time.time() - t < 5: time.sleep(0.1)
    if not n.state.armed: print('Arming refused - read QGC messages.'); return
    print('ARMED'); time.sleep(1.0)
    r = n.call(n.tol_cli, CommandTOL.Request(altitude=ALT))
    if not (r and r.success): n.land('takeoff rejected'); return
    print('TAKEOFF')
    t_start, t_reached, stale = time.time(), None, 0
    while True:
        time.sleep(0.1)
        if not n.state.armed: print('\nDisarmed.'); return
        if n.state.mode != 'GUIDED':
            print(f'\nMode is now {n.state.mode} - pilot/FC in control, script stops.'); return
        p = n.pose; alt = p.z - z0; drift = math.hypot(p.x - x0, p.y - y0); age = n.loc_age()
        print(f'alt {alt:4.2f} m   drift {drift:4.2f} m   loc_age {age:4.2f} s   ', end='\r', flush=True)
        stale = stale + 1 if age > POSE_TIMEOUT else 0
        if stale >= 5: n.land(f'localization stale {age:.2f} s'); break
        if time.time() - n.pose_t > POSE_TIMEOUT: n.land('FC position stale'); break
        if drift > MAX_DRIFT: n.land(f'drift {drift:.2f} m'); break
        if alt > MAX_ALT: n.land(f'too high {alt:.2f} m'); break
        if t_reached is None:
            if alt >= ALT - 0.1: t_reached = time.time(); print(f'\nReached {alt:.2f} m - holding {HOLD:.0f} s')
            elif time.time() - t_start > 15: n.land('takeoff too slow'); break
        elif time.time() - t_reached > HOLD: n.land('hover complete'); break
    t = time.time()
    while n.state.armed and time.time() - t < 30:
        print(f'landing... alt {n.pose.z - z0:4.2f} m   ', end='\r', flush=True); time.sleep(0.2)
    print('\nLanded and disarmed.' if not n.state.armed else '\nStill armed - PILOT: land and disarm.')

def main():
    rclpy.init(); n = Hover()
    ex = MultiThreadedExecutor(); ex.add_node(n)
    threading.Thread(target=ex.spin, daemon=True).start()
    try: run(n)
    except KeyboardInterrupt:
        if n.state.armed: n.land('Ctrl+C')
    finally: time.sleep(1.0); rclpy.shutdown()

if __name__ == '__main__': main()
