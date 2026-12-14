#!/usr/bin/env python3
"""EE499 T13 - autonomous hover from the GROUND:
GUIDED -> arm -> takeoff 0.83 m (lidar at mapping height ~1.15 m) -> hold 15 s -> LAND.

v2 (Dec 3) changes after the log-427 flyaway:
  - target altitude 0.83 m (map was made with the lidar ~1.15 m above the floor)
  - LIDAR JUMP CHECK: if the Cartographer pose jumps > 0.30 m or > 20 deg within 0.3 s,
    or lidar drift from start > 0.5 m  ->  switch to ALT_HOLD (NOT Land: Land and Loiter
    follow the bad position) and the PILOT lands by hand.
  - pilot takeover = ALT_HOLD (throttle stick at MIDDLE after takeoff so ALT_HOLD holds height)
Kill: emergency stop switch.
"""
import math, time, threading, rclpy
from collections import deque
from rclpy.node import Node
from rclpy.time import Time
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from mavros_msgs.msg import State
from mavros_msgs.srv import SetMode, CommandBool, CommandTOL
from geometry_msgs.msg import PoseStamped
from tf2_ros import Buffer, TransformListener

ALT, HOLD = 0.83, 15.0
MAX_DRIFT, MAX_ALT = 0.5, 1.3
POSE_TIMEOUT = 1.0
JUMP_DIST, JUMP_YAW, JUMP_WIN = 0.30, 20.0, 0.3   # m, deg, s


def yaw_of(q):
    return math.degrees(math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))


def ang_diff(a, b):
    return abs((a - b + 180) % 360 - 180)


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

    def lidar(s):
        """(x, y, yaw_deg, age_s) of map->base_link, or None."""
        try:
            tf = s.buf.lookup_transform('map', 'base_link', Time())
            st = tf.header.stamp
            t = tf.transform
            return t.translation.x, t.translation.y, yaw_of(t.rotation), time.time() - (st.sec + st.nanosec * 1e-9)
        except Exception:
            return None

    def loc_age(s):
        l = s.lidar(); return l[3] if l else 99.0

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

    def althold(s, why):
        print(f'\n>>> ALT_HOLD: {why}\n>>> PILOT: TAKE OVER - steer with sticks and land by hand')
        for _ in range(3):
            if s.set_mode('ALT_HOLD'): return
        s.land(why + ' (ALT_HOLD rejected)')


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
    lx0, ly0, lyaw0, _ = n.lidar()
    print(f'READY. FC x={x0:.2f} y={y0:.2f} z={z0:.2f} | lidar x={lx0:.2f} y={ly0:.2f} yaw={lyaw0:.1f} | mode={n.state.mode}')
    if abs(z0) > 0.15:
        print(f'WARNING: FC altitude on the ground is {z0:.2f} m (should be ~0). Reboot the Pixhawk on the floor first.')
    if math.hypot(lx0, ly0) > 0.3:
        print('WARNING: lidar position is not near START (0,0). Run ~/zero.sh first.')
    print(f'Plan: GUIDED -> arm -> takeoff {ALT} m -> hold {HOLD:.0f} s -> LAND')
    print('PILOT: throttle BOTTOM now, raise to MIDDLE after liftoff. Take over = ALT_HOLD (not Loiter). Kill = emergency stop.')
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
    hist = deque()   # (time, lx, ly, lyaw)
    while True:
        time.sleep(0.1)
        if not n.state.armed: print('\nDisarmed.'); return
        if n.state.mode != 'GUIDED':
            print(f'\nMode is now {n.state.mode} - pilot/FC in control, script stops.'); return
        p = n.pose; alt = p.z - z0; drift = math.hypot(p.x - x0, p.y - y0)
        l = n.lidar()
        age = l[3] if l else 99.0
        if l:
            now = time.time()
            hist.append((now, l[0], l[1], l[2]))
            while hist and now - hist[0][0] > JUMP_WIN: hist.popleft()
            jd = max(math.hypot(l[0] - h[1], l[1] - h[2]) for h in hist)
            jy = max(ang_diff(l[2], h[3]) for h in hist)
            ldrift = math.hypot(l[0] - lx0, l[1] - ly0)
        else:
            jd = jy = ldrift = 0.0
        print(f'alt {alt:4.2f} m  drift {drift:4.2f} m  lidar x {l[0] if l else 0:5.2f} y {l[1] if l else 0:5.2f} '
              f'yaw {l[2] if l else 0:6.1f}  jump {jd:4.2f} m/{jy:4.1f}deg  age {age:4.2f} s   ', end='\r', flush=True)
        stale = stale + 1 if age > POSE_TIMEOUT else 0
        if jd > JUMP_DIST or jy > JUMP_YAW:
            n.althold(f'lidar pose jumped {jd:.2f} m / {jy:.1f} deg in {JUMP_WIN} s'); break
        if ldrift > MAX_DRIFT: n.althold(f'lidar drift {ldrift:.2f} m'); break
        if drift > MAX_DRIFT: n.althold(f'FC drift {drift:.2f} m'); break
        if stale >= 5: n.althold(f'localization stale {age:.2f} s'); break
        if time.time() - n.pose_t > POSE_TIMEOUT: n.althold('FC position stale'); break
        if alt > MAX_ALT: n.land(f'too high {alt:.2f} m'); break
        if t_reached is None:
            if alt >= ALT - 0.1: t_reached = time.time(); print(f'\nReached {alt:.2f} m - holding {HOLD:.0f} s')
            elif time.time() - t_start > 15: n.land('takeoff too slow'); break
        elif time.time() - t_reached > HOLD: n.land('hover complete'); break
    t = time.time()
    while n.state.armed and time.time() - t < 30:
        print(f'{n.state.mode:<9} alt {n.pose.z - z0:4.2f} m   ', end='\r', flush=True); time.sleep(0.2)
    print('\nLanded and disarmed.' if not n.state.armed else '\nStill armed - PILOT: land and disarm.')


def main():
    rclpy.init(); n = Hover()
    ex = MultiThreadedExecutor(); ex.add_node(n)
    threading.Thread(target=ex.spin, daemon=True).start()
    try: run(n)
    except KeyboardInterrupt:
        if n.state.armed: n.althold('Ctrl+C')
    finally: time.sleep(1.0); rclpy.shutdown()


if __name__ == '__main__': main()
