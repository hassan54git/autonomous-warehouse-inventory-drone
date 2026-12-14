#!/usr/bin/env python3
"""EE499 T13 - first autonomous route (from the ground):
GUIDED -> arm -> takeoff 0.83 m -> hold 3 s -> fly DIST m forward (nose direction at START)
at 0.2 m/s -> hold 5 s -> fly back to START -> hold 5 s -> LAND.

Same safety as auto_hover.py v2:
  - lidar pose jump > 0.30 m or > 20 deg in 0.3 s      -> ALT_HOLD (pilot lands)
  - drone more than --max-off to the SIDE of the route    -> ALT_HOLD
  - drone more than 0.6 m BEHIND the moving setpoint      -> ALT_HOLD
  - localization / FC position stale                     -> ALT_HOLD
  - altitude > 1.3 m                                     -> LAND
  - pilot flips the mode switch -> script stops at once
Usage:
  python3 -u ~/auto_route.py                     # default route below (~2.4 min)
  python3 -u ~/auto_route.py --speed 0.2         # same, slower
  python3 -u ~/auto_route.py --route warehouse1 --speed 0.2 --max-off 0.2   # warehouse aisles
  python3 -u ~/auto_route.py --steps "F1.0 B1.0" # any other route
Steps (body frame, from the START heading):  F<m> = forward,  L<deg> = yaw left,  R<deg> = yaw right
Default: lap 1 turning LEFT, lap 2 turning RIGHT, then cut across the middle and back
         (rectangle 2.5 x 0.8 m, START on its right side; ends at START facing forward)
"""
import argparse, math, time, threading, rclpy
from collections import deque
from rclpy.node import Node
from rclpy.time import Time
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from mavros_msgs.msg import State, PositionTarget
from mavros_msgs.srv import SetMode, CommandBool, CommandTOL
from geometry_msgs.msg import PoseStamped
from tf2_ros import Buffer, TransformListener

ALT = 0.78
SPEED = 0.3                 # m/s along the route (default, --speed)
YAW_RATE = 30.0             # deg/s for turns
MAX_YAW_ERR = 30.0          # deg, FC heading vs commanded
DEFAULT_STEPS = ('F1.0 L90 F0.8 L90 F2.5 L90 F0.8 L90 F1.5 '      # lap 1: turning left (CCW)
                 'R180 F1.5 R90 F0.8 R90 F2.5 R90 F0.8 R90 F1.0 '  # lap 2: turning right (CW)
                 'R90 F0.8 R180 F0.8 L90')                        # cut across the middle and back
HOLD_START, HOLD_WP = 3.0, 1.5
MAX_TRACK, MAX_ALT = 0.5, 1.3
MAX_LAG = 0.6               # m the drone may trail behind the moving setpoint along the route
USE_FF = True               # send velocity feed-forward with the position (much less lag)
POSE_TIMEOUT = 1.0
JUMP_DIST, JUMP_YAW, JUMP_WIN = 0.30, 20.0, 0.3


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def ang_diff(a, b):
    return abs((a - b + 180) % 360 - 180)


class Route(Node):
    def __init__(s):
        super().__init__('auto_route')
        s.state, s.pose, s.q, s.pose_t = State(), None, None, 0.0
        s.create_subscription(State, '/mavros/state', lambda m: setattr(s, 'state', m), 10)
        s.create_subscription(PoseStamped, '/mavros/local_position/pose', s.on_pose, qos_profile_sensor_data)
        s.sp_pub = s.create_publisher(PoseStamped, '/mavros/setpoint_position/local', 10)
        s.raw_pub = s.create_publisher(PositionTarget, '/mavros/setpoint_raw/local', 10)
        s.buf = Buffer(); s.tl = TransformListener(s.buf, s)
        s.mode_cli = s.create_client(SetMode, '/mavros/set_mode')
        s.arm_cli = s.create_client(CommandBool, '/mavros/cmd/arming')
        s.tol_cli = s.create_client(CommandTOL, '/mavros/cmd/takeoff')

    def on_pose(s, m): s.pose, s.q, s.pose_t = m.pose.position, m.pose.orientation, time.time()

    def lidar(s):
        try:
            tf = s.buf.lookup_transform('map', 'base_link', Time())
            st, t = tf.header.stamp, tf.transform
            return (t.translation.x, t.translation.y, math.degrees(yaw_of(t.rotation)),
                    time.time() - (st.sec + st.nanosec * 1e-9))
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

    def send_sp(s, x, y, z, yaw, vx=0.0, vy=0.0):
        if USE_FF:   # position + velocity + yaw (ENU; MAVROS converts to NED)
            m = PositionTarget()
            m.header.stamp = s.get_clock().now().to_msg(); m.header.frame_id = 'map'
            m.coordinate_frame = PositionTarget.FRAME_LOCAL_NED
            m.type_mask = (PositionTarget.IGNORE_AFX | PositionTarget.IGNORE_AFY | PositionTarget.IGNORE_AFZ
                           | PositionTarget.IGNORE_YAW_RATE)
            m.position.x, m.position.y, m.position.z = x, y, z
            m.velocity.x, m.velocity.y, m.velocity.z = vx, vy, 0.0
            m.yaw = yaw
            s.raw_pub.publish(m); return
        m = PoseStamped()
        m.header.stamp = s.get_clock().now().to_msg(); m.header.frame_id = 'map'
        m.pose.position.x, m.pose.position.y, m.pose.position.z = x, y, z
        m.pose.orientation.z, m.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        s.sp_pub.publish(m)


class Watch:
    """Safety checks shared by every phase. step() returns False when the flight must stop."""
    def __init__(s, n, z0):
        s.n, s.z0, s.hist, s.stale = n, z0, deque(), 0

    def step(s, target=None, label='', yaw_sp=None, leg=None):
        n = s.n
        if not n.state.armed: print('\nDisarmed.'); return False
        if n.state.mode != 'GUIDED':
            print(f'\nMode is now {n.state.mode} - pilot/FC in control, script stops.'); return False
        p = n.pose; alt = p.z - s.z0
        l = n.lidar(); age = l[3] if l else 99.0
        jd = jy = 0.0
        if l:
            now = time.time(); s.hist.append((now, l[0], l[1], l[2]))
            while s.hist and now - s.hist[0][0] > JUMP_WIN: s.hist.popleft()
            jd = max(math.hypot(l[0] - h[1], l[1] - h[2]) for h in s.hist)
            jy = max(ang_diff(l[2], h[3]) for h in s.hist)
        lag = math.hypot(p.x - target[0], p.y - target[1]) if target else 0.0
        if leg:      # sideways distance from the route segment (what matters between shelves)
            ax_, ay_, bx_, by_ = leg; dx, dy = bx_ - ax_, by_ - ay_; L2 = dx * dx + dy * dy
            u = 0.0 if L2 == 0 else max(0.0, min(1.0, ((p.x - ax_) * dx + (p.y - ay_) * dy) / L2))
            track = math.hypot(p.x - (ax_ + u * dx), p.y - (ay_ + u * dy))
        else:
            track = lag
        print(f'{label:<10} alt {alt:4.2f}  pos x {p.x:5.2f} y {p.y:5.2f}  '
              f'side {track:4.2f} m  behind {lag:4.2f} m  jump {jd:4.2f} m/{jy:4.1f}deg  age {age:4.2f}   ', end='\r', flush=True)
        s.stale = s.stale + 1 if age > POSE_TIMEOUT else 0
        if jd > JUMP_DIST or jy > JUMP_YAW:
            n.althold(f'lidar pose jumped {jd:.2f} m / {jy:.1f} deg in {JUMP_WIN} s'); return False
        if track > MAX_TRACK: n.althold(f'{track:.2f} m to the side of the route'); return False
        if leg and lag > MAX_LAG: n.althold(f'{lag:.2f} m behind the route setpoint'); return False
        if yaw_sp is not None:
            ye = ang_diff(math.degrees(yaw_of(n.q)), math.degrees(yaw_sp))
            if ye > MAX_YAW_ERR: n.althold(f'heading {ye:.0f} deg away from commanded'); return False
        if s.stale >= 5: n.althold(f'localization stale {age:.2f} s'); return False
        if time.time() - n.pose_t > POSE_TIMEOUT: n.althold('FC position stale'); return False
        if alt > MAX_ALT: n.land(f'too high {alt:.2f} m'); return False
        return True


def parse_steps(txt):
    out = []
    for tok in txt.split():
        k, v = tok[0].upper(), float(tok[1:])
        if k not in 'FLR' or v <= 0: raise SystemExit(f'bad step {tok} (use F<m>, L<deg>, R<deg>)')
        if k == 'F' and v > 3.0: raise SystemExit(f'step {tok}: max 3.0 m per leg')
        out.append((k, v))
    return out


def preview(steps):
    """Corners of the route in START-relative coordinates (fwd, left) + final heading."""
    x = y = 0.0; h = 0.0; pts = [(0.0, 0.0)]
    for k, v in steps:
        if k == 'F': x += v * math.cos(math.radians(h)); y += v * math.sin(math.radians(h)); pts.append((x, y))
        else: h += v if k == 'L' else -v
    return pts, h


ROUTES = {   # named routes as waypoints (forward, left) of START, in metres
    # warehouse1 map: middle aisle -> turn RIGHT around the end of the right shelf row -> right aisle, then back the same way
    'warehouse1': [(1.0, 0.25), (7.7, 0.25), (7.7, -1.85), (1.5, -1.85), (7.7, -1.85), (7.7, 0.25), (1.0, 0.25), (0.0, 0.0)],
    # same idea into the LEFT aisle (the first version)
    'warehouse1_left': [(1.0, 0.25), (7.25, 0.25), (7.25, 2.35), (1.5, 2.35), (7.25, 2.35), (7.25, 0.25), (1.0, 0.25), (0.0, 0.0)],
}


def wps_to_steps(wps):
    """Waypoints (fwd, left of START) -> turn-then-fly steps; ends facing the START direction."""
    out, x, y, h = [], 0.0, 0.0, 0.0
    def turn(to):
        d = (to - h + 180) % 360 - 180
        if abs(d) > 0.5: out.append(('L' if d > 0 else 'R', round(abs(d), 1)))
        return to
    for wx, wy in wps:
        dist = math.hypot(wx - x, wy - y)
        if dist < 0.02: continue
        h = turn(math.degrees(math.atan2(wy - y, wx - x)))
        out.append(('F', round(dist, 3))); x, y = wx, wy
    turn(0.0)
    return out


def run(n, steps, spd, laps):
    print('Checking MAVROS, localization and FC position...')
    t0 = time.time()
    while time.time() - t0 < 20:
        if n.state.connected and n.pose is not None and n.loc_age() < POSE_TIMEOUT: break
        time.sleep(0.2)
    else:
        print(f'NOT READY: connected={n.state.connected} fc_pose={n.pose is not None} loc_age={n.loc_age():.1f}s'); return
    if n.state.armed: print('Already armed - abort.'); return
    x0, y0, z0, yaw0 = n.pose.x, n.pose.y, n.pose.z, yaw_of(n.q)
    lx, ly, lyaw, _ = n.lidar()
    print(f'READY. FC x={x0:.2f} y={y0:.2f} z={z0:.2f} yaw={math.degrees(yaw0):.1f} | lidar x={lx:.2f} y={ly:.2f} | mode={n.state.mode}')
    if abs(z0) > 0.15: print(f'WARNING: FC altitude on the ground is {z0:.2f} m (should be ~0).')
    if math.hypot(lx, ly) > 0.3: print('WARNING: lidar position is not near START (0,0). Run ~/zero.sh first.')
    pts, hend = preview(steps)
    lap_t = sum(v / spd if k == 'F' else v / YAW_RATE for k, v in steps) + HOLD_WP * len(steps)
    total = 6 + HOLD_START + lap_t * laps + 8
    print(f'Plan: takeoff {ALT} m -> {laps} lap(s) of: ' + ' '.join(f'{k}{v:g}' for k, v in steps) + ' -> LAND')
    print(f'Speed {spd:.2f} m/s, turns {YAW_RATE:.0f} deg/s. One lap ~{lap_t:.0f} s, whole flight ~{total:.0f} s ({total/60:.1f} min)')
    if laps > 1 and math.hypot(*pts[-1]) > 0.1 or laps > 1 and abs(((hend + 180) % 360) - 180) > 1:
        print('NOTE: this route does not end at START facing forward, so the laps will not line up.')
    print('Corners (forward, left of START): ' + '  '.join(f'({px:+.1f},{py:+.1f})' for px, py in pts))
    fmin, fmax = min(p[0] for p in pts), max(p[0] for p in pts)
    lmin, lmax = min(p[1] for p in pts), max(p[1] for p in pts)
    print(f'Space needed: {fmax:.1f} m in front, {-fmin:.1f} m behind, {lmax:.1f} m left, {-lmin:.1f} m right of START (+0.5 m margin)')
    if math.hypot(*pts[-1]) > 0.1: print(f'NOTE: route ends {math.hypot(*pts[-1]):.1f} m from START - it will land there.')
    print('PILOT: throttle BOTTOM now, MIDDLE after liftoff. Take over = ALT_HOLD. Kill = emergency stop.')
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
    w = Watch(n, z0)
    zt = z0 + ALT

    # 1) climb (ArduPilot's takeoff controller), no setpoints yet
    t_start = time.time()
    while True:
        time.sleep(0.1)
        if not w.step((x0, y0), 'climb'): return finish(n, z0)
        if n.pose.z - z0 >= ALT - 0.1: break
        if time.time() - t_start > 15: n.land('takeoff too slow'); return finish(n, z0)
    print(f'\nReached {n.pose.z - z0:.2f} m')

    cx, cy, cyaw = x0, y0, yaw0           # moving setpoint, starts over START

    def hold(sec, label, leg=None):
        t_h = time.time()
        while time.time() - t_h < sec:
            n.send_sp(cx, cy, zt, cyaw); time.sleep(0.1)
            if not w.step((cx, cy), label, cyaw, leg=leg): return False
        return True

    if not hold(HOLD_START, 'hold'): return finish(n, z0)
    for i, (k, v) in enumerate(steps * laps):
        label = f'L{i // len(steps) + 1} {i % len(steps) + 1}/{len(steps)} {k}{v:g}'
        print(f'\n--> step {label}')
        if k == 'F':
            sx, sy = cx, cy
            tx, ty = cx + v * math.cos(cyaw), cy + v * math.sin(cyaw)
            ux, uy = math.cos(cyaw), math.sin(cyaw)
            while True:
                dx, dy = tx - cx, ty - cy; d = math.hypot(dx, dy); st = spd * 0.1
                if d <= st: cx, cy = tx, ty
                else: cx, cy = cx + dx / d * st, cy + dy / d * st
                moving = (cx, cy) != (tx, ty)
                n.send_sp(cx, cy, zt, cyaw, ux * spd if moving else 0.0, uy * spd if moving else 0.0); time.sleep(0.1)
                if not w.step((cx, cy), label, cyaw, leg=(sx, sy, tx, ty)): return finish(n, z0)
                if not moving: break
        else:
            sign = 1.0 if k == 'L' else -1.0      # ENU: positive yaw = turn left
            target = cyaw + sign * math.radians(v); st = math.radians(YAW_RATE) * 0.1
            while True:
                rem = target - cyaw
                if abs(rem) <= st: cyaw = target
                else: cyaw += math.copysign(st, rem)
                n.send_sp(cx, cy, zt, cyaw); time.sleep(0.1)
                if not w.step((cx, cy), label, cyaw): return finish(n, z0)
                if cyaw == target: break
        if not hold(HOLD_WP, label + ' hold', leg=(sx, sy, tx, ty) if k == 'F' else None): return finish(n, z0)
    n.land('route complete')
    finish(n, z0)


def finish(n, z0):
    t = time.time()
    while n.state.armed and time.time() - t < 30:
        print(f'{n.state.mode:<9} alt {n.pose.z - z0:4.2f} m   ', end='\r', flush=True); time.sleep(0.2)
    print('\nLanded and disarmed.' if not n.state.armed else '\nStill armed - PILOT: land and disarm.')


def main():
    global MAX_TRACK, USE_FF
    ap = argparse.ArgumentParser()
    ap.add_argument('--steps', default=DEFAULT_STEPS, help=f'route, default "{DEFAULT_STEPS}"')
    ap.add_argument('--laps', type=int, default=1, help='how many times to fly the route (default 1)')
    ap.add_argument('--speed', type=float, default=SPEED, help='m/s along the route (default 0.3, max 0.5)')
    ap.add_argument('--route', default='', help='named route: ' + ', '.join(ROUTES))
    ap.add_argument('--wp', default='', help='waypoints "fwd,left fwd,left ..." of START (metres)')
    ap.add_argument('--max-off', type=float, default=MAX_TRACK, help='ALT_HOLD if this far to the side of the route (default 0.5 m)')
    ap.add_argument('--no-ff', action='store_true', help='position-only setpoints (old behaviour)')
    a = ap.parse_args()
    MAX_TRACK = max(0.1, min(0.5, a.max_off))
    USE_FF = not a.no_ff
    if a.route:
        if a.route not in ROUTES: raise SystemExit(f'unknown route {a.route}; known: {", ".join(ROUTES)}')
        steps = wps_to_steps(ROUTES[a.route])
    elif a.wp:
        steps = wps_to_steps([tuple(float(v) for v in tok.split(',')) for tok in a.wp.split()])
    else:
        steps = parse_steps(a.steps)
    print(f'Route has {len(steps)} steps; side limit {MAX_TRACK:.2f} m, lag limit {MAX_LAG:.2f} m, setpoints: {"position+velocity" if USE_FF else "position only"}')
    laps = max(1, min(6, a.laps)); spd = max(0.1, min(0.5, a.speed))
    rclpy.init(); n = Route()
    ex = MultiThreadedExecutor(); ex.add_node(n)
    threading.Thread(target=ex.spin, daemon=True).start()
    try: run(n, steps, spd, laps)
    except KeyboardInterrupt:
        if n.state.armed: n.althold('Ctrl+C')
    finally: time.sleep(1.0); rclpy.shutdown()


if __name__ == '__main__': main()
