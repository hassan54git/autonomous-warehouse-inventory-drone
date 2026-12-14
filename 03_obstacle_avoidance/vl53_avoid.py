#!/usr/bin/env python3
"""
VL53L5CX obstacle avoidance - EE499 Team 13 drone
3 sensors (front / right / left) on I2C bus 1, selected with LPn pins.

What it does (every 0.1 s):
  - reads each sensor's 8x8 zones and takes the 2nd-closest valid zone
    (ignores one noisy zone) -> distance for front / right / left
  - publishes them as sensor_msgs/Range on /vl53/front, /vl53/right, /vl53/left
  - if anything is closer than THRESHOLD (0.75 m) it pushes the drone AWAY
    from it: velocity 0.1 m/s at 0.75 m, up to 0.3 m/s when closer
  - when the obstacle is gone (> 0.85 m) it sends "stop" so the drone holds

Safety:
  - default is DRY RUN: it only prints what it WOULD do
  - with --active it only sends commands when: armed + GUIDED + above 0.30 m
    (never during takeoff, LAND, Loiter, AltHold or on the ground)
  - pilot takes over any time by switching to Loiter (script stops commanding)

Usage:
  python3 -u ~/vl53_avoid.py                 # dry run (bench / first flight)
  python3 -u ~/vl53_avoid.py --active        # sends avoidance commands in GUIDED
  python3 -u ~/vl53_avoid.py --threshold 0.75
Needs MAVROS running for --active (and for mode/altitude display).
Do NOT run together with vl53_quad_lpn.py or vl53_ros_node.py (same sensors).
"""
import argparse, math, time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Range
from geometry_msgs.msg import Twist, PoseStamped
from mavros_msgs.msg import State
from smbus2 import SMBus
from gpiozero import DigitalOutputDevice
import vl53l5cx_ctypes as vl53

DEFAULT_ADDR = 0x29
# name: (LPn GPIO, new I2C address, direction the sensor looks in body frame (x fwd, y left))
SENSORS = {
    "front": (8,  0x30, (1.0,  0.0)),
    "right": (7,  0x31, (0.0, -1.0)),
    "left":  (25,  0x33, (0.0,  1.0)),
}
HYSTERESIS = 0.10   # release avoidance at threshold + 0.10 m
GAIN = 1.0          # m/s per metre of intrusion
MIN_PUSH = 0.10     # m/s
MAX_PUSH = 0.30     # m/s
MIN_ALT = 0.30      # m, never command below this (takeoff / landing)


def start_sensors(bus):
    lpn = {n: DigitalOutputDevice(p, initial_value=False) for n, (p, _, _) in SENSORS.items()}
    time.sleep(0.2)
    sens = {}
    for name, (pin, addr, _) in SENSORS.items():
        lpn[name].on()
        time.sleep(0.1)
        print(f"[{name}] GPIO{pin} -> 0x{addr:02x} (loading firmware ~10 s)...", end="", flush=True)
        s = None
        for a in [addr, DEFAULT_ADDR] + [v[1] for k, v in SENSORS.items() if k not in sens and v[1] != addr]:
            try:
                bus.read_byte(a)
            except OSError:
                continue
            s = vl53.VL53L5CX(i2c_addr=a, i2c_dev=bus)
            if a != addr and not s.set_i2c_address(addr):
                s = None
            break
        if s is None:
            print(" NOT FOUND")
            lpn[name].off()
            continue
        s.set_resolution(8 * 8)
        s.set_ranging_frequency_hz(10)
        s.start_ranging()
        sens[name] = s
        print(" OK")
    return lpn, sens


def nearest(s):
    """2nd-closest valid zone in metres, inf if nothing valid, None if no new data."""
    if not s.data_ready():
        return None
    d = s.get_data()
    dist = list(d.distance_mm[0])
    st = list(d.target_status[0])
    vals = sorted(dist[i] / 1000.0 for i in range(64) if st[i] in (5, 9) and dist[i] > 0)
    if len(vals) < 2:
        return float("inf")
    return vals[1]


class Avoid(Node):
    def __init__(self, args, sens):
        super().__init__("vl53_avoid")
        self.args, self.sens = args, sens
        self.trig = args.threshold
        self.release = args.threshold + HYSTERESIS
        self.dist = {n: float("inf") for n in sens}
        self.pubs = {n: self.create_publisher(Range, f"/vl53/{n}", 10) for n in sens}
        self.cmd = self.create_publisher(Twist, "/mavros/setpoint_velocity/cmd_vel_unstamped", 10)
        self.create_subscription(State, "/mavros/state", self.on_state, 10)
        self.create_subscription(PoseStamped, "/mavros/local_position/pose", self.on_pose, qos_profile_sensor_data)
        self.mode, self.armed, self.yaw, self.z = "?", False, None, 0.0
        self.avoiding, self.stop_sent, self.last_print = False, 0, 0.0
        self.create_timer(0.1, self.loop)

    def on_state(self, m):
        self.mode, self.armed = m.mode, m.armed

    def on_pose(self, m):
        q = m.pose.orientation
        self.yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.z = m.pose.position.z

    def loop(self):
        now = self.get_clock().now().to_msg()
        for n, s in self.sens.items():
            v = nearest(s)
            if v is None:
                continue
            self.dist[n] = v
            r = Range()
            r.header.stamp, r.header.frame_id = now, f"vl53_{n}"
            r.radiation_type, r.field_of_view = Range.INFRARED, math.radians(45)
            r.min_range, r.max_range, r.range = 0.02, 4.0, v
            self.pubs[n].publish(r)

        # repulsion in body frame (x forward, y left)
        limit = self.release if self.avoiding else self.trig
        vx = vy = 0.0
        close = []
        for n, d in self.dist.items():
            if d < limit:
                ux, uy = SENSORS[n][2]
                push = max(MIN_PUSH, min(MAX_PUSH, GAIN * (self.release - d)))
                vx -= ux * push
                vy -= uy * push
                close.append(n)

        flying = self.armed and self.mode == "GUIDED" and self.z > MIN_ALT and self.yaw is not None
        send = self.args.active and flying
        action = "clear"
        if close:
            if send:
                c, s_ = math.cos(self.yaw), math.sin(self.yaw)   # body -> local ENU
                t = Twist()
                t.linear.x = c * vx - s_ * vy
                t.linear.y = s_ * vx + c * vy
                self.cmd.publish(t)
            action = f"AVOID {'+'.join(close)} -> body vx {vx:+.2f} vy {vy:+.2f} m/s"
            self.avoiding, self.stop_sent = True, 0
        elif self.avoiding:
            if send:
                self.cmd.publish(Twist())                        # stop -> drone holds
            self.stop_sent += 1
            action = "obstacle gone -> STOP/hold"
            if self.stop_sent >= 5:
                self.avoiding = False

        t = time.time()
        if t - self.last_print > 0.5 or (close and t - self.last_print > 0.2):
            self.last_print = t
            f = lambda n: f"{self.dist[n]:5.2f}" if n in self.dist and math.isfinite(self.dist[n]) else "  -- "
            tag = "SENT" if send else ("DRY RUN" if not self.args.active else "not sent (not GUIDED/flying)")
            warn = "  ** obstacle < threshold on the ground: clear it before takeoff **" if close and not self.armed else ""
            print(f"F {f('front')}  R {f('right')}  L {f('left')} m | {self.mode:<8} armed={int(self.armed)} "
                  f"z={self.z:4.2f} | {action}" + (f" [{tag}]" if close or self.avoiding else "") + warn, flush=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--active", action="store_true", help="send avoidance velocity commands (GUIDED only)")
    ap.add_argument("--threshold", type=float, default=0.75, help="trigger distance in metres (default 0.75)")
    args = ap.parse_args()
    print(f"VL53 avoidance | threshold {args.threshold:.2f} m | {'ACTIVE' if args.active else 'DRY RUN (no commands)'}")
    bus = SMBus(1)
    lpn, sens = start_sensors(bus)
    if not sens:
        print("No sensors initialised - check wiring.")
        return
    rclpy.init()
    node = Avoid(args, sens)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        for s in sens.values():
            try:
                s.stop_ranging()
            except Exception:
                pass
        for d in lpn.values():
            d.off()
        print("stopped")


if __name__ == "__main__":
    main()
