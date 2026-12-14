#!/usr/bin/env python3
"""4x VL53L5CX -> PointCloud2 on /vl53/points (frame base_link). EE499 Team 13."""
import argparse, math, struct, sys, time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2, PointField
from smbus2 import SMBus
from gpiozero import DigitalOutputDevice
import vl53l5cx_ctypes as vl53

DEFAULT_ADDR = 0x29
SENSORS = {  # name: (LPn GPIO, new address, yaw deg, id)
    "front": (8, 0x30,   0.0, 0),
    "right": (7,  0x31, -90.0, 1),
    # "back":  (22, 0x32, 180.0, 2),
    "left":  (25, 0x33,  90.0, 3),
}
VALID_STATUS = (5, 9)
FOV_DEG = 45.0


def zone_to_point(idx, dist_mm, n, yaw_deg, offset):
    row, col = divmod(idx, n)
    step = FOV_DEG / n
    ax = math.radians((col - (n - 1) / 2) * step)
    ay = math.radians(((n - 1) / 2 - row) * step)
    d = dist_mm / 1000.0
    fx = offset + d * math.cos(ay) * math.cos(ax)
    fy = d * math.cos(ay) * math.sin(ax)
    fz = d * math.sin(ay)
    yaw = math.radians(yaw_deg)
    return (fx * math.cos(yaw) - fy * math.sin(yaw),
            fx * math.sin(yaw) + fy * math.cos(yaw), fz)


def start_sensors(res, hz):
    bus = SMBus(1)
    lpn = {name: DigitalOutputDevice(pin, initial_value=False) for name, (pin, *_r) in SENSORS.items()}
    time.sleep(0.05)
    sensors = {}
    for name, (pin, addr, yaw, sid) in SENSORS.items():
        lpn[name].on()
        time.sleep(0.05)
        print(f"[{name}] init -> 0x{addr:02x}...", end="", flush=True)
        s = None
        for try_addr in (addr, DEFAULT_ADDR):
            try:
                bus.read_byte(try_addr)
            except OSError:
                continue
            try:
                s = vl53.VL53L5CX(i2c_addr=try_addr, i2c_dev=bus)
                break
            except RuntimeError:
                continue
        if s is None or not s.set_i2c_address(addr):
            print(" FAILED")
            lpn[name].off()
            continue
        s.set_resolution(res)
        s.set_ranging_frequency_hz(hz)
        s.set_ranging_mode(vl53.RANGING_MODE_CONTINUOUS)
        s.start_ranging()
        sensors[name] = (s, yaw, sid)
        print(" ok")
    return bus, lpn, sensors


class VL53Node(Node):
    def __init__(self, sensors, n, offset, max_range):
        super().__init__("vl53_node")
        self.sensors, self.n, self.offset, self.max_range = sensors, n, offset, max_range
        self.latest = {}
        self.pub = self.create_publisher(PointCloud2, "vl53/points", 10)
        self.fields = [PointField(name=c, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                       for i, c in enumerate(("x", "y", "z", "intensity"))]
        self.create_timer(0.02, self.tick)
        self.get_logger().info(f"Publishing /vl53/points from {list(sensors)} (frame base_link)")

    def tick(self):
        updated = False
        res = self.n * self.n
        for name, (s, yaw, sid) in self.sensors.items():
            if not s.data_ready():
                continue
            try:
                d = s.get_data()
            except RuntimeError:
                continue
            dist = list(d.distance_mm[0])[:res]
            stat = list(d.target_status[0])[:res]
            pts = []
            for i in range(res):
                if stat[i] in VALID_STATUS and 0 < dist[i] <= self.max_range * 1000:
                    pts.append((*zone_to_point(i, dist[i], self.n, yaw, self.offset), float(sid)))
            self.latest[name] = pts
            updated = True
        if updated:
            pts = [p for v in self.latest.values() for p in v]
            msg = PointCloud2()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = "base_link"
            msg.height, msg.width = 1, len(pts)
            msg.fields = self.fields
            msg.is_bigendian, msg.is_dense = False, True
            msg.point_step, msg.row_step = 16, 16 * len(pts)
            msg.data = b"".join(struct.pack("<ffff", *p) for p in pts)
            self.pub.publish(msg)
            now = time.time()
            if now - getattr(self, "_last_log", 0) > 2.0:
                self._last_log = now
                counts = {k: len(v) for k, v in self.latest.items()}
                self.get_logger().info(f"published {len(pts)} points  {counts}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--res", type=int, choices=(4, 8), default=8)
    ap.add_argument("--hz", type=int, default=5)
    ap.add_argument("--offset", type=float, default=0.0)
    ap.add_argument("--max-range", type=float, default=4.0)
    a = ap.parse_args()
    res = vl53.RESOLUTION_8X8 if a.res == 8 else vl53.RESOLUTION_4X4
    bus, lpn, sensors = start_sensors(res, a.hz)
    if not sensors:
        sys.exit("No sensors initialised.")
    rclpy.init()
    node = VL53Node(sensors, a.res, a.offset, a.max_range)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        for s, *_r in sensors.values():
            s.stop_ranging()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
