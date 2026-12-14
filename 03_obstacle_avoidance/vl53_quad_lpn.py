#!/usr/bin/env python3
"""4x VL53L5CX on one I2C bus via LPn pins. EE499 Team 13.
LPn front/right/back/left -> GPIO17/27/22/23 (pins 11/13/15/16)."""
import argparse, math, time, csv, sys
from smbus2 import SMBus
from gpiozero import DigitalOutputDevice
import vl53l5cx_ctypes as vl53

I2C_BUS = 1
DEFAULT_ADDR = 0x29
SENSORS = {  # name: (LPn GPIO, new address, yaw deg; 0 = fwd, +90 = left)
    "front": (8, 0x30,   0.0),
    "right": (7,  0x31, -90.0),
    # "back":  (22, 0x32, 180.0),
    "left":  (25, 0x33,  90.0),
}
VALID_STATUS = (5, 9)
FOV_DEG = 45.0


def zone_to_point(idx, dist_mm, res, yaw_deg):
    n = int(math.sqrt(res))
    row, col = divmod(idx, n)
    step = FOV_DEG / n
    ax = math.radians((col - (n - 1) / 2) * step)
    ay = math.radians(((n - 1) / 2 - row) * step)
    d = dist_mm / 1000.0
    fx = d * math.cos(ay) * math.cos(ax)
    fy = d * math.cos(ay) * math.sin(ax)
    fz = d * math.sin(ay)
    yaw = math.radians(yaw_deg)
    return (fx * math.cos(yaw) - fy * math.sin(yaw),
            fx * math.sin(yaw) + fy * math.cos(yaw), fz)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--res", type=int, choices=(4, 8), default=8)
    ap.add_argument("--hz", type=int, default=5)
    ap.add_argument("--csv")
    ap.add_argument("--seconds", type=float, default=0)
    a = ap.parse_args()
    res = vl53.RESOLUTION_8X8 if a.res == 8 else vl53.RESOLUTION_4X4

    bus = SMBus(I2C_BUS)
    lpn = {name: DigitalOutputDevice(pin, initial_value=False) for name, (pin, _, _) in SENSORS.items()}
    time.sleep(0.05)

    sensors = {}
    for name, (pin, addr, yaw) in SENSORS.items():
        lpn[name].on()
        time.sleep(0.05)
        t0 = time.time()
        print(f"[{name}] LPn GPIO{pin}: init + move to 0x{addr:02x}...", end="", flush=True)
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
        if s is None:
            print(" FAILED (not found - check wiring/LPn)")
            lpn[name].off()
            continue
        if not s.set_i2c_address(addr):
            print(" FAILED to change address")
            lpn[name].off()
            continue
        s.set_resolution(res)
        s.set_ranging_frequency_hz(a.hz)
        s.set_ranging_mode(vl53.RANGING_MODE_CONTINUOUS)
        s.start_ranging()
        sensors[name] = (s, yaw)
        print(f" ok ({time.time() - t0:.1f}s)")
    if not sensors:
        sys.exit("No sensors initialised.")

    writer = None
    if a.csv:
        f = open(a.csv, "w", newline="")
        writer = csv.writer(f)
        writer.writerow(["t", "sensor", "zone", "dist_mm", "x_m", "y_m", "z_m"])

    t_start = time.time()
    n = a.res
    try:
        while not a.seconds or time.time() - t_start < a.seconds:
            line = []
            for name, (s, yaw) in sensors.items():
                if not s.data_ready():
                    continue
                d = s.get_data()
                dist = list(d.distance_mm[0])[:res]
                stat = list(d.target_status[0])[:res]
                valid = [(i, dist[i]) for i in range(res) if stat[i] in VALID_STATUS and dist[i] > 0]
                mid = dist[(n // 2) * n:(n // 2 + 1) * n]
                nearest = min((v for _, v in valid), default=None)
                line.append(f"{name:5s} valid {len(valid):2d}/{res} "
                            f"nearest {nearest if nearest else '---':>5} mm | mid row {mid}")
                if writer:
                    t = time.time() - t_start
                    for i, mm in valid:
                        writer.writerow([f"{t:.3f}", name, i, mm,
                                         *(f"{v:.3f}" for v in zone_to_point(i, mm, res, yaw))])
            if line:
                print("\n".join(line) + "\n")
            time.sleep(0.01)
    except KeyboardInterrupt:
        pass
    finally:
        for s, _ in sensors.values():
            s.stop_ranging()
        if writer:
            f.close()
            print(f"Saved points to {a.csv}")


if __name__ == "__main__":
    main()
