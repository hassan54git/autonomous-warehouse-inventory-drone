import time
from gpiozero import DigitalOutputDevice
import vl53l5cx_ctypes as vl53
lpn = DigitalOutputDevice(21, initial_value=True); time.sleep(0.5)
print("Loading firmware (~10 s)...")
s = vl53.VL53L5CX(); s.set_resolution(8*8); s.set_ranging_frequency_hz(10); s.start_ranging()
while True:
    if s.data_ready():
        d = s.get_data(); dist = list(d.distance_mm[0]); st = list(d.target_status[0])
        ok = [x for x, t in zip(dist, st) if t in (5, 9) and x > 0]
        print(f"valid {len(ok)}/64   nearest {min(ok) if ok else '--'} mm   centre {dist[27]} mm")
    time.sleep(0.05)
