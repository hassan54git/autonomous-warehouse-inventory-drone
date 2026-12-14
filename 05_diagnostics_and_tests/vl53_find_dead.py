import time
from smbus2 import SMBus
from gpiozero import DigitalOutputDevice
PINS = {"front": 17, "right": 27, "back": 22, "left": 23}
ADDRS = [0x29, 0x30, 0x31, 0x32, 0x33]
bus = SMBus(1)
lpn = {n: DigitalOutputDevice(p, initial_value=False) for n, p in PINS.items()}
def scan():
    f = []
    for a in ADDRS:
        try: bus.read_byte(a); f.append(hex(a))
        except OSError: pass
    return f
time.sleep(0.2)
print("ALL OFF  ->", scan() or "nothing (good)")
for n in PINS:
    for d in lpn.values(): d.off()
    lpn[n].on(); time.sleep(0.2)
    print(f"{n:5} ON ->", scan() or "NOTHING  <-- this one is dead or miswired")
for d in lpn.values(): d.off()
