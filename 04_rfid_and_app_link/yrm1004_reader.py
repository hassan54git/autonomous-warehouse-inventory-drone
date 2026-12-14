#!/usr/bin/env python3
"""
YRM1004 UHF RFID continuous reader (MagicRF M100 / QM100 protocol)
==================================================================

Features
  * Auto-detects the reader on any serial port (USB-TTL: CH340, CP210x, FTDI, PL2303...)
    by sending a "get hardware version" command and waiting for a valid reply.
  * Reads tags forever (multi-poll), automatically re-arms polling and
    automatically reconnects if the USB cable is unplugged / reader resets.
  * For every read prints: timestamp (ms), elapsed time, EPC, RSSI (dBm), PC, read #.
  * Optional TX power setting (--power 26) and shows the current TX power at start.
  * Live per-tag statistics (count, min/avg/max RSSI, reads/s) printed periodically
    and a final summary on Ctrl+C.
  * Logs every read to a CSV file for later analysis (Excel/MATLAB/pandas).
  * --unique mode: only print a tag the first time it is seen (or after a gap).

Install:   pip install pyserial
Run:       python yrm1004_reader.py
Options:   python yrm1004_reader.py --help
"""

import argparse
import csv
import os
import statistics
import sys
import threading
import time
from datetime import datetime

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    print("pyserial is missing. Install it with:  pip install pyserial")
    sys.exit(1)

# ---------------------------------------------------------------------------
# Protocol constants (MagicRF M100 frame: BB | Type | Cmd | PL(2) | Params | Checksum | 7E)
# ---------------------------------------------------------------------------
HEADER = 0xBB
END = 0x7E
TYPE_CMD, TYPE_RESP, TYPE_NOTICE = 0x00, 0x01, 0x02

CMD_HW_VERSION = 0x03
CMD_SINGLE_POLL = 0x22
CMD_MULTI_POLL = 0x27
CMD_STOP_MULTI = 0x28
CMD_GET_POWER = 0xB7
CMD_SET_POWER = 0xB6
CMD_ERROR = 0xFF
CMD_SET_REGION = 0x07
CMD_GET_REGION = 0x08
CMD_GET_QUERY = 0x0D
CMD_SET_QUERY = 0x0E

REGIONS = {"cn900": 0x01, "us": 0x02, "eu": 0x03, "cn800": 0x04, "kr": 0x06}
REGION_NAMES = {0x01: "China 920-925 MHz", 0x02: "US 902-928 MHz", 0x03: "Europe 865-868 MHz",
                0x04: "China 840-845 MHz", 0x06: "Korea 917-923 MHz"}

ERROR_CODES = {
    0x15: "no tag in field",
    0x16: "access password error",
    0x17: "invalid command",
    0x09: "read error",
    0x10: "write error",
}

# Known USB-to-serial chips (VID) — tried first when auto-detecting
USB_TTL_VIDS = {
    0x1A86: "CH340/CH341",
    0x10C4: "CP210x",
    0x0403: "FTDI",
    0x067B: "PL2303",
}

BAUD_CANDIDATES = [115200, 57600, 38400, 19200, 9600]


def build_frame(cmd: int, params: bytes = b"") -> bytes:
    pl = len(params)
    body = bytes([TYPE_CMD, cmd, (pl >> 8) & 0xFF, pl & 0xFF]) + params
    checksum = sum(body) & 0xFF
    return bytes([HEADER]) + body + bytes([checksum, END])


def hexs(b: bytes) -> str:
    return " ".join(f"{x:02X}" for x in b)


class FrameParser:
    """Accumulates bytes and yields complete, checksum-valid frames."""

    def __init__(self):
        self.buf = bytearray()
        self.bad_frames = 0

    def feed(self, data: bytes):
        self.buf.extend(data)
        frames = []
        while True:
            start = self.buf.find(bytes([HEADER]))
            if start < 0:
                self.buf.clear()
                break
            if start > 0:
                del self.buf[:start]
            if len(self.buf) < 7:
                break
            pl = (self.buf[3] << 8) | self.buf[4]
            if pl > 512:  # garbage length -> resync
                del self.buf[0]
                self.bad_frames += 1
                continue
            total = 7 + pl
            if len(self.buf) < total:
                break
            frame = bytes(self.buf[:total])
            if frame[-1] == END and (sum(frame[1:5 + pl]) & 0xFF) == frame[5 + pl]:
                frames.append(frame)
                del self.buf[:total]
            else:
                self.bad_frames += 1
                del self.buf[0]
        return frames


def parse_frame(frame: bytes):
    ftype, cmd = frame[1], frame[2]
    pl = (frame[3] << 8) | frame[4]
    params = frame[5:5 + pl]
    return ftype, cmd, params


def parse_tag(params: bytes):
    """Tag notice params: RSSI(1) PC(2) EPC(n) CRC(2)."""
    if len(params) < 5:
        return None
    rssi_raw = params[0]
    rssi = rssi_raw - 256 if rssi_raw > 127 else rssi_raw  # signed byte, dBm
    pc = (params[1] << 8) | params[2]
    epc = params[3:-2]
    crc = (params[-2] << 8) | params[-1]
    return {"rssi": rssi, "pc": pc, "epc": epc.hex().upper(), "crc": crc}


# ---------------------------------------------------------------------------
# Reader class
# ---------------------------------------------------------------------------
class YRM1004:
    def __init__(self, port=None, baud=None, verbose=False):
        self.port_hint = port
        self.baud_hint = baud
        self.verbose = verbose
        self.ser = None
        self.parser = FrameParser()
        self.port = None
        self.baud = None
        self.hw_version = None
        self.exclude = set()   # ports that belong to other devices (e.g. the ESP32 height sensor)

    # ---- low level -------------------------------------------------------
    def send(self, cmd, params=b""):
        frame = build_frame(cmd, params)
        if self.verbose:
            print(f"  TX: {hexs(frame)}")
        self.ser.write(frame)

    def request(self, cmd, params=b"", timeout=0.6):
        """Send a command and wait for its response frame."""
        self.ser.reset_input_buffer()
        self.parser = FrameParser()
        self.send(cmd, params)
        deadline = time.time() + timeout
        while time.time() < deadline:
            data = self.ser.read(self.ser.in_waiting or 1)
            for fr in self.parser.feed(data):
                if self.verbose:
                    print(f"  RX: {hexs(fr)}")
                ftype, rcmd, rparams = parse_frame(fr)
                if ftype == TYPE_RESP and rcmd in (cmd, CMD_ERROR):
                    return rcmd, rparams
        return None, None

    # ---- connection ------------------------------------------------------
    @staticmethod
    def candidate_ports(hint=None, exclude=()):
        if hint:
            return [hint]
        skip = ("bluetooth", "debug-console", "wlan")
        ports = [p for p in serial.tools.list_ports.comports()
                 if not any(s in p.device.lower() for s in skip)
                 and (p.vid is not None or "usb" in p.device.lower())]
        # USB-TTL chips first, then everything else
        ports.sort(key=lambda p: 0 if (p.vid in USB_TTL_VIDS) else 1)
        return [p.device for p in ports if p.device not in exclude]

    def try_open(self, port, baud):
        try:
            ser = serial.Serial(port, baud, timeout=0.05, write_timeout=0.5)
        except (serial.SerialException, OSError):
            return False
        self.ser = ser
        time.sleep(0.15)
        try:
            # Stop any running multi-poll left over from a previous session
            self.send(CMD_STOP_MULTI)
            time.sleep(0.1)
            rcmd, params = self.request(CMD_HW_VERSION, b"\x00")
        except (serial.SerialException, OSError):
            rcmd = None
        if rcmd == CMD_HW_VERSION:
            self.port, self.baud = port, baud
            self.hw_version = params[1:].decode(errors="ignore").strip("\x00 ") if params else "?"
            return True
        # Some firmwares don't answer the version command — accept any valid frame to a poll
        try:
            self.ser.reset_input_buffer()
            self.parser = FrameParser()
            self.send(CMD_SINGLE_POLL)
            deadline = time.time() + 0.6
            while time.time() < deadline:
                if self.parser.feed(self.ser.read(self.ser.in_waiting or 1)):
                    self.port, self.baud, self.hw_version = port, baud, "unknown (no version reply)"
                    return True
        except (serial.SerialException, OSError):
            pass
        ser.close()
        self.ser = None
        return False

    def connect(self):
        """Scan ports/bauds until the reader answers. Blocks until found."""
        attempt = 0
        while True:
            attempt += 1
            ports = self.candidate_ports(self.port_hint, self.exclude)
            bauds = [self.baud_hint] if self.baud_hint else BAUD_CANDIDATES
            if not ports:
                print(f"[{now_str()}] No serial ports found. Plug in the USB-TTL adapter... (try {attempt})")
            for port in ports:
                for baud in bauds:
                    if self.verbose:
                        print(f"  probing {port} @ {baud}")
                    if self.try_open(port, baud):
                        print(f"[{now_str()}] Connected: {port} @ {baud} baud | HW: {self.hw_version}")
                        return
            if ports:
                print(f"[{now_str()}] Reader not responding on {', '.join(ports)}. Retrying... (try {attempt})")
            time.sleep(2)

    def close(self):
        if self.ser:
            try:
                self.send(CMD_STOP_MULTI)
                time.sleep(0.05)
            except Exception:
                pass
            try:
                self.ser.close()
            except Exception:
                pass
        self.ser = None

    # ---- features --------------------------------------------------------
    def get_power(self):
        rcmd, params = self.request(CMD_GET_POWER)
        if rcmd == CMD_GET_POWER and params and len(params) >= 2:
            return ((params[0] << 8) | params[1]) / 100.0
        return None

    def set_power(self, dbm):
        val = int(round(dbm * 100))
        rcmd, params = self.request(CMD_SET_POWER, bytes([(val >> 8) & 0xFF, val & 0xFF]))
        return rcmd == CMD_SET_POWER and params and params[0] == 0x00

    def get_region(self):
        rcmd, params = self.request(CMD_GET_REGION)
        return params[0] if rcmd == CMD_GET_REGION and params else None

    def set_region(self, code):
        rcmd, params = self.request(CMD_SET_REGION, bytes([code]))
        return rcmd == CMD_SET_REGION and params and params[0] == 0x00

    # Query word bits: DR(15) M(14-13) TRext(12) Sel(11-10) Session(9-8) Target(7) Q(6-3)
    def get_query(self):
        rcmd, params = self.request(CMD_GET_QUERY)
        if rcmd == CMD_GET_QUERY and params and len(params) >= 2:
            return (params[0] << 8) | params[1]
        return None

    def set_query(self, q=None, session=None):
        word = self.get_query()
        if word is None:
            return False
        if q is not None:
            word = (word & ~(0xF << 3)) | ((q & 0xF) << 3)
        if session is not None:
            word = (word & ~(0x3 << 8)) | ((session & 0x3) << 8)
        rcmd, params = self.request(CMD_SET_QUERY, bytes([(word >> 8) & 0xFF, word & 0xFF]))
        return rcmd == CMD_SET_QUERY and params and params[0] == 0x00

    def start_multi_poll(self, count=0xFFFF):
        self.parser = FrameParser()
        self.send(CMD_MULTI_POLL, bytes([0x22, (count >> 8) & 0xFF, count & 0xFF]))


# ---------------------------------------------------------------------------
# Height source: ESP32-S3 + VL53L0X streaming "H,<mm>" / "H,NA" lines over USB
# ---------------------------------------------------------------------------
ESPRESSIF_VID = 0x303A


class HeightSource(threading.Thread):
    def __init__(self, port_hint=None, baud=115200, max_age=0.25):
        super().__init__(daemon=True)
        self.port_hint, self.baud, self.max_age = port_hint, baud, max_age
        self.port = None
        self.ser = None
        self.mm = None          # latest valid height (mm) or None if "NA"
        self.t = 0.0            # time of latest H line
        self.lock = threading.Lock()
        self.exclude = set()    # ports never to touch (the RFID reader)
        self.allow_scan = False  # background re-detection only once the RFID port is known

    @staticmethod
    def _open(port, baud):
        # On the ESP32-S3 native USB port the DTR/RTS lines act as BOOT/RESET buttons.
        # Open exactly like the Arduino Serial Monitor (lines left at their default, never
        # toggled) so the board is not reset - and in particular not into upload mode.
        ser = serial.Serial(port, baud, timeout=0.1)
        try:  # don't drop the lines when the port is closed (that can reset the board too)
            import termios
            fd = ser.fileno()
            attrs = termios.tcgetattr(fd)
            attrs[2] &= ~termios.HUPCL
            termios.tcsetattr(fd, termios.TCSANOW, attrs)
        except Exception:
            pass
        return ser

    def detect(self, listen=2.5):
        """Listen on candidate ports for 'H,' lines. Returns the port or None."""
        if self.port_hint:
            ports = [self.port_hint]
        else:
            skip = ("bluetooth", "debug-console", "wlan")
            infos = [p for p in serial.tools.list_ports.comports()
                     if not any(k in p.device.lower() for k in skip)
                     and (p.vid is not None or "usb" in p.device.lower())
                     and p.device not in self.exclude]
            infos.sort(key=lambda p: 0 if p.vid == ESPRESSIF_VID else 1)
            ports = [p.device for p in infos]
        for port in ports:
            try:
                ser = self._open(port, self.baud)
            except (serial.SerialException, OSError):
                continue
            end = time.time() + listen
            found = warned = False
            try:
                while time.time() < end and not found:
                    line = ser.readline().decode(errors="ignore").strip()
                    found = line.startswith("H,") or "TOF_ESP32" in line
                    if "waiting for download" in line and not warned:
                        warned = True
                        print(f"  {port}: ESP32 is in UPLOAD mode. Press RESET on the board, wait 3 s, then start the script again.")
            except (serial.SerialException, OSError):
                pass
            if found:
                self.ser, self.port = ser, port
                return port
            ser.close()
        return None

    def run(self):
        while True:
            if self.ser is None:
                time.sleep(1)
                try:
                    if self.port:
                        self.ser = self._open(self.port, self.baud)
                    elif self.allow_scan:
                        if self.detect():
                            print(f"[{now_str()}] Height sensor (ESP32) connected: {self.port}")
                except (serial.SerialException, OSError):
                    self.ser = None
                continue
            try:
                line = self.ser.readline().decode(errors="ignore").strip()
            except (serial.SerialException, OSError):
                print(f"[{now_str()}] Height sensor disconnected - retrying...")
                try:
                    self.ser.close()
                except Exception:
                    pass
                self.ser = None
                if self.port and not os.path.exists(self.port):
                    self.port = None
                continue
            if line.startswith("H,"):
                val = line[2:].split(",")[-1]
                with self.lock:
                    self.mm = int(val) if val.isdigit() else None
                    self.t = time.time()

    def height(self):
        """Latest valid height in mm, or None (out of range / stale / no sensor)."""
        with self.lock:
            if self.mm is not None and time.time() - self.t <= self.max_age:
                return self.mm
        return None

    def status_str(self):
        with self.lock:
            if time.time() - self.t > 1.0:
                return "--"         # no data from the ESP32
            if self.mm is None or time.time() - self.t > self.max_age:
                return "NA"         # sensor alive, nothing in range
            return str(self.mm)


# ---------------------------------------------------------------------------
# Statistics
# ---------------------------------------------------------------------------
class TagStats:
    def __init__(self):
        self.tags = {}
        self.total_reads = 0
        self.t0 = time.time()
        self.max_height = None   # highest height (mm) at which ANY tag was read

    def add(self, epc, rssi, t, height=None):
        self.total_reads += 1
        s = self.tags.get(epc)
        if s is None:
            s = self.tags[epc] = {"count": 0, "rssi": [], "first": t, "last": t, "minH": None, "maxH": None}
        if height is not None:
            s["maxH"] = height if s["maxH"] is None else max(s["maxH"], height)
            s["minH"] = height if s["minH"] is None else min(s["minH"], height)
            self.max_height = height if self.max_height is None else max(self.max_height, height)
        s["count"] += 1
        s["rssi"].append(rssi)
        if len(s["rssi"]) > 5000:  # keep memory bounded
            s["rssi"] = s["rssi"][-5000:]
        s["last"] = t
        return s

    def summary(self, title="SUMMARY"):
        elapsed = max(time.time() - self.t0, 1e-6)
        lines = [
            "",
            "=" * 96,
            f" {title} | run time {fmt_dur(elapsed)} | total reads {self.total_reads} "
            f"| {self.total_reads / elapsed:.1f} reads/s | unique tags {len(self.tags)}",
            f" HIGHEST READ HEIGHT: {self.max_height if self.max_height is not None else '--'} mm",
            "-" * 96,
            f" {'EPC':<26}{'reads':>7}{'RSSI min':>9}{'avg':>7}{'max':>6}{'std':>6}"
            f"{'minH mm':>9}{'maxH mm':>9}{'last seen':>14}",
            "-" * 96,
        ]
        for epc, s in sorted(self.tags.items(), key=lambda kv: -kv[1]["count"]):
            r = s["rssi"]
            std = statistics.pstdev(r) if len(r) > 1 else 0.0
            ago = time.time() - s["last"]
            lines.append(
                f" {epc[:26]:<26}{s['count']:>7}"
                f"{min(r):>9}{statistics.mean(r):>7.1f}{max(r):>6}{std:>6.1f}"
                f"{s['minH'] if s['minH'] is not None else '--':>9}{s['maxH'] if s['maxH'] is not None else '--':>9}"
                f"{fmt_dur(ago) + ' ago':>14}"
            )
        lines.append("=" * 96)
        return "\n".join(lines)


# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------
def now_str():
    return datetime.now().strftime("%H:%M:%S.%f")[:-3]


def fmt_dur(sec):
    sec = int(sec)
    h, rem = divmod(sec, 3600)
    m, s = divmod(rem, 60)
    return f"{h}:{m:02d}:{s:02d}" if h else f"{m:02d}:{s:02d}"


def rssi_bar(rssi, lo=-80, hi=-30, width=15):
    frac = min(max((rssi - lo) / (hi - lo), 0), 1)
    n = int(round(frac * width))
    return "#" * n + "." * (width - n)


def enable_ansi():
    if os.name == "nt":
        os.system("")  # enables ANSI escape codes on Windows 10+


GREEN, YELLOW, RED, CYAN, RESET = "\033[92m", "\033[93m", "\033[91m", "\033[96m", "\033[0m"


def rssi_color(rssi):
    if rssi >= -50:
        return GREEN
    if rssi >= -65:
        return YELLOW
    return RED


# ---------------------------------------------------------------------------
# Diagnostics
# ---------------------------------------------------------------------------
def run_diagnostics(port_hint=None):
    print("=== Serial ports ===")
    for p in serial.tools.list_ports.comports():
        vid = f"{p.vid:04X}" if p.vid is not None else "----"
        pid = f"{p.pid:04X}" if p.pid is not None else "----"
        chip = USB_TTL_VIDS.get(p.vid, "")
        print(f"  {p.device:<34} VID:PID={vid}:{pid}  {chip}  {p.description}")
    ports = [port_hint] if port_hint else YRM1004.candidate_ports()
    if not ports:
        print("No USB serial port found.")
        return
    cmds = [("hw version", build_frame(CMD_HW_VERSION, b"\x00")),
            ("single poll", build_frame(CMD_SINGLE_POLL)),
            ("get power", build_frame(CMD_GET_POWER))]
    for port in ports:
        print(f"\n=== Probing {port} ===")
        for baud in BAUD_CANDIDATES:
            try:
                ser = serial.Serial(port, baud, timeout=0.1)
            except Exception as e:
                print(f"  cannot open @ {baud}: {e}")
                break
            time.sleep(0.2)
            ser.reset_input_buffer()
            got = bytearray()
            for name, fr in cmds:
                ser.write(fr)
                end = time.time() + 0.5
                while time.time() < end:
                    got += ser.read(ser.in_waiting or 1)
            ser.close()
            if got:
                valid = FrameParser().feed(bytes(got))
                verdict = f"{len(valid)} VALID frame(s) -> reader works at this baud!" if valid \
                    else "bytes but no valid frame (wrong baud or noise)"
                print(f"  @ {baud:>6}: received {len(got)} bytes: {hexs(bytes(got[:48]))}"
                      f"{' ...' if len(got) > 48 else ''}\n           {verdict}")
            else:
                print(f"  @ {baud:>6}: nothing received")
    print("\nIf every baud says 'nothing received': check TX/RX crossing, GND, power (5V) and the EN pin.")
    print("Loopback test: disconnect the reader, short the adapter's TX to RX, run --diag again.")
    print("  -> you should see your own commands echoed back; if not, the adapter/driver is the problem.")


def run_tof_test(port_hint=None):
    """Print the raw ESP32 stream + rolling stats so you can check the height is stable."""
    src = HeightSource(port_hint)
    print("=== Serial ports ===")
    for p in serial.tools.list_ports.comports():
        vid = f"{p.vid:04X}" if p.vid is not None else "----"
        print(f"  {p.device:<34} VID={vid}  {p.description}")
    print("Looking for the ESP32 height sensor (close the Arduino Serial Monitor first)...")
    if not src.detect(listen=4):
        print("No height lines received.")
        esp = [p.device for p in serial.tools.list_ports.comports() if p.vid == ESPRESSIF_VID]
        port = port_hint or (esp[0] if esp else None)
        if port:
            print(f"\nRaw output from {port} for 10 s:")
            try:
                ser = HeightSource._open(port, 115200)
                end, got = time.time() + 10, 0
                while time.time() < end:
                    raw = ser.readline()
                    if raw:
                        got += 1
                        print("   ", raw.decode(errors="replace").rstrip())
                ser.close()
                if not got:
                    print("    (nothing at all)")
                    print("\n -> If you pressed RESET during this test, the USB port reconnected - just run it again.")
                    print("    Otherwise: press RESET once, wait 3 s, then run this test again (don't press anything during it).")
            except (serial.SerialException, OSError) as e:
                print(f"    cannot open: {e}  (Arduino Serial Monitor still open?)")
        return
    print(f"Found on {src.port}. Hold the drone still - values should stay within a few cm. Ctrl+C to stop.\n")
    window = []
    try:
        while True:
            line = src.ser.readline().decode(errors="ignore").strip()
            if not line:
                continue
            if line.startswith("H,"):
                v = line[2:]
                if v.isdigit():
                    window = (window + [int(v)])[-40:]
                    spread = max(window) - min(window)
                    print(f"{now_str()}  height {int(v):>5} mm   last {len(window):>2}: "
                          f"min {min(window)}  max {max(window)}  spread {spread} mm")
                else:
                    print(f"{now_str()}  height    NA (no valid measurement)")
            else:
                print(f"{now_str()}  {line}")
    except KeyboardInterrupt:
        pass


# ---------------------------------------------------------------------------
# Main loop
# ---------------------------------------------------------------------------
def main():
    ap = argparse.ArgumentParser(description="YRM1004 UHF RFID continuous reader")
    ap.add_argument("--port", help="Serial port (e.g. COM5 or /dev/ttyUSB0). Default: auto-detect")
    ap.add_argument("--baud", type=int, help="Baud rate. Default: auto (115200 first)")
    ap.add_argument("--power", type=float, help="Set TX power in dBm (e.g. 20, 26). Default: leave as is")
    ap.add_argument("--csv", default=None, help="CSV log file (default: rfid_log_<date>.csv)")
    ap.add_argument("--no-csv", action="store_true", help="Disable CSV logging")
    ap.add_argument("--unique", action="store_true",
                    help="Print a tag only when first seen or after it was gone for --gap seconds")
    ap.add_argument("--gap", type=float, default=2.0, help="Seconds of absence before a tag is 'new' again")
    ap.add_argument("--summary-every", type=float, default=30,
                    help="Print the statistics table every N seconds (0 = only at exit)")
    ap.add_argument("--no-color", action="store_true", help="Disable colored output")
    ap.add_argument("--verbose", action="store_true", help="Show raw TX/RX frames")
    ap.add_argument("--region", choices=list(REGIONS),
                    help="Set frequency region (match your antenna version: eu=865-868, us=902-928)")
    ap.add_argument("--q", type=int, choices=range(0, 16), metavar="0-15",
                    help="Gen2 Q value (slots = 2^Q). Use 0-2 for 1-4 tags in view for max read rate")
    ap.add_argument("--session", type=int, choices=[0, 1, 2, 3],
                    help="Gen2 session. 0 = tag answers every round (best for moving tags)")
    ap.add_argument("--best", action="store_true",
                    help="Shortcut for motion tests: --power 26 --session 0 --q 2")
    ap.add_argument("--tof-port", help="Serial port of the ESP32 height sensor. Default: auto-detect")
    ap.add_argument("--no-tof", action="store_true", help="Run without the ESP32 height sensor")
    ap.add_argument("--tof-test", action="store_true",
                    help="Only show the ESP32 height stream (check the sensor is stable), no RFID")
    ap.add_argument("--diag", action="store_true",
                    help="Diagnostic: list ports, then send commands at every baud and dump ANY raw bytes received")
    args = ap.parse_args()

    if args.diag:
        run_diagnostics(args.port)
        return
    if args.tof_test:
        run_tof_test(args.tof_port)
        return
    if args.best:
        args.power = args.power if args.power is not None else 26
        args.session = args.session if args.session is not None else 0
        args.q = args.q if args.q is not None else 2

    enable_ansi()
    use_color = not args.no_color
    c = (lambda col: col) if use_color else (lambda col: "")

    reader = YRM1004(args.port, args.baud, args.verbose)
    stats = TagStats()

    tof = None
    if not args.no_tof:
        tof = HeightSource(args.tof_port)
        if args.port:
            tof.exclude.add(args.port)
        print("Looking for the ESP32 height sensor...")
        if tof.detect():
            print(f"Height sensor (ESP32) found: {tof.port}")
            reader.exclude.add(tof.port)
        else:
            print("Height sensor not found - continuing without height (will keep looking).")
        tof.start()

    csv_file = writer = None
    if not args.no_csv:
        path = args.csv or f"rfid_log_{datetime.now():%Y%m%d_%H%M%S}.csv"
        csv_file = open(path, "w", newline="")
        writer = csv.writer(csv_file)
        writer.writerow(["timestamp", "elapsed_s", "epc", "rssi_dbm", "height_mm", "pc_hex", "read_no", "tag_read_no"])
        print(f"Logging reads to: {os.path.abspath(path)}")

    print("Searching for YRM1004 reader... (Ctrl+C to quit)")
    last_summary = time.time()
    passes = {}  # epc -> current pass (continuous presence in the read zone)

    try:
        while True:  # reconnect loop
            reader.connect()
            if tof:
                tof.exclude.add(reader.port)
                tof.allow_scan = True

            if args.power is not None:
                ok = reader.set_power(args.power)
                print(f"Set TX power to {args.power} dBm: {'OK' if ok else 'FAILED'}")
            if args.region:
                ok = reader.set_region(REGIONS[args.region])
                print(f"Set region to {args.region}: {'OK' if ok else 'FAILED'}")
            if args.q is not None or args.session is not None:
                ok = reader.set_query(args.q, args.session)
                print(f"Set Query (Q={args.q}, session={args.session}): {'OK' if ok else 'FAILED'}")
            pw = reader.get_power()
            rg = reader.get_region()
            qw = reader.get_query()
            print(f"Current TX power: {pw if pw is not None else 'unknown'} dBm")
            print(f"Current region:   {REGION_NAMES.get(rg, rg) if rg is not None else 'unknown'}")
            if qw is not None:
                print(f"Current Query:    session S{(qw >> 8) & 3}, Q={(qw >> 3) & 0xF} "
                      f"({2 ** ((qw >> 3) & 0xF)} slots)")
            print(f"\n{'time':<13}{'elapsed':>9}  {'EPC':<26}{'RSSI':>8}  {'signal':<16}{'height':>9}{'#':>8}")
            print("-" * 95)

            reader.start_multi_poll()
            last_rx = time.time()

            try:
                while True:
                    data = reader.ser.read(reader.ser.in_waiting or 1)
                    if data:
                        last_rx = time.time()
                    for fr in reader.parser.feed(data):
                        if args.verbose:
                            print(f"  RX: {hexs(fr)}")
                        ftype, cmd, params = parse_frame(fr)
                        if ftype == TYPE_NOTICE and cmd == CMD_SINGLE_POLL:
                            tag = parse_tag(params)
                            if not tag:
                                continue
                            t = time.time()
                            h = tof.height() if tof else None
                            prev = stats.tags.get(tag["epc"])
                            is_new = prev is None or (t - prev["last"]) > args.gap
                            p = passes.get(tag["epc"])
                            if p is None:
                                p = passes[tag["epc"]] = {"start": t, "last": t, "reads": 1, "peak": tag["rssi"],
                                                          "minH": h, "maxH": h}
                            else:
                                p["last"] = t
                                p["reads"] += 1
                                p["peak"] = max(p["peak"], tag["rssi"])
                            if h is not None:
                                p["minH"] = h if p["minH"] is None else min(p["minH"], h)
                                p["maxH"] = h if p["maxH"] is None else max(p["maxH"], h)
                            s = stats.add(tag["epc"], tag["rssi"], t, h)
                            ts = datetime.fromtimestamp(t).strftime("%H:%M:%S.%f")[:-3]
                            elapsed = t - stats.t0
                            if writer:
                                writer.writerow([datetime.fromtimestamp(t).isoformat(timespec="milliseconds"),
                                                 f"{elapsed:.3f}", tag["epc"], tag["rssi"],
                                                 h if h is not None else "", f"{tag['pc']:04X}", stats.total_reads, s["count"]])
                            if not args.unique or is_new:
                                mark = c(CYAN) + " NEW" + c(RESET) if is_new else ""
                                print(f"{ts:<13}{elapsed:>8.2f}s  {tag['epc']:<26}"
                                      f"{c(rssi_color(tag['rssi']))}{tag['rssi']:>4} dBm{c(RESET)}  "
                                      f"{rssi_bar(tag['rssi']):<16}"
                                      f"{(str(h) + ' mm') if h is not None else (tof.status_str() if tof else '--'):>9}"
                                      f"{s['count']:>8}{mark}")
                        elif ftype == TYPE_RESP and cmd == CMD_ERROR:
                            pass  # 0x15 "no tag" frames arrive constantly while idle — ignore

                    # Close "passes": a tag that hasn't been seen for --gap seconds has left the field
                    tnow = time.time()
                    for epc in [e for e, p in passes.items() if tnow - p["last"] > args.gap]:
                        p = passes.pop(epc)
                        dur = p["last"] - p["start"]
                        print(f"{c(CYAN)}  PASS  {epc}  in view {dur:5.2f}s  reads {p['reads']:>4}  "
                              f"peak {p['peak']} dBm  ({p['reads'] / max(dur, 0.05):.0f} reads/s)  "
                              f"height {p['minH'] if p['minH'] is not None else '--'}-"
                              f"{p['maxH'] if p['maxH'] is not None else '--'} mm{c(RESET)}")

                    # Re-arm polling if reader went quiet (multi-poll count finished / glitch)
                    if time.time() - last_rx > 1.5:
                        reader.start_multi_poll()
                        last_rx = time.time()

                    if args.summary_every and time.time() - last_summary > args.summary_every:
                        if stats.tags:
                            print(stats.summary("LIVE STATS"))
                        last_summary = time.time()
                        if csv_file:
                            csv_file.flush()

            except (serial.SerialException, OSError) as e:
                print(f"\n[{now_str()}] {c(RED)}Connection lost ({e}). Reconnecting...{c(RESET)}")
                reader.close()
                time.sleep(1)

    except KeyboardInterrupt:
        print("\nStopping...")
    finally:
        reader.close()
        print(stats.summary("FINAL SUMMARY"))
        if reader.parser.bad_frames:
            print(f"Corrupted frames discarded: {reader.parser.bad_frames}")
        if csv_file:
            csv_file.close()
            print(f"CSV saved: {os.path.abspath(csv_file.name)}")


if __name__ == "__main__":
    main()
