#!/usr/bin/env python3
"""
drone_link.py - runs on the drone's Raspberry Pi.

Reads UHF tags with the YPD-7060 (YRM1004 / MagicRF M100) reader and sends them
over Wi-Fi to the Warehouse desktop app, together with live telemetry from MAVROS
(mode, armed, battery, altitude, x/y) when ROS 2 is sourced.

  * Live: every second the app receives the tags seen so far (shown under Live tags).
  * Final: when the mission ends, the full tag list is sent once and the app
    reconciles inventory (Available / Needs review / Unregistered).
  * If the app cannot be reached, the final scan is saved to ~/warehouse_outbox/
    and sent automatically the next time the link is up.

This script never commands the aircraft. It only reads.

Usage (on the Pi):
  source /opt/ros/humble/setup.bash            # optional, for telemetry
  python3 drone_link.py --app http://172.20.10.2:8765 --token <token> \
      --port /dev/serial/by-id/<rfid-reader> --save
  python3 drone_link.py                         # later runs reuse the saved settings
  python3 drone_link.py --auto                  # scan from arming until landing (disarm)
  python3 drone_link.py --test-link             # check Wi-Fi link only, no reader
  python3 drone_link.py --list-ports

Needs: pyserial  (sudo apt install python3-serial  or  pip3 install pyserial)
"""
import argparse, glob, json, os, signal, sys, threading, time, urllib.request, urllib.error
from datetime import datetime

CONFIG = os.path.expanduser('~/.warehouse_link.json')
OUTBOX = os.path.expanduser('~/warehouse_outbox')

# --------------------------------------------------------------------------- M100 protocol
def frame(cmd, data=b'', ftype=0):
    body = bytes([ftype, cmd, len(data) >> 8, len(data) & 255]) + bytes(data)
    return b'\xbb' + body + bytes([sum(body) & 255, 0x7e])

class Parser:
    def __init__(self):
        self.buf = bytearray()
    def push(self, chunk):
        out = []
        self.buf += chunk
        if len(self.buf) > 4096:
            del self.buf[:-4096]
        while self.buf:
            start = self.buf.find(0xbb)
            if start < 0:
                self.buf.clear(); break
            del self.buf[:start]
            if len(self.buf) < 7:
                break
            length = (self.buf[3] << 8) | self.buf[4]
            if length > 256:
                del self.buf[:1]; continue
            if len(self.buf) < length + 7:
                break
            pkt = bytes(self.buf[:length + 7])
            if pkt[-1] != 0x7e or (sum(pkt[1:-2]) & 255) != pkt[-2]:
                del self.buf[:1]; continue
            del self.buf[:length + 7]
            out.append((pkt[1], pkt[2], pkt[5:-2]))
        return out

def tag_from(ftype, cmd, data):
    if ftype != 2 or cmd != 0x22 or len(data) < 7:
        return None
    epc_bytes = (((data[1] << 8) | data[2]) >> 11) * 2
    if not epc_bytes or epc_bytes > 62 or len(data) != epc_bytes + 5:
        return None
    rssi = data[0] - 256 if data[0] > 127 else data[0]
    return data[3:3 + epc_bytes].hex().upper(), rssi

# Validated settings (Nov 2026): Europe 865-868 MHz, 26 dBm, mixer 16 dB, IF 40 dB, threshold 0x01B0
REGION_EUROPE = 0x03
MIXER_16DB, IF_40DB, THRESHOLD = 0x06, 0x07, 0x01B0

class Reader(threading.Thread):
    def __init__(self, port, baud, power_dbm, configure, log):
        super().__init__(daemon=True)
        self.port, self.baud, self.power, self.configure, self.log = port, baud, power_dbm, configure, log
        self.lock = threading.Lock()
        self.tags = {}            # epc -> {'reads', 'rssi'}
        self.scanning = False
        self.status = 'Reader not connected'
        self.hardware = ''
        self.stop_flag = False
    def reset(self):
        with self.lock:
            self.tags = {}
    def snapshot(self):
        with self.lock:
            return list(self.tags)
    def _request(self, ser, parser, cmd, data=b'', timeout=1.0):
        ser.write(frame(cmd, data))
        end = time.time() + timeout
        while time.time() < end:
            for ftype, c, d in parser.push(ser.read(ser.in_waiting or 1)):
                if ftype == 1 and c == cmd:
                    return d
                if ftype == 1 and c == 0xFF:
                    return None
        return None
    def _open(self):
        import serial
        port = self.port
        if port == 'auto':
            port = find_reader(self.baud, lambda m: None)
            if not port: raise IOError('no RFID reader found on USB (plugged in and powered?)')
            self.log(f'RFID reader found: {port}')
        ser = serial.Serial(port, self.baud, timeout=0.05)
        parser = Parser()
        ser.reset_input_buffer()
        info = self._request(ser, parser, 0x03, b'\x00', 1.8)
        if not info or info[0] != 0:
            ser.close()
            raise IOError('port opened but no M100/R200 reply (wrong port or baud?)')
        self.hardware = bytes(b for b in info[1:] if 32 <= b < 127).decode().strip()
        if self.configure:
            ok = []
            r = self._request(ser, parser, 0x07, bytes([REGION_EUROPE])); ok.append(r == b'\x00')
            p = int(self.power * 100)
            r = self._request(ser, parser, 0xB6, bytes([p >> 8, p & 255])); ok.append(r == b'\x00')
            r = self._request(ser, parser, 0xF0, bytes([MIXER_16DB, IF_40DB, THRESHOLD >> 8, THRESHOLD & 255])); ok.append(r == b'\x00')
            self.log(f'Reader settings: Europe band, {self.power} dBm, RX gain 16+40 dB '
                     + ('applied' if all(ok) else f'(some not confirmed: {ok})'))
        return ser, parser
    def run(self):
        while not self.stop_flag:
            try:
                ser, parser = self._open()
            except Exception as e:
                self.status = f'Reader error: {e}'
                self.log(self.status + ' - retrying in 2 s')
                time.sleep(2); continue
            self.status = f'Reader OK ({self.hardware})'
            self.log(self.status)
            try:
                last = 0
                while not self.stop_flag:
                    now = time.time()
                    if self.scanning and now - last >= 0.08:
                        ser.write(frame(0x22)); last = now
                    for ftype, cmd, data in parser.push(ser.read(ser.in_waiting or 1)):
                        t = tag_from(ftype, cmd, data)
                        if t and self.scanning:
                            epc, rssi = t
                            with self.lock:
                                if epc not in self.tags:
                                    self.log(f'  new tag {epc} ({rssi} dBm)')
                                    self.tags[epc] = {'reads': 0, 'rssi': rssi}
                                self.tags[epc]['reads'] += 1
                                self.tags[epc]['rssi'] = rssi
            except Exception as e:
                self.status = f'Reader disconnected: {e}'
                self.log(self.status + ' (USB dropout? give the reader its own 5 V supply or lower --power)')
                try: ser.close()
                except Exception: pass
                time.sleep(1)
        try: ser.close()
        except Exception: pass

def ports_in_use():
    used = set()
    for fd in glob.glob('/proc/[0-9]*/fd/*'):
        try: used.add(os.path.realpath(fd))
        except OSError: pass
    return used

def find_reader(baud, log):
    """Probe CP210x/USB serial ports that no other program has open; return the one that answers as an M100."""
    import serial
    cands = sorted(glob.glob('/dev/serial/by-id/*')) or sorted(glob.glob('/dev/ttyUSB*'))
    busy = ports_in_use()
    for path in cands:
        real = os.path.realpath(path)
        if real in busy:
            log(f'  skip {path} (in use, e.g. the lidar driver)'); continue
        try:
            ser = serial.Serial(real, baud, timeout=0.05); parser = Parser()
            ser.reset_input_buffer(); ser.write(frame(0x03, b'\x00'))
            end = time.time() + 1.2; found = None
            while time.time() < end and not found:
                for ft, c, d in parser.push(ser.read(ser.in_waiting or 1)):
                    if ft == 1 and c == 0x03 and d[:1] == b'\x00': found = bytes(b for b in d[1:] if 32 <= b < 127).decode()
            ser.close()
            if found:
                log(f'RFID reader found: {path} ({found})'); return path
            log(f'  {path}: no M100 reply (not the reader)')
        except Exception as e:
            log(f'  {path}: {e}')
    return None

# --------------------------------------------------------------------------- MAVROS telemetry (optional)
class Telemetry:
    def __init__(self, log):
        self.data = {}
        self.available = False
        self.log = log
    def start(self):
        try:
            import rclpy
            from rclpy.node import Node
            from rclpy.qos import qos_profile_sensor_data
            from sensor_msgs.msg import BatteryState
            from geometry_msgs.msg import PoseStamped
            from mavros_msgs.msg import State
        except Exception as e:
            self.log(f'Telemetry off (ROS 2 / MAVROS not sourced: {e.__class__.__name__}). Run: source /opt/ros/humble/setup.bash')
            return
        d = self.data
        def battery(m):
            if m.voltage == m.voltage and m.voltage > 0: d['battery_v'] = float(m.voltage)
            if m.percentage == m.percentage and 0 <= m.percentage <= 1: d['battery_pct'] = float(m.percentage) * 100
        def state(m):
            d['mode'] = m.mode; d['armed'] = bool(m.armed); d['fc_connected'] = bool(m.connected); d['state_time'] = time.time()
        def pose(m):
            d['x'] = float(m.pose.position.x); d['y'] = float(m.pose.position.y); d['altitude'] = float(m.pose.position.z)
        def spin():
            rclpy.init()
            node = Node('warehouse_drone_link')
            node.create_subscription(BatteryState, '/mavros/battery', battery, qos_profile_sensor_data)
            node.create_subscription(State, '/mavros/state', state, 10)
            node.create_subscription(PoseStamped, '/mavros/local_position/pose', pose, qos_profile_sensor_data)
            try: rclpy.spin(node)
            except Exception: pass
        threading.Thread(target=spin, daemon=True).start()
        self.available = True
        self.log('Telemetry on: /mavros/state, /mavros/battery, /mavros/local_position/pose')

# --------------------------------------------------------------------------- HTTP link
class Link:
    def __init__(self, app, token, log):
        self.app, self.token, self.log = app.rstrip('/'), token, log
        self.up = None
    def request(self, path, body=None, timeout=3):
        req = urllib.request.Request(self.app + path, method='POST' if body is not None else 'GET',
                                     data=json.dumps(body).encode() if body is not None else None,
                                     headers={'Authorization': 'Bearer ' + self.token, 'Content-Type': 'application/json'})
        try:
            with urllib.request.urlopen(req, timeout=timeout) as r:
                res = json.loads(r.read() or b'{}')
            if self.up is not True: self.log(f'Link up: {self.app}')
            self.up = True
            return res
        except urllib.error.HTTPError as e:
            try: msg = json.loads(e.read()).get('error', '')
            except Exception: msg = ''
            self.up = True
            raise RuntimeError(f'App refused ({e.code}): {msg}')
        except Exception as e:
            if self.up is not False: self.log(f'Link down: cannot reach {self.app} ({e.__class__.__name__}). Same Wi-Fi? App open? Firewall allowed?')
            self.up = False
            raise ConnectionError(str(e))

def discover(token, port, log):
    """Find the app on the local network when the saved address stops working (hotspot gave the Mac a new IP)."""
    import ipaddress, subprocess, concurrent.futures
    hosts = []
    try:
        out = subprocess.run(['ip', '-4', '-o', 'addr'], capture_output=True, text=True).stdout
        for line in out.splitlines():
            cidr = line.split()[3]
            net = ipaddress.ip_interface(cidr).network
            if net.is_loopback or net.prefixlen < 22: continue
            me = cidr.split('/')[0]
            hosts += [str(h) for h in net.hosts() if str(h) != me]
    except Exception:
        return None
    def probe(h):
        url = f'http://{h}:{port}'
        try:
            req = urllib.request.Request(url + '/api/ping', headers={'Authorization': 'Bearer ' + token})
            with urllib.request.urlopen(req, timeout=0.6) as r:
                return url if json.loads(r.read()).get('app') == 'warehouse' else None
        except Exception:
            return None
    with concurrent.futures.ThreadPoolExecutor(64) as ex:
        for url in ex.map(probe, hosts):
            if url: return url
    return None

def save_outbox(mission, epcs, log):
    os.makedirs(OUTBOX, exist_ok=True)
    path = os.path.join(OUTBOX, f'{mission}.json')
    with open(path, 'w') as f:
        json.dump({'mission_id': mission, 'epcs': epcs, 'final': True, 'saved': datetime.now().isoformat()}, f)
    log(f'Saved final scan to {path}; it will be sent when the app is reachable.')

def flush_outbox(link, log):
    for path in sorted(glob.glob(os.path.join(OUTBOX, '*.json'))):
        try:
            with open(path) as f: body = json.load(f)
            res = link.request('/api/scan', body)
            os.replace(path, path + '.sent')
            log(f'Sent saved mission {body["mission_id"]}: {res.get("tags")} tags' + (' (already received)' if res.get('duplicate') else ''))
        except ConnectionError:
            return
        except RuntimeError as e:
            log(f'Saved mission {os.path.basename(path)} rejected: {e}'); os.replace(path, path + '.rejected')

# --------------------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser(description='Send RFID scans and telemetry from the drone to the Warehouse app.')
    ap.add_argument('--app', help='App address shown in Drone operations, e.g. http://172.20.10.2:8765')
    ap.add_argument('--token', help='Pairing token shown in Drone operations')
    ap.add_argument('--port', help='RFID reader serial port (/dev/serial/by-id/...) or "auto" to detect it')
    ap.add_argument('--baud', type=int, default=115200)
    ap.add_argument('--power', type=float, default=26.0, help='Reader TX power in dBm (default 26)')
    ap.add_argument('--no-config', action='store_true', help='Do not change reader region/power/RX gain')
    ap.add_argument('--auto', action='store_true', help='Scan only while the drone is armed; send the final scan at disarm')
    ap.add_argument('--duration', type=float, help='Stop and send the final scan after N seconds')
    ap.add_argument('--test-link', action='store_true', help='Only test the Wi-Fi link (no reader)')
    ap.add_argument('--service', action='store_true', help='Run forever: stay connected, scan when the app says Start (used by the boot service)')
    ap.add_argument('--max-scan', type=float, default=600, help='Service mode: stop a scan automatically after N seconds (default 600)')
    ap.add_argument('--list-ports', action='store_true')
    ap.add_argument('--save', action='store_true', help=f'Save --app/--token/--port to {CONFIG}')
    a = ap.parse_args()

    log = lambda m: print(f'[{datetime.now().strftime("%H:%M:%S")}] {m}', flush=True)
    if a.list_ports:
        for p in sorted(glob.glob('/dev/serial/by-id/*')):
            print(p, '->', os.path.realpath(p))
        print('The RFID reader and the RPLIDAR are both CP210x adapters. Unplug one to see which is which;\n'
              'never point --port at the lidar while its driver is running.')
        return
    cfg = {}
    if os.path.exists(CONFIG):
        with open(CONFIG) as f: cfg = json.load(f)
    app = a.app or cfg.get('app'); token = a.token or cfg.get('token'); port = a.port or cfg.get('port')
    if a.save:
        with open(CONFIG, 'w') as f: json.dump({'app': app, 'token': token, 'port': port}, f, indent=2)
        os.chmod(CONFIG, 0o600); log(f'Saved settings to {CONFIG}')
    if not app or not token:
        sys.exit('Give --app and --token (copy them from Drone operations in the Warehouse app).')
    if not a.test_link and not port:
        sys.exit('Give --port for the RFID reader (see --list-ports), or use --test-link.')
    if a.service and (a.test_link or a.duration):
        sys.exit('--service runs forever; drop --test-link / --duration.')
    if not a.test_link and port == 'auto' and not a.service:
        port = find_reader(a.baud, log)
        if not port: sys.exit('No RFID reader answered. Check its USB cable/power, or give --port.')
        if a.save:
            with open(CONFIG, 'w') as f: json.dump({'app': app, 'token': token, 'port': port}, f, indent=2)
    if a.auto and a.test_link:
        sys.exit('--auto needs the reader; drop --test-link.')

    link = Link(app, token, log)
    tel = Telemetry(log); tel.start()
    if a.auto and not tel.available:
        sys.exit('--auto needs MAVROS telemetry. Source ROS 2 first: source /opt/ros/humble/setup.bash')

    reader = None
    if not a.test_link:
        reader = Reader(port, a.baud, a.power, not a.no_config, log); reader.start()

    stop = threading.Event()
    def on_signal(*_): stop.set()
    signal.signal(signal.SIGINT, on_signal); signal.signal(signal.SIGTERM, on_signal)

    def new_mission():
        return 'drone-' + datetime.now().strftime('%Y%m%d-%H%M%S')
    mission = None
    state = {'sent': -1}
    def begin():
        nonlocal mission
        mission = new_mission(); reader.reset(); reader.scanning = True; state['sent'] = -1
        log(f'Mission {mission}: scanning')
    def finish():
        nonlocal mission
        reader.scanning = False
        epcs = reader.snapshot()
        if not epcs:
            log(f'Mission {mission}: no tags read - nothing sent (inventory unchanged).')
        else:
            body = {'mission_id': mission, 'epcs': epcs, 'final': True}
            try:
                res = link.request('/api/scan', body)
                log(f'Mission {mission}: final scan sent, {res.get("tags")} tags reconciled in the app.')
            except ConnectionError:
                save_outbox(mission, epcs, log)
            except RuntimeError as e:
                log(f'Mission {mission}: app rejected final scan: {e}'); save_outbox(mission, epcs, log)
        mission = None

    if a.service:
        log('Service mode: connected and waiting for Start scan from the app' + (' (or arming)' if a.auto else ''))
    elif reader and not a.auto:
        begin()
    elif a.auto:
        log('Auto mode: waiting for the drone to arm…')

    started = time.time(); was_armed = False; last_tel = 0; link_ok_logged = False
    last_cmd = None; down_since = None; scan_started = 0
    try:
        while not stop.is_set():
            now = time.time()
            d = tel.data
            armed = bool(d.get('armed')) and now - d.get('state_time', 0) < 3
            if a.auto:
                if armed and not was_armed and not mission: begin(); scan_started = now
                if was_armed and not armed and mission: finish(); log('Auto mode: waiting for the next arming…')
                was_armed = armed
            if a.duration and mission and now - started >= a.duration:
                break
            if a.service and mission and now - scan_started >= a.max_scan:
                log(f'Scan reached --max-scan ({a.max_scan:.0f} s); finishing.'); finish()
            if now - last_tel >= (0.5 if a.service else 1.0):
                last_tel = now
                body = {k: d.get(k) for k in ('battery_v', 'battery_pct', 'mode', 'altitude', 'x', 'y')}
                body['armed'] = d.get('armed')
                body['scanning'] = bool(reader and reader.scanning)
                body['rfid'] = reader.status if reader else 'Link test (no reader)'
                body['message'] = f'Mission {mission}' if mission else ('Waiting to arm' if a.auto else ('Ready: press Start scan' if a.service else None))
                body['service'] = bool(a.service and reader)
                body['ack'] = last_cmd
                try:
                    res = link.request('/api/telemetry', body) or {}
                    down_since = None
                    cmd = res.get('command')
                    if a.service and cmd and cmd.get('id') != last_cmd:
                        last_cmd = cmd.get('id')
                        if cmd.get('action') == 'start' and not mission:
                            log('App: Start scan'); begin(); scan_started = now
                        elif cmd.get('action') == 'stop' and mission:
                            log('App: Stop scan'); finish()
                    flush_outbox(link, log)
                    if mission:
                        epcs = reader.snapshot()
                        if len(epcs) != state['sent']:
                            link.request('/api/scan', {'mission_id': mission, 'epcs': epcs, 'final': False})
                            state['sent'] = len(epcs)
                except (ConnectionError, RuntimeError) as e:
                    if isinstance(e, RuntimeError): log(str(e))
                    if isinstance(e, ConnectionError) and a.service:
                        down_since = down_since or now
                        if now - down_since > 6:
                            log('Looking for the app on the network…')
                            port_num = link.app.rsplit(':', 1)[-1]
                            found = discover(token, port_num if port_num.isdigit() else '8765', log)
                            if found and found != link.app:
                                log(f'App found at {found}; saved.')
                                link.app = found
                                cfg2 = dict(cfg); cfg2.update({'app': found, 'token': token, 'port': cfg.get('port') or port})
                                with open(CONFIG, 'w') as f: json.dump(cfg2, f, indent=2)
                            down_since = now
                if a.test_link and link.up and not link_ok_logged:
                    link_ok_logged = True
                    log('Link test OK: the app should now show the drone as connected.')
                    if a.duration is None: a.duration = 5; started = now
            if a.test_link and a.duration and now - started >= a.duration:
                break
            time.sleep(0.1)
    finally:
        if mission: finish()
        if reader: reader.stop_flag = True
        log('Stopped.')

if __name__ == '__main__':
    main()
