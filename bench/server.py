#!/usr/bin/env python3
"""Hotend test bench server.

Finds the SKR Mini E3 V3.0 on USB, runs the Klipper host software for it,
talks to Klipper over its API socket and serves a small web page with the
controls. Standard library only (pyserial, which Klipper needs anyway, is
used to identify the board when available).
"""
import argparse
import collections
import glob
import json
import math
import os
import re
import signal
import socket
import subprocess
import sys
import threading
import time
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

HERE = os.path.dirname(os.path.abspath(__file__))
BASE = os.path.dirname(HERE)
STATIC_DIR = os.path.join(HERE, "static")
SHIM_DIR = os.path.join(HERE, "macos-shim")
CONFIG_DIR = os.path.join(BASE, "config")
PRINTER_CFG = os.path.join(CONFIG_DIR, "printer.cfg")
MCU_CFG = os.path.join(CONFIG_DIR, "mcu.cfg")
BENCH_STATE = os.path.join(CONFIG_DIR, "bench_state.json")
LOG_DIR = os.path.join(BASE, "logs")
KLIPPY_DIR = os.path.join(BASE, "klipper", "klippy")
KLIPPY_PY = os.path.join(KLIPPY_DIR, "klippy.py")
CHELPER_DIR = os.path.join(KLIPPY_DIR, "chelper")
UDS = "/tmp/hotend-bench-klippy.sock"

KLIPPER_USB_ID = (0x1D50, 0x614E)      # USB id of any board running Klipper
SAVE_CONFIG_MARKER = "#*# <---------------------- SAVE_CONFIG"
NOMINAL_PULLUP = 4700.0
FILAMENT_SENSOR = "filament_switch_sensor apus2"
PORT_GONE_GRACE = 10.0                 # board resets on FIRMWARE_RESTART


class BenchError(Exception):
    """An error whose text is meant to be shown to the person at the bench."""


# ---------------------------------------------------------------------------
# PT1000 maths (IEC 60751, the same Callendar-Van Dusen curve Klipper uses)
# ---------------------------------------------------------------------------
PT_A = 3.9083e-3
PT_B = -5.775e-7
PT_C = -4.183e-12


def pt1000_resistance(temp_c):
    t = float(temp_c)
    if t >= 0.0:
        return 1000.0 * (1.0 + PT_A * t + PT_B * t * t)
    return 1000.0 * (1.0 + PT_A * t + PT_B * t * t + PT_C * (t - 100.0) * t ** 3)


def pt1000_temp(resistance):
    r = float(resistance)
    if r >= 1000.0:
        disc = PT_A * PT_A - 4.0 * PT_B * (1.0 - r / 1000.0)
        return (-PT_A + math.sqrt(disc)) / (2.0 * PT_B)
    lo, hi = -200.0, 0.0
    for _ in range(60):
        mid = (lo + hi) / 2.0
        if pt1000_resistance(mid) < r:
            lo = mid
        else:
            hi = mid
    return (lo + hi) / 2.0


# ---------------------------------------------------------------------------
# printer.cfg editing (only the hand-written part above the SAVE_CONFIG block)
# ---------------------------------------------------------------------------
def _split_cfg():
    with open(PRINTER_CFG, "r", encoding="utf-8") as f:
        text = f.read()
    pos = text.find(SAVE_CONFIG_MARKER)
    if pos < 0:
        return text, ""
    return text[:pos], text[pos:]


def _section_bounds(lines, section):
    start = None
    for i, line in enumerate(lines):
        s = line.strip()
        if s.startswith("[") and s.endswith("]"):
            if start is not None:
                return start, i
            if s[1:-1].strip() == section:
                start = i
    if start is None:
        raise BenchError("printer.cfg has no [%s] section" % section)
    return start, len(lines)


def cfg_get(section, option, default=None):
    head, _tail = _split_cfg()
    lines = head.split("\n")
    try:
        start, end = _section_bounds(lines, section)
    except BenchError:
        return default
    pat = re.compile(r"^%s\s*[:=]\s*(.*)$" % re.escape(option), re.I)
    for line in lines[start + 1:end]:
        m = pat.match(line)
        if m:
            return m.group(1).split("#")[0].strip()
    return default


def cfg_set(section, option, value):
    head, tail = _split_cfg()
    lines = head.split("\n")
    start, end = _section_bounds(lines, section)
    pat = re.compile(r"^%s\s*[:=]" % re.escape(option), re.I)
    new_line = "%s: %s" % (option, value)
    for i in range(start + 1, end):
        if pat.match(lines[i]):
            lines[i] = new_line
            break
    else:
        lines.insert(start + 1, new_line)
    tmp = PRINTER_CFG + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        f.write("\n".join(lines) + tail)
    os.replace(tmp, PRINTER_CFG)


def cfg_saved_pid():
    """PID values stored by Klipper's SAVE_CONFIG, if a tune has been saved."""
    _head, tail = _split_cfg()
    vals = {}
    for key in ("pid_kp", "pid_ki", "pid_kd"):
        m = re.search(r"^#\*#\s*%s\s*=\s*([-0-9.eE]+)" % key, tail, re.M | re.I)
        if m:
            vals[key[4:]] = float(m.group(1))
    return vals if len(vals) == 3 else None


def load_bench_state():
    try:
        with open(BENCH_STATE, "r", encoding="utf-8") as f:
            return json.load(f)
    except (OSError, ValueError):
        return {}


def save_bench_state(data):
    tmp = BENCH_STATE + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(data, f, indent=2)
    os.replace(tmp, BENCH_STATE)


# ---------------------------------------------------------------------------
# USB discovery
# ---------------------------------------------------------------------------
def find_boards():
    """Return (klipper_ports, other_usb_serial_devices)."""
    klipper, other = [], []
    if os.environ.get("BENCH_TEST_PORT"):          # self-test only
        return [os.environ["BENCH_TEST_PORT"]], []
    ids = {}
    try:
        from serial.tools import list_ports
        for p in list_ports.comports():
            if p.device and p.vid is not None:
                label = " ".join(x for x in (p.manufacturer, p.product) if x)
                ids[p.device] = (p.vid, p.pid, label)
    except Exception:
        pass
    if sys.platform == "darwin":
        # pyserial 3.4 cannot read USB ids on current macOS; ask the system.
        for dev, info in _macos_usb_serial_ids().items():
            ids.setdefault(dev, info)
    for dev in sorted(glob.glob("/dev/cu.usbmodem*") + glob.glob("/dev/ttyACM*")):
        info = ids.get(dev)
        if info is None or (info[0], info[1]) == KLIPPER_USB_ID:
            # A Klipper board, or one we cannot identify: let Klipper try it.
            klipper.append(dev)
        else:
            other.append((dev, info[2] or "USB id %04x:%04x" % info[:2]))
    return klipper, other


def _macos_usb_serial_ids():
    """Map /dev/cu.* devices to (vendor id, product id, name) using ioreg."""
    try:
        out = subprocess.run(["ioreg", "-r", "-c", "IOUSBHostDevice", "-l", "-w0"],
                             capture_output=True, text=True, timeout=5).stdout
    except (OSError, subprocess.SubprocessError):
        return {}
    found = {}
    vid = pid = None
    name = ""
    for line in out.splitlines():
        m = re.search(r'"(idVendor|idProduct)" = (\d+)', line)
        if m:
            if m.group(1) == "idVendor":
                vid = int(m.group(2))
            else:
                pid = int(m.group(2))
            continue
        m = re.search(r'"USB Vendor Name" = "([^"]*)"', line)
        if m:
            name = m.group(1)
            continue
        m = re.search(r'"IOCalloutDevice" = "([^"]+)"', line)
        if m and vid is not None and pid is not None:
            found[m.group(1)] = (vid, pid, name)
    return found


# ---------------------------------------------------------------------------
# Klipper's host helper library (needs two tiny stand-in headers on macOS)
# ---------------------------------------------------------------------------
def ensure_chelper(log):
    lib = os.path.join(CHELPER_DIR, "c_helper.so")
    with open(os.path.join(CHELPER_DIR, "__init__.py"), "r", encoding="utf-8") as f:
        init_src = f.read()
    m = re.search(r"SOURCE_FILES = \[(.*?)\]", init_src, re.S)
    sources = re.findall(r"'([^']+)'", m.group(1))
    deps = glob.glob(os.path.join(CHELPER_DIR, "*.[ch]")) + [
        os.path.join(CHELPER_DIR, "__init__.py")]
    newest = max(os.path.getmtime(p) for p in deps)
    if not os.path.exists(lib) or os.path.getmtime(lib) < newest:
        log("info", "Building Klipper's helper library (one-off, ~20 s)...")
        cmd = ["cc", "-w", "-O2", "-shared", "-fPIC", "-flto"]
        if sys.platform == "darwin":
            cmd += ["-I", SHIM_DIR]
        cmd += ["-o", "c_helper.so"] + sources
        res = subprocess.run(cmd, cwd=CHELPER_DIR, capture_output=True, text=True)
        if res.returncode != 0:
            raise BenchError("Could not build Klipper's helper library:\n"
                             + res.stderr[-1500:])
    # Klipper rebuilds (and fails on macOS) if any source looks newer.
    os.utime(lib, None)


# ---------------------------------------------------------------------------
# Connection to Klipper's API socket
# ---------------------------------------------------------------------------
class KlippyClient:
    def __init__(self, bench):
        self.bench = bench
        self.sock = None
        self.send_lock = threading.Lock()
        self.pending = {}
        self.next_id = 1
        self.connected = False
        self.subscribed = False
        self.klippy_state = "disconnected"
        self.klippy_message = ""
        self.status = {}
        self.settings = {}
        self.lock = threading.Lock()

    # -- low level ---------------------------------------------------------
    def request(self, method, params=None, cb=None):
        with self.send_lock:
            sock = self.sock
            if sock is None:
                raise BenchError("Klipper is not running yet.")
            rid = self.next_id
            self.next_id += 1
            if cb is not None:
                self.pending[rid] = cb
            msg = {"id": rid, "method": method, "params": params or {}}
            try:
                sock.sendall(json.dumps(msg).encode() + b"\x03")
            except OSError:
                self.pending.pop(rid, None)
                raise BenchError("Lost the connection to Klipper.")
        return rid

    def call(self, method, params=None, timeout=5.0):
        """Send a request and wait. Returns (result, error_text, timed_out)."""
        done = threading.Event()
        box = {}

        def cb(result, error):
            box["result"], box["error"] = result, error
            done.set()

        self.request(method, params, cb)
        if not done.wait(timeout):
            return None, None, True
        return box.get("result"), box.get("error"), False

    def _fail_pending(self):
        with self.send_lock:
            pending, self.pending = self.pending, {}
        for cb in pending.values():
            try:
                cb(None, "Klipper restarted or disconnected.")
            except Exception:
                pass

    # -- session -----------------------------------------------------------
    def run(self):
        while not self.bench.stopping:
            if not self.bench.klippy_alive() or not os.path.exists(UDS):
                time.sleep(0.3)
                continue
            try:
                self._session()
            except (OSError, ValueError):
                pass
            self._reset()
            time.sleep(0.5)

    def _reset(self):
        with self.send_lock:
            sock, self.sock = self.sock, None
        if sock is not None:
            try:
                sock.close()
            except OSError:
                pass
        self.connected = False
        self.subscribed = False
        self.klippy_state = "disconnected"
        with self.lock:
            self.status = {}
        self._fail_pending()

    def _session(self):
        sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        sock.settimeout(1.0)
        sock.connect(UDS)
        with self.send_lock:
            self.sock = sock
        self.connected = True
        last_info = 0.0
        buf = b""
        while not self.bench.stopping:
            now = time.time()
            if not self.subscribed and now - last_info >= 1.0:
                last_info = now
                self.request("info", {"client_info": {"program": "hotend-bench"}},
                             self._on_info)
            try:
                data = sock.recv(65536)
            except socket.timeout:
                continue
            if not data:
                return
            buf += data
            while b"\x03" in buf:
                raw, buf = buf.split(b"\x03", 1)
                if raw.strip():
                    self._handle(json.loads(raw.decode("utf-8", "replace")))

    def _handle(self, msg):
        if "id" in msg:
            with self.send_lock:
                cb = self.pending.pop(msg["id"], None)
            if cb is not None:
                err = msg.get("error")
                if isinstance(err, dict):
                    err = err.get("message") or json.dumps(err)
                cb(msg.get("result"), err)
            return
        key = msg.get("key")
        params = msg.get("params") or {}
        if key == "status":
            self._merge(params.get("status") or {})
        elif key == "gcode":
            self.bench.on_gcode_output(params.get("response", ""))

    def _merge(self, status):
        with self.lock:
            for obj, fields in status.items():
                self.status.setdefault(obj, {}).update(fields or {})
            wh = self.status.get("webhooks") or {}
        if wh.get("state"):
            self.klippy_state = wh["state"]
            self.klippy_message = wh.get("state_message", "")

    def _on_info(self, result, error):
        if not result:
            return
        self.klippy_state = result.get("state", "unknown")
        self.klippy_message = result.get("state_message", "")
        if self.klippy_state == "ready" and not self.subscribed:
            self.subscribed = True
            objs = {"webhooks": None, "extruder": None, "fan": None,
                    "heater_fan hotend_fan0": None,
                    "heater_fan hotend_fan1": None, "idle_timeout": None,
                    FILAMENT_SENSOR: None}
            self.request("objects/subscribe",
                         {"objects": objs, "response_template": {"key": "status"}},
                         lambda res, err: self._merge((res or {}).get("status") or {}))
            self.request("gcode/subscribe_output",
                         {"response_template": {"key": "gcode"}})
            self.request("objects/query", {"objects": {"configfile": ["settings"]}},
                         self._on_settings)

    def _on_settings(self, result, error):
        try:
            self.settings = result["status"]["configfile"]["settings"] or {}
        except (TypeError, KeyError):
            self.settings = {}

    def snapshot(self):
        with self.lock:
            return json.loads(json.dumps(self.status))


# ---------------------------------------------------------------------------
# The bench itself
# ---------------------------------------------------------------------------
HINTS = [
    ("Unable to read tmc uart",
     "The extruder motor driver is not answering. That almost always means the "
     "24 V power supply is off: USB alone cannot power the driver. Switch the "
     "supply on; the bench retries by itself every few seconds."),
    ("ADC out of range",
     "The temperature sensor reading is impossible (open or short circuit). "
     "Check that the white PT1000 cable of the Rapido X is fully seated in TH0 "
     "(the right-most small socket, not THB) and that neither wire is broken, "
     "then press Restart firmware. The heater stays off until this is fixed."),
    ("not heating at expected rate",
     "The heater was switched on but the temperature did not follow. Check that "
     "the black heater cable is tight in the E0 screw terminal, that the 24 V "
     "supply is on, and that the sensor is actually inside the hotend. Then "
     "press Restart firmware."),
    ("Lost communication with MCU",
     "The USB link to the board dropped. Check the Micro-USB cable (use a short "
     "data cable, keep it away from the heater wires), then press Restart "
     "firmware."),
    ("Unable to connect",
     "The board is on USB but is not answering as Klipper. Power-cycle the "
     "board (24 V off and on). If that does not help, flash firmware.bin again."),
    ("Protocol error",
     "The firmware on the board does not match this bench. Flash firmware.bin "
     "from the bench folder again (copy to SD card, power-cycle the board)."),
    ("Shutdown due to webhooks request",
     "Emergency stop was pressed. Heater and motor are off. Press Restart "
     "firmware when you are ready to continue."),
    ("Timer too close",
     "The Mac was too busy (or went to sleep) and Klipper lost its timing. "
     "Press Restart firmware."),
    ("Missed scheduling",
     "The Mac stopped talking to the board for a moment (sleep, heavy load), so "
     "the board switched the heater off by itself. Press Restart firmware."),
]


class Bench:
    def __init__(self):
        self.stopping = False
        self.proc = None
        self.proc_lock = threading.Lock()
        self.port = None
        self.port_missing_since = None
        self.other_usb = []
        self.fatal = None
        self.client = KlippyClient(self)
        self.log_lock = threading.Lock()
        self.logs = collections.deque(maxlen=1000)
        self.log_id = 0
        self.history = collections.deque(maxlen=900)
        self.busy = None
        self.adc_capture = None
        self.adc_lock = threading.Lock()
        self.last_auto_retry = 0.0
        self.last_cmd_error = None

    # -- logging -----------------------------------------------------------
    def log(self, kind, text):
        text = str(text).rstrip()
        if not text:
            return
        with self.log_lock:
            self.log_id += 1
            self.logs.append({"id": self.log_id, "ts": time.time(),
                              "kind": kind, "text": text})
        if kind in ("err", "info"):
            print("[%s] %s" % (kind, text), flush=True)

    def on_gcode_output(self, text):
        text = (text or "").strip()
        if not text:
            return
        capture = self.adc_capture
        m = re.search(r'ADC object "extruder" has value ([0-9.]+)', text)
        if m and capture is not None:
            capture.append(float(m.group(1)))
            return
        if text.startswith("!!"):
            self.last_cmd_error = text[2:].strip()
            self.log("err", text[2:].strip())
        else:
            self.log("resp", text[2:].strip() if text.startswith("//") else text)

    # -- Klipper process ---------------------------------------------------
    def klippy_alive(self):
        proc = self.proc
        return proc is not None and proc.poll() is None

    def start_klippy(self, port):
        ensure_chelper(self.log)
        os.makedirs(LOG_DIR, exist_ok=True)
        with open(MCU_CFG, "w", encoding="utf-8") as f:
            f.write("# Written by the bench at start-up. Do not edit.\n"
                    "[mcu]\nserial: %s\nrestart_method: command\n" % port)
        try:
            os.unlink(UDS)
        except OSError:
            pass
        out = open(os.path.join(LOG_DIR, "klippy-console.log"), "ab")
        klippy = os.environ.get("BENCH_TEST_KLIPPY", KLIPPY_PY)   # self-test only
        cmd = [sys.executable, klippy, PRINTER_CFG, "-a", UDS,
               "-l", os.path.join(LOG_DIR, "klippy.log")]
        self.proc = subprocess.Popen(cmd, cwd=BASE, stdout=out,
                                     stderr=subprocess.STDOUT)
        self.log("info", "Board found on %s. Starting Klipper..." % port)

    def stop_klippy(self):
        with self.proc_lock:
            proc, self.proc = self.proc, None
        if proc is None or proc.poll() is not None:
            return
        proc.terminate()
        try:
            proc.wait(timeout=4)
        except subprocess.TimeoutExpired:
            proc.kill()

    def supervise(self):
        while not self.stopping:
            try:
                self._supervise_once()
            except BenchError as e:
                if self.fatal != str(e):
                    self.fatal = str(e)
                    self.log("err", str(e))
            except Exception as e:           # keep the bench alive
                self.log("err", "Bench error: %r" % (e,))
            time.sleep(1.0)

    def _supervise_once(self):
        ports, self.other_usb = find_boards()
        now = time.time()
        if ports:
            self.port_missing_since = None
            if self.port not in ports:
                if self.klippy_alive():
                    self.stop_klippy()
                self.port = ports[0]
            if not self.klippy_alive():
                self.fatal = None
                self.start_klippy(self.port)
        elif self.port is not None:
            if self.port_missing_since is None:
                self.port_missing_since = now
            elif now - self.port_missing_since > PORT_GONE_GRACE:
                self.log("info", "Board disconnected from USB.")
                self.stop_klippy()
                self.port = None
                self.port_missing_since = None
        # A start-up failure that fixes itself once the 24 V supply is on.
        c = self.client
        if (c.klippy_state == "error" and now - self.last_auto_retry > 8.0
                and ("tmc uart" in c.klippy_message
                     or "Unable to connect" in c.klippy_message)):
            self.last_auto_retry = now
            try:
                c.request("gcode/firmware_restart")
            except BenchError:
                pass

    def sample_history(self):
        while not self.stopping:
            time.sleep(1.0)
            if self.client.klippy_state != "ready":
                continue
            ext = self.client.snapshot().get("extruder") or {}
            if ext.get("temperature") is None:
                continue
            self.history.append([round(time.time(), 2),
                                 round(ext.get("temperature", 0.0), 2),
                                 round(ext.get("target", 0.0), 1),
                                 round(ext.get("power", 0.0), 3)])

    # -- state for the page ------------------------------------------------
    def stage(self):
        c = self.client
        if self.fatal:
            return "klippy_error", self.fatal
        if self.port is None:
            if self.other_usb:
                names = ", ".join("%s (%s)" % (d, n) for d, n in self.other_usb)
                return "no_board", (
                    "A USB device is connected but it is not running Klipper: %s.\n"
                    "If this is the SKR Mini E3, it still has its factory "
                    "firmware and needs firmware.bin flashed from the SD card."
                    % names)
            return "no_board", (
                "No board on USB. Switch on the 24 V supply and plug in the "
                "Micro-USB cable. The page connects by itself.")
        if not c.connected or c.klippy_state in ("disconnected", "unknown"):
            return "starting", "Starting Klipper..."
        st, msg = c.klippy_state, (c.klippy_message or "").strip()
        if st == "ready":
            return "ready", ""
        if st == "startup":
            return "starting", "Klipper is connecting to the board..."
        hint = next((h for key, h in HINTS if key.lower() in msg.lower()), None)
        text = (hint + "\n\nKlipper says: " + msg) if hint else msg
        return ("shutdown" if st == "shutdown" else "klippy_error"), text

    def config_summary(self):
        s = self.client.settings or {}
        ext = s.get("extruder") or {}
        tmc = s.get("tmc2209 extruder") or {}

        def num(v, default=None):
            try:
                return float(v)
            except (TypeError, ValueError):
                return default

        gear = ext.get("gear_ratio")
        if isinstance(gear, list) and gear and isinstance(gear[0], list):
            gear = ", ".join("%g:%g" % (a, b) for a, b in gear)
        else:
            gear = cfg_get("extruder", "gear_ratio", "")
        saved_pid = cfg_saved_pid()
        dir_pin = cfg_get("extruder", "dir_pin", "") or ""
        cal = load_bench_state().get("sensor_cal")
        return {
            "sensor_type": ext.get("sensor_type") or cfg_get("extruder", "sensor_type"),
            "pullup": num(ext.get("pullup_resistor"),
                          num(cfg_get("extruder", "pullup_resistor"), NOMINAL_PULLUP)),
            "max_temp": num(ext.get("max_temp"), num(cfg_get("extruder", "max_temp"), 350.0)),
            "min_extrude_temp": num(ext.get("min_extrude_temp"),
                                    num(cfg_get("extruder", "min_extrude_temp"), 170.0)),
            "rotation_distance": num(ext.get("rotation_distance"),
                                     num(cfg_get("extruder", "rotation_distance"), 1.0)),
            "gear_ratio": gear,
            "run_current": num(tmc.get("run_current"),
                               num(cfg_get("tmc2209 extruder", "run_current"), 0.6)),
            "pid": {"kp": num(ext.get("pid_kp"), num(cfg_get("extruder", "pid_Kp"))),
                    "ki": num(ext.get("pid_ki"), num(cfg_get("extruder", "pid_Ki"))),
                    "kd": num(ext.get("pid_kd"), num(cfg_get("extruder", "pid_Kd")))},
            "max_e_velocity": num(ext.get("max_extrude_only_velocity"),
                                  num(cfg_get("extruder", "max_extrude_only_velocity"), 50.0)),
            "pid_tuned": saved_pid is not None,
            "sensor_calibrated": bool(cal),
            "sensor_cal": cal,
            "dir_inverted": dir_pin.startswith("!"),
        }

    def state(self, since=0.0, log_since=0):
        stage, message = self.stage()
        status = self.client.snapshot() if stage == "ready" else {}
        ext = status.get("extruder") or {}
        f0 = (status.get("heater_fan hotend_fan0") or {}).get("speed", 0.0) or 0.0
        f1 = (status.get("heater_fan hotend_fan1") or {}).get("speed", 0.0) or 0.0
        with self.log_lock:
            logs = [e for e in self.logs if e["id"] > log_since]
        return {
            "now": time.time(),
            "bench": {"stage": stage, "message": message, "port": self.port,
                      "klippy_state": self.client.klippy_state,
                      "klippy_message": self.client.klippy_message},
            "temp": ext.get("temperature"),
            "target": ext.get("target", 0.0) or 0.0,
            "power": ext.get("power", 0.0) or 0.0,
            "can_extrude": bool(ext.get("can_extrude", False)),
            "fans": {"hotend": max(f0, f1),
                     "aux": (status.get("fan") or {}).get("speed", 0.0) or 0.0},
            "config": self.config_summary(),
            "filament": self.filament_state(status),
            "history": [p for p in list(self.history) if p[0] > since],
            "log": logs,
            "busy": self.busy,
        }

    # -- actions -----------------------------------------------------------
    def require_ready(self):
        stage, message = self.stage()
        if stage != "ready":
            raise BenchError("Klipper is not ready: " + (message.split("\n")[0]
                                                         or stage))
        if self.busy:
            raise BenchError("Busy: " + self.busy)

    def gcode(self, script, wait=1.5, log=True):
        """Run G-code. Errors that show up within `wait` seconds are raised."""
        if log:
            self.log("cmd", script.replace("\n", " | "))
        result, error, timed_out = self.client.call(
            "gcode/script", {"script": script}, timeout=wait)
        if error:
            raise BenchError(error)
        return not timed_out

    def set_temp(self, target):
        self.require_ready()
        target = float(target)
        limit = self.config_summary()["max_temp"] - 10.0
        if target < 0 or target > limit:
            raise BenchError("Target must be between 0 and %.0f C." % limit)
        self.gcode("M104 S%.1f" % target)

    def extrude(self, mm, speed):
        self.require_ready()
        mm, speed = float(mm), float(speed)
        cfg = self.config_summary()
        ext = self.client.snapshot().get("extruder") or {}
        if not ext.get("can_extrude"):
            raise BenchError("Hotend is too cold to push filament. Heat above "
                             "%.0f C first." % cfg["min_extrude_temp"])
        if mm == 0 or abs(mm) > 250:
            raise BenchError("Length must be between 0 and 250 mm.")
        if speed <= 0 or speed > cfg["max_e_velocity"]:
            raise BenchError("Speed must be between 0 and %.0f mm/s."
                             % cfg["max_e_velocity"])
        self.gcode("M83\nG1 E%.3f F%.1f" % (mm, speed * 60.0))

    def motor_test(self, mm, speed):
        self.require_ready()
        mm, speed = float(mm), float(speed)
        if mm == 0 or abs(mm) > 50:
            raise BenchError("Motor test length must be between 0 and 50 mm.")
        if speed <= 0 or speed > 25:
            raise BenchError("Motor test speed must be between 0 and 25 mm/s.")
        self.gcode("FORCE_MOVE STEPPER=extruder DISTANCE=%.3f VELOCITY=%.2f "
                   "ACCEL=500" % (mm, speed))

    def set_fan(self, speed):
        self.require_ready()
        speed = min(1.0, max(0.0, float(speed)))
        self.gcode("M106 S%d" % round(speed * 255))

    def estop(self):
        self.log("err", "EMERGENCY STOP pressed.")
        if not self.client.connected:
            # Klipper is not running, so the board has already switched the
            # heater off by itself (it does that when the host goes quiet).
            return {"ok": True, "message": "Klipper is not running; the board "
                    "keeps the heater off on its own."}
        self.client.request("emergency_stop")

    def restart(self, firmware=True):
        self.fatal = None
        if not self.client.connected:
            self.stop_klippy()          # the supervisor starts it again
            return
        self.log("cmd", "FIRMWARE_RESTART" if firmware else "RESTART")
        self.client.request("gcode/firmware_restart" if firmware
                            else "gcode/restart")

    def pid_tune(self, target):
        self.require_ready()
        target = float(target)
        limit = self.config_summary()["max_temp"] - 30.0
        if target < 150 or target > limit:
            raise BenchError("PID tune target must be between 150 and %.0f C."
                             % limit)
        self.busy = ("PID tuning at %.0f C. Takes 2-3 minutes. Keep the "
                     "heatsink fan running and do not touch the hotend." % target)
        threading.Thread(target=self._pid_worker, args=(target,),
                         daemon=True).start()

    def _pid_worker(self, target):
        try:
            self.log("cmd", "PID_CALIBRATE HEATER=extruder TARGET=%.0f" % target)
            _res, error, timed_out = self.client.call(
                "gcode/script",
                {"script": "PID_CALIBRATE HEATER=extruder TARGET=%.0f" % target},
                timeout=900)
            if error or timed_out:
                self.log("err", "PID tune did not finish: %s"
                         % (error or "timed out"))
                return
            self.log("info", "PID tune finished. Saving and restarting Klipper...")
            self.client.call("gcode/script", {"script": "SAVE_CONFIG"}, timeout=15)
        except BenchError as e:
            self.log("err", str(e))
        finally:
            self.busy = None

    # -- temperature sensor --------------------------------------------------
    def read_adc(self, samples=8):
        with self.adc_lock:
            values = []
            self.adc_capture = values
            try:
                for _ in range(samples):
                    self.gcode("QUERY_ADC NAME=extruder", wait=3.0, log=False)
                    time.sleep(0.34)       # Klipper refreshes it every 0.3 s
            finally:
                time.sleep(0.05)
                self.adc_capture = None
        if len(values) < 3:
            raise BenchError("Could not read the sensor input (no data from "
                             "Klipper).")
        values.sort()
        trimmed = values[1:-1] if len(values) >= 5 else values
        return sum(trimmed) / len(trimmed)

    def sensor_check(self):
        self.require_ready()
        pullup = self.config_summary()["pullup"]
        v = self.read_adc()
        out = {"ok": True, "adc": round(v, 6), "pullup": pullup,
               "resistance": None, "temp_c": None}
        if v >= 0.985:
            out.update(verdict="open", message=(
                "Open circuit: nothing is connected to TH0, or a wire is "
                "broken. Plug the white PT1000 cable into TH0."))
            return out
        r = pullup * v / (1.0 - v)
        out["resistance"] = round(r, 1)
        if r < 300:
            out.update(verdict="short", message=(
                "Short circuit (%.0f ohm). The two sensor wires are touching, "
                "or this is not a PT1000." % r))
        elif 800 <= r <= 2500:
            t = pt1000_temp(r)
            out["temp_c"] = round(t, 2)
            out.update(verdict="pt1000_ok", message=(
                "PT1000 detected: %.1f ohm, which is %.1f C. With the hotend "
                "cold this should match your room temperature. If it is off by "
                "more than about 1 C, calibrate below." % (r, t)))
        elif 20000 <= r <= 400000:
            out.update(verdict="ntc_100k", message=(
                "%.0f kilo-ohm: this looks like a 100k NTC thermistor, not a "
                "PT1000. The Rapido X ships with a PT1000; if yours really has "
                "an NTC the sensor_type in config/printer.cfg must be changed "
                "before heating." % (r / 1000.0)))
        else:
            out.update(verdict="unknown", message=(
                "%.0f ohm does not match a PT1000 at any sensible temperature "
                "(a PT1000 is about 1080-1120 ohm at room temperature). Check "
                "the wiring before heating." % r))
        return out

    def calibrate_sensor(self, method, ambient_c=None, ohms=None):
        self.require_ready()
        ext = self.client.snapshot().get("extruder") or {}
        old_pullup = self.config_summary()["pullup"]
        drift_note = ""
        if method == "ambient":
            if ambient_c is None:
                raise BenchError("Enter the room temperature.")
            ambient_c = float(ambient_c)
            if not 5.0 <= ambient_c <= 45.0:
                raise BenchError("Room temperature must be between 5 and 45 C.")
            if (ext.get("target") or 0) > 0:
                raise BenchError("Switch the heater off first. The hotend must "
                                 "be at room temperature for this method.")
            # Never block on wobble: a PT1000 on this board jitters by about
            # +/-0.5 C from sensor noise alone. Only note a real one-way trend.
            recent = [p[1] for p in list(self.history)[-60:]]
            if len(recent) >= 30:
                third = len(recent) // 3
                trend = (sum(recent[-third:]) - sum(recent[:third])) / third
                if abs(trend) > 1.0:
                    drift_note = (" Note: the reading moved %+.1f C over the "
                                  "last minute, so the hotend may not have "
                                  "settled; repeat the calibration later if "
                                  "you want to be sure." % trend)
            if abs((ext.get("temperature") or ambient_c) - ambient_c) > 8:
                raise BenchError(
                    "The sensor reads %.1f C but you entered %.1f C. That is "
                    "too far apart for a pull-up calibration: either the "
                    "hotend is still warm or the sensor/wiring is wrong. Run "
                    "Check sensor." % (ext.get("temperature"), ambient_c))
            r_true = pt1000_resistance(ambient_c)
            ref = "room temperature %.1f C" % ambient_c
        elif method == "resistor":
            if ohms is None:
                raise BenchError("Enter the resistor value in ohms.")
            r_true = float(ohms)
            if not 900.0 <= r_true <= 2500.0:
                raise BenchError("Use a reference resistor between 900 and "
                                 "2500 ohm (2000 ohm is ideal).")
            ref = "reference resistor %.1f ohm" % r_true
        else:
            raise BenchError("Unknown calibration method.")
        v = self.read_adc(samples=30)
        if v >= 0.985 or v <= 0.01:
            raise BenchError("The sensor input reads open or shorted. Check "
                             "what is plugged into TH0.")
        new_pullup = r_true * (1.0 - v) / v
        before_c = pt1000_temp(old_pullup * v / (1.0 - v))
        after_c = pt1000_temp(r_true)
        if abs(new_pullup - NOMINAL_PULLUP) > NOMINAL_PULLUP * 0.03:
            raise BenchError(
                "That would make the on-board resistor %.0f ohm, more than 3 %% "
                "away from its nominal 4700 ohm (these resistors are 1 %% parts "
                "or better). So this is not a tolerance problem: the value you "
                "entered does not match what is plugged into TH0, which reads "
                "%.1f C with the nominal resistor. Check the thermometer or "
                "resistor value, and that the hotend is really at room "
                "temperature. Nothing was changed."
                % (new_pullup, pt1000_temp(NOMINAL_PULLUP * v / (1.0 - v))))
        cfg_set("extruder", "pullup_resistor", "%.1f" % new_pullup)
        st = load_bench_state()
        st["sensor_cal"] = {"when": time.strftime("%Y-%m-%d %H:%M"),
                            "method": method, "reference": ref,
                            "pullup": round(new_pullup, 1),
                            "correction_c": round(after_c - before_c, 2)}
        save_bench_state(st)
        msg = ("Calibrated against %s. On-board resistor: %.1f ohm (was %.1f). "
               "Reading corrected from %.2f C to %.2f C. Klipper is restarting "
               "with the new value." % (ref, new_pullup, old_pullup, before_c,
                                        after_c))
        msg += drift_note
        self.log("info", msg)
        self.client.request("gcode/restart")
        return {"ok": True, "old_pullup": round(old_pullup, 1),
                "new_pullup": round(new_pullup, 1),
                "before_c": round(before_c, 2), "after_c": round(after_c, 2),
                "message": msg}

    # -- extruder ------------------------------------------------------------
    def calibrate_esteps(self, requested, measured):
        self.require_ready()
        requested, measured = float(requested), float(measured)
        if requested <= 0 or not 0.5 * requested <= measured <= 1.5 * requested:
            raise BenchError("Measured length must be within 50 % of the "
                             "requested length. Check the numbers.")
        old = float(cfg_get("extruder", "rotation_distance", "1.0"))
        new = old * measured / requested
        cfg_set("extruder", "rotation_distance", "%.5f" % new)
        msg = ("rotation_distance changed from %.5f to %.5f (%+.1f %%). Klipper "
               "is restarting." % (old, new, (new / old - 1.0) * 100.0))
        self.log("info", msg)
        self.client.request("gcode/restart")
        return {"ok": True, "old": round(old, 5), "new": round(new, 5),
                "message": msg}

    def filament_state(self, status):
        pin = cfg_get(FILAMENT_SENSOR, "switch_pin")
        fs = status.get(FILAMENT_SENSOR) or {}
        detected = fs.get("filament_detected")
        return {"configured": bool(pin),
                "detected": detected if isinstance(detected, bool) else None,
                "inverted": bool(pin) and "!" in pin}

    def flip_filament_sensor(self):
        self.require_ready()
        pin = cfg_get(FILAMENT_SENSOR, "switch_pin")
        if not pin:
            raise BenchError("The filament sensor is not set up in printer.cfg.")
        pull = "".join(ch for ch in pin if ch in "^~")
        bare = pin.replace("^", "").replace("~", "").replace("!", "").strip()
        new = pull + ("" if "!" in pin else "!") + bare
        cfg_set(FILAMENT_SENSOR, "switch_pin", new)
        msg = ("Filament sensor reading flipped (switch_pin: %s). Klipper is "
               "restarting." % new)
        self.log("info", msg)
        self.client.request("gcode/restart")
        return {"ok": True, "message": msg}

    def flip_dir(self):
        self.require_ready()
        pin = cfg_get("extruder", "dir_pin")
        if not pin:
            raise BenchError("dir_pin not found in printer.cfg")
        new = pin[1:] if pin.startswith("!") else "!" + pin
        cfg_set("extruder", "dir_pin", new)
        msg = "Extruder direction reversed (dir_pin: %s). Klipper is restarting." % new
        self.log("info", msg)
        self.client.request("gcode/restart")
        return {"ok": True, "message": msg}

    # -- shutdown ------------------------------------------------------------
    def shutdown(self):
        if self.stopping:
            return
        self.stopping = True
        try:
            if self.client.klippy_state == "ready":
                self.client.call("gcode/script", {"script": "TURN_OFF_HEATERS"},
                                 timeout=1.5)
        except BenchError:
            pass
        self.stop_klippy()


# ---------------------------------------------------------------------------
# HTTP
# ---------------------------------------------------------------------------
def make_handler(bench):
    routes = {
        "/api/temp": lambda b: bench.set_temp(b.get("target", 0)),
        "/api/extrude": lambda b: bench.extrude(b.get("mm", 0), b.get("speed", 5)),
        "/api/motor_test": lambda b: bench.motor_test(b.get("mm", 0), b.get("speed", 5)),
        "/api/fan": lambda b: bench.set_fan(b.get("speed", 0)),
        "/api/gcode": lambda b: bench.gcode(str(b.get("script", "")).strip() or "M105"),
        "/api/estop": lambda b: bench.estop(),
        "/api/restart": lambda b: bench.restart(bool(b.get("firmware", True))),
        "/api/pid_tune": lambda b: bench.pid_tune(b.get("target", 220)),
        "/api/sensor_check": lambda b: bench.sensor_check(),
        "/api/calibrate_sensor": lambda b: bench.calibrate_sensor(
            b.get("method"), b.get("ambient_c"), b.get("ohms")),
        "/api/calibrate_esteps": lambda b: bench.calibrate_esteps(
            b.get("requested", 100), b.get("measured", 0)),
        "/api/flip_dir": lambda b: bench.flip_dir(),
        "/api/flip_filament_sensor": lambda b: bench.flip_filament_sensor(),
    }

    class Handler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, *args):
            pass

        def _send(self, code, body, ctype="application/json"):
            if not isinstance(body, bytes):
                body = json.dumps(body).encode()
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            path, _, query = self.path.partition("?")
            if path == "/api/state":
                q = dict(p.split("=", 1) for p in query.split("&") if "=" in p)
                try:
                    since = float(q.get("since", 0) or 0)
                    log_since = int(float(q.get("log_since", 0) or 0))
                except ValueError:
                    since, log_since = 0.0, 0
                return self._send(200, bench.state(since, log_since))
            if path in ("/", "/index.html"):
                try:
                    with open(os.path.join(STATIC_DIR, "index.html"), "rb") as f:
                        return self._send(200, f.read(), "text/html; charset=utf-8")
                except OSError:
                    return self._send(500, b"index.html is missing", "text/plain")
            # Images and fonts used by the page, by plain file name only.
            m = re.fullmatch(r"/static/([A-Za-z0-9_-]+\.(webp|svg|woff2|png|jpg))", path)
            if m:
                ctype = {"webp": "image/webp", "svg": "image/svg+xml",
                         "woff2": "font/woff2", "png": "image/png",
                         "jpg": "image/jpeg"}[m.group(2)]
                try:
                    with open(os.path.join(STATIC_DIR, m.group(1)), "rb") as f:
                        return self._send(200, f.read(), ctype)
                except OSError:
                    pass
            self._send(404, {"ok": False, "error": "not found"})

        def do_POST(self):
            path = self.path.partition("?")[0]
            length = int(self.headers.get("Content-Length") or 0)
            raw = self.rfile.read(length) if length else b""
            # Only this page may send commands (blocks other websites).
            origin = self.headers.get("Origin")
            if origin and origin.split("//")[-1].split(":")[0] not in (
                    "localhost", "127.0.0.1"):
                return self._send(403, {"ok": False, "error": "forbidden"})
            handler = routes.get(path)
            if handler is None:
                return self._send(404, {"ok": False, "error": "not found"})
            try:
                body = json.loads(raw.decode() or "{}")
                if not isinstance(body, dict):
                    body = {}
                result = handler(body)
                if not isinstance(result, dict):
                    result = {"ok": True}
                self._send(200, result)
            except BenchError as e:
                self._send(200, {"ok": False, "error": str(e)})
            except (TypeError, ValueError) as e:
                self._send(200, {"ok": False, "error": "Bad value: %s" % e})
            except Exception as e:
                bench.log("err", "Bench error: %r" % (e,))
                self._send(200, {"ok": False, "error": "Bench error: %r" % (e,)})

    return Handler


def main():
    ap = argparse.ArgumentParser(description="Hotend test bench")
    ap.add_argument("--port", type=int, default=int(os.environ.get("BENCH_PORT", 8123)))
    ap.add_argument("--no-browser", action="store_true")
    args = ap.parse_args()

    bench = Bench()
    httpd = ThreadingHTTPServer(("127.0.0.1", args.port), make_handler(bench))
    httpd.daemon_threads = True

    def stop(*_):
        threading.Thread(target=httpd.shutdown, daemon=True).start()

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    for target in (bench.supervise, bench.client.run, bench.sample_history):
        threading.Thread(target=target, daemon=True).start()

    url = "http://localhost:%d/" % args.port
    print("\n  Hotend test bench is running:  %s\n  Close this window (or press "
          "Ctrl-C) to stop it. The heater is switched off on exit.\n" % url,
          flush=True)
    if not args.no_browser:
        threading.Timer(0.6, lambda: webbrowser.open(url)).start()
    try:
        httpd.serve_forever()
    finally:
        print("Stopping: heater off, closing Klipper...", flush=True)
        bench.shutdown()
        httpd.server_close()


if __name__ == "__main__":
    main()
