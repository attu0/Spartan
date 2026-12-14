import atexit
import threading
import time
import base64
import datetime
import json
import math
import os
import re
import socket
import tempfile
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import psutil

from arduino.app_utils import App
from arduino.app_bricks.web_ui import WebUI
from arduino.app_bricks.dbstorage_tsstore import TimeSeriesStore

from waypoint_nav import compute_waypoint_cmd, validate_mission_settings, validate_waypoints
from route_store import RouteStore

# Optional heavy modules: if they fail to import, the rover/arm/IMU/GPS still run.
try:
    from leaf_model import classify
except Exception as _e:
    classify = None
    print(f"leaf_model unavailable: {_e!r}", flush=True)

try:
    from vision_detector import VisionController
except Exception as _e:
    VisionController = None
    print(f"vision_detector unavailable: {_e!r}", flush=True)

try:
    import numpy as np
except Exception:
    np = None

try:
    import cv2
except Exception:
    cv2 = None

# USB serial to the Arduino Mega rover controller (optional: rover just won't move without it)
try:
    import serial
    from serial.tools import list_ports
except Exception:
    serial = None
    list_ports = None

# Bridge talks to the sketch on the MCU. If it is missing or the sketch does not
# provide these functions yet, calls are logged and skipped instead of crashing.
try:
    from arduino.app_utils import Bridge
except Exception:
    Bridge = None

def _init_tsstore():
    host = os.environ.get("INFLUXDB_HOST", "dbstorage-influx")
    port = int(os.environ.get("INFLUXDB_PORT", "8086"))
    try:
        socket.getaddrinfo(host, port)
        return TimeSeriesStore()
    except Exception:
        print(f"TimeSeriesStore skipped ({host}:{port} not configured)", flush=True)
        return None


web_ui = WebUI()
db = _init_tsstore()
route_store = RouteStore(os.path.join(os.path.dirname(os.path.abspath(__file__)), "routes.json"))

# --- CONTROL PANEL DEFAULTS (auto-updated by Save to Code) ---
WATCHDOG_S = 0.5          # stop rover/arm if no command for this long
MEGA_PORT = os.environ.get("MEGA_PORT", "")          # e.g. /dev/ttyACM0 ; empty = auto-detect
MEGA_BAUD = int(os.environ.get("MEGA_BAUD", "115200"))
FWD_PWM = 100
REV_PWM = 100
LEFT_PWM = 70
RIGHT_PWM = 70
ARM_DEADBAND = 0.15
ARM_SPEED_SPS = 50
PATROL_SPEED = 0.60
PATROL_FWD_S = 2.5
PATROL_TURN_S = 1.2
PATROL_PAUSE_S = 0.6
ARM_SWEEP_S = 1.4
ARM_DIP_S = 1.2
ARM_HOLD_S = 0.6
# --- END CONTROL PANEL DEFAULTS ---
FEED_PORT = int(os.environ.get("FEED_PORT", "8081"))
DETECT_PORT = int(os.environ.get("DETECT_PORT", "8082"))

DEFAULT_CONFIG = {
    "fwdPwm": FWD_PWM,
    "revPwm": REV_PWM,
    "leftPwm": LEFT_PWM,
    "rightPwm": RIGHT_PWM,
    "joyDeadzone": 0.15,
    "armDeadband": ARM_DEADBAND,
    "armSpeedSps": ARM_SPEED_SPS,
    "watchdogS": WATCHDOG_S,
    "patrolSpeed": PATROL_SPEED,
    "patrolFwdS": PATROL_FWD_S,
    "patrolTurnS": PATROL_TURN_S,
    "patrolPauseS": PATROL_PAUSE_S,
    "armSweepS": ARM_SWEEP_S,
    "armDipS": ARM_DIP_S,
    "armHoldS": ARM_HOLD_S,
    "relayPulseMs": 1000,
    "buzzerBeepMs": 300,
    "toastDurationMs": 3200,
    "theme": "light",
    "simDefault": False,
}
config = dict(DEFAULT_CONFIG)

state = {
    "linear": 0.0,        # -1..1, + forward
    "angular": 0.0,       # -1..1, + left
    "last_cmd": 0.0,
    "arm_dir": [0, 0, 0], # open-loop direction (-1, 0, 1): base (X), shoulder (Z+A), end_effector (Y)
    "arm_mcu_sent": [0, 0, 0],
    "arm_mcu_ts": 0.0,
    "last_arm_cmd": 0.0,
    "rover_auto": False,
    "arm_auto": False,
    "face_track": False,
    "person_follow": False,
    "plant_spray": False,
    "rover_auto_token": 0,
    "arm_auto_token": 0,
    "face_track_token": 0,
    "person_follow_token": 0,
    "plant_spray_token": 0,
    "timed_drive_active": False,
    "timed_drive_token": 0,
    "timed_left": 0.0,
    "timed_right": 0.0,
    "waypoint_active": False,
    "waypoint_token": 0,
    "waypoint_list": [],
    "waypoint_idx": 0,
    "relay": False,
    "buzzer": False,
}
lock = threading.Lock()


def _build_rover_auto_steps():
    spd = config["patrolSpeed"]
    fwd = config["patrolFwdS"]
    turn = config["patrolTurnS"]
    pause = config["patrolPauseS"]
    return [
        {"dir": "FORWARD",  "linear": spd,  "angular": 0.0,  "duration": fwd,   "label": "Patrol: Forward"},
        {"dir": "STOP",     "linear": 0.0,  "angular": 0.0,  "duration": pause, "label": "Patrol: Pause"},
        {"dir": "RIGHT",    "linear": 0.0,  "angular": -spd, "duration": turn,  "label": "Patrol: Turn Right"},
        {"dir": "STOP",     "linear": 0.0,  "angular": 0.0,  "duration": pause, "label": "Patrol: Pause"},
        {"dir": "FORWARD",  "linear": spd,  "angular": 0.0,  "duration": fwd,   "label": "Patrol: Forward"},
        {"dir": "STOP",     "linear": 0.0,  "angular": 0.0,  "duration": pause, "label": "Patrol: Pause"},
        {"dir": "LEFT",     "linear": 0.0,  "angular": spd,  "duration": turn,  "label": "Patrol: Turn Left"},
        {"dir": "STOP",     "linear": 0.0,  "angular": 0.0,  "duration": pause, "label": "Patrol: Pause"},
    ]


def _build_arm_auto_steps():
    sweep = config["armSweepS"]
    dip = config["armDipS"]
    hold = config["armHoldS"]
    return [
        {"base": 0.6,  "shoulder": 0.4,  "endEffector": 0.5,  "duration": sweep, "label": "Sweep Right"},
        {"base": 0.0,  "shoulder": -0.5, "endEffector": -0.6, "duration": dip,   "label": "Dip & Scan"},
        {"base": 0.0,  "shoulder": 0.0,  "endEffector": 0.0,  "duration": hold,  "label": "Hold Frame"},
        {"base": -0.6, "shoulder": 0.5,  "endEffector": 0.6,  "duration": sweep, "label": "Sweep Left"},
        {"base": 0.0,  "shoulder": -0.4, "endEffector": -0.5, "duration": dip,   "label": "Dip & Scan"},
        {"base": 0.0,  "shoulder": 0.0,  "endEffector": 0.0,  "duration": hold,  "label": "Hold Frame"},
    ]

# Latest sensor data pushed up from the MCU sketch (Bridge.notify -> Bridge.provide below)
IMU_STALE_S = 2.0         # IMU is ~16 Hz, so 2 s of silence means it is gone
IMU_MIN_PUSH_S = 0.045    # push immediately on arrival (capped at ~22 Hz)
GPS_STALE_S = 3.0         # GPS is 1 Hz
IMU_PHASE_NAMES = {
    0: "boot",
    1: "gyro_cal",
    2: "mag_cal",
    3: "settling",
    4: "ready",
    5: "fault",
}
imu = {"yaw": 0.0, "roll": 0.0, "pitch": 0.0, "ts": 0.0, "last_push": 0.0}
imu_diag = {
    "mpu_ok": False,
    "mag_addr": "none",
    "recoveries": 0,
    "mag_radius": 0.0,
    "calibrating": False,
    "phase": "boot",
    "cal_rem_ms": 0,
    "mission_ready": False,
    "ts": 0.0,
}
gps = {"lat": 0.0, "lon": 0.0, "sats": 0, "valid": False, "chars": 0, "ts": 0.0}
sensor_lock = threading.Lock()


# ---------------- MCU helpers ----------------
def mcu(fn, *args):
    """Call a function provided by the sketch (Bridge.provide on the MCU side)."""
    if Bridge is None:
        return
    try:
        Bridge.call(fn, *args)
    except Exception as e:
        log(f"MCU '{fn}' failed: {e}")


def log(msg):
    print(msg, flush=True)
    try:
        web_ui.send_message("log", msg)
    except Exception:
        pass


def _dir_from_val(val, deadband=0.15):
    if val > deadband:
        return 1
    if val < -deadband:
        return -1
    return 0


def wheel_pwms(linear, angular):
    """Differential drive mix -> (left_pwm, right_pwm) in -255..255 using per-direction PWM."""
    lin = max(-1.0, min(1.0, float(linear)))
    ang = max(-1.0, min(1.0, float(angular)))
    lin_pwm = lin * (config["fwdPwm"] if lin >= 0 else config["revPwm"])
    ang_pwm = ang * (config["leftPwm"] if ang >= 0 else config["rightPwm"])
    left = max(-255, min(255, int(round(lin_pwm - ang_pwm))))
    right = max(-255, min(255, int(round(lin_pwm + ang_pwm))))
    return left, right


class MegaLink:
    """USB-serial link to the Arduino Mega rover controller (mega_code firmware).

    Sends the firmware's text commands ("o <left_pwm> <right_pwm>", "s") at
    115200 baud. Finds the Mega automatically, reconnects if the USB cable or
    hub is unplugged, and re-sends the last drive command every KEEPALIVE_S
    while moving so the firmware's MOTOR_CMD_TIMEOUT_MS never trips mid-move.
    """
    BOOT_WAIT_S = 2.5     # the Mega resets when the port opens; ignore commands until it is up
    KEEPALIVE_S = 0.2
    STOP_CMD = "s"

    def __init__(self):
        self.ser = None
        self.ready_at = 0.0
        self.last_cmd = self.STOP_CMD
        self.last_sent = 0.0
        self.io_lock = threading.Lock()
        threading.Thread(target=self._run, daemon=True).start()

    @property
    def connected(self):
        return self.ser is not None

    @staticmethod
    def _find_port():
        if MEGA_PORT:
            return MEGA_PORT
        if list_ports is None:
            return None
        ports = list(list_ports.comports())
        for p in ports:                       # genuine Mega 2560 (Arduino VID)
            if p.vid == 0x2341 and p.pid in (0x0042, 0x0010, 0x0242, 0x0043):
                return p.device
        for p in ports:                       # clones: CH340 / FTDI
            if p.vid in (0x1A86, 0x0403):
                return p.device
        for p in ports:                       # any other USB-serial device
            if "ttyACM" in p.device or "ttyUSB" in p.device:
                return p.device
        return None

    def _drop(self, why):
        with self.io_lock:
            ser, self.ser = self.ser, None
            self.last_cmd = self.STOP_CMD     # never resume an old drive command
        try:
            if ser:
                ser.close()
        except Exception:
            pass
        log(f"Mega link lost: {why}")

    def _run(self):
        while True:
            ser = self.ser
            if ser is None:
                if serial is None:
                    log("pyserial not installed - rover serial control disabled")
                    return
                port = self._find_port()
                if not port:
                    time.sleep(2.0)
                    continue
                try:
                    new = serial.Serial(port, MEGA_BAUD, timeout=0.1, write_timeout=0.5)
                except Exception as e:
                    log(f"Mega open failed on {port}: {e}")
                    time.sleep(2.0)
                    continue
                with self.io_lock:
                    self.ser = new
                    self.ready_at = time.time() + self.BOOT_WAIT_S
                    self.last_cmd = self.STOP_CMD
                log(f"Mega connected on {port} @ {MEGA_BAUD}")
                continue
            try:
                data = ser.read(256)          # drain replies so the buffer never fills
                if data and b"ERR" in data:
                    log(f"Mega: {data.decode(errors='ignore').strip()}")
                self._maybe_keepalive()
            except Exception as e:
                self._drop(e)

    def _write_locked(self, line, track_keepalive=True):
        if time.time() < self.ready_at:
            return None
        ser = self.ser
        if ser is None:
            return None
        try:
            ser.write((line + "\n").encode())
            if track_keepalive:
                self.last_sent = time.time()
            return None
        except Exception as e:
            return e

    def _write(self, line, track_keepalive=True):
        with self.io_lock:
            err = self._write_locked(line, track_keepalive=track_keepalive)
        if err is not None:
            self._drop(err)

    def _maybe_keepalive(self):
        with self.io_lock:
            if (self.last_cmd == self.STOP_CMD
                    or time.time() - self.last_sent < self.KEEPALIVE_S):
                return
            err = self._write_locked(self.last_cmd, track_keepalive=True)
        if err is not None:
            self._drop(err)

    def send(self, line):
        with self.io_lock:
            self.last_cmd = line
            err = self._write_locked(line, track_keepalive=True)
        if err is not None:
            self._drop(err)

    def send_once(self, line):
        """Send a one-shot serial command (e.g. relay/buzzer) without altering drive keepalive."""
        self._write(line, track_keepalive=False)


mega = MegaLink()


def drive_rover_pwm(left_pwm, right_pwm):
    """Send clamped differential PWM (-255..255) to the Mega (Motor 1 = left, Motor 2 = right)."""
    l = max(-255, min(255, int(round(left_pwm))))
    r = max(-255, min(255, int(round(right_pwm))))
    mega.send(MegaLink.STOP_CMD if (l == 0 and r == 0) else f"o {l} {r}")


def apply_drive():
    l, r = wheel_pwms(state["linear"], state["angular"])
    drive_rover_pwm(l, r)


def stop_motors():
    state["linear"] = state["angular"] = 0.0
    drive_rover_pwm(0, 0)


ARM_KEEPALIVE_S = 0.8


def stop_arm():
    state["arm_dir"] = [0, 0, 0]
    state["arm_mcu_sent"] = [0, 0, 0]
    state["arm_mcu_ts"] = 0.0
    mcu("stop_all")


def _apply_arm_dirs(dir_b, dir_s, dir_e):
    """Send open-loop arm joint directions (-1, 0, 1) to the MCU only on change or keepalive."""
    now = time.monotonic()
    prev = state["arm_mcu_sent"]
    if dir_b == 0 and dir_s == 0 and dir_e == 0:
        if any(prev):
            state["arm_mcu_sent"] = [0, 0, 0]
            state["arm_mcu_ts"] = now
            mcu("stop_all")
        return

    need_keepalive = (now - state["arm_mcu_ts"] >= ARM_KEEPALIVE_S)

    send_b = (dir_b != prev[0]) or (need_keepalive and dir_b != 0)
    send_s = (dir_s != prev[1]) or (need_keepalive and dir_s != 0)
    send_e = (dir_e != prev[2]) or (need_keepalive and dir_e != 0)

    state["arm_mcu_sent"] = [dir_b, dir_s, dir_e]
    if send_b or send_s or send_e:
        state["arm_mcu_ts"] = now

    if send_b:
        mcu("set_motor_x", dir_b) if dir_b != 0 else mcu("stop_motor_x")
    if send_s:
        mcu("set_joint_za", dir_s) if dir_s != 0 else mcu("stop_joint_za")
    if send_e:
        mcu("set_motor_y", dir_e) if dir_e != 0 else mcu("stop_motor_y")


def _send_ui_safe(event, payload):
    try:
        web_ui.send_message(event, payload)
    except Exception:
        pass


def _run_auto_sequence(flag_key, token_key, token, steps_or_fn, apply_step, refresh_ts, status_event):
    """Run a repeating autonomous step sequence until disabled or superseded by token."""
    idx = 0
    while True:
        with lock:
            if not state[flag_key] or state[token_key] != token:
                return
            steps = steps_or_fn() if callable(steps_or_fn) else steps_or_fn
            step = steps[idx % len(steps)]
            idx += 1
            payload = apply_step(step)
            refresh_ts()
        _send_ui_safe(status_event, payload)

        end_t = time.monotonic() + step["duration"]
        while time.monotonic() < end_t:
            time.sleep(min(0.1, max(0.0, end_t - time.monotonic())))
            with lock:
                if not state[flag_key] or state[token_key] != token:
                    return
                refresh_ts()


def _clamp_num(val, lo, hi, default, as_int=False):
    try:
        n = float(val)
        if not math.isfinite(n):
            return default
    except (TypeError, ValueError):
        return default
    n = max(lo, min(hi, n))
    return int(round(n)) if as_int else round(n, 3)


def _validate_and_clamp_config(data, base=None):
    """Return a validated config dictionary merged with `base` (or current `config`)."""
    src = data if isinstance(data, dict) else {}
    cur = dict(base if base is not None else config)
    return {
        "fwdPwm": _clamp_num(src.get("fwdPwm"), 0, 255, cur["fwdPwm"], as_int=True),
        "revPwm": _clamp_num(src.get("revPwm"), 0, 255, cur["revPwm"], as_int=True),
        "leftPwm": _clamp_num(src.get("leftPwm"), 0, 255, cur["leftPwm"], as_int=True),
        "rightPwm": _clamp_num(src.get("rightPwm"), 0, 255, cur["rightPwm"], as_int=True),
        "joyDeadzone": _clamp_num(src.get("joyDeadzone"), 0.05, 0.4, cur["joyDeadzone"]),
        "armDeadband": _clamp_num(src.get("armDeadband"), 0.05, 0.4, cur["armDeadband"]),
        "armSpeedSps": _clamp_num(src.get("armSpeedSps"), 10, 200, cur["armSpeedSps"], as_int=True),
        "watchdogS": _clamp_num(src.get("watchdogS"), 0.2, 3.0, cur["watchdogS"]),
        "patrolSpeed": _clamp_num(src.get("patrolSpeed"), 0.1, 1.0, cur["patrolSpeed"]),
        "patrolFwdS": _clamp_num(src.get("patrolFwdS"), 0.5, 10.0, cur["patrolFwdS"]),
        "patrolTurnS": _clamp_num(src.get("patrolTurnS"), 0.3, 5.0, cur["patrolTurnS"]),
        "patrolPauseS": _clamp_num(src.get("patrolPauseS"), 0.1, 5.0, cur["patrolPauseS"]),
        "armSweepS": _clamp_num(src.get("armSweepS"), 0.3, 5.0, cur["armSweepS"]),
        "armDipS": _clamp_num(src.get("armDipS"), 0.3, 5.0, cur["armDipS"]),
        "armHoldS": _clamp_num(src.get("armHoldS"), 0.1, 5.0, cur["armHoldS"]),
        "relayPulseMs": _clamp_num(src.get("relayPulseMs"), 50, 15000, cur["relayPulseMs"], as_int=True),
        "buzzerBeepMs": _clamp_num(src.get("buzzerBeepMs"), 30, 5000, cur["buzzerBeepMs"], as_int=True),
        "toastDurationMs": _clamp_num(src.get("toastDurationMs"), 1000, 8000, cur["toastDurationMs"], as_int=True),
        "theme": "dark" if src.get("theme", cur["theme"]) == "dark" else "light",
        "simDefault": bool(src.get("simDefault", cur["simDefault"])),
    }


def _atomic_write(path, text):
    parent = os.path.dirname(path)
    fd, tmp_path = tempfile.mkstemp(prefix=".spartan_cfg_", suffix=".tmp", dir=parent)
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as f:
            f.write(text)
        os.replace(tmp_path, path)
    except Exception:
        try:
            os.unlink(tmp_path)
        except OSError:
            pass
        raise


def _persist_config_to_code(cfg, root_dir=None):
    """Persist validated config defaults into python/main.py, assets/app.js, and sketch/sketch.ino."""
    repo = root_dir or os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    saved = []

    py_path = os.path.join(repo, "python", "main.py")
    if os.path.isfile(py_path):
        with open(py_path, "r", encoding="utf-8") as f:
            py_txt = f.read()
        py_start = "# --- CONTROL PANEL DEFAULTS (auto-updated by Save to Code) ---"
        py_end = "# --- END CONTROL PANEL DEFAULTS ---"
        s_idx = py_txt.find(py_start)
        e_idx = py_txt.find(py_end)
        if s_idx == -1 or e_idx == -1 or e_idx <= s_idx:
            raise ValueError("python/main.py defaults marker block not found")
        block = py_txt[s_idx:e_idx]
        replacements = [
            (r"^WATCHDOG_S\s*=.*$", f"WATCHDOG_S = {cfg['watchdogS']:.2f}          # stop rover/arm if no command for this long"),
            (r"^FWD_PWM\s*=.*$", f"FWD_PWM = {cfg['fwdPwm']}"),
            (r"^REV_PWM\s*=.*$", f"REV_PWM = {cfg['revPwm']}"),
            (r"^LEFT_PWM\s*=.*$", f"LEFT_PWM = {cfg['leftPwm']}"),
            (r"^RIGHT_PWM\s*=.*$", f"RIGHT_PWM = {cfg['rightPwm']}"),
            (r"^ARM_DEADBAND\s*=.*$", f"ARM_DEADBAND = {cfg['armDeadband']:.2f}"),
            (r"^ARM_SPEED_SPS\s*=.*$", f"ARM_SPEED_SPS = {cfg['armSpeedSps']}"),
            (r"^PATROL_SPEED\s*=.*$", f"PATROL_SPEED = {cfg['patrolSpeed']:.2f}"),
            (r"^PATROL_FWD_S\s*=.*$", f"PATROL_FWD_S = {cfg['patrolFwdS']:.2f}"),
            (r"^PATROL_TURN_S\s*=.*$", f"PATROL_TURN_S = {cfg['patrolTurnS']:.2f}"),
            (r"^PATROL_PAUSE_S\s*=.*$", f"PATROL_PAUSE_S = {cfg['patrolPauseS']:.2f}"),
            (r"^ARM_SWEEP_S\s*=.*$", f"ARM_SWEEP_S = {cfg['armSweepS']:.2f}"),
            (r"^ARM_DIP_S\s*=.*$", f"ARM_DIP_S = {cfg['armDipS']:.2f}"),
            (r"^ARM_HOLD_S\s*=.*$", f"ARM_HOLD_S = {cfg['armHoldS']:.2f}"),
        ]
        for pat, rep in replacements:
            block, count = re.subn(pat, rep, block, count=1, flags=re.MULTILINE)
            if count != 1:
                raise ValueError(f"Missing expected constant line for pattern: {pat}")
        _atomic_write(py_path, py_txt[:s_idx] + block + py_txt[e_idx:])
        saved.append("python/main.py")

    js_path = os.path.join(repo, "assets", "app.js")
    if os.path.isfile(js_path):
        with open(js_path, "r", encoding="utf-8") as f:
            js_txt = f.read()
        js_start = "// --- CONTROL PANEL DEFAULTS (auto-updated by Save to Code) ---"
        js_end = "// --- END CONTROL PANEL DEFAULTS ---"
        s_idx = js_txt.find(js_start)
        e_idx = js_txt.find(js_end)
        if s_idx == -1 or e_idx == -1 or e_idx <= s_idx:
            raise ValueError("assets/app.js defaults marker block not found")
        indent = "    "
        lines = [js_start, f"{indent}const DEFAULT_UI_CONFIG = {{"]
        for k, v in cfg.items():
            if isinstance(v, bool):
                js_val = "true" if v else "false"
            elif isinstance(v, str):
                js_val = json.dumps(v)
            else:
                js_val = str(v)
            lines.append(f"{indent}  {k}: {js_val},")
        lines.append(f"{indent}}};")
        lines.append(f"{indent}")
        new_block = "\n".join(lines)
        _atomic_write(js_path, js_txt[:s_idx] + new_block + js_txt[e_idx:])
        saved.append("assets/app.js")

    ino_path = os.path.join(repo, "sketch", "sketch.ino")
    if os.path.isfile(ino_path):
        with open(ino_path, "r", encoding="utf-8") as f:
            ino_txt = f.read()
        ino_pat = r"(float\s+armSpeedDefaultSps\s*=\s*)[0-9.]+(f;\s*//\s*\[CONTROL_PANEL_ARM_SPEED_SPS\])"
        ino_new, count = re.subn(ino_pat, rf"\g<1>{cfg['armSpeedSps']}.0\g<2>", ino_txt, count=1)
        if count == 1:
            _atomic_write(ino_path, ino_new)
            saved.append("sketch/sketch.ino")

    return saved


def _cancel_waypoint_locked():
    """Cancel any active waypoint mission while holding `lock`."""
    was_wp = state["waypoint_active"]
    if was_wp:
        state["waypoint_active"] = False
        state["waypoint_token"] += 1
    return was_wp


def _cancel_face_track_locked():
    """Cancel active arm face tracking while holding `lock`."""
    was_ft = state["face_track"]
    if was_ft:
        state["face_track"] = False
        state["face_track_token"] += 1
    return was_ft


def _cancel_person_follow_locked():
    """Cancel active rover person following while holding `lock`."""
    was_pf = state["person_follow"]
    if was_pf:
        state["person_follow"] = False
        state["person_follow_token"] += 1
    return was_pf


def _cancel_plant_spray_locked():
    """Cancel active autonomous plant scan & spray mission while holding `lock`."""
    was_ps = state["plant_spray"]
    if was_ps:
        state["plant_spray"] = False
        state["plant_spray_token"] += 1
    return was_ps


# ---------------- Socket handlers ----------------
def on_drive(sid, data):
    with lock:
        was_auto = state["rover_auto"]
        was_timed = state["timed_drive_active"]
        was_wp = _cancel_waypoint_locked()
        was_pf = _cancel_person_follow_locked()
        was_ps = _cancel_plant_spray_locked()
        if was_auto:
            state["rover_auto"] = False
            state["rover_auto_token"] += 1
        if was_timed:
            state["timed_drive_active"] = False
            state["timed_drive_token"] += 1
        state["linear"] = max(-1.0, min(1.0, float(data.get("linear", 0))))
        state["angular"] = max(-1.0, min(1.0, float(data.get("angular", 0))))
        state["last_cmd"] = time.time()
        apply_drive()
    if was_auto:
        _send_ui_safe("rover_auto_state", {"active": False})
    if was_timed:
        _send_ui_safe("timed_drive_state", {"active": False, "left_pwm": 0, "right_pwm": 0, "remaining_ms": 0})
    if was_wp:
        _send_ui_safe("waypoint_state", {"active": False, "status": "stopped", "reason": "manual_override"})
    if was_pf:
        _send_ui_safe("person_follow_state", {"active": False, "status": "off"})
    if was_ps:
        _send_ui_safe("plant_spray_state", {"active": False, "status": "off"})


def on_estop(sid, data):
    with lock:
        state["rover_auto"] = False
        state["arm_auto"] = False
        state["timed_drive_active"] = False
        state["rover_auto_token"] += 1
        state["arm_auto_token"] += 1
        state["timed_drive_token"] += 1
        was_wp = _cancel_waypoint_locked()
        was_ft = _cancel_face_track_locked()
        was_pf = _cancel_person_follow_locked()
        was_ps = _cancel_plant_spray_locked()
        state["timed_left"] = 0.0
        state["timed_right"] = 0.0
        state["relay"] = False
        state["buzzer"] = False
        stop_motors()
        stop_arm()
        mega.send_once("r 0")
        mega.send_once("b 0")
        mcu("stop_all")
    _send_ui_safe("rover_auto_state", {"active": False})
    _send_ui_safe("arm_auto_state", {"active": False})
    if was_ft:
        _send_ui_safe("face_track_state", {"active": False, "status": "off"})
    if was_pf:
        _send_ui_safe("person_follow_state", {"active": False, "status": "off"})
    if was_ps:
        _send_ui_safe("plant_spray_state", {"active": False, "status": "off"})
    _send_ui_safe("timed_drive_state", {"active": False, "left_pwm": 0, "right_pwm": 0, "remaining_ms": 0})
    if was_wp:
        _send_ui_safe("waypoint_state", {"active": False, "status": "stopped", "reason": "estop"})
    _send_ui_safe("relay_state", {"on": False})
    _send_ui_safe("buzzer_state", {"on": False})
    log("E-STOP")


def on_arm_dir(sid, data):
    """Open-loop direction control (-1, 0, 1) for Base, Shoulder, End Effector."""
    with lock:
        db = config["armDeadband"]
        dir_b = _dir_from_val(float(data.get("base", 0)), deadband=db)
        dir_s = _dir_from_val(float(data.get("shoulder", 0)), deadband=db)
        dir_e = _dir_from_val(float(data.get("endEffector", 0)), deadband=db)
        was_auto = state["arm_auto"]
        was_ft = _cancel_face_track_locked()
        if was_auto:
            state["arm_auto"] = False
            state["arm_auto_token"] += 1
        state["arm_dir"] = [dir_b, dir_s, dir_e]
        state["last_arm_cmd"] = time.time()

    _apply_arm_dirs(dir_b, dir_s, dir_e)
    if was_auto:
        _send_ui_safe("arm_auto_state", {"active": False})
    if was_ft:
        _send_ui_safe("face_track_state", {"active": False, "status": "off"})


def on_rover_auto(sid, data):
    enabled = bool((data or {}).get("enabled", False))
    if enabled and not bool((data or {}).get("force", False)):
        with sensor_lock:
            diag_seen = imu_diag["ts"] > 0
            ready = imu_diag["mission_ready"]
        if diag_seen and not ready:
            _send_ui_safe("rover_auto_state", {"active": False, "phase": "Waiting for IMU calibration…"})
            log("Mission locked: waiting for IMU calibration to complete")
            return
    with lock:
        was_timed = state["timed_drive_active"]
        was_wp = _cancel_waypoint_locked()
        was_pf = _cancel_person_follow_locked()
        was_ps = _cancel_plant_spray_locked()
        if was_timed:
            state["timed_drive_active"] = False
            state["timed_drive_token"] += 1
        state["rover_auto"] = enabled
        state["rover_auto_token"] += 1
        token = state["rover_auto_token"]
        if not enabled:
            stop_motors()
    if was_timed:
        _send_ui_safe("timed_drive_state", {"active": False, "left_pwm": 0, "right_pwm": 0, "remaining_ms": 0})
    if was_wp:
        _send_ui_safe("waypoint_state", {"active": False, "status": "stopped", "reason": "auto_patrol"})
    if was_pf:
        _send_ui_safe("person_follow_state", {"active": False, "status": "off"})
    if was_ps:
        _send_ui_safe("plant_spray_state", {"active": False, "status": "off"})
    if not enabled:
        _send_ui_safe("rover_auto_state", {"active": False})
        log("Rover Auto Patrol: OFF")
        return

    log("Rover Auto Patrol: ON")

    def apply_step(step):
        state["linear"] = step["linear"]
        state["angular"] = step["angular"]
        apply_drive()
        return {
            "active": True,
            "phase": step["label"],
            "dir": step["dir"],
            "linear": step["linear"],
            "angular": step["angular"],
        }

    def refresh_ts():
        state["last_cmd"] = time.time()

    threading.Thread(
        target=_run_auto_sequence,
        args=("rover_auto", "rover_auto_token", token, _build_rover_auto_steps, apply_step, refresh_ts, "rover_auto_state"),
        daemon=True,
    ).start()


def on_arm_auto(sid, data):
    enabled = bool((data or {}).get("enabled", False))
    with lock:
        was_ft = _cancel_face_track_locked()
        state["arm_auto"] = enabled
        state["arm_auto_token"] += 1
        token = state["arm_auto_token"]
        if not enabled:
            stop_arm()
    if was_ft:
        _send_ui_safe("face_track_state", {"active": False, "status": "off"})
    if not enabled:
        _send_ui_safe("arm_auto_state", {"active": False})
        log("Robotic Arm Auto Sweep: OFF")
        return

    log("Robotic Arm Auto Sweep: ON")

    def apply_step(step):
        dir_b = _dir_from_val(step["base"], deadband=config["armDeadband"])
        dir_s = _dir_from_val(step["shoulder"], deadband=config["armDeadband"])
        dir_e = _dir_from_val(step["endEffector"], deadband=config["armDeadband"])
        state["arm_dir"] = [dir_b, dir_s, dir_e]
        _apply_arm_dirs(dir_b, dir_s, dir_e)
        return {
            "active": True,
            "phase": step["label"],
            "base": step["base"],
            "shoulder": step["shoulder"],
            "endEffector": step["endEffector"],
        }

    def refresh_ts():
        state["last_arm_cmd"] = time.time()

    threading.Thread(
        target=_run_auto_sequence,
        args=("arm_auto", "arm_auto_token", token, _build_arm_auto_steps, apply_step, refresh_ts, "arm_auto_state"),
        daemon=True,
    ).start()


def compute_face_track_dirs(err_x, err_y, active_x=False, active_y=False, opts=None, pulse_phase=0):
    """Map normalized face offset (err_x, err_y in [-1, 1]) to arm joint directions (-1, 0, 1)."""
    cfg = opts if isinstance(opts, dict) else {}
    enter_db = _clamp_num(cfg.get("deadzone"), 0.05, 0.45, 0.14)
    exit_db = min(0.55, enter_db + 0.04)
    mid_enter = min(0.50, enter_db + 0.02)
    mid_exit = min(0.58, exit_db + 0.02)
    inv_x = -1 if bool(cfg.get("invertX", False)) else 1
    inv_y = -1 if bool(cfg.get("invertY", False)) else 1
    inv_s = -1 if bool(cfg.get("invertShoulder", False)) else 1
    tilt_axis = str(cfg.get("tiltAxis", "both"))
    if tilt_axis not in ("endEffector", "shoulder", "both"):
        tilt_axis = "both"

    thresh_x = enter_db if active_x else exit_db
    thresh_y = enter_db if active_y else exit_db
    next_x = abs(err_x) > thresh_x
    next_y = abs(err_y) > thresh_y

    dir_b = ((1 if err_x > 0.0 else -1) * inv_x) if next_x else 0

    # err_y < 0 means face is above frame center -> tilt up (+1).
    raw_up = (-1 if err_y > 0.0 else 1) if next_y else 0
    if tilt_axis == "both":
        # Middle joint (Shoulder Z+A) engages for noticeable vertical offset;
        # Wrist (End Eff Y) engages across the full vertical band for crisp fine centering.
        mid_thresh = mid_enter if active_y else mid_exit
        dir_s = (raw_up * inv_s) if (next_y and abs(err_y) > mid_thresh) else 0
        dir_e = (raw_up * inv_y) if next_y else 0
    elif tilt_axis == "shoulder":
        dir_s = (raw_up * inv_s) if next_y else 0
        dir_e = 0
    else:
        dir_s = 0
        dir_e = (raw_up * inv_y) if next_y else 0

    return dir_b, dir_s, dir_e, next_x, next_y


def compute_face_track_motion(err_x, err_y, active_x=False, active_y=False, max_sps=50):
    """Return adaptive (pulse_sps, pulse_s) for overshoot-free move-and-settle visual servoing."""
    max_err = max(
        abs(float(err_x)) if active_x else 0.0,
        abs(float(err_y)) if active_y else 0.0,
    )
    if max_err <= 0.0:
        return 14, 0.0
    norm = max(0.0, min(1.0, (max_err - 0.14) / 0.65))
    top_sps = max(16, min(45, int(round(max_sps))))
    pulse_sps = int(round(14 + norm * (top_sps - 14)))
    pulse_s = round(0.045 + norm * 0.085, 3)
    return pulse_sps, pulse_s


def _face_track_sleep(token, duration_s):
    """Sleep up to `duration_s` in 15ms slices, returning False if cancelled."""
    end_t = time.monotonic() + duration_s
    while time.monotonic() < end_t:
        time.sleep(min(0.015, max(0.0, end_t - time.monotonic())))
        with lock:
            if not state["face_track"] or state["face_track_token"] != token:
                return False
    return True


def _run_face_track(token, opts):
    """Move-and-settle eye-in-hand MediaPipe/BlazeFace visual servoing loop (zero overshoot)."""
    active_x = False
    active_y = False
    last_push = 0.0
    last_status = None
    last_frame_ts = 0.0
    last_sent_sps = None

    try:
        while True:
            with lock:
                if not state["face_track"] or state["face_track_token"] != token:
                    return
                max_sps = config["armSpeedSps"]

            tgt = vision.get_tracking_target() if vision is not None else {"mode": "off", "found": False, "ts": 0.0}
            now = time.time()
            ts = float(tgt.get("ts", 0.0))
            fresh = tgt.get("mode") == "face" and (now - ts <= 0.65)

            if not fresh or not tgt.get("found"):
                active_x = False
                active_y = False
                dir_b, dir_s, dir_e = 0, 0, 0
                status = "searching"
                err_x, err_y = 0.0, 0.0
                pulse_s = 0.0
            elif ts <= last_frame_ts:
                # Wait briefly for a fresh post-move detection frame instead of acting twice on an old frame.
                if not _face_track_sleep(token, 0.02):
                    return
                continue
            else:
                last_frame_ts = ts
                err_x = float(tgt.get("err_x", 0.0))
                err_y = float(tgt.get("err_y", 0.0))
                dir_b, dir_s, dir_e, active_x, active_y = compute_face_track_dirs(
                    err_x, err_y, active_x=active_x, active_y=active_y, opts=opts
                )
                status = "tracking" if (active_x or active_y) else "centered"
                pulse_sps, pulse_s = compute_face_track_motion(err_x, err_y, active_x, active_y, max_sps=max_sps)

            now_mono = time.monotonic()
            if status != last_status or (now_mono - last_push >= 0.12):
                last_status = status
                last_push = now_mono
                _send_ui_safe("face_track_state", {
                    "active": True,
                    "status": status,
                    "err_x": round(err_x, 3),
                    "err_y": round(err_y, 3),
                    "base": dir_b,
                    "shoulder": dir_s,
                    "endEffector": dir_e,
                })

            if dir_b == 0 and dir_s == 0 and dir_e == 0:
                with lock:
                    if not state["face_track"] or state["face_track_token"] != token:
                        return
                    state["arm_dir"] = [0, 0, 0]
                    state["last_arm_cmd"] = time.time()
                _apply_arm_dirs(0, 0, 0)
                if not _face_track_sleep(token, 0.04):
                    return
                continue

            # Apply adaptive stepper speed, pulse for pulse_s, then stop and wait for a new frame.
            if last_sent_sps is None or abs(pulse_sps - last_sent_sps) >= 3:
                mcu("set_arm_speed", pulse_sps)
                last_sent_sps = pulse_sps

            with lock:
                if not state["face_track"] or state["face_track_token"] != token:
                    return
                state["arm_dir"] = [dir_b, dir_s, dir_e]
                state["last_arm_cmd"] = time.time()
            _apply_arm_dirs(dir_b, dir_s, dir_e)

            if not _face_track_sleep(token, pulse_s):
                return

            with lock:
                if not state["face_track"] or state["face_track_token"] != token:
                    return
                state["arm_dir"] = [0, 0, 0]
                state["last_arm_cmd"] = time.time()
            _apply_arm_dirs(0, 0, 0)

            # Wait up to 220 ms while stationary for the camera to observe the post-step frame.
            move_done_ts = time.time()
            wait_deadline = time.monotonic() + 0.22
            while time.monotonic() < wait_deadline:
                if not _face_track_sleep(token, 0.025):
                    return
                cur_tgt = vision.get_tracking_target() if vision is not None else {}
                if float(cur_tgt.get("ts", 0.0)) > move_done_ts:
                    break
    finally:
        with lock:
            restore_sps = config["armSpeedSps"]
        if last_sent_sps is not None and last_sent_sps != restore_sps:
            mcu("set_arm_speed", restore_sps)


def on_face_track(sid, data):
    payload = data if isinstance(data, dict) else {}
    enabled = bool(payload.get("enabled", False))

    if enabled and vision is None:
        _send_ui_safe("face_track_state", {"active": False, "status": "error", "error": "Vision unavailable"})
        log("Face track unavailable: VisionController failed to load")
        return

    with lock:
        was_auto = state["arm_auto"]
        if was_auto:
            state["arm_auto"] = False
            state["arm_auto_token"] += 1
        state["face_track"] = enabled
        state["face_track_token"] += 1
        token = state["face_track_token"]
        if not enabled:
            stop_arm()

    if was_auto:
        _send_ui_safe("arm_auto_state", {"active": False})

    if not enabled:
        _send_ui_safe("face_track_state", {"active": False, "status": "off"})
        log("Arm Face Track: OFF")
        return

    if payload.get("feed_host"):
        vision.set_feed_host(payload.get("feed_host"))
    vision.set_mode("face")

    opts = {
        "tiltAxis": str(payload.get("tiltAxis", "both")),
        "invertX": bool(payload.get("invertX", False)),
        "invertShoulder": bool(payload.get("invertShoulder", False)),
        "invertY": bool(payload.get("invertY", False)),
        "deadzone": payload.get("deadzone", 0.14),
    }
    log(f"Arm Face Track: ON (tilt={opts['tiltAxis']})")
    threading.Thread(target=_run_face_track, args=(token, opts), daemon=True).start()


# ---------------- Leaf inference ----------------
CAMERA_INDEX = int(os.environ.get("LEAF_CAMERA_INDEX", "0"))


def grab_camera_b64():
    """Grab one frame from a USB camera on the board (used when the browser sent no image)."""
    if cv2 is None:
        log("CNN: OpenCV not installed, cannot use board camera")
        return None
    cap = cv2.VideoCapture(CAMERA_INDEX)
    try:
        ok = False
        for _ in range(5):          # let auto-exposure settle
            ok, frame = cap.read()
        if not ok:
            log("CNN: could not read camera")
            return None
        ok, buf = cv2.imencode(".jpg", frame)
        return base64.b64encode(buf.tobytes()).decode() if ok else None
    finally:
        cap.release()


def on_cnn_predict(sid, data):
    def work():
        try:
            img = data.get("image") or grab_camera_b64()
            if not img:
                log("CNN: no image to analyse")
                return
            if classify is None:
                log("CNN unavailable (import failed, see Python log)")
                return
            res = classify(img)
        except Exception as e:
            log(f"CNN failed: {e}")
            return
        web_ui.send_message("cnn_result", res)
        log(f"CNN: {res['title']} {res['conf']}%")

    threading.Thread(target=work, daemon=True).start()


vision = None
if VisionController is not None:
    try:
        vision = VisionController(
            feed_port=FEED_PORT,
            detect_port=DETECT_PORT,
            camera_index=CAMERA_INDEX,
            log_fn=log,
        )
    except Exception as e:
        print(f"VisionController init failed: {e!r}", flush=True)


def _start_vision_safe():
    if vision is None:
        return
    try:
        vision.start_server()
        atexit.register(vision.stop)
    except Exception as e:
        print(f"Vision server startup error: {e}", flush=True)


threading.Timer(0.5, _start_vision_safe).start()


def on_vision_mode(sid, data):
    if vision is None:
        log("Vision unavailable (import failed, see Python log)")
        return
    payload = data if isinstance(data, dict) else {}
    if payload.get("feed_host"):
        vision.set_feed_host(payload.get("feed_host"))
    mode = str(payload.get("mode", "off"))
    target = str(payload.get("target", "all"))
    res = vision.set_mode(mode, target)
    log(f"Vision mode -> {res['mode']}" + (f" ({res['target']})" if res["mode"] == "yolo" else ""))
    if res["mode"] != "face":
        with lock:
            was_ft = _cancel_face_track_locked()
            if was_ft:
                stop_arm()
        if was_ft:
            _send_ui_safe("face_track_state", {"active": False, "status": "off"})
            log("Arm Face Track: OFF (vision mode changed)")
    if res["mode"] != "yolo" or res["target"] != "person":
        with lock:
            was_pf = _cancel_person_follow_locked()
            if was_pf:
                stop_motors()
        if was_pf:
            _send_ui_safe("person_follow_state", {"active": False, "status": "off"})
            log("Rover Person Follow: OFF (vision mode changed)")
    if res["mode"] != "yolo" or res["target"] != "potted plant":
        with lock:
            was_ps = _cancel_plant_spray_locked()
            if was_ps:
                stop_motors()
        if was_ps:
            _send_ui_safe("plant_spray_state", {"active": False, "status": "off"})
            log("Plant Spray Patrol: OFF (vision mode changed)")


def on_get_vision_state():
    if vision is None:
        return {"stats": {"mode": "off", "error": "Vision unavailable"}, "jpg": None}
    stats, jpg_bytes = vision.get_latest_snapshot()
    jpg_uri = ("data:image/jpeg;base64," + base64.b64encode(jpg_bytes).decode()) if jpg_bytes else None
    return {"stats": stats, "jpg": jpg_uri}


try:
    web_ui.expose_api("GET", "/vision_state", on_get_vision_state)
except Exception as e:
    print(f"expose_api(/vision_state) skipped: {e}", flush=True)


def on_relay(sid, data):
    on = bool((data or {}).get("on", False))
    with lock:
        state["relay"] = on
    mega.send_once("r 1" if on else "r 0")
    _send_ui_safe("relay_state", {"on": on})
    log(f"Relay (pin 11): {'ON' if on else 'OFF'}")


def on_buzzer(sid, data):
    on = bool((data or {}).get("on", False))
    with lock:
        state["buzzer"] = on
    mega.send_once("b 1" if on else "b 0")
    _send_ui_safe("buzzer_state", {"on": on})
    log(f"Buzzer (pin 10): {'ON' if on else 'OFF'}")


def _apply_runtime_config(new_cfg):
    """Apply validated config for the current session and return (cfg_copy, step_delay_changed)."""
    with lock:
        prev_speed = config["armSpeedSps"]
        config.update(new_cfg)
        snapshot = dict(config)
        if state["linear"] or state["angular"]:
            apply_drive()
    if snapshot["armSpeedSps"] != prev_speed:
        mcu("set_arm_speed", snapshot["armSpeedSps"])
    return snapshot


def on_update_config(sid, data):
    new_cfg = _validate_and_clamp_config(data)
    snapshot = _apply_runtime_config(new_cfg)
    _send_ui_safe("config_state", {"config": snapshot, "saved": False})
    log(
        f"Config applied (session): pwm=[F:{snapshot['fwdPwm']} R:{snapshot['revPwm']} "
        f"L:{snapshot['leftPwm']} R:{snapshot['rightPwm']}], "
        f"watchdog={snapshot['watchdogS']}s, armSpeed={snapshot['armSpeedSps']}sps"
    )


def on_save_config(sid, data):
    new_cfg = _validate_and_clamp_config(data)
    snapshot = _apply_runtime_config(new_cfg)
    try:
        saved_files = _persist_config_to_code(snapshot)
        _send_ui_safe("config_state", {"config": snapshot, "saved": True})
        _send_ui_safe("save_config_result", {"ok": True, "saved_files": saved_files})
        log(f"Config saved to code: {', '.join(saved_files)}")
    except Exception as e:
        _send_ui_safe("save_config_result", {"ok": False, "error": str(e)})
        log(f"Config save failed: {e}")


def on_timed_drive(sid, data):
    payload = data if isinstance(data, dict) else {}
    left_pwm = _clamp_num(payload.get("left_pwm", 0), -255, 255, 0, as_int=True)
    right_pwm = _clamp_num(payload.get("right_pwm", 0), -255, 255, 0, as_int=True)
    duration_ms = _clamp_num(payload.get("duration_ms", 1000), 50, 15000, 1000, as_int=True)

    with lock:
        was_auto = state["rover_auto"]
        was_wp = _cancel_waypoint_locked()
        was_pf = _cancel_person_follow_locked()
        was_ps = _cancel_plant_spray_locked()
        if was_auto:
            state["rover_auto"] = False
            state["rover_auto_token"] += 1
        state["timed_drive_token"] += 1
        token = state["timed_drive_token"]
        if left_pwm == 0 and right_pwm == 0:
            state["timed_drive_active"] = False
            state["timed_left"] = 0.0
            state["timed_right"] = 0.0
            stop_motors()
        else:
            state["timed_drive_active"] = True
            state["linear"] = 0.0
            state["angular"] = 0.0
            state["timed_left"] = left_pwm / 255.0
            state["timed_right"] = right_pwm / 255.0
            state["last_cmd"] = time.time()
            mega.send(f"o {left_pwm} {right_pwm}")

    if was_auto:
        _send_ui_safe("rover_auto_state", {"active": False})
    if was_wp:
        _send_ui_safe("waypoint_state", {"active": False, "status": "stopped", "reason": "timed_drive"})
    if was_pf:
        _send_ui_safe("person_follow_state", {"active": False, "status": "off"})
    if was_ps:
        _send_ui_safe("plant_spray_state", {"active": False, "status": "off"})

    if left_pwm == 0 and right_pwm == 0:
        _send_ui_safe("timed_drive_state", {"active": False, "left_pwm": 0, "right_pwm": 0, "remaining_ms": 0})
        log("Timed PWM stopped")
        return

    log(f"Timed PWM: L={left_pwm} R={right_pwm} for {duration_ms} ms")
    _send_ui_safe("timed_drive_state", {
        "active": True,
        "left_pwm": left_pwm,
        "right_pwm": right_pwm,
        "remaining_ms": duration_ms,
    })

    def runner():
        end_t = time.monotonic() + (duration_ms / 1000.0)
        while True:
            rem_s = end_t - time.monotonic()
            if rem_s <= 0:
                break
            time.sleep(min(0.05, rem_s))
            with lock:
                if not state["timed_drive_active"] or state["timed_drive_token"] != token:
                    return
                state["last_cmd"] = time.time()
        with lock:
            if not state["timed_drive_active"] or state["timed_drive_token"] != token:
                return
            state["timed_drive_active"] = False
            state["timed_left"] = 0.0
            state["timed_right"] = 0.0
            stop_motors()
        _send_ui_safe("timed_drive_state", {"active": False, "left_pwm": 0, "right_pwm": 0, "remaining_ms": 0})
        log("Timed PWM complete")

    threading.Thread(target=runner, daemon=True).start()


def on_relay_pulse(sid, data):
    ms = _clamp_num((data or {}).get("duration_ms"), 50, 15000, config["relayPulseMs"], as_int=True)
    mega.send_once(f"r p {ms}")
    log(f"Relay pulse (pin 11): {ms} ms")


def on_buzzer_beep(sid, data):
    ms = _clamp_num((data or {}).get("duration_ms"), 30, 5000, config["buzzerBeepMs"], as_int=True)
    mega.send_once(f"b p {ms}")
    log(f"Buzzer beep (pin 10): {ms} ms")


def on_recalibrate_imu(sid, data):
    mcu("recalibrate_imu_gyro")
    log("IMU: recalibrating gyro bias (keep rover still ~2 s)")


def on_start_mag_cal(sid, data):
    ms = _clamp_num((data or {}).get("duration_ms"), 3000, 30000, 15000, as_int=True)
    mcu("start_mag_cal", ms)
    log(f"IMU: magnetometer 3D calibration started ({ms // 1000} s) — rotate rover slowly")


def on_skip_mag_cal(sid, data):
    mcu("skip_mag_cal")
    log("IMU: compass calibration skipped — settling heading")


def on_reset_imu_ref(sid, data):
    mcu("reset_ref")
    log("IMU: reference heading zeroed")


def _run_waypoint_mission(token, waypoints, opts):
    """10 Hz GPS+IMU waypoint navigation loop running independently on the UNO Q."""
    wp_idx = 0
    total = len(waypoints)
    last_push = 0.0

    while True:
        with lock:
            if not state["waypoint_active"] or state["waypoint_token"] != token:
                return

        gps_snap = read_gps()
        imu_snap = read_imu()

        if not gps_snap["fix"] or not imu_snap["online"]:
            reason = "GPS fix lost" if not gps_snap["fix"] else "IMU stream offline"
            with lock:
                if state["waypoint_active"] and state["waypoint_token"] == token:
                    state["waypoint_active"] = False
                    state["waypoint_token"] += 1
                    stop_motors()
            _send_ui_safe("waypoint_state", {
                "active": False,
                "status": "error",
                "error": reason,
                "wp_idx": wp_idx,
                "total_wps": total,
            })
            log(f"Waypoint mission aborted: {reason}")
            return

        wp = waypoints[wp_idx]
        cmd = compute_waypoint_cmd(
            gps_snap["lat"], gps_snap["lon"], imu_snap["yaw"],
            wp["lat"], wp["lon"], opts,
        )

        if cmd["reached"]:
            is_last = (wp_idx >= total - 1)
            pass_through = bool(wp.get("pass_through", False)) and not is_last
            if opts.get("beepOnReach", True):
                mega.send_once("b p 180")

            if pass_through:
                log(f"Waypoint {wp_idx + 1}/{total} ({wp['label']}) passed through")
                wp_idx += 1
                with lock:
                    if not state["waypoint_active"] or state["waypoint_token"] != token:
                        return
                    state["waypoint_idx"] = wp_idx
                _send_ui_safe("waypoint_state", {
                    "active": True,
                    "status": "waypoint_passed",
                    "wp_idx": wp_idx,
                    "total_wps": total,
                    "lat": gps_snap["lat"],
                    "lon": gps_snap["lon"],
                    "target_lat": waypoints[wp_idx]["lat"],
                    "target_lon": waypoints[wp_idx]["lon"],
                    "dist_m": cmd["dist_m"],
                    "target_bearing": cmd["target_bearing"],
                    "heading_deg": cmd["heading_deg"],
                    "heading_error": cmd["heading_error"],
                })
                continue

            with lock:
                if not state["waypoint_active"] or state["waypoint_token"] != token:
                    return
                stop_motors()

            if is_last:
                with lock:
                    if state["waypoint_active"] and state["waypoint_token"] == token:
                        state["waypoint_active"] = False
                        state["waypoint_token"] += 1
                if opts.get("beepOnReach", True):
                    time.sleep(0.22)
                    mega.send_once("b p 220")
                _send_ui_safe("waypoint_state", {
                    "active": False,
                    "status": "completed",
                    "wp_idx": wp_idx,
                    "total_wps": total,
                    "lat": gps_snap["lat"],
                    "lon": gps_snap["lon"],
                    "target_lat": wp["lat"],
                    "target_lon": wp["lon"],
                    "dist_m": cmd["dist_m"],
                    "target_bearing": cmd["target_bearing"],
                    "heading_deg": cmd["heading_deg"],
                    "heading_error": cmd["heading_error"],
                    "pwm_l": 0,
                    "pwm_r": 0,
                })
                log(f"Waypoint mission complete! ({total} waypoints reached)")
                return

            log(f"Waypoint {wp_idx + 1}/{total} ({wp['label']}) reached — advancing")
            wp_idx += 1
            with lock:
                if not state["waypoint_active"] or state["waypoint_token"] != token:
                    return
                state["waypoint_idx"] = wp_idx
            _send_ui_safe("waypoint_state", {
                "active": True,
                "status": "waypoint_reached",
                "wp_idx": wp_idx,
                "total_wps": total,
                "lat": gps_snap["lat"],
                "lon": gps_snap["lon"],
                "target_lat": waypoints[wp_idx]["lat"],
                "target_lon": waypoints[wp_idx]["lon"],
                "dist_m": cmd["dist_m"],
                "target_bearing": cmd["target_bearing"],
                "heading_deg": cmd["heading_deg"],
                "heading_error": cmd["heading_error"],
                "pwm_l": 0,
                "pwm_r": 0,
            })
            pause_until = time.monotonic() + 1.0
            while time.monotonic() < pause_until:
                time.sleep(0.1)
                with lock:
                    if not state["waypoint_active"] or state["waypoint_token"] != token:
                        return
            continue

        with lock:
            if not state["waypoint_active"] or state["waypoint_token"] != token:
                return
            state["linear"] = cmd["linear"]
            state["angular"] = cmd["angular"]
            state["last_cmd"] = time.time()
            apply_drive()
            pwm_l, pwm_r = wheel_pwms(cmd["linear"], cmd["angular"])

        now_mono = time.monotonic()
        if now_mono - last_push >= 0.2:
            last_push = now_mono
            _send_ui_safe("waypoint_state", {
                "active": True,
                "status": "navigating",
                "wp_idx": wp_idx,
                "total_wps": total,
                "wp_label": wp["label"],
                "lat": gps_snap["lat"],
                "lon": gps_snap["lon"],
                "target_lat": wp["lat"],
                "target_lon": wp["lon"],
                "dist_m": cmd["dist_m"],
                "target_bearing": cmd["target_bearing"],
                "heading_deg": cmd["heading_deg"],
                "heading_error": cmd["heading_error"],
                "action": cmd["action"],
                "linear": cmd["linear"],
                "angular": cmd["angular"],
                "pwm_l": pwm_l,
                "pwm_r": pwm_r,
            })

        time.sleep(0.1)


def on_waypoint_mission(sid, data):
    payload = data if isinstance(data, dict) else {}
    action = str(payload.get("action", "start" if payload.get("enabled", True) else "stop")).lower()

    if action == "stop":
        with lock:
            _cancel_waypoint_locked()
            stop_motors()
        _send_ui_safe("waypoint_state", {"active": False, "status": "stopped"})
        log("Waypoint mission stopped")
        return

    try:
        waypoints = validate_waypoints(payload.get("waypoints"))
        opts = validate_mission_settings(payload.get("settings"))
    except ValueError as e:
        _send_ui_safe("waypoint_state", {"active": False, "status": "blocked", "error": str(e)})
        log(f"Waypoint mission rejected: {e}")
        return

    force = bool(payload.get("force", False))
    if not force:
        with sensor_lock:
            diag_seen = imu_diag["ts"] > 0
            imu_ready = imu_diag["mission_ready"]
        gps_snap = read_gps()
        if diag_seen and not imu_ready:
            msg = "Waiting for IMU calibration to complete"
            _send_ui_safe("waypoint_state", {"active": False, "status": "blocked", "error": msg})
            log(f"Waypoint mission locked: {msg}")
            return
        if not gps_snap["fix"]:
            msg = "Waiting for valid GPS fix"
            _send_ui_safe("waypoint_state", {"active": False, "status": "blocked", "error": msg})
            log(f"Waypoint mission locked: {msg}")
            return

    with lock:
        was_auto = state["rover_auto"]
        was_timed = state["timed_drive_active"]
        was_pf = _cancel_person_follow_locked()
        was_ps = _cancel_plant_spray_locked()
        if was_auto:
            state["rover_auto"] = False
            state["rover_auto_token"] += 1
        if was_timed:
            state["timed_drive_active"] = False
            state["timed_drive_token"] += 1
        state["waypoint_active"] = True
        state["waypoint_token"] += 1
        state["waypoint_list"] = waypoints
        state["waypoint_idx"] = 0
        token = state["waypoint_token"]

    if was_auto:
        _send_ui_safe("rover_auto_state", {"active": False})
    if was_timed:
        _send_ui_safe("timed_drive_state", {"active": False, "left_pwm": 0, "right_pwm": 0, "remaining_ms": 0})
    if was_pf:
        _send_ui_safe("person_follow_state", {"active": False, "status": "off"})
    if was_ps:
        _send_ui_safe("plant_spray_state", {"active": False, "status": "off"})

    log(f"Waypoint mission started ({len(waypoints)} points)")
    threading.Thread(
        target=_run_waypoint_mission,
        args=(token, waypoints, opts),
        daemon=True,
    ).start()


def on_route_list(sid, data):
    _send_ui_safe("route_list_result", {"ok": True, "routes": route_store.list_routes()})


def on_route_save(sid, data):
    payload = data if isinstance(data, dict) else {}
    try:
        saved = route_store.save_route(
            payload.get("name"),
            payload.get("waypoints"),
            payload.get("settings"),
        )
        _send_ui_safe("route_save_result", {"ok": True, "route": saved})
        _send_ui_safe("route_list_result", {"ok": True, "routes": route_store.list_routes()})
        log(f"Route saved on rover: {saved['name']} ({len(saved['waypoints'])} pts)")
    except Exception as e:
        _send_ui_safe("route_save_result", {"ok": False, "error": str(e)})
        log(f"Route save failed: {e}")


def on_route_load(sid, data):
    payload = data if isinstance(data, dict) else {}
    try:
        route = route_store.get_route(payload.get("name"))
        if route is None:
            _send_ui_safe("route_load_result", {"ok": False, "error": "Route not found"})
            return
        _send_ui_safe("route_load_result", {"ok": True, "route": route})
    except Exception as e:
        _send_ui_safe("route_load_result", {"ok": False, "error": str(e)})


def on_route_delete(sid, data):
    payload = data if isinstance(data, dict) else {}
    try:
        name = str(payload.get("name") or "").strip()
        deleted = route_store.delete_route(name)
        _send_ui_safe("route_delete_result", {"ok": deleted, "name": name})
        _send_ui_safe("route_list_result", {"ok": True, "routes": route_store.list_routes()})
        if deleted:
            log(f"Route deleted from rover: {name}")
    except Exception as e:
        _send_ui_safe("route_delete_result", {"ok": False, "error": str(e)})


def compute_person_follow_cmd(err_x, h_frac, min_depth_m=None, opts=None):
    """Compute differential-drive (linear, angular, status) to follow a detected person safely."""
    cfg = opts if isinstance(opts, dict) else {}
    deadzone = _clamp_num(cfg.get("deadzone"), 0.05, 0.35, 0.12)
    pivot_thresh = _clamp_num(cfg.get("pivotThresh"), 0.25, 0.85, 0.45)
    follow_speed = _clamp_num(cfg.get("followSpeed"), 0.2, 1.0, 0.55)
    turn_speed = _clamp_num(cfg.get("turnSpeed"), 0.2, 1.0, 0.55)
    steer_kp = _clamp_num(cfg.get("steerKp"), 0.2, 1.5, 0.85)
    stop_dist_m = _clamp_num(cfg.get("stopDistM"), 0.4, 2.5, 0.85)
    hold_h_frac = _clamp_num(cfg.get("holdHFrac"), 0.35, 0.90, 0.62)
    inv_x = -1 if bool(cfg.get("invertX", False)) else 1

    ex = max(-1.0, min(1.0, float(err_x))) * inv_x
    hf = max(0.0, min(1.0, float(h_frac)))

    # Positive err_x (person right of center) -> negative angular turns RIGHT.
    if abs(ex) <= deadzone:
        angular = 0.0
    elif abs(ex) >= pivot_thresh:
        angular = -turn_speed if ex > 0.0 else turn_speed
    else:
        angular = max(-turn_speed, min(turn_speed, -ex * steer_kp))

    depth_too_close = (min_depth_m is not None) and math.isfinite(float(min_depth_m)) and (float(min_depth_m) < stop_dist_m)
    size_too_close = hf >= hold_h_frac

    if depth_too_close or size_too_close:
        linear = 0.0
        status = "turning" if angular != 0.0 else "holding"
    elif abs(ex) >= pivot_thresh:
        linear = 0.0
        status = "turning"
    else:
        turn_scale = 1.0 - 0.5 * min(1.0, abs(ex) / pivot_thresh)
        linear = round(max(0.20, min(1.0, follow_speed * turn_scale)), 3)
        status = "following"

    return {
        "linear": round(linear, 3),
        "angular": round(angular, 3),
        "status": status,
    }


def _run_person_follow(token, opts):
    """15 Hz YOLO ('person') + stereo-depth safety following loop on the UNO Q."""
    last_push = 0.0
    last_status = None

    while True:
        with lock:
            if not state["person_follow"] or state["person_follow_token"] != token:
                return

        tgt = vision.get_tracking_target() if vision is not None else {"mode": "off", "found": False, "ts": 0.0}
        now = time.time()
        fresh = (
            tgt.get("mode") == "yolo"
            and tgt.get("target") == "person"
            and (now - float(tgt.get("ts", 0.0)) <= 0.65)
        )

        depth = vision.get_depth_stats() if (vision is not None and fresh and tgt.get("found")) else {}
        min_m = depth.get("min_m") if (now - float(depth.get("ts", 0.0)) <= 1.0) else None

        if not fresh or not tgt.get("found"):
            lin, ang, status = 0.0, 0.0, "searching"
            err_x, h_frac = 0.0, 0.0
        else:
            err_x = float(tgt.get("err_x", 0.0))
            h_frac = float(tgt.get("h_frac", 0.0))
            cmd = compute_person_follow_cmd(err_x, h_frac, min_depth_m=min_m, opts=opts)
            lin, ang, status = cmd["linear"], cmd["angular"], cmd["status"]

        with lock:
            if not state["person_follow"] or state["person_follow_token"] != token:
                return
            state["linear"] = lin
            state["angular"] = ang
            state["last_cmd"] = now
            apply_drive()
            pwm_l, pwm_r = wheel_pwms(lin, ang)

        now_mono = time.monotonic()
        if status != last_status or (now_mono - last_push >= 0.15):
            last_status = status
            last_push = now_mono
            _send_ui_safe("person_follow_state", {
                "active": True,
                "status": status,
                "err_x": round(err_x, 3),
                "h_frac": round(h_frac, 3),
                "min_m": min_m,
                "linear": lin,
                "angular": ang,
                "pwm_l": pwm_l,
                "pwm_r": pwm_r,
            })

        time.sleep(0.066)


def on_person_follow(sid, data):
    payload = data if isinstance(data, dict) else {}
    enabled = bool(payload.get("enabled", False))

    if enabled and vision is None:
        _send_ui_safe("person_follow_state", {"active": False, "status": "error", "error": "Vision unavailable"})
        log("Person follow unavailable: VisionController failed to load")
        return

    with lock:
        was_auto = state["rover_auto"]
        was_timed = state["timed_drive_active"]
        was_wp = _cancel_waypoint_locked()
        was_ps = _cancel_plant_spray_locked()
        if was_auto:
            state["rover_auto"] = False
            state["rover_auto_token"] += 1
        if was_timed:
            state["timed_drive_active"] = False
            state["timed_drive_token"] += 1
        state["person_follow"] = enabled
        state["person_follow_token"] += 1
        token = state["person_follow_token"]
        if not enabled:
            stop_motors()

    if was_auto:
        _send_ui_safe("rover_auto_state", {"active": False})
    if was_timed:
        _send_ui_safe("timed_drive_state", {"active": False, "left_pwm": 0, "right_pwm": 0, "remaining_ms": 0})
    if was_wp:
        _send_ui_safe("waypoint_state", {"active": False, "status": "stopped", "reason": "person_follow"})
    if was_ps:
        _send_ui_safe("plant_spray_state", {"active": False, "status": "off"})

    if not enabled:
        _send_ui_safe("person_follow_state", {"active": False, "status": "off"})
        log("Rover Person Follow: OFF")
        return

    if payload.get("feed_host"):
        vision.set_feed_host(payload.get("feed_host"))
    vision.set_mode("yolo", "person")

    opts = {
        "followSpeed": payload.get("followSpeed", min(0.65, config["patrolSpeed"])),
        "turnSpeed": payload.get("turnSpeed", min(0.65, config["patrolSpeed"])),
        "stopDistM": payload.get("stopDistM", 0.85),
        "holdHFrac": payload.get("holdHFrac", 0.62),
        "invertX": bool(payload.get("invertX", False)),
    }
    log("Rover Person Follow: ON (YOLO person + depth stop)")
    threading.Thread(target=_run_person_follow, args=(token, opts), daemon=True).start()


def decide_plant_spray_action(cnn_res, spray_ms=3000):
    """Decide from leaf CNN output whether to spray ('spray', ms) or skip ('skip', 0)."""
    if not isinstance(cnn_res, dict):
        return "skip", 0
    if int(cnn_res.get("sprayMs", 0)) > 0:
        return "spray", max(500, int(spray_ms))
    return "skip", 0


def _plant_spray_sleep(token, duration_s):
    end_t = time.monotonic() + duration_s
    while time.monotonic() < end_t:
        time.sleep(min(0.05, max(0.0, end_t - time.monotonic())))
        with lock:
            if not state["plant_spray"] or state["plant_spray_token"] != token:
                return False
            if state["linear"] or state["angular"]:
                state["last_cmd"] = time.time()
    return True


def _set_spray_relay(on, duration_ms=0):
    with lock:
        state["relay"] = bool(on)
    if on and duration_ms > 0:
        mega.send_once(f"r p {int(duration_ms)}")
    else:
        mega.send_once("r 1" if on else "r 0")
    _send_ui_safe("relay_state", {"on": bool(on)})


def _run_plant_spray(token, opts):
    """Autonomous Plant Detect -> Capture -> Leaf CNN -> 3s Relay Spray or Skip -> Move Next loop."""
    scan_speed = _clamp_num(opts.get("scanSpeed"), 0.2, 0.8, 0.42)
    turn_speed = _clamp_num(opts.get("turnSpeed"), 0.2, 0.8, 0.48)
    inspect_h_frac = _clamp_num(opts.get("inspectHFrac"), 0.20, 0.75, 0.34)
    inspect_dist_m = _clamp_num(opts.get("inspectDistM"), 0.5, 2.5, 1.10)
    spray_ms = _clamp_num(opts.get("sprayMs"), 500, 10000, 3000, as_int=True)
    advance_s = _clamp_num(opts.get("advanceS"), 0.8, 6.0, 2.2)

    stats_cnt = {"scanned": 0, "diseased": 0, "healthy": 0}
    last_push = 0.0
    last_status = None

    def push_state(status, extra=None):
        nonlocal last_push, last_status
        now_m = time.monotonic()
        if status != last_status or (now_m - last_push >= 0.15):
            last_status = status
            last_push = now_m
            payload = {"active": True, "status": status, **stats_cnt}
            if extra:
                payload.update(extra)
            _send_ui_safe("plant_spray_state", payload)

    def drive_cmd(lin, ang):
        with lock:
            if not state["plant_spray"] or state["plant_spray_token"] != token:
                return False
            state["linear"] = lin
            state["angular"] = ang
            state["last_cmd"] = time.time()
            apply_drive()
        return True

    try:
        while True:
            with lock:
                if not state["plant_spray"] or state["plant_spray_token"] != token:
                    return

            tgt = vision.get_tracking_target() if vision is not None else {"mode": "off", "found": False, "ts": 0.0}
            now = time.time()
            fresh = (
                tgt.get("mode") == "yolo"
                and tgt.get("target") == "potted plant"
                and (now - float(tgt.get("ts", 0.0)) <= 0.65)
            )
            depth = vision.get_depth_stats() if vision is not None else {}
            min_m = depth.get("min_m") if (now - float(depth.get("ts", 0.0)) <= 1.0) else None

            if not fresh or not tgt.get("found"):
                # Search by driving gently forward unless blocked by a close non-plant obstacle
                if min_m is not None and min_m < 0.55:
                    if not drive_cmd(0.0, 0.0):
                        return
                    push_state("blocked", {"min_m": min_m})
                else:
                    if not drive_cmd(scan_speed, 0.0):
                        return
                    push_state("searching", {"linear": scan_speed, "angular": 0.0, "min_m": min_m})
                if not _plant_spray_sleep(token, 0.08):
                    return
                continue

            err_x = float(tgt.get("err_x", 0.0))
            h_frac = float(tgt.get("h_frac", 0.0))
            area = float(tgt.get("area", 0.0))
            close_enough = (
                h_frac >= inspect_h_frac
                or area >= 0.08
                or (min_m is not None and min_m <= inspect_dist_m)
            )

            if not close_enough:
                ang = 0.0 if abs(err_x) <= 0.12 else max(-turn_speed, min(turn_speed, -err_x * 0.8))
                lin = 0.0 if abs(err_x) >= 0.48 else scan_speed
                if not drive_cmd(lin, ang):
                    return
                push_state("approaching", {"linear": lin, "angular": ang, "err_x": round(err_x, 3), "min_m": min_m})
                if not _plant_spray_sleep(token, 0.08):
                    return
                continue

            # Center before capturing if severely off-axis while already close
            if abs(err_x) > 0.35:
                ang = -turn_speed if err_x > 0.0 else turn_speed
                if not drive_cmd(0.0, ang):
                    return
                push_state("approaching", {"linear": 0.0, "angular": ang, "err_x": round(err_x, 3), "min_m": min_m})
                if not _plant_spray_sleep(token, 0.08):
                    return
                continue

            # 1. Stop & settle for crisp picture
            if not drive_cmd(0.0, 0.0):
                return
            push_state("inspecting", {"linear": 0.0, "angular": 0.0})
            if not _plant_spray_sleep(token, 0.35):
                return

            img_b64, _, _ = vision.capture_target_b64()
            if not img_b64:
                log("Plant Spray: no frame captured, continuing search")
                if not _plant_spray_sleep(token, 0.2):
                    return
                continue

            # 2. Run plant disease CNN models
            try:
                res = classify(img_b64)
            except Exception as e:
                log(f"Plant Spray CNN error: {e}")
                if not _plant_spray_sleep(token, 0.5):
                    return
                continue

            stats_cnt["scanned"] += 1
            action, dur_ms = decide_plant_spray_action(res, spray_ms=spray_ms)
            web_ui.send_message("cnn_result", res)
            log(f"Plant #{stats_cnt['scanned']}: {res['title']} ({res['conf']}%) -> {action.upper()}")

            # 3. Spray 3s if diseased, else skip if healthy/unsure
            if action == "spray":
                stats_cnt["diseased"] += 1
                push_state("spraying", {"diagnosis": res["title"], "conf": res["conf"], "sprayMs": dur_ms})
                _set_spray_relay(True, dur_ms)
                ok = _plant_spray_sleep(token, dur_ms / 1000.0)
                _set_spray_relay(False)
                if not ok:
                    return
                mega.send_once("b p 150")
            else:
                stats_cnt["healthy"] += 1
                push_state("skipping", {"diagnosis": res["title"], "conf": res["conf"]})
                if not _plant_spray_sleep(token, 0.45):
                    return

            # 4. Advance past this plant so we don't re-detect and spray it again
            push_state("advancing", {"linear": scan_speed, "angular": 0.0})
            adv_end = time.monotonic() + advance_s
            while time.monotonic() < adv_end:
                d_snap = vision.get_depth_stats() if vision is not None else {}
                d_min = d_snap.get("min_m") if (time.time() - float(d_snap.get("ts", 0.0)) <= 1.0) else None
                if d_min is not None and d_min < 0.50:
                    drive_cmd(0.0, 0.0)
                    break
                if not drive_cmd(scan_speed, 0.0):
                    return
                if not _plant_spray_sleep(token, 0.1):
                    return
    finally:
        with lock:
            if state["plant_spray_token"] == token:
                state["plant_spray"] = False
            was_relay = state["relay"]
            state["relay"] = False
            stop_motors()
        if was_relay:
            mega.send_once("r 0")
            _send_ui_safe("relay_state", {"on": False})


def on_plant_spray(sid, data):
    payload = data if isinstance(data, dict) else {}
    enabled = bool(payload.get("enabled", False))

    if enabled and vision is None:
        _send_ui_safe("plant_spray_state", {"active": False, "status": "error", "error": "Vision unavailable"})
        log("Plant Spray unavailable: VisionController failed to load")
        return
    if enabled and classify is None:
        _send_ui_safe("plant_spray_state", {"active": False, "status": "error", "error": "Leaf CNN model unavailable"})
        log("Plant Spray unavailable: leaf_model failed to load")
        return

    with lock:
        was_auto = state["rover_auto"]
        was_timed = state["timed_drive_active"]
        was_wp = _cancel_waypoint_locked()
        was_pf = _cancel_person_follow_locked()
        if was_auto:
            state["rover_auto"] = False
            state["rover_auto_token"] += 1
        if was_timed:
            state["timed_drive_active"] = False
            state["timed_drive_token"] += 1
        state["plant_spray"] = enabled
        state["plant_spray_token"] += 1
        token = state["plant_spray_token"]
        if not enabled:
            stop_motors()
            if state["relay"]:
                state["relay"] = False
                mega.send_once("r 0")
                _send_ui_safe("relay_state", {"on": False})

    if was_auto:
        _send_ui_safe("rover_auto_state", {"active": False})
    if was_timed:
        _send_ui_safe("timed_drive_state", {"active": False, "left_pwm": 0, "right_pwm": 0, "remaining_ms": 0})
    if was_wp:
        _send_ui_safe("waypoint_state", {"active": False, "status": "stopped", "reason": "plant_spray"})
    if was_pf:
        _send_ui_safe("person_follow_state", {"active": False, "status": "off"})

    if not enabled:
        _send_ui_safe("plant_spray_state", {"active": False, "status": "off"})
        log("Plant Spray Patrol: OFF")
        return

    if payload.get("feed_host"):
        vision.set_feed_host(payload.get("feed_host"))
    vision.set_mode("yolo", "potted plant")

    opts = {
        "scanSpeed": payload.get("scanSpeed", min(0.45, config["patrolSpeed"])),
        "turnSpeed": payload.get("turnSpeed", min(0.50, config["patrolSpeed"])),
        "sprayMs": payload.get("sprayMs", 3000),
        "advanceS": payload.get("advanceS", 2.2),
    }
    log("Plant Spray Patrol: ON (Detect plant -> CNN -> 3s spray if diseased)")
    threading.Thread(target=_run_plant_spray, args=(token, opts), daemon=True).start()


for name, fn in [("drive", on_drive), ("estop", on_estop), ("arm_dir", on_arm_dir),
                 ("rover_auto", on_rover_auto), ("arm_auto", on_arm_auto),
                 ("face_track", on_face_track), ("person_follow", on_person_follow),
                 ("plant_spray", on_plant_spray),
                 ("waypoint_mission", on_waypoint_mission),
                 ("route_list", on_route_list), ("route_save", on_route_save),
                 ("route_load", on_route_load), ("route_delete", on_route_delete),
                 ("relay", on_relay), ("buzzer", on_buzzer),
                 ("update_config", on_update_config), ("save_config", on_save_config),
                 ("timed_drive", on_timed_drive), ("relay_pulse", on_relay_pulse),
                 ("buzzer_beep", on_buzzer_beep),
                 ("recalibrate_imu", on_recalibrate_imu), ("start_mag_cal", on_start_mag_cal),
                 ("skip_mag_cal", on_skip_mag_cal), ("reset_imu_ref", on_reset_imu_ref),
                 ("cnn_predict", on_cnn_predict), ("vision_mode", on_vision_mode)]:
    web_ui.on_message(name, fn)


# ---------------- Optional standalone stereo depth & MJPEG fallback ----------------
# Used only when STANDALONE_DEPTH=1 (when ROS 2 spartan_depth_cam is not running).
def start_standalone_depth_server():
    if os.environ.get("STANDALONE_DEPTH") != "1" or cv2 is None or np is None:
        return
    calib_path = os.environ.get(
        "STEREO_CALIB",
        os.path.join(
            os.path.dirname(os.path.abspath(__file__)),
            "src", "spartan", "spartan_depth_cam", "config", "stereo_calib.npz",
        ),
    )
    if not os.path.isfile(calib_path):
        log(f"Standalone depth disabled: calib not found at {calib_path}")
        return

    c = np.load(calib_path)
    W, H = (int(v) for v in c["size"])
    s = 0.25
    w, h = int(W * s), int(H * s)

    def scaled(M):
        M = M.copy()
        M[:2] *= s
        return M

    K1s, K2s, P1s, P2s = scaled(c["K1"]), scaled(c["K2"]), scaled(c["P1"]), scaled(c["P2"])
    ml = cv2.initUndistortRectifyMap(K1s, c["D1"], c["R1"], P1s, (w, h), cv2.CV_16SC2)
    mr = cv2.initUndistortRectifyMap(K2s, c["D2"], c["R2"], P2s, (w, h), cv2.CV_16SC2)
    f = float(P1s[0, 0])
    B = float(-P2s[0, 3] / P2s[0, 0])
    nd = 48
    bs = 7
    sgbm = cv2.StereoSGBM_create(
        minDisparity=0, numDisparities=nd, blockSize=bs,
        preFilterCap=31, P1=8 * 3 * bs * bs, P2=32 * 3 * bs * bs, disp12MaxDiff=1,
        uniquenessRatio=12, speckleWindowSize=150, speckleRange=1,
        mode=cv2.STEREO_SGBM_MODE_SGBM_3WAY,
    )

    feed_lock = threading.Lock()
    latest = {"rgb": None, "depth": None, "stats": {"center_m": None, "min_m": None, "mean_m": None, "ts": 0.0}}

    def cam_worker():
        cap = cv2.VideoCapture(CAMERA_INDEX, cv2.CAP_V4L2)
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, W * 2)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, H)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        if not cap.isOpened():
            log("Standalone depth: cannot open stereo camera")
            return
        disp_ema = None
        while True:
            ok, frame = cap.read()
            if not ok:
                time.sleep(0.05)
                continue
            L = cv2.remap(cv2.resize(frame[:, :W], (w, h), interpolation=cv2.INTER_AREA), *ml, cv2.INTER_LINEAR)
            R = cv2.remap(cv2.resize(frame[:, W:], (w, h), interpolation=cv2.INTER_AREA), *mr, cv2.INTER_LINEAR)
            gL = cv2.GaussianBlur(cv2.cvtColor(L, cv2.COLOR_BGR2GRAY), (3, 3), 0)
            gR = cv2.GaussianBlur(cv2.cvtColor(R, cv2.COLOR_BGR2GRAY), (3, 3), 0)
            disp = sgbm.compute(gL, gR).astype(np.float32) / 16.0
            disp[:, :nd] = 0.0
            disp[disp <= 1.0] = 0.0
            disp = cv2.medianBlur(disp, 3)

            if disp_ema is None or disp_ema.shape != disp.shape:
                disp_ema = disp.copy()
            else:
                valid_cur = disp > 1.0
                valid_prev = disp_ema > 1.0
                both = valid_cur & valid_prev
                disp_ema[both] = 0.45 * disp[both] + 0.55 * disp_ema[both]
                only_cur = valid_cur & ~valid_prev
                disp_ema[only_cur] = disp[only_cur]
                disp_ema[~valid_cur] = 0.0
            disp = disp_ema

            disp_vis = disp.copy()
            invalid = disp_vis <= 1.0
            if np.any(invalid):
                fill = cv2.dilate(disp_vis, np.ones((5, 5), np.uint8))
                disp_vis[invalid] = fill[invalid]
            disp_vis = cv2.medianBlur(disp_vis, 3)

            vis_full = cv2.applyColorMap(
                cv2.convertScaleAbs(np.clip(disp_vis, 0, nd), alpha=255.0 / nd), cv2.COLORMAP_JET
            )
            crop_w = max(16, w - nd)
            crop_h = max(16, int(round(crop_w * h / w)))
            y0 = max(0, (h - crop_h) // 2)
            vis = vis_full[y0:y0 + crop_h, nd:w].copy()

            valid = disp > 1.0
            stats = {"center_m": None, "min_m": None, "mean_m": None, "ts": time.time()}
            if np.any(valid):
                z_map = np.zeros_like(disp)
                z_map[valid] = (f * B) / disp[valid]
                z_valid = z_map[valid & (z_map > 0.3) & (z_map < 5.0)]
                if len(z_valid) > 0:
                    stats["min_m"] = round(float(np.percentile(z_valid, 5)), 3)
                    stats["mean_m"] = round(float(np.mean(z_valid)), 3)
                cy, cx = h // 2, w // 2
                ry, rx = max(8, h // 10), max(8, w // 10)
                roi = z_map[cy - ry:cy + ry, cx - rx:cx + rx]
                roi_v = roi[(roi > 0.3) & (roi < 5.0)]
                if len(roi_v) > 0:
                    stats["center_m"] = round(float(np.median(roi_v)), 3)
                mx = max(0, min(vis.shape[1] - 1, cx - nd))
                my = max(0, min(vis.shape[0] - 1, cy - y0))
                cv2.drawMarker(vis, (mx, my), (255, 255, 255), cv2.MARKER_CROSS, 14, 1)

            _, jpg_rgb = cv2.imencode(".jpg", L, [cv2.IMWRITE_JPEG_QUALITY, 80])
            _, jpg_dep = cv2.imencode(".jpg", vis, [cv2.IMWRITE_JPEG_QUALITY, 80])
            with feed_lock:
                latest["rgb"] = jpg_rgb.tobytes()
                latest["depth"] = jpg_dep.tobytes()
                latest["stats"] = stats
            time.sleep(0.08)

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):
            pass

        def do_GET(self):
            path = self.path.split("?", 1)[0]
            if path == "/depth_stats.json":
                with feed_lock:
                    body = json.dumps(latest["stats"]).encode()
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.send_header("Access-Control-Allow-Origin", "*")
                self.end_headers()
                self.wfile.write(body)
                return
            if path in ("/stream.mjpg", "/depth.mjpg"):
                key = "depth" if path == "/depth.mjpg" else "rgb"
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.send_header("Access-Control-Allow-Origin", "*")
                self.end_headers()
                try:
                    while True:
                        with feed_lock:
                            jpg = latest[key]
                        if jpg:
                            self.wfile.write(
                                b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                                + str(len(jpg)).encode()
                                + b"\r\n\r\n"
                                + jpg
                                + b"\r\n"
                            )
                        time.sleep(0.1)
                except (BrokenPipeError, ConnectionResetError):
                    return
            self.send_response(404)
            self.end_headers()

    try:
        srv = ThreadingHTTPServer(("0.0.0.0", FEED_PORT), Handler)
    except OSError as e:
        log(f"Standalone depth HTTP skipped (port {FEED_PORT} busy): {e}")
        return
    threading.Thread(target=cam_worker, daemon=True).start()
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    log(f"Standalone depth MJPEG server running on :{FEED_PORT}")


start_standalone_depth_server()


# ---------------- GPS + IMU (data comes from the sketch) ----------------
def on_att(yaw, roll, pitch):
    """sketch: Bridge.notify("att", yaw, roll, pitch)  (~16.7 Hz)"""
    vals = (float(yaw), float(roll), float(pitch))
    if not all(math.isfinite(v) for v in vals):     # NaN would break the JSON to the browser
        return
    now_wall = time.time()
    now_mono = time.monotonic()
    should_push = False
    with sensor_lock:
        imu["yaw"], imu["roll"], imu["pitch"] = vals
        imu["ts"] = now_wall
        if now_mono - imu["last_push"] >= IMU_MIN_PUSH_S:
            imu["last_push"] = now_mono
            should_push = True
    if should_push:
        _send_ui_safe("imu", read_imu())


def on_imu_diag(mpu_ok, mag_addr, recoveries, mag_radius, phase=0, cal_rem_ms=0, mission_ready=0):
    """sketch: Bridge.notify("imu_diag", mpuOK, magAddr, recoveries, magRadius, phase, calRemainingMs, missionReady)"""
    addr_int = int(mag_addr)
    addr_str = f"0x{addr_int:02X}" if addr_int > 0 else "none"
    phase_str = IMU_PHASE_NAMES.get(int(phase), "boot")
    ready_bool = bool(int(mission_ready))
    with sensor_lock:
        was_ready = imu_diag["mission_ready"]
        imu_diag.update(
            mpu_ok=bool(int(mpu_ok)),
            mag_addr=addr_str,
            recoveries=int(recoveries),
            mag_radius=round(float(mag_radius), 1),
            calibrating=(phase_str in ("gyro_cal", "mag_cal")),
            phase=phase_str,
            cal_rem_ms=max(0, int(cal_rem_ms)),
            mission_ready=ready_bool,
            ts=time.time(),
        )
    if ready_bool and not was_ready:
        log("IMU calibration done — Ready to start mission!")
    _send_ui_safe("imu", read_imu())


def on_mag_cal_done(ox, oy, oz, sx, sy, sz, radius):
    """sketch: Bridge.notify("mag_cal_done", off0, off1, off2, scale0, scale1, scale2, radius)"""
    payload = {
        "off": [round(float(ox), 2), round(float(oy), 2), round(float(oz), 2)],
        "scale": [round(float(sx), 3), round(float(sy), 3), round(float(sz), 3)],
        "radius": round(float(radius), 1),
    }
    _send_ui_safe("mag_cal_done", payload)
    log(f"IMU Mag Cal complete: radius={payload['radius']}, off={payload['off']}")


def on_gps_update(lat, lng, sats, valid, chars):
    """sketch: Bridge.notify("gps_update", lat, lng, sats, valid, chars)  (1 Hz)"""
    with sensor_lock:
        gps.update(lat=float(lat), lon=float(lng), sats=int(sats),
                   valid=bool(valid), chars=int(chars), ts=time.time())


if Bridge is not None:
    try:
        Bridge.provide("att", on_att)
        Bridge.provide("imu_diag", on_imu_diag)
        Bridge.provide("mag_cal_done", on_mag_cal_done)
        Bridge.provide("gps_update", on_gps_update)
    except Exception as e:
        print(f"Bridge.provide failed: {e}", flush=True)


def read_gps():
    with sensor_lock:
        g = dict(gps)
    online = bool(g["ts"]) and time.time() - g["ts"] < GPS_STALE_S
    return {"fix": online and g["valid"], "lat": g["lat"], "lon": g["lon"],
            "sats": g["sats"], "chars": g["chars"], "online": online}


def read_imu():
    with sensor_lock:
        i = dict(imu)
        d = dict(imu_diag)
    online = bool(i["ts"]) and time.time() - i["ts"] < IMU_STALE_S
    return {
        "online": online,
        "yaw": round(i["yaw"], 1),
        "roll": round(i["roll"], 1),
        "pitch": round(i["pitch"], 1),
        "mpu_ok": d["mpu_ok"],
        "mag_addr": d["mag_addr"],
        "recoveries": d["recoveries"],
        "mag_radius": d["mag_radius"],
        "calibrating": d["calibrating"],
        "phase": d["phase"],
        "cal_rem_ms": d["cal_rem_ms"],
        "mission_ready": d["mission_ready"],
    }


def imu_loop():
    # Low-rate heartbeat for stale/offline status and diagnostics when att stops arriving
    while True:
        try:
            web_ui.send_message("imu", read_imu())
        except Exception as e:
            print(f"imu_loop error: {e}", flush=True)
        time.sleep(1.0)


threading.Thread(target=imu_loop, daemon=True).start()


# ---------------- System resources logger ----------------
# Samples CPU / memory every ~5 s, stores them in the time-series DB, pushes live
# values to the browser and serves history for the 1 h / 1 D charts.
def on_get_samples(resource: str, start: str, aggr_window: str):
    if db is None:
        return []
    try:
        samples = db.read_samples(measure=resource, start_from=start,
                                  aggr_window=aggr_window, aggr_func="mean", limit=100)
        return [{"ts": s[1], "value": s[2]} for s in samples]
    except Exception as e:
        print(f"get_samples failed: {e}", flush=True)
        return []


web_ui.expose_api("GET", "/get_samples/{resource}/{start}/{aggr_window}", on_get_samples)


def on_get_network_info():
    """Return the live active LAN/Wi-Fi IPv4 address (excluding Docker/virtual/down interfaces)."""
    hostname = socket.gethostname()
    route_ip = None
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.connect(("1.1.1.1", 80))
            route_ip = s.getsockname()[0]
    except Exception:
        pass

    virtual_prefixes = ("lo", "docker", "br-", "veth", "virbr", "tun", "tap", "wg")
    candidates = []
    try:
        stats = psutil.net_if_stats()
        for iface, addrs in psutil.net_if_addrs().items():
            if iface.startswith(virtual_prefixes):
                continue
            st = stats.get(iface)
            if st is not None and not st.isup:
                continue
            for addr in addrs:
                ip = addr.address
                if addr.family != socket.AF_INET:
                    continue
                if ip.startswith("127.") or ip.startswith("169.254."):
                    continue
                is_wifi = iface.startswith(("wl", "wifi"))
                is_route = (ip == route_ip)
                # Priority: active Wi-Fi + default route -> active Wi-Fi -> default route -> Ethernet
                rank = (0 if is_wifi else 1, 0 if is_route else 1, iface)
                candidates.append((rank, iface, ip))
    except Exception:
        pass

    candidates.sort(key=lambda item: item[0])
    if candidates:
        _, iface, ip = candidates[0]
    elif route_ip and not route_ip.startswith("127."):
        iface, ip = "route", route_ip
    else:
        iface, ip = "offline", "127.0.0.1"

    return {
        "ip": ip,
        "interface": iface,
        "hostname": hostname,
        "all": [{"iface": c[1], "ip": c[2]} for c in candidates],
        "ts": time.time(),
    }


try:
    web_ui.expose_api("GET", "/network_info", on_get_network_info)
except Exception as e:
    print(f"expose_api(/network_info) skipped: {e}", flush=True)


def resources_loop():
    while True:
        try:
            ts = int(datetime.datetime.now().timestamp() * 1000)
            cpu = psutil.cpu_percent(interval=1)
            vm = psutil.virtual_memory()
            if db is not None:
                try:
                    db.write_sample("cpu", cpu, ts)
                    db.write_sample("mem", vm.percent, ts)
                except Exception:
                    pass
            web_ui.send_message("cpu_usage", {"value": cpu, "ts": ts})
            web_ui.send_message("memory_usage", {
                "value": vm.percent, "ts": ts,
                "used_gb": (vm.total - vm.available) / 1024 ** 3,
                "total_gb": vm.total / 1024 ** 3,
            })
        except Exception as e:
            print(f"resources_loop error: {e}", flush=True)
        time.sleep(4)


threading.Thread(target=resources_loop, daemon=True).start()


# ---------------- Telemetry + watchdog ----------------
def telemetry_loop():
    while True:
        with lock:
            # Safety: stop rover/arm if the browser stops sending commands
            now = time.time()
            wd = config["watchdogS"]
            if (state["linear"] or state["angular"]) and now - state["last_cmd"] > wd:
                stop_motors()
                log("Watchdog: no commands, motors stopped")
            if any(state["arm_dir"]) and now - state["last_arm_cmd"] > wd:
                stop_arm()
                log("Watchdog: no arm commands, arm stopped")
            if state["timed_drive_active"]:
                l_pwm = state["timed_left"] * 255.0
                r_pwm = state["timed_right"] * 255.0
            else:
                l_pwm, r_pwm = wheel_pwms(state["linear"], state["angular"])
        try:
            web_ui.send_message("telemetry", {
                "battery": 87,                    # TODO: real reading
                "heading": read_imu()["yaw"],     # raw yaw; the dashboard applies sign/offset
                "gps": read_gps(),
                "rpm": [round(l_pwm * 1.3), round(r_pwm * 1.3)],   # estimate from PWM command
            })
        except Exception as e:
            print(f"telemetry_loop error: {e}", flush=True)
        time.sleep(0.5)


threading.Thread(target=telemetry_loop, daemon=True).start()

App.run()