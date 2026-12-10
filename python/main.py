import threading
import time
import base64
import datetime
import json
import math
import os
import socket
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import psutil

from arduino.app_utils import App
from arduino.app_bricks.web_ui import WebUI
from arduino.app_bricks.dbstorage_tsstore import TimeSeriesStore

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

web_ui = WebUI()
db = TimeSeriesStore()

WATCHDOG_S = 0.5          # stop rover/arm if no command for this long
MEGA_PORT = os.environ.get("MEGA_PORT", "")          # e.g. /dev/ttyACM0 ; empty = auto-detect
MEGA_BAUD = int(os.environ.get("MEGA_BAUD", "115200"))
ROVER_MAX_PWM = int(os.environ.get("ROVER_MAX_PWM", "100"))   # joystick full-scale -> PWM (0..255)
FEED_PORT = int(os.environ.get("FEED_PORT", "8081"))
DETECT_PORT = int(os.environ.get("DETECT_PORT", "8082"))

state = {
    "linear": 0.0,        # -1..1, + forward
    "angular": 0.0,       # -1..1, + left
    "last_cmd": 0.0,
    "arm_dir": [0, 0, 0], # open-loop direction (-1, 0, 1): base, shoulder, end_effector
    "last_arm_cmd": 0.0,
    "rover_auto": False,
    "arm_auto": False,
    "rover_auto_token": 0,
    "arm_auto_token": 0,
    "relay": False,
    "buzzer": False,
}
lock = threading.Lock()

ROVER_AUTO_STEPS = [
    {"dir": "FORWARD",  "linear": 0.6,  "angular": 0.0,  "duration": 2.5, "label": "Patrol: Forward"},
    {"dir": "STOP",     "linear": 0.0,  "angular": 0.0,  "duration": 0.6, "label": "Patrol: Pause"},
    {"dir": "RIGHT",    "linear": 0.0,  "angular": -0.6, "duration": 1.2, "label": "Patrol: Turn Right"},
    {"dir": "STOP",     "linear": 0.0,  "angular": 0.0,  "duration": 0.6, "label": "Patrol: Pause"},
    {"dir": "FORWARD",  "linear": 0.6,  "angular": 0.0,  "duration": 2.5, "label": "Patrol: Forward"},
    {"dir": "STOP",     "linear": 0.0,  "angular": 0.0,  "duration": 0.6, "label": "Patrol: Pause"},
    {"dir": "LEFT",     "linear": 0.0,  "angular": 0.6,  "duration": 1.2, "label": "Patrol: Turn Left"},
    {"dir": "STOP",     "linear": 0.0,  "angular": 0.0,  "duration": 0.6, "label": "Patrol: Pause"},
]

ARM_AUTO_STEPS = [
    {"base": 0.6,  "shoulder": 0.4,  "endEffector": 0.5,  "duration": 1.4, "label": "Sweep Right"},
    {"base": 0.0,  "shoulder": -0.5, "endEffector": -0.6, "duration": 1.2, "label": "Dip & Scan"},
    {"base": 0.0,  "shoulder": 0.0,  "endEffector": 0.0,  "duration": 0.6, "label": "Hold Frame"},
    {"base": -0.6, "shoulder": 0.5,  "endEffector": 0.6,  "duration": 1.4, "label": "Sweep Left"},
    {"base": 0.0,  "shoulder": -0.4, "endEffector": -0.5, "duration": 1.2, "label": "Dip & Scan"},
    {"base": 0.0,  "shoulder": 0.0,  "endEffector": 0.0,  "duration": 0.6, "label": "Hold Frame"},
]

# Latest sensor data pushed up from the MCU sketch (Bridge.notify -> Bridge.provide below)
IMU_STALE_S = 2.0         # IMU is ~16 Hz, so 2 s of silence means it is gone
GPS_STALE_S = 3.0         # GPS is 1 Hz
imu = {"yaw": 0.0, "roll": 0.0, "pitch": 0.0, "ts": 0.0}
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


def wheel_speeds(linear, angular):
    """Differential drive mix -> (left, right) in -1..1."""
    left = max(-1.0, min(1.0, linear - angular * 0.7))
    right = max(-1.0, min(1.0, linear + angular * 0.7))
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
                if (self.last_cmd != self.STOP_CMD
                        and time.time() - self.last_sent >= self.KEEPALIVE_S):
                    self._write(self.last_cmd)
            except Exception as e:
                self._drop(e)

    def _write(self, line, track_keepalive=True):
        if time.time() < self.ready_at:
            return
        with self.io_lock:
            ser = self.ser
            if ser is None:
                return
            try:
                ser.write((line + "\n").encode())
                if track_keepalive:
                    self.last_sent = time.time()
            except Exception as e:
                err = e
            else:
                return
        self._drop(err)

    def send(self, line):
        self.last_cmd = line
        self._write(line, track_keepalive=True)

    def send_once(self, line):
        """Send a one-shot serial command (e.g. relay/buzzer) without altering drive keepalive."""
        self._write(line, track_keepalive=False)


mega = MegaLink()


def drive_rover(left, right):
    """left / right in -1..1 -> 'o <pwm1> <pwm2>' on the Mega (Motor 1 = left, Motor 2 = right)."""
    l = int(round(max(-1.0, min(1.0, left)) * ROVER_MAX_PWM))
    r = int(round(max(-1.0, min(1.0, right)) * ROVER_MAX_PWM))
    mega.send(MegaLink.STOP_CMD if (l == 0 and r == 0) else f"o {l} {r}")


def apply_drive():
    left, right = wheel_speeds(state["linear"], state["angular"])
    drive_rover(left, right)


def stop_motors():
    state["linear"] = state["angular"] = 0.0
    drive_rover(0.0, 0.0)


def stop_arm():
    state["arm_dir"] = [0, 0, 0]
    mcu("stop_joint_base")
    mcu("stop_joint_za")
    mcu("set_end_effector_dir", 0)


def _apply_arm_dirs(dir_b, dir_s, dir_e):
    """Send open-loop arm joint directions (-1, 0, 1) to the MCU."""
    if dir_b != 0:
        mcu("set_joint_base", dir_b)
    else:
        mcu("stop_joint_base")

    if dir_s != 0:
        mcu("set_joint_za", dir_s)
    else:
        mcu("stop_joint_za")

    mcu("set_end_effector_dir", dir_e)


def _send_ui_safe(event, payload):
    try:
        web_ui.send_message(event, payload)
    except Exception:
        pass


def _run_auto_sequence(flag_key, token_key, token, steps, apply_step, refresh_ts, status_event):
    """Run a repeating autonomous step sequence until disabled or superseded by token."""
    idx = 0
    while True:
        with lock:
            if not state[flag_key] or state[token_key] != token:
                return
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


# ---------------- Socket handlers ----------------
def on_drive(sid, data):
    with lock:
        was_auto = state["rover_auto"]
        if was_auto:
            state["rover_auto"] = False
            state["rover_auto_token"] += 1
        state["linear"] = max(-1.0, min(1.0, float(data.get("linear", 0))))
        state["angular"] = max(-1.0, min(1.0, float(data.get("angular", 0))))
        state["last_cmd"] = time.time()
        apply_drive()
    if was_auto:
        _send_ui_safe("rover_auto_state", {"active": False})


def on_estop(sid, data):
    with lock:
        state["rover_auto"] = False
        state["arm_auto"] = False
        state["rover_auto_token"] += 1
        state["arm_auto_token"] += 1
        state["relay"] = False
        state["buzzer"] = False
        stop_motors()
        stop_arm()
        mega.send_once("r 0")
        mega.send_once("b 0")
        mcu("stop_all")
    _send_ui_safe("rover_auto_state", {"active": False})
    _send_ui_safe("arm_auto_state", {"active": False})
    _send_ui_safe("relay_state", {"on": False})
    _send_ui_safe("buzzer_state", {"on": False})
    log("E-STOP")


def on_arm_dir(sid, data):
    """Open-loop direction control (-1, 0, 1) for Base, Shoulder, End Effector."""
    dir_b = _dir_from_val(float(data.get("base", 0)))
    dir_s = _dir_from_val(float(data.get("shoulder", 0)))
    dir_e = _dir_from_val(float(data.get("endEffector", 0)))

    with lock:
        was_auto = state["arm_auto"]
        if was_auto:
            state["arm_auto"] = False
            state["arm_auto_token"] += 1
        state["arm_dir"] = [dir_b, dir_s, dir_e]
        state["last_arm_cmd"] = time.time()

    _apply_arm_dirs(dir_b, dir_s, dir_e)
    if was_auto:
        _send_ui_safe("arm_auto_state", {"active": False})


def on_rover_auto(sid, data):
    enabled = bool((data or {}).get("enabled", False))
    with lock:
        state["rover_auto"] = enabled
        state["rover_auto_token"] += 1
        token = state["rover_auto_token"]
        if not enabled:
            stop_motors()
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
        args=("rover_auto", "rover_auto_token", token, ROVER_AUTO_STEPS, apply_step, refresh_ts, "rover_auto_state"),
        daemon=True,
    ).start()


def on_arm_auto(sid, data):
    enabled = bool((data or {}).get("enabled", False))
    with lock:
        state["arm_auto"] = enabled
        state["arm_auto_token"] += 1
        token = state["arm_auto_token"]
        if not enabled:
            stop_arm()
    if not enabled:
        _send_ui_safe("arm_auto_state", {"active": False})
        log("Robotic Arm Auto Sweep: OFF")
        return

    log("Robotic Arm Auto Sweep: ON")

    def apply_step(step):
        dir_b = _dir_from_val(step["base"])
        dir_s = _dir_from_val(step["shoulder"])
        dir_e = _dir_from_val(step["endEffector"])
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
        args=("arm_auto", "arm_auto_token", token, ARM_AUTO_STEPS, apply_step, refresh_ts, "arm_auto_state"),
        daemon=True,
    ).start()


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
    except Exception as e:
        print(f"Vision server startup error: {e}", flush=True)


threading.Timer(0.5, _start_vision_safe).start()


def on_vision_mode(sid, data):
    if vision is None:
        log("Vision unavailable (import failed, see Python log)")
        return
    mode = str(data.get("mode", "off"))
    target = str(data.get("target", "all"))
    res = vision.set_mode(mode, target)
    log(f"Vision mode -> {res['mode']}" + (f" ({res['target']})" if res["mode"] == "yolo" else ""))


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


for name, fn in [("drive", on_drive), ("estop", on_estop), ("arm_dir", on_arm_dir),
                 ("rover_auto", on_rover_auto), ("arm_auto", on_arm_auto),
                 ("relay", on_relay), ("buzzer", on_buzzer),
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
    nd = 32
    sgbm = cv2.StereoSGBM_create(
        minDisparity=0, numDisparities=nd, blockSize=5,
        P1=8 * 3 * 25, P2=32 * 3 * 25, disp12MaxDiff=1,
        uniquenessRatio=10, speckleWindowSize=100, speckleRange=2,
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
        while True:
            ok, frame = cap.read()
            if not ok:
                time.sleep(0.05)
                continue
            L = cv2.remap(cv2.resize(frame[:, :W], (w, h), interpolation=cv2.INTER_AREA), *ml, cv2.INTER_LINEAR)
            R = cv2.remap(cv2.resize(frame[:, W:], (w, h), interpolation=cv2.INTER_AREA), *mr, cv2.INTER_LINEAR)
            disp = sgbm.compute(
                cv2.cvtColor(L, cv2.COLOR_BGR2GRAY),
                cv2.cvtColor(R, cv2.COLOR_BGR2GRAY),
            ).astype(np.float32) / 16.0
            vis = cv2.applyColorMap(
                cv2.convertScaleAbs(np.clip(disp, 0, nd), alpha=255.0 / nd), cv2.COLORMAP_JET
            )
            vis[disp <= 1.0] = 0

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
                cv2.drawMarker(vis, (cx, cy), (255, 255, 255), cv2.MARKER_CROSS, 14, 1)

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
    """sketch: Bridge.notify("att", yaw, roll, pitch)  (~16 Hz)"""
    vals = (float(yaw), float(roll), float(pitch))
    if not all(math.isfinite(v) for v in vals):     # NaN would break the JSON to the browser
        return
    with sensor_lock:
        imu.update(yaw=vals[0], roll=vals[1], pitch=vals[2], ts=time.time())


def on_gps_update(lat, lng, sats, valid, chars):
    """sketch: Bridge.notify("gps_update", lat, lng, sats, valid, chars)  (1 Hz)"""
    with sensor_lock:
        gps.update(lat=float(lat), lon=float(lng), sats=int(sats),
                   valid=bool(valid), chars=int(chars), ts=time.time())


if Bridge is not None:
    try:
        Bridge.provide("att", on_att)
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
    online = bool(i["ts"]) and time.time() - i["ts"] < IMU_STALE_S
    return {"online": online, "yaw": round(i["yaw"], 1),
            "roll": round(i["roll"], 1), "pitch": round(i["pitch"], 1)}


def imu_loop():
    # 10 Hz push so the compass / horizon in the browser move smoothly
    while True:
        try:
            web_ui.send_message("imu", read_imu())
        except Exception as e:
            print(f"imu_loop error: {e}", flush=True)
        time.sleep(0.1)


threading.Thread(target=imu_loop, daemon=True).start()


# ---------------- System resources logger ----------------
# Samples CPU / memory every ~5 s, stores them in the time-series DB, pushes live
# values to the browser and serves history for the 1 h / 1 D charts.
def on_get_samples(resource: str, start: str, aggr_window: str):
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
            if (state["linear"] or state["angular"]) and now - state["last_cmd"] > WATCHDOG_S:
                stop_motors()
                log("Watchdog: no commands, motors stopped")
            if any(state["arm_dir"]) and now - state["last_arm_cmd"] > WATCHDOG_S:
                stop_arm()
                log("Watchdog: no arm commands, arm stopped")
            left, right = wheel_speeds(state["linear"], state["angular"])
        try:
            web_ui.send_message("telemetry", {
                "battery": 87,                    # TODO: real reading
                "heading": read_imu()["yaw"],     # raw yaw; the dashboard applies sign/offset
                "gps": read_gps(),
                "rpm": [round(left * 130), round(right * 130)],   # estimate from command
            })
        except Exception as e:
            print(f"telemetry_loop error: {e}", flush=True)
        time.sleep(0.5)


threading.Thread(target=telemetry_loop, daemon=True).start()

App.run()