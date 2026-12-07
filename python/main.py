import threading
import time
import base64
import datetime
import math
import os

import psutil

from arduino.app_utils import App
from arduino.app_bricks.web_ui import WebUI
from arduino.app_bricks.dbstorage_tsstore import TimeSeriesStore

from leaf_model import classify

try:
    import cv2
except Exception:
    cv2 = None

# Bridge talks to the sketch on the MCU. If it is missing or the sketch does not
# provide these functions yet, calls are logged and skipped instead of crashing.
try:
    from arduino.app_utils import Bridge
except Exception:
    Bridge = None

web_ui = WebUI()
db = TimeSeriesStore()

WATCHDOG_S = 0.5          # stop rover if no "drive" for this long
SPRAY_MAX_LINEAR = 0.05   # only spray while (almost) stationary
MAX_SPRAY_MS = 5000

state = {
    "linear": 0.0,        # -1..1, + forward
    "angular": 0.0,       # -1..1, + left
    "last_cmd": 0.0,
    "arm": [90, 115, 75],  # base, shoulder, elbow (deg)
    "spraying": False,
}
lock = threading.Lock()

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
    web_ui.send_message("log", msg)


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


def apply_drive():
    left, right = wheel_speeds(state["linear"], state["angular"])
    mcu("set_motor_x", _dir_from_val(left))
    mcu("set_motor_y", _dir_from_val(right))


def stop_motors():
    state["linear"] = state["angular"] = 0.0
    mcu("stop_motor_x")
    mcu("stop_motor_y")


# ---------------- Socket handlers ----------------
def on_drive(sid, data):
    with lock:
        state["linear"] = max(-1.0, min(1.0, float(data.get("linear", 0))))
        state["angular"] = max(-1.0, min(1.0, float(data.get("angular", 0))))
        state["last_cmd"] = time.time()
        apply_drive()


def on_estop(sid, data):
    with lock:
        stop_motors()
        mcu("stop_all")
    set_pump(False)
    log("E-STOP")


def on_arm(sid, data):
    joints = data.get("joints", [])
    if len(joints) != 3:
        return
    base, shoulder, elbow = (int(j) for j in joints)
    # Clamp to the same limits the UI sliders use
    base = max(0, min(180, base))
    shoulder = max(25, min(160, shoulder))
    elbow = max(20, min(160, elbow))
    prev_shoulder = state["arm"][1]
    state["arm"] = [base, shoulder, elbow]

    delta_s = shoulder - prev_shoulder
    if delta_s > 0:
        mcu("set_joint_za", 1)
    elif delta_s < 0:
        mcu("set_joint_za", -1)
    else:
        mcu("stop_joint_za")

    mcu("set_servo_angle", elbow)


def set_pump(on):
    state["spraying"] = on
    if on:
        log("Pump state ON (no MCU pump bridge handler registered)")


def spray_for(ms):
    ms = min(int(ms), MAX_SPRAY_MS)
    if ms <= 0:
        return
    if abs(state["linear"]) > SPRAY_MAX_LINEAR:
        log("Spray skipped: rover is moving")
        return

    def run():
        set_pump(True)
        log(f"Pump ON for {ms} ms")
        t_end = time.time() + ms / 1000
        while time.time() < t_end:
            if not state["spraying"]:           # cancelled by E-STOP
                return
            if abs(state["linear"]) > SPRAY_MAX_LINEAR:
                log("Pump OFF: rover started moving")
                break
            time.sleep(0.05)
        set_pump(False)

    threading.Thread(target=run, daemon=True).start()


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
            res = classify(img)
        except Exception as e:
            log(f"CNN failed: {e}")
            return
        web_ui.send_message("cnn_result", res)
        log(f"CNN: {res['title']} {res['conf']}%")
        if res["sprayMs"] > 0:
            spray_for(res["sprayMs"])

    threading.Thread(target=work, daemon=True).start()


for name, fn in [("drive", on_drive), ("estop", on_estop), ("arm", on_arm),
                 ("cnn_predict", on_cnn_predict)]:
    web_ui.on_message(name, fn)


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
            # Safety: stop if the browser stops sending commands
            if (state["linear"] or state["angular"]) and time.time() - \
                    state["last_cmd"] > WATCHDOG_S:
                stop_motors()
                log("Watchdog: no commands, motors stopped")
            left, right = wheel_speeds(state["linear"], state["angular"])
        web_ui.send_message("telemetry", {
            "battery": 87,                    # TODO: real reading
            "heading": read_imu()["yaw"],     # raw yaw; the dashboard applies sign/offset
            "gps": read_gps(),
            "rpm": [round(left * 130), round(right * 130)],   # estimate from command
            "spraying": state["spraying"],
        })
        time.sleep(0.5)


threading.Thread(target=telemetry_loop, daemon=True).start()

App.run()