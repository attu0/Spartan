import time
from arduino.app_utils import *

latest = {"yaw": 0.0, "roll": 0.0, "pitch": 0.0}

def on_att(yaw, roll, pitch):
    latest["yaw"], latest["roll"], latest["pitch"] = yaw, roll, pitch

Bridge.provide("att", on_att)

def dial(deg, width=60):
    bar = ["-"] * width
    bar[int((deg % 360) / 360 * (width - 1))] = "#"
    return "".join(bar)

def loop():
    y = latest["yaw"]
    print(f"yaw {y:6.1f} |{dial(y)}|  roll {latest['roll']:6.1f}  pitch {latest['pitch']:6.1f}")
    time.sleep(0.2)

App.run(user_loop=loop)