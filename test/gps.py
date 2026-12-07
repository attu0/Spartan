from arduino.app_utils import *
import time

gps_data = {
    "lat": 0.0,
    "lng": 0.0,
    "sats": 0,
    "valid": False,
    "chars": 0,
    "updated": 0.0,
}

def gps_update(lat, lng, sats, valid, chars):
    gps_data["lat"] = lat
    gps_data["lng"] = lng
    gps_data["sats"] = sats
    gps_data["valid"] = bool(valid)
    gps_data["chars"] = chars
    gps_data["updated"] = time.time()

# register the function the sketch calls with Bridge.notify("gps_update", ...)
Bridge.provide("gps_update", gps_update)

def loop():
    if gps_data["updated"] == 0.0:
        print("Waiting for data from the sketch...")
    elif gps_data["valid"]:
        print(f"FIX  lat={gps_data['lat']:.6f}  lng={gps_data['lng']:.6f}  "
              f"sats={gps_data['sats']}")
        print(f"     https://maps.google.com/?q={gps_data['lat']:.6f},{gps_data['lng']:.6f}")
    else:
        print(f"No fix yet  sats={gps_data['sats']}  chars received={gps_data['chars']}")
    time.sleep(1)

App.run(user_loop=loop)