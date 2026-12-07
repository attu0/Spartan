#include <Arduino_RouterBridge.h>
#include <TinyGPSPlus.h>

TinyGPSPlus gps;
unsigned long lastSend = 0;

void setup() {
  Bridge.begin();
  Monitor.begin();
  Serial1.begin(9600);   // NEO-6M on D0 (RX) / D1 (TX)
}

void loop() {
  while (Serial1.available()) {
    gps.encode(Serial1.read());
  }

  if (millis() - lastSend >= 1000) {
    lastSend = millis();

    int valid = gps.location.isValid() ? 1 : 0;
    double lat = valid ? gps.location.lat() : 0.0;
    double lng = valid ? gps.location.lng() : 0.0;
    int sats = gps.satellites.isValid() ? (int)gps.satellites.value() : 0;
    long chars = (long)gps.charsProcessed();

    // MCU -> Python
    Bridge.notify("gps_update", lat, lng, sats, valid, chars);

    Monitor.print("valid=");  Monitor.print(valid);
    Monitor.print(" lat=");   Monitor.print(lat, 6);
    Monitor.print(" lng=");   Monitor.print(lng, 6);
    Monitor.print(" sats=");  Monitor.print(sats);
    Monitor.print(" chars="); Monitor.println(chars);
  }
}