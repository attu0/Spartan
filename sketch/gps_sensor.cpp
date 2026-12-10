#include "gps_sensor.h"

#include <Arduino.h>
#include <TinyGPSPlus.h>

namespace {

TinyGPSPlus gps;
unsigned long lastGpsSend = 0;

}  // namespace

void gpsBegin() {
  Serial1.begin(9600);
}

bool gpsTask(GpsReading* out) {
  while (Serial1.available()) {
    gps.encode(Serial1.read());
  }

  if (millis() - lastGpsSend < 1000) {
    return false;
  }
  lastGpsSend = millis();

  if (out) {
    out->valid = gps.location.isValid() ? 1 : 0;
    out->lat = out->valid ? gps.location.lat() : 0.0;
    out->lng = out->valid ? gps.location.lng() : 0.0;
    out->sats = gps.satellites.isValid() ? static_cast<int>(gps.satellites.value()) : 0;
    out->chars = static_cast<long>(gps.charsProcessed());
  }
  return true;
}
