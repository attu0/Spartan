#pragma once

struct GpsReading {
  double lat;
  double lng;
  int sats;
  int valid;
  long chars;
};

void gpsBegin();
bool gpsTask(GpsReading* out);
