#pragma once

#include <stddef.h>
#include <stdint.h>

struct ImuAttitude {
  float yaw;      // North-referenced heading in degrees [0, 360)
  float roll;     // Degrees
  float pitch;    // Degrees
};

struct ImuDiag {
  bool mpuOK;
  uint8_t magAddr;     // 0x1E (HMC5883L), 0x0D (QMC5883L), or 0x00 (none)
  uint16_t recoveries;
  float magRadius;
  bool refLocked;
  float refYaw;
  bool calibrating;
};

using ImuLogFn = void (*)(const char* msg);

void imuBegin(ImuLogFn logFn = nullptr);
void imuTask(ImuAttitude* attOut, bool* attReady,
             ImuDiag* diagOut, bool* diagReady,
             bool* calDoneOut = nullptr);
float imuGetYaw();
float imuResetRef();
void imuStartMagCal(uint32_t durationMs = 15000);
void imuRecalibrateGyro();
void imuGetStatus(char* buf, size_t len);
void imuGetMagCal(float offOut[3], float scaleOut[3], float* radiusOut);
