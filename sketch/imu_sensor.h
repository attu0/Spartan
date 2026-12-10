#pragma once

#include <stddef.h>
#include <stdint.h>

enum ImuPhase : uint8_t {
  IMU_PHASE_BOOT = 0,
  IMU_PHASE_GYRO_CAL = 1,
  IMU_PHASE_MAG_CAL = 2,
  IMU_PHASE_SETTLING = 3,
  IMU_PHASE_READY = 4,
  IMU_PHASE_FAULT = 5,
};

struct ImuAttitude {
  float yaw;      // North-referenced heading in degrees [0, 360)
  float roll;     // Degrees
  float pitch;    // Degrees
};

struct ImuDiag {
  bool mpuOK;
  uint8_t magAddr;         // 0x1E (HMC5883L), 0x0D (QMC5883L), or 0x00 (none)
  uint16_t recoveries;
  float magRadius;
  bool refLocked;
  float refYaw;
  bool calibrating;
  uint8_t phase;           // ImuPhase
  uint16_t calRemainingMs; // Countdown ms for active calibration/settling phase
  bool missionReady;       // True once gyro + mag calibration and heading lock finish
};

using ImuLogFn = void (*)(const char* msg);
using ImuDiagFn = void (*)(const ImuDiag& diag);

void imuBegin(ImuLogFn logFn = nullptr, ImuDiagFn diagFn = nullptr);
void imuTask(ImuAttitude* attOut, bool* attReady,
             ImuDiag* diagOut, bool* diagReady,
             bool* calDoneOut = nullptr);
float imuGetYaw();
float imuResetRef();
void imuStartMagCal(uint32_t durationMs = 15000);
void imuSkipMagCal();
void imuRecalibrateGyro();
void imuGetStatus(char* buf, size_t len);
void imuGetMagCal(float offOut[3], float scaleOut[3], float* radiusOut);
