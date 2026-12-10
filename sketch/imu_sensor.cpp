#include "imu_sensor.h"

#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include <stdio.h>

namespace {

constexpr uint8_t MPU_ADDR = 0x68;
constexpr float BETA_RUN     = 0.05f;   // higher = trusts compass/accel more, lower = smoother
constexpr float BETA_START   = 1.0f;    // fast convergence at startup / after cal
constexpr int   YAW_SIGN     = 1;       // set to -1 if the needle turns the wrong way
constexpr uint32_t BOOT_CAL_MS = 15000; // automatic 15 s 3D compass calibration at startup
constexpr uint32_t SETTLE_MS = 2000;    // Madgwick fast-converge settle window after mag cal
constexpr uint32_t REF_MS    = 1000;    // time spent averaging the starting heading
constexpr float MAX_RATE_DPS = 360.0f;  // slew limit on reported yaw
constexpr float DIP_TOL      = 0.15f;   // allowed change in mag/gravity angle (cosine)
constexpr float GZ_DEADBAND  = 0.008f;  // rad/s (~0.46 deg/s) stationary yaw deadband
constexpr float ZUPT_GYRO_RAD = 0.014f; // rad/s (~0.8 deg/s) all-axes stationary threshold
constexpr uint32_t ZUPT_HOLD_MS = 200;  // ms at rest before engaging stationary bias trim
constexpr float YAW_REST_HYST_DEG = 0.15f; // ignore sub-0.15 deg jitter while stationary
constexpr float MAG_DECLINATION_DEG = 0.0f;
constexpr float RAD2DEG      = 57.29578f;
constexpr float D2R          = 0.0174533f;
constexpr uint32_t FUSION_INTERVAL_US  = 5000UL;   // ~200 Hz non-blocking fusion
constexpr uint32_t ATT_NOTIFY_MS       = 50UL;     // ~20 Hz push to Python
constexpr uint32_t DIAG_NOTIFY_CAL_MS  = 250UL;    // 4 Hz countdown during calibration
constexpr uint32_t DIAG_NOTIFY_IDLE_MS = 1000UL;   // 1 Hz diagnostics once ready

// HW-290 compass axes are rotated relative to the MPU6050 axes
#define MAG_MAP(rx, ry, rz, X, Y, Z) { (X) = (ry); (Y) = (rx); (Z) = -(rz); }

float q0 = 1.0f, q1 = 0.0f, q2 = 0.0f, q3 = 0.0f;
float absYaw = 0.0f;
float absYawReported = 0.0f;
float yawRelDeg = 0.0f;
float rollDeg = 0.0f;
float pitchDeg = 0.0f;

float gxBias = 0.0f, gyBias = 0.0f, gzBias = 0.0f;
float magMin[3] = { 1e9f, 1e9f, 1e9f };
float magMax[3] = { -1e9f, -1e9f, -1e9f };
float magOff[3] = { 0.0f, 0.0f, 0.0f };
float magScale[3] = { 1.0f, 1.0f, 1.0f };
float magRadius = 0.0f;
bool magCalibrated = false;
float lastMag[3] = { 0.0f, 0.0f, 0.0f };
bool haveLastMag = false;
int magRejects = 0, mpuFails = 0;
uint16_t recoveries = 0;
uint8_t magAddr = 0;
bool mpuOK = false;

unsigned long lastUs = 0;
unsigned long betaUntil = 0;
unsigned long calUntilMs = 0;
unsigned long lastAttSendMs = 0;
unsigned long lastDiagSendMs = 0;
unsigned long stationarySinceMs = 0;
bool wasCalibrating = false;
bool prevMissionReady = false;

// Reference-heading state (for reset_ref / get_status compatibility)
bool refLocked = false;
float refYaw = 0.0f, dipRef = 1.0f;
float sinSum = 0.0f, cosSum = 0.0f, dipSum = 0.0f;
int refN = 0, dipN = 0;
unsigned long refStart = 0xFFFFFFFFUL;
volatile bool resetReq = false;

inline int16_t rd16be() {
  uint8_t h = Wire.read();
  uint8_t l = Wire.read();
  return static_cast<int16_t>((h << 8) | l);
}

inline int16_t rd16le() {
  uint8_t l = Wire.read();
  uint8_t h = Wire.read();
  return static_cast<int16_t>((h << 8) | l);
}

inline float wrap180(float a) {
  while (a > 180.0f) a -= 360.0f;
  while (a < -180.0f) a += 360.0f;
  return a;
}

inline float wrap360(float a) {
  while (a >= 360.0f) a -= 360.0f;
  while (a < 0.0f) a += 360.0f;
  return a;
}

void wr(uint8_t addr, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

bool present(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

void initSensors() {
  wr(MPU_ADDR, 0x6B, 0x00);                   // wake
  wr(MPU_ADDR, 0x1A, 0x03);                   // ~44 Hz DLPF
  wr(MPU_ADDR, 0x37, 0x02);                   // bypass: compass visible on main bus
  delay(50);
  magAddr = 0;
  if (present(0x1E)) {                        // HMC5883L
    magAddr = 0x1E;
    wr(0x1E, 0x00, 0x78);
    wr(0x1E, 0x01, 0x20);
    wr(0x1E, 0x02, 0x00);
  } else if (present(0x0D)) {                 // QMC5883L
    magAddr = 0x0D;
    wr(0x0D, 0x0B, 0x01);
    wr(0x0D, 0x09, 0x1D);
  }
}

bool readMPU(float& ax, float& ay, float& az, float& gx, float& gy, float& gz) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, static_cast<uint8_t>(14)) != 14) return false;
  int16_t r[7];
  for (int i = 0; i < 7; i++) r[i] = rd16be();
  if ((r[0] == -1 && r[1] == -1 && r[2] == -1) ||
      (r[0] == 0 && r[1] == 0 && r[2] == 0)) {
    return false;
  }
  ax = r[0] / 16384.0f; ay = r[1] / 16384.0f; az = r[2] / 16384.0f;
  gx = r[4] / 131.0f;   gy = r[5] / 131.0f;   gz = r[6] / 131.0f;
  return true;
}

bool readMagRaw(float& x, float& y, float& z) {
  int16_t rx = 0, ry = 0, rz = 0;
  if (magAddr == 0x1E) {                      // HMC5883L: X, Z, Y big-endian
    Wire.beginTransmission(0x1E);
    Wire.write(0x03);
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom(static_cast<uint8_t>(0x1E), static_cast<uint8_t>(6)) != 6) return false;
    rx = rd16be();
    rz = rd16be();
    ry = rd16be();
    if (rx == -4096 || ry == -4096 || rz == -4096) return false;   // overflow marker
  } else if (magAddr == 0x0D) {               // QMC5883L: X, Y, Z little-endian
    Wire.beginTransmission(0x0D);
    Wire.write(0x00);
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom(static_cast<uint8_t>(0x0D), static_cast<uint8_t>(6)) != 6) return false;
    rx = rd16le();
    ry = rd16le();
    rz = rd16le();
    if (rx == -32768 || ry == -32768 || rz == -32768) return false;
  } else {
    return false;
  }

  if ((rx == -1 && ry == -1 && rz == -1) ||
      (rx == 0 && ry == 0 && rz == 0)) {
    return false;
  }

  float v[3];
  MAG_MAP(static_cast<float>(rx), static_cast<float>(ry), static_cast<float>(rz), v[0], v[1], v[2]);
  if (haveLastMag && magRejects < 20) {       // spike filter
    for (int i = 0; i < 3; i++) {
      if (fabsf(v[i] - lastMag[i]) > 1500.0f) {
        magRejects++;
        return false;
      }
    }
  }
  magRejects = 0;
  for (int i = 0; i < 3; i++) lastMag[i] = v[i];
  haveLastMag = true;
  x = v[0]; y = v[1]; z = v[2];
  return true;
}

// update = true only during the calibration window; afterwards calibration is frozen
void applyCal(float& x, float& y, float& z, bool update) {
  float v[3] = { x, y, z };
  if (update) {
    float avg = 0.0f, rng[3];
    for (int i = 0; i < 3; i++) {
      if (v[i] < magMin[i]) magMin[i] = v[i];
      if (v[i] > magMax[i]) magMax[i] = v[i];
      magOff[i] = (magMax[i] + magMin[i]) / 2.0f;
      rng[i] = (magMax[i] - magMin[i]) / 2.0f;
      avg += rng[i] / 3.0f;
    }
    for (int i = 0; i < 3; i++) magScale[i] = (rng[i] > 50.0f) ? (avg / rng[i]) : 1.0f;
    magRadius = avg;
  }
  x = (v[0] - magOff[0]) * magScale[0];
  y = (v[1] - magOff[1]) * magScale[1];
  z = (v[2] - magOff[2]) * magScale[2];
}

void madgwick(float gx, float gy, float gz, float ax, float ay, float az,
              float mx, float my, float mz, float dt, float beta) {
  float qDot1 = 0.5f * (-q1 * gx - q2 * gy - q3 * gz);
  float qDot2 = 0.5f * ( q0 * gx + q2 * gz - q3 * gy);
  float qDot3 = 0.5f * ( q0 * gy - q1 * gz + q3 * gx);
  float qDot4 = 0.5f * ( q0 * gz + q1 * gy - q2 * gx);

  float an = sqrtf(ax * ax + ay * ay + az * az);
  float mn = sqrtf(mx * mx + my * my + mz * mz);

  if (an > 0.0f && mn > 0.0f) {
    ax /= an; ay /= an; az /= an;
    mx /= mn; my /= mn; mz /= mn;

    float _2q0mx = 2.0f * q0 * mx, _2q0my = 2.0f * q0 * my, _2q0mz = 2.0f * q0 * mz;
    float _2q1mx = 2.0f * q1 * mx;
    float _2q0 = 2.0f * q0, _2q1 = 2.0f * q1, _2q2 = 2.0f * q2, _2q3 = 2.0f * q3;
    float _2q0q2 = 2.0f * q0 * q2, _2q2q3 = 2.0f * q2 * q3;
    float q0q0 = q0 * q0, q0q1 = q0 * q1, q0q2 = q0 * q2, q0q3 = q0 * q3;
    float q1q1 = q1 * q1, q1q2 = q1 * q2, q1q3 = q1 * q3;
    float q2q2 = q2 * q2, q2q3 = q2 * q3, q3q3 = q3 * q3;

    float hx = mx * q0q0 - _2q0my * q3 + _2q0mz * q2 + mx * q1q1 + _2q1 * my * q2 + _2q1 * mz * q3 - mx * q2q2 - mx * q3q3;
    float hy = _2q0mx * q3 + my * q0q0 - _2q0mz * q1 + _2q1mx * q2 - my * q1q1 + my * q2q2 + _2q2 * mz * q3 - my * q3q3;
    float _2bx = sqrtf(hx * hx + hy * hy);
    float _2bz = -_2q0mx * q2 + _2q0my * q1 + mz * q0q0 + _2q1mx * q3 - mz * q1q1 + _2q2 * my * q3 - mz * q2q2 + mz * q3q3;
    float _4bx = 2.0f * _2bx, _4bz = 2.0f * _2bz;

    float s0 = -_2q2 * (2.0f * q1q3 - _2q0q2 - ax) + _2q1 * (2.0f * q0q1 + _2q2q3 - ay)
      - _2bz * q2 * (_2bx * (0.5f - q2q2 - q3q3) + _2bz * (q1q3 - q0q2) - mx)
      + (-_2bx * q3 + _2bz * q1) * (_2bx * (q1q2 - q0q3) + _2bz * (q0q1 + q2q3) - my)
      + _2bx * q2 * (_2bx * (q0q2 + q1q3) + _2bz * (0.5f - q1q1 - q2q2) - mz);
    float s1 = _2q3 * (2.0f * q1q3 - _2q0q2 - ax) + _2q0 * (2.0f * q0q1 + _2q2q3 - ay)
      - 4.0f * q1 * (1.0f - 2.0f * q1q1 - 2.0f * q2q2 - az)
      + _2bz * q3 * (_2bx * (0.5f - q2q2 - q3q3) + _2bz * (q1q3 - q0q2) - mx)
      + (_2bx * q2 + _2bz * q0) * (_2bx * (q1q2 - q0q3) + _2bz * (q0q1 + q2q3) - my)
      + (_2bx * q3 - _4bz * q1) * (_2bx * (q0q2 + q1q3) + _2bz * (0.5f - q1q1 - q2q2) - mz);
    float s2 = -_2q0 * (2.0f * q1q3 - _2q0q2 - ax) + _2q3 * (2.0f * q0q1 + _2q2q3 - ay)
      - 4.0f * q2 * (1.0f - 2.0f * q1q1 - 2.0f * q2q2 - az)
      + (-_4bx * q2 - _2bz * q0) * (_2bx * (0.5f - q2q2 - q3q3) + _2bz * (q1q3 - q0q2) - mx)
      + (_2bx * q1 + _2bz * q3) * (_2bx * (q1q2 - q0q3) + _2bz * (q0q1 + q2q3) - my)
      + (_2bx * q0 - _4bz * q2) * (_2bx * (q0q2 + q1q3) + _2bz * (0.5f - q1q1 - q2q2) - mz);
    float s3 = _2q1 * (2.0f * q1q3 - _2q0q2 - ax) + _2q2 * (2.0f * q0q1 + _2q2q3 - ay)
      + (-_4bx * q3 + _2bz * q1) * (_2bx * (0.5f - q2q2 - q3q3) + _2bz * (q1q3 - q0q2) - mx)
      + (-_2bx * q0 + _2bz * q2) * (_2bx * (q1q2 - q0q3) + _2bz * (q0q1 + q2q3) - my)
      + _2bx * q1 * (_2bx * (q0q2 + q1q3) + _2bz * (0.5f - q1q1 - q2q2) - mz);

    float sn = sqrtf(s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3);
    if (sn > 0.0f) {
      qDot1 -= beta * s0 / sn; qDot2 -= beta * s1 / sn;
      qDot3 -= beta * s2 / sn; qDot4 -= beta * s3 / sn;
    }
  } else if (an > 0.0f) {
    // 6-DOF accel+gyro fallback when mag is uncalibrated, rejected, or absent
    ax /= an; ay /= an; az /= an;
    float _2q0 = 2.0f * q0, _2q1 = 2.0f * q1, _2q2 = 2.0f * q2, _2q3 = 2.0f * q3;
    float _4q0 = 4.0f * q0, _4q1 = 4.0f * q1, _4q2 = 4.0f * q2;
    float _8q1 = 8.0f * q1, _8q2 = 8.0f * q2;
    float q0q0 = q0 * q0, q1q1 = q1 * q1, q2q2 = q2 * q2, q3q3 = q3 * q3;

    float s0 = _4q0 * q2q2 + _2q2 * ax + _4q0 * q1q1 - _2q1 * ay;
    float s1 = _4q1 * q3q3 - _2q3 * ax + 4.0f * q0q0 * q1 - _2q0 * ay - _4q1 + _8q1 * q1q1 + _8q1 * q2q2 + _4q1 * az;
    float s2 = 4.0f * q0q0 * q2 + _2q0 * ax + _4q2 * q3q3 - _2q3 * ay - _4q2 + _8q2 * q1q1 + _8q2 * q2q2 + _4q2 * az;
    float s3 = 4.0f * q1q1 * q3 - _2q1 * ax + 4.0f * q2q2 * q3 - _2q2 * ay;

    float sn = sqrtf(s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3);
    if (sn > 0.0f) {
      qDot1 -= beta * s0 / sn; qDot2 -= beta * s1 / sn;
      qDot3 -= beta * s2 / sn; qDot4 -= beta * s3 / sn;
    }
  }

  q0 += qDot1 * dt; q1 += qDot2 * dt; q2 += qDot3 * dt; q3 += qDot4 * dt;
  float qn = sqrtf(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
  if (qn > 0.0f) {
    q0 /= qn; q1 /= qn; q2 /= qn; q3 /= qn;
  }
}

void measureGyroBias() {
  float sx = 0.0f, sy = 0.0f, sz = 0.0f, ax, ay, az, gx, gy, gz;
  int n = 0;
  for (int i = 0; i < 500; i++) {
    if (readMPU(ax, ay, az, gx, gy, gz)) {
      sx += gx; sy += gy; sz += gz;
      n++;
    }
    delay(4);
  }
  mpuOK = (n > 0);
  if (n > 0) {
    gxBias = sx / n; gyBias = sy / n; gzBias = sz / n;
  }
}

ImuDiag buildDiag(unsigned long nowMs, bool calibrating) {
  ImuDiag d{};
  d.mpuOK = mpuOK;
  d.magAddr = magAddr;
  d.recoveries = recoveries;
  d.magRadius = magRadius;
  d.refLocked = refLocked;
  d.refYaw = refYaw;
  d.calibrating = calibrating;
  d.missionReady = mpuOK && !calibrating && refLocked;

  if (!mpuOK) {
    d.phase = IMU_PHASE_FAULT;
    d.calRemainingMs = 0;
  } else if (calibrating) {
    d.phase = IMU_PHASE_MAG_CAL;
    long rem = static_cast<long>(calUntilMs - nowMs);
    d.calRemainingMs = (rem > 0) ? static_cast<uint16_t>(rem) : 0;
  } else if (!refLocked) {
    d.phase = IMU_PHASE_SETTLING;
    unsigned long lockEnd = refStart + REF_MS;
    long rem = (refStart != 0xFFFFFFFFUL) ? static_cast<long>(lockEnd - nowMs) : static_cast<long>(SETTLE_MS + REF_MS);
    d.calRemainingMs = (rem > 0) ? static_cast<uint16_t>(rem) : 0;
  } else {
    d.phase = IMU_PHASE_READY;
    d.calRemainingMs = 0;
  }
  return d;
}

}  // namespace

void imuBegin(ImuLogFn logFn, ImuDiagFn diagFn) {
  Wire.begin();
  Wire.setClock(100000);                      // slower I2C is more robust over jumper wires
  initSensors();

  if (diagFn) {
    ImuDiag gyroDiag{};
    gyroDiag.mpuOK = present(MPU_ADDR);
    gyroDiag.magAddr = magAddr;
    gyroDiag.phase = IMU_PHASE_GYRO_CAL;
    gyroDiag.calRemainingMs = 2000;
    gyroDiag.calibrating = true;
    gyroDiag.missionReady = false;
    diagFn(gyroDiag);
  }

  if (logFn) logFn("IMU: calibrating gyro bias (~2 s, keep rover still)...");
  measureGyroBias();

  if (BOOT_CAL_MS > 0 && magAddr != 0) {
    imuStartMagCal(BOOT_CAL_MS);
    if (logFn) logFn("IMU: auto 3D compass calibration started (15 s)...");
  } else {
    unsigned long nowMs = millis();
    calUntilMs = 0;
    wasCalibrating = false;
    magCalibrated = false;
    betaUntil = nowMs + SETTLE_MS;
    refStart = betaUntil;
    if (logFn) logFn("IMU: settling heading reference...");
  }
  lastUs = micros();
  prevMissionReady = false;
}

void imuRecalibrateGyro() {
  initSensors();
  measureGyroBias();
  unsigned long nowMs = millis();
  refLocked = false;
  sinSum = 0.0f; cosSum = 0.0f; dipSum = 0.0f;
  refN = 0; dipN = 0;
  betaUntil = nowMs + SETTLE_MS;
  refStart = betaUntil;
  prevMissionReady = false;
}

void imuStartMagCal(uint32_t durationMs) {
  if (durationMs < 3000) durationMs = 3000;
  if (durationMs > 30000) durationMs = 30000;
  for (int i = 0; i < 3; i++) {
    magMin[i] = 1e9f;
    magMax[i] = -1e9f;
  }
  magRadius = 0.0f;
  magCalibrated = false;
  haveLastMag = false;
  magRejects = 0;
  refLocked = false;
  sinSum = 0.0f; cosSum = 0.0f; dipSum = 0.0f;
  refN = 0; dipN = 0;
  refStart = 0xFFFFFFFFUL;
  calUntilMs = millis() + durationMs;
  wasCalibrating = true;
  betaUntil = calUntilMs;
  prevMissionReady = false;
}

void imuSkipMagCal() {
  unsigned long nowMs = millis();
  calUntilMs = 0;
  wasCalibrating = false;
  magCalibrated = (magRadius > 50.0f);
  refLocked = false;
  sinSum = 0.0f; cosSum = 0.0f; dipSum = 0.0f;
  refN = 0; dipN = 0;
  betaUntil = nowMs + SETTLE_MS;
  refStart = betaUntil;
  prevMissionReady = false;
}

float imuGetYaw() {
  return absYawReported;
}

float imuResetRef() {
  resetReq = true;
  return 1.0f;
}

void imuGetStatus(char* buf, size_t len) {
  if (!buf || len == 0) return;
  if (refLocked) {
    snprintf(buf, len, "mpu=%s mag=0x%X recoveries=%u radius=%.0f ref=%.1f READY",
             mpuOK ? "ok" : "FAIL", magAddr, recoveries, magRadius, refYaw);
  } else {
    snprintf(buf, len, "mpu=%s mag=0x%X recoveries=%u radius=%.0f ref=settling",
             mpuOK ? "ok" : "FAIL", magAddr, recoveries, magRadius);
  }
}

void imuGetMagCal(float offOut[3], float scaleOut[3], float* radiusOut) {
  if (offOut) {
    for (int i = 0; i < 3; i++) offOut[i] = magOff[i];
  }
  if (scaleOut) {
    for (int i = 0; i < 3; i++) scaleOut[i] = magScale[i];
  }
  if (radiusOut) *radiusOut = magRadius;
}

void imuTask(ImuAttitude* attOut, bool* attReady,
             ImuDiag* diagOut, bool* diagReady,
             bool* calDoneOut) {
  if (attReady) *attReady = false;
  if (diagReady) *diagReady = false;
  if (calDoneOut) *calDoneOut = false;

  unsigned long nowMs = millis();
  unsigned long nowUs = micros();
  bool calibrating = (calUntilMs > 0) && (static_cast<long>(calUntilMs - nowMs) > 0);
  uint32_t diagPeriod = (calibrating || !refLocked) ? DIAG_NOTIFY_CAL_MS : DIAG_NOTIFY_IDLE_MS;

  if (nowUs - lastUs < FUSION_INTERVAL_US) {
    if (nowMs - lastDiagSendMs >= diagPeriod && diagOut && diagReady) {
      lastDiagSendMs = nowMs;
      *diagOut = buildDiag(nowMs, calibrating);
      *diagReady = true;
    }
    return;
  }
  float dt = (nowUs - lastUs) / 1e6f;
  lastUs = nowUs;
  if (dt <= 0.0f || dt > 0.1f) dt = 0.005f;

  float ax = 0.0f, ay = 0.0f, az = 0.0f, rawGx = 0.0f, rawGy = 0.0f, rawGz = 0.0f;
  mpuOK = readMPU(ax, ay, az, rawGx, rawGy, rawGz);
  if (!mpuOK) {
    if (++mpuFails >= 50) {
      initSensors();
      recoveries++;
      mpuFails = 0;
    }
    if (nowMs - lastDiagSendMs >= DIAG_NOTIFY_CAL_MS && diagOut && diagReady) {
      lastDiagSendMs = nowMs;
      *diagOut = buildDiag(nowMs, calibrating);
      *diagReady = true;
    }
    return;
  }
  mpuFails = 0;

  float gx = (rawGx - gxBias) * D2R;
  float gy = (rawGy - gyBias) * D2R;
  float gz = (rawGz - gzBias) * D2R;
  if (fabsf(gz) < GZ_DEADBAND) gz = 0.0f;

  // Accel norm & shake gate
  float an = sqrtf(ax * ax + ay * ay + az * az);
  bool accelOK = fabsf(an - 1.0f) <= 0.3f;

  // 3-axis stationary ZUPT: eliminate resting gyro drift & adapt bias slowly
  bool restNow = (fabsf(gx) < ZUPT_GYRO_RAD) &&
                 (fabsf(gy) < ZUPT_GYRO_RAD) &&
                 (fabsf(gz) < ZUPT_GYRO_RAD) &&
                 (fabsf(an - 1.0f) < 0.06f);
  bool stationary = false;
  if (restNow) {
    if (stationarySinceMs == 0) stationarySinceMs = nowMs;
    if (nowMs - stationarySinceMs >= ZUPT_HOLD_MS) {
      stationary = true;
      gx = 0.0f; gy = 0.0f; gz = 0.0f;
      if (refLocked) {
        // Slowly track thermal gyro bias drift while stationary
        gxBias += 0.002f * (rawGx - gxBias);
        gyBias += 0.002f * (rawGy - gyBias);
        gzBias += 0.002f * (rawGz - gzBias);
      }
    }
  } else {
    stationarySinceMs = 0;
  }

  if (!accelOK) { ax = 0.0f; ay = 0.0f; az = 0.0f; }

  if (wasCalibrating && !calibrating) {
    calUntilMs = 0;
    magCalibrated = (magRadius > 50.0f);
    betaUntil = nowMs + SETTLE_MS;
    refStart = betaUntil;                     // start averaging heading after convergence
    if (calDoneOut) *calDoneOut = true;
  }
  wasCalibrating = calibrating;
  float beta = (static_cast<long>(betaUntil - nowMs) > 0) ? BETA_START : BETA_RUN;

  float mx = 0.0f, my = 0.0f, mz = 0.0f;
  bool magOK = false;
  if (readMagRaw(mx, my, mz)) {
    applyCal(mx, my, mz, calibrating);
    // Only fuse magnetometer once calibrated (or during calibration); uncalibrated mag causes yaw drift!
    if (calibrating || magCalibrated) {
      float mn = sqrtf(mx * mx + my * my + mz * mz);
      magOK = (mn > 0.0f);
      if (!calibrating && magRadius > 0.0f && (mn < 0.5f * magRadius || mn > 1.5f * magRadius)) {
        magOK = false;                        // magnitude disturbance
      }
      // dip check: angle between mag and gravity must stay near the reference
      if (magOK && accelOK && mn > 0.0f) {
        float dip = (ax * mx + ay * my + az * mz) / (an * mn);
        if (refLocked) {
          if (fabsf(dip - dipRef) > DIP_TOL) magOK = false;
        } else if (!calibrating && nowMs >= refStart) {
          dipSum += dip;
          dipN++;
        }
      }
    }
  }
  if (!magOK) { mx = 0.0f; my = 0.0f; mz = 0.0f; }  // clean 6-DOF gyro+accel fallback

  madgwick(gx, gy, gz, ax, ay, az, mx, my, mz, dt, beta);

  if (!isfinite(q0 + q1 + q2 + q3)) { q0 = 1.0f; q1 = 0.0f; q2 = 0.0f; q3 = 0.0f; }

  float y = YAW_SIGN * atan2f(2.0f * (q0 * q3 + q1 * q2), 1.0f - 2.0f * (q2 * q2 + q3 * q3)) * RAD2DEG;
  if (isfinite(y)) absYaw = wrap360(y + MAG_DECLINATION_DEG);

  // Slew-limited North-referenced yaw [0, 360) with stationary jitter hysteresis
  float absDelta = wrap180(absYaw - absYawReported);
  if (!(stationary && refLocked && fabsf(absDelta) < YAW_REST_HYST_DEG)) {
    float maxStep = MAX_RATE_DPS * dt;
    if (absDelta >  maxStep) absDelta =  maxStep;
    if (absDelta < -maxStep) absDelta = -maxStep;
    absYawReported = wrap360(absYawReported + absDelta);
  }

  float rRad = atan2f(2.0f * (q0 * q1 + q2 * q3), 1.0f - 2.0f * (q1 * q1 + q2 * q2));
  float sinP = 2.0f * (q0 * q2 - q3 * q1);
  if (sinP > 1.0f) sinP = 1.0f;
  if (sinP < -1.0f) sinP = -1.0f;
  float pRad = asinf(sinP);
  if (isfinite(rRad)) rollDeg = rRad * RAD2DEG;
  if (isfinite(pRad)) pitchDeg = pRad * RAD2DEG;

  // manual "set zero" reference
  if (resetReq) {
    resetReq = false;
    refYaw = absYaw;
    refLocked = true;
    yawRelDeg = 0.0f;
  }

  // automatic lock of the starting heading & magnetic dip angle
  if (!refLocked && !calibrating && nowMs >= refStart) {
    float r = absYaw * D2R;
    sinSum += sinf(r);
    cosSum += cosf(r);
    refN++;
    if (nowMs - refStart >= REF_MS && refN > 20) {
      refYaw = wrap360(atan2f(sinSum, cosSum) / D2R);
      if (dipN > 10) dipRef = dipSum / dipN;
      refLocked = true;
    }
  }

  if (refLocked) {
    yawRelDeg = wrap180(absYawReported - refYaw);
  }

  ImuDiag curDiag = buildDiag(nowMs, calibrating);
  bool readyEdge = (curDiag.missionReady != prevMissionReady);
  prevMissionReady = curDiag.missionReady;

  if ((readyEdge || (nowMs - lastDiagSendMs >= diagPeriod)) && diagOut && diagReady) {
    lastDiagSendMs = nowMs;
    *diagOut = curDiag;
    *diagReady = true;
  }

  if (nowMs - lastAttSendMs >= ATT_NOTIFY_MS && attOut && attReady) {
    lastAttSendMs = nowMs;
    attOut->yaw = absYawReported;
    attOut->roll = rollDeg;
    attOut->pitch = pitchDeg;
    *attReady = true;
  }
}
