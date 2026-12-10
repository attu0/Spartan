#include "Arduino_RouterBridge.h"
#include <CNCShield.h>
#include <Servo.h>
#include "Arduino_LED_Matrix.h"
#include "Animation.h"
#include <Wire.h>
#include <MadgwickAHRS.h>
#include <TinyGPSPlus.h>

Arduino_LED_Matrix matrix;

// ============================================================
// ROBOTIC ARM — CNC SHIELD V3
//
// The web UI has three open-loop sliders (Base / Shoulder / End Effector).
// They map onto the same hardware the old Uno sketch used:
//
//   UI slider       CNC driver            old serial command
//   -------------   -------------------   ------------------
//   Base            X  (Driver 1)         B<steps>
//   End Effector    Y  (Driver 2, "hand") H<steps>
//   Shoulder        Z + A (Drivers 3+4)   U<steps>   (counter-rotating pair)
//
// main.py sends a direction (-1, 0, +1) every 100 ms while a slider is held
// (and once per step in Auto Sweep). The motor keeps stepping until it is
// told to stop, or until no command has arrived for ARM_CMD_TIMEOUT_MS.
// ============================================================

CNCShield cnc_shield;

StepperMotor *motorX; // Base      (Driver 1)
StepperMotor *motorY; // Hand      (Driver 2) -> UI "End Effector"
StepperMotor *motorZ; // Shoulder  (Driver 3, side 1)

// A axis (Driver 4, shoulder side 2) is driven directly: the CNCShield
// library only supports 3 motors. Standard CNC Shield V3 pins.
#define A_STEP_PIN 12
#define A_DIR_PIN  13

// If a slider moves its joint the wrong way, flip the matching flag to 1.
#define INVERT_BASE      0
#define INVERT_HAND      0
#define INVERT_SHOULDER  0

// 0 = UI "End Effector" slider drives the Y (hand) stepper, like the old
//     'H' command.
// 1 = UI "End Effector" slider jogs the D9 positional servo instead.
#define EE_USES_SERVO 0

// Servo on D9 (CNC shield X-limit header). Always attached; used as the
// End Effector only when EE_USES_SERVO = 1, otherwise via set_servo_angle().
#define SERVO_PIN 9
const unsigned long END_EFF_STEP_MS = 25;
Servo endEffectorServo;
int servoAngle = 75;

// Step interval in microseconds (smaller = faster). Same as the old sketch.
unsigned long stepDelayUs = 1500; // [CONTROL_PANEL_STEP_DELAY_US]

// Safety backstop on the MCU: if the Python side dies mid-move, stop the arm.
// Must be longer than the longest Auto Sweep step (1.4 s).
const unsigned long ARM_CMD_TIMEOUT_MS = 2000;

unsigned long lastStepMicrosBase = 0;
unsigned long lastStepMicrosHand = 0;
unsigned long lastStepMicrosShoulder = 0;
unsigned long lastEndEffMs = 0;
unsigned long lastArmCmdMs = 0;

// Current joint direction: -1, 0, +1
int directionBase = 0;
int directionHand = 0;
int directionShoulder = 0;
int directionE = 0;       // servo jog (only used when EE_USES_SERVO = 1)
int pumpState = 0;

// Forward declarations (Bridge.provide below references them before definition)
void set_joint_base(int direction);
void stop_joint_base();
void set_joint_hand(int direction);
void stop_joint_hand();
void set_joint_za(int direction);
void stop_joint_za();
int  get_joint_za();
void set_end_effector_dir(int direction);
void stop_all();
int  get_motor_x();
int  get_motor_y();
void set_servo_angle(int angle);
int  get_servo_angle();
void set_arm_step_delay(int delayUs);
int  get_arm_step_delay();
void bridge_drive(float left, float right);
void bridge_arm(int base, int shoulder, int elbow);
void bridge_pump(int on);
int  clampDirection(int direction);
void recalibrate_imu_gyro();
void set_imu_mode(int useMag);

// ============================================================
// IMU (HW-290: accel/gyro @0x68 + magnetometer @0x2C) + Madgwick
// Sends yaw/roll/pitch to main.py with Bridge.notify("att", ...)
// ============================================================

#define MPU 0x68
#define MAG 0x2C
const float MAG_SCALE = 3750.0;        // LSB/G at +-8 G
const uint32_t IMU_LOOP_MS = 20;       // 50 Hz fusion
const float RAD2DEG = 57.29578f;

// 0 = skip blocking 15 s 3D mag dance at boot (recommended for assembled rover)
// 1 = run 15 s boot mag calibration (only when board is separated & rotated in 3D)
#define IMU_CALIBRATE_MAG 0
const float MAG_OFFSET_SAVED[3] = {0, 0, 0};
const float MAG_SCALE_SAVED[3]  = {1, 1, 1};

Madgwick filter;

float gbias[3] = {0, 0, 0};
float mmin[3] = {1e9, 1e9, 1e9}, mmax[3] = {-1e9, -1e9, -1e9};
float moff[3] = {0, 0, 0}, msc[3] = {1, 1, 1};
float mraw[3] = {0, 0, 0};

bool imuHealthy = false;
bool magHealthy = false;
bool useMagMode = false;               // 6-DOF (gyro+accel) default avoids motor/chassis mag distortion
uint8_t consecutiveI2cErrors = 0;
uint32_t i2cErrorCount = 0;
uint32_t lastImuRecoveryMs = 0;
uint32_t lastImuDiagMs = 0;

bool writeReg(uint8_t addr, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

bool readRegs(uint8_t addr, uint8_t reg, uint8_t *buf, uint8_t n) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(addr, n) != n) return false;
  for (uint8_t i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}

int16_t s16be(uint8_t h, uint8_t l) { return (int16_t)((h << 8) | l); }
int16_t s16le(uint8_t l, uint8_t h) { return (int16_t)((h << 8) | l); }

float wrap360(float a) { while (a < 0) a += 360; while (a >= 360) a -= 360; return a; }

bool readIMU(float a[3], float g[3]) {
  uint8_t b[14];
  if (!readRegs(MPU, 0x3B, b, 14)) return false;
  for (int i = 0; i < 3; i++) {
    a[i] = s16be(b[2 * i], b[2 * i + 1]) / 16384.0f;    // g (+-2g)
    g[i] = s16be(b[8 + 2 * i], b[9 + 2 * i]) / 131.0f;  // deg/s (+-250 dps)
  }
  return true;
}

bool readMag() {                        // updates mraw only when new data is ready
  uint8_t st, m[6];
  if (!readRegs(MAG, 0x09, &st, 1) || !(st & 0x01)) return false;
  if (!readRegs(MAG, 0x01, m, 6)) return false;
  for (int i = 0; i < 3; i++) mraw[i] = s16le(m[2 * i], m[2 * i + 1]) / MAG_SCALE;
  return true;
}

void calibratedMag(float &cx, float &cy, float &cz) {
  cx = (mraw[0] - moff[0]) * msc[0];
  cy = (mraw[1] - moff[1]) * msc[1];
  cz = (mraw[2] - moff[2]) * msc[2];
}

bool imuInitSensors() {
  Wire.begin();
  Wire.setClock(100000);               // 100 kHz standard mode for EMI immunity on assembled chassis
  delay(20);

  if (!writeReg(MPU, 0x6B, 0x00)) { imuHealthy = false; return false; } // wake
  delay(10);
  bool ok = writeReg(MPU, 0x1A, 0x03)  // ~44 Hz DLPF rejects stepper/track vibration
         && writeReg(MPU, 0x1B, 0x00)  // gyro +-250 deg/s
         && writeReg(MPU, 0x1C, 0x00)  // accel +-2 g
         && writeReg(MPU, 0x6A, 0x00)  // master mode off
         && writeReg(MPU, 0x37, 0x02); // bypass so mag is visible
  imuHealthy = ok;
  if (!ok) return false;

  delay(10);
  magHealthy = writeReg(MAG, 0x0B, 0x08) && writeReg(MAG, 0x0A, 0xCF);
  return true;
}

void calibrateGyroBias() {
  float a[3], g[3], sum[3] = {0, 0, 0};
  int valid = 0;
  for (int i = 0; i < 50; i++) {
    if (readIMU(a, g)) {
      for (int k = 0; k < 3; k++) sum[k] += g[k];
      valid++;
    }
    delay(15);
  }
  if (valid > 0) {
    for (int k = 0; k < 3; k++) gbias[k] = sum[k] / valid;
  }
}

void warmUpFilter() {
  float a[3], g[3];
  filter.begin(1000.0f / IMU_LOOP_MS);
  if (readIMU(a, g)) {
    for (int i = 0; i < 200; i++) {
      filter.updateIMU(0, 0, 0, a[0], a[1], a[2]);
    }
  }
}

void imuBegin() {
  for (int attempt = 0; attempt < 3; attempt++) {
    if (imuInitSensors()) break;
    i2cErrorCount++;
    delay(50);
  }

  if (imuHealthy) {
    Monitor.println("IMU: calibrating gyro bias (keep still ~0.8 s)...");
    calibrateGyroBias();
  } else {
    Monitor.println("IMU: MPU6050 not detected at boot; will auto-retry in loop.");
  }

  for (int k = 0; k < 3; k++) { moff[k] = MAG_OFFSET_SAVED[k]; msc[k] = MAG_SCALE_SAVED[k]; }

#if IMU_CALIBRATE_MAG
  if (magHealthy) {
    Monitor.println("ROTATE the board in ALL directions for 15 s (mag calibration)...");
    uint32_t t0 = millis();
    while (millis() - t0 < 15000) {
      if (readMag()) {
        for (int k = 0; k < 3; k++) {
          if (mraw[k] < mmin[k]) mmin[k] = mraw[k];
          if (mraw[k] > mmax[k]) mmax[k] = mraw[k];
        }
      }
      delay(10);
    }
    float r[3], avg = 0;
    for (int k = 0; k < 3; k++) {
      moff[k] = (mmax[k] + mmin[k]) / 2;
      r[k] = (mmax[k] - mmin[k]) / 2;
      avg += r[k] / 3;
    }
    for (int k = 0; k < 3; k++) msc[k] = (r[k] > 0.01) ? avg / r[k] : 1.0;
  }
#endif

  warmUpFilter();
  Monitor.println("IMU task ready (50 Hz non-blocking).");
}

void recalibrate_imu_gyro() {
  if (!imuHealthy) {
    if (!imuInitSensors()) return;
  }
  calibrateGyroBias();
  warmUpFilter();
}

void set_imu_mode(int useMag) {
  useMagMode = (useMag != 0) && magHealthy;
}

// Called every pass of loop(). NON-blocking so stepper pulsing and IMU timing stay crisp.
void imuTask() {
  static uint32_t next = 0;
  static uint32_t n = 0;
  uint32_t nowMs = millis();

  if (nowMs - lastImuDiagMs >= 1000) {
    lastImuDiagMs = nowMs;
    Bridge.notify("imu_diag", imuHealthy ? 1 : 0, magHealthy ? 1 : 0, (long)i2cErrorCount, useMagMode ? 1 : 0);
  }

  if ((int32_t)(nowMs - next) < 0) return;                          // not due yet
  next = ((int32_t)(nowMs - next) > (int32_t)(2 * IMU_LOOP_MS))
           ? nowMs + IMU_LOOP_MS                                    // fell behind: resync
           : next + IMU_LOOP_MS;

  if (!imuHealthy) {
    if (nowMs - lastImuRecoveryMs >= 1000) {
      lastImuRecoveryMs = nowMs;
      if (imuInitSensors()) {
        calibrateGyroBias();
        warmUpFilter();
        consecutiveI2cErrors = 0;
      }
    }
    return;
  }

  float a[3], g[3];
  if (!readIMU(a, g)) {
    i2cErrorCount++;
    if (++consecutiveI2cErrors >= 10 && (nowMs - lastImuRecoveryMs >= 500)) {
      lastImuRecoveryMs = nowMs;
      consecutiveI2cErrors = 0;
      Wire.end();
      if (imuInitSensors()) {
        warmUpFilter();
      }
    }
    return;
  }
  consecutiveI2cErrors = 0;

  if (useMagMode && magHealthy && readMag()) {
    float cx, cy, cz;
    calibratedMag(cx, cy, cz);
    filter.update(g[0] - gbias[0], g[1] - gbias[1], g[2] - gbias[2],
                  a[0], a[1], a[2], cx, cy, cz);
  } else {
    filter.updateIMU(g[0] - gbias[0], g[1] - gbias[1], g[2] - gbias[2],
                     a[0], a[1], a[2]);
  }

  if (++n % 3 == 0) {                                               // ~16.7 Hz to Python
    float yaw   = wrap360(filter.getYawRadians() * RAD2DEG);
    float roll  = filter.getRollRadians() * RAD2DEG;
    float pitch = filter.getPitchRadians() * RAD2DEG;
    Bridge.notify("att", yaw, roll, pitch);
  }
}

// ============================================================
// GPS (NEO-6M on Serial1: D0 = RX, D1 = TX)
// Sends Bridge.notify("gps_update", lat, lng, sats, valid, chars) at 1 Hz
// ============================================================

TinyGPSPlus gps;
unsigned long lastGpsSend = 0;

void gpsBegin() {
  Serial1.begin(9600);
}

void gpsTask() {
  while (Serial1.available()) {
    gps.encode(Serial1.read());
  }

  if (millis() - lastGpsSend >= 1000) {
    lastGpsSend = millis();

    int valid = gps.location.isValid() ? 1 : 0;
    double lat = valid ? gps.location.lat() : 0.0;
    double lng = valid ? gps.location.lng() : 0.0;
    int sats = gps.satellites.isValid() ? (int)gps.satellites.value() : 0;
    long chars = (long)gps.charsProcessed();

    Bridge.notify("gps_update", lat, lng, sats, valid, chars);
  }
}

// ============================================================
// SETUP
// ============================================================

void setup() {
  Bridge.begin();   // must come first, before any Bridge.provide()
  Monitor.begin();

  // Onboard 8x13 LED matrix (non-blocking frame updates in matrixTask)
  matrix.begin();
  matrix.loadFrame(animation[0]);

  pinMode(A_STEP_PIN, OUTPUT);
  pinMode(A_DIR_PIN, OUTPUT);
  digitalWrite(A_STEP_PIN, LOW);
  digitalWrite(A_DIR_PIN, LOW);

  cnc_shield.begin();
  cnc_shield.enable(); // Enables all 4 drivers (Pin 8 LOW) — also holds the arm in place

  motorX = cnc_shield.get_motor(0);
  motorY = cnc_shield.get_motor(1);
  motorZ = cnc_shield.get_motor(2);

  endEffectorServo.attach(SERVO_PIN);
  endEffectorServo.write(servoAngle);

  // ---- Arm joints (these are what main.py calls for the UI sliders) ----
  Bridge.provide("set_joint_base", set_joint_base);
  Bridge.provide("stop_joint_base", stop_joint_base);

  Bridge.provide("set_joint_za", set_joint_za);          // shoulder (Z + A)
  Bridge.provide("stop_joint_za", stop_joint_za);
  Bridge.provide("get_joint_za", get_joint_za);

  Bridge.provide("set_end_effector_dir", set_end_effector_dir);

  // Raw per-axis access: X = base, Y = hand (handy for testing)
  Bridge.provide("set_motor_x", set_joint_base);
  Bridge.provide("stop_motor_x", stop_joint_base);
  Bridge.provide("get_motor_x", get_motor_x);
  Bridge.provide("set_motor_y", set_joint_hand);
  Bridge.provide("stop_motor_y", stop_joint_hand);
  Bridge.provide("get_motor_y", get_motor_y);

  Bridge.provide("stop_all", stop_all);

  Bridge.provide("set_servo_angle", set_servo_angle);
  Bridge.provide("get_servo_angle", get_servo_angle);
  Bridge.provide("set_arm_step_delay", set_arm_step_delay);
  Bridge.provide("get_arm_step_delay", get_arm_step_delay);
  Bridge.provide("recalibrate_imu_gyro", recalibrate_imu_gyro);
  Bridge.provide("set_imu_mode", set_imu_mode);

  // Compatibility wrappers
  Bridge.provide("drive", bridge_drive);   // no-op: rover is not on this board
  Bridge.provide("arm", bridge_arm);
  Bridge.provide("pump", bridge_pump);

  // Sensors last: IMU gyro-bias / mag-calibration / warm-up takes several
  // seconds (about 20 s with IMU_CALIBRATE_MAG = 1) during which no arm
  // command is served.
  gpsBegin();
  imuBegin();
}

// ============================================================
// MAIN LOOP — must run continuously to pulse steps
// ============================================================

void armTask() {
  unsigned long now = micros();

  // Base (X)
  if (directionBase != 0 && (now - lastStepMicrosBase >= stepDelayUs)) {
    lastStepMicrosBase = now;
    motorX->step();
  }

  // Hand / End Effector (Y)
  if (directionHand != 0 && (now - lastStepMicrosHand >= stepDelayUs)) {
    lastStepMicrosHand = now;
    motorY->step();
  }

  // Shoulder: Z and A pulse together so the pair never drifts out of step
  if (directionShoulder != 0 && (now - lastStepMicrosShoulder >= stepDelayUs)) {
    lastStepMicrosShoulder = now;
    motorZ->step();
    digitalWrite(A_STEP_PIN, HIGH);
    delayMicroseconds(10);
    digitalWrite(A_STEP_PIN, LOW);
  }

  unsigned long nowMs = millis();

  // Servo jog (only when the End Effector slider is mapped to the servo)
  if (directionE != 0 && (nowMs - lastEndEffMs >= END_EFF_STEP_MS)) {
    lastEndEffMs = nowMs;
    set_servo_angle(servoAngle + directionE * 2);
  }

  // MCU-side watchdog
  bool moving = directionBase || directionHand || directionShoulder || directionE;
  if (moving && (nowMs - lastArmCmdMs > ARM_CMD_TIMEOUT_MS)) {
    stop_all();
  }
}

void matrixTask() {
  static size_t frameIdx = 0;
  static unsigned long lastFrameMs = 0;
  constexpr size_t FRAME_COUNT = sizeof(animation) / sizeof(animation[0]);
  unsigned long nowMs = millis();
  if (nowMs - lastFrameMs >= animation[frameIdx][4]) {
    lastFrameMs = nowMs;
    frameIdx = (frameIdx + 1) % FRAME_COUNT;
    matrix.loadFrame(animation[frameIdx]);
  }
}

void loop() {
  // Sensors first: GPS bytes must be drained often, and IMU runs non-blocking at 50 Hz.
  gpsTask();
  imuTask();
  matrixTask();
  armTask();
}

// ============================================================
// JOINT CONTROL (direction: -1, 0, +1)
// Positive = CLOCKWISE, same convention as the old Uno sketch.
// ============================================================

static void setStepperDir(StepperMotor *m, int direction, bool invert) {
  bool cw = (direction > 0) != invert;
  m->set_dir(cw ? CLOCKWISE : COUNTER);
}

// Base (X axis) — UI "Base" slider
void set_joint_base(int direction) {
  direction = clampDirection(direction);
  if (direction != 0) {
    setStepperDir(motorX, direction, INVERT_BASE);
    lastArmCmdMs = millis();
  }
  directionBase = direction;
}

void stop_joint_base() {
  directionBase = 0;
}

// Hand (Y axis) — UI "End Effector" slider when EE_USES_SERVO = 0
void set_joint_hand(int direction) {
  direction = clampDirection(direction);
  if (direction != 0) {
    setStepperDir(motorY, direction, INVERT_HAND);
    lastArmCmdMs = millis();
  }
  directionHand = direction;
}

void stop_joint_hand() {
  directionHand = 0;
}

// Shoulder (Z + A) — UI "Shoulder" slider. Z and A face each other and
// must counter-rotate to move the shared link in one direction.
void set_joint_za(int direction) {
  direction = clampDirection(direction);
  if (direction != 0) {
    bool cw = (direction > 0) != INVERT_SHOULDER;
    motorZ->set_dir(cw ? CLOCKWISE : COUNTER);
    digitalWrite(A_DIR_PIN, cw ? LOW : HIGH);   // always opposite to Z
    lastArmCmdMs = millis();
  }
  directionShoulder = direction;
}

void stop_joint_za() {
  directionShoulder = 0;
}

int get_joint_za() {
  return directionShoulder;
}

// UI "End Effector" slider
void set_end_effector_dir(int direction) {
  direction = clampDirection(direction);
#if EE_USES_SERVO
  directionE = direction;
  if (direction != 0) lastArmCmdMs = millis();
#else
  set_joint_hand(direction);
#endif
}

// ============================================================
// STOP ALL / GET STATE
// ============================================================

void stop_all() {
  directionBase = 0;
  directionHand = 0;
  directionShoulder = 0;
  directionE = 0;
  pumpState = 0;
}

int get_motor_x() { return directionBase; }
int get_motor_y() { return directionHand; }

// ============================================================
// SERVO (D9, positional)
// ============================================================

void set_servo_angle(int angle) {
  if (angle < 0) angle = 0;
  if (angle > 180) angle = 180;
  servoAngle = angle;
  endEffectorServo.write(servoAngle);
}

int get_servo_angle() {
  return servoAngle;
}

void set_arm_step_delay(int delayUs) {
  if (delayUs < 600) delayUs = 600;
  if (delayUs > 5000) delayUs = 5000;
  stepDelayUs = static_cast<unsigned long>(delayUs);
}

int get_arm_step_delay() {
  return static_cast<int>(stepDelayUs);
}

// ============================================================
// HIGH-LEVEL BRIDGE WRAPPERS
// ============================================================

// The CNC shield now belongs to the arm, so rover "drive" does nothing here
// (it used to step X/Y, which are the arm's base and hand).
void bridge_drive(float left, float right) {
  (void)left;
  (void)right;
}

void bridge_arm(int base, int shoulder, int elbow) {
  set_joint_base(base > 90 ? 1 : (base < 90 ? -1 : 0));
  set_joint_za(shoulder > 90 ? 1 : (shoulder < 90 ? -1 : 0));
  set_servo_angle(elbow);
}

void bridge_pump(int on) {
  pumpState = (on != 0) ? 1 : 0;
}

// ============================================================
// HELPER
// ============================================================

int clampDirection(int direction) {
  if (direction > 0) return 1;
  if (direction < 0) return -1;
  return 0;
}