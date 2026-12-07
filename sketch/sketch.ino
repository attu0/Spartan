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
// CNC SHIELD
// ============================================================

CNCShield cnc_shield;

StepperMotor *motorX; // X-axis (Driver 1)
StepperMotor *motorY; // Y-axis (Driver 2)
StepperMotor *motorZ; // Z-axis (Driver 3 - Shoulder Side 1)

// ============================================================
// A AXIS — driven directly, bypassing CNCShield (library only
// supports 3 motors). Standard CNC Shield V3 A-axis pins.
// ============================================================

#define A_STEP_PIN 12
#define A_DIR_PIN  13

// ============================================================
// BASE AXIS (open-loop stepper direction; set spare pins if wired)
// ============================================================

#define BASE_STEP_PIN -1
#define BASE_DIR_PIN  -1

// ============================================================
// SERVO (180° positional, standard servo) — End Effector
// ============================================================

#define SERVO_PIN 9

const int SERVO_OPEN_ANGLE  = 0;
const int SERVO_CLOSE_ANGLE = 180;
const unsigned long END_EFF_STEP_MS = 25;

Servo gripperServo;
int servoAngle = 75;                // current angle, for UI/jogging state

// ============================================================
// MOTOR STEP TIMING (smaller = faster, in microseconds)
// ============================================================

const int STEP_DELAY_US = 1500;

unsigned long lastStepMicrosX = 0;
unsigned long lastStepMicrosY = 0;
unsigned long lastStepMicrosZ = 0;
unsigned long lastStepMicrosA = 0;
unsigned long lastStepMicrosBase = 0;
unsigned long lastEndEffMs = 0;

// ============================================================
// CURRENT MOTOR STATE (-1, 0, 1)
// ============================================================

int directionX = 0;
int directionY = 0;
int directionZ = 0;
int directionA = 0;
int directionBase = 0;
int directionE = 0;
int pumpState = 0;

// ============================================================
// IMU (HW-290: accel/gyro @0x68 + magnetometer @0x2C) + Madgwick
// Sends yaw/roll/pitch to main.py with Bridge.notify("att", ...)
// ============================================================

#define MPU 0x68
#define MAG 0x2C
const float MAG_SCALE = 3750.0;        // LSB/G at +-8 G
const uint32_t IMU_LOOP_MS = 20;       // 50 Hz fusion
const float RAD2DEG = 57.29578f;

// 1 = at boot, rotate the board through all orientations for 15 s (rover ignores
//     commands until it finishes).
// 0 = skip it and use the saved values below. Run once with 1, copy the numbers
//     printed on the Monitor into these arrays, then set this to 0.
#define IMU_CALIBRATE_MAG 1
const float MAG_OFFSET_SAVED[3] = {0, 0, 0};
const float MAG_SCALE_SAVED[3]  = {1, 1, 1};

Madgwick filter;

float gbias[3] = {0, 0, 0};
float mmin[3] = {1e9, 1e9, 1e9}, mmax[3] = {-1e9, -1e9, -1e9};
float moff[3] = {0, 0, 0}, msc[3] = {1, 1, 1};
float mraw[3] = {0, 0, 0};

void writeReg(uint8_t addr, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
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
    a[i] = s16be(b[2 * i], b[2 * i + 1]) / 16384.0;     // g
    g[i] = s16be(b[8 + 2 * i], b[9 + 2 * i]) / 131.0;   // deg/s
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

void imuBegin() {
  Monitor.begin();
  Wire.begin();
  Wire.setClock(400000);
  delay(200);

  writeReg(MPU, 0x6B, 0x00);           // wake
  writeReg(MPU, 0x6A, 0x00);           // master mode off
  writeReg(MPU, 0x37, 0x02);           // bypass so the mag is visible
  delay(10);
  writeReg(MAG, 0x0B, 0x08);           // +-8 G
  writeReg(MAG, 0x0A, 0xCF);           // continuous mode
  delay(50);

  // 1) gyro bias: keep the board still
  Monitor.println("Keep the board STILL for 2 s (gyro bias)...");
  float a[3], g[3], sum[3] = {0, 0, 0};
  for (int i = 0; i < 100; i++) {
    if (readIMU(a, g)) for (int k = 0; k < 3; k++) sum[k] += g[k];
    delay(20);
  }
  for (int k = 0; k < 3; k++) gbias[k] = sum[k] / 100.0;

  // 2) magnetometer calibration
#if IMU_CALIBRATE_MAG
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
#else
  for (int k = 0; k < 3; k++) { moff[k] = MAG_OFFSET_SAVED[k]; msc[k] = MAG_SCALE_SAVED[k]; }
#endif

  Monitor.print("mag offset: ");
  Monitor.print(moff[0], 3); Monitor.print(' ');
  Monitor.print(moff[1], 3); Monitor.print(' ');
  Monitor.println(moff[2], 3);
  Monitor.print("mag scale:  ");
  Monitor.print(msc[0], 3); Monitor.print(' ');
  Monitor.print(msc[1], 3); Monitor.print(' ');
  Monitor.println(msc[2], 3);

  // 3) Madgwick warm-up: hold still so it converges to the current orientation
  Monitor.println("Hold the board STILL again for 2 s (filter warm-up)...");
  filter.begin(1000.0 / IMU_LOOP_MS);
  delay(1500);
  readIMU(a, g);
  readMag();
  float wx, wy, wz;
  calibratedMag(wx, wy, wz);
  for (int i = 0; i < 3000; i++)
    filter.update(0, 0, 0, a[0], a[1], a[2], wx, wy, wz);

  Monitor.println("IMU running. Attitude is sent to main.py.");
}

// Called every pass of loop(). NON-blocking so the stepper pulsing keeps its timing.
void imuTask() {
  static uint32_t next = 0;
  static uint32_t n = 0;
  uint32_t nowMs = millis();
  if ((int32_t)(nowMs - next) < 0) return;                          // not due yet
  next = ((int32_t)(nowMs - next) > (int32_t)(2 * IMU_LOOP_MS))
           ? nowMs + IMU_LOOP_MS                                    // fell behind: resync
           : next + IMU_LOOP_MS;

  float a[3], g[3];
  if (!readIMU(a, g)) return;
  readMag();
  float cx, cy, cz;
  calibratedMag(cx, cy, cz);

  // gyro in deg/s, accel in g, mag normalised internally by the filter
  filter.update(g[0] - gbias[0], g[1] - gbias[1], g[2] - gbias[2],
                a[0], a[1], a[2], cx, cy, cz);

  if (++n % 3 == 0) {                                               // ~16 Hz to Python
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

  // Initialize the onboard 8x13 LED matrix
  matrix.begin();

  // Load the animation sequence into the matrix buffer
  matrix.loadSequence(animation);

  pinMode(A_STEP_PIN, OUTPUT);
  pinMode(A_DIR_PIN, OUTPUT);
  digitalWrite(A_STEP_PIN, LOW);
  digitalWrite(A_DIR_PIN, LOW);

  if (BASE_STEP_PIN >= 0 && BASE_DIR_PIN >= 0) {
    pinMode(BASE_STEP_PIN, OUTPUT);
    pinMode(BASE_DIR_PIN, OUTPUT);
    digitalWrite(BASE_STEP_PIN, LOW);
    digitalWrite(BASE_DIR_PIN, LOW);
  }

  cnc_shield.begin();
  cnc_shield.enable(); // Enables all 4 drivers (Pin 8 LOW)

  motorX = cnc_shield.get_motor(0);
  motorY = cnc_shield.get_motor(1);
  motorZ = cnc_shield.get_motor(2);

  gripperServo.attach(SERVO_PIN);
  gripperServo.write(servoAngle);

  Bridge.provide("set_motor_x", set_motor_x);
  Bridge.provide("set_motor_y", set_motor_y);

  Bridge.provide("set_joint_base", set_joint_base);
  Bridge.provide("stop_joint_base", stop_joint_base);

  Bridge.provide("set_joint_za", set_joint_za);
  Bridge.provide("stop_joint_za", stop_joint_za);
  Bridge.provide("get_joint_za", get_joint_za);

  Bridge.provide("set_end_effector_dir", set_end_effector_dir);

  Bridge.provide("stop_motor_x", stop_motor_x);
  Bridge.provide("stop_motor_y", stop_motor_y);

  Bridge.provide("stop_all", stop_all);

  Bridge.provide("get_motor_x", get_motor_x);
  Bridge.provide("get_motor_y", get_motor_y);

  Bridge.provide("set_servo_angle", set_servo_angle);
  Bridge.provide("get_servo_angle", get_servo_angle);

  // Compatibility wrappers for high-level rover commands
  Bridge.provide("drive", bridge_drive);
  Bridge.provide("arm", bridge_arm);
  Bridge.provide("pump", bridge_pump);

  // Sensors last: the IMU gyro-bias / mag-calibration / warm-up below takes a few seconds,
  // and the motor handlers above are already registered by then.
  gpsBegin();
  imuBegin();
}

// ============================================================
// MAIN LOOP — must run continuously to pulse steps
// ============================================================

void loop() {

  // Sensors first: GPS bytes must be drained often, and the IMU is paced with millis().
  gpsTask();
  imuTask();

  // Plays through one iteration of the loaded sequence using the per-frame delay (500 ms)
  matrix.playSequence();

  unsigned long now = micros();

  if (directionX != 0 && (now - lastStepMicrosX >= (unsigned long)STEP_DELAY_US)) {
    lastStepMicrosX = now;
    motorX->step();
  }

  if (directionY != 0 && (now - lastStepMicrosY >= (unsigned long)STEP_DELAY_US)) {
    lastStepMicrosY = now;
    motorY->step();
  }

  if (directionZ != 0 && (now - lastStepMicrosZ >= (unsigned long)STEP_DELAY_US)) {
    lastStepMicrosZ = now;
    motorZ->step();
  }

  if (directionA != 0 && (now - lastStepMicrosA >= (unsigned long)STEP_DELAY_US)) {
    lastStepMicrosA = now;
    digitalWrite(A_STEP_PIN, HIGH);
    delayMicroseconds(10);
    digitalWrite(A_STEP_PIN, LOW);
  }

  if (BASE_STEP_PIN >= 0 && BASE_DIR_PIN >= 0 &&
      directionBase != 0 && (now - lastStepMicrosBase >= (unsigned long)STEP_DELAY_US)) {
    lastStepMicrosBase = now;
    digitalWrite(BASE_STEP_PIN, HIGH);
    delayMicroseconds(10);
    digitalWrite(BASE_STEP_PIN, LOW);
  }

  // Open-loop End Effector jogging: steps servo smoothly while joystick is held
  unsigned long nowMs = millis();
  if (directionE != 0 && (nowMs - lastEndEffMs >= END_EFF_STEP_MS)) {
    lastEndEffMs = nowMs;
    set_servo_angle(servoAngle + directionE * 2);
  }
}

// ============================================================
// SET MOTOR (direction: -1, 0, 1) — X and Y, independent
// ============================================================

void set_motor_x(int direction) {
  direction = clampDirection(direction);
  directionX = direction;
  if (directionX > 0) {
    motorX->set_dir(CLOCKWISE);
  } else if (directionX < 0) {
    motorX->set_dir(COUNTER);
  }
}

void set_motor_y(int direction) {
  direction = clampDirection(direction);
  directionY = direction;
  if (directionY > 0) {
    motorY->set_dir(CLOCKWISE);
  } else if (directionY < 0) {
    motorY->set_dir(COUNTER);
  }
}

// ============================================================
// BASE JOINT CONTROL (open-loop direction: -1, 0, 1)
// ============================================================

void set_joint_base(int direction) {
  directionBase = clampDirection(direction);
  if (BASE_DIR_PIN >= 0) {
    if (directionBase > 0) digitalWrite(BASE_DIR_PIN, HIGH);
    else if (directionBase < 0) digitalWrite(BASE_DIR_PIN, LOW);
  }
}

void stop_joint_base() {
  directionBase = 0;
}

// ============================================================
// JOINT CONTROL — Z and A face each other and must counter-
// rotate to move the shared link in one direction.
// ============================================================

void set_joint_za(int direction) {
  direction = clampDirection(direction);

  directionZ = direction;
  directionA = -direction;   // A always spins opposite to Z

  if (direction > 0) {
    motorZ->set_dir(CLOCKWISE);
    digitalWrite(A_DIR_PIN, LOW);   // Opposite of Z
  } else if (direction < 0) {
    motorZ->set_dir(COUNTER);
    digitalWrite(A_DIR_PIN, HIGH);  // Opposite of Z
  }
}

void stop_joint_za() {
  directionZ = 0;
  directionA = 0;
}

int get_joint_za() {
  return directionZ;
}

// ============================================================
// STOP INDIVIDUAL MOTORS (X, Y only — Z/A stop via joint)
// ============================================================

void stop_motor_x() {
  directionX = 0;
}

void stop_motor_y() {
  directionY = 0;
}

// ============================================================
// STOP ALL
// ============================================================

void stop_all() {
  stop_motor_x();
  stop_motor_y();
  stop_joint_base();
  stop_joint_za();
  directionE = 0;
  pumpState = 0;
}

// ============================================================
// GET STATE
// ============================================================

int get_motor_x() { return directionX; }
int get_motor_y() { return directionY; }

// ============================================================
// SERVO CONTROL (180° positional gripper)
// ============================================================

void set_servo_angle(int angle) {
  if (angle < 0) angle = 0;
  if (angle > 180) angle = 180;
  servoAngle = angle;
  gripperServo.write(servoAngle);
}

void set_end_effector_dir(int direction) {
  directionE = clampDirection(direction);
}

int get_servo_angle() {
  return servoAngle;
}

// ============================================================
// HIGH-LEVEL BRIDGE WRAPPERS
// ============================================================

void bridge_drive(float left, float right) {
  int dirL = (left > 0.15f) ? 1 : ((left < -0.15f) ? -1 : 0);
  int dirR = (right > 0.15f) ? 1 : ((right < -0.15f) ? -1 : 0);
  set_motor_x(dirL);
  set_motor_y(dirR);
}

void bridge_arm(int base, int shoulder, int elbow) {
  (void)base;
  if (shoulder > 90) {
    set_joint_za(1);
  } else if (shoulder < 90) {
    set_joint_za(-1);
  } else {
    stop_joint_za();
  }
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