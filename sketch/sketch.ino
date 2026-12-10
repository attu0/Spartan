#include "Arduino_RouterBridge.h"
#include <CNCShield.h>
#include <Servo.h>
#include "Arduino_LED_Matrix.h"
#include "Animation.h"
#include "imu_sensor.h"
#include "gps_sensor.h"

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
float get_yaw();
float reset_ref();
String get_status();
void start_mag_cal(int durationMs);

// ============================================================
// SENSORS (IMU & GPS modules in imu_sensor.* and gps_sensor.*)
// ============================================================

static void monitorLog(const char* msg) {
  Monitor.println(msg);
}

void recalibrate_imu_gyro() {
  imuRecalibrateGyro();
}

float get_yaw() {
  return imuGetYaw();
}

float reset_ref() {
  return imuResetRef();
}

String get_status() {
  char buf[128];
  imuGetStatus(buf, sizeof(buf));
  return String(buf);
}

void start_mag_cal(int durationMs) {
  uint32_t ms = (durationMs > 0) ? static_cast<uint32_t>(durationMs) : 15000UL;
  imuStartMagCal(ms);
}

static void sensorsTask() {
  GpsReading gpsOut;
  if (gpsTask(&gpsOut)) {
    Bridge.notify("gps_update", gpsOut.lat, gpsOut.lng, gpsOut.sats, gpsOut.valid, gpsOut.chars);
  }

  ImuAttitude att;
  ImuDiag diag;
  bool attReady = false;
  bool diagReady = false;
  bool calDone = false;
  imuTask(&att, &attReady, &diag, &diagReady, &calDone);
  if (diagReady) {
    Bridge.notify("imu_diag",
                  diag.mpuOK ? 1 : 0,
                  static_cast<int>(diag.magAddr),
                  static_cast<long>(diag.recoveries),
                  diag.magRadius,
                  diag.calibrating ? 1 : 0);
  }
  if (calDone) {
    float off[3], scl[3], rad = 0.0f;
    imuGetMagCal(off, scl, &rad);
    char msg[128];
    snprintf(msg, sizeof(msg),
             "MAG CAL DONE: off={%.1f, %.1f, %.1f} scale={%.3f, %.3f, %.3f} radius=%.0f",
             off[0], off[1], off[2], scl[0], scl[1], scl[2], rad);
    Monitor.println(msg);
    Bridge.notify("mag_cal_done", off[0], off[1], off[2], scl[0], scl[1], scl[2], rad);
  }
  if (attReady) {
    Bridge.notify("att", att.yaw, att.roll, att.pitch);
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
  Bridge.provide("get_yaw", get_yaw);
  Bridge.provide("get_status", get_status);
  Bridge.provide("reset_ref", reset_ref);
  Bridge.provide("start_mag_cal", start_mag_cal);
  Bridge.provide("recalibrate_imu_gyro", recalibrate_imu_gyro);

  // Compatibility wrappers
  Bridge.provide("drive", bridge_drive);   // no-op: rover is not on this board
  Bridge.provide("arm", bridge_arm);
  Bridge.provide("pump", bridge_pump);

  // Sensors last: ~2 s gyro bias init (non-blocking loop starts immediately after)
  gpsBegin();
  imuBegin(monitorLog);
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
  sensorsTask();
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