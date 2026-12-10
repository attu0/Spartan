#include "Arduino_RouterBridge.h"
#include "Arduino_LED_Matrix.h"
#include "Animation.h"
#include "arm_control.h"
#include "imu_sensor.h"
#include "gps_sensor.h"

Arduino_LED_Matrix matrix;

// Robotic arm stepper speed in steps/sec (tested default: 50.0). Updated via Control Panel Save to Code.
float armSpeedDefaultSps = 50.0f; // [CONTROL_PANEL_ARM_SPEED_SPS]

// ============================================================
// BRIDGE RPC WRAPPERS (Arm X/Y/Z+A, Speed, IMU)
// ============================================================

void set_motor_x(int direction)          { armSetMotorX(direction); }
void stop_motor_x()                      { armStopMotorX(); }
int  get_motor_x()                       { return armGetMotorX(); }

void set_motor_y(int direction)          { armSetMotorY(direction); }
void stop_motor_y()                      { armStopMotorY(); }
int  get_motor_y()                       { return armGetMotorY(); }

void set_joint_za(int direction)         { armSetJointZA(direction); }
void stop_joint_za()                     { armStopJointZA(); }
int  get_joint_za()                      { return armGetJointZA(); }

void stop_all()                          { armStopAll(); }

void set_arm_speed(int speedSps)         { armSetSpeed(static_cast<float>(speedSps)); }
int  get_arm_speed()                     { return static_cast<int>(armGetSpeed()); }

static void monitorLog(const char* msg) {
  Monitor.println(msg);
}

static void notifyImuDiag(const ImuDiag& diag) {
  Bridge.notify("imu_diag",
                diag.mpuOK ? 1 : 0,
                static_cast<int>(diag.magAddr),
                static_cast<long>(diag.recoveries),
                diag.magRadius,
                static_cast<int>(diag.phase),
                static_cast<long>(diag.calRemainingMs),
                diag.missionReady ? 1 : 0);
}

void recalibrate_imu_gyro() { imuRecalibrateGyro(); }
float get_yaw()             { return imuGetYaw(); }
float reset_ref()           { return imuResetRef(); }

String get_status() {
  char buf[128];
  imuGetStatus(buf, sizeof(buf));
  return String(buf);
}

void start_mag_cal(int durationMs) {
  uint32_t ms = (durationMs > 0) ? static_cast<uint32_t>(durationMs) : 15000UL;
  imuStartMagCal(ms);
}

void skip_mag_cal() {
  imuSkipMagCal();
}

// ============================================================
// NON-BLOCKING TASKS
// ============================================================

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
    notifyImuDiag(diag);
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

static void matrixTask() {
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

// ============================================================
// SETUP & LOOP
// ============================================================

void setup() {
  Bridge.begin();   // must come first, before any Bridge.provide()
  Monitor.begin();

  matrix.begin();
  matrix.loadFrame(animation[0]);

  armBegin(armSpeedDefaultSps);

  // ---- Arm joints (AccelStepper X, Y, Z+A) ----
  Bridge.provide("set_motor_x", set_motor_x);
  Bridge.provide("stop_motor_x", stop_motor_x);
  Bridge.provide("get_motor_x", get_motor_x);

  Bridge.provide("set_motor_y", set_motor_y);
  Bridge.provide("stop_motor_y", stop_motor_y);
  Bridge.provide("get_motor_y", get_motor_y);

  Bridge.provide("set_joint_za", set_joint_za);
  Bridge.provide("stop_joint_za", stop_joint_za);
  Bridge.provide("get_joint_za", get_joint_za);

  // Compatibility aliases for existing joint names
  Bridge.provide("set_joint_base", set_motor_x);
  Bridge.provide("stop_joint_base", stop_motor_x);
  Bridge.provide("set_end_effector_dir", set_motor_y);

  Bridge.provide("stop_all", stop_all);
  Bridge.provide("set_arm_speed", set_arm_speed);
  Bridge.provide("get_arm_speed", get_arm_speed);

  // IMU
  Bridge.provide("get_yaw", get_yaw);
  Bridge.provide("get_status", get_status);
  Bridge.provide("reset_ref", reset_ref);
  Bridge.provide("start_mag_cal", start_mag_cal);
  Bridge.provide("skip_mag_cal", skip_mag_cal);
  Bridge.provide("recalibrate_imu_gyro", recalibrate_imu_gyro);

  // Sensors last: auto-starts gyro bias (~2 s) + 15 s compass calibration
  gpsBegin();
  imuBegin(monitorLog, notifyImuDiag);
}

void loop() {
  armTask();
  sensorsTask();
  matrixTask();
}
