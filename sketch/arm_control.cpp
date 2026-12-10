#include "arm_control.h"

#include <Arduino.h>
#include <CNCShield.h>
#include <AccelStepper.h>

namespace {

// ============================================================
// CNC SHIELD V3 — X, Y, Z + A (4-stepper robotic arm, no servo)
//   X     : Base
//   Y     : End Effector / Wrist
//   Z + A : Shoulder (counter-rotating pair; A on D12/D13)
// ============================================================

CNCShield cnc_shield;

StepperMotor* motorX = nullptr;
StepperMotor* motorY = nullptr;
StepperMotor* motorZ = nullptr;

constexpr uint8_t A_STEP_PIN = 12;
constexpr uint8_t A_DIR_PIN  = 13;

// Safety backstop on the MCU: if Python stops refreshing mid-move, stop the arm.
constexpr unsigned long ARM_CMD_TIMEOUT_MS = 2000;

float armSpeedSps = 50.0f;  // Tested X/Y/Z/A speed in steps/sec

int directionX = 0;
int directionY = 0;
int directionZ = 0;
int directionA = 0;
unsigned long lastArmCmdMs = 0;

void xForward()  { if (motorX) motorX->step(CLOCKWISE); }
void xBackward() { if (motorX) motorX->step(COUNTER); }

void yForward()  { if (motorY) motorY->step(CLOCKWISE); }
void yBackward() { if (motorY) motorY->step(COUNTER); }

void zForward()  { if (motorZ) motorZ->step(CLOCKWISE); }
void zBackward() { if (motorZ) motorZ->step(COUNTER); }

AccelStepper stepperX(xForward, xBackward);
AccelStepper stepperY(yForward, yBackward);
AccelStepper stepperZ(zForward, zBackward);
AccelStepper stepperA(AccelStepper::DRIVER, A_STEP_PIN, A_DIR_PIN);

int clampDirection(int direction) {
  if (direction > 0) return 1;
  if (direction < 0) return -1;
  return 0;
}

void applyStepperSpeeds() {
  stepperX.setSpeed(directionX * armSpeedSps);
  stepperY.setSpeed(directionY * armSpeedSps);
  stepperZ.setSpeed(directionZ * armSpeedSps);
  stepperA.setSpeed(directionA * armSpeedSps);
}

}  // namespace

void armBegin(float speedSps) {
  pinMode(A_STEP_PIN, OUTPUT);
  pinMode(A_DIR_PIN, OUTPUT);

  cnc_shield.begin();

  motorX = cnc_shield.get_motor(0);
  motorY = cnc_shield.get_motor(1);
  motorZ = cnc_shield.get_motor(2);

  armSetSpeed(speedSps);
  armStopAll();
}

void armSetSpeed(float speedSps) {
  if (speedSps < 10.0f) speedSps = 10.0f;
  if (speedSps > 200.0f) speedSps = 200.0f;
  armSpeedSps = speedSps;

  stepperX.setMaxSpeed(armSpeedSps);
  stepperY.setMaxSpeed(armSpeedSps);
  stepperZ.setMaxSpeed(armSpeedSps);
  stepperA.setMaxSpeed(armSpeedSps);
  applyStepperSpeeds();
}

float armGetSpeed() {
  return armSpeedSps;
}

void armTask() {
  stepperX.runSpeed();
  stepperY.runSpeed();
  stepperZ.runSpeed();
  stepperA.runSpeed();

  bool moving = directionX || directionY || directionZ || directionA;
  if (moving && (millis() - lastArmCmdMs > ARM_CMD_TIMEOUT_MS)) {
    armStopAll();
  }
}

void armSetMotorX(int direction) {
  direction = clampDirection(direction);
  directionX = direction;
  if (direction != 0) lastArmCmdMs = millis();
  stepperX.setSpeed(directionX * armSpeedSps);
}

void armStopMotorX() {
  directionX = 0;
  stepperX.setSpeed(0);
}

int armGetMotorX() {
  return directionX;
}

void armSetMotorY(int direction) {
  direction = clampDirection(direction);
  directionY = direction;
  if (direction != 0) lastArmCmdMs = millis();
  stepperY.setSpeed(directionY * armSpeedSps);
}

void armStopMotorY() {
  directionY = 0;
  stepperY.setSpeed(0);
}

int armGetMotorY() {
  return directionY;
}

void armSetJointZA(int direction) {
  direction = clampDirection(direction);
  directionZ = direction;
  directionA = -direction;   // A always spins opposite to Z
  if (direction != 0) lastArmCmdMs = millis();
  stepperZ.setSpeed(directionZ * armSpeedSps);
  stepperA.setSpeed(directionA * armSpeedSps);
}

void armStopJointZA() {
  directionZ = 0;
  directionA = 0;
  stepperZ.setSpeed(0);
  stepperA.setSpeed(0);
}

int armGetJointZA() {
  return directionZ;
}

void armStopAll() {
  armStopMotorX();
  armStopMotorY();
  armStopJointZA();
}
