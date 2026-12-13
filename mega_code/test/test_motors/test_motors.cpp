#include <Arduino.h>

#include "config.h"
#include "motor_driver.h"

namespace {

uint8_t passedCount = 0;
uint8_t failedCount = 0;

void check(bool condition, const __FlashStringHelper* label) {
  if (condition) {
    ++passedCount;
    Serial.print(F("[PASS] "));
  } else {
    ++failedCount;
    Serial.print(F("[FAIL] "));
  }
  Serial.println(label);
}

void runDriveStep(const __FlashStringHelper* label,
                  int16_t leftSpeed,
                  int16_t rightSpeed,
                  uint32_t runMs) {
  Serial.print(F("-> "));
  Serial.print(label);
  Serial.print(F(" (M1="));
  Serial.print(leftSpeed);
  Serial.print(F(", M2="));
  Serial.print(rightSpeed);
  Serial.println(F(")"));

  motorsSetSpeed(leftSpeed, rightSpeed);
  const uint32_t startMs = millis();
  uint32_t lastRefreshMs = startMs;
  while (millis() - startMs < runMs) {
    if (millis() - lastRefreshMs >= 200UL) {
      motorsSetSpeed(leftSpeed, rightSpeed);
      lastRefreshMs = millis();
    }
    motorsUpdate();
  }
  motorsStop();
  delay(500);
}

void runMotorTestSuite() {
  passedCount = 0;
  failedCount = 0;

  Serial.println(F("\n=== Motor Driver Component Test ==="));
  motorsInit();

  check(motor1.isEnabled() && motor2.isEnabled(), F("Drivers enabled after init"));
  check(motor1.getSpeed() == 0 && motor2.getSpeed() == 0, F("Initial speed is 0"));

  motorsSetSpeed(500, -500);
  check(motor1.getSpeed() == MAX_MOTOR_PWM, F("Motor 1 positive speed clamped"));
  check(motor2.getSpeed() == -static_cast<int16_t>(MAX_MOTOR_PWM),
        F("Motor 2 negative speed clamped"));

  motor1.setEnabled(false);
  check(!motor1.isEnabled() && motor1.getSpeed() == 0,
        F("Disabling Motor 1 forces stop"));
  motor1.setEnabled(true);

  motorsStop();
  check(motor1.getSpeed() == 0 && motor2.getSpeed() == 0,
        F("motorsStop resets both speeds to 0"));

#if MOTOR_CMD_TIMEOUT_MS > 0
  motor1.setEnabled(false);
  motor2.setEnabled(false);
  motorsSetSpeed(100, -100);
  const uint32_t wdStartMs = millis();
  bool wdTripped = false;
  while (millis() - wdStartMs < (MOTOR_CMD_TIMEOUT_MS + 50UL)) {
    if (motorsUpdate()) {
      wdTripped = true;
      break;
    }
  }
  check(wdTripped && motor1.getSpeed() == 0 && motor2.getSpeed() == 0,
        F("Watchdog stops motors after MOTOR_CMD_TIMEOUT_MS"));
  motor1.setEnabled(true);
  motor2.setEnabled(true);
#endif

  Serial.println(F("Starting hardware motion sequence in 2 s (keep wheels off ground)..."));
  delay(2000);

  const int16_t pwm = static_cast<int16_t>(DEFAULT_MOTOR_PWM);
  runDriveStep(F("Motor 1 (Left) Forward"), pwm, 0, 1500);
  runDriveStep(F("Motor 1 (Left) Reverse"), -pwm, 0, 1500);
  runDriveStep(F("Motor 2 (Right) Forward"), 0, pwm, 1500);
  runDriveStep(F("Motor 2 (Right) Reverse"), 0, -pwm, 1500);
  runDriveStep(F("Rover Forward"), pwm, pwm, 1500);
  runDriveStep(F("Rover Reverse"), -pwm, -pwm, 1500);
  runDriveStep(F("Rover Turn Left"), -pwm, pwm, 1500);
  runDriveStep(F("Rover Turn Right"), pwm, -pwm, 1500);

  motorsStop();
  Serial.print(F("Summary: "));
  Serial.print(passedCount);
  Serial.print(F(" passed, "));
  Serial.print(failedCount);
  Serial.println(F(" failed. Send 'r' to re-run."));
}

}  // namespace

void setup() {
  Serial.begin(SERIAL_BAUD_RATE);
  delay(100);
  runMotorTestSuite();
}

void loop() {
  motorsUpdate();
  if (Serial.available() > 0) {
    const int ch = Serial.read();
    if (ch == 'r' || ch == 'R') {
      runMotorTestSuite();
    }
  }
}
