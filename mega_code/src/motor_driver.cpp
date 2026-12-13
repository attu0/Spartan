#include "motor_driver.h"

#include <Arduino.h>
#include "config.h"

#if ENABLE_MOTORS

namespace {
uint32_t lastMotorCommandMs = 0;
}  // namespace

MotorDriver motor1({
    MOTOR1_RPWM_PIN,
    MOTOR1_LPWM_PIN,
    MOTOR1_R_EN_PIN,
    MOTOR1_L_EN_PIN,
    MOTOR1_REVERSE,
});

MotorDriver motor2({
    MOTOR2_RPWM_PIN,
    MOTOR2_LPWM_PIN,
    MOTOR2_R_EN_PIN,
    MOTOR2_L_EN_PIN,
    MOTOR2_REVERSE,
});

MotorDriver::MotorDriver(const MotorConfig& config)
    : config_(config), currentSpeed_(0), enabled_(false) {}

void MotorDriver::init() {
  pinMode(config_.rpwmPin, OUTPUT);
  pinMode(config_.lpwmPin, OUTPUT);
  pinMode(config_.rEnPin, OUTPUT);
  pinMode(config_.lEnPin, OUTPUT);

  stop();
  setEnabled(true);
}

void MotorDriver::setEnabled(bool enabled) {
  enabled_ = enabled;
  if (!enabled_) {
    stop();
  }
  const uint8_t level = enabled_ ? HIGH : LOW;
  digitalWrite(config_.rEnPin, level);
  digitalWrite(config_.lEnPin, level);
}

void MotorDriver::setSpeed(int16_t speed) {
  const int16_t maxPwm = static_cast<int16_t>(MAX_MOTOR_PWM);
  if (speed > maxPwm) {
    speed = maxPwm;
  } else if (speed < -maxPwm) {
    speed = -maxPwm;
  }

  currentSpeed_ = speed;
  if (!enabled_) {
    applyPwm(0);
    return;
  }

  const int16_t effectiveSpeed = config_.reverseDirection ? -speed : speed;
  applyPwm(effectiveSpeed);
}

void MotorDriver::stop() {
  currentSpeed_ = 0;
  applyPwm(0);
}

void MotorDriver::applyPwm(int16_t effectiveSpeed) {
  // Zero the inactive channel first before driving the active PWM channel.
  if (effectiveSpeed > 0) {
    analogWrite(config_.lpwmPin, 0);
    analogWrite(config_.rpwmPin, static_cast<uint8_t>(effectiveSpeed));
  } else if (effectiveSpeed < 0) {
    analogWrite(config_.rpwmPin, 0);
    analogWrite(config_.lpwmPin, static_cast<uint8_t>(-effectiveSpeed));
  } else {
    analogWrite(config_.rpwmPin, 0);
    analogWrite(config_.lpwmPin, 0);
  }
}

void motorsInit() {
  motor1.init();
  motor2.init();
  lastMotorCommandMs = millis();
}

void motorsSetSpeed(int16_t m1Speed, int16_t m2Speed) {
  motor1.setSpeed(m1Speed);
  motor2.setSpeed(m2Speed);
  lastMotorCommandMs = millis();
}

void motorsStop() {
  motor1.stop();
  motor2.stop();
  lastMotorCommandMs = millis();
}

bool motorsUpdate() {
#if MOTOR_CMD_TIMEOUT_MS > 0
  if ((motor1.getSpeed() != 0 || motor2.getSpeed() != 0) &&
      (millis() - lastMotorCommandMs >= MOTOR_CMD_TIMEOUT_MS)) {
    motorsStop();
    return true;
  }
#endif
  return false;
}

#endif  // ENABLE_MOTORS
