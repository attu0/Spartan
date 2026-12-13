#pragma once

#include <stdint.h>

/**
 * Pin and direction configuration for a single BTS7960 / IBT-2 motor driver.
 */
struct MotorConfig {
  uint8_t rpwmPin;
  uint8_t lpwmPin;
  uint8_t rEnPin;
  uint8_t lEnPin;
  bool reverseDirection;
};

/**
 * Non-blocking driver for a single bidirectional DC motor channel.
 */
class MotorDriver {
 public:
  explicit MotorDriver(const MotorConfig& config);

  /** Configure motor driver pins and enable outputs in a stopped state. */
  void init();

  /** Enable or disable the H-bridge driver channels (R_EN / L_EN). */
  void setEnabled(bool enabled);

  /** Set signed motor speed in [-255, +255] (clamped to MAX_MOTOR_PWM). */
  void setSpeed(int16_t speed);

  /** Immediately command zero PWM on both driver channels. */
  void stop();

  int16_t getSpeed() const { return currentSpeed_; }
  bool isEnabled() const { return enabled_; }
  const MotorConfig& getConfig() const { return config_; }

 private:
  void applyPwm(int16_t effectiveSpeed);

  MotorConfig config_;
  int16_t currentSpeed_;
  bool enabled_;
};

extern MotorDriver motor1;
extern MotorDriver motor2;

/** Initialize both motor drivers. */
void motorsInit();

/** Set speeds for Motor 1 and Motor 2 and refresh the safety watchdog timer. */
void motorsSetSpeed(int16_t m1Speed, int16_t m2Speed);

/** Stop both motors immediately. */
void motorsStop();

/** Periodic update (enforces MOTOR_CMD_TIMEOUT_MS if non-zero). Returns true if watchdog tripped. */
bool motorsUpdate();
