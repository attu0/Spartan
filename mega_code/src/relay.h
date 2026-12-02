#pragma once

#include <stdint.h>

/**
 * Polarity-aware, non-blocking driver for a single relay channel.
 */
class Relay {
 public:
  Relay(uint8_t pin, bool activeLow, bool defaultOn);

  /** Set safe initial output level before enabling OUTPUT mode. */
  void init();

  /** Energize (true) or de-energize (false) the relay. */
  void set(bool on);

  /** Flip the relay state and cancel any active timed pulse. */
  void toggle();

  /** Energize the relay for durationMs milliseconds without blocking. */
  void pulse(uint32_t durationMs);

  /** Poll timed pulse expiration; call once per loop(). */
  void update();

  bool isOn() const { return state_; }
  uint8_t getPin() const { return pin_; }
  bool isActiveLow() const { return activeLow_; }

 private:
  void writeState(bool on);

  uint8_t pin_;
  bool activeLow_;
  bool defaultOn_;
  bool state_;
  bool timedPulse_;
  uint32_t pulseStartMs_;
  uint32_t pulseDurationMs_;
};

extern Relay relay;
