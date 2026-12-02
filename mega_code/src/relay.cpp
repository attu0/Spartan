#include "relay.h"

#include <Arduino.h>
#include "config.h"

#if ENABLE_RELAY

Relay relay(RELAY_PIN, RELAY_ACTIVE_LOW, RELAY_DEFAULT_ON);

Relay::Relay(uint8_t pin, bool activeLow, bool defaultOn)
    : pin_(pin),
      activeLow_(activeLow),
      defaultOn_(defaultOn),
      state_(defaultOn),
      timedPulse_(false),
      pulseStartMs_(0),
      pulseDurationMs_(0) {}

void Relay::init() {
  // Pre-load the output register before switching to OUTPUT to prevent boot chatter.
  writeState(defaultOn_);
  pinMode(pin_, OUTPUT);
}

void Relay::set(bool on) {
  timedPulse_ = false;
  writeState(on);
}

void Relay::toggle() {
  set(!state_);
}

void Relay::pulse(uint32_t durationMs) {
  if (durationMs == 0) {
    set(false);
    return;
  }
  pulseStartMs_ = millis();
  pulseDurationMs_ = durationMs;
  timedPulse_ = true;
  writeState(true);
}

void Relay::update() {
  if (timedPulse_ && (millis() - pulseStartMs_ >= pulseDurationMs_)) {
    set(false);
  }
}

void Relay::writeState(bool on) {
  state_ = on;
  const bool pinHigh = activeLow_ ? !on : on;
  digitalWrite(pin_, pinHigh ? HIGH : LOW);
}

#endif  // ENABLE_RELAY
