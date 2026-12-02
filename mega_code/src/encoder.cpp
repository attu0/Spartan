#include "encoder.h"

#include <Arduino.h>
#include "config.h"

#if ENABLE_ENCODERS

namespace {
void isrEncoder1() {
  encoder1.handleInterrupt();
}

void isrEncoder2() {
  encoder2.handleInterrupt();
}
}  // namespace

WheelEncoder encoder1({
    ENCODER1_A_PIN,
    ENCODER1_B_PIN,
    ENCODER1_REVERSE,
    ENCODER_USE_PULLUP,
    ENCODER_TRIGGER_MODE,
});

WheelEncoder encoder2({
    ENCODER2_A_PIN,
    ENCODER2_B_PIN,
    ENCODER2_REVERSE,
    ENCODER_USE_PULLUP,
    ENCODER_TRIGGER_MODE,
});

WheelEncoder::WheelEncoder(const EncoderConfig& config)
    : config_(config),
      ticks_(0),
      lastSampleTicks_(0),
      ticksPerSec_(0),
      lastSampleMs_(0),
      attached_(false) {}

bool WheelEncoder::init(void (*isr)()) {
  const uint8_t mode = config_.usePullup ? INPUT_PULLUP : INPUT;
  pinMode(config_.pinA, mode);
  if (config_.pinB != ENCODER_NO_PIN) {
    pinMode(config_.pinB, mode);
  }

  reset();

  const int interruptNum = digitalPinToInterrupt(config_.pinA);
  if (interruptNum == NOT_AN_INTERRUPT || isr == nullptr) {
    attached_ = false;
    return false;
  }

  attachInterrupt(interruptNum, isr, config_.triggerMode);
  attached_ = true;
  return true;
}

int32_t WheelEncoder::getTicks() const {
  const uint8_t sreg = SREG;
  cli();
  const int32_t copy = ticks_;
  SREG = sreg;
  return copy;
}

void WheelEncoder::reset() {
  const uint8_t sreg = SREG;
  cli();
  ticks_ = 0;
  SREG = sreg;

  lastSampleTicks_ = 0;
  ticksPerSec_ = 0;
  lastSampleMs_ = millis();
}

void WheelEncoder::update() {
  const uint32_t now = millis();
  const uint32_t elapsedMs = now - lastSampleMs_;
  if (elapsedMs < ENCODER_RATE_WINDOW_MS || elapsedMs == 0) {
    return;
  }

  const int32_t currentTicks = getTicks();
  const int32_t delta = currentTicks - lastSampleTicks_;
  ticksPerSec_ = (delta * 1000L) / static_cast<int32_t>(elapsedMs);
  lastSampleTicks_ = currentTicks;
  lastSampleMs_ = now;
}

void WheelEncoder::handleInterrupt() {
  int8_t step = 1;
  if (config_.pinB != ENCODER_NO_PIN) {
    const int aState = digitalRead(config_.pinA);
    const int bState = digitalRead(config_.pinB);
    step = (aState == bState) ? 1 : -1;
  }
  if (config_.reverseDirection) {
    step = -step;
  }
  ticks_ += step;
}

void encodersInit() {
  encoder1.init(isrEncoder1);
  encoder2.init(isrEncoder2);
}

void encodersReset() {
  encoder1.reset();
  encoder2.reset();
}

void encodersUpdate() {
  encoder1.update();
  encoder2.update();
}

#endif  // ENABLE_ENCODERS
