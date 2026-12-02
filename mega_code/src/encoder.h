#pragma once

#include <stdint.h>

/**
 * Configuration for a single single-channel or quadrature wheel encoder.
 */
struct EncoderConfig {
  uint8_t pinA;
  uint8_t pinB;
  bool reverseDirection;
  bool usePullup;
  uint8_t triggerMode;
};

/**
 * Interrupt-driven wheel encoder counter with non-blocking rate calculation.
 */
class WheelEncoder {
 public:
  explicit WheelEncoder(const EncoderConfig& config);

  /** Configure GPIO pin(s) and attach the hardware interrupt on pinA. */
  bool init(void (*isr)());

  /** Atomically read total accumulated tick count. */
  int32_t getTicks() const;

  /** Atomically reset tick count and rate calculation baseline to zero. */
  void reset();

  /** Compute ticks/sec over ENCODER_RATE_WINDOW_MS; call once per loop(). */
  void update();

  /** Return most recent measured speed in ticks per second. */
  int32_t getTicksPerSec() const { return ticksPerSec_; }

  uint8_t getPinA() const { return config_.pinA; }
  uint8_t getPinB() const { return config_.pinB; }
  bool isAttached() const { return attached_; }

  /** ISR handler invoked by the static interrupt trampoline. */
  void handleInterrupt();

 private:
  EncoderConfig config_;
  volatile int32_t ticks_;
  int32_t lastSampleTicks_;
  int32_t ticksPerSec_;
  uint32_t lastSampleMs_;
  bool attached_;
};

extern WheelEncoder encoder1;
extern WheelEncoder encoder2;

/** Initialize both wheel encoders on interrupt pins 20 and 21. */
void encodersInit();

/** Reset both encoder counters to zero. */
void encodersReset();

/** Update tick-rate calculations for both encoders. */
void encodersUpdate();
