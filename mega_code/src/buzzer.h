#pragma once

#include <stddef.h>
#include <stdint.h>
#include "config.h"

/**
 * Non-blocking driver for an active or passive buzzer.
 * Supports continuous tone, timed beeps, repeated patterns, and melodies.
 */
class Buzzer {
 public:
  Buzzer(uint8_t pin, bool isPassive, uint16_t defaultFreqHz);

  /** Configure the buzzer pin and ensure it starts silent. */
  void init();

  /** Turn the buzzer on continuously until off() is called. */
  void on(uint16_t freqHz = BUZZER_DEFAULT_FREQ_HZ);

  /** Silence the buzzer immediately and cancel any active beep or melody. */
  void off();

  /** Start a single non-blocking timed beep for durationMs milliseconds. */
  void beep(uint32_t durationMs, uint16_t freqHz = BUZZER_DEFAULT_FREQ_HZ);

  /** Play count non-blocking beeps of onMs separated by offMs pauses. */
  void playPattern(uint8_t count,
                   uint32_t onMs,
                   uint32_t offMs,
                   uint16_t freqHz = BUZZER_DEFAULT_FREQ_HZ);

  /** Play a sequence of BuzzerNote entries non-blockingly. */
  void playMelody(const BuzzerNote* notes, size_t count, bool repeat = false);

  /** Poll active beep/melody timing; call once per loop(). */
  void update();

  bool isActive() const { return active_; }
  uint8_t getPin() const { return pin_; }

 private:
  enum class Mode : uint8_t { IDLE, CONTINUOUS, PATTERN, MELODY };

  void startTimedStep(uint16_t freqHz, uint32_t onMs, uint32_t offMs);
  void advanceAfterNoteOff(uint32_t now);
  void startNextStep(uint32_t now);
  void applyOutput(bool active, uint16_t freqHz);

  uint8_t pin_;
  bool isPassive_;
  uint16_t defaultFreqHz_;
  bool active_;
  Mode mode_;

  // Active timed-step state shared by PATTERN and MELODY
  bool inGap_;
  uint32_t phaseStartMs_;
  uint32_t currentOnMs_;
  uint32_t currentOffMs_;

  // PATTERN state
  uint8_t remainingBeeps_;
  uint32_t patternOnMs_;
  uint32_t patternOffMs_;
  uint16_t patternFreqHz_;

  // MELODY state
  const BuzzerNote* melodyNotes_;
  size_t melodyCount_;
  size_t melodyIndex_;
  bool melodyRepeat_;
};

extern Buzzer buzzer;
