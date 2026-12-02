#include "buzzer.h"

#include <Arduino.h>

#if ENABLE_BUZZER

Buzzer buzzer(BUZZER_PIN, BUZZER_IS_PASSIVE, BUZZER_DEFAULT_FREQ_HZ);

Buzzer::Buzzer(uint8_t pin, bool isPassive, uint16_t defaultFreqHz)
    : pin_(pin),
      isPassive_(isPassive),
      defaultFreqHz_(defaultFreqHz),
      active_(false),
      mode_(Mode::IDLE),
      inGap_(false),
      phaseStartMs_(0),
      currentOnMs_(0),
      currentOffMs_(0),
      remainingBeeps_(0),
      patternOnMs_(0),
      patternOffMs_(0),
      patternFreqHz_(defaultFreqHz),
      melodyNotes_(nullptr),
      melodyCount_(0),
      melodyIndex_(0),
      melodyRepeat_(false) {}

void Buzzer::init() {
  pinMode(pin_, OUTPUT);
  off();
}

void Buzzer::on(uint16_t freqHz) {
  mode_ = Mode::CONTINUOUS;
  inGap_ = false;
  applyOutput(true, freqHz);
}

void Buzzer::off() {
  mode_ = Mode::IDLE;
  inGap_ = false;
  remainingBeeps_ = 0;
  melodyNotes_ = nullptr;
  melodyCount_ = 0;
  melodyIndex_ = 0;
  applyOutput(false, defaultFreqHz_);
}

void Buzzer::beep(uint32_t durationMs, uint16_t freqHz) {
  playPattern(1, durationMs, 0, freqHz);
}

void Buzzer::playPattern(uint8_t count,
                         uint32_t onMs,
                         uint32_t offMs,
                         uint16_t freqHz) {
  if (count == 0 || onMs == 0) {
    off();
    return;
  }
  mode_ = Mode::PATTERN;
  remainingBeeps_ = count;
  patternOnMs_ = onMs;
  patternOffMs_ = offMs;
  patternFreqHz_ = freqHz;
  startTimedStep(patternFreqHz_, patternOnMs_, patternOffMs_);
}

void Buzzer::playMelody(const BuzzerNote* notes, size_t count, bool repeat) {
  if (notes == nullptr || count == 0) {
    off();
    return;
  }
  mode_ = Mode::MELODY;
  melodyNotes_ = notes;
  melodyCount_ = count;
  melodyIndex_ = 0;
  melodyRepeat_ = repeat;

  const BuzzerNote& first = melodyNotes_[0];
  startTimedStep(first.freqHz, first.durationMs, first.pauseAfterMs);
}

void Buzzer::update() {
  if (mode_ != Mode::PATTERN && mode_ != Mode::MELODY) {
    return;
  }

  const uint32_t now = millis();
  if (!inGap_) {
    if (now - phaseStartMs_ >= currentOnMs_) {
      applyOutput(false, defaultFreqHz_);
      advanceAfterNoteOff(now);
    }
  } else if (now - phaseStartMs_ >= currentOffMs_) {
    inGap_ = false;
    startNextStep(now);
  }
}

void Buzzer::startTimedStep(uint16_t freqHz, uint32_t onMs, uint32_t offMs) {
  inGap_ = false;
  phaseStartMs_ = millis();
  currentOnMs_ = onMs;
  currentOffMs_ = offMs;
  applyOutput(freqHz > 0 && onMs > 0, freqHz);
}

void Buzzer::advanceAfterNoteOff(uint32_t now) {
  bool hasNext = false;
  if (mode_ == Mode::PATTERN) {
    --remainingBeeps_;
    hasNext = (remainingBeeps_ > 0);
  } else if (mode_ == Mode::MELODY) {
    ++melodyIndex_;
    if (melodyIndex_ >= melodyCount_) {
      if (melodyRepeat_) {
        melodyIndex_ = 0;
        hasNext = true;
      }
    } else {
      hasNext = true;
    }
  }

  if (!hasNext) {
    off();
    return;
  }

  if (currentOffMs_ > 0) {
    inGap_ = true;
    phaseStartMs_ = now;
  } else {
    startNextStep(now);
  }
}

void Buzzer::startNextStep(uint32_t now) {
  if (mode_ == Mode::PATTERN) {
    phaseStartMs_ = now;
    currentOnMs_ = patternOnMs_;
    currentOffMs_ = patternOffMs_;
    applyOutput(patternFreqHz_ > 0 && patternOnMs_ > 0, patternFreqHz_);
  } else if (mode_ == Mode::MELODY && melodyNotes_ != nullptr) {
    const BuzzerNote& note = melodyNotes_[melodyIndex_];
    phaseStartMs_ = now;
    currentOnMs_ = note.durationMs;
    currentOffMs_ = note.pauseAfterMs;
    applyOutput(note.freqHz > 0 && note.durationMs > 0, note.freqHz);
  }
}

void Buzzer::applyOutput(bool active, uint16_t freqHz) {
  active_ = active;
  if (isPassive_) {
    if (active) {
      tone(pin_, freqHz);
    } else {
      noTone(pin_);
    }
  } else {
    digitalWrite(pin_, active ? HIGH : LOW);
  }
}

#endif  // ENABLE_BUZZER
