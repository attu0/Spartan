#include <Arduino.h>

#include "config.h"
#include "encoder.h"

namespace {

uint8_t passedCount = 0;
uint8_t failedCount = 0;
int32_t lastPrintedE1 = 0;
int32_t lastPrintedE2 = 0;
uint32_t lastStatusMs = 0;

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

void runEncoderChecks() {
  passedCount = 0;
  failedCount = 0;

  Serial.println(F("\n=== Wheel Encoder Component Test (Pins 20 & 21) ==="));
  encodersInit();

  check(encoder1.getPinA() == 20 && encoder2.getPinA() == 21,
        F("Encoder pins configured on 20 and 21"));
  check(encoder1.isAttached() && encoder2.isAttached(),
        F("Hardware interrupts attached cleanly"));
  check(encoder1.getTicks() == 0 && encoder2.getTicks() == 0,
        F("Initial encoder ticks are zero"));

  // Verify ISR handler increments and reset() clears cleanly.
  encoder1.handleInterrupt();
  encoder2.handleInterrupt();
  check(encoder1.getTicks() != 0 && encoder2.getTicks() != 0,
        F("ISR handler updates tick counters"));

  encodersReset();
  check(encoder1.getTicks() == 0 && encoder2.getTicks() == 0,
        F("encodersReset clears both counters"));

  lastPrintedE1 = 0;
  lastPrintedE2 = 0;
  lastStatusMs = millis();

  Serial.print(F("Summary: "));
  Serial.print(passedCount);
  Serial.print(F(" passed, "));
  Serial.print(failedCount);
  Serial.println(F(" failed."));
  Serial.println(F("Rotate wheels manually to see live counts. Send '0' to reset or 'r' to re-test."));
}

}  // namespace

void setup() {
  Serial.begin(SERIAL_BAUD_RATE);
  delay(100);
  runEncoderChecks();
}

void loop() {
  encodersUpdate();

  const int32_t e1 = encoder1.getTicks();
  const int32_t e2 = encoder2.getTicks();
  const uint32_t now = millis();
  if ((e1 != lastPrintedE1 || e2 != lastPrintedE2) && (now - lastStatusMs >= 100)) {
    lastPrintedE1 = e1;
    lastPrintedE2 = e2;
    lastStatusMs = now;
    Serial.print(F("E1(pin20)="));
    Serial.print(e1);
    Serial.print(F(" ("));
    Serial.print(encoder1.getTicksPerSec());
    Serial.print(F("/s) | E2(pin21)="));
    Serial.print(e2);
    Serial.print(F(" ("));
    Serial.print(encoder2.getTicksPerSec());
    Serial.println(F("/s)"));
  }

  if (Serial.available() > 0) {
    const int ch = Serial.read();
    if (ch == '0') {
      encodersReset();
      lastPrintedE1 = 0;
      lastPrintedE2 = 0;
      Serial.println(F("Counters reset to 0"));
    } else if (ch == 'r' || ch == 'R') {
      runEncoderChecks();
    }
  }
}
