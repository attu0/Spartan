#include <Arduino.h>

#include "buzzer.h"
#include "config.h"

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

void waitForBuzzerDone(uint32_t maxWaitMs) {
  const uint32_t startMs = millis();
  while (buzzer.isActive() && (millis() - startMs < maxWaitMs)) {
    buzzer.update();
  }
  // Allow full non-blocking pattern/melody gaps to finish cleanly.
  while (millis() - startMs < maxWaitMs) {
    buzzer.update();
  }
}

void runBuzzerTestSuite() {
  passedCount = 0;
  failedCount = 0;

  Serial.println(F("\n=== Buzzer Component Test ==="));
  buzzer.init();
  check(!buzzer.isActive(), F("Buzzer starts silent after init"));

  buzzer.on();
  check(buzzer.isActive(), F("buzzer.on() activates output"));
  delay(150);
  buzzer.off();
  check(!buzzer.isActive(), F("buzzer.off() silences output"));
  delay(200);

  Serial.println(F("-> Single 200 ms non-blocking beep"));
  buzzer.beep(200);
  check(buzzer.isActive(), F("buzzer.beep() activates immediately"));
  waitForBuzzerDone(300);
  check(!buzzer.isActive(), F("buzzer.beep() auto-stops after duration"));

  Serial.println(F("-> 3-beep pattern (120 ms ON / 100 ms OFF)"));
  buzzer.playPattern(3, 120, 100);
  waitForBuzzerDone(750);
  check(!buzzer.isActive(), F("3-beep pattern completes cleanly"));

  Serial.println(F("-> Power-on startup melody"));
  buzzer.playMelody(BUZZER_STARTUP_MELODY, BUZZER_STARTUP_MELODY_LEN, false);
  waitForBuzzerDone(2200);
  check(!buzzer.isActive(), F("Startup melody completes cleanly"));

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
  runBuzzerTestSuite();
}

void loop() {
  buzzer.update();
  if (Serial.available() > 0) {
    const int ch = Serial.read();
    if (ch == 'r' || ch == 'R') {
      runBuzzerTestSuite();
    }
  }
}
