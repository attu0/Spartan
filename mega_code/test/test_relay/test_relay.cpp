#include <Arduino.h>

#include "config.h"
#include "relay.h"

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

void runRelayTestSuite() {
  passedCount = 0;
  failedCount = 0;

  Serial.println(F("\n=== Relay Component Test ==="));
  relay.init();
  check(relay.isOn() == RELAY_DEFAULT_ON, F("Relay matches RELAY_DEFAULT_ON after init"));
  delay(400);

  Serial.println(F("-> Relay ON (1000 ms)"));
  relay.set(true);
  check(relay.isOn(), F("relay.set(true) energizes relay"));
  delay(1000);

  Serial.println(F("-> Relay OFF (1000 ms)"));
  relay.set(false);
  check(!relay.isOn(), F("relay.set(false) de-energizes relay"));
  delay(1000);

  Serial.println(F("-> Relay toggle ON then OFF"));
  relay.toggle();
  check(relay.isOn(), F("First toggle turns relay ON"));
  delay(500);
  relay.toggle();
  check(!relay.isOn(), F("Second toggle turns relay OFF"));
  delay(500);

  Serial.println(F("-> Relay 500 ms non-blocking pulse"));
  relay.pulse(500);
  check(relay.isOn(), F("relay.pulse() turns relay ON immediately"));
  const uint32_t startMs = millis();
  while (millis() - startMs < 650) {
    relay.update();
  }
  check(!relay.isOn(), F("relay.pulse() auto-turns OFF after 500 ms"));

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
  runRelayTestSuite();
}

void loop() {
  relay.update();
  if (Serial.available() > 0) {
    const int ch = Serial.read();
    if (ch == 'r' || ch == 'R') {
      runRelayTestSuite();
    }
  }
}
