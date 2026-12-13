#include <Arduino.h>
#include <ctype.h>
#include <stdlib.h>
#include <string.h>

#include "config.h"

#if ENABLE_MOTORS
#include "motor_driver.h"
#endif

#if ENABLE_BUZZER
#include "buzzer.h"
#endif

#if ENABLE_RELAY
#include "relay.h"
#endif

#if ENABLE_ENCODERS
#include "encoder.h"
#endif

// ============================================================================
// Adding a New Sensor / Module:
//   1. Add `#define ENABLE_MY_SENSOR 1` and pin constants in `src/config.h`.
//   2. Create `src/my_sensor.h` and `src/my_sensor.cpp` with `init()` / `update()`.
//   3. Include and call them under `#if ENABLE_MY_SENSOR` in `setup()` & `loop()`.
// ============================================================================

namespace {

#if ENABLE_SERIAL_CONTROL
constexpr size_t CMD_BUFFER_SIZE = 64;
char cmdBuffer[CMD_BUFFER_SIZE];
size_t cmdLength = 0;

void toUpperInPlace(char* str) {
  for (; *str != '\0'; ++str) {
    *str = static_cast<char>(toupper(static_cast<unsigned char>(*str)));
  }
}

bool isDelimiter(char ch) {
  return ch == ' ' || ch == '\t' || ch == ',';
}

char* nextToken(char** cursor) {
  char* p = *cursor;
  while (*p != '\0' && isDelimiter(*p)) {
    ++p;
  }
  if (*p == '\0') {
    *cursor = p;
    return nullptr;
  }
  char* token = p;
  while (*p != '\0' && !isDelimiter(*p)) {
    ++p;
  }
  if (*p != '\0') {
    *p = '\0';
    ++p;
  }
  *cursor = p;
  return token;
}

bool parseInt16(const char* text, int16_t* outValue) {
  if (text == nullptr || *text == '\0') {
    return false;
  }
  char* endPtr = nullptr;
  long parsed = strtol(text, &endPtr, 10);
  if (*endPtr != '\0' || parsed < -32768L || parsed > 32767L) {
    return false;
  }
  *outValue = static_cast<int16_t>(parsed);
  return true;
}

void printHelp() {
  Serial.println(F("ASCII Commands:"));
#if ENABLE_MOTORS
  Serial.println(F("  o <pwm1> <pwm2>              Open-loop diff drive (-255..255)"));
  Serial.println(F("  fwd|rev|left|right [pwm]     Rover motion shortcuts"));
  Serial.println(F("  s | stop                     Stop both motors"));
#endif
#if ENABLE_RELAY
  Serial.println(F("  r <1|0|t> | r p <ms>         Relay ON / OFF / toggle / pulse"));
#endif
#if ENABLE_BUZZER
  Serial.println(F("  b <1|0|s> | b p <ms>         Buzzer ON / OFF / startup / beep"));
#endif
#if ENABLE_ENCODERS
  Serial.println(F("  e | e 0                      Read encoder ticks/rate or reset"));
#endif
  Serial.println(F("  status | help"));
}

void printStatus() {
  Serial.println(F("=== Module Status ==="));
#if ENABLE_MOTORS
  Serial.print(F("Motors: ENABLED | M1(L)="));
  Serial.print(motor1.getSpeed());
  Serial.print(F(" (rev="));
  Serial.print(MOTOR1_REVERSE ? F("true") : F("false"));
  Serial.print(F(") | M2(R)="));
  Serial.print(motor2.getSpeed());
  Serial.print(F(" (rev="));
  Serial.print(MOTOR2_REVERSE ? F("true") : F("false"));
  Serial.print(F(") | watchdog="));
#if MOTOR_CMD_TIMEOUT_MS > 0
  Serial.print(MOTOR_CMD_TIMEOUT_MS);
  Serial.println(F("ms"));
#else
  Serial.println(F("disabled"));
#endif
#else
  Serial.println(F("Motors: DISABLED"));
#endif

#if ENABLE_BUZZER
  Serial.print(F("Buzzer: ENABLED (pin="));
  Serial.print(buzzer.getPin());
  Serial.print(F(", active="));
  Serial.print(buzzer.isActive() ? F("ON") : F("OFF"));
  Serial.println(F(")"));
#else
  Serial.println(F("Buzzer: DISABLED"));
#endif

#if ENABLE_RELAY
  Serial.print(F("Relay: ENABLED (pin="));
  Serial.print(relay.getPin());
  Serial.print(F(", activeLow="));
  Serial.print(relay.isActiveLow() ? F("true") : F("false"));
  Serial.print(F(", state="));
  Serial.print(relay.isOn() ? F("ON") : F("OFF"));
  Serial.println(F(")"));
#else
  Serial.println(F("Relay: DISABLED"));
#endif

#if ENABLE_ENCODERS
  Serial.print(F("Encoders: ENABLED | E1(pin"));
  Serial.print(encoder1.getPinA());
  Serial.print(F(")="));
  Serial.print(encoder1.getTicks());
  Serial.print(F(" ("));
  Serial.print(encoder1.getTicksPerSec());
  Serial.print(F("/s) | E2(pin"));
  Serial.print(encoder2.getPinA());
  Serial.print(F(")="));
  Serial.print(encoder2.getTicks());
  Serial.print(F(" ("));
  Serial.print(encoder2.getTicksPerSec());
  Serial.println(F("/s)"));
#else
  Serial.println(F("Encoders: DISABLED"));
#endif
}

#if ENABLE_MOTORS
void printMotorAck() {
  Serial.print(F("OK: O "));
  Serial.print(motor1.getSpeed());
  Serial.print(' ');
  Serial.println(motor2.getSpeed());
}

bool handleMotorCommand(const char* op, char** rest) {
  if (strcmp(op, "S") == 0 || strcmp(op, "STOP") == 0) {
    motorsStop();
    printMotorAck();
    return true;
  }

  if (strcmp(op, "O") == 0) {
    const char* tok1 = nextToken(rest);
    const char* tok2 = nextToken(rest);
    int16_t pwm1 = 0;
    int16_t pwm2 = 0;
    if (!parseInt16(tok1, &pwm1) || !parseInt16(tok2, &pwm2) ||
        nextToken(rest) != nullptr) {
      Serial.println(F("ERR: Use o <pwm1> <pwm2>"));
      return true;
    }
    motorsSetSpeed(pwm1, pwm2);
    printMotorAck();
    return true;
  }

  const bool isFwd = (strcmp(op, "FWD") == 0);
  const bool isRev = (strcmp(op, "REV") == 0);
  const bool isLeft = (strcmp(op, "LEFT") == 0);
  const bool isRight = (strcmp(op, "RIGHT") == 0);
  if (isFwd || isRev || isLeft || isRight) {
    int16_t spd = DEFAULT_MOTOR_PWM;
    const char* tok = nextToken(rest);
    if (tok != nullptr) {
      if (!parseInt16(tok, &spd) || spd < 0 || nextToken(rest) != nullptr) {
        Serial.println(F("ERR: Speed must be 0..255"));
        return true;
      }
    }
    if (isFwd) {
      motorsSetSpeed(spd, spd);
    } else if (isRev) {
      motorsSetSpeed(-spd, -spd);
    } else if (isLeft) {
      motorsSetSpeed(-spd, spd);
    } else {
      motorsSetSpeed(spd, -spd);
    }
    printMotorAck();
    return true;
  }

  return false;
}
#endif  // ENABLE_MOTORS

#if ENABLE_BUZZER
bool handleBuzzerCommand(const char* op, char** rest) {
  if (strcmp(op, "B") != 0) {
    return false;
  }
  const char* arg = nextToken(rest);
  if (arg == nullptr) {
    Serial.println(F("ERR: Use b <1|0|s> or b p <ms>"));
    return true;
  }

  if (strcmp(arg, "1") == 0 || strcmp(arg, "ON") == 0) {
    buzzer.on();
    Serial.println(F("OK: B 1"));
    return true;
  }
  if (strcmp(arg, "0") == 0 || strcmp(arg, "OFF") == 0) {
    buzzer.off();
    Serial.println(F("OK: B 0"));
    return true;
  }
  if (strcmp(arg, "S") == 0 || strcmp(arg, "STARTUP") == 0) {
    buzzer.playMelody(BUZZER_STARTUP_MELODY,
                      BUZZER_STARTUP_MELODY_LEN,
                      BUZZER_STARTUP_REPEAT);
    Serial.println(F("OK: B STARTUP"));
    return true;
  }
  if (strcmp(arg, "P") == 0) {
    int16_t durationMs = 0;
    if (!parseInt16(nextToken(rest), &durationMs) || durationMs < 0) {
      Serial.println(F("ERR: Use b p <ms>"));
      return true;
    }
    buzzer.beep(static_cast<uint32_t>(durationMs));
    Serial.print(F("OK: B P "));
    Serial.println(durationMs);
    return true;
  }

  Serial.println(F("ERR: Use b <1|0|s> or b p <ms>"));
  return true;
}
#endif  // ENABLE_BUZZER

#if ENABLE_RELAY
bool handleRelayCommand(const char* op, char** rest) {
  if (strcmp(op, "R") != 0) {
    return false;
  }
  const char* arg = nextToken(rest);
  if (arg == nullptr) {
    Serial.println(F("ERR: Use r <1|0|t> or r p <ms>"));
    return true;
  }

  if (strcmp(arg, "1") == 0 || strcmp(arg, "ON") == 0) {
    relay.set(true);
    Serial.println(F("OK: R 1"));
    return true;
  }
  if (strcmp(arg, "0") == 0 || strcmp(arg, "OFF") == 0) {
    relay.set(false);
    Serial.println(F("OK: R 0"));
    return true;
  }
  if (strcmp(arg, "T") == 0 || strcmp(arg, "TOGGLE") == 0) {
    relay.toggle();
    Serial.print(F("OK: R "));
    Serial.println(relay.isOn() ? 1 : 0);
    return true;
  }
  if (strcmp(arg, "P") == 0) {
    int16_t durationMs = 0;
    if (!parseInt16(nextToken(rest), &durationMs) || durationMs < 0) {
      Serial.println(F("ERR: Use r p <ms>"));
      return true;
    }
    relay.pulse(static_cast<uint32_t>(durationMs));
    Serial.print(F("OK: R P "));
    Serial.println(durationMs);
    return true;
  }

  Serial.println(F("ERR: Use r <1|0|t> or r p <ms>"));
  return true;
}
#endif  // ENABLE_RELAY

#if ENABLE_ENCODERS
bool handleEncoderCommand(const char* op, char** rest) {
  if (strcmp(op, "E") != 0) {
    return false;
  }
  const char* arg = nextToken(rest);
  if (arg == nullptr) {
    Serial.print(F("OK: E "));
    Serial.print(encoder1.getTicks());
    Serial.print(' ');
    Serial.print(encoder2.getTicks());
    Serial.print(' ');
    Serial.print(encoder1.getTicksPerSec());
    Serial.print(' ');
    Serial.println(encoder2.getTicksPerSec());
    return true;
  }
  if (strcmp(arg, "0") == 0 || strcmp(arg, "RESET") == 0) {
    encodersReset();
    Serial.println(F("OK: E RESET"));
    return true;
  }

  Serial.println(F("ERR: Use e or e 0"));
  return true;
}
#endif  // ENABLE_ENCODERS

void dispatchCommand(char* cmd) {
  toUpperInPlace(cmd);
  char* cursor = cmd;
  const char* op = nextToken(&cursor);
  if (op == nullptr) {
    return;
  }

  if (strcmp(op, "HELP") == 0 || strcmp(op, "?") == 0) {
    printHelp();
    return;
  }
  if (strcmp(op, "STATUS") == 0) {
    printStatus();
    return;
  }

#if ENABLE_MOTORS
  if (handleMotorCommand(op, &cursor)) {
    return;
  }
#endif

#if ENABLE_RELAY
  if (handleRelayCommand(op, &cursor)) {
    return;
  }
#endif

#if ENABLE_BUZZER
  if (handleBuzzerCommand(op, &cursor)) {
    return;
  }
#endif

#if ENABLE_ENCODERS
  if (handleEncoderCommand(op, &cursor)) {
    return;
  }
#endif

  Serial.print(F("ERR: Unknown command '"));
  Serial.print(op);
  Serial.println(F("' (type help)"));
}

void pollSerialCommands() {
  while (Serial.available() > 0) {
    const char ch = static_cast<char>(Serial.read());
    if (ch == '\r' || ch == '\n') {
      if (cmdLength > 0) {
        cmdBuffer[cmdLength] = '\0';
        dispatchCommand(cmdBuffer);
        cmdLength = 0;
      }
    } else if (cmdLength < CMD_BUFFER_SIZE - 1) {
      cmdBuffer[cmdLength++] = ch;
    }
  }
}
#endif  // ENABLE_SERIAL_CONTROL

}  // namespace

void setup() {
  Serial.begin(SERIAL_BAUD_RATE);
  delay(100);

#if ENABLE_MOTORS
  motorsInit();
#endif

#if ENABLE_BUZZER
  buzzer.init();
  if (BUZZER_STARTUP_ENABLED) {
    buzzer.playMelody(BUZZER_STARTUP_MELODY,
                      BUZZER_STARTUP_MELODY_LEN,
                      BUZZER_STARTUP_REPEAT);
  }
#endif

#if ENABLE_RELAY
  relay.init();
#endif

#if ENABLE_ENCODERS
  encodersInit();
#endif

  Serial.println(F("=== Mega 2560 Rover Diff-Drive Firmware Ready ==="));
#if ENABLE_SERIAL_CONTROL
  printStatus();
  printHelp();
#endif
}

void loop() {
#if ENABLE_MOTORS
  if (motorsUpdate()) {
    Serial.println(F("ERR: Motor watchdog timeout - motors stopped"));
  }
#endif

#if ENABLE_BUZZER
  buzzer.update();
#endif

#if ENABLE_RELAY
  relay.update();
#endif

#if ENABLE_ENCODERS
  encodersUpdate();
#endif

#if ENABLE_SERIAL_CONTROL
  pollSerialCommands();
#endif
}
