#pragma once

#include <stddef.h>
#include <stdint.h>

// ============================================================================
// 1. MODULE FEATURE TOGGLES (Set to 1 to enable, 0 to disable)
//    Adding a new sensor/module? Add an ENABLE_* flag here and its pins below.
// ============================================================================
#ifndef ENABLE_MOTORS
#define ENABLE_MOTORS 1
#endif
#ifndef ENABLE_BUZZER
#define ENABLE_BUZZER 1
#endif
#ifndef ENABLE_RELAY
#define ENABLE_RELAY 1
#endif
#ifndef ENABLE_ENCODERS
#define ENABLE_ENCODERS 1
#endif
#ifndef ENABLE_SERIAL_CONTROL
#define ENABLE_SERIAL_CONTROL 1
#endif

// ============================================================================
// 2. SERIAL SETTINGS
// ============================================================================
constexpr uint32_t SERIAL_BAUD_RATE = 115200;

// ============================================================================
// 3. DUAL MOTOR DRIVER CONFIGURATION (Rover Differential Drive, BTS7960/IBT-2)
//    Motor 1 = Left side, Motor 2 = Right side.
//    Forward: (+pwm, +pwm) | Reverse: (-pwm, -pwm)
//    Turn Left: (-pwm, +pwm) | Turn Right: (+pwm, -pwm)
// ============================================================================
// --- Motor 1 (Left Driver) Pins ---
constexpr uint8_t MOTOR1_RPWM_PIN = 6;
constexpr uint8_t MOTOR1_LPWM_PIN = 7;
constexpr uint8_t MOTOR1_R_EN_PIN = 8;
constexpr uint8_t MOTOR1_L_EN_PIN = 9;

// --- Motor 2 (Right Driver) Pins ---
constexpr uint8_t MOTOR2_RPWM_PIN = 2;
constexpr uint8_t MOTOR2_LPWM_PIN = 3;
constexpr uint8_t MOTOR2_R_EN_PIN = 4;
constexpr uint8_t MOTOR2_L_EN_PIN = 5;

// --- Easy Direction Configuration ---
// Set to true if a motor spins opposite to rover forward when given +PWM.
constexpr bool MOTOR1_REVERSE = false;  // false = normal, true = reversed
constexpr bool MOTOR2_REVERSE = true;   // false = normal, true = reversed

// --- Motor Speed & Safety Settings ---
constexpr uint8_t DEFAULT_MOTOR_PWM = 80;  // Default PWM (0-255) for FWD/REV/LEFT/RIGHT
constexpr uint8_t MAX_MOTOR_PWM = 255;      // Upper PWM limit (0-255)
#define MOTOR_CMD_TIMEOUT_MS 1000UL         // Auto-stop timeout in ms (0 = disabled; MegaLink keepalive is 200 ms)

// ============================================================================
// 4. BUZZER CONFIGURATION
// ============================================================================
// Note: Pin 8 is currently assigned to MOTOR1_R_EN_PIN above. Keep BUZZER_PIN
// on a free pin (e.g. 10), or move MOTOR1_R_EN_PIN if buzzer is wired to 8.
constexpr uint8_t BUZZER_PIN = 10;
constexpr bool BUZZER_IS_PASSIVE = true;          // true for tone()-based melodies
constexpr uint16_t BUZZER_DEFAULT_FREQ_HZ = 659;

// --- Note Frequencies (Hz) ---
constexpr uint16_t NOTE_G4 = 392;
constexpr uint16_t NOTE_C5 = 523;
constexpr uint16_t NOTE_E5 = 659;
constexpr uint16_t NOTE_G5 = 784;

struct BuzzerNote {
  uint16_t freqHz;
  uint16_t durationMs;
  uint16_t pauseAfterMs;
};

// --- Power-On Startup Melody Configuration ---
constexpr bool BUZZER_STARTUP_ENABLED = true;  // Play melody when Mega powers on
constexpr bool BUZZER_STARTUP_REPEAT = false;  // true = loop continuously, false = play once

static constexpr BuzzerNote BUZZER_STARTUP_MELODY[] = {
    {NOTE_E5, 120, 30},
    {NOTE_E5, 120, 150},
    {NOTE_E5, 120, 150},
    {NOTE_C5, 120, 30},
    {NOTE_E5, 120, 150},
    {NOTE_G5, 250, 300},
    {NOTE_G4, 250, 1000},
};
constexpr size_t BUZZER_STARTUP_MELODY_LEN =
    sizeof(BUZZER_STARTUP_MELODY) / sizeof(BUZZER_STARTUP_MELODY[0]);

// ============================================================================
// 5. RELAY CONFIGURATION
// ============================================================================
constexpr uint8_t RELAY_PIN = 11;
constexpr bool RELAY_ACTIVE_LOW = true;   // true for most optocoupled relay boards
constexpr bool RELAY_DEFAULT_ON = false;  // Safe power-on state

// ============================================================================
// 6. WHEEL ENCODER CONFIGURATION (Hardware Interrupt Pins 20 & 21)
// ============================================================================
constexpr uint8_t ENCODER_NO_PIN = 255;

// Mega 2560 hardware interrupt pins: 2, 3, 18, 19, 20, 21
constexpr uint8_t ENCODER1_A_PIN = 20;             // Left wheel interrupt pin
constexpr uint8_t ENCODER1_B_PIN = ENCODER_NO_PIN; // Optional quadrature B pin
constexpr uint8_t ENCODER2_A_PIN = 21;             // Right wheel interrupt pin
constexpr uint8_t ENCODER2_B_PIN = ENCODER_NO_PIN; // Optional quadrature B pin

constexpr bool ENCODER1_REVERSE = false;  // Flip tick sign if wired/mounted reversed
constexpr bool ENCODER2_REVERSE = false;
constexpr bool ENCODER_USE_PULLUP = true;  // true = INPUT_PULLUP, false = INPUT
#define ENCODER_TRIGGER_MODE RISING        // RISING, FALLING, or CHANGE
constexpr uint32_t ENCODER_RATE_WINDOW_MS = 100;  // Sampling window for ticks/sec
