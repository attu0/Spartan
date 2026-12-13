# Mega 2560 Rover Controller Firmware

Easy-to-configure Arduino Mega 2560 firmware (built with PlatformIO) for a **two-motor differential-drive rover** with **wheel encoders**, a **buzzer**, and a **relay**.

Every hardware feature is separated into its own `.h` / `.cpp` files so you can turn parts on/off, flip motor directions, change pins, or plug in new sensors from **one place** (`src/config.h`) without rewriting the main code.

```mermaid
flowchart LR
    PC["PC / Companion Computer<br/>(Serial 115200 baud)"] <-->|"o 100 120, r 1, b 1, e"| MAIN["src/main.cpp<br/>(Setup, Loop & Commands)"]
    CFG["src/config.h<br/>(Pins, Toggles, Directions)"] --> MAIN
    MAIN --> MOT["motor_driver.h/.cpp<br/>(Left & Right Motors)"]
    MAIN --> ENC["encoder.h/.cpp<br/>(Interrupt Pins 20 & 21)"]
    MAIN --> BUZ["buzzer.h/.cpp<br/>(Startup Melody & Beeps)"]
    MAIN --> REL["relay.h/.cpp<br/>(Relay Switch)"]
```

---

## Quick Start (3 Steps)

1. **Connect** the Arduino Mega 2560 to your computer with a USB cable.
2. **Upload** the code from inside `mega_code/`:
   ```bash
   pio run -t upload
   ```
3. **Open the Serial Monitor** (`115200` baud):
   ```bash
   pio device monitor -b 115200
   ```
   - You should hear the **startup melody** on the buzzer (pin `10`) and see the command menu in the terminal.
   - Try typing `status`, `o 100 100` (both motors forward), `s` (stop), `r 1` (relay on), `b 1` (buzzer on), or `e` (read encoders).

---

## Folder & File Guide

```text
mega_code/
├── platformio.ini                      # Board setup (Mega 2560) & standalone test targets
├── README.md                           # This guide
├── src/
│   ├── config.h                        # ⭐ Edit this file for pins, toggles & settings
│   ├── motor_driver.h / .cpp           # Controls Left (Motor 1) & Right (Motor 2) drivers
│   ├── encoder.h / .cpp                # Counts wheel pulses on interrupt pins 20 & 21
│   ├── buzzer.h / .cpp                 # Plays startup melody & non-blocking beeps
│   ├── relay.h / .cpp                  # Switches relay ON/OFF/pulse safely
│   └── main.cpp                        # Ties all enabled modules together + Serial commands
└── test/
    ├── test_motors/test_motors.cpp     # Test ONLY the two motors
    ├── test_encoders/test_encoders.cpp # Test ONLY the wheel encoders
    ├── test_buzzer/test_buzzer.cpp     # Test ONLY the buzzer & melody
    └── test_relay/test_relay.cpp       # Test ONLY the relay
```

---

## Wiring & Default Pins (`src/config.h`)

> [!IMPORTANT]
> Make sure all external power supplies (motor battery, motor drivers, encoders, relay) share a **common GND** with the Arduino Mega 2560.

| Component | Signal Name in Code | Mega Pin | Where It Connects |
| :--- | :--- | :---: | :--- |
| **Motor 1 (Left)** | `MOTOR1_RPWM_PIN` | `2` | Left BTS7960/IBT-2 `RPWM` |
| | `MOTOR1_LPWM_PIN` | `3` | Left BTS7960/IBT-2 `LPWM` |
| | `MOTOR1_R_EN_PIN` | `4` | Left BTS7960/IBT-2 `R_EN` |
| | `MOTOR1_L_EN_PIN` | `5` | Left BTS7960/IBT-2 `L_EN` |
| **Motor 2 (Right)** | `MOTOR2_RPWM_PIN` | `6` | Right BTS7960/IBT-2 `RPWM` |
| | `MOTOR2_LPWM_PIN` | `7` | Right BTS7960/IBT-2 `LPWM` |
| | `MOTOR2_R_EN_PIN` | `8` | Right BTS7960/IBT-2 `R_EN` |
| | `MOTOR2_L_EN_PIN` | `9` | Right BTS7960/IBT-2 `L_EN` |
| **Buzzer** | `BUZZER_PIN` | `10` | Passive buzzer `+` (`-` to `GND`) |
| **Relay** | `RELAY_PIN` | `11` | Relay `IN` / `SIG` (`VCC` to `5V`, `GND` to `GND`) |
| **Encoder 1 (Left)** | `ENCODER1_A_PIN` | `20` | Left encoder signal `A` (hardware interrupt) |
| **Encoder 2 (Right)** | `ENCODER2_A_PIN` | `21` | Right encoder signal `A` (hardware interrupt) |

> [!WARNING]
> Pin `8` is already used by `MOTOR2_R_EN_PIN`. Do **not** wire the buzzer or relay to pin `8` unless you change `MOTOR2_R_EN_PIN` to another free pin in `src/config.h`.

---

## Easy Configuration (`src/config.h`)

Almost everything you normally need to adjust is in [src/config.h](src/config.h):

### 1. Turn Modules On or Off
Set `1` to include a component or `0` to disable it completely:
```cpp
#define ENABLE_MOTORS 1
#define ENABLE_BUZZER 1
#define ENABLE_RELAY 1
#define ENABLE_ENCODERS 1
#define ENABLE_SERIAL_CONTROL 1
```

### 2. Fix a Motor Spinning Backward (No Rewiring Needed)
If you command forward (`o 100 100` or `fwd`) and one wheel spins backward, change `false` to `true` for that motor:
```cpp
constexpr bool MOTOR1_REVERSE = false;  // Set true to flip Left motor direction
constexpr bool MOTOR2_REVERSE = false;  // Set true to flip Right motor direction
```

### 3. Motor Speed & Auto-Stop Safety Timeout
- `DEFAULT_MOTOR_PWM = 100`: Default speed (`0`–`255`) used by `fwd`, `rev`, `left`, `right`.
- `MAX_MOTOR_PWM = 255`: Maximum allowed PWM (`0`–`255`).
- `MOTOR_CMD_TIMEOUT_MS = 1000UL`: Automatically stops both motors if no new motor command is received for 1 second (`0UL` disables the watchdog and keeps them running until `s`/`o 0 0`).

### 4. Buzzer & Startup Melody
- `BUZZER_IS_PASSIVE = true`: Required for playing musical notes (`tone()`). Set to `false` if using a simple 2-pin active buzzer (HIGH/LOW only).
- `BUZZER_STARTUP_ENABLED = true`: Plays `BUZZER_STARTUP_MELODY[]` once when the Mega powers on.
- `BUZZER_STARTUP_REPEAT = false`: Change to `true` if you want the melody to repeat continuously.

### 5. Relay Polarity
- `RELAY_ACTIVE_LOW = true`: Most 5V relay modules turn ON when the pin is `LOW`. If yours works backwards, set this to `false`.
- `RELAY_DEFAULT_ON = false`: Keeps the relay OFF at power-up.

### 6. Encoders (Pins 20 & 21)
- **Single-channel encoder (1 signal wire per wheel)**: Works out of the box on pins `20` and `21` (`ENCODER1_B_PIN` and `ENCODER2_B_PIN` are `ENCODER_NO_PIN`).
- **Quadrature encoder (2 signal wires A & B per wheel)**: Set `ENCODER1_B_PIN` and `ENCODER2_B_PIN` to two free digital pins (for example `22` and `23`) to count `+` forward and `-` reverse automatically.
- `ENCODER1_REVERSE` / `ENCODER2_REVERSE`: Set `true` to invert a wheel's tick sign.
- `ENCODER_USE_PULLUP = true`: Uses the Mega's internal pull-up resistor (`INPUT_PULLUP`), which is needed by most optical/Hall encoders.

---

## How Rover Differential Drive Works

Motor 1 is the **Left** wheel and Motor 2 is the **Right** wheel. Send positive (`+`) or negative (`-`) PWM values from `-255` to `+255`:

| Desired Motion | Command | Left Motor (`M1`) | Right Motor (`M2`) |
| :--- | :--- | :---: | :---: |
| **Forward** | `o 120 120` (or `fwd`) | `+120` | `+120` |
| **Reverse** | `o -120 -120` (or `rev`) | `-120` | `-120` |
| **Turn Left (in place)** | `o -120 120` (or `left`) | `-120` | `+120` |
| **Turn Right (in place)** | `o 120 -120` (or `right`) | `+120` | `-120` |
| **Curve Left** | `o 80 150` | `+80` | `+150` |
| **Stop** | `o 0 0` (or `s`) | `0` | `0` |

---

## Serial Commands (`115200` Baud)

Open any Serial terminal (PlatformIO Monitor, Arduino Serial Monitor, or Python `pyserial`) at **`115200` baud** with **Newline (`\n`)** enabled:

| Command | Example | What It Does | Reply |
| :--- | :--- | :--- | :--- |
| `o <pwm1> <pwm2>` | `o 100 120` | Set Left & Right motor PWM (`-255` to `255`) | `OK: O 100 120` |
| `fwd [pwm]` | `fwd` / `fwd 150` | Drive both wheels forward | `OK: O 150 150` |
| `rev [pwm]` | `rev` / `rev 150` | Drive both wheels backward | `OK: O -150 -150` |
| `left [pwm]` | `left` / `left 120` | Spin left (Left back, Right forward) | `OK: O -120 120` |
| `right [pwm]` | `right` / `right 120` | Spin right (Left forward, Right back) | `OK: O 120 -120` |
| `s` or `stop` | `s` | Stop both motors immediately | `OK: O 0 0` |
| `r 1` / `r 0` | `r 1` | Turn relay ON (`1`) or OFF (`0`) | `OK: R 1` / `OK: R 0` |
| `r t` | `r t` | Toggle relay state | `OK: R 1` or `OK: R 0` |
| `r p <ms>` | `r p 500` | Turn relay ON for `<ms>` milliseconds | `OK: R P 500` |
| `b 1` / `b 0` | `b 1` | Turn buzzer ON (`1`) or OFF (`0`) | `OK: B 1` / `OK: B 0` |
| `b p <ms>` | `b p 200` | Beep buzzer once for `<ms>` milliseconds | `OK: B P 200` |
| `b s` | `b s` | Replay the startup melody | `OK: B STARTUP` |
| `e` | `e` | Read encoder ticks & speed (`ticks/sec`) | `OK: E <e1> <e2> <tps1> <tps2>` |
| `e 0` | `e 0` | Reset both encoder counts to `0` | `OK: E RESET` |
| `status` | `status` | Show enabled modules, pins & live values | Status block |
| `help` | `help` | List all available commands | Command list |

---

## Testing Guide

### Option A: Test Individual Components (`test/`)

You can flash and test **one component at a time** without needing the other hardware connected:

| What to Test | Command to Run | What Happens |
| :--- | :--- | :--- |
| **Motors only** | `pio run -e test_motors -t upload && pio device monitor` | Runs checks then spins Left, Right, Forward, Reverse, Left Turn, Right Turn |
| **Encoders only** | `pio run -e test_encoders -t upload && pio device monitor` | Verifies pins `20`/`21` interrupts, then prints live counts as you spin wheels (`0` resets) |
| **Buzzer only** | `pio run -e test_buzzer -t upload && pio device monitor` | Tests `on`/`off`, 200 ms beep, 3-beep pattern, and the startup melody |
| **Relay only** | `pio run -e test_relay -t upload && pio device monitor` | Tests ON, OFF, toggle, and a 500 ms pulse |

*(Send `r` in the Serial Monitor to repeat any component test. When done testing, upload the full rover firmware with `pio run -t upload`.)*

### Option B: Test the Full Rover Firmware

> [!CAUTION]
> Lift the rover wheels off the ground before testing motors so the rover does not drive off your desk!

1. **Boot check**: Plug in the Mega -> confirm the startup melody plays and `status` prints at `115200` baud.
2. **Relay check**: Send `r 1` (clicks ON), `r 0` (clicks OFF), and `r p 500` (pulses for 0.5 s).
3. **Buzzer check**: Send `b p 200` (short beep) and `b s` (startup melody).
4. **Encoder check**: Send `e 0`, turn the Left wheel by hand, send `e` (first number should change), turn the Right wheel, send `e` (second number should change).
5. **Motor check**:
   - Send `o 100 0` -> Left wheel spins forward. Send `s`.
   - Send `o 0 100` -> Right wheel spins forward. Send `s`.
   - Send `fwd`, `rev`, `left`, `right`, and `s`.
   - If either wheel goes the wrong way, flip `MOTOR1_REVERSE` or `MOTOR2_REVERSE` in `src/config.h` and re-upload (`pio run -t upload`).

---

## How to Add a New Sensor

To add a new sensor (for example, an ultrasonic sensor or limit switch):

1. **Configure it in `src/config.h`**:
   ```cpp
   #define ENABLE_MY_SENSOR 1
   constexpr uint8_t MY_SENSOR_PIN = 24;
   ```
2. **Create `src/my_sensor.h` and `src/my_sensor.cpp`** with non-blocking `init()` and `update()` functions (avoid long `delay()` calls inside `update()` so motors, buzzer, and serial stay responsive).
3. **Hook it into `src/main.cpp`**:
   ```cpp
   #if ENABLE_MY_SENSOR
   #include "my_sensor.h"
   #endif
   // In setup(): #if ENABLE_MY_SENSOR -> mySensorInit(); #endif
   // In loop():  #if ENABLE_MY_SENSOR -> mySensorUpdate(); #endif
   ```

---

## Troubleshooting

- **Serial Monitor shows garbled characters or nothing**: Make sure baud rate is **`115200`** and line ending is **Newline (`\n`)**.
- **Upload fails (`avrdude` timeout / port busy)**: Close any open Serial Monitor or Python script using the USB port, and pass the port if needed: `pio run -t upload --upload-port /dev/ttyACM0`.
- **Motor spins the wrong direction**: Set `MOTOR1_REVERSE` or `MOTOR2_REVERSE` to `true` in `src/config.h`.
- **Relay turns ON when commanded `r 0` and OFF on `r 1`**: Change `RELAY_ACTIVE_LOW` in `src/config.h` (`true` <-> `false`).
- **Buzzer only clicks instead of playing notes**: Set `BUZZER_IS_PASSIVE = true` for a passive buzzer (or `false` if you have a 2-pin active buzzer).
- **Encoders stay at `0`**: Confirm signal wires are on pins `20` and `21`, encoder `GND` is tied to Mega `GND`, and try `ENCODER_USE_PULLUP = true` (or `false` if your sensor already drives push-pull signals).
