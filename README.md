<p align="center">
  <img src="resources/images/RealBuild/display.png" width="400" height="400">
</p>

# All Terrain Rover

Traversing rugged, unstructured terrain — agricultural fields, mining sites, hazardous exploration zones — while performing precise manipulation tasks is difficult for wheeled robots and manual human intervention alike. Field workers, disaster-response teams, and inspection personnel often need a platform that can navigate uneven ground and interact with objects (spraying, sorting, sampling) without putting a person in the risk zone.

## Table of Contents

- [How It Works](#how-it-works)
- [Key Features](#key-features)
- [Bill of Materials](#bill-of-materials)
- [System Architecture & Circuit](#system-architecture--circuit)
- [Code Structure](#code-structure)
- [Control Logic & System Behavior](#control-logic--system-behavior)
- [Demo Video](#demo-video)
- [Testing & Results](#testing--results)
- [Challenges, Learnings & Future Improvements](#challenges-learnings--future-improvements)
- [Inspirational Sources](#star2-inspirational-sources)
- [Contributing](#raised_hands-contributing)

## How It Works

The All Terrain Rover is an Unmanned Ground Vehicle (UGV) built for navigating rough terrain while performing precise manipulation tasks. It uses a track-based locomotion system on an aluminum chassis with 3D-printed tracks, giving it smoother impact absorption and stability across uneven ground compared to wheeled platforms.

Mounted on top is a **3-DOF / 4-stepper robotic arm** (Base `X`, counter-rotating Shoulder `Z+A`, and End Effector/Wrist `Y`) driven by NEMA17 stepper motors through a CNC Shield V3 on the Arduino UNO Q MCU, with the AR0144 stereo camera mounted on the end effector for targeted inspection and visual servoing.

The system is controlled through a local **Arduino App Lab WebUI** dashboard hosted on the Arduino UNO Q (`:7000`), which streams live RGB, stereo depth (`:8081`), and vision-detection (`:8082` / `/vision_state`) feeds while running autonomous missions onboard:
- **GPS + IMU Waypoint Navigation** (`TinyGPSPlus` + 200 Hz Madgwick AHRS)
- **Eye-in-Hand Face Tracking** (MediaPipe / LiteRT BlazeFace with move-and-settle anti-overshoot)
- **Person Following** (`YOLO11n` `person` + stereo depth safety stop)
- **Autonomous Plant Scan & 3-Second Spray** (`YOLO11n` `potted plant` → cascaded TFLite leaf-disease CNN → 3 s water pump relay spray if diseased, skip if healthy)

The UNO Q acts as the central brain — directly driving the arm steppers, reading GPS/IMU via its onboard MCU (`sketch/`), and running vision/autonomy — while an Arduino Mega 2560 runs dedicated differential-drive locomotion, encoder, buzzer, and spray-relay firmware (`mega_code/`) with a 1-second hardware command watchdog.

## Key Features

- **Track-based locomotion** on an aluminum chassis with 3D-printed tracks and BTS7960/IBT-2 dual motor drivers
- **4-stepper robotic arm** (`X` base, `Z+A` shoulder, `Y` end effector) driven via CNC Shield V3 & `AccelStepper`
- **Live AR0144 stereo camera & denoised depth** (`spartan_depth_cam` ROS 2 package + standalone fallback) with `DIST:` / `MIN:` telemetry
- **Onboard AI & Autonomy:**
  - **GPS + IMU Waypoint Missions** with persistent route storage (`routes.json`)
  - **Eye-in-Hand Face Tracking** (MediaPipe / LiteRT BlazeFace across Base, Mid `Z+A`, and End Effector `Y`)
  - **YOLO11n Object Detection & Person Following** with stereo-depth collision stopping
  - **Plant Disease CNN & Targeted Spraying** (two-stage TFLite leaf classifier triggering a 3 s Mega relay pulse on diseased plants)
- **WebUI Dashboard + Sim Mode** (`assets/`) usable on mobile and desktop with real-time telemetry, resource charts, and hardware safety watchdogs (0.5 s UNO Q watchdog + 1.0 s Mega serial watchdog)
- **Split control architecture** — UNO Q (Linux + MCU) for arm, sensors, vision, and autonomy; Arduino Mega 2560 for rover tracks, relay, buzzer, and wheel encoders

## Bill of Materials

| Component | Qty |
|---|---|
| Aluminium frames | 4 |
| Bambu Lab PLA Basic — Black, 1.75mm | 3 |
| Bambu Lab PLA Basic — Orange, 1.75mm | 1 |
| Arduino UNO Q (4GB, ABX00173) | 1 |
| Arduino Mega 2560 (ATmega2560, Rev3, A000067) | 1 |
| IG45 Industrial Grade Planetary DC Geared Encoder Servo Motor | 2 |
| Rhino MDD20A Dual DC Motor Driver (2-channel, 6–30V) | 1 |
| NEMA17 stepper motor | 4 |
| MG996R 180° servo motor | 1 |
| A4988 stepper motor driver | 4 |
| CNC shield | 1 |
| Pro-Range IFR 32650 12.8V 6000mAh 3C 4S1P LiFePO4 battery pack | 1 |
| Portronics MPort View Three 10-in-1 USB-C dock (100W PD, 4K HDMI, VGA, RJ45, SD/TF, USB 3.0/2.0, 3.5mm audio) | 1 |
| AR0144 2MP stereo USB camera module (USB2.0, synchronized same-frame output, 52mm baseline, distortion-free lenses) | 1 |

## System Architecture & Circuit

### Signal Flow

```text
Rover tracks + pump relay + buzzer + encoders → Arduino Mega 2560 (mega_code/, 115200 baud USB serial, 1s watchdog)
Arduino Mega 2560                           ↔ UNO Q Linux (python/main.py via MegaLink)
Robotic arm steppers (X, Y, Z+A)            ← CNC Shield V3 ← UNO Q MCU (sketch/arm_control.cpp)
GPS (Serial1) + IMU/Mag (I2C)               → UNO Q MCU (sketch/gps_sensor.cpp, imu_sensor.cpp) ↔ Bridge
Stereo camera (AR0144 on end effector)      → USB hub → UNO Q (spartan_depth_cam ROS 2 + vision_detector.py)
```

### UNO Q
- Directly steps the arm (`X`, `Y`, `Z+A`) and reads GPS + 9-DOF Madgwick IMU on the MCU (`sketch/`)
- Talks to the Mega over USB serial (`MegaLink`, 200 ms keepalive) for rover motion, spray relay, and buzzer
- Runs ROS 2 `spartan_depth_cam` (or standalone depth), `VisionController` (YOLO11n / Face), and `leaf_model.py` (TFLite disease CNN)
- Hosts the WebUI dashboard (`assets/` on `:7000`) and autonomous mission loops (`waypoint_nav.py`, `face_track`, `person_follow`, `plant_spray`)

### Block Diagram & Circuit Schematic

<p align="center">
  <img src="resources/images/BlockDiagram&CircuitSchematic/image.png">
</p>

<p align="center">
  <img src="resources/images/BlockDiagram&CircuitSchematic/ckt.png" width="400" height="400">
</p>

## Code Structure

- **`sketch/`** — UNO Q MCU firmware (`sketch.ino`, `arm_control.cpp`, `imu_sensor.cpp`, `gps_sensor.cpp`) communicating with Python via `Bridge`
- **`mega_code/`** — PlatformIO firmware for Arduino Mega 2560 (BTS7960 differential drive with 1 s watchdog, encoders, relay, buzzer; see [`mega_code/README.md`](mega_code/README.md))
- **`python/`** — UNO Q Python backend (`main.py`, `waypoint_nav.py`, `route_store.py`, `vision_detector.py`, `leaf_model.py`) + ROS 2 packages (`src/spartan/spartan_depth_cam`, `spartan_description`, `spartan_bringup`)
- **`assets/`** — WebUI frontend (`index.html`, `app.js`, `style.css`, Leaflet map) with live telemetry, Sim Mode, and mission controls
- **`docker/`** — ROS 2 Jazzy container setup for `spartan_depth_cam`
- **`test/`** — Unit tests for waypoint navigation & route storage (`pytest`) plus hardware sketch tests

## Demo Video

[Watch on Google Drive](https://drive.google.com/file/d/10mO3DqsJaEezeDgVusVye5emnCNlNR8r/view?usp=drive_link)

### YouTube Videos

<table align="center">
  <tr>
    <td align="center">
      <a href="https://youtu.be/5AdjQfucNJw">
        <img src="https://img.youtube.com/vi/5AdjQfucNJw/hqdefault.jpg" width="320" alt="All Terrain Rover — YouTube video 1"><br>
        ▶ Watch on YouTube
      </a>
    </td>
    <td align="center">
      <a href="https://youtu.be/NpJTIPIWjXk">
        <img src="https://img.youtube.com/vi/NpJTIPIWjXk/hqdefault.jpg" width="320" alt="All Terrain Rover — YouTube video 2"><br>
        ▶ Watch on YouTube
      </a>
    </td>
    <td align="center">
      <a href="https://youtube.com/shorts/MoncBIeyiao">
        <img src="https://img.youtube.com/vi/MoncBIeyiao/hqdefault.jpg" width="180" alt="All Terrain Rover — YouTube Short"><br>
        ▶ Watch the Short
      </a>
    </td>
  </tr>
</table>

## Testing & Results

The stack combines several subsystems that needed to work together, so each was built and tested independently first: the robotic arm and the rover base. Both were tricky to get right.

Low-level testing was done directly through the Arduino IDE Serial Monitor before integrating each subsystem into the Python control layer and bridging it into the web UI. The UI itself was comparatively straightforward to build and configure. Camera and full-system compatibility were verified through individual component testing before final integration.

The result is a complete rover stack — robotic arm plus stereo camera with local depth estimation — offering high-level teleoperated control over the web, usable on both mobile and desktop.

### Project Images

<p align="center">
  <img src="resources/images/RealBuild/image.png" width="400" height="400">
</p>

<p align="center">
  <img src="resources/images/RealBuild/img2.png" width="400" height="400">
</p>

<p align="center">
  <img src="resources/images/DepthCam/image.png">
</p>

### Demo Videos

<div align="center">
  <video src="https://github.com/user-attachments/assets/ab8b6f3f-bd1a-47a0-b7d3-4f8fae2617f8" width="400" height="400" autoplay loop muted playsinline></video>
</div>

<div align="center">
  <video src="https://github.com/user-attachments/assets/043b298f-e0c1-481a-85ee-9f2018d227ad" width="400" height="400" controls loop muted autoplay></video>
</div>

<div align="center">
  <video src="https://github.com/user-attachments/assets/cd448e80-eefb-4845-b95d-a3e5185e48fe" width="400" height="400" controls loop muted autoplay></video>
</div>

<div align="center">
  <video src="https://github.com/user-attachments/assets/13084e24-8b94-43ea-b201-81c94eea940b" width="400" height="400" controls loop muted autoplay></video>
</div>

<div align="center">
  <video src="https://github.com/user-attachments/assets/715d3660-637e-4982-926f-8c53c7471dc0" width="400" height="400" controls loop muted autoplay></video>
</div>

### 3D Model / Render

<p align="center">
  <img src="resources/images/Render/arm6.png" width="400" height="400">
</p>

<p align="center">
  <img src="resources/images/Render/image.png" width="400" height="400">
</p>

<p align="center">
  <img src="resources/images/Render/rover_complete_assembly7(1).png">
</p>

## Challenges, Learnings & Future Improvements

### Challenges Faced

The biggest challenge was assembling the complete structure without hardware failure. The track system adds mechanical complexity but is rigid enough to withstand heavy loads. Integrating the stereo camera for depth feedback was also tricky — finding a configuration where the UNO Q could sustain the load of running the rest of the stack while also computing depth maps (a much heavier workload) took real tuning; the UNO Q handles it with some lag but holds up.

We also ran into trouble wiring the MG996R servo to the CNC shield. Even though the board provides 5V and ground, running jumper wires from the arm to the CNC board over that distance introduced enough resistance to cause problems.

### What We Learned & What's Next

Working with the UNO Q — and using Bricks to develop faster — was a great experience and sped up a lot of the build. Looking ahead, we want to make the project ROS-compatible and fully autonomous, so the rover can navigate on its own.

## :star2: Inspirational Sources

Gratitude to the open-source repositories that inspired this project — well worth exploring for further learning:

- [articubot_one](https://github.com/joshnewans/articubot_one)
- [diffbot](https://github.com/ros-mobile-robots/diffbot)
- [noah_hardware](https://github.com/GonzaCerv/noah-hardware)
- [linorobot](https://github.com/linorobot/linorobot2)

## :raised_hands: Contributing

Issues or PRs are always welcome!

---

## Control Logic & System Behavior

This guide explains **what each part of Spartan is**, **which button or sensor triggers what**, and **how every autonomous control loop works** under the hood.

### 1. What Is What (Subsystem Map)

| Component | Where It Lives | Role |
|---|---|---|
| **WebUI Dashboard** | `assets/` (`:7000`) | Browser UI for manual driving, arm control, map waypoint planning, camera feeds, Sim Mode, and live logs. |
| **UNO Q Python Brain** | `python/main.py` | Central coordinator: handles Socket.IO UI commands, runs all autonomous loops, talks to the Mega (`MegaLink` @ 115200 baud), and calls the UNO Q MCU (`Bridge`). |
| **UNO Q Onboard MCU** | `sketch/` | Real-time microcontroller running `AccelStepper` arm control (`X`, `Y`, `Z+A`), 1 Hz GPS (`Serial1`), and ~200 Hz Madgwick 9-DOF/6-DOF IMU fusion (`I2C`). |
| **Arduino Mega 2560** | `mega_code/` | Dedicated track motor controller (`MOTOR1` Left pins `6–9`, `MOTOR2` Right pins `2–5`), water pump relay (pin `11`), buzzer (pin `10`), and wheel encoders (pins `20–21`). |
| **Stereo Depth Server** | `python/src/spartan/spartan_depth_cam/` (`:8081`) | ROS 2 `stereo_node` + `mjpeg_server` (or `STANDALONE_DEPTH=1` in `main.py`) serving `/stream.mjpg`, denoised `/depth.mjpg`, and `/depth_stats.json` (`center_m`, `min_m`, `mean_m`). |
| **Vision Detector** | `python/vision_detector.py` (`:8082` + `/vision_state`) | Mutually-exclusive detector running either **Face** (`blaze_face_short_range.tflite` via MediaPipe or LiteRT) or **YOLO11n** (`yolo11n.onnx`). Only one detector stays in RAM at a time. |
| **Leaf Disease CNN** | `python/leaf_model.py` | Cascaded TFLite crop disease classifier (`50_40.tflite` → `50_20.tflite` fallback if confidence `< 0.97`; `< 60%` returns `Unsure - rescan`). |

---

### 2. What Triggers What (Quick Reference)

| Dashboard Control | Event / Backend Handler | Hardware / Action Triggered |
|---|---|---|
| **Joystick / D-Pad / `WASD` / Arrows** | `drive` → `on_drive()` | Computes differential PWM (`wheel_pwms`) and sends `o <left> <right>` to Mega; cancels any active autonomous rover mode. |
| **Arm Sliders / Hold Buttons** | `arm_dir` → `on_arm_dir()` | Sends `-1 / 0 / +1` direction via `Bridge` to `sketch/` (`X` base, `Z+A` shoulder, `Y` end effector); cancels Arm Auto / Face Track. |
| **`⚡ Relay`** | `relay` → `on_relay()` | Toggles Mega pin `11` (`r 1` / `r 0`) to switch the water pump / spray relay. |
| **`🔊 Buzzer`** | `buzzer` → `on_buzzer()` | Drives Mega passive buzzer pin `10` (`b 1` / `b 0` / `b p <ms>`). |
| **`📹 Live` / `🌊 Depth`** | Browser `<img>` + fetch (`:8081`) | Displays rectified left camera (`/stream.mjpg`) or denoised colorized depth (`/depth.mjpg`) + `DIST:`/`MIN:` depth stats. |
| **`👤 Face` / `🎯 YOLO`** | `vision_mode` → `on_vision_mode()` | Loads Face or YOLO11n detector on UNO Q and streams annotated `/detect.mjpg` (with `/vision_state` fallback on `:7000`). |
| **`Scan Leaf (CNN)`** | `cnn_predict` → `on_cnn_predict()` | Captures current frame (or uploaded image), runs `leaf_model.classify()`, updates confidence gauge and scan report log. |
| **`🛑 E-STOP`** | `estop` → `on_estop()` | Immediately halts rover motors, all arm steppers, relay, buzzer, and every autonomous mode. |

---

### 3. Autonomous Control Logics

#### A. Plant Scan & 3-Second Spray (`🌿 Plant Spray` / `🌿 Spray`)
Implemented in [`_run_plant_spray()`](python/main.py), [`decide_plant_spray_action()`](python/main.py), [`capture_target_b64()`](python/vision_detector.py), and [`classify()`](python/leaf_model.py):

```mermaid
flowchart TD
    S["Start: Set Vision -> YOLO (potted plant)"] --> SEARCH
    SEARCH["SEARCHING: Drive forward gently (scanSpeed)<br/>Pause if non-plant depth min_m < 0.55 m"] -->|Plant detected| CHK{"Close enough?<br/>h_frac >= 0.34 OR area >= 0.08<br/>OR min_m <= 1.10 m"}
    CHK -- No --> APP["APPROACHING: Steer toward err_x<br/>(pivot if |err_x| >= 0.48, else cruise)"] --> SEARCH
    CHK -- Yes --> CTR{"|err_x| > 0.35?"}
    CTR -- Yes --> APP
    CTR -- No --> INSP["INSPECTING: Stop motors, settle 0.35 s<br/>Capture clean un-annotated plant ROI"]
    INSP --> CNN["Run Leaf Disease CNN<br/>(50_40.tflite -> 50_20.tflite cascade)"]
    CNN -->|"Diseased (conf >= 60%, sprayMs > 0)"| SPRAY["SPRAYING: Keep rover stopped<br/>Pulse Mega relay ON for 3.0 s (r p 3000)<br/>Turn relay OFF + short beep"]
    CNN -->|"Healthy or Unsure (< 60%)"| SKIP["SKIPPING: Do not spray<br/>Log result & update UI"]
    SPRAY --> ADV["ADVANCING: Drive forward 2.2 s past plant<br/>(stop early if obstacle < 0.50 m)"]
    SKIP --> ADV
    ADV --> SEARCH
```

- **Why clean ROI capture matters:** `capture_target_b64()` crops the **un-annotated** camera frame around the detected plant (with 10% padding) before sending it to the leaf CNN so YOLO's green bounding box never affects disease classification.
- **Why `ADVANCING` exists:** After inspecting/spraying a plant, the rover drives forward (`2.2 s`) so the same plant leaves the camera view instead of being re-scanned and sprayed repeatedly.
- **Safety:** Cancelling, switching camera mode/target, manual driving, or hitting E-STOP immediately stops the motors and forces the spray relay OFF (`r 0`).

---

#### B. Rover Person Following (`🚶 Follow Person` / `🚶 Follow`)
Implemented in [`_run_person_follow()`](python/main.py) and [`compute_person_follow_cmd()`](python/main.py):

1. Automatically switches `VisionController` to `YOLO11n` filtered to COCO class `0` (`person`), sorting detections so `dets[0]` is the largest/closest person.
2. Polls `:8081/depth_stats.json` (`min_m`, cached 0.25 s) alongside `err_x` and `h_frac` (`bbox_height / frame_height`) at **15 Hz**:
   - **No person / stale frame (`> 0.65 s`):** Stops motors (`linear = 0, angular = 0`, status `searching`).
   - **Too close safety stop:** If `min_m < 0.85 m` **or** `h_frac >= 0.62`, sets `linear = 0` (holds gap, only turning in place if the person steps sideways).
   - **Large horizontal offset (`|err_x| >= 0.45`):** Pivots in place (`linear = 0`, `angular = ±turnSpeed`).
   - **Normal follow (`0.12 < |err_x| < 0.45` or centered):** Steers proportionally (`-err_x * steerKp`) and drives forward scaled down during turns.

---

#### C. Eye-in-Hand Arm Face Tracking (`🎯 Track Face` / `🎯 Track`)
Implemented in [`_run_face_track()`](python/main.py), [`compute_face_track_dirs()`](python/main.py), and [`compute_face_track_motion()`](python/main.py):

1. Automatically enables Face detection (`blaze_face_short_range.tflite`, selecting the largest face as `dets[0]`).
2. **Coordinated 3-axis visual servoing** (camera mounted on the end effector):
   - **Base (`X`)** pans left/right to zero horizontal offset `err_x` (`0.14` / `0.18` hysteresis deadband).
   - **Middle joint (`Shoulder Z+A`)** + **Wrist (`End Effector Y`)** both contribute to vertical tracking (`err_y`) in the default **Mid + End Eff** (`both`) mode: Shoulder engages for larger vertical offsets (`> 0.16 / 0.20`), while End Effector finishes fine centering down to `0.14 / 0.18`.
   - Independent **Inv Base**, **Inv Mid**, and **Inv End** checkboxes in Arm → Auto let you flip any joint's direction without rewiring.
3. **Move-and-settle anti-overshoot loop:**
   - Scales stepper speed (`14–45` steps/s) and pulse width (`45–130 ms`) with error magnitude.
   - Pulses the steppers, immediately halts all joints via single-RPC `mcu("stop_all")`, and **waits stationary up to `220 ms` for a post-move detection frame** (`ts > move_done_ts`) before stepping again—preventing camera-latency overshoot.

---

#### D. GPS + IMU Waypoint Navigation (`📍 Waypoint`)
Implemented in [`_run_waypoint_mission()`](python/main.py) and [`compute_waypoint_cmd()`](python/waypoint_nav.py):

1. **Launch gates:** Unless forced, requires `imu_diag["mission_ready"]` (boot gyro bias + 3D compass calibration + heading lock complete) and a valid 1 Hz GPS fix.
2. **10 Hz steering loop** (runs completely onboard UNO Q even if the browser closes):
   - Computes great-circle distance (`haversine_m`) and forward azimuth (`bearing_deg`), compared against North-referenced `imu["yaw"]`.
   - `|heading_error| > 35°` → pivots in place; `<= 35°` → drives forward with proportional steering, slowing near target.
   - `dist_m <= arrivalRadiusM` (default `2.5 m`) → stops (or passes straight through if `pass_through` is enabled), optionally beeps, pauses `1.0 s`, and advances to the next waypoint (up to 50 waypoints, saved in `python/routes.json`).
3. **Failsafes:** Aborts and stops motors if GPS (`> 3.0 s`) or IMU (`> 2.0 s`) stops updating.

---

#### E. Timed Auto Patrol & Arm Auto Sweep
- **Auto Patrol (`🤖 Start Auto Patrol`):** Requires IMU `mission_ready`, then loops an open-loop timed sequence (`Forward 2.5 s → Pause 0.6 s → Right 1.2 s → Pause 0.6 s → Forward 2.5 s → Pause 0.6 s → Left 1.2 s → Pause 0.6 s`).
- **Arm Auto Sweep (`🤖 Start Auto Sweep`):** Loops an open-loop timed arm sequence (`Sweep Right → Dip & Scan → Hold → Sweep Left → Dip & Scan → Hold`).

---

### 4. Safety, Priorities & Hardware Watchdogs

1. **Override priority (highest wins immediately):**
   - **E-STOP** stops rover motors, all arm steppers, relay, buzzer, and every active mission.
   - **Manual rover controls** (Joystick, D-Pad, keyboard, Timed PWM) immediately cancel Auto Patrol, Waypoint Mission, Person Follow, and Plant Spray.
   - **Manual arm controls** (Sliders, joint hold buttons, Stop Arm) immediately cancel Arm Auto Sweep and Face Tracking.
   - **All autonomous rover modes** (Patrol, Waypoint, Person Follow, Plant Spray) are mutually exclusive; **all autonomous arm modes** (Arm Sweep, Face Track) are mutually exclusive.
2. **Two-tier motor watchdog:**
   - **UNO Q (`WATCHDOG_S = 0.5 s`):** Stops rover/arm if browser manual commands stop arriving (autonomous loops refresh `last_cmd` internally while running).
   - **Arduino Mega (`MOTOR_CMD_TIMEOUT_MS = 1000UL`):** `MegaLink` sends drive keepalives every `200 ms`; if the UNO Q freezes, crashes, or disconnects mid-move, the Mega stops both track motors within `1.0 s` and reports `ERR: Motor watchdog timeout - motors stopped`.
3. **Arm MCU watchdog (`ARM_CMD_TIMEOUT_MS = 2000 ms`):** `sketch/arm_control.cpp` halts all 4 steppers if Python stops refreshing an active move for 2 seconds.