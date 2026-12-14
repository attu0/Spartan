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