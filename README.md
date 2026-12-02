# ESP32-S3 Rotating Dual-ToF LiDAR (VL53L1X × 2)

![Platform](https://shields.io)
![Framework](https://shields.io)
![Sensors](https://shields.io)
![Tests](https://shields.io)

Firmware and host visualization tools for a rotating 360° sparse 3D LiDAR designed for miniature autonomous vehicles. Two STMicroelectronics **VL53L1X** Time-of-Flight sensors sit 180° apart on a rotating platform driven by an N20 gearmotor. A reed switch and dual magnets provide microsecond-accurate rotor phase tracking, while two servo axes tilt the scan plane for 3D point cloud generation.

Outputs vehicle-relative 3D coordinates (**X forward, Y left, Z up, in meters**) as live status streams, **ASCII PLY**, **CSV**, and **XYZ** files, alongside a CRC-protected binary UART stream for a **Raspberry Pi Zero 2 W**.

---

## Table of Contents
1. [Key Features](#1-key-features)
2. [Hardware & Pinout](#2-hardware--pinout)
3. [Build & Upload (PlatformIO)](#3-build--upload-platformio)
4. [Host-Side Unit Tests](#4-host-side-unit-tests)
5. [Software Architecture](#5-software-architecture)
6. [How the 360° Geometry & Calibration Work](#6-how-the-360-geometry--calibration-work)
7. [Serial Console Commands](#7-serial-console-commands)
8. [Live Visualization & Point Cloud Capture (`tools/`)](#8-live-visualization--point-cloud-capture-tools)

---

## 1. Key Features
* **Dual-Sensor 360° Scanning:** Two VL53L1X sensors mounted 180° apart double the effective angular sample rate per revolution.
* **Microsecond Phase Interpolation:** Reed switch edges are timestamped in an ISR via the 1 µs `esp_timer`, interpolating exact rotor azimuth at the mid-integration timestamp of every ToF sample.
* **Closed-Loop RPM Control:** PI motor controller with start-kick, feed-forward spin-up, anti-windup, and stall detection (20–250 RPM).
* **Synchronized 3D Elevation Sweeps:** Servo elevation steps occur cleanly on half-turn boundaries, gating out samples taken while servos are in motion.
* **Multi-Format Export & Streaming:** Non-blocking paced export to **PLY**, **CSV**, and **XYZ**, plus live serial streaming (`tools/lidar_live.html`) and binary UART frames for companion computers.

---

## 2. Hardware & Pinout

> **⚠️ Power & Electrical Safety Notes**
> * **Motor Power:** Power the N20 gearmotor from its own supply with a common ground and place a **flyback diode** across the motor terminals.
> * **Servo Power:** **Never** power the servos from the ESP32 3.3 V rail. Use an external 5 V supply with a shared ground.
> * **I2C Pull-Ups:** Most VL53L1X breakout boards include onboard pull-ups. Verify that running two boards in parallel keeps total pull-up resistance around **~2.2 kΩ** for reliable 400 kHz I2C operation.
> * **Reed Switch:** Connect directly between `GPIO 8` and `GND` (uses internal pull-up; no external resistor needed).

| GPIO | Function | Notes |
| :--- | :--- | :--- |
| **4** | I2C SDA | Shared by both VL53L1X sensors (400 kHz) |
| **5** | I2C SCL | Shared by both VL53L1X sensors (400 kHz) |
| **6** | ToF A `XSHUT` | Assigned dynamic I2C address `0x30` |
| **7** | ToF B `XSHUT` | Assigned dynamic I2C address `0x31` |
| **8** | Reed Switch | Normally open to `GND`, internal pull-up, `FALLING` edge ISR |
| **1** | N20 Motor PWM | MOSFET driver (`20 kHz`, `10-bit` LEDC resolution) |
| **9, 10** | Servo Axis 0 / 1 | **Assumed** — adjust `kPinServoA` / `kPinServoB` in `src/config.h` |
| **43, 44** | UART1 TX / RX | **Assumed** — binary stream to Raspberry Pi (`kPinUartTx` / `Rx`, off by default) |

---

## 3. Build & Upload (PlatformIO)

1. Install **Visual Studio Code** and the **PlatformIO IDE** extension.
2. Open the `esp32s3-lidar` folder (the directory containing `platformio.ini`).
3. On first build, PlatformIO automatically downloads `espressif32@6.9.0` (Arduino-ESP32 2.0.17) and the Pololu `VL53L1X` library.
4. Put the **ESP32-S3 SuperMini** into bootloader mode (required for the initial flash; subsequent uploads usually work automatically):
   * Hold **BOOT** $\rightarrow$ tap **RESET** $\rightarrow$ release **BOOT**.
5. Build and flash the firmware:
   ```bash
   pio run -e esp32s3_supermini -t upload
   ```
6. Press **RESET** once, then open the serial monitor:
   ```bash
   pio device monitor
   ```
   > **Note:** The board uses native USB CDC (`ARDUINO_USB_CDC_ON_BOOT=1`, `ARDUINO_USB_MODE=1`). PlatformIO is configured not to toggle DTR/RTS so opening the monitor will not reset the board. Brief USB re-enumeration after pressing RESET is normal.

---

## 4. Host-Side Unit Tests

Core math, rotor tracking, geometry transformations, motor PI control, and command parsing are hardware-independent and can be tested directly on your PC with `g++`:

```bash
g++ -std=c++17 -Wall -Wextra -Isrc test/host/host_tests.cpp \
    src/core/*.cpp src/control/*.cpp src/scan/*.cpp \
    src/io/CloudExporter.cpp src/io/PointFrame.cpp src/io/CommandParser.cpp \
    -o host_tests && ./host_tests
```

---

## 5. Software Architecture

```text
esp32s3-lidar/
├── platformio.ini               # Build environments, flags, and dependencies
├── src/
│   ├── config.h                 # All tunables, each tagged [CONFIRMED] or [ASSUMED]
│   ├── app/
│   │   └── App.*                # Cooperative main loop & dependency wiring (zero delay() calls)
│   ├── core/                    # Hardware-independent math & tracking (host-tested)
│   │   ├── RotorTracker.*       # Reed pulses -> RPM, lock state, bounce rejection, phase interpolation
│   │   ├── Geometry.*           # Azimuth + elevation + mounting offsets -> 3D XYZ coordinates
│   │   └── PointCloud.*, Types.h
│   ├── control/
│   │   └── MotorControl.*       # Start kick -> feed-forward spin-up -> PI loop + stall fault
│   ├── scan/
│   │   ├── ElevationScanner.*   # Servo stepping, settle windows, whole-revolution dwell tracking
│   │   └── ScanEngine.*         # Fuses ToF samples + rotor phase + elevation -> ScanPoint sinks
│   ├── io/
│   │   ├── CloudExporter.*      # Non-blocking paced PLY / CSV / XYZ streamer
│   │   ├── PointFrame.*         # CRC-protected binary UART frames for Raspberry Pi
│   │   ├── UartStream.*         # IPointSink implementation on UART1
│   │   └── CommandParser.*      # Interactive serial console parser
│   └── drivers/                 # ESP32 hardware abstraction layer
│       ├── TofArray.*           # Dual VL53L1X XSHUT initialization & watchdog recovery
│       ├── ReedSwitch.*         # ISR ring buffer using 1 us esp_timer
│       ├── MotorDriver.*        # High-frequency PWM driver
│       ├── ServoActuator.*      # Slew-rate-limited servo controller
│       └── hal/Pwm.h            # LEDC wrapper compatible with Arduino-ESP32 2.x and 3.x
├── test/host/host_tests.cpp     # Native C++17 simulation & unit test suite
├── tools/
│   ├── lidar_live.html          # Browser-based WebSerial 3D live visualizer
│   └── capture_cloud.py         # Python CLI tool to record scans directly to disk
└── Screenshot/                  # Hardware & live scan captures
```

**Cooperative Main Loop Order:**
`Reed pulses` $\rightarrow$ `Servo state machine` $\rightarrow$ `ToF samples` $\rightarrow$ `Motor control` $\rightarrow$ `Scan events` $\rightarrow$ `Console` $\rightarrow$ `Paced export`

---

## 6. How the 360° Geometry & Calibration Work

* **180° Rotational Symmetry & Front/Back Parity:**
  With two identical magnets spaced 180° apart, reed pulses mark half-turn slots (`180° * t / half_period`). Because the two sensors are also 180° apart, an arbitrary initial parity only rotates the entire point cloud rigidly by 180° around the Z-axis (swapping front and back) without distorting its shape.
  * **Quick Fix:** Place an object directly in front of the vehicle and run a scan. If it renders behind (`X < 0`), send the `flip` command. The flip state is saved in exported PLY metadata (`flip=`). Because parity is arbitrary upon acquiring lock, **re-verify after a reboot or rotor lock loss**.
  * **Permanent Hardware Fix:** Offset the magnets asymmetrically (e.g., `170° / 190°`) or add a third index marker; `RotorTracker` already exposes the interval sequence needed to detect asymmetry.
* **Angular & Offset Calibration:**
  Point the vehicle toward a flat wall, run a scan, and tune `kReedAzimuthDeg` and `kRotationDir` in `src/config.h` until the wall appears flat and properly aligned. Measure and update `kRotorAxis*`, `kSensorRadialM`, `kSensorZM`, and `kSensorRangeBiasMm` to match your physical frame.
* **27° Field of View (FoV) Footprint:**
  Each VL53L1X measurement represents the nearest return within a **27° cone**, swept across the integration window (`az_span_deg = 27° + ω * budget`). At range $R$, the circular spot diameter is $2 R \tan(\text{FoV}/2)$. Treat points as volumetric cone centers rather than infinitely thin laser rays.
* **Elevation Kinematics (`kElevationModel`):**
  * `per-sensor` *(default)*: Servo axis 0 tilts Sensor A; servo axis 1 tilts Sensor B.
  * `head-tilt`: Axis 0 controls head pitch (nose up positive); axis 1 controls head roll (left up positive).
  * Servos only step on a reed pulse boundary, and ToF samples are accepted only when their entire integration window falls inside the settled window.

---

## 7. Serial Console Commands

Connect over USB Serial (baud rate is ignored on native USB CDC) and type `help` to list all commands:

| Command | Description |
| :--- | :--- |
| `status` | Print a one-time diagnostic status snapshot |
| `monitor on\|off` | Toggle periodic status output every 500 ms (auto-pauses during export) |
| `motor on\|off` | Enable or disable the rotor drive motor |
Use code with caution.
| rpm <20..250> | Set closed-loop target rotor speed in RPM |
| duty <0..100> / duty auto | Set manual open-loop PWM duty cycle or return to closed-loop PI control |
| scan / scan stop | Run or abort a single 3D elevation sweep and store points in memory |
| sweep on\|off | Toggle continuous automatic elevation sweeps for live 3D scanning |
| steps <d1> <d2> ... | Define elevation angles in degrees (e.g., steps -12 0 12, up to 16 steps) |
| dwell <revs> | Set the number of full rotor revolutions spent at each elevation step |
| elev <deg> | Hold a fixed elevation angle (stops any active sweep) |
| settle <ms> | Set servo settling time per elevation step (0..5000 ms) |
| tofcfg <mode> <budget> [period] | Configure both sensors: short\|medium\|long, budget (>=20 ms short, >=33 ms med/long), period (>=budget) |
| filter <min_mm> <max_mm> <mcps> | Set distance bounds and minimum signal rate (MCPS) filter |
| export ply\|csv\|xyz | Stream the stored point cloud over serial in PLY, CSV, or XYZ format |
| stream on\|off | Toggle real-time @P (point) and @S (status) lines for the web visualizer |
| flip | Invert front/back 180° rotor parity |
| clear | Clear the stored point cloud buffer |
| uart on\|off | Enable or disable binary PointFrame output on UART1 |
| i2c / tof reinit | Scan the I2C bus or re-initialize both VL53L1X sensors |

Sample Status Output

text [   12.5s] MOTOR RUN         rpm  100.1 (inst  99.8) target 100.0 duty  52.3% | pulses 25 revs 12 rej 0 miss 0 | lock YES ToF A ON  OK     d 1234 mm ... 


8. Live Visualization & Point Cloud Capture (tools/)

• Browser 3D Visualizer (tools/lidar_live.html):
Open tools/lidar_live.html in a WebSerial-capable browser (Chrome or Edge), connect to the ESP32-S3 COM port, and enable stream on (or click the UI controls) to inspect the 3D point cloud in real time.
• Python Point Cloud Recorder (tools/capture_cloud.py):
Use the included Python helper script to trigger scans and save exported .ply, .csv, or .xyz point clouds directly to your computer for inspection in CloudCompare, MeshLab, or ROS.

### Quick Steps on Your Screen
* **Copy the code block.** Click the **Copy** icon in the top-right corner of the box above.
* **Paste into GitHub.** Click inside the black editor area next to line `1` (`Enter file contents here`) and press `Ctrl + V`.
* **Preview (optional).** Click the **Preview** tab next to **Edit** to check how the tables and badges render.
* **Save.** Click the green **Commit changes...** button in the top-right corner, then click **Commit changes** in the popup dialog.

<FollowUp>
After you commit the file, would you like to add **images from your `Screenshot/` folder** directly into this README so visitors can see your live 3D point cloud right away?
</FollowUp>
