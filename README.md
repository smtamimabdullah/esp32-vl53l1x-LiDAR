# ESP32-S3 rotating dual-ToF LiDAR (2 x VL53L1X)

A low-cost rotating 360 degree sparse LiDAR built from two VL53L1X time-of-flight sensors, an ESP32-S3 Super Mini, an MPU6050 and a reed switch. It is the perception head of a planned miniature autonomous vehicle. The firmware produces vehicle-relative XYZ points and a live browser dashboard, and it logs raw research data for later analysis.

**Status:** working research prototype. Everything described here has been run on the author's own rig only. Numbers in this README are measurements from that rig, not general guarantees. Items marked **[ASSUMED]** in the code were not measured.

## What it does

- Two VL53L1X sensors sit 180 degrees apart on a rotating platform driven by an N20 gearmotor.
- One reed switch and one magnet give one timing pulse per revolution. Each ToF reading is placed in azimuth by interpolating between two real pulses.
- An MPU6050 gives a gravity-aligned room frame (yaw drifts, it is not corrected).
- Output: live points, ASCII PLY, CSV and XYZ (for CloudCompare), and a binary UART stream reserved for a Raspberry Pi Zero 2 W.
- A single-file browser dashboard (`tools/lidar_live.html`) shows the live cloud, sensor and motor state, and exports a research ZIP (raw ToF samples, reed pulses, IMU, configuration log, point cloud).

## Hardware

| Part | Notes |
|---|---|
| MCU | ESP32-S3 Super Mini (native USB CDC) |
| Sensors | 2 x VL53L1X (TOF400C), I2C addresses set at start-up through XSHUT |
| IMU | MPU6050 |
| Motor | N20 gearmotor through an external MOSFET, PWM |
| Rotor timing | stationary reed switch + one magnet on the rotor |
| Rotating link | slip ring (six wires) |

Confirmed pin map (do not change without updating the code):

| Signal | GPIO |
|---|---|
| I2C SDA | 4 |
| I2C SCL | 5 |
| XSHUT sensor A | 6 |
| XSHUT sensor B | 7 |
| Reed switch | 8 |
| Motor PWM | 1 |
| UART (reserved for Raspberry Pi / USB-serial link) | 43 / 44 |

## Build and run

Requirements: VS Code with the PlatformIO extension (or the PlatformIO CLI).

```bash
pio run -e esp32s3_supermini -t upload
pio device monitor
```

If the board does not enumerate: hold BOOT, tap RESET, release BOOT, then upload again.

Open `tools/lidar_live.html` in Chrome or Edge, connect to the board's serial port (Web Serial), and use the dashboard. A built-in demo mode runs without hardware.

Host tests (no board needed) are in `test/host/`. The full technical description of the firmware, the serial protocol and every configurable assumption is in `docs/FIRMWARE_NOTES.md`.

## Measured results (author's rig, December 2026)

All of the following come from the research exports of this rig. They are single-environment results and should not be read as general accuracy claims.

- **Sample rate:** about 27 Hz per sensor at a 33 ms budget (36 ms period); about 77 to 83 percent of readings valid; the rest are mostly WRAP status near corners and slanted walls.
- **Cloud accuracy:** in a hexagonal test box with known dimensions (apexes 47 cm from the scanner, side walls 25 cm), the point cloud has a median radial error of about 2.4 cm. The mean error with errors capped at 12 cm is 3.6 to 3.7 cm. Most of the remaining error is rounded corners from the roughly 20 degree beam and from rotation during each measurement. The best-fit orientation stayed stable over 70 s.
- **Azimuth method:** extrapolating the azimuth from the previous revolution gave an azimuth error with a standard deviation of about 31 degrees when the speed changed. Waiting for the next reed pulse and interpolating removed this, at the cost of up to one revolution (about 0.47 s) of latency.
- **Motor reference:** with one magnet the speed is measured once per revolution. Measured on this rig: PWM 5/255 gives about 115 RPM, PWM 7 about 129, PWM 12 about 141, and PWM 15 and above about 143 (the speed stops rising).
- **Library finding:** the Pololu VL53L1X library writes the continuous-measurement period without the factor 1.075 that the ST driver applies, so a 33 ms request ran faster than the 33 ms budget and every second cycle was skipped. The firmware compensates and adds a margin (3 ms, **[ASSUMED]**).
- **Reed switch finding:** the reed contact produces a second edge 50 to 70 ms after the real pulse; a 100 ms hard debounce is used.

## Known limitations

- One elevation slice only in the data shown above; elevation scanning with servos exists in the firmware but its servo pins are not finalised.
- Each direction is refreshed about every 0.24 s (two sensors, one revolution of about 0.47 s) and points are delayed by up to one revolution. This matters for any vehicle that uses the data for braking.
- Yaw in the room frame drifts (MPU6050 has no magnetometer).
- The radial offset of the sensor windows from the rotation axis and several controller gains are not independently measured.
- Nothing here has been validated outside the test box.

## Roadmap

Planned, not implemented in this repository yet: a Raspberry Pi Zero 2 W vehicle with a camera, an int8 FOMO object detector, lidar-distance overlay on a low-resolution video feed, a stop zone, and black-road/white-dotted-line following.

## Repository layout

```
src/        firmware (app, control, core, drivers, io, scan)
test/host/  host unit tests (no hardware)
tools/      lidar_live.html dashboard
docs/       FIRMWARE_NOTES.md (detailed notes)
platformio.ini
```

## Versions

Tags `v01` to `v16` correspond to archived firmware folders. The history was rebuilt afterwards from saved copies, so commit dates are upload dates, not the dates the versions were made.

## Research data

Raw research exports (ZIP files from the dashboard) are not stored in this repository. If published, they will be linked here with a persistent identifier.

## Licence

No licence has been chosen yet. Until one is added, all rights are reserved by the author. (Add a `LICENSE` file, for example MIT for code, before inviting reuse.)

## Author

Tamim (GitHub: smtamimabdullah), Department of Information and Communication Technology, Chandpur Science and Technology University.
