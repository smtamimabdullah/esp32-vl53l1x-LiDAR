# ESP32-S3 rotating dual-ToF LiDAR (VL53L1X x2) - firmware

Rotating 360 deg sparse LiDAR for a miniature vehicle. Two VL53L1X sensors sit 180 deg apart on a
platform driven by an N20 gearmotor. A reed switch plus two magnets (180 deg apart) give the rotor
timing. Two servo axes tilt the scan plane. Output: vehicle-relative XYZ points
(**X forward, Y left, Z up, metres**) as live status, ASCII PLY, CSV and XYZ, plus a binary UART
stream reserved for a Raspberry Pi Zero 2 W.

## 1. Build and upload (VS Code + PlatformIO)

1. Install VS Code and the **PlatformIO IDE** extension. Open the folder `esp32s3-lidar` (the one containing `platformio.ini`).
2. The first build downloads the platform `espressif32@6.9.0` (Arduino-ESP32 2.0.17) and the Pololu `VL53L1X` library automatically.
3. Put the Super Mini into the bootloader: hold **BOOT**, tap **RESET**, release **BOOT** (needed for the first flash; later uploads usually work without it).
4. Build and upload:
   ```
   pio run -e esp32s3_supermini -t upload
   ```
   (or the PlatformIO toolbar: Upload).
5. Press **RESET** once, then open the monitor:
   ```
   pio device monitor
   ```
   The port is the board's native USB CDC (`ARDUINO_USB_CDC_ON_BOOT=1`, `ARDUINO_USB_MODE=1`). The monitor is configured not to toggle DTR/RTS, so it does not reset the board.
   If no port shows up, redo step 3. If the port disappears after a reset it is a normal USB re-enumeration.

Host-side unit/simulation tests (no hardware, plain g++):
```
g++ -std=c++17 -Wall -Wextra -Isrc test/host/host_tests.cpp src/core/*.cpp src/control/*.cpp \
    src/scan/*.cpp src/io/CloudExporter.cpp src/io/PointFrame.cpp src/io/CommandParser.cpp src/io/TextStream.cpp \
    -pthread -o host_tests && ./host_tests
```

## 2. Pinout (confirmed, not changed)

| GPIO | Function |
|---|---|
| 4 | I2C SDA, both VL53L1X |
| 5 | I2C SCL, both VL53L1X |
| 6 | ToF A XSHUT -> address 0x30 |
| 7 | ToF B XSHUT -> address 0x31 |
| 8 | Reed switch (normally open, to GND, internal pull-up, FALLING edge) |
| 1 | N20 MOSFET driver PWM (20 kHz, 10 bit) |
| 9, 10 | **Assumed** servo axis 0 / 1 - not final, change `kPinServoA/B` in `src/config.h` |
| 43, 44 | **Assumed** UART1 TX/RX to the Pi (`kPinUartTx/Rx`), stream off by default |

Notes: I2C pull-ups are normally on the VL53L1X breakout boards (check that two boards in parallel do not
make the pull-up too strong, ~2.2 kOhm total is fine at 400 kHz). The motor needs its own supply with a common ground;
use a flyback diode across the N20. The reed contact goes between GPIO8 and GND, no external resistor.
Servo power must not come from the ESP32 3.3 V rail.

## 3. Architecture

```
src/config.h                 every tunable, each marked [CONFIRMED] or [ASSUMED]
src/core/       (hardware independent, host tested)
  RotorTracker               reed pulses -> RPM (30/interval), lock, missed/bounce handling, phase interpolation
  Geometry                   sensor azimuth + elevation + mounting offsets -> ray -> XYZ (per-sensor or head-tilt model)
  PointCloud, Types
src/control/MotorControl     start kick -> feed-forward spin-up -> PI with anti-windup, stall fault
src/scan/
  ElevationScanner           servo steps, settle time, whole-revolution dwell, "settled window" bookkeeping
  ScanEngine                 fuses ToF sample + rotor phase + elevation window -> ScanPoint, sinks (UART/logging)
src/io/
  CloudExporter              PLY / CSV / XYZ line streamer (paced, non-blocking)
  PointFrame                 CRC-protected binary frame for the Raspberry Pi link
  UartStream                 IPointSink on UART1
  CommandParser              serial console grammar
src/drivers/  (ESP32 only)   TofArray (2x VL53L1X, XSHUT sequencing, watchdog), ReedSwitch (ISR ring buffer),
                             MotorDriver, ServoActuator (slew-limited), hal/Pwm.h (LEDC, core 2.x and 3.x)
src/app/App.*                wiring and the cooperative main loop (no delay() in the loop)
```
Loop order: reed pulses -> servo state machine -> ToF samples -> motor control -> scan events -> console -> paced export.
Reed edges are timestamped in the ISR with the 1 us `esp_timer`, so serial or I2C latency never distorts rotor timing;
each ToF sample carries its own mid-integration timestamp and the rotor phase is interpolated *at that timestamp*.

## 4. How the 360 deg geometry works (read this once)

* **Two identical magnets = phase known only modulo 180 deg.** The firmware therefore never treats a reed pulse as a unique
  360 deg index. It counts half-turn "slots"; inside a slot the phase is interpolated (`180 deg * t / half_period`), the slot
  parity (even/odd) is an arbitrary label.
* **Why this is harmless for the cloud shape:** the two sensors are 180 deg apart, so a wrong parity swaps which sensor is
  assumed to look where. Every point still lands at the correct *relative* position - the whole cloud is only rotated rigidly
  by 180 deg about the rotor axis (front/back swapped).
* **Resolving it:** run a scan with an obvious object straight ahead of the vehicle. If it appears behind (X negative), send `flip`.
  The flag is part of the exported metadata (`flip=` in the PLY comment). **It must be checked again after every rotor lock loss or
  reboot**, because the parity label is arbitrary each time lock is acquired. To fix this permanently, add a mechanical asymmetry
  (e.g. magnets at 170/190 deg instead of 180/180, or a third marker); the tracker already exposes the interval sequence that would be needed.
* **Calibrating the angle:** `kReedAzimuthDeg` is the azimuth of sensor A when a magnet is at the reed. Point the platform at a flat wall,
  scan, and adjust it (and `kRotationDir`) until the wall is straight and where you expect it. Measure and enter `kRotorAxis*`,
  `kSensorRadialM`, `kSensorZM`, `kSensorRangeBiasMm` for the real mounting offsets.
* **27 deg FoV is a region, not a ray.** Each point is the centre of its FoV. `az_span_deg` = 27 deg + rotation during the 33 ms integration
  (`omega * budget`), `footprint_m` = `2 * range * tan(FoV/2)` is the diameter of the observed area at that range. Do not use points as exact
  ray hits; a nearest object anywhere in that cone can produce the reading.
* **Elevation:** `kElevationModel = per-sensor` (default): servo axis i tilts sensor i's line of sight. `head-tilt`: axis 0 = pitch (nose up positive),
  axis 1 = roll (left up positive) of the whole head. The servos only move at a reed pulse (clean half-turn boundary), a point is accepted only if its
  entire 33 ms integration window lies inside the settled window, and every elevation step lasts a whole number of revolutions (`dwell`).

## 5. Serial console

115200 is irrelevant on native USB. Commands (also `help`):

| Command | Meaning |
|---|---|
| `status` / `monitor on\|off` | status block now / every 500 ms |
| `rpm <v>` | target RPM (20..350), closed loop |
| `pwm <0..255>` / `pwm auto` | manual open-loop motor PWM (same as `duty`, other scale); RPM is only measured from the reed. `auto` returns to closed loop |
| `motor on\|off` | motor enable |
| `duty <0..100>` / `duty auto` | manual open-loop PWM for bring-up / back to closed loop |
| `scan` / `scan stop` | one elevation sweep, points stored in the cloud |
| `steps -12 0 12` | elevation steps (deg, up to 16) |
| `dwell <revs>` | revolutions per elevation step |
| `elev <deg>` | hold a fixed elevation (stops any sweep) |
| `sweep on\|off` | continuous elevation sweeps, restarted automatically (live 3D) |
| `frame vehicle\|room` | points in the hub's own frame (default), or rotated by the MPU6050 attitude into a gravity-aligned room frame. Refused while scanning or if the IMU is not ready; clears the stored cloud |
| `imu [status\|cal\|zero]` | MPU6050 status / gyro bias calibration (hold still ~2 s) / current heading becomes yaw 0 |
| `scan free [deg]` | endless scan at one elevation (default 0): move the hub by hand, end with `scan stop` |
| `settle <ms>` | servo settle window per elevation step (0..5000) |
| `tofcfg <short\|medium\|long> <budget_ms> [period_ms]` | ToF distance mode / timing budget / period, both sensors, full FoV kept. Min budget 20 ms (short), 33 ms (medium/long); period >= budget; refused while scanning |
| `filter <min_mm> <max_mm> <min_signal_mcps>` | validity filter applied before points enter the cloud/stream |
| `export ply\|csv\|xyz` | dump the last scan |
| `stream on\|off` | live `@P` (point) and `@S` (status) lines for the GUI, see section 10 |
| `clear`, `flip`, `uart on\|off`, `i2c`, `tof reinit` | see `help` |

Status block (every 500 ms, silenced while an export streams):
```
[   12.5s] MOTOR RUN         rpm  100.1 (inst  99.8) target 100.0 duty  52.3% | pulses 25 revs 12 rej 0 miss 0 | lock YES
          ToF A ON  OK     d 1234 mm sig  5.20 amb  0.30 Mcps | az  123.4 el   0.0 | n 400 ok 380 i2c-err 0
          ToF B ON  OK     d 2210 mm sig  3.10 amb  0.20 Mcps | az  303.4 el   0.0 | n 400 ok 391 i2c-err 0
          SCAN idle     step 0/3 | cloud 0/4000 pts, valid 0 | valid total 780 | reed isr 25 bounce 0 | flip off | loop max 4100 us
```

## 6. First power-up checklist

1. Motor and servos unpowered. `i2c` must list **0x30 and 0x31** (and nothing at 0x29). If a sensor is missing, check XSHUT wiring/pull-up;
   if your module has no XSHUT pull-up set `kXshutReleaseHighZ = false`.
2. `duty 30`, spin up by hand or with the motor, watch `reed isr` and `pulses` count (two per revolution). Bounce shows in `bounce`.
3. `duty auto` -> the controller kicks, spins up and locks. **Tune `kKp`, `kKi`, `kFfDutyPerRpm`, `kMinRunDuty` on the real motor**
   (the defaults are generic). A `FAULT` means: no reed pulses at 100 % duty.
4. Enable servos, check direction (`kServoDir`), centre (`kServoCenterDeg`) and limits (`kAxisLimitDeg`) with `elev 10`, `elev -10`, before the first sweep.
5. Calibrate angle/offsets (section 4), then scan.

## 7. Capture the point cloud and inspect it in CloudCompare

The firmware prints the file between `@@CLOUD_BEGIN ...` and `@@CLOUD_END ...` lines. The helper script cuts it out:
```
pip install pyserial
python tools/capture_cloud.py COM5 --scan --format ply       # start a sweep, wait for it, export
python tools/capture_cloud.py COM5 --format csv              # export the stored scan again
```
Close the PlatformIO monitor first. (Without the script: `export ply` in the monitor and copy the text between the markers into a `.ply` file.)

**PLY** (recommended): `File > Open`, accept the defaults. The per-point fields appear as scalar fields (`t_s`, `sensor`, `valid`, `range_status`,
`range_mm`, `signal_mcps`, `ambient_mcps`, `azimuth_deg`, `elevation_deg`, `az_span_deg`, `footprint_m`, `step`). RGB colours the sensors
(A orange, B blue). Select the cloud, *Properties > Scalar Fields* to colour by any field (e.g. `signal_mcps` to find weak returns,
`step` to see the elevation layers, `t_s` to see motion smear). The header carries comments with RPM, target RPM, steps and flip.
Use *Edit > Scalar fields > Filter by value* on `valid`/`signal_mcps` to clean up, and increase the point size (*Display > Point size*) to
approximate the broad 27 deg observation footprint.

**CSV / XYZ**: `File > Open`, in the ASCII dialog choose separator *comma* (CSV) or *space* (XYZ), tick *Extract scalar field names from first line*
(the XYZ header is a `//` comment), and assign the first three columns to X, Y, Z; the rest become scalar fields.

Axes: X forward (red), Y left (green), Z up (blue). Turn on *Display > Show axes*. The vehicle origin is `kRotorAxis*`.

## 8. Configurable assumptions to verify (all in `src/config.h`)

| Item | Default | Why it is an assumption |
|---|---|---|
| Servo GPIOs | 9, 10 | not finalised |
| Servo pulse range, centre, direction, slew | 500-2500 us, 90 deg, +1, 240 deg/s | depends on your servos |
| Elevation model / step gains | per-sensor tilt, steps -12/0/12 deg | mechanical layout not specified |
| Rotor axis, sensor radial/Z offsets, range bias | all 0 | must be measured |
| Reed azimuth, rotation direction | 0 deg, +1 | calibrate with a wall |
| Distance mode / timing budget / period | Medium (~2.9 m dark), 33 ms, 33 ms | 30 Hz per sensor; Short mode gives better ambient immunity |
| Timestamp bias | 1 ms | detection latency, refine with a rotating-wall test |
| Valid range / min signal | 40-3600 mm / off | only status 0 (RangeValid) is accepted as valid |
| Motor feed-forward / PI gains / min run duty | 1/200, 0.002, 0.003, 15 % | generic, tune on the motor |
| Target RPM | 100 | trade-off, see below |
| UART pins / stream | 43/44, off | Pi link is future work |

**Resolution trade-off:** each sensor delivers 30 samples/s. At 100 RPM that is one point per 19.8 deg per sensor
(about 10 deg combined) and an azimuth smear of 27 + 19.8 = 46.8 deg per observation. Lower RPM sharpens the cloud
(60 RPM: 11.9 deg/sample, 38.9 deg span) at the cost of a slower sweep. A scan takes `steps x dwell x 60/RPM` seconds.

## 9. Extension points

* **Pi Zero 2 W / Foxglove / logging:** implement `lidar::IPointSink` (see `UartStream`) - receives every valid point with timestamp, sensor ID,
  signal and ambient rates. Frame format in `src/io/PointFrame.h` (little endian, CRC16-CCITT), enable with `uart on` or `kEnableUartStream`.
* **Obstacle tracking / Edge Impulse INT8 regression:** run on the Pi from the stream, or add a sink on the ESP32.
* **Other actuators:** implement `IElevationActuator`.

## 10. Live GUI (`tools/lidar_live.html`)

A single HTML file, no installation. It reads the live stream over USB with the browser's Web Serial API.

1. Use **Chrome or Edge on a desktop** (Firefox and Safari have no Web Serial). Close the PlatformIO serial monitor first, only one program can hold the port.
2. Open `tools/lidar_live.html` (double-click, or drag it into Chrome). If your browser refuses the `file://` page, run `python -m http.server` in `tools/` and open `http://localhost:8000/lidar_live.html`.
3. Click **Connect board** and pick the ESP32-S3 port. The page sends `monitor off` and `stream on` for you, and `stream off` / `monitor on` when you disconnect.
4. **Demo (no hardware)** runs the same page on a simulated room, to try the controls first.

It shows: top / side / 3D point view (points fade with age, FoV cones of both sensors), RPM / target / duty / lock / pulses / revolutions,
both ToF sensors (status, distance, signal, ambient, azimuth/elevation), scan state and point counts, buttons for motor, RPM, scan, flip and export,
and a console. **Download scan (from board)** saves the exported PLY, **Save live view as PLY** saves whatever is currently buffered (last 20000 points).

Stream format (plain text, also visible in any serial monitor):
`@P,t_ms,x,y,z,sensor,range_mm,signal,ambient,step,az,el,in_scan` per valid point (about 60 per second) and one `@S,...` status line every 500 ms.

### 10.1 Controls for tuning (v2)

* **Motor PWM slider** (0..255, sends `pwm N`). The RPM shown is measured from the reed switch (2 pulses per turn). The slider follows the board's duty when you are not dragging. An optional **Hold this RPM** box (20..350) switches back to closed loop.
* **ToF settings:** mode, timing budget, period, valid range, minimum signal. Presets Fast / Balanced / Reach.
* **Elevation:** hold slider (-45..45), sweep from/to/steps, revolutions per step, servo settle, **Continuous 3D sweep**. A red banner appears in Side/3D view when elevation is not changing.
* **Metrics tab:** per-sensor sample rate and valid %, points/s, points per revolution, azimuth pitch, max azimuth gap, 5 degree-bin coverage, elevation layers and span, Z span, range sigma (last 100 readings per sensor, meaningful only for a static target), signal and ambient.
* **Datasheet tab:** "Add to datasheet" stores the current window (2..20 s) with a note; rows persist in the browser and download as CSV.
* **Auto test tab:** runs every PWM x mode x budget combination (period = budget) at the current fixed elevation, waits for lock, a steady reed RPM (within 3 percent over 2 s) and the new ToF setting, measures N seconds, appends one row each.

### 10.2 Why a scan looks 2D, and what increases density

* Both sensors only see the plane perpendicular to the spin axis. Height only appears when the scan plane is tilted by the servos, so with servos idle (0 deg) the cloud is a flat slice. Use `sweep on` or `elev 20` and check Side view. The firmware commands the angle but cannot measure it.
* An MPU6050 does not add vertical coverage. It could only measure the tilt (feedback / attitude compensation) and shares the I2C bus (address 0x68, no conflict with 0x30/0x31). It has no magnetometer, so it cannot resolve the 180 degree heading ambiguity either.
* Azimuth pitch per sensor = 6 x RPM / sample_rate degrees (100 RPM at 30 Hz = 19.8 deg). Denser: lower RPM, shorter budget/period (min 20 ms short, 33 ms medium/long), more revolutions per elevation step, more elevation steps. Each costs scan time or range/accuracy, which is what the Auto test table measures.
* `kMaxPoints` (4000 stored points per scan) is in `src/config.h`; the live view keeps up to 20000 in the browser independently.
* **High RPM costs density.** Azimuth pitch is 6 x RPM / sample_rate: at 350 RPM and 30 Hz that is 70 degrees between samples per sensor (about 5 points per turn each), and the 33 ms integration smears over about 70 degrees. Use the PWM matrix to see where the useful limit is for your target density. `kFfDutyPerRpm` (350 RPM at 100 percent) is only the open-loop start guess in closed-loop mode; tune it and `kKp`/`kKi` on the real motor.
* **Scan capture view (no fading):** the **Show** selector switches between *Live (fading)*, *Scan capture (stays)* and *Both*. The firmware now tags every `@P` point with an `in_scan` flag (13th field, 1 = stored in the scan cloud), so a capture holds exactly the scan's points and works even when the whole scan lasts less than one 500 ms status interval (at high RPM a 3-step scan can take about a second). Older 12-field firmware falls back to the status line. The capture never fades, and holds up to 60000 points. **Save capture as PLY** writes it; **Clear the capture when a new scan starts** is on by default (turn it off to accumulate several scans). With *Continuous 3D sweep* every sweep restarts the capture, so it shows the latest sweep. The authoritative per-scan file is still **Download scan (from board)**, which comes from the board's stored cloud and has no 0.5 s edge uncertainty.
* **Capture scan button** (view bar): one click selects the capture view, empties it, sends `sweep off` and `scan`. If the board refuses (for example rotor not locked) the reason appears in the top-right message and the console.

## 11. MPU6050 room-frame mode (rotate the hub by hand, capture the space around it)

**What it does.** The MPU6050 measures the orientation of the hub. With `frame room` every ToF point is rotated by that orientation, interpolated to the point's own mid-integration time (IMU read at 200 Hz, 640 ms history), so points land in one fixed gravity-aligned frame. Rotating the whole hub in roll, pitch and yaw then paints the directions you sweep through. The orientation alone does not measure space; the lidar ranges do. The current vehicle-frame mode is unchanged and remains the default.

**Wiring and mounting [ASSUMED, see `config.h`].** Same I2C bus as the ToF sensors (SDA GPIO4, SCL GPIO5), address 0x68 (AD0 low). Mount the chip on the stationary base, not on the rotor, otherwise gyro Z reads the rotor speed. `kImuMount` maps the chip's axes to the vehicle frame (X forward, Y left, Z up); the default is identity (chip flat, component side up, chip X forward). If the cloud rotates the wrong way when you tilt the hub, fix `kImuMount`, nothing else.

**Procedure.**
1. Power up with the hub still: the gyro bias is calibrated automatically (about 1.5 s). Repeat with `imu cal` if the temperature changed or it said FAILED.
2. Point the hub where "forward" should be and run `imu zero`.
3. `frame room`, spin up the rotor, then `scan free` (GUI: **Free capture**) and rotate the hub slowly around its own centre. End with `scan stop`. In the GUI, use the 3D tab and the Scan capture view.
4. Slow rotation gives denser coverage: each sensor delivers about 30 points per second. The *Sphere cells hit* tile shows how many 15 degree cells of the sphere hold at least one point.

**Limits (physics, not bugs).**
* Roll and pitch stay accurate because gravity corrects them. Yaw is only the integrated gyro, so it drifts (no magnetometer): keep sweeps short and `imu zero` before each. A magnetometer would be needed to fix it.
* Rotate on the spot. The IMU cannot measure position, so carrying the hub across the room smears the cloud.
* Strong hand acceleration (|a| further than 0.25 g from 1 g) is ignored by the filter so it is not mistaken for gravity, which briefly leaves roll and pitch to the gyro.
* The 180 degree magnet ambiguity of the rotor is not resolved by the IMU; use `flip` as before.
* While the IMU is offline or calibrating, room-frame points are dropped (never stored in the wrong frame); `imu` shows the drop counter.

**GUI.** The IMU card shows online state, calibration, roll/pitch/yaw and a live model of the hub, with the frame selector, **Calibrate gyro** and **Zero yaw**. In Demo mode three sliders (and Auto-rock) turn the simulated hub so the whole chain can be tried without hardware. The datasheet gets `sphere cells %` and `frame` columns.

**Verification status.** Host tests cover the quaternion maths, filter convergence (0.34 degree tilt error with a 0.3 deg/s gyro bias), timestamp interpolation, calibration rejection, the room-frame transform in the full scan pipeline (points checked against room walls after undoing a moving attitude) and the dropped-points behaviour. The driver was compiled against Arduino stubs only: it has not run on a real MPU6050, so check `imu` after flashing (WHO_AM_I must read 0x68, rate near 200 Hz).
* **Capture view diagnostics:** the view bar shows `capture: N pts, L layer(s), el span X°, sphere Y%` for the stored capture. The "flat" banner now judges the data being displayed (the capture in capture mode), and says why a capture is flat: *Free capture* holds one elevation, so in the vehicle frame it is a single ring by design; use *Capture scan* (elevation steps), `elev`, or the room frame while rotating the hub. An empty capture shows a hint, and if no scan points arrive within 4 s of a capture request the panel says whether the rotor is unlocked, the board did not start the scan, or no valid ToF readings arrive.


## 12. Real-time architecture (dual core, bus protection)

| Core | Task (priority) | Does |
|---|---|---|
| 1 | `loopTask` (1) | scan engine, rotor tracker, motor loop, console; consumes the ToF ring |
| 1 | `lidar_tof` (3) | VL53L1X polling + timestamps -> lock-free ring (`rt::tofRing()`) |
| 0 | `lidar_io` (3) | attaches the reed GPIO ISR (so the ISR runs on core 0), polls the MPU6050, runs the attitude filter |
| 0 | `lidar_tx` (2) | the only writer to the USB CDC; drains the `io::tx` byte ring |

* **I2C**: `drivers::I2cBus` = FreeRTOS mutex around whole transactions (bounded waits: `kBusWaitMs`, `kBusInitWaitMs`), `Wire.setTimeOut(kI2cTimeoutMs)`, and bus recovery (9 SCL pulses + STOP + peripheral restart, rate limited) after 3 consecutive errors. Failing to get the mutex is a *skipped sample*, never a device error, so one sensor's slow init can no longer mark the other offline.
* **ToF fixes**: the stale watchdog no longer fires on the sensor that merely was not looked at while the other one initialised; samples found after a polling gap > `kTofMaxPollGapUs` are dropped (their timestamp, hence azimuth, would be wrong); `requestReinit()` and `configure()` are thread-safe.
* **IMU**: `ImuHub::update()` runs only on the IO task; the loop reads a spinlock-protected snapshot and a locked attitude history. `imu cal` / `imu zero` are request flags executed by the IO task.
* **Serial**: nothing in the acquisition path touches USB any more; a slow or absent PC only fills the 8 KB TX ring (messages are dropped whole, counted in `tx drops`).
* **Diagnostics**: the monitor status gains an `RT` line (task wake-up gaps, IMU rate, ring overruns, late drops, bus recoveries, lock timeouts, TX drops). The `@S` / `@P` protocol is unchanged.
* **Optional**: `kImuSeparateBus` (+ `kPinImuSda` / `kPinImuScl`) moves the MPU6050 to `Wire1`; OFF by default because it needs rewiring. Your confirmed GPIOs are untouched.
* RAM cost: about 8 KB TX ring + 1.4 KB ToF ring + 13 KB task stacks.
* Not verified on hardware; the stack sizes and task priorities in `config.h` are [ASSUMED] starting values. The `RT` line shows whether the gaps stay small.

## 13. Finding the cause of random resets
* At every boot the console prints `BOOT #n ... last reset reason: ...`. **BROWNOUT** = the 3V3 rail dipped (motor inrush / shared wiring); **PANIC / WATCHDOG** = a firmware fault. The monitor status shows `boots (abnormal N)` and the free stack of each task (`STACK free bytes`): a value near 0 means that task needs a bigger `k...TaskStack`.
* `kReedDebounceUs` is now 20 ms (350 RPM = 85 ms between pulses). `kMotorMaxRiseDutyPerS` limits how fast PWM may rise (falling is immediate).
* Hardware checklist if BROWNOUT appears: flyback diode across the N20 motor, 470-1000 uF electrolytic + 100 nF ceramic across the motor terminals and at the ESP 5V/3V3 input, 100 nF at each sensor, motor ground returned to the supply directly (star ground), motor on its own supply or a regulator able to take the start-up current.

## 14. Fast attitude line
With the stream on and the IMU online the firmware sends `@Q,t,qw,qx,qy,qz` every `kAttitudePeriodMs` (40 ms, 25 Hz, about 1.2 KB/s). The 500 ms `@S` line used to be the only carrier of the attitude, so the GUI hub model and roll/pitch/yaw updated just twice a second. Unknown lines are ignored by older GUIs. The monitor's `RT` line shows the real IMU rate (`imu .. Hz`) and `skips`.

## 15. Fixed sensor pitch, auto room frame, lower bus load
* `kSensorMountElevDeg = {+11, 0}` ([ASSUMED] 11 deg, set your measured value): fixed mounting pitch added to the servo elevation of each sensor in every ray (and so in `az/el`, `@P` and the exports). Not subject to `kAxisLimitDeg`.
* `kAutoRoomFrame = true`: once the IMU is ready the firmware switches to the ROOM frame, the only frame in which pitch/roll rotate the cloud. `frame vehicle` overrides it.
* After each sample a sensor is left alone until `kTofEarlyWakeUs` before the next one is due; a missing sensor is retried with back-off (2 s .. 30 s). `kImuHoldUs` / `kImuMaxDtS` make the attitude survive short bus stalls.

## 16. Unified capture, simplified controls, research export
* **One point pipeline**: the firmware streams every point continuously; the GUI puts each one into BOTH the live buffer (fading view) and the capture buffer (kept until *Clear capture*, cap 60000). The *Show* menu only chooses what is drawn, so switching Live / Capture / Both never loses or stalls anything. Capture no longer depends on a firmware scan state.
* **Min start distance** (cm, default 4 = 40 mm) is the same value as the lower end of *Valid range mm*; it is sent to the board (`filter`) and also hides nearer points in both views.
* **Controls**: open-loop PWM slider + number (0-255), one Motor ON/OFF button, reed RPM / pulses / revs readout; ToF mode, budget, period, valid range, min signal (slider + number). Servo sweep controls are gone from the GUI (the firmware commands still exist). 3D elevation comes from the MPU6050 (room frame, auto-selected).
* **Reed ISR**: after every edge the pin interrupt is masked for `kReedBlankUs` (1500 us) and re-enabled by the IO task, so bounce bursts no longer enter the ISR at all. Pulse *acceptance* debounce stays `kReedDebounceUs` (20 ms): bounce edges were measured closer than 3 ms apart, so a 1.5 ms acceptance window would let chatter through as false pulses (350 RPM = 85 ms between real pulses).
* **ToF**: I2C 400 kHz (`setClock`), non-blocking `dataReady()` polling per sensor, one burst read per result under the bus mutex; after a failed transfer the interrupt is cleared at once so the next cycle is armed. WRAP and other bad statuses are flagged invalid, never delay the stream.
* **Research tab** (GUI): sections 1-7 and a 7-file export (ZIP or separate files): `tof_measurements.csv`, `imu_data.csv`, `rotor_motor_data.csv`, `ground_truth.csv`, `experiment_metadata.json`, `calibration.json`, `point_cloud.ply`. Board console: `rawlog on|off` (streams `@T` raw ToF incl. invalid, `@R` reed pulses, `@I` IMU 50 Hz with temperature), `calib` (`@C` JSON). All lines carry the board clock in microseconds (one clock for ToF, reed, IMU); `t_host_ms` and the clock offset in the metadata tie it to the browser clock. Ground truth is typed or pasted in by you (no sensor measures it).

## 17. Boot defaults, 8x8 ROI, level sensors
* Both sensors level (`kSensorMountElevDeg = {0, 0}`); ROI 8x8 centred on SPAD 199 (`kTofRoiSize`, `kTofRoiCenter`, `kTofFovDeg = 19.5`, [ASSUMED] from ST's ~1 deg per SPAD row; set 16 to return to 27 deg).
* Boot: Long, 33/33 ms, 60-3500 mm, 1.5 Mcps. Reed: 1.5 ms interrupt mask + 30 ms acceptance debounce + level check in the ISR.
* Dashboard **Default** button (next to Fast / Balanced / Reach) applies the same ToF values plus Room frame, 12 s, 4 m, height colour, Both; the same values are the page-load defaults.

## 18. One magnet, speed hold, 3 s settle, ToF period fix

**One magnet.** `cfg::kPulsesPerRev = 1`: one reed pulse per revolution, so the azimuth is unique (no 180 deg ghost, `flip` has no effect). Set it to 2 only for the old two-magnet rotor. Reed debounce is now 100 ms (the reed gave a second edge 50 to 70 ms after every real pulse), lock after 3 pulses, min/max pulse interval 100 ms / 6 s.

**ToF 33 / 62 ms alternation (cause found by reading the driver, not yet confirmed on the board).** The Pololu `startContinuous(ms)` writes `ms * osc_calibrate_val`; ST's reference writes `ms * 1.075 * osc_calibrate_val`. The sensor therefore ran 7.5 % too fast (33 ms asked, 30.7 ms real, matching the measured 30 to 31 ms) which is shorter than the 33 ms budget, so it skipped every second cycle. Fix: `TofArray::impArg()` multiplies by `kTofImpScale = 1.075`, and the real period is forced to at least budget + `kTofPeriodMarginMs` (3 ms, **assumed**; raise it if `ok` rate still alternates). Defaults: Long 33/36 ms (about 28 Hz per sensor), Short 20/23 ms (about 43 Hz). The `tofcfg` reply says when the period was raised.

**Motor.** Feed-forward duty = target x dutyPerRpm; a slow PI trims it (`kKp 0.0008`, `kKi 0.0010`, integral limit 0.25, **assumed gains, tune on the motor**). dutyPerRpm is learned while within 8 % of the target, with the integrator compensated so the output never jumps. Soft start: duty may rise 50 %/s.
- **SETTLE**: for `kStartupSettleMs = 3000` after every start (manual PWM or closed loop) the duty is held, the PI is frozen, and ToF samples are not added to the cloud (they are still logged in the research files).
- **Manual to closed loop**: find the PWM that gives about the target RPM, then `rpm 100` and `pwm auto` (dashboard: Hold target RPM). The current PWM becomes the feed-forward, no kick, no new settle.
- Motor state shown: `SETTLE`, `MANUAL`, `RUN`, `SPINUP`, `FAULT` (a stale `FAULT` was shown under manual PWM before).

**Dashboard.** Target RPM field, Hold / Release button, target-error row, SETTLE countdown. Period box follows "= budget + 3 ms". The Fast / Balanced / Reach buttons now work (they had no click handler): Short 20 ms max 1300 mm, Medium 33 ms max 2900 mm, Long 50 ms max 3500 mm. Research files use `pulse_slot` and `pulse_interval_*` and drop corrupt serial lines (`rejected_corrupt_lines`).

Tested on the host only (simulated motor, scan geometry, GUI demo); nothing has run on the real board.

## 19. SPAD ROI and two-zone mode (VL53L1X)

The VL53L1X has ONE histogram for the whole ROI, so it always returns one distance per measurement. What you can change:
- `roi <size>` or `roi <w> <h> [centre]` (4..16, centre SPAD 0..255, default 8 8 199): a smaller ROI narrows the beam, so a reading blurs less while the rotor turns, at the price of less signal. The horizontal FoV used for the cones and `az_span` is interpolated from 16 = 27 deg, 8 = 19.5 deg, 4 = 15 deg (**assumed**, check ST's datasheet). Which of w / h points along the rotation depends on how the module is mounted: try `roi 4 16` and `roi 16 4`, see which one makes a thin object narrower.
- `zones <centreB> [split_deg]` (**experimental**, `zones off` to stop): the sensor alternates ROI centre A (the `roi` centre) and B every reading (stop, set ROI, start). Zone A is placed `-split/2` and B `+split/2` in azimuth. Default split = (B - A) / 8 columns x 27/16 deg (**assumed** SPAD numbering, +8 per column in 128..255; e.g. `zones 231` = 4 columns right of 199, about 6.8 deg). If the two zones look swapped, give a negative split. Because of the stop / start, expect a LOWER rate than the normal continuous mode; check the `@T` rate with `rawlog on` (the `zone` column of `tof_measurements.csv`).
- Points per second per sensor do not increase on the VL53L1X; zones only interleave two azimuths.
- `roi` / `zones` are refused while a scan runs; the dashboard Default button restores 8 x 8 at 199 and one zone.
- Not tested on the board. Host tests cover the commands only.

## 20. Research export changes (Dec 2026)
- `tof_measurements.csv`: `zone_id` is 0/1 (the ROI zone of the reading; always 0 unless `zones` is on, it is NOT the sensor) and `config_id`. `experiment_metadata.json` has `config_log`: one entry per setting change (id, host time, ToF mode, budget, period, ROI, zone B, range filter, min signal, target RPM, PWM, point frame). Compare windows by `config_id`, not by guessing from time.
- Stricter filters in the dashboard: status rows must carry a known motor state, points must have a sane range / az / el / integer step 0..255 (a spliced serial line used to leave `680339927` in the PLY `step` property).

## 21. Exact azimuth (delay-and-interpolate) and sensor radial offset

Box test finding: azimuth extrapolated from the previous revolution had SD ~31 deg error when the speed changed
between revolutions (offline reed-timeline azimuth gave a clean box). Now each ToF sample waits in a 128-entry queue
until a reed pulse NEWER than its mid-time is known, then its azimuth is interpolated between two real pulses.
- Latency: up to one revolution (~0.6 s at 100 RPM). Cloud points appear that much later.
- Fallback to extrapolation: no newer pulse within `kExactMaxWaitSlots` (1.6) slot-periods + 50 ms, or queue full. [ASSUMED values]
- Switch: `cfg::kExactAzimuth` in config.h (compile-time). `@T` raw log is unaffected (logged before the delay).
- `kSensorRadialM` is still {0,0}: MEASURE the distance from each sensor window to the rotation axis and set it
  (the box data suggests ~0.02 m, inferred, not measured).
- Use "Hold target RPM" while scanning; changing PWM during a scan smears the cloud.
- Not tested on the real board.
