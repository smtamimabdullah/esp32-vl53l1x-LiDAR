#pragma once
// =============================================================================
//  config.h - every tunable and every assumption of the firmware lives here.
//
//    [CONFIRMED]  comes from the project specification - do not change.
//    [ASSUMED]    reasonable default that YOU must verify / measure / tune.
// =============================================================================
#include <stddef.h>
#include <stdint.h>

namespace cfg {

constexpr int kNumSensors = 2;

// ---- [CONFIRMED] pinout ------------------------------------------------------
constexpr int kPinSda      = 4;   // I2C SDA, both VL53L1X
constexpr int kPinScl      = 5;   // I2C SCL, both VL53L1X
constexpr int kPinXshutA   = 6;   // ToF A XSHUT
constexpr int kPinXshutB   = 7;   // ToF B XSHUT
constexpr int kPinReed     = 8;   // normally-open reed switch (to GND, internal pull-up)
constexpr int kPinMotorPwm = 1;   // N20 MOSFET driver PWM
constexpr int kXshutPin[kNumSensors] = {kPinXshutA, kPinXshutB};

// ---- [ASSUMED] pins not finalised in the spec (change freely) -------------------
constexpr int kPinServoA = 9;     // servo axis 0
constexpr int kPinServoB = 10;    // servo axis 1
constexpr int kPinUartTx = 43;    // future Raspberry Pi Zero 2 W link (UART1, remapped)
constexpr int kPinUartRx = 44;

// ---- VL53L1X ------------------------------------------------------------------
constexpr uint8_t  kTofDefaultAddr = 0x29;                       // [CONFIRMED]
constexpr uint8_t  kTofAddr[kNumSensors] = {0x30, 0x31};         // [CONFIRMED]
constexpr bool     kXshutReleaseHighZ = true;   // [ASSUMED] release XSHUT as INPUT (module pull-up enables the sensor).
                                                //   false = drive XSHUT HIGH (use if your module has no pull-up).
constexpr uint32_t kI2cClockHz = 400000;        // [ASSUMED] 400 kHz; VL53L1X supports up to 1 MHz
constexpr int      kTofDistanceMode = 2;        // 0=Short(~1.3m) 1=Medium(~2.9m) 2=Long(~3.6m) (dark, datasheet typ.); Long = boot default
constexpr uint32_t kTofTimingBudgetUs = 33000;  // [ASSUMED] 33 ms = minimum for Medium/Long in the Pololu driver
constexpr uint32_t kTofPeriodMs = 36;           //           REAL inter-measurement period (ms). Firmware raises it to budget + kTofPeriodMarginMs if lower
constexpr uint32_t kTofPeriodMarginMs = 3;      // [ASSUMED] the sensor needs about this much more than the budget per cycle (VHV / readout); with less, every 2nd cycle is skipped (the 33/62 ms pattern)
constexpr float    kTofImpScale = 1.075f;       // ST ULD writes IMP = ms * 1.075 * osc_calibrate_val; the Pololu driver omits the 1.075, so the sensor ran 7.5 % too fast (33 ms -> 30.7 ms, shorter than the budget)
constexpr float    kTofZoneDegPerColumn = 27.0f / 16.0f;  // [ASSUMED] azimuth shift per SPAD column between two ROI zones (16 columns = 27 deg). SPAD numbering [ASSUMED]: +8 per column in 128..255
constexpr float    kTofFovDeg = 19.5f;          // [ASSUMED] FoV of the 8x8 ROI below (ST: 16x16 = 27 deg, about 1 deg per SPAD row down to 4x4 = 15 deg)
constexpr uint8_t  kTofRoiSize = 8;             // SPAD ROI width = height (16 = full 27 deg, min 4)
constexpr uint8_t  kTofRoiCenter = 199;         // optical centre SPAD of the array
constexpr uint32_t kTofPollIntervalUs = 2000;   // data-ready poll interval per sensor
constexpr int32_t  kTofTimestampBiasUs = 1000;  // [ASSUMED] detection latency subtracted from the data-ready time
constexpr uint16_t kMinValidRangeMm = 60;       // boot filter
constexpr uint16_t kMaxValidRangeMm = 3500;     // boot filter
constexpr float    kMinSignalMcps = 1.5f;       // boot filter (0 = disabled)
constexpr uint32_t kTofStaleMs = 500;           // no data for this long -> re-initialise that sensor
constexpr uint32_t kTofRetryMs = 2000;          // first retry interval for an offline sensor
constexpr uint32_t kTofRetryMaxMs = 30000;      // retries back off (x2) up to this: a dead sensor must not keep stealing the bus every 2 s
constexpr uint32_t kTofEarlyWakeUs = 8000;      // after a sample, do not touch that sensor again until period - this (about 90 % less bus traffic)
constexpr bool     kRequireBothSensors = true;  // a scan needs both sensors for 360 deg coverage
constexpr bool     kStoreInvalidPoints = false; // true: keep invalid readings in the cloud (valid=0)

// ---- Reed switch / rotor timing ---------------------------------------------------
constexpr bool     kReedFallingEdge = true;     // INPUT_PULLUP, switch closes to GND -> FALLING edge
constexpr uint32_t kReedBlankUs = 1500;         // after EVERY edge the GPIO interrupt is masked for this long (re-enabled by the IO task, <= 1 ms later): bounce bursts no longer fire ISRs at all
constexpr uint32_t kReedDebounceUs = 100000;    // hard ISR debounce. ONE magnet: 350 RPM = 171 ms between pulses, so up to ~100 ms is safe; 100 ms swallows the 2nd edge that arrives 50-70 ms after the real pulse (measured Dec 2026), and also swallows reed chatter / motor EMI bursts (was 3 ms: 14000 edges for 630 pulses)
constexpr int      kPulsesPerRev = 1;           // [CONFIRMED by owner] ONE magnet -> one reed pulse per revolution: the heading is now unambiguous (2 = old two-magnet setup, phase only modulo 180 deg)
constexpr float    kReedMinIntervalFrac = 0.5f; // after lock: reject pulses closer than 50 % of expected interval
constexpr float    kReedMissedTolerance = 0.3f; // gap ~ integer multiple (+-0.3) of expected -> missed pulse(s) re-inserted
constexpr int      kLockIntervals = 2;          // consecutive consistent intervals needed for lock (<=3); 2 = lock after 3 pulses (1.8 s at 100 RPM)
constexpr float    kLockTolerance = 0.30f;      // +-30 % around the mean
constexpr float    kLostFactor = 3.0f;          // no pulse for 3 expected intervals -> lock lost
constexpr uint32_t kMinPlausibleIntervalUs = 100000; // one magnet: 600 RPM; shorter intervals between pulses are noise
constexpr uint32_t kMaxPlausibleIntervalUs = 6000000; // 10 RPM
constexpr float    kRpmFilterAlpha = 0.5f;      // EMA for the filtered RPM used by the controller (one new value per revolution)

// ---- Motor / speed control -----------------------------------------------------------
constexpr uint32_t kMotorPwmHz = 20000;         // [ASSUMED]
constexpr uint8_t  kMotorPwmBits = 10;
constexpr float    kMotorMaxRiseDutyPerS = 0.5f; // [ASSUMED] duty may RISE by at most 50 %/s (soft-start ramp, also limits the start-up current spike on the 3V3 rail); falling is immediate
constexpr int      kMotorLedcChannel = 0;
constexpr float    kTargetRpm = 100.0f;         // default target (runtime: "rpm <value>")
constexpr float    kMinTargetRpm = 20.0f;
constexpr float    kMaxTargetRpm = 350.0f;      // [CONFIRMED by owner] rotor reaches up to 350 RPM
constexpr bool     kMotorAutostart = true;
constexpr float    kFfDutyPerRpm = 1.0f / 350.0f; // [ASSUMED] 350 RPM <-> 100 % duty; open-loop start guess only, the PI loop corrects it
constexpr float    kKp = 0.0008f;               // [ASSUMED] duty per RPM error. One speed sample per revolution (0.6 s at 100 RPM) is slow feedback, so the gains are low: loop gain (kp+ki*dt)*K stays < 1 for K ~ 350 RPM/duty. TUNE on the real motor
constexpr float    kKi = 0.0010f;               // duty per (RPM*s)
constexpr uint32_t kStartupSettleMs = 3000;     // [owner request] after the motor starts, the speed is not trusted for 3 s: PWM held open loop, no PI, no cloud points, state SETTLE
constexpr float    kFfLearnGain = 0.15f;        // while within kFfLearnBand of the target, the feed-forward (duty per RPM) follows the measured duty / RPM
constexpr float    kFfLearnBand = 0.08f;        // +-8 % of the target
constexpr float    kIntegralLimit = 0.25f;      // +-duty
constexpr float    kMinRunDuty = 0.15f;         // [ASSUMED] stiction floor while running
constexpr float    kMaxDuty = 1.0f;
constexpr float    kKickDuty = 0.90f;           // start kick
constexpr uint32_t kKickMs = 120;
constexpr uint32_t kNoPulseTimeoutMs = 1500;    // no pulses after the kick -> raise duty stepwise
constexpr uint32_t kSearchStepMs = 500;
constexpr float    kSearchStep = 0.05f;
constexpr uint32_t kStallMs = 3000;             // at max duty and still no pulses -> FAULT, motor off

// ---- Rotor / sensor geometry (vehicle frame: X forward, Y left, Z up) -----------------
// ONE magnet (kPulsesPerRev = 1): the reed marks one fixed rotor angle per turn, so the azimuth is unique.
// Azimuth of the "mount 0" sensor when the magnet is at the reed:
constexpr float kReedAzimuthDeg = 0.0f;         // [ASSUMED] measure / calibrate with a flat wall in front
constexpr int   kRotationDir = +1;              // [ASSUMED] +1 = azimuth increases (CCW seen from above), -1 = CW
constexpr float kSensorMountAzDeg[kNumSensors] = {0.0f, 180.0f};   // [CONFIRMED] mounted 180 deg apart
constexpr bool  kHeadingFlipDefault = false;    // runtime command "flip": only has an effect with kPulsesPerRev = 2
constexpr float kRotorAxisXM = 0.0f;            // [ASSUMED] rotor axis position in vehicle frame (m) - MEASURE
constexpr float kRotorAxisYM = 0.0f;
constexpr float kRotorAxisZM = 0.0f;
constexpr float kSensorRadialM[kNumSensors] = {0.0f, 0.0f};  // [ASSUMED] axis -> sensor window distance (m) - MEASURE
constexpr float kSensorMountElevDeg[kNumSensors] = {0.0f, 0.0f};  // [ASSUMED 11 deg; you measured +10..+12] FIXED mounting pitch of each ToF (+ = beam tilted up). Added to the servo elevation in every ray; A = +11, B = level
constexpr float kSensorZM[kNumSensors] = {0.0f, 0.0f};       // [ASSUMED] sensor height above rotor-axis origin (m)
constexpr float kSensorRangeBiasMm[kNumSensors] = {0.0f, 0.0f}; // [ASSUMED] range calibration offset per sensor

// ---- Elevation (two servo axes) ----------------------------------------------------------
// Model 0 (default): servo axis i tilts the line of sight of sensor i (elevation, +up).
// Model 1          : axis 0 = pitch (+nose up), axis 1 = roll (+left up) of the whole rotating head.
constexpr int   kElevModelPerSensor = 0;
constexpr int   kElevModelHeadTilt = 1;
constexpr int   kElevationModel = kElevModelPerSensor;       // [ASSUMED]
constexpr bool  kEnableServos = true;           // false: fixed elevation kStaticElevationDeg, no servo PWM
constexpr int   kServoPin[2] = {kPinServoA, kPinServoB};
constexpr int   kServoLedcChannel[2] = {2, 3};  // must differ from the motor channel/timer
constexpr uint32_t kServoFreqHz = 50;
constexpr uint8_t  kServoBits = 14;
constexpr uint16_t kServoMinUs = 500;           // [ASSUMED] pulse for 0 deg
constexpr uint16_t kServoMaxUs = 2500;          // [ASSUMED] pulse for 180 deg
constexpr float kServoCenterDeg[2] = {90.0f, 90.0f}; // [ASSUMED] servo angle at 0 deg elevation
constexpr int   kServoDir[2] = {+1, +1};        // [ASSUMED] flip to -1 if a servo moves the wrong way
constexpr float kServoSlewDps = 240.0f;         // [ASSUMED] firmware-limited slew (deg/s)
constexpr float kAxisOffsetDeg[2] = {0.0f, 0.0f};  // per-axis trim added to every step
constexpr float kAxisStepGain[2] = {1.0f, (kElevationModel == kElevModelHeadTilt) ? 0.0f : 1.0f};
constexpr float kAxisLimitDeg = 45.0f;          // [ASSUMED] mechanical safety clamp (+-)
constexpr float kIdleElevationDeg = 0.0f;
constexpr float kStaticElevationDeg = 0.0f;
constexpr uint32_t kServoSettleMs = 200;        // [ASSUMED] settle after the commanded move completes
constexpr uint32_t kServoBootSettleMs = 600;
constexpr uint32_t kRevsPerElevation = 2;       // dwell per elevation step (whole revolutions)
constexpr size_t   kMaxElevSteps = 16;
constexpr float    kDefaultElevStepsDeg[] = {-12.0f, 0.0f, 12.0f};
constexpr size_t   kNumDefaultElevSteps = sizeof(kDefaultElevStepsDeg) / sizeof(float);

// ---- Scan / export / console ---------------------------------------------------------------
constexpr size_t   kMaxPoints = 4000;           // ~48 B per point
constexpr bool     kAutoStartScan = false;      // true: start a sweep as soon as the rotor is locked
constexpr int      kAutoExport = 0;             // after a sweep: 0 none, 1 PLY, 2 CSV, 3 XYZ
constexpr uint32_t kStatusPeriodMs = 500;
constexpr uint32_t kAttitudePeriodMs = 40;      // fast "@Q" attitude line (25 Hz) so the GUI hub model follows the gyro; the 500 ms status line carried it before
constexpr bool     kStreamDefault = false;      // live @P/@S lines for the GUI (the GUI sends "stream on" itself)
constexpr uint32_t kSerialBaud = 115200;        // ignored by native USB CDC

// ---- MPU6050 attitude of the BASE (room-frame mode) ------------------------------------------
// Mount the chip on the stationary base, NOT on the spinning rotor. It shares the ToF I2C bus.
constexpr bool     kEnableImu = true;           // [ASSUMED] MPU6050 fitted; if missing the firmware reports it and goes on
constexpr uint8_t  kImuAddr = 0x68;             // [ASSUMED] AD0 low (0x69 with AD0 high)
constexpr uint32_t kImuPeriodUs = 5000;         // [ASSUMED] read at 200 Hz
constexpr int      kImuGyroRangeDps = 500;      // 250 / 500 / 1000 / 2000 full scale
constexpr int      kImuAccelRangeG = 4;         // 2 / 4 / 8 / 16 full scale
constexpr uint8_t  kImuDlpf = 3;                // DLPF_CFG 3: about 42-44 Hz bandwidth, about 5 ms delay (datasheet)
constexpr uint32_t kImuLatencyUs = 4800;        // filter delay subtracted from the sample time
// Sensor axes -> vehicle axes (X fwd, Y left, Z up): v_vehicle = M * v_sensor.
// [ASSUMED] identity: chip lying flat, component side up, X pointing forward, Y to the left.
constexpr float    kImuMount[3][3] = {{1.f, 0.f, 0.f}, {0.f, 1.f, 0.f}, {0.f, 0.f, 1.f}};
constexpr bool     kImuAutoCal = true;          // calibrate the gyro bias at boot (keep the hub still for ~1.5 s)
constexpr int      kImuCalSamples = 300;
constexpr float    kImuCalMaxRangeDps = 2.5f;   // reject the calibration if the gyro moved more than this
constexpr float    kImuKp = 2.0f;               // Mahony gains
constexpr float    kImuKi = 0.02f;
constexpr uint32_t kImuHoldUs = 80000;          // newest attitude may stand in for a ToF sample up to this old (was 40 ms: any short bus stall blanked the cloud)
constexpr float    kImuMaxDtS = 0.25f;          // longest gap the filter still integrates over (was 50 ms: a stall lost the rotation)
constexpr bool     kAutoRoomFrame = true;       // switch to the gravity-aligned ROOM frame as soon as the IMU is ready, so pitch/roll rotate the cloud. "frame vehicle" overrides
constexpr int      kImuLogDecim = 4;            // research log ("rawlog on"): every 4th IMU sample = 50 Hz @I lines
constexpr float    kImuAccelGate = 0.25f;       // ignore the accelerometer when | |a| - 1 g | is larger

// ---- Real-time architecture (dual core) --------------------------------------------------------
// Core 1 = Arduino loopTask (app logic, scan engine) + ToF acquisition task.  Core 0 = IMU task, reed ISR, USB TX task.
constexpr int      kTofTaskCore = 1;            // [ASSUMED] ToF polling, preempts loopTask (priority 1)
constexpr int      kIoTaskCore = 0;             // IMU polling + reed GPIO ISR (the ISR is attached from this core)
constexpr int      kTxTaskCore = 0;             // USB CDC writer
constexpr int      kTofTaskPrio = 3;
constexpr int      kIoTaskPrio = 3;
constexpr int      kTxTaskPrio = 2;
constexpr uint32_t kTofTaskStack = 8192;        // bytes; VL53L1X init + Wire need headroom
constexpr uint32_t kIoTaskStack = 6144;
constexpr uint32_t kTxTaskStack = 3072;
constexpr size_t   kTxPipeBytes = 8192;         // power of two; outgoing serial bytes buffered in RAM
constexpr size_t   kTofRingDepth = 32;          // power of two; ToF samples between the ToF task and the loop
constexpr uint16_t kI2cTimeoutMs = 20;          // Wire.setTimeOut(): a hung transfer is abandoned after this
constexpr uint32_t kI2cRecoverMinGapMs = 200;   // minimum spacing between two bus recoveries
constexpr uint32_t kBusWaitMs = 4;              // max wait for the I2C mutex per ToF read / IMU burst
constexpr uint32_t kBusInitWaitMs = 400;        // max wait for the I2C mutex while (re)initialising a sensor
constexpr uint32_t kTofMaxPollGapUs = 8000;     // [ASSUMED] a sample found after a longer polling gap has an uncertain timestamp -> dropped
// Optional second I2C controller (Wire1) for the MPU6050 only. OFF by default: it needs rewiring and free GPIOs.
constexpr bool     kImuSeparateBus = false;
constexpr int      kPinImuSda = -1;             // set both (and kImuSeparateBus = true) only if you rewire the IMU
constexpr int      kPinImuScl = -1;
static_assert(!kImuSeparateBus || (kPinImuSda >= 0 && kPinImuScl >= 0), "kImuSeparateBus needs kPinImuSda / kPinImuScl");

// ---- Future Raspberry Pi link (binary point stream on UART1) ---------------------------------
constexpr bool     kEnableUartStream = false;
constexpr uint32_t kUartBaud = 921600;

// ---- Exact azimuth (delay-and-interpolate) -------------------------------------------------
// A ToF sample waits until the NEXT reed pulse after its timestamp is known, so its azimuth is interpolated between two
// real pulses instead of extrapolated from the previous revolution. Costs <= 1 slot of latency. Falls back to extrapolation
// if no newer pulse arrives within kExactMaxWaitSlots slot-periods (+ margin) or the queue is full.
constexpr bool     kExactAzimuth = true;
constexpr float    kExactMaxWaitSlots = 1.6f;   // [ASSUMED]
constexpr int64_t  kExactMarginUs = 50000;      // [ASSUMED]

}  // namespace cfg
