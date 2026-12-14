#include "app/App.h"

#include "app/RtTasks.h"
#include "io/TxPipe.h"

#include <Wire.h>
#include <esp_system.h>
#include <esp_timer.h>
#include <stdarg.h>
#include <stdio.h>

#include "io/TextStream.h"

namespace app {

using lidar::Command;
using lidar::CloudExporter;
using lidar::MotorControl;
using lidar::ScanEngine;

App::App()
    : servo_(makeServoConfig()),
      tracker_(makeRotorParams()),
      motor_(makeMotorParams(), cfg::kTargetRpm),
      elev_(servo_, makeElevationParams()),
      engine_(tracker_, elev_, cloud_, makeGeometry(), makeScanParams()) {}

// ----------------------------------------------------------------------------- output helpers
bool App::canPrint(size_t n) const { return !exporter_.active() && io::tx::freeBytes() >= n; }

void App::say(const char* fmt, ...) {
  char buf[240];
  va_list ap;
  va_start(ap, fmt);
  int n = vsnprintf(buf, sizeof(buf) - 1, fmt, ap);
  va_end(ap);
  if (n < 0) return;
  if ((size_t)n > sizeof(buf) - 2) n = sizeof(buf) - 2;
  buf[n++] = '\n';
  buf[n] = 0;
  if (canPrint((size_t)n)) io::tx::write((const uint8_t*)buf, (size_t)n);
}

void App::sayRaw(const char* s) {
  const size_t n = strlen(s);
  if (canPrint(n)) io::tx::write((const uint8_t*)s, n);
}

// ----------------------------------------------------------------------------- reset diagnosis
namespace {
RTC_NOINIT_ATTR uint32_t g_bootMagic;
RTC_NOINIT_ATTR uint32_t g_bootCount;
RTC_NOINIT_ATTR uint32_t g_abnormalBoots;  // brownout / panic / watchdog resets since power-up

const char* resetName(esp_reset_reason_t r, bool* abnormal) {
  *abnormal = false;
  switch (r) {
    case ESP_RST_POWERON: return "power-on";
    case ESP_RST_EXT: return "external reset pin";
    case ESP_RST_SW: return "software restart";
    case ESP_RST_DEEPSLEEP: return "deep sleep wake";
    case ESP_RST_PANIC: *abnormal = true; return "PANIC (crash / exception)";
    case ESP_RST_INT_WDT: *abnormal = true; return "INTERRUPT WATCHDOG";
    case ESP_RST_TASK_WDT: *abnormal = true; return "TASK WATCHDOG";
    case ESP_RST_WDT: *abnormal = true; return "WATCHDOG";
    case ESP_RST_BROWNOUT: *abnormal = true; return "BROWNOUT (supply voltage dipped: motor / power wiring)";
    default: return "other/unknown";
  }
}
}  // namespace

// ----------------------------------------------------------------------------- setup
void App::begin() {
  Serial.setTxBufferSize(8192);
  Serial.begin(cfg::kSerialBaud);
  Serial.setTxTimeoutMs(0);  // never stall acquisition because the PC is not reading
  const uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 2000) delay(10);

  rt::startTxTask();  // from now on say() only fills the TX ring; core 0 writes it to the USB
  busMain_.begin(Wire, cfg::kPinSda, cfg::kPinScl, cfg::kI2cClockHz, cfg::kI2cTimeoutMs);
  if (cfg::kImuSeparateBus) busImu_.begin(Wire1, cfg::kPinImuSda, cfg::kPinImuScl, cfg::kI2cClockHz, cfg::kI2cTimeoutMs);

  const int64_t now = esp_timer_get_time();
  motorDrv_.begin(cfg::kPinMotorPwm, cfg::kMotorLedcChannel, cfg::kMotorPwmHz, cfg::kMotorPwmBits);
  servo_.begin(cfg::kIdleElevationDeg * cfg::kAxisStepGain[0] + cfg::kAxisOffsetDeg[0],
               cfg::kIdleElevationDeg * cfg::kAxisStepGain[1] + cfg::kAxisOffsetDeg[1]);
  cloud_.begin(cfg::kMaxPoints);
  engine_.setAttitudeSource(imu_.source());
  engine_.setSteps(cfg::kDefaultElevStepsDeg, cfg::kNumDefaultElevSteps);
  uart_.begin(cfg::kPinUartTx, cfg::kPinUartRx, cfg::kUartBaud, cfg::kEnableUartStream);
  engine_.addSink(&uart_);
  engine_.addSink(&stream_);
  stream_.setEnabled(cfg::kStreamDefault);

  sayRaw("\n");
  {
    const esp_reset_reason_t rr = esp_reset_reason();
    bool bad = false;
    const char* nm = resetName(rr, &bad);
    if (g_bootMagic != 0x1D4A5C0Eu || rr == ESP_RST_POWERON) { g_bootMagic = 0x1D4A5C0Eu; g_bootCount = 0; g_abnormalBoots = 0; }
    g_bootCount++;
    if (bad) g_abnormalBoots++;
    say("BOOT #%lu since power-up, last reset reason: %s | abnormal resets so far: %lu", (unsigned long)g_bootCount, nm,
        (unsigned long)g_abnormalBoots);
  }
  say("=== ESP32-S3 rotating dual-VL53L1X LiDAR | X fwd, Y left, Z up | type 'help' ===");
  tof_.begin(busMain_, now);
  for (int i = 0; i < cfg::kNumSensors; ++i) {
    say("ToF %c: %s (addr 0x%02X, FoV %.0f deg, mode %d, budget %u ms)", 'A' + i,
        tof_.online(i) ? "online" : "OFFLINE", cfg::kTofAddr[i], (double)cfg::kTofFovDeg, cfg::kTofDistanceMode,
        (unsigned)(cfg::kTofTimingBudgetUs / 1000));
  }
  imu_.begin(imuBus(), now);
  if (!cfg::kEnableImu) say("IMU: disabled in config.h");
  else if (imu_.online())
    say("IMU: MPU6050 online at 0x%02X%s (needed for 'frame room')", cfg::kImuAddr,
        cfg::kImuAutoCal ? ", calibrating gyro bias: keep the hub still for 2 s" : "");
  else
    say("IMU: MPU6050 not found at 0x%02X (WHO_AM_I 0x%02X, expected 0x68) - 'frame room' unavailable, retrying",
        cfg::kImuAddr, imu_.driver().whoAmI());
  say("cloud capacity %u points, %u elevation steps, servos %s", (unsigned)cloud_.capacity(),
      (unsigned)engine_.stepCount(), cfg::kEnableServos ? "on" : "off");

  elev_.begin(esp_timer_get_time());
  // Sensors are initialised; hand them to their tasks. The IO task attaches the reed ISR from core 0.
  const rt::Context ctx{&tof_, &imu_, &reed_};
  if (!rt::startSensorTasks(ctx)) say("FATAL: sensor tasks could not be created");
  for (uint32_t t = millis(); !rt::ioReady() && millis() - t < 500;) delay(1);
  say("RT: ToF task core %d, IMU+reed ISR core %d, USB TX core %d | I2C %s", cfg::kTofTaskCore, cfg::kIoTaskCore,
      cfg::kTxTaskCore, cfg::kImuSeparateBus ? "IMU on its own bus" : "shared bus, mutex + recovery");
  if (cfg::kMotorAutostart) motor_.enable(true, esp_timer_get_time());
  lastLoopUs_ = lastStatusUs_ = esp_timer_get_time();
}

// ----------------------------------------------------------------------------- pumps
void App::pumpReed(int64_t now) {
  int64_t t;
  while (reed_.pop(t)) {
    const lidar::PulseResult r = tracker_.onRawPulse(t);
    if (rawlog_) {  // t_us, accepted, rejected, rpm inst, rpm filtered, locked, half-turn slot of the first event (-1 none), heading flip
      char b[120];
      const int n = snprintf(b, sizeof(b), "@R,%lld,%d,%d,%.2f,%.2f,%d,%ld,%d\n", (long long)t, r.accepted ? 1 : 0, r.rejected ? 1 : 0,
                             (double)tracker_.rpmInstant(), (double)tracker_.rpmFiltered(), tracker_.locked() ? 1 : 0,
                             r.nEvents ? (long)r.events[0].slot : -1L, engine_.headingFlipped() ? 1 : 0);
      if (n > 0 && canPrint((size_t)n)) io::tx::write((const uint8_t*)b, (size_t)n);
    }
    if (r.lockGained) say("ROTOR locked: %.1f RPM", (double)tracker_.rpmFiltered());
    if (r.lockLost) say("ROTOR lock lost (implausible gap)");
    for (int k = 0; k < r.nEvents; ++k) engine_.onPulse(r.events[k]);
    if (r.accepted) newRpmSample_ = true;
  }
  if (tracker_.update(now)) say("ROTOR lock lost (no pulses)");
}

void App::pumpTof(int64_t now) {
  lidar::TofSample s;
  int guard = 16;  // bounded work per loop iteration; the ToF task fills the ring independently
  while (guard-- > 0 && rt::tofRing().pop(s)) {
    if (rawlog_) {  // every reading, valid or not: t_ready_us, t_mid_us, sensor, range mm, status, signal, ambient, valid
      char b[128];
      const int n = snprintf(b, sizeof(b), "@T,%lld,%lld,%u,%u,%u,%.3f,%.3f,%d,%u\n", (long long)s.tReadyUs, (long long)s.tMidUs,
                             (unsigned)s.sensor, (unsigned)s.rangeMm, (unsigned)s.status, (double)s.signalMcps,
                             (double)s.ambientMcps, s.valid ? 1 : 0, (unsigned)s.zone);
      if (n > 0 && canPrint((size_t)n)) io::tx::write((const uint8_t*)b, (size_t)n);
    }
    if (settling(now)) continue;  // the first seconds after the motor starts are not used for the cloud (rotor still accelerating)
    if (!cfg::kExactAzimuth) { engine_.onSample(s); continue; }
    if (pendCount_ == kPendCap) {  // queue full: release the oldest with extrapolated azimuth
      engine_.onSample(pend_[pendHead_]);
      pendHead_ = (pendHead_ + 1) % kPendCap;
      --pendCount_;
    }
    pend_[(pendHead_ + pendCount_) % kPendCap] = s;
    ++pendCount_;
  }
  if (!cfg::kExactAzimuth) return;
  // Release in order: a sample is ready when a pulse newer than its mid-time is known (exact interpolation),
  // or when it has waited too long (fallback to extrapolation).
  const float half = tracker_.halfPeriodUs();
  const int64_t maxWait = (int64_t)(cfg::kExactMaxWaitSlots * (half > 0.f ? half : 1.0e6f)) + cfg::kExactMarginUs;
  const int64_t newest = tracker_.newestPulseUs();
  while (pendCount_ > 0) {
    const lidar::TofSample& f = pend_[pendHead_];
    if (!(newest > f.tMidUs) && now - f.tMidUs <= maxWait) break;
    engine_.onSample(f);
    pendHead_ = (pendHead_ + 1) % kPendCap;
    --pendCount_;
  }
}

// [ASSUMED] horizontal FoV for a ROI width: piecewise linear through ST's 16 = 27 deg, 8 = 19.5 deg (config.h) and 4 = 15 deg.
static float fovForRoi(uint8_t w) {
  if (w >= 16) return 27.f;
  if (w >= 8) return 19.5f + (27.f - 19.5f) * (float)(w - 8) / 8.f;
  if (w >= 4) return 15.f + (19.5f - 15.f) * (float)(w - 4) / 4.f;
  return 15.f;
}

bool App::settling(int64_t now) const { return manualDuty_ ? now < manualSettleUntilUs_ : motor_.settling(); }

const char* App::motorStateName(int64_t now) const {
  if (manualDuty_) return now < manualSettleUntilUs_ ? "SETTLE" : "MANUAL";
  return MotorControl::stateName(motor_.state());
}

void App::runMotor(int64_t now) {
  const bool valid = tracker_.rpmValid(now);
  if (!manualDuty_) motor_.tick(now, valid, tracker_.rpmFiltered(), newRpmSample_);  // manual PWM bypasses the speed loop
  newRpmSample_ = false;
  {  // limit how fast the duty may RISE: a hard 0 -> 100 % step is an inrush current spike on the shared 3V3 rail
    const float want = manualDuty_ ? manualDutyValue_ : motor_.duty();
    const bool running = want > 0.02f;
    if (running && !motorWasRunning_ && manualDuty_) manualSettleUntilUs_ = now + (int64_t)cfg::kStartupSettleMs * 1000;  // motor starts under manual PWM: same 3 s settle as in closed loop
    motorWasRunning_ = running;
    const float dt = lastRampUs_ ? (float)(now - lastRampUs_) * 1e-6f : 0.f;
    lastRampUs_ = now;
    const float maxUp = cfg::kMotorMaxRiseDutyPerS * (dt > 0.1f ? 0.1f : dt);
    rampedDuty_ = want <= rampedDuty_ ? want : (want - rampedDuty_ > maxUp ? rampedDuty_ + maxUp : want);
    motorDrv_.setDuty(rampedDuty_);
  }
  if (motor_.state() != lastMotorState_) {
    lastMotorState_ = motor_.state();
    say("MOTOR -> %s", MotorControl::stateName(lastMotorState_));
    if (lastMotorState_ == MotorControl::State::Fault)
      say("MOTOR FAULT: no reed pulses at full duty - check motor/MOSFET wiring, magnets and GPIO%d", cfg::kPinReed);
  }
}

void App::handleScanEvents(int64_t now) {
  engine_.update(now, tof_.allOnline());
  const ScanEngine::Event ev = engine_.takeEvent();
  if (ev == ScanEngine::Event::Started) {
    scanStartUs_ = now;
    if (freeScan_)
      say("FREE SCAN #%u started (frame %s): move the hub, 'scan stop' ends it", (unsigned)engine_.scanId(),
          engine_.roomFrame() ? "room" : "vehicle");
    else if (!sweepLoop_)
      say("SCAN #%u started: %u steps x %u rev, %.1f RPM", (unsigned)engine_.scanId(), (unsigned)engine_.stepCount(),
          (unsigned)(engine_.dwellPulses() / (uint32_t)cfg::kPulsesPerRev), (double)tracker_.rpmFiltered());
  } else if (ev == ScanEngine::Event::Complete) {
    if (!sweepLoop_) {  // in continuous mode every sweep restarts at once, no per-sweep message or export
      say("SCAN #%u complete in %.1f s: %u points (%u valid)%s", (unsigned)engine_.scanId(),
          (double)(now - scanStartUs_) * 1e-6, (unsigned)cloud_.size(), (unsigned)cloud_.validCount(),
          engine_.stats().cloudFull ? "  [cloud buffer was full, points dropped]" : "");
      if (cfg::kAutoExport == 1) startExport(CloudExporter::Format::Ply);
      else if (cfg::kAutoExport == 2) startExport(CloudExporter::Format::Csv);
      else if (cfg::kAutoExport == 3) startExport(CloudExporter::Format::Xyz);
    }
  } else if (ev == ScanEngine::Event::Aborted) {
    freeScan_ = false;
    say("SCAN aborted: %s (%u points kept)", engine_.abortReason(), (unsigned)cloud_.size());
  }
  // Continuous sweep: keep tilting through the elevation steps so the live view builds a 3D cloud.
  if (sweepLoop_ && engine_.state() != ScanEngine::State::Scanning && !exporter_.active() &&
      tracker_.locked() && now - lastSweepTryUs_ >= 500000) {
    lastSweepTryUs_ = now;
    engine_.startScan(now, tof_.allOnline(), nullptr);
  }
  if (cfg::kAutoStartScan && tracker_.locked() && engine_.state() != ScanEngine::State::Scanning &&
      !exporter_.active() && engine_.state() == ScanEngine::State::Idle) {
    engine_.startScan(now, tof_.allOnline(), nullptr);
  }
}

void App::pumpExport() {
  if (!exporter_.active()) return;
  char line[256];
  for (int k = 0; k < 8; ++k) {
    if (io::tx::freeBytes() < sizeof(line) + 8) return;  // TX ring full: continue next loop
    const size_t n = exporter_.nextLine(line, sizeof(line));
    if (n == 0) return;
    io::tx::write((const uint8_t*)line, n);
  }
}

void App::startExport(CloudExporter::Format f) {
  CloudExporter::Meta m;
  m.scanId = engine_.scanId();
  m.fovDeg = cfg::kTofFovDeg;
  m.rpm = tracker_.rpmFiltered();
  m.targetRpm = motor_.target();
  m.headingFlip = engine_.headingFlipped();
  m.roomFrame = engine_.roomFrame();
  m.elevModel = cfg::kElevationModel;
  m.nSteps = (int)engine_.stepCount();
  for (int i = 0; i < m.nSteps && i < 16; ++i) m.stepsDeg[i] = engine_.steps()[i];
  if (!exporter_.start(f, cloud_, m)) say("export: the cloud is empty, run 'scan' first");
}

void App::pumpSerialInput(int64_t now) {
  int guard = 64;
  while (guard-- > 0 && Serial.available() > 0) {
    const int c = Serial.read();
    if (c < 0) break;
    if (c == '\n' || c == '\r') {
      line_[lineLen_] = 0;
      lineLen_ = 0;
      Command cmd;
      if (lidar::parseCommand(line_, cmd)) execute(cmd, now);
    } else if (lineLen_ < sizeof(line_) - 1) {
      line_[lineLen_++] = (char)c;
    }
  }
}

void App::i2cScan() {
  char buf[200];
  size_t n = (size_t)snprintf(buf, sizeof(buf), "I2C devices:");
  int found = 0;
  drivers::I2cBus::Guard lk(busMain_, cfg::kBusInitWaitMs);  // the ToF/IMU tasks use this bus too
  if (!lk) { say("i2c scan: bus busy, try again"); return; }
  for (uint8_t a = 1; a < 127 && n < sizeof(buf) - 8; ++a) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) {
      n += (size_t)snprintf(buf + n, sizeof(buf) - n, " 0x%02X", a);
      found++;
    }
  }
  if (!found) snprintf(buf + n, sizeof(buf) - n, " none");
  say("%s", buf);
}

void App::imuCommand(int what, int64_t now) {
  (void)now;
  if (!cfg::kEnableImu) { say("imu: disabled in config.h"); return; }
  if (what == 1) {
    if (!imu_.online()) { say("imu cal: IMU offline"); return; }
    if (engine_.state() == ScanEngine::State::Scanning) { say("imu cal refused: stop the scan first"); return; }
    imu_.startCal();
    say("imu cal: keep the hub completely still for 2 s ...");
    return;
  }
  if (what == 2) {
    if (!imu_.ready()) { say("imu zero: IMU not ready"); return; }
    imu_.zeroYaw();
    say("imu zero: current heading is now yaw 0 deg");
    return;
  }
  const lidar::Quat q = imu_.attitude();
  float roll, pitch, yaw;
  lidar::qToEulerDeg(q, &roll, &pitch, &yaw);
  const char* cs = imu_.calState() == 2 ? "ok" : imu_.calState() == 1 ? "running" : imu_.calState() == 3 ? "FAILED (moved)" : "not done";
  say("IMU %s, WHO_AM_I 0x%02X, %.0f Hz, reads %lu errors %lu | bias cal %s (%.2f %.2f %.2f dps) | |a| %.2f g",
      imu_.online() ? "online" : "OFFLINE", imu_.driver().whoAmI(), (double)imu_.rateHz(),
      (unsigned long)imu_.driver().reads(), (unsigned long)imu_.driver().errors(), cs, (double)imu_.biasDps()[0],
      (double)imu_.biasDps()[1], (double)imu_.biasDps()[2], (double)imu_.accelNorm());
  say("attitude roll %.1f pitch %.1f yaw %.1f deg | frame %s | points dropped for missing attitude %lu", (double)roll,
      (double)pitch, (double)yaw, engine_.roomFrame() ? "room" : "vehicle", (unsigned long)engine_.stats().noAttitude);
}

void App::execute(const Command& c, int64_t now) {
  using T = Command::Type;
  switch (c.type) {
    case T::Help: sayRaw(lidar::helpText()); break;
    case T::Status: printStatus(now); break;
    case T::Monitor: monitor_ = c.flag; say("monitor %s", c.flag ? "on" : "off"); break;
    case T::Rpm:
      motor_.setTarget(c.values[0]);
      say("target RPM = %.1f", (double)motor_.target());
      break;
    case T::Motor:
      manualDuty_ = false;
      motor_.enable(c.flag, now);
      say("motor %s (closed loop, %.1f RPM after a %.0f s settle)", c.flag ? "on" : "off", (double)motor_.target(),
          (double)cfg::kStartupSettleMs * 1e-3);
      break;
    case T::Duty:
      if (c.flag) {
        const bool wasManual = manualDuty_;
        manualDuty_ = false;
        if (wasManual && rampedDuty_ > 0.02f) {  // hold the speed the manual PWM gave: it becomes the feed-forward, no kick, no new settle
          motor_.resume(rampedDuty_, tracker_.rpmValid(now) && !settling(now), tracker_.rpmFiltered(), now);
          say("closed loop: holding %.1f RPM, feed-forward = %.1f %% PWM at %.1f RPM", (double)motor_.target(), (double)(rampedDuty_ * 100.f),
              (double)(motor_.dutyPerRpm() > 0.f ? rampedDuty_ / motor_.dutyPerRpm() : 0.f));
        } else {
          motor_.enable(true, now);  // restart the supervisor from a known state
          say("duty: back to closed loop (target %.1f RPM, %.0f s settle)", (double)motor_.target(), (double)cfg::kStartupSettleMs * 1e-3);
        }
      } else {
        manualDuty_ = true;
        manualDutyValue_ = c.values[0] / 100.f;
        say("PWM: MANUAL open loop %.0f / 255 (%.1f %%), RPM is measured from the reed", (double)(c.values[0] * 2.55f),
            (double)c.values[0]);
      }
      break;
    case T::ScanStart: {
      if (exporter_.active()) { say("scan: wait for the export to finish"); break; }
      const char* why = nullptr;
      if (engine_.roomFrame() && !imu_.ready()) { say("scan refused: room frame needs a ready IMU ('imu' for details)"); break; }
      freeScan_ = c.flag;
      const bool ok = c.flag ? engine_.startFreeScan(now, tof_.allOnline(), c.values[0], &why)
                             : engine_.startScan(now, tof_.allOnline(), &why);
      if (!ok) { freeScan_ = false; say("scan refused: %s", why ? why : "?"); }
      break;
    }
    case T::ScanStop:
      sweepLoop_ = false;
      engine_.stopScan(now);
      freeScan_ = false;
      break;
    case T::Frame:
      if (engine_.state() == ScanEngine::State::Scanning) { say("frame refused: stop the scan first"); break; }
      if (c.flag && !imu_.ready()) {
        say("frame room refused: IMU %s", !imu_.online() ? "offline (check wiring, try 'i2c' and 'imu')" : "still calibrating, wait 2 s");
        break;
      }
      frameUserSet_ = true;  // an explicit choice always wins over kAutoRoomFrame
      engine_.setRoomFrame(c.flag);
      cloud_.clear();
      say("frame = %s%s (stored cloud cleared)", c.flag ? "ROOM (gravity aligned)" : "vehicle",
          c.flag && imu_.calState() != 2 ? "; gyro bias NOT calibrated, run 'imu cal' with the hub still" : "");
      break;
    case T::Imu: imuCommand((int)c.values[0], now); break;
    case T::Rawlog:
      rawlog_ = c.flag;
      say("rawlog %s (@T raw ToF incl. invalid, @R reed pulses, @I IMU 50 Hz)", c.flag ? "ON" : "off");
      if (c.flag) emitCalibLine();
      break;
    case T::Calib: emitCalibLine(); break;
    case T::Steps: {
      if (c.nValues < 1 || c.nValues > (int)ScanEngine::kMaxSteps) { say("steps: 1..%u values", (unsigned)ScanEngine::kMaxSteps); break; }
      engine_.setSteps(c.values, (size_t)c.nValues);
      say("%d elevation step(s) set", c.nValues);
      break;
    }
    case T::Dwell:
      engine_.setDwellPulses((uint32_t)(c.values[0] * (float)cfg::kPulsesPerRev + 0.5f));
      say("dwell = %u revolution(s) per elevation step", (unsigned)(engine_.dwellPulses() / (uint32_t)cfg::kPulsesPerRev));
      break;
    case T::Elev:
      sweepLoop_ = false;
      if (engine_.state() == ScanEngine::State::Scanning) engine_.stopScan(now);
      elev_.holdAt(c.values[0], now);
      say("elevation hold %.1f deg", (double)c.values[0]);
      break;
    case T::Export:
      if (engine_.state() == ScanEngine::State::Scanning) { say("export: a scan is running"); break; }
      startExport(c.format == 0 ? CloudExporter::Format::Ply : c.format == 1 ? CloudExporter::Format::Csv : CloudExporter::Format::Xyz);
      break;
    case T::Clear:
      if (exporter_.active() || engine_.state() == ScanEngine::State::Scanning) { say("clear: busy"); break; }
      cloud_.clear();
      say("cloud cleared");
      break;
    case T::Flip:
      engine_.flipHeading();
      if (cfg::kPulsesPerRev == 1) say("flip: no effect with one magnet (the heading is unique)");
      else say("heading flipped by 180 deg (now %s)", engine_.headingFlipped() ? "ON" : "off");
      break;
    case T::Stream: stream_.setEnabled(c.flag); say("live stream %s", c.flag ? "on" : "off"); break;
    case T::TofCfg: {
      if (engine_.state() == ScanEngine::State::Scanning) { say("tofcfg refused: stop the scan/sweep first"); break; }
      drivers::TofConfig tc = tof_.config();  // keeps the ROI / zone settings
      tc.mode = (uint8_t)(c.values[0] + 0.5f);
      tc.budgetUs = (uint32_t)(c.values[1] * 1000.f + 0.5f);
      tc.periodMs = (uint32_t)(c.values[2] + 0.5f);
      const char* why = nullptr;
      if (tof_.configure(tc, &why)) {
        engine_.setBudgetUs((float)tc.budgetUs);
        const uint32_t realPeriod = tof_.config().periodMs;  // may be higher than asked: budget + kTofPeriodMarginMs
        say("tofcfg ok: mode=%s budget=%lu ms period=%lu ms%s", tc.mode == 0 ? "short" : tc.mode == 1 ? "medium" : "long",
            (unsigned long)(tc.budgetUs / 1000), (unsigned long)realPeriod, realPeriod != tc.periodMs ? " (raised: period must exceed the budget by 3 ms)" : "");
      } else {
        say("tofcfg refused: %s", why ? why : "?");
      }
      break;
    }
    case T::Roi:
    case T::Zones: {
      if (engine_.state() == ScanEngine::State::Scanning) { say("roi/zones refused: stop the scan/sweep first"); break; }
      drivers::TofConfig tc = tof_.config();
      float split = zoneSplitDeg_;
      if (c.type == T::Roi) {
        tc.roiW = (uint8_t)(c.values[0] + 0.5f);
        tc.roiH = (uint8_t)(c.values[1] + 0.5f);
        tc.roiCentre = (uint8_t)(c.values[2] + 0.5f);
        if (tc.zoneB >= 0) { tc.zoneB = -1; split = 0.f; say("zones switched off (the ROI changed)"); }
      } else if (c.flag) {
        tc.zoneB = -1;
        split = 0.f;
      } else {
        tc.zoneB = (int16_t)(c.values[0] + 0.5f);
        // [ASSUMED] SPAD numbering steps 8 per column, so the column distance is (B - A) / 8; the sign may need flipping on your board
        split = c.values[2] > 0.5f ? c.values[1] : ((float)tc.zoneB - (float)tc.roiCentre) / 8.f * cfg::kTofZoneDegPerColumn;
      }
      const char* why = nullptr;
      if (tof_.configure(tc, &why)) {
        zoneSplitDeg_ = split;
        engine_.setZoneSplitDeg(split);
        engine_.setFovDeg(fovForRoi(tc.roiW));
        say("roi %ux%u centre %u fov %.1f deg%s", (unsigned)tc.roiW, (unsigned)tc.roiH, (unsigned)tc.roiCentre, (double)engine_.params().fovDeg,
            tc.zoneB >= 0 ? "" : ", one zone");
        if (tc.zoneB >= 0) say("zones A=%u B=%d split %.2f deg (EXPERIMENTAL: expect a lower rate)", (unsigned)tc.roiCentre, (int)tc.zoneB, (double)split);
      } else {
        say("roi/zones refused: %s", why ? why : "?");
      }
      break;
    }
    case T::Filter:
      engine_.setLimits((uint16_t)c.values[0], (uint16_t)c.values[1], c.values[2]);
      say("filter: range %u..%u mm, min signal %.2f Mcps", (unsigned)c.values[0], (unsigned)c.values[1], (double)c.values[2]);
      break;
    case T::Sweep:
      sweepLoop_ = c.flag;
      lastSweepTryUs_ = 0;
      if (!c.flag && engine_.state() == ScanEngine::State::Scanning) engine_.stopScan(now);
      say("continuous sweep %s%s", c.flag ? "on" : "off", c.flag && !tracker_.locked() ? " (waiting for rotor lock)" : "");
      break;
    case T::Settle:
      elev_.setSettleUs((uint32_t)(c.values[0] * 1000.f + 0.5f));
      say("servo settle = %.0f ms", (double)c.values[0]);
      break;
    case T::Uart: uart_.setEnabled(c.flag); say("uart stream %s", uart_.enabled() ? "on" : "off"); break;
    case T::I2c: i2cScan(); break;
    case T::TofReinit: tof_.requestReinit(); say("ToF re-initialisation requested"); break;
    case T::Error: say("error: %s", c.error); break;
    case T::None: break;
  }
}

// ----------------------------------------------------------------------------- status
void App::printStatus(int64_t now) {
  char buf[1200];
  size_t n = 0;
  auto add = [&](const char* fmt, ...) {
    if (n >= sizeof(buf) - 2) return;
    va_list ap;
    va_start(ap, fmt);
    const int w = vsnprintf(buf + n, sizeof(buf) - n, fmt, ap);
    va_end(ap);
    if (w > 0) n += (size_t)w < sizeof(buf) - n ? (size_t)w : sizeof(buf) - n - 1;
  };

  add("[%7.1fs] MOTOR %-6s%s rpm %6.1f (inst %6.1f) target %5.1f duty %5.1f%% | pulses %lu revs %lu rej %lu miss %lu | lock %s\n",
      (double)now * 1e-6, motorStateName(now), manualDuty_ ? "[MAN]" : "     ",
      (double)tracker_.rpmFiltered(), (double)tracker_.rpmInstant(), (double)motor_.target(),
      (double)(motorDrv_.duty() * 100.f), (unsigned long)tracker_.pulseCount(), (unsigned long)tracker_.revolutions(),
      (unsigned long)tracker_.rejectedCount(), (unsigned long)tracker_.missedCount(), tracker_.locked() ? "YES" : "no");

  for (int i = 0; i < cfg::kNumSensors; ++i) {
    const drivers::TofStatus& st = tof_.status(i);
    lidar::Ray ray;
    char azel[40];
    if (engine_.currentRay(i, now, &ray)) snprintf(azel, sizeof(azel), "az %6.1f el %5.1f", (double)ray.azDeg, (double)ray.elDeg);
    else snprintf(azel, sizeof(azel), "az    --  el %5.1f", (double)elev_.axisDeg(i));
    if (st.online) {
      add("          ToF %c %-3s %-6s d %4u mm sig %5.2f amb %5.2f Mcps | %s | n %lu ok %lu i2c-err %lu\n", 'A' + i,
          "ON", drivers::TofArray::rangeStatusName(st.last.status), (unsigned)st.last.rangeMm,
          (double)st.last.signalMcps, (double)st.last.ambientMcps, azel, (unsigned long)st.samples,
          (unsigned long)st.valid, (unsigned long)st.i2cErrors);
    } else {
      add("          ToF %c OFF (init %lu, failed %lu) | %s\n", 'A' + i, (unsigned long)st.inits,
          (unsigned long)st.initFailures, azel);
    }
  }

  const char* ss = engine_.state() == ScanEngine::State::Scanning ? "SCANNING"
                   : engine_.state() == ScanEngine::State::Complete ? "COMPLETE"
                   : engine_.state() == ScanEngine::State::Aborted ? "ABORTED" : "idle";
  add("          SCAN %-8s step %d/%u | cloud %u/%u pts, valid %u | valid total %lu | reed isr %lu bounce %lu | flip %s | loop max %lu us\n",
      ss, elev_.stepIndex() + 1, (unsigned)engine_.stepCount(), (unsigned)cloud_.size(), (unsigned)cloud_.capacity(),
      (unsigned)cloud_.validCount(), (unsigned long)engine_.stats().validTotal, (unsigned long)reed_.isrCount(),
      (unsigned long)reed_.bounceCount(), engine_.headingFlipped() ? "ON" : "off", (unsigned long)maxLoopUs_);
  maxLoopUs_ = 0;
  const rt::Stats& rs = rt::stats();
  add("          RT   tof-task gap max %lu us, io-task gap max %lu us, imu %.0f Hz (skips %lu) | ring overruns %lu, late drops %lu/%lu | i2c recoveries %lu, lock timeouts %lu | tx drops %lu\n",
      (unsigned long)rs.tofMaxGapUs, (unsigned long)rs.ioMaxGapUs, (double)imu_.rateHz(), (unsigned long)imu_.driver().busSkips(),
      (unsigned long)rt::tofRing().overruns(), (unsigned long)tof_.status(0).lateDrops, (unsigned long)tof_.status(1).lateDrops,
      (unsigned long)(busMain_.recoveries() + (cfg::kImuSeparateBus ? busImu_.recoveries() : 0)),
      (unsigned long)(busMain_.lockTimeouts() + (cfg::kImuSeparateBus ? busImu_.lockTimeouts() : 0)),
      (unsigned long)io::tx::droppedMessages());
  rt::clearStats();
  const rt::StackFree sf = rt::stackFree();
  add("          STACK free bytes: tof %lu io %lu tx %lu | heap free %lu | boots %lu (abnormal %lu)\n", (unsigned long)sf.tof,
      (unsigned long)sf.io, (unsigned long)sf.tx, (unsigned long)ESP.getFreeHeap(), (unsigned long)g_bootCount,
      (unsigned long)g_abnormalBoots);
  if (canPrint(n)) io::tx::write((const uint8_t*)buf, n);
}

void App::emitStatusLine(int64_t now) {
  lidar::StatusSnapshot s;
  s.tS = (float)((double)now * 1e-6);
  s.rpm = tracker_.rpmFiltered();
  s.targetRpm = motor_.target();
  s.dutyPct = motorDrv_.duty() * 100.f;
  s.pulses = tracker_.pulseCount();
  s.revs = tracker_.revolutions();
  s.locked = tracker_.locked();
  s.manual = manualDuty_;
  s.flip = engine_.headingFlipped();
  s.motorState = motorStateName(now);
  s.scanState = engine_.state() == ScanEngine::State::Scanning   ? "SCANNING"
                : engine_.state() == ScanEngine::State::Complete ? "COMPLETE"
                : engine_.state() == ScanEngine::State::Aborted  ? "ABORTED"
                                                                 : "idle";
  s.step = elev_.stepIndex() + 1;
  s.nSteps = (int)engine_.stepCount();
  s.cloudPts = (uint32_t)cloud_.size();
  s.cloudCap = (uint32_t)cloud_.capacity();
  s.cloudValid = (uint32_t)cloud_.validCount();
  s.reedIsr = reed_.isrCount();
  s.loopMaxUs = maxLoopUs_;
  for (int i = 0; i < cfg::kNumSensors; ++i) {
    const drivers::TofStatus& st = tof_.status(i);
    lidar::TofSnapshot& t = s.tof[i];
    t.online = st.online;
    t.rangeMm = st.last.rangeMm;
    t.status = st.last.status;
    t.signalMcps = st.last.signalMcps;
    t.ambientMcps = st.last.ambientMcps;
    t.samples = st.samples;
    t.valid = st.valid;
    lidar::Ray ray;
    if (engine_.currentRay(i, now, &ray)) {
      t.hasAngle = true;
      t.azDeg = ray.azDeg;
      t.elDeg = ray.elDeg;
    }
  }
  const drivers::TofConfig& tc = tof_.config();
  s.tofMode = tc.mode;
  s.budgetMs = tc.budgetUs / 1000;
  s.periodMs = tc.periodMs;
  s.dwellRevs = engine_.dwellPulses() / (uint32_t)cfg::kPulsesPerRev;
  s.settleMs = elev_.settleUs() / 1000;
  s.minSignalMcps = engine_.params().minSignalMcps;
  s.minRangeMm = engine_.params().minRangeMm;
  s.maxRangeMm = engine_.params().maxRangeMm;
  s.sweepLoop = sweepLoop_;
  s.axisDeg[0] = elev_.axisDeg(0);
  s.axisDeg[1] = elev_.axisDeg(1);
  s.imuOnline = imu_.online();
  s.imuCal = imu_.calState();
  s.frameRoom = engine_.roomFrame();
  const lidar::Quat aq = imu_.attitude();
  s.q[0] = aq.w; s.q[1] = aq.x; s.q[2] = aq.y; s.q[3] = aq.z;
  lidar::qToEulerDeg(aq, &s.rollDeg, &s.pitchDeg, &s.yawDeg);
  s.imuHz = imu_.rateHz();
  char buf[768];
  const size_t n = lidar::formatStatusLine(s, buf, sizeof(buf));
  if (n > 0 && canPrint(n)) io::tx::write((const uint8_t*)buf, n);
}

void App::pumpImuLog() {
  ImuLogRec r;
  int guard = 8;
  while (guard-- > 0 && imu_.popLog(r)) {
    if (!rawlog_) continue;  // always drained so the ring never holds stale data
    char b[200];
    const int n = snprintf(b, sizeof(b), "@I,%lld,%.4f,%.4f,%.4f,%.3f,%.3f,%.3f,%.2f,%.4f,%.4f,%.4f,%.4f\n", (long long)r.tUs,
                           (double)r.a[0], (double)r.a[1], (double)r.a[2], (double)r.g[0], (double)r.g[1], (double)r.g[2],
                           (double)r.tempC, (double)r.q[0], (double)r.q[1], (double)r.q[2], (double)r.q[3]);
    if (n > 0 && canPrint((size_t)n)) io::tx::write((const uint8_t*)b, (size_t)n);
  }
}

// One-line JSON with everything the fixed vehicle frame calibration consists of (values from config.h + the live gyro bias).
void App::emitCalibLine() {
  char b[1100];
  const float* gb = imu_.biasDps();
  const drivers::TofConfig& tc = tof_.config();
  int n = snprintf(b, sizeof(b),
                   "@C,{\"frame\":\"X forward, Y left, Z up (vehicle)\",\"pulses_per_rev\":%d,\"rot_dir\":%d,\"reed_az_deg\":%.2f,"
                   "\"rotor_axis_m\":[%.4f,%.4f,%.4f],\"fov_deg\":%.1f,\"tof\":{\"roi_w\":%u,\"roi_h\":%u,\"roi_centre\":%u,\"zone_b\":%d,\"zone_split_deg\":%.2f,\"mode\":%u,\"budget_ms\":%lu,\"period_ms\":%lu,\"i2c_hz\":%lu},"
                   "\"sensors\":[",
                   cfg::kPulsesPerRev, cfg::kRotationDir, (double)cfg::kReedAzimuthDeg, (double)cfg::kRotorAxisXM, (double)cfg::kRotorAxisYM,
                   (double)cfg::kRotorAxisZM, (double)engine_.params().fovDeg, (unsigned)tc.roiW, (unsigned)tc.roiH, (unsigned)tc.roiCentre, (int)tc.zoneB,
                   (double)zoneSplitDeg_, (unsigned)tc.mode, (unsigned long)(tc.budgetUs / 1000),
                   (unsigned long)tc.periodMs, (unsigned long)cfg::kI2cClockHz);
  for (int i = 0; i < cfg::kNumSensors && n > 0 && (size_t)n < sizeof(b); ++i)
    n += snprintf(b + n, sizeof(b) - (size_t)n, "%s{\"addr\":%u,\"mount_az_deg\":%.2f,\"mount_el_deg\":%.2f,\"radial_m\":%.4f,\"z_m\":%.4f,\"range_bias_mm\":%.1f}",
                  i ? "," : "", (unsigned)cfg::kTofAddr[i], (double)cfg::kSensorMountAzDeg[i], (double)cfg::kSensorMountElevDeg[i],
                  (double)cfg::kSensorRadialM[i], (double)cfg::kSensorZM[i], (double)cfg::kSensorRangeBiasMm[i]);
  if (n > 0 && (size_t)n < sizeof(b))
    n += snprintf(b + n, sizeof(b) - (size_t)n,
                  "],\"imu\":{\"enabled\":%d,\"addr\":%u,\"gyro_range_dps\":%d,\"accel_range_g\":%d,\"dlpf\":%u,\"latency_us\":%lu,"
                  "\"mount\":[[%g,%g,%g],[%g,%g,%g],[%g,%g,%g]],\"gyro_bias_dps\":[%.4f,%.4f,%.4f],\"cal_state\":%d}}\n",
                  cfg::kEnableImu ? 1 : 0, (unsigned)cfg::kImuAddr, cfg::kImuGyroRangeDps, cfg::kImuAccelRangeG, (unsigned)cfg::kImuDlpf,
                  (unsigned long)cfg::kImuLatencyUs, (double)cfg::kImuMount[0][0], (double)cfg::kImuMount[0][1], (double)cfg::kImuMount[0][2],
                  (double)cfg::kImuMount[1][0], (double)cfg::kImuMount[1][1], (double)cfg::kImuMount[1][2], (double)cfg::kImuMount[2][0],
                  (double)cfg::kImuMount[2][1], (double)cfg::kImuMount[2][2], (double)gb[0], (double)gb[1], (double)gb[2], imu_.calState());
  if (n > 0 && (size_t)n < sizeof(b) && canPrint((size_t)n)) io::tx::write((const uint8_t*)b, (size_t)n);
}

void App::emitAttitudeLine(int64_t now) {
  const lidar::Quat q = imu_.attitude();
  char buf[96];
  const int n = snprintf(buf, sizeof(buf), "@Q,%.3f,%.4f,%.4f,%.4f,%.4f\n", (double)now * 1e-6, (double)q.w, (double)q.x, (double)q.y,
                         (double)q.z);
  if (n > 0 && canPrint((size_t)n)) io::tx::write((const uint8_t*)buf, (size_t)n);
}

// ----------------------------------------------------------------------------- loop
void App::update() {
  const int64_t now = esp_timer_get_time();
  const int64_t dt = now - lastLoopUs_;
  lastLoopUs_ = now;
  if (dt > 0 && (uint32_t)dt > maxLoopUs_) maxLoopUs_ = (uint32_t)dt;

  if (cfg::kAutoRoomFrame && !frameUserSet_ && !engine_.roomFrame() && imu_.ready() &&
      engine_.state() != ScanEngine::State::Scanning) {
    engine_.setRoomFrame(true);  // pitch/roll only rotate the cloud in the room frame
    cloud_.clear();
    say("frame = ROOM (auto, IMU ready): pitch/roll now rotate the cloud. 'frame vehicle' switches back");
  }
  pumpReed(now);            // 1) timestamped reed pulses first: rotor phase must be current
  //                        (IMU attitude history is produced by the IO task on core 0)
  elev_.update(now);        // 2) servo slew / settling state machine
  pumpImuLog();
  pumpTof(now);             // 3) ToF samples are fused with the phase interpolated at their own timestamp
  runMotor(now);            // 4) speed control
  handleScanEvents(now);
  pumpSerialInput(now);
  pumpExport();

  stream_.setPaused(exporter_.active());
  if (cfg::kEnableImu && stream_.enabled() && !exporter_.active() && imu_.online() &&
      now - lastAttUs_ >= (int64_t)cfg::kAttitudePeriodMs * 1000) {
    lastAttUs_ = now;
    emitAttitudeLine(now);
  }
  if ((monitor_ || stream_.enabled()) && !exporter_.active() &&
      now - lastStatusUs_ >= (int64_t)cfg::kStatusPeriodMs * 1000) {
    lastStatusUs_ = now;
    if (monitor_) printStatus(now);
    if (stream_.enabled()) emitStatusLine(now);
  }
}

}  // namespace app
