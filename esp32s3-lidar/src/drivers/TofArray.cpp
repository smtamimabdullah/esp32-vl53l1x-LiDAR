#include "drivers/TofArray.h"

#include <VL53L1X.h>
#include <esp_timer.h>

namespace drivers {

static_assert(cfg::kTofPeriodMs * 1000UL >= cfg::kTofTimingBudgetUs + cfg::kTofPeriodMarginMs * 1000UL, "ToF period must be >= timing budget + kTofPeriodMarginMs");
static_assert(cfg::kTofDistanceMode >= 0 && cfg::kTofDistanceMode <= 2, "distance mode 0..2");

TofArray::TofArray() { devMtx_ = xSemaphoreCreateMutex(); }

TofArray::~TofArray() {
  for (auto* d : dev_) delete d;
  if (devMtx_) vSemaphoreDelete(devMtx_);
}

void TofArray::setXshut(int i, bool enabled) {
  const int pin = cfg::kXshutPin[i];
  if (enabled) {
    if (cfg::kXshutReleaseHighZ) {
      pinMode(pin, INPUT);  // the module pull-up raises XSHUT (the sensor's own IO is only 2.8 V tolerant)
    } else {
      pinMode(pin, OUTPUT);
      digitalWrite(pin, HIGH);
    }
  } else {
    pinMode(pin, OUTPUT);
    digitalWrite(pin, LOW);
  }
}

void TofArray::begin(drivers::I2cBus& bus, int64_t nowUs) {
  bus_ = &bus;
  for (int i = 0; i < cfg::kNumSensors; ++i) setXshut(i, false);  // both in reset: no address clash
  delay(10);
  for (int i = 0; i < cfg::kNumSensors; ++i) {
    initOne(i, nowUs);
    nextRetryUs_[i] = esp_timer_get_time() + (int64_t)cfg::kTofRetryMs * 1000;
  }
}

bool TofArray::initOne(int i, int64_t nowUs) {
  st_[i].inits++;
  st_[i].online = false;
  setXshut(i, false);  // clean power-up, the other sensor keeps running at its own address
  delay(5);            // (bus is NOT held during the waits: the IMU keeps sampling)
  delete dev_[i];
  dev_[i] = new VL53L1X();  // library address field is private: a fresh object starts at 0x29
  VL53L1X& d = *dev_[i];
  setXshut(i, true);
  delay(10);

  bool ok = false;
  {
    I2cBus::Guard g(*bus_, cfg::kBusInitWaitMs);  // init is ~100 ms of back-to-back transfers: one owner
    if (g) {
      TwoWire& w = bus_->wire();
      d.setBus(&w);
      d.setTimeout(100);
      ok = d.init();                  // at the default address 0x29
      if (ok) {
        d.setAddress(cfg::kTofAddr[i]);  // move to 0x30 / 0x31
        w.beginTransmission(cfg::kTofAddr[i]);
        ok = (w.endTransmission() == 0);
      }
      if (ok) ok = d.setDistanceMode(static_cast<VL53L1X::DistanceMode>(cfg_.mode));
      if (ok) ok = d.setMeasurementTimingBudget(cfg_.budgetUs);
      if (ok) { d.setROISize(cfg::kTofRoiSize, cfg::kTofRoiSize); d.setROICenter(cfg::kTofRoiCenter); }  // 8x8 SPADs, about 19.5 deg
      // NOTE: setROISize() is deliberately never called -> full 16x16 SPAD array = native 27 deg FoV.
      if (ok) d.startContinuous(impArg(cfg_.periodMs));
      else bus_->recover();  // a half-finished init may have left the bus in a bad state
    } else {
      st_[i].busSkips++;
    }
  }
  if (!ok) {
    setXshut(i, false);  // keep a failed sensor in reset so it cannot collide on 0x29
    st_[i].initFailures++;
    return false;
  }
  const int64_t t = esp_timer_get_time();
  st_[i].online = true;
  st_[i].lastDataUs = t;
  lastCheckUs_[i] = t;
  nextPollUs_[i] = 0;
  consecErr_[i] = 0;
  (void)nowUs;
  return true;
}

void TofArray::grace(int64_t nowUs) {
  for (int i = 0; i < cfg::kNumSensors; ++i) {
    if (st_[i].online) {
      st_[i].lastDataUs = nowUs;  // the sensor kept measuring, we just could not look: not a stale sensor
      lastCheckUs_[i] = nowUs;
    }
  }
}

void TofArray::markOffline(int i, int64_t nowUs) {
  st_[i].online = false;
  setXshut(i, false);
  nextRetryUs_[i] = nowUs + (int64_t)cfg::kTofRetryMs * 1000;
}

bool TofArray::applyTo(int i, const TofConfig& c) {
  I2cBus::Guard g(*bus_, cfg::kBusInitWaitMs);
  if (!g) return false;
  VL53L1X& d = *dev_[i];
  d.stopContinuous();
  // setDistanceMode() re-applies the old budget internally (result ignored), then the wanted budget is set and checked.
  bool ok = d.setDistanceMode(static_cast<VL53L1X::DistanceMode>(c.mode));
  ok = ok && d.setMeasurementTimingBudget(c.budgetUs * 1UL);
  d.setROISize(c.roiW, c.roiH);
  d.setROICenter(c.roiCentre);
  st_[i].zone = 0;
  d.startContinuous(impArg(c.periodMs));
  nextPollUs_[i] = 0;
  st_[i].lastDataUs = esp_timer_get_time();  // restart the stale-data watchdog
  consecErr_[i] = 0;
  return ok;
}

bool TofArray::configure(const TofConfig& c, const char** why) {
  const char* msg = nullptr;
  if (c.mode > 2) msg = "mode must be short, medium or long";
  else if (c.budgetUs < minBudgetUs(c.mode)) msg = "budget below the documented minimum (20 ms short, 33 ms medium/long)";
  else if (c.budgetUs > 500000UL) msg = "budget above 500 ms";
  else if (c.roiW < 4 || c.roiW > 16 || c.roiH < 4 || c.roiH > 16) msg = "ROI width and height must be 4..16";
  else if (c.zoneB > 255 || c.zoneB < -1) msg = "zone B centre must be 0..255";
  if (msg) {
    if (why) *why = msg;
    return false;
  }
  TofConfig cc = c;  // a period below budget + margin would make the sensor skip every 2nd cycle: raise it (the echo shows the real value)
  if (cc.periodMs < minPeriodMs(cc.budgetUs)) cc.periodMs = minPeriodMs(cc.budgetUs);
  if (xSemaphoreTake(devMtx_, pdMS_TO_TICKS(1000)) != pdTRUE) {
    if (why) *why = "ToF task busy (re-initialising a sensor), try again";
    return false;
  }
  struct Rel { SemaphoreHandle_t m; ~Rel() { xSemaphoreGive(m); } } rel{devMtx_};
  bool ok = true;
  for (int i = 0; i < cfg::kNumSensors; ++i) {
    if (st_[i].online) ok = applyTo(i, cc) && ok;
  }
  if (!ok) {  // restore the previous, known-good setting
    for (int i = 0; i < cfg::kNumSensors; ++i) {
      if (st_[i].online) applyTo(i, cfg_);
    }
    if (why) *why = "a sensor rejected the setting, previous one restored";
    return false;
  }
  cfg_ = cc;  // offline sensors pick it up when they are re-initialised
  return true;
}

bool TofArray::poll(int64_t now, lidar::TofSample& out) {
  if (xSemaphoreTake(devMtx_, 0) != pdTRUE) return false;  // configure() is running: try again next tick
  struct Rel { SemaphoreHandle_t m; ~Rel() { xSemaphoreGive(m); } } rel{devMtx_};

  if (reinitReq_.exchange(false, std::memory_order_acq_rel)) {
    for (int i = 0; i < cfg::kNumSensors; ++i) {
      st_[i].online = false;
      nextRetryUs_[i] = 0;
    }
  }

  for (int i = 0; i < cfg::kNumSensors; ++i) {
    if (!st_[i].online) {
      if (now >= nextRetryUs_[i]) {
        const bool ok = initOne(i, now);
        now = esp_timer_get_time();  // init blocked for 100-300 ms: `now` is stale
        if (ok) retryMs_[i] = cfg::kTofRetryMs;
        else {  // back off: a missing sensor must not block the streaming one (and the IMU) every 2 s
          nextRetryUs_[i] = now + (int64_t)retryMs_[i] * 1000;
          retryMs_[i] = retryMs_[i] * 2 > cfg::kTofRetryMaxMs ? cfg::kTofRetryMaxMs : retryMs_[i] * 2;
        }
        grace(now);  // the OTHER sensor must not be declared stale because of this init
      }
    } else if (now - st_[i].lastDataUs > (int64_t)cfg::kTofStaleMs * 1000) {
      markOffline(i, now);  // watchdog: this sensor really stopped delivering
    }
  }

  for (int i = 0; i < cfg::kNumSensors; ++i) {
    if (!st_[i].online || now < nextPollUs_[i]) continue;
    nextPollUs_[i] = now + (int64_t)cfg::kTofPollIntervalUs;
    VL53L1X& d = *dev_[i];

    I2cBus::Guard g(*bus_, cfg::kBusWaitMs);
    if (!g) {  // the IMU (or a recovery) owns the bus right now: not a sensor error
      st_[i].busSkips++;
      continue;
    }
    const int64_t tCheck = esp_timer_get_time();
    const int64_t gap = tCheck - lastCheckUs_[i];
    lastCheckUs_[i] = tCheck;
    if (!d.dataReady()) {
      if (d.last_status != 0) {
        st_[i].i2cErrors++;
        if (++consecErr_[i] == 3) bus_->recover();
        if (consecErr_[i] >= 5) markOffline(i, tCheck);
      }
      continue;
    }
    const int64_t tReady = esp_timer_get_time();
    d.read(false);  // burst-reads the result block and clears the interrupt (also for WRAP / other bad statuses)
    if (d.last_status != 0) {
      d.writeReg(VL53L1X::SYSTEM__INTERRUPT_CLEAR, 0x01);  // transfer failed: clear the interrupt anyway so the next cycle is armed, no stall
      st_[i].i2cErrors++;
      if (++consecErr_[i] == 3) bus_->recover();
      if (consecErr_[i] >= 5) markOffline(i, tReady);
      continue;
    }
    consecErr_[i] = 0;
    st_[i].lastDataUs = tReady;  // the sensor is alive even if the sample is discarded below
    if (gap > (int64_t)cfg::kTofMaxPollGapUs) {
      st_[i].lateDrops++;  // found after a long polling gap: its true ready time is unknown, so its azimuth would be wrong
      continue;
    }

    const auto& r = d.ranging_data;
    lidar::TofSample s;
    s.sensor = (uint8_t)i;
    s.zone = st_[i].zone;  // the ROI this measurement was taken with
    s.tReadyUs = tReady;
    // Integration window: ended just before the data-ready flag was seen.
    s.tMidUs = tReady - cfg::kTofTimestampBiasUs - (int64_t)(cfg_.budgetUs / 2);
    s.rangeMm = r.range_mm;
    s.status = (uint8_t)r.range_status;
    s.signalMcps = r.peak_signal_count_rate_MCPS;
    s.ambientMcps = r.ambient_count_rate_MCPS;
    s.valid = (r.range_status == VL53L1X::RangeValid);

    st_[i].samples++;
    if (s.valid) st_[i].valid++;
    st_[i].last = s;
    // Continuous mode delivers exactly one result per period: leave this sensor (and the bus) alone until
    // shortly before the next one is due. The IMU and the other sensor get the bus in between.
    nextPollUs_[i] = tReady + (int64_t)cfg_.periodMs * 1000 - (int64_t)cfg::kTofEarlyWakeUs;
    lastCheckUs_[i] = nextPollUs_[i];  // nothing can be missed before that: keeps the late-sample rule honest
    if (cfg_.zoneB >= 0) {
      // Two-zone mode: the ROI is only guaranteed to apply to a fresh ranging start, so every reading costs a stop / ROI / start.
      // [ASSUMED] this halves the rate or worse (restart + first-range overhead); measure with `rawlog on`.
      d.stopContinuous();
      st_[i].zone ^= 1u;
      d.setROICenter(st_[i].zone ? (uint8_t)cfg_.zoneB : cfg_.roiCentre);
      d.startContinuous(impArg(cfg_.periodMs));
      const int64_t tNow = esp_timer_get_time();
      nextPollUs_[i] = tNow + (int64_t)cfg_.budgetUs - (int64_t)cfg::kTofEarlyWakeUs;
      lastCheckUs_[i] = nextPollUs_[i];
    }
    out = s;
    return true;
  }
  return false;
}

const char* TofArray::rangeStatusName(uint8_t s) {
  switch (s) {
    case 0: return "OK";
    case 1: return "SIGMA";
    case 2: return "SIGNAL";
    case 3: return "MINCLIP";
    case 4: return "OOB";
    case 5: return "HW";
    case 6: return "NOWRAP";
    case 7: return "WRAP";
    case 9: return "XTALK";
    case 10: return "SYNC";
    case 13: return "MINRNG";
    case 255: return "NONE";
    default: return "?";
  }
}

}  // namespace drivers
