#include "drivers/TofArray.h"

#include <VL53L1X.h>
#include <esp_timer.h>

namespace drivers {

static_assert(cfg::kTofPeriodMs * 1000UL >= cfg::kTofTimingBudgetUs, "ToF period must be >= timing budget");
static_assert(cfg::kTofDistanceMode >= 0 && cfg::kTofDistanceMode <= 2, "distance mode 0..2");

TofArray::TofArray() {}

TofArray::~TofArray() {
  for (auto* d : dev_) delete d;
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

void TofArray::begin(TwoWire& bus, int64_t nowUs) {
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
  delay(5);
  delete dev_[i];
  dev_[i] = new VL53L1X();  // library address field is private: a fresh object starts at 0x29
  VL53L1X& d = *dev_[i];
  setXshut(i, true);
  delay(10);
  d.setBus(bus_);
  d.setTimeout(100);

  bool ok = d.init();               // at the default address 0x29
  if (ok) {
    d.setAddress(cfg::kTofAddr[i]);  // move to 0x30 / 0x31
    bus_->beginTransmission(cfg::kTofAddr[i]);
    ok = (bus_->endTransmission() == 0);
  }
  if (ok) ok = d.setDistanceMode(static_cast<VL53L1X::DistanceMode>(cfg_.mode));
  if (ok) ok = d.setMeasurementTimingBudget(cfg_.budgetUs);
  // NOTE: setROISize() is deliberately never called -> full 16x16 SPAD array = native 27 deg FoV.
  if (!ok) {
    setXshut(i, false);  // keep a failed sensor in reset so it cannot collide on 0x29
    st_[i].initFailures++;
    return false;
  }
  d.startContinuous(cfg_.periodMs);
  st_[i].online = true;
  st_[i].lastDataUs = nowUs;
  nextPollUs_[i] = 0;
  consecErr_[i] = 0;
  return true;
}

void TofArray::markOffline(int i, int64_t nowUs) {
  st_[i].online = false;
  setXshut(i, false);
  nextRetryUs_[i] = nowUs + (int64_t)cfg::kTofRetryMs * 1000;
}

bool TofArray::applyTo(int i, const TofConfig& c) {
  VL53L1X& d = *dev_[i];
  d.stopContinuous();
  // setDistanceMode() re-applies the old budget internally (result ignored), then the wanted budget is set and checked.
  bool ok = d.setDistanceMode(static_cast<VL53L1X::DistanceMode>(c.mode));
  ok = ok && d.setMeasurementTimingBudget(c.budgetUs * 1UL);
  d.startContinuous(c.periodMs);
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
  else if ((uint64_t)c.periodMs * 1000ULL < c.budgetUs) msg = "period must be >= budget";
  if (msg) {
    if (why) *why = msg;
    return false;
  }
  bool ok = true;
  for (int i = 0; i < cfg::kNumSensors; ++i) {
    if (st_[i].online) ok = applyTo(i, c) && ok;
  }
  if (!ok) {  // restore the previous, known-good setting
    for (int i = 0; i < cfg::kNumSensors; ++i) {
      if (st_[i].online) applyTo(i, cfg_);
    }
    if (why) *why = "a sensor rejected the setting, previous one restored";
    return false;
  }
  cfg_ = c;  // offline sensors pick it up when they are re-initialised
  return true;
}

void TofArray::requestReinit() {
  for (int i = 0; i < cfg::kNumSensors; ++i) {
    st_[i].online = false;
    nextRetryUs_[i] = 0;
  }
}

bool TofArray::poll(int64_t now, lidar::TofSample& out) {
  for (int i = 0; i < cfg::kNumSensors; ++i) {
    if (!st_[i].online) {
      if (now >= nextRetryUs_[i]) {
        if (!initOne(i, now)) nextRetryUs_[i] = esp_timer_get_time() + (int64_t)cfg::kTofRetryMs * 1000;
      }
    } else if (now - st_[i].lastDataUs > (int64_t)cfg::kTofStaleMs * 1000) {
      markOffline(i, now);  // watchdog: the sensor stopped delivering
    }
  }

  for (int i = 0; i < cfg::kNumSensors; ++i) {
    if (!st_[i].online || now < nextPollUs_[i]) continue;
    nextPollUs_[i] = now + (int64_t)cfg::kTofPollIntervalUs;
    VL53L1X& d = *dev_[i];
    if (!d.dataReady()) {
      if (d.last_status != 0 && ++consecErr_[i] >= 5) {
        st_[i].i2cErrors++;
        markOffline(i, now);
      }
      continue;
    }
    const int64_t tReady = esp_timer_get_time();
    d.read(false);
    if (d.last_status != 0) {
      st_[i].i2cErrors++;
      if (++consecErr_[i] >= 5) markOffline(i, tReady);
      continue;
    }
    consecErr_[i] = 0;

    const auto& r = d.ranging_data;
    lidar::TofSample s;
    s.sensor = (uint8_t)i;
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
    st_[i].lastDataUs = tReady;
    st_[i].last = s;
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
