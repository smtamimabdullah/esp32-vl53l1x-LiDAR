#pragma once
#include <Arduino.h>
#include <Wire.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

#include <atomic>

#include "config.h"
#include "core/Types.h"
#include "drivers/I2cBus.h"

class VL53L1X;

namespace drivers {

// Runtime ranging configuration shared by both sensors (the ROI is never part of it: full 27 deg FoV).
struct TofConfig {
  uint8_t mode = (uint8_t)cfg::kTofDistanceMode;  // 0 short, 1 medium, 2 long
  uint32_t budgetUs = cfg::kTofTimingBudgetUs;
  uint32_t periodMs = cfg::kTofPeriodMs;
  uint8_t roiW = (uint8_t)cfg::kTofRoiSize;      // SPAD ROI width 4..16 (which way it points on your board: see README 19)
  uint8_t roiH = (uint8_t)cfg::kTofRoiSize;      // SPAD ROI height 4..16
  uint8_t roiCentre = (uint8_t)cfg::kTofRoiCenter;  // zone A centre SPAD, 199 = optical centre of the 16x16 array
  int16_t zoneB = -1;                            // >= 0: second zone centre; the sensor alternates A / B every reading (stop -> ROI -> start)
};

struct TofStatus {
  bool online = false;
  uint32_t samples = 0, valid = 0, i2cErrors = 0, inits = 0, initFailures = 0;
  uint32_t lateDrops = 0, busSkips = 0;  // late: polling gap too long for a trustworthy timestamp; skips: bus mutex not obtained
  int64_t lastDataUs = 0;
  uint8_t zone = 0;  // zone used by the NEXT measurement
  lidar::TofSample last;
};

// Two VL53L1X sensors sharing one I2C bus. Both boot at 0x29, so each is brought up alone with its
// XSHUT line and moved to its own address (0x30 / 0x31). Ranging is continuous at the full
// native 27 deg FoV (the ROI is never touched). A sensor that stops delivering data or errors out
// is reset through XSHUT and re-initialised without affecting the other one.
class TofArray {
 public:
  TofArray();
  ~TofArray();
  TofArray(const TofArray&) = delete;
  TofArray& operator=(const TofArray&) = delete;

  // Blocking, called once at boot before the ToF task exists (about 100-300 ms per sensor).
  void begin(drivers::I2cBus& bus, int64_t nowUs);
  // Called ONLY from the ToF task (core 1): true when `out` holds a new measurement. Also performs the
  // stale-data watchdog and the offline retry. Every bus access is under the I2cBus mutex.
  bool poll(int64_t nowUs, lidar::TofSample& out);
  // Thread-safe: asks the ToF task to XSHUT-cycle + re-init both sensors (console command).
  void requestReinit() { reinitReq_.store(true, std::memory_order_release); }
  // Thread-safe (takes the device mutex; waits up to ~1 s if a re-init is running).
  // Change distance mode / timing budget / period of both sensors while running. On rejection the
  // previous setting is restored and `why` explains. Documented minimum budgets: 20 ms short, 33 ms medium/long.
  bool configure(const TofConfig& c, const char** why);
  const TofConfig& config() const { return cfg_; }
  static uint32_t minBudgetUs(uint8_t mode) { return mode == 0 ? 20000UL : 33000UL; }
  // Shortest REAL inter-measurement period that does not make the sensor skip cycles: budget + margin.
  static uint32_t minPeriodMs(uint32_t budgetUs) { return (budgetUs + 999UL) / 1000UL + cfg::kTofPeriodMarginMs; }
  // Value for VL53L1X::startContinuous(): the Pololu driver writes ms * osc_calibrate_val, ST's reference writes
  // ms * 1.075 * osc_calibrate_val, so the sensor ran 7.5 % faster than asked (33 ms -> 30.7 ms < budget -> every 2nd cycle lost).
  static uint32_t impArg(uint32_t periodMs) { return (uint32_t)((float)periodMs * cfg::kTofImpScale + 0.5f); }

  bool online(int i) const { return st_[i].online; }
  bool allOnline() const { return st_[0].online && st_[1].online; }
  TofStatus status(int i) const { return st_[i]; }  // a copy: the ToF task keeps updating the original

  static const char* rangeStatusName(uint8_t s);

 private:
  bool initOne(int i, int64_t nowUs);
  bool applyTo(int i, const TofConfig& c);
  TofConfig cfg_;
  void setXshut(int i, bool enabled);
  void markOffline(int i, int64_t nowUs);
  void grace(int64_t nowUs);  // after a blocking init: other sensors were not polled meanwhile, restart their watchdogs

  drivers::I2cBus* bus_ = nullptr;
  SemaphoreHandle_t devMtx_ = nullptr;  // guards dev_[] / cfg_ between poll() and configure()
  std::atomic<bool> reinitReq_{false};
  int64_t lastCheckUs_[cfg::kNumSensors] = {0, 0};
  VL53L1X* dev_[cfg::kNumSensors] = {nullptr, nullptr};
  TofStatus st_[cfg::kNumSensors];
  int64_t nextPollUs_[cfg::kNumSensors] = {0, 0};
  int64_t nextRetryUs_[cfg::kNumSensors] = {0, 0};
  uint8_t consecErr_[cfg::kNumSensors] = {0, 0};
  uint32_t retryMs_[cfg::kNumSensors] = {cfg::kTofRetryMs, cfg::kTofRetryMs};
};

}  // namespace drivers
