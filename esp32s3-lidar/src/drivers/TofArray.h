#pragma once
#include <Arduino.h>
#include <Wire.h>

#include "config.h"
#include "core/Types.h"

class VL53L1X;

namespace drivers {

struct TofStatus {
  bool online = false;
  uint32_t samples = 0, valid = 0, i2cErrors = 0, inits = 0, initFailures = 0;
  int64_t lastDataUs = 0;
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

  // Blocking, called once at boot (about 100-300 ms per sensor).
  void begin(TwoWire& bus, int64_t nowUs);
  // Call from loop() repeatedly: true when `out` holds a new measurement. Also performs the
  // stale-data watchdog and the offline retry.
  bool poll(int64_t nowUs, lidar::TofSample& out);
  // Force an XSHUT cycle + re-init of both sensors now (console command).
  void requestReinit();

  bool online(int i) const { return st_[i].online; }
  bool allOnline() const { return st_[0].online && st_[1].online; }
  const TofStatus& status(int i) const { return st_[i]; }

  static const char* rangeStatusName(uint8_t s);

 private:
  bool initOne(int i, int64_t nowUs);
  void setXshut(int i, bool enabled);
  void markOffline(int i, int64_t nowUs);

  TwoWire* bus_ = nullptr;
  VL53L1X* dev_[cfg::kNumSensors] = {nullptr, nullptr};
  TofStatus st_[cfg::kNumSensors];
  int64_t nextPollUs_[cfg::kNumSensors] = {0, 0};
  int64_t nextRetryUs_[cfg::kNumSensors] = {0, 0};
  uint8_t consecErr_[cfg::kNumSensors] = {0, 0};
};

}  // namespace drivers
