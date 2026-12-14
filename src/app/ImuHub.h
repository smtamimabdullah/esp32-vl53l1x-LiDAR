#pragma once
#include <Arduino.h>
#include <Wire.h>

#include "core/AttitudeFilter.h"
#include "core/SpscRing.h"
#include "drivers/I2cBus.h"
#include "drivers/Mpu6050.h"

namespace app {

// MPU6050 -> gyro bias calibration -> Mahony attitude -> time-stamped history for the scan engine.
// THREADING: update() runs on the IO task (core 0). Everything the loop task (core 1) reads goes through a
// spinlock-protected snapshot or the locked history; commands from the console are request flags that
// update() executes, so the filter itself is only ever touched by one task.
// One research-log record (every kImuLogDecim-th sample): sensor values in the vehicle frame (mount applied), no bias removed.
struct ImuLogRec {
  int64_t tUs = 0;
  float a[3] = {};  // g
  float g[3] = {};  // deg/s
  float tempC = 0.f;
  float q[4] = {1.f, 0.f, 0.f, 0.f};
};

class ImuHub {
 public:
  bool popLog(ImuLogRec& r) { return log_.pop(r); }  // loop task side of an SPSC ring
  ImuHub();
  void begin(drivers::I2cBus& bus, int64_t now);  // boot only, before the IO task starts
  void update(int64_t now);                       // IO task: cheap when nothing is due

  // ---- safe to call from any task ----
  bool online() const { return drv_.online(); }
  bool ready() const { return snap().ready; }
  int calState() const { return snap().calState; }  // 0 never, 1 running, 2 ok, 3 failed
  void startCal();                                  // keep the hub still
  void zeroYaw() { zeroReq_ = true; }
  const lidar::IAttitudeSource* source() const { return &locked_; }
  lidar::Quat attitude() const { return snap().q; }
  float rateHz() const { return snap().rateHz; }
  float accelNorm() const { return snap().accelNorm; }
  const float* biasDps() const { return snapBias_; }  // diagnostic read, torn values are harmless
  const drivers::Mpu6050& driver() const { return drv_; }
  void requestReinit() { drv_.requestReinit(); }

 private:
  struct Snap {
    bool ready = false;
    int calState = 0;
    lidar::Quat q;
    float rateHz = 0.f, accelNorm = 0.f;
  };
  Snap snap() const;
  void publish();

  // The scan engine (core 1) looks attitudes up while update() (core 0) pushes new ones.
  struct LockedSource : lidar::IAttitudeSource {
    ImuHub* h = nullptr;
    bool attitudeAt(int64_t tUs, lidar::Quat& out) const override;
  };

  drivers::Mpu6050 drv_;
  lidar::AttitudeFilter filter_;
  lidar::AttitudeBuffer hist_;
  lidar::GyroBiasCal cal_;
  LockedSource locked_;
  mutable portMUX_TYPE mux_ = portMUX_INITIALIZER_UNLOCKED;
  Snap snap_;
  float bias_[3] = {};  // dps (IO task)
  float snapBias_[3] = {};
  lidar::SpscRing<ImuLogRec, 64> log_;
  uint32_t logN_ = 0;
  volatile bool calReq_ = false, zeroReq_ = false;
  int64_t lastT_ = 0, rateT0_ = 0;
  uint32_t rateN_ = 0;
  float rateHz_ = 0.f;
};

}  // namespace app
