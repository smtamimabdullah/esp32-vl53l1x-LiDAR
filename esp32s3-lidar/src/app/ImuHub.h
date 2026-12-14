#pragma once
#include <Arduino.h>
#include <Wire.h>

#include "core/AttitudeFilter.h"
#include "drivers/Mpu6050.h"

namespace app {

// MPU6050 -> gyro bias calibration -> Mahony attitude -> time-stamped history for the scan engine.
class ImuHub {
 public:
  ImuHub();
  void begin(TwoWire& w, int64_t now);  // false/offline is reported through online()
  void update(int64_t now);             // call every loop iteration, cheap when nothing is due

  bool online() const { return drv_.online(); }
  bool ready() const { return drv_.online() && filter_.initialised() && cal_.state() != 1; }
  int calState() const { return cal_.state(); }  // 0 never, 1 running, 2 ok, 3 failed
  void startCal();                                // keep the hub still
  void zeroYaw() { filter_.zeroYaw(); hist_.clear(); }
  const lidar::IAttitudeSource* source() const { return &hist_; }
  lidar::Quat attitude() const { return filter_.output(); }
  float rateHz() const { return rateHz_; }
  float accelNorm() const { return filter_.lastAccelNorm(); }
  const float* biasDps() const { return bias_; }
  const drivers::Mpu6050& driver() const { return drv_; }
  void requestReinit() { drv_.requestReinit(); }

 private:
  drivers::Mpu6050 drv_;
  lidar::AttitudeFilter filter_;
  lidar::AttitudeBuffer hist_;
  lidar::GyroBiasCal cal_;
  float bias_[3] = {};  // dps
  int64_t lastT_ = 0, rateT0_ = 0;
  uint32_t rateN_ = 0;
  float rateHz_ = 0.f;
  bool wasOnline_ = false;
};

}  // namespace app
