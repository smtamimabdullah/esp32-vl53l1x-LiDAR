#include "app/ImuHub.h"

#include "config.h"

namespace app {

namespace {
lidar::AttitudeParams makeParams() {
  lidar::AttitudeParams p;
  p.kp = cfg::kImuKp;
  p.ki = cfg::kImuKi;
  p.accelGate = cfg::kImuAccelGate;
  return p;
}
}  // namespace

ImuHub::ImuHub() : filter_(makeParams()) {}

void ImuHub::begin(TwoWire& w, int64_t now) {
  if (!cfg::kEnableImu) return;
  drv_.setPeriodUs(cfg::kImuPeriodUs);
  drv_.begin(w, cfg::kImuAddr, cfg::kImuGyroRangeDps, cfg::kImuAccelRangeG, cfg::kImuDlpf, cfg::kImuMount);
  rateT0_ = now;
  if (drv_.online() && cfg::kImuAutoCal) startCal();
}

void ImuHub::startCal() {
  cal_.begin(cfg::kImuCalSamples, cfg::kImuCalMaxRangeDps);
}

void ImuHub::update(int64_t now) {
  if (!cfg::kEnableImu) return;
  drivers::ImuSample s;
  int guard = 2;
  while (guard-- > 0 && drv_.poll(now, s)) {
    const float gDps[3] = {s.g[0] * lidar::kRadToDeg, s.g[1] * lidar::kRadToDeg, s.g[2] * lidar::kRadToDeg};
    if (cal_.state() == 1) {
      if (cal_.add(gDps, s.a) && cal_.state() == 2) {
        for (int i = 0; i < 3; ++i) bias_[i] = cal_.biasDps()[i];
        filter_.initFromAccel(cal_.accelMean()[0], cal_.accelMean()[1], cal_.accelMean()[2]);
        hist_.clear();
      }
      lastT_ = s.tUs;
      continue;
    }
    const int64_t tSample = s.tUs - (int64_t)cfg::kImuLatencyUs;
    float dt = lastT_ ? (float)(s.tUs - lastT_) * 1e-6f : 0.f;
    lastT_ = s.tUs;
    if (dt <= 0.f || dt > 0.05f) {
      if (!filter_.initialised()) filter_.initFromAccel(s.a[0], s.a[1], s.a[2]);
      continue;
    }
    const float dps2rad = lidar::kDegToRad;
    filter_.update(dt, s.g[0] - bias_[0] * dps2rad, s.g[1] - bias_[1] * dps2rad, s.g[2] - bias_[2] * dps2rad, s.a[0],
                   s.a[1], s.a[2]);
    if (filter_.initialised()) hist_.push(tSample, filter_.output());
    rateN_++;
  }
  if (now - rateT0_ >= 1000000) {
    rateHz_ = (float)rateN_ * 1e6f / (float)(now - rateT0_);
    rateN_ = 0;
    rateT0_ = now;
  }
}

}  // namespace app
