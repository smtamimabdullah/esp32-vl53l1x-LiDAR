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

ImuHub::ImuHub() : filter_(makeParams()) {
  locked_.h = this;
  hist_.setHoldUs(cfg::kImuHoldUs);
}

bool ImuHub::LockedSource::attitudeAt(int64_t tUs, lidar::Quat& out) const {
  portENTER_CRITICAL(&h->mux_);
  const bool ok = h->hist_.attitudeAt(tUs, out);
  portEXIT_CRITICAL(&h->mux_);
  return ok;
}

ImuHub::Snap ImuHub::snap() const {
  portENTER_CRITICAL(&mux_);
  const Snap s = snap_;
  portEXIT_CRITICAL(&mux_);
  return s;
}

void ImuHub::publish() {
  Snap s;
  s.ready = drv_.online() && filter_.initialised() && cal_.state() != 1;
  s.calState = cal_.state();
  s.q = filter_.output();
  s.rateHz = rateHz_;
  s.accelNorm = filter_.lastAccelNorm();
  portENTER_CRITICAL(&mux_);
  snap_ = s;
  for (int i = 0; i < 3; ++i) snapBias_[i] = bias_[i];
  portEXIT_CRITICAL(&mux_);
}

void ImuHub::begin(drivers::I2cBus& bus, int64_t now) {
  if (!cfg::kEnableImu) return;
  drv_.setPeriodUs(cfg::kImuPeriodUs);
  drv_.begin(bus, cfg::kImuAddr, cfg::kImuGyroRangeDps, cfg::kImuAccelRangeG, cfg::kImuDlpf, cfg::kImuMount);
  rateT0_ = now;
  if (drv_.online() && cfg::kImuAutoCal) cal_.begin(cfg::kImuCalSamples, cfg::kImuCalMaxRangeDps);
  publish();
}

void ImuHub::startCal() {
  calReq_ = true;  // executed by update() on the IO task
  portENTER_CRITICAL(&mux_);
  snap_.calState = 1;  // visible at once, so a scan cannot start in the gap
  snap_.ready = false;
  portEXIT_CRITICAL(&mux_);
}

void ImuHub::update(int64_t now) {
  if (!cfg::kEnableImu) return;
  if (calReq_) {
    calReq_ = false;
    cal_.begin(cfg::kImuCalSamples, cfg::kImuCalMaxRangeDps);
  }
  if (zeroReq_) {
    zeroReq_ = false;
    filter_.zeroYaw();
    portENTER_CRITICAL(&mux_);
    hist_.clear();
    portEXIT_CRITICAL(&mux_);
  }
  drivers::ImuSample s;
  int guard = 2;
  while (guard-- > 0 && drv_.poll(now, s)) {
    const float gDps[3] = {s.g[0] * lidar::kRadToDeg, s.g[1] * lidar::kRadToDeg, s.g[2] * lidar::kRadToDeg};
    if (cal_.state() == 1) {
      if (cal_.add(gDps, s.a) && cal_.state() == 2) {
        for (int i = 0; i < 3; ++i) bias_[i] = cal_.biasDps()[i];
        filter_.initFromAccel(cal_.accelMean()[0], cal_.accelMean()[1], cal_.accelMean()[2]);
        portENTER_CRITICAL(&mux_);
        hist_.clear();
        portEXIT_CRITICAL(&mux_);
      }
      lastT_ = s.tUs;
      continue;
    }
    const int64_t tSample = s.tUs - (int64_t)cfg::kImuLatencyUs;
    float dt = lastT_ ? (float)(s.tUs - lastT_) * 1e-6f : 0.f;
    lastT_ = s.tUs;
    if (dt <= 0.f || dt > cfg::kImuMaxDtS) {
      if (!filter_.initialised()) filter_.initFromAccel(s.a[0], s.a[1], s.a[2]);
      continue;
    }
    const float dps2rad = lidar::kDegToRad;
    filter_.update(dt, s.g[0] - bias_[0] * dps2rad, s.g[1] - bias_[1] * dps2rad, s.g[2] - bias_[2] * dps2rad, s.a[0],
                   s.a[1], s.a[2]);
    if (cfg::kImuLogDecim > 0 && ++logN_ % (uint32_t)cfg::kImuLogDecim == 0) {
      ImuLogRec r;
      r.tUs = s.tUs;
      for (int k = 0; k < 3; ++k) { r.a[k] = s.a[k]; r.g[k] = gDps[k]; }
      r.tempC = s.tempC;
      const lidar::Quat oq = filter_.output();
      r.q[0] = oq.w; r.q[1] = oq.x; r.q[2] = oq.y; r.q[3] = oq.z;
      log_.push(r);  // full ring just drops the record
    }
    if (filter_.initialised()) {
      portENTER_CRITICAL(&mux_);
      hist_.push(tSample, filter_.output());
      portEXIT_CRITICAL(&mux_);
    }
    rateN_++;
  }
  if (now - rateT0_ >= 1000000) {
    rateHz_ = (float)rateN_ * 1e6f / (float)(now - rateT0_);
    rateN_ = 0;
    rateT0_ = now;
  }
  publish();
}

}  // namespace app
