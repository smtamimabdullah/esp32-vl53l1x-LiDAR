#include "RotorTracker.h"

#include <math.h>

namespace lidar {

void RotorTracker::push(int64_t t, uint32_t slot) {
  head_ = (n_ == 0) ? 0 : (head_ + 1) % kHist;
  hist_[head_].t = t;
  hist_[head_].slot = slot;
  if (n_ < kHist) n_++;
}

void RotorTracker::clearTiming() {
  n_ = 0;
  head_ = 0;
  hIdx_ = 0;
  nHalves_ = 0;
  predHalfUs_ = 0.f;
  instRpm_ = filtRpm_ = 0.f;
  locked_ = false;
}

void RotorTracker::addEvent(PulseResult& r, int64_t t, uint32_t slot, bool synthetic) {
  if (r.nEvents < PulseResult::kMaxEvents) {
    PulseEvent& e = r.events[r.nEvents++];
    e.tUs = t;
    e.slot = slot;
    e.synthetic = synthetic;
  }
}

void RotorTracker::startFresh(int64_t t, PulseResult& r) {
  clearTiming();
  push(t, slotCount_);
  addEvent(r, t, slotCount_, false);
  slotCount_++;
  pulses_++;
  r.accepted = true;
}

void RotorTracker::recordHalf(float halfUs, PulseResult& r) {
  halves_[hIdx_ % 3] = halfUs;
  hIdx_++;
  if (nHalves_ < 3) nHalves_++;

  instRpm_ = 60.0e6f / ((float)pulsesPerRev() * halfUs);  // RPM = 60 / (N * pulse_interval_seconds)
  filtRpm_ = (nHalves_ == 1) ? instRpm_ : filtRpm_ + p_.rpmAlpha * (instRpm_ - filtRpm_);

  // Expected interval = mean of the last two (robust against magnet spacing error).
  predHalfUs_ = (nHalves_ >= 2) ? 0.5f * (halves_[(hIdx_ - 1) % 3] + halves_[(hIdx_ - 2) % 3]) : halfUs;

  if (!locked_ && nHalves_ >= p_.lockIntervals) {
    float mean = 0.f;
    for (int i = 0; i < p_.lockIntervals; ++i) mean += halves_[(hIdx_ - 1 - i) % 3];
    mean /= (float)p_.lockIntervals;
    bool ok = true;
    for (int i = 0; i < p_.lockIntervals; ++i) {
      if (fabsf(halves_[(hIdx_ - 1 - i) % 3] - mean) > p_.lockTolerance * mean) ok = false;
    }
    if (ok) {
      locked_ = true;
      r.lockGained = true;
    }
  }
}

PulseResult RotorTracker::onRawPulse(int64_t t) {
  PulseResult r;
  if (n_ == 0) {
    startFresh(t, r);
    return r;
  }
  const int64_t dt = t - newest().t;
  if (dt < (int64_t)p_.absMinIntervalUs) {
    rejected_++;
    r.rejected = true;
    return r;
  }
  if (dt > (int64_t)p_.absMaxIntervalUs) {
    if (locked_) {
      lockLoss_++;
      r.lockLost = true;
    }
    startFresh(t, r);
    return r;
  }

  int missing = 0;
  if (locked_ && predHalfUs_ > 0.f) {
    const float ratio = (float)dt / predHalfUs_;
    if (ratio < p_.minIntervalFrac) {  // contact bounce / EMI
      rejected_++;
      r.rejected = true;
      return r;
    }
    const int m = (int)lroundf(ratio);
    if (m >= 2 && fabsf(ratio - (float)m) <= p_.missedTolerance) {
      missing = m - 1;  // keep the slot parity consistent
      if (missing > PulseResult::kMaxEvents - 1) {
        lockLoss_++;
        r.lockLost = true;
        startFresh(t, r);
        return r;
      }
    }
  }

  const int64_t last = newest().t;
  for (int j = 1; j <= missing; ++j) {
    const int64_t tj = last + dt * j / (missing + 1);
    push(tj, slotCount_);
    addEvent(r, tj, slotCount_, true);
    slotCount_++;
    missed_++;
  }
  push(t, slotCount_);
  addEvent(r, t, slotCount_, false);
  slotCount_++;
  pulses_++;
  r.accepted = true;
  recordHalf((float)dt / (float)(missing + 1), r);
  return r;
}

bool RotorTracker::update(int64_t nowUs) {
  if (n_ == 0) return false;
  const float limit = (predHalfUs_ > 0.f) ? p_.lostFactor * predHalfUs_ : (float)p_.absMaxIntervalUs;
  if ((float)(nowUs - newest().t) > limit) {
    const bool was = locked_;
    if (was) lockLoss_++;
    clearTiming();
    return was;
  }
  return false;
}

bool RotorTracker::rpmValid(int64_t nowUs) const {
  return nHalves_ > 0 && predHalfUs_ > 0.f &&
         (float)(nowUs - newest().t) <= p_.lostFactor * predHalfUs_;
}

RotorAngle RotorTracker::angleAt(int64_t t) const {
  RotorAngle a;
  if (!locked_ || n_ == 0 || predHalfUs_ <= 0.f) return a;
  for (int k = 0; k < n_; ++k) {
    const Entry& e = back(k);
    if (e.t > t) continue;
    // Newer pulse known -> exact interpolation; otherwise extrapolate with the expected interval.
    const float half = (k == 0) ? predHalfUs_ : (float)(back(k - 1).t - e.t);
    if (half <= 0.f) return a;
    const float dtp = (float)(t - e.t);
    if (k == 0 && dtp > p_.lostFactor * half) return a;
    float phase = slotDeg() * dtp / half;
    if (phase > slotDeg()) phase = slotDeg();
    a.valid = true;
    a.phaseDeg = phase;
    a.slot = e.slot;
    a.halfPeriodUs = half;
    a.omegaDps = slotDeg() * 1.0e6f / half;
    return a;
  }
  return a;
}

}  // namespace lidar
