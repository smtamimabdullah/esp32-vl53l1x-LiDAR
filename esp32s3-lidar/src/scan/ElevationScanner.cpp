#include "scan/ElevationScanner.h"

namespace lidar {

namespace {
float clampSym(float v, float lim) { return v > lim ? lim : (v < -lim ? -lim : v); }
}  // namespace

void ElevationScanner::begin(int64_t now) {
  sweep_ = false;
  commandStep(p_.idleDeg, now, false, -1, p_.bootSettleUs);
}

void ElevationScanner::holdAt(float stepDeg, int64_t now) {
  sweep_ = false;
  commandStep(stepDeg, now, false, -1, 0);
}

bool ElevationScanner::startSweep(const float* steps, size_t n, uint32_t dwellPulses, int64_t now) {
  if (!steps || n == 0 || n > kMaxSteps) return false;
  for (size_t i = 0; i < n; ++i) steps_[i] = steps[i];
  nSteps_ = n;
  dwellPulses_ = dwellPulses ? dwellPulses : 2;
  sweep_ = true;
  sweepDone_ = false;
  commandStep(steps_[0], now, true, 0, 0);
  return true;
}

void ElevationScanner::abortSweep(int64_t now) {
  if (!sweep_) return;
  sweep_ = false;
  commandStep(p_.idleDeg, now, false, -1, 0);
}

void ElevationScanner::commandStep(float stepDeg, int64_t now, bool sweep, int step,
                                   uint32_t extraSettleUs) {
  if (cur_.valid && cur_.t1 == INT64_MAX) cur_.t1 = now;  // close the running window
  if (cur_.valid) prev_ = cur_;
  cur_ = ElevWindow();
  cur_.sweep = sweep;
  cur_.step = step;
  for (int i = 0; i < 2; ++i) {
    const float a = clampSym(p_.stepGain[i] * stepDeg + p_.axisOffsetDeg[i], p_.limitDeg);
    cur_.axisDeg[i] = a;
    act_.setElevation(i, a);
  }
  state_ = State::Moving;
  extraSettleUs_ = extraSettleUs;
}

void ElevationScanner::update(int64_t now) {
  act_.update(now);
  switch (state_) {
    case State::Moving:
      if (act_.atTarget()) {
        settleEnd_ = now + (int64_t)p_.settleUs + (int64_t)extraSettleUs_;
        extraSettleUs_ = 0;
        state_ = State::Settling;
      }
      break;
    case State::Settling:
      if (now >= settleEnd_) {
        if (sweep_) {
          state_ = State::Armed;  // wait for the next reed pulse = clean half-turn boundary
        } else {
          state_ = State::Ready;
          cur_.t0 = now;
          cur_.valid = true;
        }
      }
      break;
    default:
      break;
  }
}

void ElevationScanner::onPulse(int64_t t, uint32_t slot) {
  if (state_ == State::Armed) {
    cur_.t0 = t;
    cur_.valid = true;
    dwellStartSlot_ = slot;
    state_ = State::Dwell;
  } else if (state_ == State::Dwell && (uint32_t)(slot - dwellStartSlot_) >= dwellPulses_) {
    cur_.t1 = t;  // the window closes exactly on the pulse
    const int next = cur_.step + 1;
    if ((size_t)next >= nSteps_) {
      sweep_ = false;
      sweepDone_ = true;
      commandStep(p_.idleDeg, t, false, -1, 0);
    } else {
      commandStep(steps_[next], t, true, next, 0);
    }
  }
}

bool ElevationScanner::query(int64_t a, int64_t b, ElevWindow& out) const {
  if (matches(cur_, a, b)) {
    out = cur_;
    return true;
  }
  if (matches(prev_, a, b)) {
    out = prev_;
    return true;
  }
  return false;
}

}  // namespace lidar
