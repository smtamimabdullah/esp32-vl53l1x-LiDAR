#pragma once
#include <stddef.h>
#include <stdint.h>

#include "scan/IElevationActuator.h"

namespace lidar {

struct ElevationParams {
  float axisOffsetDeg[2] = {0.f, 0.f};  // trim added to every step
  float stepGain[2] = {1.f, 1.f};       // axis = gain * step + offset (head tilt: {1, 0})
  float limitDeg = 45.f;
  uint32_t settleUs = 200000;
  uint32_t bootSettleUs = 600000;
  float idleDeg = 0.f;
};

// Time window during which the elevation axes were settled and constant.
// A measurement is only accepted if its whole integration window fits inside one window.
struct ElevWindow {
  int64_t t0 = INT64_MAX;
  int64_t t1 = INT64_MAX;   // INT64_MAX while open
  float axisDeg[2] = {0.f, 0.f};
  int step = -1;            // index inside the sweep, -1 for static holds
  bool sweep = false;
  bool valid = false;
};

// Sequences the elevation steps. Each step dwells for a whole number of half turns
// (counted in reed pulses) so every elevation gets complete 360 deg coverage; the
// servos move right at the closing pulse and measurements taken while they move or
// settle are rejected.
class ElevationScanner {
 public:
  static constexpr size_t kMaxSteps = 16;

  ElevationScanner(IElevationActuator& act, const ElevationParams& p) : act_(act), p_(p) {}

  void setSettleUs(uint32_t us) { p_.settleUs = us; }
  uint32_t settleUs() const { return p_.settleUs; }
  void begin(int64_t nowUs);                       // go to idle elevation (boot settle)
  void holdAt(float stepDeg, int64_t nowUs);       // static elevation, no sweep
  bool startSweep(const float* stepsDeg, size_t n, uint32_t dwellPulses, int64_t nowUs);
  void abortSweep(int64_t nowUs);
  void update(int64_t nowUs);
  void onPulse(int64_t tUs, uint32_t slot);        // every accepted (incl. re-inserted) reed pulse

  bool sweepActive() const { return sweep_; }
  bool consumeSweepDone() {
    const bool d = sweepDone_;
    sweepDone_ = false;
    return d;
  }
  int stepIndex() const { return cur_.step; }
  size_t stepCount() const { return nSteps_; }
  float axisDeg(int axis) const { return act_.elevation(axis); }
  bool query(int64_t t0, int64_t t1, ElevWindow& out) const;

 private:
  enum class State : uint8_t { Moving, Settling, Ready, Armed, Dwell };
  void commandStep(float stepDeg, int64_t now, bool sweep, int step, uint32_t extraSettleUs);
  static bool matches(const ElevWindow& w, int64_t a, int64_t b) {
    return w.valid && a >= w.t0 && b <= w.t1;
  }

  IElevationActuator& act_;
  ElevationParams p_;
  State state_ = State::Moving;
  ElevWindow cur_, prev_;
  float steps_[kMaxSteps] = {};
  size_t nSteps_ = 0;
  uint32_t dwellPulses_ = 4;
  uint32_t dwellStartSlot_ = 0;
  int64_t settleEnd_ = 0;
  uint32_t extraSettleUs_ = 0;
  bool sweep_ = false;
  bool sweepDone_ = false;
};

}  // namespace lidar
