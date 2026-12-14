#pragma once
#include <stdint.h>

namespace lidar {

// The reed switch marks the rotor once per magnet. This class keeps a timeline of pulses
// ("slots", one slot = 360/pulsesPerRev degrees), measures RPM (60 / (N * interval_s)) and
// interpolates the phase inside a slot.
//  * pulsesPerRev = 1 (one magnet, default): every pulse is the same rotor angle -> unique heading.
//  * pulsesPerRev = 2 (two magnets 180 deg apart): the slot parity (slot & 1) is an ARBITRARY,
//    unresolved index; a wrong parity only rotates the whole cloud by 180 deg.
// Internally "half" / "interval" always means the time between two consecutive pulses.
struct RotorParams {
  int pulsesPerRev = 1;
  float minIntervalFrac = 0.5f;   // (locked) reject pulses closer than this fraction of the expected interval
  float missedTolerance = 0.3f;   // gap within +-tol of an integer multiple of expected -> re-insert missed pulses
  float lockTolerance = 0.30f;
  int lockIntervals = 3;          // 2..3
  float lostFactor = 3.0f;
  uint32_t absMinIntervalUs = 50000;
  uint32_t absMaxIntervalUs = 6000000;
  float rpmAlpha = 0.5f;
};

struct PulseEvent {
  int64_t tUs = 0;
  uint32_t slot = 0;
  bool synthetic = false;  // re-inserted after a missed pulse
};

struct PulseResult {
  static constexpr int kMaxEvents = 5;  // 1 real + up to 4 inserted
  bool accepted = false;
  bool rejected = false;
  bool lockGained = false;
  bool lockLost = false;
  uint8_t nEvents = 0;
  PulseEvent events[kMaxEvents];
};

struct RotorAngle {
  bool valid = false;
  float phaseDeg = 0.f;      // 0..slotDeg inside the current slot (slotDeg = 360 / pulsesPerRev)
  uint32_t slot = 0;         // pulse index (with 2 magnets its parity is ambiguous)
  float halfPeriodUs = 0.f;  // time between two pulses
  float omegaDps = 0.f;      // deg/s
};

class RotorTracker {
 public:
  static constexpr int kHist = 8;

  explicit RotorTracker(const RotorParams& p = RotorParams()) : p_(p) {}

  // Feed a debounced raw pulse timestamp (microseconds).
  PulseResult onRawPulse(int64_t tUs);
  // Call regularly; returns true once when the lock was lost.
  bool update(int64_t nowUs);

  bool locked() const { return locked_; }
  bool rpmValid(int64_t nowUs) const;
  float rpmInstant() const { return instRpm_; }   // 60 / (N * latest_interval_s)
  float rpmFiltered() const { return filtRpm_; }
  uint32_t pulseCount() const { return pulses_; }       // accepted physical pulses
  uint32_t slotCount() const { return slotCount_; }     // pulses incl. re-inserted
  uint32_t revolutions() const { return slotCount_ / (uint32_t)(p_.pulsesPerRev < 1 ? 1 : p_.pulsesPerRev); }
  int pulsesPerRev() const { return p_.pulsesPerRev < 1 ? 1 : p_.pulsesPerRev; }
  float slotDeg() const { return 360.f / (float)pulsesPerRev(); }
  uint32_t rejectedCount() const { return rejected_; }
  uint32_t missedCount() const { return missed_; }
  uint32_t lockLossCount() const { return lockLoss_; }
  float halfPeriodUs() const { return predHalfUs_; }
  int64_t newestPulseUs() const { return n_ ? hist_[head_].t : 0; }   // time of the newest accepted pulse (0 = none)

  // Rotor phase at an arbitrary (past or present) time. Needs lock.
  RotorAngle angleAt(int64_t tUs) const;

 private:
  struct Entry {
    int64_t t = 0;
    uint32_t slot = 0;
  };
  const Entry& newest() const { return hist_[head_]; }
  const Entry& back(int k) const { return hist_[(head_ + kHist - k) % kHist]; }
  void push(int64_t t, uint32_t slot);
  void clearTiming();
  void startFresh(int64_t t, PulseResult& r);
  void addEvent(PulseResult& r, int64_t t, uint32_t slot, bool synthetic);
  void recordHalf(float halfUs, PulseResult& r);

  RotorParams p_;
  Entry hist_[kHist];
  int head_ = 0;
  int n_ = 0;
  float halves_[3] = {0.f, 0.f, 0.f};
  uint32_t hIdx_ = 0;
  int nHalves_ = 0;
  float predHalfUs_ = 0.f;
  float instRpm_ = 0.f, filtRpm_ = 0.f;
  bool locked_ = false;
  uint32_t pulses_ = 0, slotCount_ = 0, rejected_ = 0, missed_ = 0, lockLoss_ = 0;
};

}  // namespace lidar
