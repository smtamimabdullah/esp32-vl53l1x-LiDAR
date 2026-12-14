#pragma once
#include "core/Geometry.h"
#include "core/PointCloud.h"
#include "core/Quat.h"
#include "core/RotorTracker.h"
#include "core/Types.h"
#include "scan/ElevationScanner.h"

namespace lidar {

// Consumers of the live point stream (UART link to the Pi, loggers, perception ...).
class IPointSink {
 public:
  virtual ~IPointSink() = default;
  virtual void onPoint(const ScanPoint& p) = 0;
};

struct ScanParams {
  float budgetUs = 33000.f;       // ToF integration window
  float fovDeg = 27.f;
  bool storeInvalid = false;
  uint16_t minRangeMm = 40;
  uint16_t maxRangeMm = 3600;
  float minSignalMcps = 0.f;
  uint32_t dwellPulses = 4;       // half turns per elevation step
  bool requireBothSensors = true;
};

struct ScanStats {
  uint32_t samples = 0, invalid = 0, noLock = 0, noElevWindow = 0;
  uint32_t validTotal = 0, cloudFull = 0, noAttitude = 0;
};

// Fuses ToF samples + rotor phase + elevation into vehicle-frame points.
class ScanEngine {
 public:
  enum class State : uint8_t { Idle, Scanning, Complete, Aborted };
  enum class Event : uint8_t { None, Started, Complete, Aborted };
  static constexpr size_t kMaxSteps = ElevationScanner::kMaxSteps;

  ScanEngine(const RotorTracker& tracker, ElevationScanner& elev, PointCloud& cloud,
             const GeometryParams& geom, const ScanParams& params);

  void addSink(IPointSink* s);
  void setSteps(const float* stepsDeg, size_t n);
  size_t stepCount() const { return nSteps_; }
  const float* steps() const { return steps_; }
  void setDwellPulses(uint32_t pulses) { p_.dwellPulses = pulses < 2 ? 2 : pulses; }  // half turns per step
  uint32_t dwellPulses() const { return p_.dwellPulses; }
  void setBudgetUs(float us) { p_.budgetUs = us; }
  void setFovDeg(float deg) { p_.fovDeg = deg; }              // follows the ROI size
  void setZoneSplitDeg(float deg) { zoneSplitDeg_ = deg; }    // azimuth distance between ROI zone A and B (0 = one zone)  // keep in step with the ToF timing budget
  void setLimits(uint16_t minMm, uint16_t maxMm, float minSignalMcps) {
    p_.minRangeMm = minMm;
    p_.maxRangeMm = maxMm;
    p_.minSignalMcps = minSignalMcps;
  }
  const ScanParams& params() const { return p_; }

  bool startScan(int64_t nowUs, bool sensorsOk, const char** whyNot);
  // One elevation, no end: collects until stopScan(). For hand-moved scanning in the room frame.
  bool startFreeScan(int64_t nowUs, bool sensorsOk, float elevDeg, const char** whyNot);
  void stopScan(int64_t nowUs);

  // Room frame: every point is rotated by the base orientation (IMU) at its own mid-integration time.
  void setAttitudeSource(const IAttitudeSource* a) { att_ = a; }
  void setRoomFrame(bool on) { room_ = on; }
  bool roomFrame() const { return room_; }

  void onPulse(const PulseEvent& ev);           // from the rotor tracker
  void onSample(const TofSample& s);            // from the ToF driver
  void update(int64_t nowUs, bool sensorsOk);   // sweep bookkeeping

  // Unresolved 180 deg heading index (two identical magnets).
  void flipHeading() { flip_ = !flip_; }
  bool headingFlipped() const { return flip_; }

  // Current direction of one sensor's FoV centre (for the status display).
  bool currentRay(int sensor, int64_t nowUs, Ray* out) const;

  State state() const { return state_; }
  Event takeEvent() {
    const Event e = event_;
    event_ = Event::None;
    return e;
  }
  const char* abortReason() const { return abortReason_; }
  uint32_t scanId() const { return scanId_; }
  const ScanStats& stats() const { return stats_; }

 private:
  float azimuthFor(int sensor, const RotorAngle& ra, int zone = 0) const;
  void abort(const char* why, int64_t now);

  const RotorTracker& tracker_;
  ElevationScanner& elev_;
  PointCloud& cloud_;
  GeometryParams geom_;
  ScanParams p_;
  float zoneSplitDeg_ = 0.f;
  IPointSink* sinks_[2] = {nullptr, nullptr};
  float steps_[kMaxSteps] = {};
  size_t nSteps_ = 0;
  State state_ = State::Idle;
  Event event_ = Event::None;
  const char* abortReason_ = "";
  bool flip_ = false;
  bool room_ = false;
  const IAttitudeSource* att_ = nullptr;
  uint32_t scanId_ = 0;
  ScanStats stats_;
};

}  // namespace lidar
