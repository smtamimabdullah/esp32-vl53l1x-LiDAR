#include "scan/ScanEngine.h"

#include <math.h>

namespace lidar {

ScanEngine::ScanEngine(const RotorTracker& tracker, ElevationScanner& elev, PointCloud& cloud,
                       const GeometryParams& geom, const ScanParams& params)
    : tracker_(tracker), elev_(elev), cloud_(cloud), geom_(geom), p_(params) {}

void ScanEngine::addSink(IPointSink* s) {
  for (auto& slot : sinks_) {
    if (!slot) {
      slot = s;
      return;
    }
  }
}

void ScanEngine::setSteps(const float* s, size_t n) {
  if (n > kMaxSteps) n = kMaxSteps;
  for (size_t i = 0; i < n; ++i) steps_[i] = s[i];
  nSteps_ = n;
}

bool ScanEngine::startScan(int64_t now, bool sensorsOk, const char** why) {
  const char* msg = nullptr;
  if (state_ == State::Scanning) msg = "a scan is already running";
  else if (!tracker_.locked()) msg = "rotor not locked (no stable reed pulses yet)";
  else if (p_.requireBothSensors && !sensorsOk) msg = "a ToF sensor is offline";
  else if (nSteps_ == 0) msg = "no elevation steps configured";
  if (msg) {
    if (why) *why = msg;
    return false;
  }
  cloud_.clear();
  if (!elev_.startSweep(steps_, nSteps_, p_.dwellPulses, now)) {
    if (why) *why = "elevation sweep could not start";
    return false;
  }
  scanId_++;
  state_ = State::Scanning;
  event_ = Event::Started;
  return true;
}

bool ScanEngine::startFreeScan(int64_t now, bool sensorsOk, float elevDeg, const char** why) {
  const float savedStep = steps_[0];
  const size_t savedN = nSteps_;
  const uint32_t savedDwell = p_.dwellPulses;
  steps_[0] = elevDeg;
  nSteps_ = 1;
  p_.dwellPulses = 2000000u;  // effectively endless: ended by stopScan()
  const bool ok = startScan(now, sensorsOk, why);
  steps_[0] = savedStep;  // the sweep keeps its own copy
  nSteps_ = savedN;
  p_.dwellPulses = savedDwell;
  return ok;
}

void ScanEngine::stopScan(int64_t now) {
  if (state_ == State::Scanning) abort("stopped by user", now);
}

void ScanEngine::abort(const char* why, int64_t now) {
  elev_.abortSweep(now);
  abortReason_ = why;
  state_ = State::Aborted;
  event_ = Event::Aborted;
}

void ScanEngine::onPulse(const PulseEvent& ev) { elev_.onPulse(ev.tUs, ev.slot); }

float ScanEngine::azimuthFor(int sensor, const RotorAngle& ra, int zone) const {
  // One magnet: idx is always 0 (unique heading). Two magnets: idx = unresolved 0/1 index -> 0 or 180 deg.
  const uint32_t n = geom_.pulsesPerRev < 1 ? 1u : (uint32_t)geom_.pulsesPerRev;
  const uint32_t idx = (ra.slot + (flip_ ? 1u : 0u)) % n;
  const float base = geom_.reedAzDeg + (360.f / (float)n) * (float)idx + (float)geom_.rotDir * ra.phaseDeg;
  const float zoneOff = zoneSplitDeg_ == 0.f ? 0.f : (zone ? 0.5f : -0.5f) * zoneSplitDeg_;  // zone B looks half the split to one side, A to the other
  return wrap360(base + geom_.mountAzDeg[sensor] + zoneOff);
}

bool ScanEngine::currentRay(int sensor, int64_t now, Ray* out) const {
  const RotorAngle ra = tracker_.angleAt(now);
  if (!ra.valid) return false;
  const float axis[2] = {elev_.axisDeg(0), elev_.axisDeg(1)};
  *out = makeRay(geom_, sensor & 1, azimuthFor(sensor & 1, ra), axis);
  return true;
}

void ScanEngine::onSample(const TofSample& s) {
  stats_.samples++;
  const int si = s.sensor & 1;
  const bool ok = s.valid && s.rangeMm >= p_.minRangeMm && s.rangeMm <= p_.maxRangeMm &&
                  s.signalMcps >= p_.minSignalMcps;
  if (!ok) {
    stats_.invalid++;
    if (!p_.storeInvalid) return;
  }

  const RotorAngle ra = tracker_.angleAt(s.tMidUs);
  if (!ra.valid) {
    stats_.noLock++;
    return;
  }
  const int64_t half = (int64_t)(p_.budgetUs * 0.5f);
  ElevWindow w;
  if (!elev_.query(s.tMidUs - half, s.tMidUs + half, w)) {
    stats_.noElevWindow++;  // servos moving/settling or no window yet
    return;
  }

  const float axis[2] = {w.axisDeg[0], w.axisDeg[1]};
  const Ray ray = makeRay(geom_, si, azimuthFor(si, ra, s.zone), axis);
  float rangeM = ((float)s.rangeMm + geom_.rangeBiasMm[si]) * 0.001f;
  if (rangeM < 0.f) rangeM = 0.f;
  Vec3 p = pointAlongRay(ray, rangeM);
  float azDeg = ray.azDeg, elDeg = ray.elDeg;
  if (room_) {  // place the point with the base orientation at the sample's own time
    Quat q;
    if (!att_ || !att_->attitudeAt(s.tMidUs, q)) {
      stats_.noAttitude++;
      return;
    }
    p = qrotate(q, p);
    const Vec3 d = qrotate(q, ray.dir);
    azDeg = wrap360(atan2f(d.y, d.x) * kRadToDeg);
    const float dz = d.z > 1.f ? 1.f : (d.z < -1.f ? -1.f : d.z);
    elDeg = asinf(dz) * kRadToDeg;
  }

  ScanPoint pt;
  pt.tUs = s.tMidUs;
  pt.x = p.x;
  pt.y = p.y;
  pt.z = p.z;
  pt.azDeg = azDeg;
  pt.elDeg = elDeg;
  // Broad observation region: FoV plus the arc swept while the sensor integrates.
  pt.azSpanDeg = p_.fovDeg + ra.omegaDps * p_.budgetUs * 1e-6f;
  pt.signalMcps = s.signalMcps;
  pt.ambientMcps = s.ambientMcps;
  pt.rangeMm = s.rangeMm;
  pt.sensor = (uint8_t)si;
  pt.status = s.status;
  pt.valid = ok ? 1 : 0;
  pt.step = (uint8_t)(w.step < 0 ? 0 : w.step);

  pt.inScan = (state_ == State::Scanning && w.sweep) ? 1 : 0;
  if (ok) {
    stats_.validTotal++;
    for (IPointSink* sink : sinks_) {
      if (sink) sink->onPoint(pt);
    }
  }
  if (state_ == State::Scanning && w.sweep) {
    if (!cloud_.push(pt)) stats_.cloudFull++;
  }
}

void ScanEngine::update(int64_t now, bool sensorsOk) {
  if (state_ != State::Scanning) return;
  if (!tracker_.locked()) {
    abort("rotor lock lost", now);
  } else if (p_.requireBothSensors && !sensorsOk) {
    abort("ToF sensor went offline", now);
  } else if (elev_.consumeSweepDone()) {
    state_ = State::Complete;
    event_ = Event::Complete;
  }
}

}  // namespace lidar
