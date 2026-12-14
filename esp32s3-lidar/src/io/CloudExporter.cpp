#include "io/CloudExporter.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

namespace lidar {

namespace {

const char* const kPlyProps[] = {
    "property float x",           "property float y",          "property float z",
    "property uchar red",         "property uchar green",      "property uchar blue",
    "property float t_s",         "property uchar sensor",     "property uchar valid",
    "property uchar range_status", "property ushort range_mm", "property float signal_mcps",
    "property float ambient_mcps", "property float azimuth_deg", "property float elevation_deg",
    "property float az_span_deg", "property float footprint_m", "property uchar step"};
constexpr size_t kNumPlyProps = sizeof(kPlyProps) / sizeof(kPlyProps[0]);

const char kColumns[] =
    "x y z t_s sensor valid range_status range_mm signal_mcps ambient_mcps azimuth_deg "
    "elevation_deg az_span_deg footprint_m step";

size_t clampLen(int n, size_t cap) {
  if (n < 0) return 0;
  return (size_t)n >= cap ? cap - 1 : (size_t)n;
}

void stepsToString(const CloudExporter::Meta& m, char* out, size_t cap) {
  size_t used = 0;
  out[0] = 0;
  for (int i = 0; i < m.nSteps; ++i) {
    const int n = snprintf(out + used, cap - used, i ? " %.1f" : "%.1f", (double)m.stepsDeg[i]);
    if (n < 0 || (size_t)n >= cap - used) break;
    used += (size_t)n;
  }
}

}  // namespace

const char* CloudExporter::formatName(Format f) {
  switch (f) {
    case Format::Ply: return "ply";
    case Format::Csv: return "csv";
    case Format::Xyz: return "xyz";
  }
  return "?";
}

bool CloudExporter::start(Format f, const PointCloud& pc, const Meta& m) {
  if (pc.size() == 0) return false;
  pc_ = &pc;
  fmt_ = f;
  meta_ = m;
  phase_ = Phase::Begin;
  idx_ = 0;
  return true;
}

size_t CloudExporter::headerLine(size_t i, char* buf, size_t cap) const {
  if (fmt_ == Format::Csv) {
    if (i > 0) return 0;
    int n = snprintf(buf, cap, "x,y,z,t_s,sensor,valid,range_status,range_mm,signal_mcps,ambient_mcps,"
                               "azimuth_deg,elevation_deg,az_span_deg,footprint_m,step\n");
    return clampLen(n, cap);
  }
  if (fmt_ == Format::Xyz) {
    if (i > 0) return 0;
    return clampLen(snprintf(buf, cap, "//%s\n", kColumns), cap);
  }

  char steps[96];
  stepsToString(meta_, steps, sizeof(steps));
  int n = -1;
  if (i == 0) n = snprintf(buf, cap, "ply\n");
  else if (i == 1) n = snprintf(buf, cap, "format ascii 1.0\n");
  else if (i == 2)
    n = snprintf(buf, cap, "comment scan %u: %s, X forward, Y left, Z up, metres\n", (unsigned)meta_.scanId,
                 meta_.roomFrame ? "ROOM frame (gravity-aligned by the MPU6050, yaw 0 set by 'imu zero', yaw drifts)"
                                 : "vehicle frame");
  else if (i == 3)
    n = snprintf(buf, cap, "comment rpm %.1f target %.1f, elevation model %s, steps_deg %s\n",
                 (double)meta_.rpm, (double)meta_.targetRpm,
                 meta_.elevModel == 0 ? "per-sensor" : "head-tilt", steps);
  else if (i == 4)
    n = snprintf(buf, cap,
                 "comment sensor 0=A (red) 1=B (blue); point = centre of a %.0f deg FoV, "
                 "see az_span_deg and footprint_m\n",
                 (double)meta_.fovDeg);
  else if (i == 5)
    n = snprintf(buf, cap,
                 "comment heading index ambiguous by 180 deg (two identical magnets), flip=%d\n",
                 meta_.headingFlip ? 1 : 0);
  else if (i == 6) n = snprintf(buf, cap, "element vertex %u\n", (unsigned)pc_->size());
  else if (i < 7 + kNumPlyProps) n = snprintf(buf, cap, "%s\n", kPlyProps[i - 7]);
  else if (i == 7 + kNumPlyProps) n = snprintf(buf, cap, "end_header\n");
  else return 0;
  return clampLen(n, cap);
}

size_t CloudExporter::dataLine(size_t i, char* buf, size_t cap) const {
  const ScanPoint& p = pc_->at(i);
  const double rangeM = p.rangeMm * 0.001;
  const double footprint = 2.0 * rangeM * tan(0.5 * (double)meta_.fovDeg * 0.017453292519943295);
  const double t = (double)p.tUs * 1e-6;
  const char sep = (fmt_ == Format::Csv) ? ',' : ' ';
  int n;
  if (fmt_ == Format::Ply) {
    const unsigned r = p.sensor ? 60 : 230, g = p.sensor ? 140 : 80, b = p.sensor ? 230 : 60;
    n = snprintf(buf, cap, "%.4f %.4f %.4f %u %u %u %.6f %u %u %u %u %.3f %.3f %.2f %.2f %.2f %.4f %u\n",
                 (double)p.x, (double)p.y, (double)p.z, r, g, b, t, (unsigned)p.sensor,
                 (unsigned)p.valid, (unsigned)p.status, (unsigned)p.rangeMm, (double)p.signalMcps,
                 (double)p.ambientMcps, (double)p.azDeg, (double)p.elDeg, (double)p.azSpanDeg,
                 footprint, (unsigned)p.step);
  } else {
    n = snprintf(buf, cap,
                 "%.4f%c%.4f%c%.4f%c%.6f%c%u%c%u%c%u%c%u%c%.3f%c%.3f%c%.2f%c%.2f%c%.2f%c%.4f%c%u\n",
                 (double)p.x, sep, (double)p.y, sep, (double)p.z, sep, t, sep, (unsigned)p.sensor, sep,
                 (unsigned)p.valid, sep, (unsigned)p.status, sep, (unsigned)p.rangeMm, sep,
                 (double)p.signalMcps, sep, (double)p.ambientMcps, sep, (double)p.azDeg, sep,
                 (double)p.elDeg, sep, (double)p.azSpanDeg, sep, footprint, sep, (unsigned)p.step);
  }
  return clampLen(n, cap);
}

size_t CloudExporter::nextLine(char* buf, size_t cap) {
  switch (phase_) {
    case Phase::Idle:
      return 0;
    case Phase::Begin:
      phase_ = Phase::Header;
      idx_ = 0;
      return clampLen(snprintf(buf, cap, "@@CLOUD_BEGIN format=%s points=%u scan=%u\n",
                               formatName(fmt_), (unsigned)pc_->size(), (unsigned)meta_.scanId),
                      cap);
    case Phase::Header: {
      const size_t n = headerLine(idx_, buf, cap);
      if (n > 0) {
        idx_++;
        return n;
      }
      phase_ = Phase::Data;
      idx_ = 0;
      return nextLine(buf, cap);
    }
    case Phase::Data:
      if (idx_ < pc_->size()) return dataLine(idx_++, buf, cap);
      phase_ = Phase::End;
      return nextLine(buf, cap);
    case Phase::End:
      phase_ = Phase::Idle;
      return clampLen(snprintf(buf, cap, "@@CLOUD_END format=%s points=%u\n", formatName(fmt_),
                               (unsigned)pc_->size()),
                      cap);
  }
  return 0;
}

}  // namespace lidar
