#include "io/TextStream.h"

#include <stdio.h>

namespace lidar {

size_t formatPointLine(const ScanPoint& p, char* buf, size_t cap) {
  const int n = snprintf(buf, cap, "@P,%ld,%.3f,%.3f,%.3f,%u,%u,%.2f,%.2f,%u,%.1f,%.1f,%u\n", (long)(p.tUs / 1000),
                         (double)p.x, (double)p.y, (double)p.z, (unsigned)p.sensor, (unsigned)p.rangeMm,
                         (double)p.signalMcps, (double)p.ambientMcps, (unsigned)p.step, (double)p.azDeg,
                         (double)p.elDeg, (unsigned)p.inScan);
  return (n > 0 && (size_t)n < cap) ? (size_t)n : 0;
}

size_t formatStatusLine(const StatusSnapshot& s, char* buf, size_t cap) {
  size_t n = 0;
  int w = snprintf(buf, cap, "@S,%.2f,%.2f,%.2f,%.1f,%lu,%lu,%d,%s,%d,%d,%s,%d,%d,%lu,%lu,%lu,%lu,%lu",
                   (double)s.tS, (double)s.rpm, (double)s.targetRpm, (double)s.dutyPct, (unsigned long)s.pulses,
                   (unsigned long)s.revs, s.locked ? 1 : 0, s.motorState, s.manual ? 1 : 0, s.flip ? 1 : 0,
                   s.scanState, s.step, s.nSteps, (unsigned long)s.cloudPts, (unsigned long)s.cloudCap,
                   (unsigned long)s.cloudValid, (unsigned long)s.reedIsr, (unsigned long)s.loopMaxUs);
  if (w < 0 || (size_t)w >= cap) return 0;
  n = (size_t)w;
  for (int i = 0; i < 2; ++i) {
    const TofSnapshot& t = s.tof[i];
    char az[16], el[16];
    if (t.hasAngle) {
      snprintf(az, sizeof az, "%.1f", (double)t.azDeg);
      snprintf(el, sizeof el, "%.1f", (double)t.elDeg);
    } else {
      snprintf(az, sizeof az, "-");
      snprintf(el, sizeof el, "-");
    }
    w = snprintf(buf + n, cap - n, ",%d,%u,%u,%.2f,%.2f,%s,%s,%lu,%lu", t.online ? 1 : 0, (unsigned)t.rangeMm,
                 (unsigned)t.status, (double)t.signalMcps, (double)t.ambientMcps, az, el, (unsigned long)t.samples,
                 (unsigned long)t.valid);
    if (w < 0 || (size_t)w >= cap - n) return 0;
    n += (size_t)w;
  }
  w = snprintf(buf + n, cap - n, ",%d,%lu,%lu,%lu,%lu,%.2f,%lu,%lu,%d,%.1f,%.1f", s.tofMode,
               (unsigned long)s.budgetMs, (unsigned long)s.periodMs, (unsigned long)s.dwellRevs,
               (unsigned long)s.settleMs, (double)s.minSignalMcps, (unsigned long)s.minRangeMm,
               (unsigned long)s.maxRangeMm, s.sweepLoop ? 1 : 0, (double)s.axisDeg[0], (double)s.axisDeg[1]);
  if (w < 0 || (size_t)w >= cap - n) return 0;
  n += (size_t)w;
  w = snprintf(buf + n, cap - n, ",%d,%d,%d,%.4f,%.4f,%.4f,%.4f,%.1f,%.1f,%.1f,%.0f", s.imuOnline ? 1 : 0, s.imuCal,
               s.frameRoom ? 1 : 0, (double)s.q[0], (double)s.q[1], (double)s.q[2], (double)s.q[3],
               (double)s.rollDeg, (double)s.pitchDeg, (double)s.yawDeg, (double)s.imuHz);
  if (w < 0 || (size_t)w >= cap - n) return 0;
  n += (size_t)w;
  if (n + 2 > cap) return 0;
  buf[n++] = '\n';
  buf[n] = 0;
  return n;
}

}  // namespace lidar
