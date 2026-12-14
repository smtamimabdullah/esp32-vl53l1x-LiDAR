#pragma once
#include <stddef.h>
#include <stdint.h>

#include "core/Types.h"

namespace lidar {

// Machine readable lines for the live GUI (tools/lidar_live.html). They are plain text on the USB
// serial port, one line each, so a normal serial monitor still shows them.
//   @P,t_ms,x,y,z,sensor,range_mm,signal_mcps,ambient_mcps,step,az_deg,el_deg,in_scan      (13 fields)
//   @S,<status ...>                                                                   (59 fields)
//     0 @S  1 t_s  2 rpm  3 target  4 duty%  5 pulses  6 revs  7 lock  8 motor  9 manual  10 flip  11 scan
//     12 step  13 nSteps  14 cloud  15 cap  16 cloudValid  17 reedIsr  18 loopMaxUs
//     19..27 sensor A: online range status signal ambient az el samples valid     28..36 sensor B: same
//     37 tofMode(0 short,1 medium,2 long)  38 budget_ms  39 period_ms  40 dwell_revs  41 settle_ms  42 minSignal
//     43 minRange_mm  44 maxRange_mm  45 sweepLoop  46 axisA_deg  47 axisB_deg
//     48 imuOnline  49 imuCal(0 never,1 running,2 ok,3 failed)  50 frameRoom  51..54 quaternion w x y z (body->room)
//     55 roll_deg  56 pitch_deg  57 yaw_deg  58 imu_hz
constexpr int kPointLineFields = 13;
constexpr int kStatusLineFields = 59;

struct TofSnapshot {
  bool online = false;
  uint16_t rangeMm = 0;
  uint8_t status = 255;
  float signalMcps = 0.f, ambientMcps = 0.f;
  bool hasAngle = false;
  float azDeg = 0.f, elDeg = 0.f;
  uint32_t samples = 0, valid = 0;
};

struct StatusSnapshot {
  float tS = 0.f, rpm = 0.f, targetRpm = 0.f, dutyPct = 0.f;
  uint32_t pulses = 0, revs = 0;
  bool locked = false, manual = false, flip = false;
  const char* motorState = "OFF";
  const char* scanState = "idle";
  int step = -1, nSteps = 0;
  uint32_t cloudPts = 0, cloudCap = 0, cloudValid = 0, reedIsr = 0, loopMaxUs = 0;
  TofSnapshot tof[2];
  // runtime configuration
  int tofMode = 1;
  uint32_t budgetMs = 33, periodMs = 33, dwellRevs = 2, settleMs = 200;
  float minSignalMcps = 0.f;
  uint32_t minRangeMm = 40, maxRangeMm = 3600;
  bool sweepLoop = false;
  float axisDeg[2] = {0.f, 0.f};
  // MPU6050 attitude of the base
  bool imuOnline = false;
  int imuCal = 0;
  bool frameRoom = false;
  float q[4] = {1.f, 0.f, 0.f, 0.f};
  float rollDeg = 0.f, pitchDeg = 0.f, yawDeg = 0.f, imuHz = 0.f;
};

// Both return the line length including '\n', or 0 if it did not fit.
size_t formatPointLine(const ScanPoint& p, char* buf, size_t cap);
size_t formatStatusLine(const StatusSnapshot& s, char* buf, size_t cap);

}  // namespace lidar
