#pragma once
#include <stddef.h>
#include <stdint.h>

#include "core/Types.h"

namespace lidar {

// Machine readable lines for the live GUI (tools/lidar_live.html). They are plain text on the USB
// serial port, one line each, so a normal serial monitor still shows them.
//   @P,t_ms,x,y,z,sensor,range_mm,signal_mcps,ambient_mcps,step,az_deg,el_deg      (12 fields)
//   @S,<status ...>                                                                   (37 fields)
constexpr int kPointLineFields = 12;
constexpr int kStatusLineFields = 37;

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
};

// Both return the line length including '\n', or 0 if it did not fit.
size_t formatPointLine(const ScanPoint& p, char* buf, size_t cap);
size_t formatStatusLine(const StatusSnapshot& s, char* buf, size_t cap);

}  // namespace lidar
