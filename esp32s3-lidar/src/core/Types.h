#pragma once
#include <stddef.h>
#include <stdint.h>

namespace lidar {

struct Vec3 {
  float x = 0.f, y = 0.f, z = 0.f;
};

// One VL53L1X measurement as delivered by the driver (hardware independent).
struct TofSample {
  int64_t tReadyUs = 0;   // data-ready detected (esp_timer, microseconds since boot)
  int64_t tMidUs = 0;     // estimated middle of the integration window
  uint16_t rangeMm = 0;
  uint8_t status = 255;   // VL53L1X range status, 0 = RangeValid
  float signalMcps = 0.f; // peak signal rate (Mcps)
  float ambientMcps = 0.f;
  uint8_t sensor = 0;     // 0 = A, 1 = B
  uint8_t zone = 0;       // 0 = ROI zone A (default), 1 = zone B (only when two-zone alternation is on)
  bool valid = false;     // status == RangeValid
};

// One point of the vehicle-relative cloud (X forward, Y left, Z up, metres).
// The 27 deg FoV makes every point a broad observation region, see azSpanDeg.
struct ScanPoint {
  int64_t tUs;            // measurement mid-time
  float x, y, z;          // m, centre of the FoV
  float azDeg, elDeg;     // direction of the FoV centre, vehicle frame
  float azSpanDeg;        // total azimuth extent: FoV + rotation during the integration window
  float signalMcps, ambientMcps;
  uint16_t rangeMm;
  uint8_t sensor;         // 0 = A, 1 = B
  uint8_t status;         // VL53L1X range status
  uint8_t valid;          // 1 = usable measurement
  uint8_t step;           // elevation step index inside the sweep
  uint8_t inScan = 0;     // 1 = this point is also stored in the scan cloud (sweep running)
};

}  // namespace lidar
