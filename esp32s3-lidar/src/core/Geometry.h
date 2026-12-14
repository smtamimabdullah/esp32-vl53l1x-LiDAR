#pragma once
#include "Types.h"

namespace lidar {

enum class ElevationModel : uint8_t { PerSensor = 0, HeadTilt = 1 };

struct GeometryParams {
  Vec3 axisPos;                       // rotor axis / head pivot in the vehicle frame (m)
  float radialM[2] = {0.f, 0.f};      // axis -> sensor window distance (m)
  float zM[2] = {0.f, 0.f};           // sensor height relative to the pivot (m)
  float rangeBiasMm[2] = {0.f, 0.f};  // per-sensor range calibration
  float mountAzDeg[2] = {0.f, 180.f}; // sensor azimuth relative to the rotor reference
  float mountElDeg[2] = {0.f, 0.f};   // fixed mounting pitch of each sensor (+ = up), added to the servo elevation
  float reedAzDeg = 0.f;              // azimuth of mount-0 when a magnet is at the reed (parity 0)
  int pulsesPerRev = 1;               // magnets on the rotor: 1 = unique heading, 2 = phase only modulo 180 deg
  int rotDir = +1;                    // +1: azimuth increases with rotation
  ElevationModel model = ElevationModel::PerSensor;
  float fovDeg = 27.f;
};

struct Ray {
  Vec3 origin;   // sensor window, vehicle frame (m)
  Vec3 dir;      // unit vector of the FoV centre
  float azDeg = 0.f;  // atan2(dir.y, dir.x) in [0,360)
  float elDeg = 0.f;  // asin(dir.z)
};

float wrap360(float deg);

// axisDeg: PerSensor -> {elevation A, elevation B}; HeadTilt -> {pitch (+nose up), roll (+left up)}.
Ray makeRay(const GeometryParams& g, int sensor, float rotorAzDeg, const float axisDeg[2]);
Vec3 pointAlongRay(const Ray& r, float rangeM);

}  // namespace lidar
