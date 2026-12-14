#pragma once
// Unit quaternion helpers (hardware independent, host-tested).
// Convention: q rotates a vector from the BODY (vehicle) frame into the ROOM frame:
//   v_room = q * v_body * conj(q).  Body: X forward, Y left, Z up.  Room: Z up (gravity), yaw set by "imu zero".
#include <math.h>

#include "core/Types.h"

namespace lidar {

constexpr float kDegToRad = 0.017453292519943295f;
constexpr float kRadToDeg = 57.29577951308232f;

struct Quat {
  float w = 1.f, x = 0.f, y = 0.f, z = 0.f;
};

inline Quat qmul(const Quat& a, const Quat& b) {
  return {a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z, a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
          a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x, a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w};
}

inline Quat qconj(const Quat& q) { return {q.w, -q.x, -q.y, -q.z}; }

inline Quat qnormalize(const Quat& q) {
  const float n = sqrtf(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
  if (!(n > 1e-9f)) return Quat{};
  const float k = 1.f / n;
  return {q.w * k, q.x * k, q.y * k, q.z * k};
}

inline Quat qaxis(float ax, float ay, float az, float angleRad) {
  const float h = 0.5f * angleRad, s = sinf(h);
  return {cosf(h), ax * s, ay * s, az * s};
}

// v' = q v q*
inline Vec3 qrotate(const Quat& q, const Vec3& v) {
  // t = 2 * cross(q.xyz, v);  v' = v + w*t + cross(q.xyz, t)
  const float tx = 2.f * (q.y * v.z - q.z * v.y);
  const float ty = 2.f * (q.z * v.x - q.x * v.z);
  const float tz = 2.f * (q.x * v.y - q.y * v.x);
  return {v.x + q.w * tx + (q.y * tz - q.z * ty), v.y + q.w * ty + (q.z * tx - q.x * tz),
          v.z + q.w * tz + (q.x * ty - q.y * tx)};
}

// Normalised linear interpolation along the shorter arc (error is negligible for the few degrees
// between two IMU samples).
inline Quat qnlerp(const Quat& a, const Quat& b, float t) {
  const float d = a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z;
  const float s = d < 0.f ? -1.f : 1.f;
  return qnormalize({a.w + t * (s * b.w - a.w), a.x + t * (s * b.x - a.x), a.y + t * (s * b.y - a.y),
                     a.z + t * (s * b.z - a.z)});
}

// Display angles: roll about X (+left side up), pitch (+nose up), yaw about Z (+counter-clockwise from above).
inline void qToEulerDeg(const Quat& q, float* rollDeg, float* pitchDeg, float* yawDeg) {
  float s = 2.f * (q.x * q.z - q.w * q.y);  // z component of the rotated body X axis
  s = s > 1.f ? 1.f : (s < -1.f ? -1.f : s);
  if (rollDeg) *rollDeg = atan2f(2.f * (q.y * q.z + q.w * q.x), 1.f - 2.f * (q.x * q.x + q.y * q.y)) * kRadToDeg;
  if (pitchDeg) *pitchDeg = asinf(s) * kRadToDeg;
  if (yawDeg) *yawDeg = atan2f(2.f * (q.x * q.y + q.w * q.z), 1.f - 2.f * (q.y * q.y + q.z * q.z)) * kRadToDeg;
}

// Time-stamped orientation lookup used by the scan engine.
class IAttitudeSource {
 public:
  virtual ~IAttitudeSource() = default;
  // Orientation at time tUs (esp_timer microseconds); false if it cannot be given.
  virtual bool attitudeAt(int64_t tUs, Quat& out) const = 0;
};

}  // namespace lidar
