#include "Geometry.h"

#include <math.h>

namespace lidar {

namespace {
constexpr float kDeg2Rad = 0.017453292519943295f;
constexpr float kRad2Deg = 57.29577951308232f;

// Head orientation = Ry(-pitch) * Rx(roll):  roll about +X first, then pitch (nose-up positive).
Vec3 tilt(const Vec3& v, float pitchRad, float rollRad) {
  const float cr = cosf(rollRad), sr = sinf(rollRad);
  const float y1 = v.y * cr - v.z * sr;
  const float z1 = v.y * sr + v.z * cr;
  const float cp = cosf(pitchRad), sp = sinf(pitchRad);
  Vec3 o;
  o.x = v.x * cp - z1 * sp;
  o.y = y1;
  o.z = v.x * sp + z1 * cp;
  return o;
}
}  // namespace

float wrap360(float deg) {
  deg = fmodf(deg, 360.f);
  if (deg < 0.f) deg += 360.f;
  return deg >= 360.f ? 0.f : deg;
}

Ray makeRay(const GeometryParams& g, int s, float rotorAzDeg, const float axisDeg[2]) {
  const float az = rotorAzDeg * kDeg2Rad;
  // fixed mounting pitch always applies; the servo adds to it per sensor (PerSensor) or tilts the whole head (HeadTilt)
  const float el = ((g.model == ElevationModel::PerSensor ? axisDeg[s] : 0.f) + g.mountElDeg[s]) * kDeg2Rad;
  Vec3 d{cosf(el) * cosf(az), cosf(el) * sinf(az), sinf(el)};
  Vec3 o{g.radialM[s] * cosf(az), g.radialM[s] * sinf(az), g.zM[s]};
  if (g.model == ElevationModel::HeadTilt) {
    d = tilt(d, axisDeg[0] * kDeg2Rad, axisDeg[1] * kDeg2Rad);
    o = tilt(o, axisDeg[0] * kDeg2Rad, axisDeg[1] * kDeg2Rad);
  }
  Ray r;
  r.origin = Vec3{o.x + g.axisPos.x, o.y + g.axisPos.y, o.z + g.axisPos.z};
  r.dir = d;
  r.azDeg = wrap360(atan2f(d.y, d.x) * kRad2Deg);
  const float dz = d.z > 1.f ? 1.f : (d.z < -1.f ? -1.f : d.z);
  r.elDeg = asinf(dz) * kRad2Deg;
  return r;
}

Vec3 pointAlongRay(const Ray& r, float rangeM) {
  return Vec3{r.origin.x + r.dir.x * rangeM, r.origin.y + r.dir.y * rangeM,
              r.origin.z + r.dir.z * rangeM};
}

}  // namespace lidar
