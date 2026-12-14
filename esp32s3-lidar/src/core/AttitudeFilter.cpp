#include "core/AttitudeFilter.h"

namespace lidar {

bool AttitudeFilter::initFromAccel(float ax, float ay, float az) {
  const float n = sqrtf(ax * ax + ay * ay + az * az);
  if (!(n > 0.5f && n < 1.8f)) return false;
  const float nx = ax / n, ny = ay / n, nz = az / n;  // up direction in the body frame
  const float pitch = asinf(nx > 1.f ? 1.f : (nx < -1.f ? -1.f : nx));  // nose up
  const float roll = atan2f(ny, nz);                                    // left side up
  q_ = qnormalize(qmul(qaxis(0.f, 1.f, 0.f, -pitch), qaxis(1.f, 0.f, 0.f, roll)));
  ix_ = iy_ = iz_ = 0.f;
  init_ = true;
  return true;
}

void AttitudeFilter::update(float dt, float gx, float gy, float gz, float ax, float ay, float az) {
  if (!init_) {
    initFromAccel(ax, ay, az);
    return;
  }
  const float n = sqrtf(ax * ax + ay * ay + az * az);
  accNorm_ = n;
  accUsed_ = false;
  float ex = 0.f, ey = 0.f, ez = 0.f;
  const float dev = n > 1.f ? n - 1.f : 1.f - n;
  if (n > 1e-3f && dev <= p_.accelGate) {
    accUsed_ = true;
    const float nx = ax / n, ny = ay / n, nz = az / n;
    // up direction predicted by the quaternion, in the body frame (third row of R)
    const float vx = 2.f * (q_.x * q_.z - q_.w * q_.y);
    const float vy = 2.f * (q_.y * q_.z + q_.w * q_.x);
    const float vz = 1.f - 2.f * (q_.x * q_.x + q_.y * q_.y);
    ex = ny * vz - nz * vy;  // measured x predicted
    ey = nz * vx - nx * vz;
    ez = nx * vy - ny * vx;
    ix_ += p_.ki * ex * dt;
    iy_ += p_.ki * ey * dt;
    iz_ += p_.ki * ez * dt;
    const float L = p_.integralLimit;
    ix_ = ix_ > L ? L : (ix_ < -L ? -L : ix_);
    iy_ = iy_ > L ? L : (iy_ < -L ? -L : iy_);
    iz_ = iz_ > L ? L : (iz_ < -L ? -L : iz_);
  }
  const float wx = gx + p_.kp * ex + ix_;
  const float wy = gy + p_.kp * ey + iy_;
  const float wz = gz + p_.kp * ez + iz_;
  // q' = q + 0.5 * q (x) (0, w) * dt
  const Quat d = qmul(q_, Quat{0.f, wx, wy, wz});
  q_ = qnormalize({q_.w + 0.5f * dt * d.w, q_.x + 0.5f * dt * d.x, q_.y + 0.5f * dt * d.y, q_.z + 0.5f * dt * d.z});
}

void AttitudeFilter::zeroYaw() {
  float yaw;
  qToEulerDeg(q_, nullptr, nullptr, &yaw);
  yawZero_ = qaxis(0.f, 0.f, 1.f, -yaw * kDegToRad);
}

void AttitudeBuffer::push(int64_t t, const Quat& q) {
  if (n_ < kCap) {
    buf_[(head_ + n_) % kCap] = {t, q};
    n_++;
  } else {
    buf_[head_] = {t, q};
    head_ = (head_ + 1) % kCap;
  }
}

bool AttitudeBuffer::attitudeAt(int64_t t, Quat& out) const {
  if (n_ == 0) return false;
  const E& oldest = at(0);
  const E& newest = at(n_ - 1);
  if (t < oldest.t) return false;
  if (t >= newest.t) {
    if (t - newest.t > holdUs_) return false;
    out = newest.q;
    return true;
  }
  for (int i = n_ - 1; i > 0; --i) {  // newest to oldest: the target is almost always recent
    const E& b = at(i);
    const E& a = at(i - 1);
    if (t >= a.t) {
      const int64_t span = b.t - a.t;
      out = span > 0 ? qnlerp(a.q, b.q, (float)(t - a.t) / (float)span) : b.q;
      return true;
    }
  }
  return false;
}

}  // namespace lidar
