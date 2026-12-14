#pragma once
#include "core/Quat.h"

namespace lidar {

struct AttitudeParams {
  float kp = 2.0f;           // Mahony proportional gain (1/s): how fast gravity corrects roll/pitch
  float ki = 0.02f;          // integral gain: absorbs the remaining gyro bias
  float accelGate = 0.25f;   // ignore the accelerometer when | |a| - 1 g | exceeds this (hand acceleration)
  float integralLimit = 0.5f;  // rad/s
};

// Mahony complementary filter. Inputs are already in the BODY frame (X fwd, Y left, Z up):
// gyro in rad/s, accelerometer in g (specific force: +1 g along the up direction when at rest).
// Roll and pitch are held by gravity; yaw is the plain gyro integral and WILL drift (no magnetometer).
class AttitudeFilter {
 public:
  explicit AttitudeFilter(const AttitudeParams& p = AttitudeParams()) : p_(p) {}

  // Start from the gravity direction (yaw = 0). Returns false if the vector is unusable.
  bool initFromAccel(float ax, float ay, float az);
  void update(float dtS, float gx, float gy, float gz, float ax, float ay, float az);

  bool initialised() const { return init_; }
  Quat raw() const { return q_; }
  Quat output() const { return qmul(yawZero_, q_); }  // yaw reference applied
  void zeroYaw();                                       // current heading becomes 0 deg
  void resetYawZero() { yawZero_ = Quat{}; }
  float lastAccelNorm() const { return accNorm_; }
  bool lastAccelUsed() const { return accUsed_; }

 private:
  AttitudeParams p_;
  Quat q_;
  Quat yawZero_;
  float ix_ = 0.f, iy_ = 0.f, iz_ = 0.f;
  float accNorm_ = 1.f;
  bool accUsed_ = false;
  bool init_ = false;
};

// Averages gyro and accelerometer while the device is still. Fails when the gyro moved too much, so a
// bad bias is never accepted.
class GyroBiasCal {
 public:
  void begin(int samples, float maxRangeDps) {
    target_ = samples; maxRange_ = maxRangeDps; n_ = 0; state_ = 1;
    for (int i = 0; i < 3; ++i) { sumG_[i] = sumA_[i] = 0.f; lo_[i] = 1e9f; hi_[i] = -1e9f; }
  }
  // gyro in dps (body frame), accel in g. Returns true on the sample that finishes the run.
  bool add(const float g[3], const float a[3]) {
    if (state_ != 1) return false;
    for (int i = 0; i < 3; ++i) {
      sumG_[i] += g[i]; sumA_[i] += a[i];
      lo_[i] = g[i] < lo_[i] ? g[i] : lo_[i];
      hi_[i] = g[i] > hi_[i] ? g[i] : hi_[i];
    }
    if (++n_ < target_) return false;
    bool still = true;
    for (int i = 0; i < 3; ++i) still = still && (hi_[i] - lo_[i]) <= maxRange_;
    for (int i = 0; i < 3; ++i) { bias_[i] = sumG_[i] / (float)n_; acc_[i] = sumA_[i] / (float)n_; }
    state_ = still ? 2 : 3;
    return true;
  }
  int state() const { return state_; }  // 0 never run, 1 running, 2 ok, 3 failed (moved)
  const float* biasDps() const { return bias_; }
  const float* accelMean() const { return acc_; }

 private:
  int target_ = 0, n_ = 0, state_ = 0;
  float maxRange_ = 2.f;
  float sumG_[3] = {}, sumA_[3] = {}, lo_[3] = {}, hi_[3] = {}, bias_[3] = {}, acc_[3] = {};
};

// Fixed-size history so a ToF sample can be placed with the orientation at its own mid-integration time.
class AttitudeBuffer : public IAttitudeSource {
 public:
  static constexpr int kCap = 128;  // 640 ms at 200 Hz
  void clear() { n_ = 0; head_ = 0; }
  void push(int64_t tUs, const Quat& q);
  bool attitudeAt(int64_t tUs, Quat& out) const override;
  void setHoldUs(int64_t us) { holdUs_ = us; }
  int size() const { return n_; }
  int64_t newestUs() const { return n_ ? at(n_ - 1).t : 0; }

 private:
  struct E {
    int64_t t;
    Quat q;
  };
  const E& at(int i) const { return buf_[(head_ + i) % kCap]; }  // 0 = oldest
  E buf_[kCap];
  int n_ = 0, head_ = 0;
  int64_t holdUs_ = 40000;  // newest sample may stand in for up to this long
};

}  // namespace lidar
