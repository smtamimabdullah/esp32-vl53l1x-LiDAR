#include "drivers/ServoActuator.h"

#include <math.h>

namespace drivers {

void ServoActuator::begin(float e0, float e1) {
  cur_[0] = tgt_[0] = e0;
  cur_[1] = tgt_[1] = e1;
  if (c_.enabled) {
    for (int i = 0; i < 2; ++i) {
      pwm_[i].begin(c_.pin[i], c_.channel[i], c_.freqHz, c_.bits);
      write(i);
    }
  }
}

void ServoActuator::setElevation(int axis, float deg) { tgt_[axis & 1] = deg; }

void ServoActuator::write(int i) {
  if (!c_.enabled) return;
  float servoDeg = c_.centerDeg[i] + (float)c_.dir[i] * cur_[i];
  if (servoDeg < 0.f) servoDeg = 0.f;
  if (servoDeg > 180.f) servoDeg = 180.f;
  const float us = (float)c_.minUs + (float)(c_.maxUs - c_.minUs) * servoDeg / 180.f;
  // duty = pulse / period * 2^bits
  const float duty = us * 1e-6f * (float)c_.freqHz * (float)pwm_[i].maxDuty();
  pwm_[i].write((uint32_t)(duty + 0.5f));
}

void ServoActuator::update(int64_t now) {
  if (!started_) {
    last_ = now;
    started_ = true;
  }
  const float maxStep = c_.slewDps * (float)(now - last_) * 1e-6f;
  last_ = now;
  for (int i = 0; i < 2; ++i) {
    const float e = tgt_[i] - cur_[i];
    if (e == 0.f) continue;
    cur_[i] = (fabsf(e) <= maxStep || c_.slewDps <= 0.f) ? tgt_[i] : cur_[i] + (e > 0.f ? maxStep : -maxStep);
    write(i);
  }
}

}  // namespace drivers
