#pragma once
#include <stdint.h>

#include "hal/Pwm.h"

namespace drivers {

// N20 motor behind a low-side MOSFET: PWM duty 0..1 on the gate driver input.
class MotorDriver {
 public:
  bool begin(int pin, int channel, uint32_t freqHz, uint8_t bits);
  void setDuty(float duty);  // 0..1, clamped
  float duty() const { return duty_; }

 private:
  hal::PwmChannel pwm_;
  float duty_ = 0.f;
};

}  // namespace drivers
