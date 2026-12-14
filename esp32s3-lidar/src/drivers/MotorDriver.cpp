#include "drivers/MotorDriver.h"

namespace drivers {

bool MotorDriver::begin(int pin, int channel, uint32_t freqHz, uint8_t bits) {
  return pwm_.begin(pin, channel, freqHz, bits);  // starts at 0 % (motor off)
}

void MotorDriver::setDuty(float duty) {
  if (duty < 0.f) duty = 0.f;
  if (duty > 1.f) duty = 1.f;
  duty_ = duty;
  pwm_.write((uint32_t)(duty * (float)pwm_.maxDuty() + 0.5f));
}

}  // namespace drivers
