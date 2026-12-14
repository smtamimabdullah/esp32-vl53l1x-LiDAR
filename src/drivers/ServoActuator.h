#pragma once
#include <stdint.h>

#include "hal/Pwm.h"
#include "scan/IElevationActuator.h"

namespace drivers {

struct ServoConfig {
  int pin[2];
  int channel[2];
  uint32_t freqHz;
  uint8_t bits;
  uint16_t minUs, maxUs;     // pulse width for 0 and 180 deg
  float centerDeg[2];        // servo angle that corresponds to 0 deg elevation
  int dir[2];                // +1 / -1
  float slewDps;             // firmware slew limit
  bool enabled;              // false: no PWM output, elevation is only tracked
};

// Two hobby servos as an IElevationActuator. The commanded angle is slew-limited in firmware,
// so the controller knows when the move is finished (atTarget) without sensors; the extra
// mechanical settling time is added by ElevationScanner.
class ServoActuator : public lidar::IElevationActuator {
 public:
  explicit ServoActuator(const ServoConfig& c) : c_(c) {}

  void begin(float initialElevDeg0, float initialElevDeg1);
  void setElevation(int axis, float deg) override;
  void update(int64_t nowUs) override;
  bool atTarget() const override { return cur_[0] == tgt_[0] && cur_[1] == tgt_[1]; }
  float elevation(int axis) const override { return cur_[axis & 1]; }

 private:
  void write(int axis);

  ServoConfig c_;
  hal::PwmChannel pwm_[2];
  float cur_[2] = {0.f, 0.f}, tgt_[2] = {0.f, 0.f};  // elevation degrees
  int64_t last_ = 0;
  bool started_ = false;
};

}  // namespace drivers
