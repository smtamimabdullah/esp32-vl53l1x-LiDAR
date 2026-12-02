#pragma once
#include <stdint.h>

namespace lidar {

struct MotorParams {
  float kp = 0.002f;            // duty per RPM of error
  float ki = 0.003f;            // duty per (RPM * s)
  float ffDutyPerRpm = 0.005f;  // feed-forward: duty = target * ffDutyPerRpm
  float integralLimit = 0.4f;
  float minRunDuty = 0.15f;
  float maxDuty = 1.0f;
  float kickDuty = 0.9f;
  uint32_t kickMs = 120;
  uint32_t noPulseTimeoutMs = 1500;
  uint32_t searchStepMs = 500;
  float searchStep = 0.05f;
  uint32_t stallMs = 3000;
  float minRpm = 20.f;
  float maxRpm = 250.f;
};

// Speed supervisor: start kick -> open-loop feed-forward (raising duty until pulses show up)
// -> PI loop evaluated once per new reed interval. Output is a duty fraction 0..1.
class MotorControl {
 public:
  enum class State : uint8_t { Off, Kick, Spinup, Run, Fault };

  MotorControl(const MotorParams& p, float targetRpm);

  void setTarget(float rpm);
  float target() const { return target_; }
  void enable(bool on, int64_t nowUs);
  // rpm: filtered RPM from the rotor tracker; newSample: true when a fresh interval arrived.
  void tick(int64_t nowUs, bool rpmValid, float rpm, bool newSample);

  float duty() const { return duty_; }
  State state() const { return state_; }
  static const char* stateName(State s);

 private:
  float ff() const;

  MotorParams p_;
  State state_ = State::Off;
  float target_;
  float duty_ = 0.f;
  float integ_ = 0.f;
  int64_t t0_ = 0, tSpin_ = 0, tBump_ = 0, atMaxSince_ = 0, lastPi_ = 0;
};

}  // namespace lidar
