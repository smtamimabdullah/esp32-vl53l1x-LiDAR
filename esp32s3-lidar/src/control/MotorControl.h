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
  uint32_t settleMs = 3000;      // after start: duty held open loop, speed not trusted, PI frozen
  float ffLearnGain = 0.15f;     // feed-forward (duty per RPM) follows duty / rpm while near the target
  float ffLearnBand = 0.08f;     // ... within +-8 % of the target
  uint32_t noPulseTimeoutMs = 1500;
  uint32_t searchStepMs = 500;
  float searchStep = 0.05f;
  uint32_t stallMs = 3000;
  float minRpm = 20.f;
  float maxRpm = 350.f;
};

// Speed supervisor: start kick -> SETTLE (open-loop feed-forward for settleMs, the RPM of a spinning-up
// rotor is not trusted) -> PI loop evaluated once per new reed interval (one per revolution with one
// magnet). If no pulses show up the duty is raised stepwise (SPINUP search) until a fault.
// The feed-forward is duty = target * dutyPerRpm, where dutyPerRpm is learned (resume() / run-time).
// Output is a duty fraction 0..1.
class MotorControl {
 public:
  enum class State : uint8_t { Off, Kick, Settle, Spinup, Run, Fault };

  MotorControl(const MotorParams& p, float targetRpm);

  void setTarget(float rpm);
  float target() const { return target_; }
  void enable(bool on, int64_t nowUs);
  // rpm: filtered RPM from the rotor tracker; newSample: true when a fresh interval arrived.
  void tick(int64_t nowUs, bool rpmValid, float rpm, bool newSample);

  // Leave manual PWM: continue from the CURRENT duty (it becomes the feed-forward at the measured RPM), no kick, no settle.
  void resume(float duty, bool rpmValid, float rpm, int64_t nowUs);
  bool settling() const { return state_ == State::Settle; }
  float dutyPerRpm() const { return dutyPerRpm_; }

  float duty() const { return duty_; }
  State state() const { return state_; }
  static const char* stateName(State s);

 private:
  float ff() const;
  float dutyPerRpm_;

  MotorParams p_;
  State state_ = State::Off;
  float target_;
  float duty_ = 0.f;
  float integ_ = 0.f;
  int64_t t0_ = 0, tSettle_ = 0, tSpin_ = 0, tBump_ = 0, atMaxSince_ = 0, lastPi_ = 0;
};

}  // namespace lidar
