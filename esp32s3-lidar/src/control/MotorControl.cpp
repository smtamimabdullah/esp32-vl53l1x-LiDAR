#include "MotorControl.h"

namespace lidar {

namespace {
float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
}  // namespace

MotorControl::MotorControl(const MotorParams& p, float targetRpm) : p_(p), target_(targetRpm) {
  target_ = clampf(target_, p_.minRpm, p_.maxRpm);
}

void MotorControl::setTarget(float rpm) { target_ = clampf(rpm, p_.minRpm, p_.maxRpm); }

float MotorControl::ff() const { return clampf(target_ * p_.ffDutyPerRpm, p_.minRunDuty, p_.maxDuty); }

void MotorControl::enable(bool on, int64_t now) {
  integ_ = 0.f;
  atMaxSince_ = 0;
  if (on) {
    state_ = State::Kick;
    duty_ = clampf(p_.kickDuty, 0.f, p_.maxDuty);
    t0_ = now;
  } else {
    state_ = State::Off;
    duty_ = 0.f;
  }
}

void MotorControl::tick(int64_t now, bool rpmValid, float rpm, bool newSample) {
  switch (state_) {
    case State::Off:
    case State::Fault:
      duty_ = 0.f;
      break;

    case State::Kick:
      if (now - t0_ >= (int64_t)p_.kickMs * 1000) {
        state_ = State::Spinup;
        duty_ = ff();
        tSpin_ = tBump_ = now;
        atMaxSince_ = 0;
      }
      break;

    case State::Spinup:
      if (rpmValid) {
        state_ = State::Run;
        integ_ = clampf(duty_ - ff(), -p_.integralLimit, p_.integralLimit);  // bumpless transfer
        lastPi_ = now;
      } else if (now - tSpin_ >= (int64_t)p_.noPulseTimeoutMs * 1000 &&
                 now - tBump_ >= (int64_t)p_.searchStepMs * 1000) {
        tBump_ = now;
        duty_ += p_.searchStep;
        if (duty_ >= p_.maxDuty) {
          duty_ = p_.maxDuty;
          if (atMaxSince_ == 0) {
            atMaxSince_ = now;
          } else if (now - atMaxSince_ >= (int64_t)p_.stallMs * 1000) {
            state_ = State::Fault;  // wiring / MOSFET / jammed rotor / reed not seen
            duty_ = 0.f;
          }
        }
      }
      break;

    case State::Run:
      if (!rpmValid) {  // pulses stopped: hold the duty, go back to the search logic
        state_ = State::Spinup;
        tSpin_ = tBump_ = now;
        atMaxSince_ = 0;
        break;
      }
      if (newSample) {
        float dt = (float)(now - lastPi_) * 1e-6f;
        lastPi_ = now;
        dt = clampf(dt, 0.02f, 1.0f);
        const float err = target_ - rpm;
        const float newInteg = clampf(integ_ + p_.ki * err * dt, -p_.integralLimit, p_.integralLimit);
        const float u = ff() + p_.kp * err + newInteg;
        const float uc = clampf(u, p_.minRunDuty, p_.maxDuty);
        const bool pushing = (u > uc && err > 0.f) || (u < uc && err < 0.f);
        if (!pushing) integ_ = newInteg;  // conditional integration = anti-windup
        duty_ = uc;
      }
      break;
  }
}

const char* MotorControl::stateName(State s) {
  switch (s) {
    case State::Off: return "OFF";
    case State::Kick: return "KICK";
    case State::Spinup: return "SPINUP";
    case State::Run: return "RUN";
    case State::Fault: return "FAULT";
  }
  return "?";
}

}  // namespace lidar
