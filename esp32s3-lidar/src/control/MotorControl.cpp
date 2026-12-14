#include "MotorControl.h"

#include <math.h>

namespace lidar {

namespace {
float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
}  // namespace

MotorControl::MotorControl(const MotorParams& p, float targetRpm) : dutyPerRpm_(p.ffDutyPerRpm), p_(p), target_(targetRpm) {
  target_ = clampf(target_, p_.minRpm, p_.maxRpm);
}

void MotorControl::setTarget(float rpm) { target_ = clampf(rpm, p_.minRpm, p_.maxRpm); }

float MotorControl::ff() const { return clampf(target_ * dutyPerRpm_, p_.minRunDuty, p_.maxDuty); }

void MotorControl::resume(float duty, bool rpmValid, float rpm, int64_t now) {
  duty_ = clampf(duty, 0.f, p_.maxDuty);
  if (rpmValid && rpm >= 5.f) dutyPerRpm_ = duty_ / rpm;        // the manual PWM that gave this RPM is the new feed-forward
  else dutyPerRpm_ = duty_ / (target_ > 1.f ? target_ : 1.f);   // speed unknown: assume the target is reached
  integ_ = 0.f;
  atMaxSince_ = 0;
  lastPi_ = now;
  if (rpmValid) {
    state_ = State::Run;
  } else {
    state_ = State::Spinup;
    tSpin_ = tBump_ = now;
  }
}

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
        state_ = State::Settle;
        duty_ = ff();
        tSettle_ = now;
        atMaxSince_ = 0;
      }
      break;

    case State::Settle:  // open loop: the RPM measured while the rotor accelerates is not used for anything
      duty_ = ff();
      if (now - tSettle_ >= (int64_t)p_.settleMs * 1000) {
        integ_ = 0.f;
        lastPi_ = now;
        if (rpmValid) {
          state_ = State::Run;
        } else {
          state_ = State::Spinup;
          tSpin_ = tBump_ = now;
        }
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
        if (target_ > 0.f && fabsf(err) <= p_.ffLearnBand * target_ && rpm > 5.f) {  // slow feed-forward learning, output stays continuous
          const float before = ff();
          dutyPerRpm_ += p_.ffLearnGain * (duty_ / rpm - dutyPerRpm_);
          integ_ = clampf(integ_ - (ff() - before), -p_.integralLimit, p_.integralLimit);
        }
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
    case State::Settle: return "SETTLE";
    case State::Spinup: return "SPINUP";
    case State::Run: return "RUN";
    case State::Fault: return "FAULT";
  }
  return "?";
}

}  // namespace lidar
