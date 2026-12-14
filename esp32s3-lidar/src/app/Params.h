#pragma once
// Builds the parameter structs of the (hardware independent) modules from config.h.
#include "config.h"
#include "control/MotorControl.h"
#include "core/Geometry.h"
#include "core/RotorTracker.h"
#include "drivers/ServoActuator.h"
#include "scan/ElevationScanner.h"
#include "scan/ScanEngine.h"

namespace app {

inline lidar::GeometryParams makeGeometry() {
  lidar::GeometryParams g;
  g.axisPos = {cfg::kRotorAxisXM, cfg::kRotorAxisYM, cfg::kRotorAxisZM};
  for (int i = 0; i < 2; ++i) {
    g.radialM[i] = cfg::kSensorRadialM[i];
    g.zM[i] = cfg::kSensorZM[i];
    g.rangeBiasMm[i] = cfg::kSensorRangeBiasMm[i];
    g.mountAzDeg[i] = cfg::kSensorMountAzDeg[i];
    g.mountElDeg[i] = cfg::kSensorMountElevDeg[i];
  }
  g.reedAzDeg = cfg::kReedAzimuthDeg;
  g.pulsesPerRev = cfg::kPulsesPerRev;
  g.rotDir = cfg::kRotationDir >= 0 ? +1 : -1;
  g.model = cfg::kElevationModel == cfg::kElevModelHeadTilt ? lidar::ElevationModel::HeadTilt
                                                            : lidar::ElevationModel::PerSensor;
  g.fovDeg = cfg::kTofFovDeg;
  return g;
}

inline lidar::RotorParams makeRotorParams() {
  lidar::RotorParams p;
  p.minIntervalFrac = cfg::kReedMinIntervalFrac;
  p.missedTolerance = cfg::kReedMissedTolerance;
  p.lockTolerance = cfg::kLockTolerance;
  p.lockIntervals = cfg::kLockIntervals;
  p.lostFactor = cfg::kLostFactor;
  p.pulsesPerRev = cfg::kPulsesPerRev;
  p.absMinIntervalUs = cfg::kMinPlausibleIntervalUs;
  p.absMaxIntervalUs = cfg::kMaxPlausibleIntervalUs;
  p.rpmAlpha = cfg::kRpmFilterAlpha;
  return p;
}

inline lidar::MotorParams makeMotorParams() {
  lidar::MotorParams p;
  p.kp = cfg::kKp;
  p.ki = cfg::kKi;
  p.ffDutyPerRpm = cfg::kFfDutyPerRpm;
  p.integralLimit = cfg::kIntegralLimit;
  p.minRunDuty = cfg::kMinRunDuty;
  p.maxDuty = cfg::kMaxDuty;
  p.kickDuty = cfg::kKickDuty;
  p.kickMs = cfg::kKickMs;
  p.settleMs = cfg::kStartupSettleMs;
  p.ffLearnGain = cfg::kFfLearnGain;
  p.ffLearnBand = cfg::kFfLearnBand;
  p.noPulseTimeoutMs = cfg::kNoPulseTimeoutMs;
  p.searchStepMs = cfg::kSearchStepMs;
  p.searchStep = cfg::kSearchStep;
  p.stallMs = cfg::kStallMs;
  p.minRpm = cfg::kMinTargetRpm;
  p.maxRpm = cfg::kMaxTargetRpm;
  return p;
}

inline lidar::ElevationParams makeElevationParams() {
  lidar::ElevationParams p;
  for (int i = 0; i < 2; ++i) {
    p.axisOffsetDeg[i] = cfg::kAxisOffsetDeg[i];
    p.stepGain[i] = cfg::kAxisStepGain[i];
  }
  p.limitDeg = cfg::kAxisLimitDeg;
  p.settleUs = cfg::kServoSettleMs * 1000UL;
  p.bootSettleUs = cfg::kServoBootSettleMs * 1000UL;
  p.idleDeg = cfg::kIdleElevationDeg;
  return p;
}

inline lidar::ScanParams makeScanParams() {
  lidar::ScanParams p;
  p.budgetUs = (float)cfg::kTofTimingBudgetUs;
  p.fovDeg = cfg::kTofFovDeg;
  p.storeInvalid = cfg::kStoreInvalidPoints;
  p.minRangeMm = cfg::kMinValidRangeMm;
  p.maxRangeMm = cfg::kMaxValidRangeMm;
  p.minSignalMcps = cfg::kMinSignalMcps;
  p.dwellPulses = cfg::kPulsesPerRev * cfg::kRevsPerElevation;
  p.requireBothSensors = cfg::kRequireBothSensors;
  return p;
}

inline drivers::ServoConfig makeServoConfig() {
  drivers::ServoConfig c{};
  for (int i = 0; i < 2; ++i) {
    c.pin[i] = cfg::kServoPin[i];
    c.channel[i] = cfg::kServoLedcChannel[i];
    c.centerDeg[i] = cfg::kServoCenterDeg[i];
    c.dir[i] = cfg::kServoDir[i];
  }
  c.freqHz = cfg::kServoFreqHz;
  c.bits = cfg::kServoBits;
  c.minUs = cfg::kServoMinUs;
  c.maxUs = cfg::kServoMaxUs;
  c.slewDps = cfg::kServoSlewDps;
  c.enabled = cfg::kEnableServos;
  return c;
}

}  // namespace app
