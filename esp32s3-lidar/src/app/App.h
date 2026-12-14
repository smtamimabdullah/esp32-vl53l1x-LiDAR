#pragma once
#include <Arduino.h>

#include "app/ImuHub.h"
#include "app/Params.h"
#include "control/MotorControl.h"
#include "core/PointCloud.h"
#include "core/RotorTracker.h"
#include "drivers/I2cBus.h"
#include "drivers/MotorDriver.h"
#include "drivers/ReedSwitch.h"
#include "drivers/ServoActuator.h"
#include "drivers/TofArray.h"
#include "io/CloudExporter.h"
#include "io/CommandParser.h"
#include "io/SerialStream.h"
#include "io/UartStream.h"
#include "scan/ElevationScanner.h"
#include "scan/ScanEngine.h"

namespace app {

// Owns every module and runs the cooperative (non-blocking) main loop:
//   reed pulses -> rotor tracker -> elevation scanner / scan engine
//   ToF samples (ToF task, core 1, via lock-free ring) -> scan engine -> point cloud / UART sinks
//   IMU + reed ISR (IO task, core 0), USB writes (TX task, core 0): see app/RtTasks.h
//   motor controller -> PWM, console, status, paced export
class App {
 public:
  App();
  void begin();
  void update();

 private:
  // pumps
  void pumpReed(int64_t now);
  void pumpTof(int64_t now);
  void runMotor(int64_t now);
  bool settling(int64_t now) const;                 // first kStartupSettleMs after the motor starts (manual or closed loop)
  const char* motorStateName(int64_t now) const;
  void handleScanEvents(int64_t now);
  void pumpSerialInput(int64_t now);
  void pumpExport();
  void printStatus(int64_t now);
  void emitStatusLine(int64_t now);
  void emitAttitudeLine(int64_t now);
  void emitCalibLine();
  void pumpImuLog();

  // console
  void execute(const lidar::Command& c, int64_t now);
  void startExport(lidar::CloudExporter::Format f);
  void i2cScan();
  void imuCommand(int what, int64_t now);

  // output (never blocks, silent while a cloud export is streaming)
  bool canPrint(size_t n) const;
  void say(const char* fmt, ...) __attribute__((format(printf, 2, 3)));
  void sayRaw(const char* s);

  drivers::ReedSwitch reed_;
  drivers::MotorDriver motorDrv_;
  drivers::ServoActuator servo_;
  drivers::I2cBus busMain_;  // SDA/SCL of the ToF pair (and the IMU unless kImuSeparateBus)
  drivers::I2cBus busImu_;   // only initialised when kImuSeparateBus
  drivers::I2cBus& imuBus() { return cfg::kImuSeparateBus ? busImu_ : busMain_; }
  drivers::TofArray tof_;
  ImuHub imu_;
  io::UartStream uart_;
  io::SerialStream stream_;

  static constexpr int kPendCap = 128;
  lidar::TofSample pend_[kPendCap];
  int pendHead_ = 0, pendCount_ = 0;
  lidar::RotorTracker tracker_;
  lidar::MotorControl motor_;
  lidar::ElevationScanner elev_;
  lidar::PointCloud cloud_;
  lidar::ScanEngine engine_;
  lidar::CloudExporter exporter_;

  // state
  bool sweepLoop_ = false;          // continuous elevation sweep (live 3D)
  bool freeScan_ = false;           // endless single-elevation scan ("scan free")
  int64_t lastSweepTryUs_ = 0;
  bool manualDuty_ = false;
  float manualDutyValue_ = 0.f;
  float zoneSplitDeg_ = 0.f;         // azimuth distance between ROI zone A and B (0 = one zone)
  int64_t manualSettleUntilUs_ = 0;  // manual PWM: speed not trusted / no cloud points until then
  bool motorWasRunning_ = false;
  bool monitor_ = true;
  bool newRpmSample_ = false;
  bool lastLocked_ = false;
  lidar::MotorControl::State lastMotorState_ = lidar::MotorControl::State::Off;
  int64_t lastStatusUs_ = 0;
  int64_t scanStartUs_ = 0;
  int64_t lastLoopUs_ = 0;
  int64_t lastRampUs_ = 0;
  int64_t lastAttUs_ = 0;
  bool frameUserSet_ = false;
  bool rawlog_ = false;  // research streams @T / @R / @I (command "rawlog on")
  float rampedDuty_ = 0.f;
  uint32_t maxLoopUs_ = 0;
  char line_[96];
  size_t lineLen_ = 0;
};

}  // namespace app
