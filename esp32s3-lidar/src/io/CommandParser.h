#pragma once
#include <stddef.h>
#include <stdint.h>

namespace lidar {

// Serial console grammar (hardware independent, unit-tested on the host).
struct Command {
  enum class Type : uint8_t {
    None, Help, Status, Monitor, Rpm, Motor, Duty, ScanStart, ScanStop, Steps, Dwell, Elev,
    Export, Flip, I2c, TofReinit, Uart, Clear, Stream, TofCfg, Filter, Sweep, Settle, Frame, Imu, Rawlog, Calib, Roi, Zones, Error
  };
  static constexpr int kMaxValues = 16;

  Type type = Type::None;
  float values[kMaxValues] = {};
  int nValues = 0;
  bool flag = false;      // on/off, or "auto" for duty
  int format = 0;         // export: 0 ply, 1 csv, 2 xyz
  const char* error = "";
};

// Returns false for an empty line. Unknown / malformed input yields Type::Error with a message.
bool parseCommand(const char* line, Command& out);

const char* helpText();

}  // namespace lidar
