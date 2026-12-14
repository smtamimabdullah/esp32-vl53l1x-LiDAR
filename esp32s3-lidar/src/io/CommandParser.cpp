#include <math.h>
#include "io/CommandParser.h"

#include <ctype.h>
#include <stdlib.h>
#include <string.h>

namespace lidar {

namespace {

bool eq(const char* a, const char* b) {
  while (*a && *b) {
    if (tolower((unsigned char)*a) != tolower((unsigned char)*b)) return false;
    ++a;
    ++b;
  }
  return *a == *b;
}

bool parseFloat(const char* s, float& v) {
  if (!s || !*s) return false;
  char* end = nullptr;
  v = strtof(s, &end);
  return end && *end == 0;
}

bool parseOnOff(const char* s, bool& on) {
  if (!s) return false;
  if (eq(s, "on") || eq(s, "1") || eq(s, "start")) { on = true; return true; }
  if (eq(s, "off") || eq(s, "0") || eq(s, "stop")) { on = false; return true; }
  return false;
}

bool fail(Command& c, const char* msg) {
  c.type = Command::Type::Error;
  c.error = msg;
  return true;
}

}  // namespace

bool parseCommand(const char* line, Command& c) {
  c = Command();
  char buf[128];
  strncpy(buf, line, sizeof(buf) - 1);
  buf[sizeof(buf) - 1] = 0;

  char* save = nullptr;
  char* tok[Command::kMaxValues + 2];
  int n = 0;
  for (char* t = strtok_r(buf, " \t,;\r\n", &save); t && n < Command::kMaxValues + 2;
       t = strtok_r(nullptr, " \t,;\r\n", &save)) {
    tok[n++] = t;
  }
  if (n == 0) return false;
  const char* cmd = tok[0];

  if (eq(cmd, "help") || eq(cmd, "?") || eq(cmd, "h")) { c.type = Command::Type::Help; return true; }
  if (eq(cmd, "status") || eq(cmd, "s")) { c.type = Command::Type::Status; return true; }
  if (eq(cmd, "flip")) { c.type = Command::Type::Flip; return true; }
  if (eq(cmd, "i2c")) { c.type = Command::Type::I2c; return true; }
  if (eq(cmd, "clear")) { c.type = Command::Type::Clear; return true; }

  if (eq(cmd, "monitor")) {
    c.type = Command::Type::Monitor;
    return parseOnOff(n > 1 ? tok[1] : nullptr, c.flag) ? true : fail(c, "usage: monitor on|off");
  }
  if (eq(cmd, "stream")) {
    c.type = Command::Type::Stream;
    return parseOnOff(n > 1 ? tok[1] : nullptr, c.flag) ? true : fail(c, "usage: stream on|off");
  }
  if (eq(cmd, "uart")) {
    c.type = Command::Type::Uart;
    return parseOnOff(n > 1 ? tok[1] : nullptr, c.flag) ? true : fail(c, "usage: uart on|off");
  }
  if (eq(cmd, "motor")) {
    c.type = Command::Type::Motor;
    return parseOnOff(n > 1 ? tok[1] : nullptr, c.flag) ? true : fail(c, "usage: motor on|off");
  }
  if (eq(cmd, "rpm")) {
    c.type = Command::Type::Rpm;
    if (n < 2 || !parseFloat(tok[1], c.values[0]) || c.values[0] <= 0.f) return fail(c, "usage: rpm <value>");
    c.nValues = 1;
    return true;
  }
  if (eq(cmd, "duty")) {
    c.type = Command::Type::Duty;
    if (n >= 2 && eq(tok[1], "auto")) { c.flag = true; return true; }
    if (n < 2 || !parseFloat(tok[1], c.values[0]) || c.values[0] < 0.f || c.values[0] > 100.f)
      return fail(c, "usage: duty <0..100 percent> | duty auto");
    c.nValues = 1;
    return true;
  }
  if (eq(cmd, "pwm")) {  // raw 8-bit style scale 0..255, mapped onto the same manual duty path as "duty"
    c.type = Command::Type::Duty;
    if (n >= 2 && eq(tok[1], "auto")) { c.flag = true; return true; }
    if (n < 2 || !parseFloat(tok[1], c.values[0]) || c.values[0] < 0.f || c.values[0] > 255.f)
      return fail(c, "usage: pwm <0..255> | pwm auto");
    c.values[0] = c.values[0] * (100.f / 255.f);  // percent
    c.nValues = 1;
    return true;
  }
  if (eq(cmd, "scan")) {
    if (n == 1 || eq(tok[1], "start")) { c.type = Command::Type::ScanStart; return true; }
    if (eq(tok[1], "stop")) { c.type = Command::Type::ScanStop; return true; }
    if (eq(tok[1], "free")) {  // endless single-elevation scan, ended by "scan stop"
      c.type = Command::Type::ScanStart;
      c.flag = true;
      c.values[0] = 0.f;
      c.nValues = 1;
      if (n >= 3 && (!parseFloat(tok[2], c.values[0]) || c.values[0] < -45.f || c.values[0] > 45.f))
        return fail(c, "usage: scan free [elevation -45..45]");
      return true;
    }
    return fail(c, "usage: scan [start|stop|free [deg]]");
  }
  if (eq(cmd, "frame")) {
    c.type = Command::Type::Frame;
    if (n >= 2 && eq(tok[1], "room")) { c.flag = true; return true; }
    if (n >= 2 && eq(tok[1], "vehicle")) { c.flag = false; return true; }
    return fail(c, "usage: frame vehicle|room");
  }
  if (eq(cmd, "rawlog")) {  // research streams: @T raw ToF, @R reed pulses, @I IMU, plus the @C calibration line
    c.type = Command::Type::Rawlog;
    if (n >= 2 && eq(tok[1], "on")) { c.flag = true; return true; }
    if (n >= 2 && eq(tok[1], "off")) { c.flag = false; return true; }
    return fail(c, "usage: rawlog on|off");
  }
  if (eq(cmd, "calib")) { c.type = Command::Type::Calib; return true; }
  if (eq(cmd, "imu")) {
    c.type = Command::Type::Imu;
    c.nValues = 1;
    c.values[0] = 0.f;  // 0 status, 1 cal, 2 zero
    if (n == 1 || eq(tok[1], "status")) return true;
    if (eq(tok[1], "cal")) { c.values[0] = 1.f; return true; }
    if (eq(tok[1], "zero")) { c.values[0] = 2.f; return true; }
    return fail(c, "usage: imu [status|cal|zero]");
  }
  if (eq(cmd, "steps")) {
    c.type = Command::Type::Steps;
    if (n < 2) return fail(c, "usage: steps <deg> [<deg> ...] (1..16 values)");
    for (int i = 1; i < n; ++i) {
      if (!parseFloat(tok[i], c.values[c.nValues])) return fail(c, "steps: not a number");
      c.nValues++;
    }
    return true;
  }
  if (eq(cmd, "dwell")) {
    c.type = Command::Type::Dwell;
    if (n < 2 || !parseFloat(tok[1], c.values[0]) || c.values[0] < 1.f || c.values[0] > 50.f)
      return fail(c, "usage: dwell <1..50 revolutions per elevation step>");
    c.nValues = 1;
    return true;
  }
  if (eq(cmd, "elev")) {
    c.type = Command::Type::Elev;
    if (n < 2 || !parseFloat(tok[1], c.values[0])) return fail(c, "usage: elev <deg>");
    c.nValues = 1;
    return true;
  }
  if (eq(cmd, "export")) {
    c.type = Command::Type::Export;
    if (n < 2) return fail(c, "usage: export ply|csv|xyz");
    if (eq(tok[1], "ply")) c.format = 0;
    else if (eq(tok[1], "csv")) c.format = 1;
    else if (eq(tok[1], "xyz")) c.format = 2;
    else return fail(c, "usage: export ply|csv|xyz");
    return true;
  }
  if (eq(cmd, "tofcfg")) {
    c.type = Command::Type::TofCfg;
    if (n < 3) return fail(c, "usage: tofcfg short|medium|long <budget_ms> [period_ms]");
    if (eq(tok[1], "short") || eq(tok[1], "0")) c.values[0] = 0.f;
    else if (eq(tok[1], "medium") || eq(tok[1], "1")) c.values[0] = 1.f;
    else if (eq(tok[1], "long") || eq(tok[1], "2")) c.values[0] = 2.f;
    else return fail(c, "tofcfg: mode must be short, medium or long");
    if (!parseFloat(tok[2], c.values[1]) || c.values[1] <= 0.f) return fail(c, "tofcfg: bad budget_ms");
    c.values[2] = c.values[1];
    if (n >= 4 && (!parseFloat(tok[3], c.values[2]) || c.values[2] <= 0.f)) return fail(c, "tofcfg: bad period_ms");
    c.nValues = 3;
    return true;
  }
  if (eq(cmd, "roi")) {  // roi <size> | roi <w> <h> [centre]   (4..16, centre SPAD 0..255, default 199)
    c.type = Command::Type::Roi;
    float v[3] = {8.f, 8.f, 199.f};
    if (n == 2) {
      if (!parseFloat(tok[1], v[0])) return fail(c, "usage: roi <size 4..16> | roi <w> <h> [centre 0..255]");
      v[1] = v[0];
    } else if (n >= 3) {
      if (!parseFloat(tok[1], v[0]) || !parseFloat(tok[2], v[1]) || (n >= 4 && !parseFloat(tok[3], v[2])))
        return fail(c, "usage: roi <size 4..16> | roi <w> <h> [centre 0..255]");
    } else return fail(c, "usage: roi <size 4..16> | roi <w> <h> [centre 0..255]");
    if (v[0] < 4.f || v[0] > 16.f || v[1] < 4.f || v[1] > 16.f || v[2] < 0.f || v[2] > 255.f) return fail(c, "roi: size 4..16, centre 0..255");
    for (int k = 0; k < 3; ++k) c.values[k] = v[k];
    c.nValues = 3;
    return true;
  }
  if (eq(cmd, "zones")) {  // zones off | zones <centreB 0..255> [split_deg]  (zone A = the roi centre)
    c.type = Command::Type::Zones;
    if (n >= 2 && eq(tok[1], "off")) { c.flag = true; return true; }
    if (n < 2 || !parseFloat(tok[1], c.values[0]) || c.values[0] < 0.f || c.values[0] > 255.f) return fail(c, "usage: zones off | zones <centreB 0..255> [split_deg]");
    c.values[1] = 0.f;
    c.values[2] = 0.f;  // 1 = split given
    if (n >= 3) {
      if (!parseFloat(tok[2], c.values[1]) || fabsf(c.values[1]) > 40.f) return fail(c, "zones: split_deg must be within +-40");
      c.values[2] = 1.f;
    }
    c.nValues = 3;
    return true;
  }
  if (eq(cmd, "filter")) {
    c.type = Command::Type::Filter;
    if (n < 4 || !parseFloat(tok[1], c.values[0]) || !parseFloat(tok[2], c.values[1]) ||
        !parseFloat(tok[3], c.values[2]) || c.values[0] < 0.f || c.values[1] <= c.values[0] ||
        c.values[1] > 4000.f || c.values[2] < 0.f)
      return fail(c, "usage: filter <min_mm> <max_mm> <min_signal_mcps>  (0 <= min < max <= 4000)");
    c.nValues = 3;
    return true;
  }
  if (eq(cmd, "sweep")) {
    c.type = Command::Type::Sweep;
    return parseOnOff(n > 1 ? tok[1] : nullptr, c.flag) ? true : fail(c, "usage: sweep on|off");
  }
  if (eq(cmd, "settle")) {
    c.type = Command::Type::Settle;
    if (n < 2 || !parseFloat(tok[1], c.values[0]) || c.values[0] < 0.f || c.values[0] > 5000.f)
      return fail(c, "usage: settle <0..5000 ms>");
    c.nValues = 1;
    return true;
  }
  if (eq(cmd, "tof")) {
    if (n >= 2 && eq(tok[1], "reinit")) { c.type = Command::Type::TofReinit; return true; }
    return fail(c, "usage: tof reinit");
  }
  return fail(c, "unknown command, type 'help'");
}

const char* helpText() {
  return
      "Commands:\n"
      "  status | monitor on|off     one status block / periodic status\n"
      "  rpm <v>                     target rotor RPM (closed loop)\n"
      "  motor on|off                motor enable (closed loop)\n"
      "  pwm <0..255> | pwm auto     manual open-loop motor PWM (RPM is measured from the reed) | back to closed loop\n"
      "  duty <0..100> | duty auto   same as pwm, in percent\n"
      "  scan [start|stop]           run one elevation sweep and keep its points\n"
      "  scan free [deg]             endless scan at one elevation (move the hub by hand), end with 'scan stop'\n"
      "  frame vehicle|room          points in the vehicle frame, or rotated by the MPU6050 attitude into a gravity-aligned room frame\n"
      "  rawlog on|off               research streams: @T raw ToF (incl. invalid), @R reed pulses, @I IMU 50 Hz, + @C calibration\n"
      "  calib                       print the @C calibration line once\n"
      "  imu [status|cal|zero]       MPU6050: status | gyro bias calibration (keep still) | current heading becomes yaw 0\n"
      "  steps <deg> [<deg> ...]     elevation steps of the sweep (max 16)\n"
      "  dwell <revs>                revolutions per elevation step\n"
      "  elev <deg>                  hold a fixed elevation (no sweep)\n"
      "  export ply|csv|xyz          dump the last scan between @@CLOUD_BEGIN/@@CLOUD_END\n"
      "  clear                       discard the stored cloud\n"
      "  flip                        rotate the whole cloud by 180 deg (resolves the magnet ambiguity)\n"
      "  stream on|off               live @P/@S lines on USB for tools/lidar_live.html\n"
      "  tofcfg <short|medium|long> <budget_ms> [period_ms]   ranging mode/timing of both sensors (min 20 ms short, 33 ms others)\n"
      "  roi <size> | roi <w> <h> [centre]   SPAD ROI of both sensors (4..16, centre 0..255, 199 = optical centre)\n"
      "  zones off | zones <centreB> [split_deg]   EXPERIMENTAL: alternate ROI centre A (roi centre) / B every reading\n"
      "  filter <min_mm> <max_mm> <min_signal_mcps>            validity limits for points\n"
      "  sweep on|off                continuous elevation sweep (live 3D, needs rotor lock)\n"
      "  settle <ms>                 servo settling time before measurements are accepted\n"
      "  uart on|off                 binary point stream on the Pi UART\n"
      "  i2c                         I2C bus scan\n"
      "  tof reinit                  XSHUT-cycle and re-initialise both ToF sensors\n";
}

}  // namespace lidar
