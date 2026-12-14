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
  if (eq(cmd, "scan")) {
    if (n == 1 || eq(tok[1], "start")) { c.type = Command::Type::ScanStart; return true; }
    if (eq(tok[1], "stop")) { c.type = Command::Type::ScanStop; return true; }
    return fail(c, "usage: scan [start|stop]");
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
      "  duty <0..100> | duty auto   manual open-loop PWM for bring-up | back to closed loop\n"
      "  scan [start|stop]           run one elevation sweep and keep its points\n"
      "  steps <deg> [<deg> ...]     elevation steps of the sweep (max 16)\n"
      "  dwell <revs>                revolutions per elevation step\n"
      "  elev <deg>                  hold a fixed elevation (no sweep)\n"
      "  export ply|csv|xyz          dump the last scan between @@CLOUD_BEGIN/@@CLOUD_END\n"
      "  clear                       discard the stored cloud\n"
      "  flip                        rotate the whole cloud by 180 deg (resolves the magnet ambiguity)\n"
      "  stream on|off               live @P/@S lines on USB for tools/lidar_live.html\n"
      "  uart on|off                 binary point stream on the Pi UART\n"
      "  i2c                         I2C bus scan\n"
      "  tof reinit                  XSHUT-cycle and re-initialise both ToF sensors\n";
}

}  // namespace lidar
