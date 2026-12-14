#pragma once
#include <Arduino.h>

#include "scan/ScanEngine.h"

namespace io {

// Live point feed on the USB serial port ("@P," lines) for the GUI. Never blocks: a line that does
// not fit the USB buffer is dropped. Paused while a cloud export is streaming so the export block
// stays clean.
class SerialStream : public lidar::IPointSink {
 public:
  void setEnabled(bool on) { enabled_ = on; }
  bool enabled() const { return enabled_; }
  void setPaused(bool p) { paused_ = p; }
  void onPoint(const lidar::ScanPoint& p) override;
  uint32_t sent() const { return sent_; }
  uint32_t dropped() const { return dropped_; }

 private:
  bool enabled_ = false, paused_ = false;
  uint32_t sent_ = 0, dropped_ = 0;
};

}  // namespace io
