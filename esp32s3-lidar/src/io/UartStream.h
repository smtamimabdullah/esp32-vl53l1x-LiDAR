#pragma once
#include <Arduino.h>

#include "io/PointFrame.h"
#include "scan/ScanEngine.h"

namespace io {

// Future Raspberry Pi Zero 2 W link: every valid point is sent as a CRC-protected binary frame on
// UART1 (see io/PointFrame.h). Never blocks - a frame that does not fit the TX FIFO is dropped.
class UartStream : public lidar::IPointSink {
 public:
  void begin(int txPin, int rxPin, uint32_t baud, bool enabled);
  void setEnabled(bool on) { enabled_ = on && started_; }
  bool enabled() const { return enabled_; }
  void onPoint(const lidar::ScanPoint& p) override;
  uint32_t sent() const { return sent_; }
  uint32_t dropped() const { return dropped_; }

 private:
  bool started_ = false, enabled_ = false;
  uint32_t sent_ = 0, dropped_ = 0;
};

}  // namespace io
