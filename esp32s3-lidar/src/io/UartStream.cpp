#include "io/UartStream.h"

namespace io {

void UartStream::begin(int txPin, int rxPin, uint32_t baud, bool enabled) {
  Serial1.setTxBufferSize(2048);
  Serial1.begin(baud, SERIAL_8N1, rxPin, txPin);
  started_ = true;
  enabled_ = enabled;
}

void UartStream::onPoint(const lidar::ScanPoint& p) {
  if (!enabled_) return;
  uint8_t frame[lidar::kPointFrameSize];
  const size_t n = lidar::encodePointFrame(p, frame, sizeof(frame));
  if (n == 0 || Serial1.availableForWrite() < (int)n) {
    dropped_++;
    return;
  }
  Serial1.write(frame, n);
  sent_++;
}

}  // namespace io
