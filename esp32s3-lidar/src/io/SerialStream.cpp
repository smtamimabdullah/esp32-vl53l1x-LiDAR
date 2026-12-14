#include "io/SerialStream.h"

#include "io/TextStream.h"

namespace io {

void SerialStream::onPoint(const lidar::ScanPoint& p) {
  if (!enabled_ || paused_) return;
  char buf[112];
  const size_t n = lidar::formatPointLine(p, buf, sizeof(buf));
  if (n == 0 || Serial.availableForWrite() < (int)n) {
    dropped_++;
    return;
  }
  Serial.write((const uint8_t*)buf, n);
  sent_++;
}

}  // namespace io
