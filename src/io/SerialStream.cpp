#include "io/SerialStream.h"

#include "io/TextStream.h"
#include "io/TxPipe.h"

namespace io {

void SerialStream::onPoint(const lidar::ScanPoint& p) {
  if (!enabled_ || paused_) return;
  char buf[128];
  const size_t n = lidar::formatPointLine(p, buf, sizeof(buf));
  if (n == 0 || io::tx::freeBytes() < n) {
    dropped_++;
    return;
  }
  io::tx::write((const uint8_t*)buf, n);
  sent_++;
}

}  // namespace io
