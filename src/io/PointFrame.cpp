#include "io/PointFrame.h"

#include <string.h>

namespace lidar {

uint16_t crc16Ccitt(const uint8_t* d, size_t n) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < n; ++i) {
    crc ^= (uint16_t)d[i] << 8;
    for (int b = 0; b < 8; ++b) crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
  }
  return crc;
}

size_t encodePointFrame(const ScanPoint& p, uint8_t* out, size_t cap) {
  if (cap < kPointFrameSize) return 0;
  uint8_t* w = out;
  *w++ = 0xA5;
  *w++ = 0x5A;
  *w++ = 1;   // version
  *w++ = 1;   // type: point
  *w++ = 44;  // payload length, low byte
  *w++ = 0;
  const int64_t t = p.tUs;
  memcpy(w, &t, 8); w += 8;
  memcpy(w, &p.x, 4); w += 4;
  memcpy(w, &p.y, 4); w += 4;
  memcpy(w, &p.z, 4); w += 4;
  memcpy(w, &p.rangeMm, 2); w += 2;
  *w++ = p.sensor;
  *w++ = p.status;
  memcpy(w, &p.azDeg, 4); w += 4;
  memcpy(w, &p.elDeg, 4); w += 4;
  memcpy(w, &p.azSpanDeg, 4); w += 4;
  memcpy(w, &p.signalMcps, 4); w += 4;
  memcpy(w, &p.ambientMcps, 4); w += 4;
  const uint16_t crc = crc16Ccitt(out + 2, (size_t)(w - out - 2));
  memcpy(w, &crc, 2); w += 2;
  return (size_t)(w - out);
}

}  // namespace lidar
