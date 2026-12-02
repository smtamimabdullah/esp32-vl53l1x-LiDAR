#pragma once
#include <stddef.h>
#include <stdint.h>

#include "core/Types.h"

namespace lidar {

// Binary point frame for the future Raspberry Pi Zero 2 W link (little endian):
//   A5 5A | ver(1) | type(1)=1 point | len u16 | payload | crc16-CCITT(ver..payload) u16
// payload (44 B): t_us u64, x y z f32, range_mm u16, sensor u8, status u8,
//                 az_deg f32, el_deg f32, az_span_deg f32, signal_mcps f32, ambient_mcps f32
constexpr size_t kPointFrameSize = 6 + 44 + 2;

uint16_t crc16Ccitt(const uint8_t* data, size_t n);
size_t encodePointFrame(const ScanPoint& p, uint8_t* out, size_t cap);  // returns kPointFrameSize or 0

}  // namespace lidar
