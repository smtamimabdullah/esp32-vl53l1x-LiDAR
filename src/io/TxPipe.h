#pragma once
#include <stddef.h>
#include <stdint.h>

namespace io {

// Every byte the firmware sends to the PC goes through this ring. The acquisition loop (core 1) only
// copies into RAM and never touches the USB peripheral; the TX task (core 0) drains the ring into
// Serial. A slow or absent PC can therefore no longer stall ranging, the IMU or the rotor tracking.
// Single producer (the Arduino loop task) / single consumer (the TX task).
namespace tx {
size_t freeBytes();                          // room for new data
bool write(const uint8_t* p, size_t n);      // all-or-nothing, never blocks; false = dropped
void drain();                                // TX task only: Serial.write() what the USB buffer accepts
uint32_t droppedMessages();
}  // namespace tx

}  // namespace io
