#include "io/TxPipe.h"

#include <Arduino.h>

#include "config.h"
#include "core/SpscRing.h"

namespace io {
namespace tx {

static lidar::SpscByteRing<cfg::kTxPipeBytes> g_ring;

size_t freeBytes() { return g_ring.freeBytes(); }
bool write(const uint8_t* p, size_t n) { return g_ring.write(p, n); }
uint32_t droppedMessages() { return g_ring.droppedMsgs(); }

void drain() {
  uint8_t tmp[256];
  for (int rounds = 0; rounds < 8; ++rounds) {  // bounded so the task still yields
    const int room = Serial.availableForWrite();
    if (room <= 0) return;
    const size_t want = (size_t)room < sizeof(tmp) ? (size_t)room : sizeof(tmp);
    const size_t n = g_ring.peek(tmp, want);
    if (n == 0) return;
    const size_t w = Serial.write(tmp, n);  // setTxTimeoutMs(0): returns what fitted, never blocks
    g_ring.consume(w);
    if (w < n) return;
  }
}

}  // namespace tx
}  // namespace io
