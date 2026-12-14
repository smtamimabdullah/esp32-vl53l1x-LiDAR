#pragma once
// Lock-free single-producer / single-consumer rings (one writer task, one reader task).
// Correct across the two ESP32-S3 cores: head/tail are std::atomic with acquire/release ordering,
// so the payload written before `push` is visible to the consumer after `pop`. No mutex, no ISR-unsafe call.
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include <atomic>

namespace lidar {

// Fixed-size ring of trivially copyable items. N must be a power of two.
template <typename T, size_t N>
class SpscRing {
  static_assert(N >= 2 && (N & (N - 1)) == 0, "N must be a power of two");

 public:
  bool push(const T& v) {  // producer only; false (and counted) when full
    const uint32_t h = head_.load(std::memory_order_relaxed);
    const uint32_t t = tail_.load(std::memory_order_acquire);
    if (h - t >= N) {
      overruns_.fetch_add(1, std::memory_order_relaxed);
      return false;
    }
    buf_[h & (N - 1)] = v;
    head_.store(h + 1, std::memory_order_release);
    return true;
  }
  bool pop(T& out) {  // consumer only
    const uint32_t t = tail_.load(std::memory_order_relaxed);
    const uint32_t h = head_.load(std::memory_order_acquire);
    if (h == t) return false;
    out = buf_[t & (N - 1)];
    tail_.store(t + 1, std::memory_order_release);
    return true;
  }
  size_t size() const { return head_.load(std::memory_order_acquire) - tail_.load(std::memory_order_acquire); }
  uint32_t overruns() const { return overruns_.load(std::memory_order_relaxed); }

 private:
  T buf_[N];
  std::atomic<uint32_t> head_{0}, tail_{0}, overruns_{0};
};

// Byte ring: the producer writes whole messages (all or nothing), the consumer peeks and consumes.
template <size_t N>
class SpscByteRing {
  static_assert(N >= 2 && (N & (N - 1)) == 0, "N must be a power of two");

 public:
  size_t freeBytes() const {  // producer side
    return N - (head_.load(std::memory_order_relaxed) - tail_.load(std::memory_order_acquire));
  }
  size_t used() const { return head_.load(std::memory_order_acquire) - tail_.load(std::memory_order_acquire); }
  bool write(const uint8_t* p, size_t n) {  // producer only; all-or-nothing
    const uint32_t h = head_.load(std::memory_order_relaxed);
    const uint32_t t = tail_.load(std::memory_order_acquire);
    if (n > N - (h - t)) {
      droppedMsgs_.fetch_add(1, std::memory_order_relaxed);
      return false;
    }
    for (size_t i = 0; i < n; ++i) buf_[(h + i) & (N - 1)] = p[i];
    head_.store(h + (uint32_t)n, std::memory_order_release);
    return true;
  }
  size_t peek(uint8_t* dst, size_t max) const {  // consumer only; does not consume
    const uint32_t t = tail_.load(std::memory_order_relaxed);
    const uint32_t h = head_.load(std::memory_order_acquire);
    size_t n = h - t;
    if (n > max) n = max;
    for (size_t i = 0; i < n; ++i) dst[i] = buf_[(t + i) & (N - 1)];
    return n;
  }
  void consume(size_t n) { tail_.store(tail_.load(std::memory_order_relaxed) + (uint32_t)n, std::memory_order_release); }
  uint32_t droppedMsgs() const { return droppedMsgs_.load(std::memory_order_relaxed); }

 private:
  uint8_t buf_[N];
  std::atomic<uint32_t> head_{0}, tail_{0}, droppedMsgs_{0};
};

}  // namespace lidar
