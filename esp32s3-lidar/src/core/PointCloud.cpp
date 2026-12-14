#include "PointCloud.h"

#include <stdlib.h>

#if defined(ARDUINO) && defined(BOARD_HAS_PSRAM)
#include <esp_heap_caps.h>
#endif

namespace lidar {

PointCloud::~PointCloud() { free(buf_); }

bool PointCloud::begin(size_t capacity) {
  free(buf_);
  buf_ = nullptr;
  cap_ = n_ = valid_ = 0;
  while (capacity >= 64) {
#if defined(ARDUINO) && defined(BOARD_HAS_PSRAM)
    buf_ = (ScanPoint*)heap_caps_malloc(capacity * sizeof(ScanPoint), MALLOC_CAP_SPIRAM);
    if (!buf_) buf_ = (ScanPoint*)malloc(capacity * sizeof(ScanPoint));
#else
    buf_ = (ScanPoint*)malloc(capacity * sizeof(ScanPoint));
#endif
    if (buf_) {
      cap_ = capacity;
      return true;
    }
    capacity /= 2;
  }
  return false;
}

bool PointCloud::push(const ScanPoint& p) {
  if (n_ >= cap_) return false;
  buf_[n_++] = p;
  if (p.valid) valid_++;
  return true;
}

}  // namespace lidar
