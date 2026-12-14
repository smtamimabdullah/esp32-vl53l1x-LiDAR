#pragma once
#include "Types.h"

namespace lidar {

// Fixed-capacity point store (heap allocated once; PSRAM if BOARD_HAS_PSRAM).
class PointCloud {
 public:
  PointCloud() = default;
  PointCloud(const PointCloud&) = delete;
  PointCloud& operator=(const PointCloud&) = delete;
  ~PointCloud();

  bool begin(size_t capacity);  // halves the request until the allocation succeeds
  void clear() { n_ = 0; valid_ = 0; }
  bool push(const ScanPoint& p);
  size_t size() const { return n_; }
  size_t capacity() const { return cap_; }
  size_t validCount() const { return valid_; }
  const ScanPoint& at(size_t i) const { return buf_[i]; }

 private:
  ScanPoint* buf_ = nullptr;
  size_t cap_ = 0, n_ = 0, valid_ = 0;
};

}  // namespace lidar
