#pragma once
#include <stddef.h>
#include <stdint.h>

#include "core/PointCloud.h"

namespace lidar {

// Streams a point cloud as text, one line per call, so the caller can pace the output to the
// USB buffer without ever blocking the acquisition loop. The block is framed by
//   @@CLOUD_BEGIN format=<ply|csv|xyz> points=<n> scan=<id>
//   ... file content ...
//   @@CLOUD_END ...
// which tools/capture_cloud.py cuts out and saves as a CloudCompare-ready file.
class CloudExporter {
 public:
  enum class Format : uint8_t { Ply, Csv, Xyz };

  struct Meta {
    uint32_t scanId = 0;
    float fovDeg = 27.f;
    float rpm = 0.f, targetRpm = 0.f;
    bool headingFlip = false;
    bool roomFrame = false;
    int elevModel = 0;
    float stepsDeg[16] = {};
    int nSteps = 0;
  };

  bool start(Format f, const PointCloud& pc, const Meta& m);  // false if the cloud is empty
  void abort() { phase_ = Phase::Idle; }
  bool active() const { return phase_ != Phase::Idle; }
  // Writes the next line (with '\n') into buf; returns its length, 0 when finished.
  size_t nextLine(char* buf, size_t cap);

  static const char* formatName(Format f);
  size_t pointCount() const { return pc_ ? pc_->size() : 0; }

 private:
  enum class Phase : uint8_t { Idle, Begin, Header, Data, End };
  size_t headerLine(size_t i, char* buf, size_t cap) const;  // 0 = no more header lines
  size_t dataLine(size_t i, char* buf, size_t cap) const;

  const PointCloud* pc_ = nullptr;
  Format fmt_ = Format::Ply;
  Meta meta_;
  Phase phase_ = Phase::Idle;
  size_t idx_ = 0;
};

}  // namespace lidar
