#pragma once
#include <stdint.h>

namespace lidar {

// Two-axis elevation mechanism. Implemented by the servo driver (hardware) and by
// simulators in the host tests.
class IElevationActuator {
 public:
  virtual ~IElevationActuator() = default;
  virtual void setElevation(int axis, float deg) = 0;  // new target for one axis
  virtual void update(int64_t nowUs) = 0;              // advance the slew limiter
  virtual bool atTarget() const = 0;                   // both axes arrived
  virtual float elevation(int axis) const = 0;         // current (estimated) position
};

}  // namespace lidar
