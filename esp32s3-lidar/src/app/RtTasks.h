#pragma once
#include <stdint.h>

#include "config.h"
#include "core/SpscRing.h"
#include "core/Types.h"

namespace drivers { class TofArray; class ReedSwitch; }
namespace app { class ImuHub; }

namespace app {
namespace rt {

// Dual-core layout (core numbers / priorities / stacks in config.h):
//   core 1  loopTask (prio 1): scan engine, rotor tracker, motor, console       <- consumes tofRing()
//           ToF task (prio 3): VL53L1X polling, timestamps                      -> fills tofRing()
//   core 0  IO task  (prio 3): reed GPIO ISR attach (ISR runs on this core), MPU6050 polling + attitude filter
//           TX task  (prio 2): drains io::tx into the USB CDC
using TofRing = lidar::SpscRing<lidar::TofSample, cfg::kTofRingDepth>;
TofRing& tofRing();

struct Stats {
  volatile uint32_t tofMaxGapUs = 0;  // longest time between two ToF task wake-ups
  volatile uint32_t ioMaxGapUs = 0;   // same for the IO task (IMU cadence)
};
const Stats& stats();
struct StackFree { uint32_t tof, io, tx; };  // bytes never used so far (high-water mark); near 0 = overflow imminent
StackFree stackFree();
void clearStats();

struct Context {
  drivers::TofArray* tof;
  ImuHub* imu;
  drivers::ReedSwitch* reed;
};

bool startTxTask();                         // right after Serial.begin()
bool startSensorTasks(const Context& ctx);  // after the sensors were initialised in setup()
bool ioReady();                             // true once the IO task attached the reed ISR

}  // namespace rt
}  // namespace app
