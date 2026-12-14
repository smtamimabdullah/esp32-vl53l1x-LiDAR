#pragma once
#include <Arduino.h>
#include <Wire.h>

#include "core/Types.h"
#include "drivers/I2cBus.h"

namespace drivers {

// One IMU reading in the VEHICLE frame (mount matrix applied): gyro in rad/s, accelerometer in g.
struct ImuSample {
  int64_t tUs = 0;  // time of the I2C read (esp_timer microseconds)
  float g[3] = {};
  float a[3] = {};
  float tempC = 0.f;  // die temperature (datasheet: raw / 340 + 36.53)
};

// Minimal MPU6050 driver (register map from the datasheet): wake, set DLPF and ranges, burst-read 14 bytes.
// Every transfer runs under the I2cBus mutex with a bounded wait; failing to get the mutex is a skipped
// sample, never a device error. A failed transfer counts an error; repeated failures trigger a bus recovery
// and finally a re-probe a little later. Used from the IO task (core 0) only.
class Mpu6050 {
 public:
  bool begin(I2cBus& bus, uint8_t addr, int gyroRangeDps, int accelRangeG, uint8_t dlpf, const float mount[3][3]);
  bool poll(int64_t nowUs, ImuSample& out);  // true when a fresh sample was read
  bool online() const { return online_; }
  uint8_t whoAmI() const { return who_; }
  uint32_t reads() const { return reads_; }
  uint32_t errors() const { return errors_; }
  void setPeriodUs(uint32_t us) { periodUs_ = us; }
  uint32_t busSkips() const { return busSkips_; }
  void requestReinit() { reinitReq_ = true; }  // honoured by the next poll() (thread-safe flag)

 private:
  bool writeReg(uint8_t reg, uint8_t v);  // bus must be held
  bool probe(int64_t now);
  I2cBus* bus_ = nullptr;
  TwoWire* w_ = nullptr;
  uint8_t addr_ = 0x68, who_ = 0, dlpf_ = 3;
  int gyroRange_ = 500, accelRange_ = 4;
  float gScale_ = 1.f, aScale_ = 1.f;  // raw -> rad/s, raw -> g
  float mount_[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
  volatile bool online_ = false;
  volatile bool reinitReq_ = false;
  int64_t nextUs_ = 0, retryAtUs_ = 0;
  uint32_t periodUs_ = 5000, reads_ = 0, errors_ = 0, busSkips_ = 0;
  uint8_t consecutiveErr_ = 0;
};

}  // namespace drivers
