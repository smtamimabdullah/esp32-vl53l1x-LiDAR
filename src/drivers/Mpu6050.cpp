#include "drivers/Mpu6050.h"

#include <esp_timer.h>

#include "config.h"
#include "core/Quat.h"

namespace drivers {

namespace {
constexpr uint8_t kRegSmplrtDiv = 0x19, kRegConfig = 0x1A, kRegGyroCfg = 0x1B, kRegAccelCfg = 0x1C;
constexpr uint8_t kRegAccelXout = 0x3B, kRegPwrMgmt1 = 0x6B, kRegWhoAmI = 0x75;

uint8_t rangeCode(int v, int a, int b, int c, int d) { return v == a ? 0 : v == b ? 1 : v == c ? 2 : v == d ? 3 : 1; }
}  // namespace

bool Mpu6050::writeReg(uint8_t reg, uint8_t v) {
  w_->beginTransmission(addr_);
  w_->write(reg);
  w_->write(v);
  return w_->endTransmission() == 0;
}

bool Mpu6050::probe(int64_t now) {
  {
    I2cBus::Guard g(*bus_, cfg::kBusInitWaitMs);
    if (!g) { busSkips_++; return false; }
    w_->beginTransmission(addr_);
    w_->write(kRegWhoAmI);
    if (w_->endTransmission(false) != 0) return false;
    if (w_->requestFrom(addr_, (uint8_t)1) != 1) return false;
    who_ = (uint8_t)w_->read();
    if (who_ != 0x68) return false;  // a genuine MPU6050 answers 0x68 (AD0 does not change WHO_AM_I)
    if (!writeReg(kRegPwrMgmt1, 0x01)) return false;  // leave sleep, clock from the gyro PLL
  }
  delay(5);  // PLL start-up: the bus is free meanwhile
  const uint8_t gcode = rangeCode(gyroRange_, 250, 500, 1000, 2000);
  const uint8_t acode = rangeCode(accelRange_, 2, 4, 8, 16);
  {
    I2cBus::Guard g(*bus_, cfg::kBusInitWaitMs);
    if (!g) { busSkips_++; return false; }
    if (!writeReg(kRegConfig, dlpf_ & 7) || !writeReg(kRegSmplrtDiv, 0) || !writeReg(kRegGyroCfg, (uint8_t)(gcode << 3)) ||
        !writeReg(kRegAccelCfg, (uint8_t)(acode << 3)))
      return false;
  }
  static const float gLsb[4] = {131.f, 65.5f, 32.8f, 16.4f};           // LSB per deg/s
  static const float aLsb[4] = {16384.f, 8192.f, 4096.f, 2048.f};      // LSB per g
  gScale_ = lidar::kDegToRad / gLsb[gcode];
  aScale_ = 1.f / aLsb[acode];
  consecutiveErr_ = 0;
  nextUs_ = now;
  online_ = true;
  return true;
}

bool Mpu6050::begin(I2cBus& bus, uint8_t addr, int gyroRangeDps, int accelRangeG, uint8_t dlpf, const float mount[3][3]) {
  bus_ = &bus;
  w_ = &bus.wire();
  addr_ = addr;
  gyroRange_ = gyroRangeDps;
  accelRange_ = accelRangeG;
  dlpf_ = dlpf;
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j) mount_[i][j] = mount[i][j];
  return probe((int64_t)esp_timer_get_time());
}

bool Mpu6050::poll(int64_t now, ImuSample& out) {
  if (!w_) return false;
  if (reinitReq_) {
    reinitReq_ = false;
    online_ = false;
    retryAtUs_ = 0;
  }
  if (!online_) {
    if (now < retryAtUs_) return false;
    retryAtUs_ = now + 2000000;  // re-probe every 2 s while the chip is missing
    probe(now);
    return false;
  }
  if (now < nextUs_) return false;
  nextUs_ += periodUs_;
  if (nextUs_ < now) nextUs_ = now + periodUs_;  // never try to catch up with a burst of reads

  I2cBus::Guard lk(*bus_, cfg::kBusWaitMs);
  if (!lk) {  // the ToF task owns the bus (e.g. during a sensor init): skip this sample, the device is not at fault
    busSkips_++;
    return false;
  }
  const int64_t tStart = (int64_t)esp_timer_get_time();  // sample time = start of the burst, as before
  w_->beginTransmission(addr_);
  w_->write(kRegAccelXout);
  if (w_->endTransmission(false) != 0 || w_->requestFrom(addr_, (uint8_t)14) != 14) {
    errors_++;
    while (w_->available()) w_->read();
    ++consecutiveErr_;
    if (consecutiveErr_ == 3) bus_->recover();  // SDA stuck low / controller hung: free the bus first
    if (consecutiveErr_ >= 5) {
      online_ = false;
      retryAtUs_ = now + 500000;
    }
    return false;
  }
  consecutiveErr_ = 0;
  uint8_t b[14];
  for (int i = 0; i < 14; ++i) b[i] = (uint8_t)w_->read();
  auto s16 = [&](int i) { return (int16_t)((b[i] << 8) | b[i + 1]); };
  const float a[3] = {s16(0) * aScale_, s16(2) * aScale_, s16(4) * aScale_};
  const float g[3] = {s16(8) * gScale_, s16(10) * gScale_, s16(12) * gScale_};  // bytes 6-7 are temperature
  out.tempC = (float)s16(6) / 340.0f + 36.53f;
  out.tUs = tStart;  // not `now`: the bus wait may have been long
  for (int i = 0; i < 3; ++i) {
    out.a[i] = mount_[i][0] * a[0] + mount_[i][1] * a[1] + mount_[i][2] * a[2];
    out.g[i] = mount_[i][0] * g[0] + mount_[i][1] * g[1] + mount_[i][2] * g[2];
  }
  reads_++;
  return true;
}

}  // namespace drivers
