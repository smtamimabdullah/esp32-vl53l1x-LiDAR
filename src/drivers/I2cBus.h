#pragma once
#include <Arduino.h>
#include <Wire.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

namespace drivers {

// One I2C controller shared by several drivers: a mutex serialises whole transactions (Wire is neither
// thread-safe nor re-entrant), waits are always bounded, and a stuck bus can be recovered.
class I2cBus {
 public:
  void begin(TwoWire& w, int sda, int scl, uint32_t hz, uint16_t timeoutMs);
  TwoWire& wire() { return *w_; }

  bool lock(uint32_t waitMs);
  void unlock();

  // Caller must hold the lock. Frees a slave that holds SDA low (9 SCL pulses + STOP) and restarts the
  // peripheral. Rate limited; returns true when SDA is released afterwards.
  bool recover();

  uint32_t recoveries() const { return recoveries_; }
  uint32_t lockTimeouts() const { return lockTimeouts_; }

  // RAII helper: `I2cBus::Guard g(bus, ms); if (!g) return;`
  class Guard {
   public:
    Guard(I2cBus& b, uint32_t waitMs) : b_(b), ok_(b.lock(waitMs)) {}
    ~Guard() { if (ok_) b_.unlock(); }
    explicit operator bool() const { return ok_; }
    Guard(const Guard&) = delete;
    Guard& operator=(const Guard&) = delete;

   private:
    I2cBus& b_;
    bool ok_;
  };

 private:
  TwoWire* w_ = nullptr;
  SemaphoreHandle_t mtx_ = nullptr;
  int sda_ = -1, scl_ = -1;
  uint32_t hz_ = 400000;
  uint16_t timeoutMs_ = 20;
  uint32_t recoveries_ = 0, lockTimeouts_ = 0;
  int64_t lastRecoverUs_ = 0;
};

}  // namespace drivers
