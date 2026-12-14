#include "drivers/I2cBus.h"

#include <esp_timer.h>

#include "config.h"

namespace drivers {

void I2cBus::begin(TwoWire& w, int sda, int scl, uint32_t hz, uint16_t timeoutMs) {
  w_ = &w;
  sda_ = sda;
  scl_ = scl;
  hz_ = hz;
  timeoutMs_ = timeoutMs;
  if (!mtx_) mtx_ = xSemaphoreCreateMutex();  // mutex: priority inheritance, so a low-priority holder cannot starve the ToF task
  w_->begin(sda_, scl_, hz_);
  w_->setClock(hz_);  // 400 kHz (kI2cClockHz), explicit
  w_->setTimeOut(timeoutMs_);
}

bool I2cBus::lock(uint32_t waitMs) {
  if (!mtx_) return false;
  const TickType_t ticks = waitMs == 0 ? 0 : (pdMS_TO_TICKS(waitMs) ? pdMS_TO_TICKS(waitMs) : 1);
  if (xSemaphoreTake(mtx_, ticks) == pdTRUE) return true;
  lockTimeouts_++;
  return false;
}

void I2cBus::unlock() {
  if (mtx_) xSemaphoreGive(mtx_);
}

bool I2cBus::recover() {
  const int64_t now = esp_timer_get_time();
  if (lastRecoverUs_ != 0 && now - lastRecoverUs_ < (int64_t)cfg::kI2cRecoverMinGapMs * 1000) return false;  // rate limit (kI2cRecoverMinGapMs)
  lastRecoverUs_ = now;
  recoveries_++;
  w_->end();  // release the pins from the I2C peripheral
  pinMode(sda_, INPUT_PULLUP);
  pinMode(scl_, OUTPUT_OPEN_DRAIN);
  digitalWrite(scl_, HIGH);
  delayMicroseconds(5);
  // A slave that lost clock sync keeps SDA low in the middle of a byte: clock it out (max 9 pulses).
  for (int i = 0; i < 9 && digitalRead(sda_) == LOW; ++i) {
    digitalWrite(scl_, LOW);
    delayMicroseconds(5);
    digitalWrite(scl_, HIGH);
    delayMicroseconds(5);
  }
  // STOP condition: SDA low -> high while SCL is high.
  pinMode(sda_, OUTPUT_OPEN_DRAIN);
  digitalWrite(sda_, LOW);
  delayMicroseconds(5);
  digitalWrite(scl_, HIGH);
  delayMicroseconds(5);
  digitalWrite(sda_, HIGH);
  delayMicroseconds(5);
  pinMode(sda_, INPUT_PULLUP);
  const bool free = digitalRead(sda_) == HIGH;
  w_->begin(sda_, scl_, hz_);
  w_->setClock(hz_);
  w_->setTimeOut(timeoutMs_);
  return free;
}

}  // namespace drivers
