#include "drivers/ReedSwitch.h"

#include <esp_timer.h>

namespace drivers {

void ReedSwitch::begin(int pin, uint32_t debounceUs, bool fallingEdge) {
  pin_ = pin;
  debounceUs_ = debounceUs;
  head_ = tail_ = 0;
  lastUs_ = INT64_MIN / 2;
  pinMode(pin_, INPUT_PULLUP);
  attachInterruptArg(pin_, &ReedSwitch::isrThunk, this, fallingEdge ? FALLING : RISING);
}

void IRAM_ATTR ReedSwitch::isrThunk(void* arg) { static_cast<ReedSwitch*>(arg)->onEdge(); }

void IRAM_ATTR ReedSwitch::onEdge() {
  const int64_t t = esp_timer_get_time();
  isrCount_ = isrCount_ + 1;
  if (t - lastUs_ < debounceUs_) {
    bounce_ = bounce_ + 1;
    return;
  }
  lastUs_ = t;
  portENTER_CRITICAL_ISR(&mux_);
  const uint8_t next = (uint8_t)((head_ + 1) & (kDepth - 1));
  if (next == tail_) {
    overflow_ = overflow_ + 1;
  } else {
    buf_[head_] = t;
    head_ = next;
  }
  portEXIT_CRITICAL_ISR(&mux_);
}

bool ReedSwitch::pop(int64_t& tUs) {
  bool got = false;
  portENTER_CRITICAL(&mux_);
  if (tail_ != head_) {
    tUs = buf_[tail_];
    tail_ = (uint8_t)((tail_ + 1) & (kDepth - 1));
    got = true;
  }
  portEXIT_CRITICAL(&mux_);
  return got;
}

bool ReedSwitch::pinLow() const { return digitalRead(pin_) == LOW; }

}  // namespace drivers
