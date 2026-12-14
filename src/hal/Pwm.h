#pragma once
// Thin LEDC wrapper that builds on Arduino-ESP32 2.x (ledcSetup/ledcAttachPin) and 3.x (ledcAttachChannel).
#include <Arduino.h>

namespace hal {

class PwmChannel {
 public:
  bool begin(int pin, int channel, uint32_t freqHz, uint8_t bits) {
    pin_ = pin;
    ch_ = channel;
    maxDuty_ = (1UL << bits) - 1UL;
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
    ok_ = ledcAttachChannel(pin, freqHz, bits, channel);
#else
    ledcSetup(channel, freqHz, bits);
    ledcAttachPin(pin, channel);
    ok_ = true;
#endif
    write(0);
    return ok_;
  }

  void write(uint32_t duty) {
    if (!ok_) return;
    if (duty > maxDuty_) duty = maxDuty_;
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcWrite(pin_, duty);
#else
    ledcWrite(ch_, duty);
#endif
  }

  uint32_t maxDuty() const { return maxDuty_; }
  bool ok() const { return ok_; }

 private:
  int pin_ = -1, ch_ = 0;
  uint32_t maxDuty_ = 0;
  bool ok_ = false;
};

}  // namespace hal
