#pragma once
#include <Arduino.h>
#include <stdint.h>

namespace drivers {

// Reed switch on a GPIO with internal pull-up. The ISR only timestamps the edge (esp_timer, 1 us),
// applies a hard debounce and pushes it into a small ring buffer, so a slow main loop (I2C reads,
// serial output) never loses or distorts a pulse time.
class ReedSwitch {
 public:
  void begin(int pin, uint32_t debounceUs, bool fallingEdge, uint32_t blankUs = 0);
  // IO task, every ms: re-enable the pin interrupt once the blanking window after the last edge is over.
  void service(int64_t nowUs);
  bool pop(int64_t& tUs);            // oldest unread debounced pulse, false if none
  bool pinLow() const;               // instantaneous level, for the status line
  uint32_t isrCount() const { return isrCount_; }        // every edge seen
  uint32_t bounceCount() const { return bounce_; }        // edges dropped by the debounce
  uint32_t overflowCount() const { return overflow_; }

 private:
  static void IRAM_ATTR isrThunk(void* arg);
  void IRAM_ATTR onEdge();

  static constexpr uint8_t kDepth = 32;  // power of two
  int pin_ = -1;
  int64_t debounceUs_ = 3000;
  volatile int64_t buf_[kDepth];
  volatile uint8_t head_ = 0, tail_ = 0;
  int64_t blankUs_ = 0;
  int activeLevel_ = 0;  // pin level while the contact is closed
  volatile int64_t edgeUs_ = 0;
  volatile bool masked_ = false;
  volatile int64_t lastUs_ = INT64_MIN / 2;
  volatile uint32_t isrCount_ = 0, bounce_ = 0, overflow_ = 0;
  portMUX_TYPE mux_ = portMUX_INITIALIZER_UNLOCKED;
};

}  // namespace drivers
