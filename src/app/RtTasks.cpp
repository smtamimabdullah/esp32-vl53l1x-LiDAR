#include "app/RtTasks.h"

#include <Arduino.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "app/ImuHub.h"
#include "drivers/ReedSwitch.h"
#include "drivers/TofArray.h"
#include "io/TxPipe.h"

namespace app {
namespace rt {

namespace {
TofRing g_tofRing;
Stats g_stats;
Context g_ctx{};
volatile bool g_ioReady = false;
TaskHandle_t g_hTof = nullptr, g_hIo = nullptr, g_hTx = nullptr;

inline void trackGap(int64_t& last, volatile uint32_t& maxGap) {
  const int64_t now = esp_timer_get_time();
  if (last != 0 && (uint32_t)(now - last) > maxGap) maxGap = (uint32_t)(now - last);
  last = now;
}

// ---- core 1: ToF acquisition. Nothing here waits on the USB host, the serial console or the IMU.
void tofTask(void*) {
  int64_t lastWake = 0;
  for (;;) {
    trackGap(lastWake, g_stats.tofMaxGapUs);
    lidar::TofSample s;
    for (int guard = 0; guard < 4; ++guard) {
      if (!g_ctx.tof->poll(esp_timer_get_time(), s)) break;
      g_tofRing.push(s);  // full ring = the loop is far behind; counted in overruns()
    }
    vTaskDelay(1);  // 1 tick = 1 ms (arduino-esp32: CONFIG_FREERTOS_HZ=1000); poll() does its own 2 ms per-sensor gating
  }
}

// ---- core 0: the reed ISR is attached HERE, so the GPIO interrupt service runs on core 0, away from
// the ToF task and the loop. The ISR only stamps esp_timer and writes a ring (see ReedSwitch).
void ioTask(void*) {
  g_ctx.reed->begin(cfg::kPinReed, cfg::kReedDebounceUs, cfg::kReedFallingEdge, cfg::kReedBlankUs);
  g_ioReady = true;
  int64_t lastWake = 0;
  for (;;) {
    trackGap(lastWake, g_stats.ioMaxGapUs);
    const int64_t nowUs = esp_timer_get_time();
    g_ctx.reed->service(nowUs);  // end of the reed blanking window
    g_ctx.imu->update(nowUs);
    vTaskDelay(1);  // wake every ms; Mpu6050::poll() keeps the exact 200 Hz cadence from the microsecond clock
  }
}

void txTask(void*) {
  for (;;) {
    io::tx::drain();
    vTaskDelay(1);
  }
}
}  // namespace

TofRing& tofRing() { return g_tofRing; }
const Stats& stats() { return g_stats; }
void clearStats() { g_stats.tofMaxGapUs = 0; g_stats.ioMaxGapUs = 0; }
bool ioReady() { return g_ioReady; }
StackFree stackFree() {
  auto f = [](TaskHandle_t h) { return h ? (uint32_t)uxTaskGetStackHighWaterMark(h) : 0u; };  // ESP-IDF: bytes
  return StackFree{f(g_hTof), f(g_hIo), f(g_hTx)};
}

bool startTxTask() {
  return xTaskCreatePinnedToCore(txTask, "lidar_tx", cfg::kTxTaskStack, nullptr, cfg::kTxTaskPrio, &g_hTx, cfg::kTxTaskCore) == pdPASS;
}

bool startSensorTasks(const Context& ctx) {
  g_ctx = ctx;
  const bool a = xTaskCreatePinnedToCore(ioTask, "lidar_io", cfg::kIoTaskStack, nullptr, cfg::kIoTaskPrio, &g_hIo, cfg::kIoTaskCore) == pdPASS;
  const bool b = xTaskCreatePinnedToCore(tofTask, "lidar_tof", cfg::kTofTaskStack, nullptr, cfg::kTofTaskPrio, &g_hTof, cfg::kTofTaskCore) == pdPASS;
  return a && b;
}

}  // namespace rt
}  // namespace app
