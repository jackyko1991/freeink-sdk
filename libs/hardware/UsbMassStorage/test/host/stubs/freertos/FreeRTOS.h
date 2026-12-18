#pragma once
// Host stand-in for the FreeRTOS calls UsbMassStorage uses, on std threads.
// One tick is one millisecond.
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <thread>

using TickType_t = uint32_t;
using BaseType_t = int;
#define pdTRUE 1
#define pdFALSE 0
#define portMAX_DELAY UINT32_MAX
#define pdMS_TO_TICKS(ms) static_cast<TickType_t>(ms)

namespace hoststub {
// Waits for `ready` under `lock`; false on timeout. `ticks` as in FreeRTOS.
template <typename Pred>
bool waitFor(std::condition_variable& cv, std::unique_lock<std::mutex>& lock, TickType_t ticks, Pred ready) {
  if (ticks == portMAX_DELAY) {
    cv.wait(lock, ready);
    return true;
  }
  return cv.wait_for(lock, std::chrono::milliseconds(ticks), ready);
}
}  // namespace hoststub
