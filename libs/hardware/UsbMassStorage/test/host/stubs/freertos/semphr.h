#pragma once
#include "FreeRTOS.h"

struct HostSemaphore {
  std::mutex mutex;
  std::condition_variable changed;
  unsigned count;
  unsigned max;
};
using SemaphoreHandle_t = HostSemaphore*;

inline SemaphoreHandle_t xSemaphoreCreateMutex() { return new HostSemaphore{{}, {}, 1, 1}; }
inline SemaphoreHandle_t xSemaphoreCreateCounting(unsigned max, unsigned initial) {
  return new HostSemaphore{{}, {}, initial, max};
}
inline BaseType_t xSemaphoreTake(SemaphoreHandle_t s, TickType_t ticks) {
  std::unique_lock<std::mutex> lock(s->mutex);
  if (!hoststub::waitFor(s->changed, lock, ticks, [&] { return s->count > 0; })) return pdFALSE;
  --s->count;
  return pdTRUE;
}
inline BaseType_t xSemaphoreGive(SemaphoreHandle_t s) {
  std::lock_guard<std::mutex> lock(s->mutex);
  if (s->count >= s->max) return pdFALSE;
  ++s->count;
  s->changed.notify_all();
  return pdTRUE;
}
