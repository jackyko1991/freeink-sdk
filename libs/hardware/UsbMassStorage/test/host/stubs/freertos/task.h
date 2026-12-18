#pragma once
#include "FreeRTOS.h"

struct HostTask {
  std::mutex mutex;
  std::condition_variable notified;
  uint32_t notifications = 0;
};
using TaskHandle_t = HostTask*;

namespace hoststub {
inline thread_local HostTask* currentTask = nullptr;
}

// Tasks run forever, as on the device; the test ends with std::_Exit.
inline BaseType_t xTaskCreatePinnedToCore(void (*fn)(void*), const char*, uint32_t, void* arg, unsigned,
                                          TaskHandle_t* handle, int) {
  auto* task = new HostTask;
  *handle = task;
  std::thread([fn, arg, task] {
    hoststub::currentTask = task;
    fn(arg);
  }).detach();
  return pdTRUE;
}
inline void xTaskNotifyGive(TaskHandle_t task) {
  std::lock_guard<std::mutex> lock(task->mutex);
  ++task->notifications;
  task->notified.notify_all();
}
inline uint32_t ulTaskNotifyTake(BaseType_t clear, TickType_t ticks) {
  HostTask* task = hoststub::currentTask;
  std::unique_lock<std::mutex> lock(task->mutex);
  hoststub::waitFor(task->notified, lock, ticks, [&] { return task->notifications > 0; });
  const uint32_t value = task->notifications;
  if (value) task->notifications = clear ? 0 : value - 1;
  return value;
}
inline void vTaskDelay(TickType_t ticks) { std::this_thread::sleep_for(std::chrono::milliseconds(ticks)); }
