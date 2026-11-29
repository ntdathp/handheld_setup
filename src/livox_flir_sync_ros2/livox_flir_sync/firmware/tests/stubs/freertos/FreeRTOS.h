#pragma once
#include <cstdint>
#include <cstddef>

using BaseType_t = int;
using TickType_t = uint32_t;
constexpr BaseType_t pdTRUE = 1, pdFALSE = 0, pdPASS = 1;
#define pdMS_TO_TICKS(ms) (TickType_t(ms))
constexpr TickType_t portMAX_DELAY = UINT32_MAX;
struct FakeTask { int core = -1; };
using TaskHandle_t = FakeTask *;
struct FakeSemaphore { bool given = false, deleted = false; };
using SemaphoreHandle_t = FakeSemaphore *;
struct FakeTaskSuspended {};
struct FakeStartupStopped {};
inline int fakeCurrentCore = 1;
inline TickType_t fakeRtosTicks = 0;
inline bool fakeTaskCreateFails = false, fakeSemaphoreFails = false, fakeReadyTimesOut = false;
inline int fakeTaskCore = -1;
inline uint32_t fakeTaskStackBytes = 0;
inline FakeTask fakePulseTask;
inline FakeSemaphore fakeReadySemaphore;
inline bool fakeIoWrongCore = false;
inline BaseType_t xPortGetCoreID() { return fakeCurrentCore; }
inline TickType_t xTaskGetTickCount() { return fakeRtosTicks; }
inline void vTaskDelay(TickType_t ticks) { fakeRtosTicks += ticks; }
inline void vTaskSuspend(TaskHandle_t) { throw FakeTaskSuspended{}; }
inline void resetFakeRtos() {
  fakeCurrentCore = 1; fakeRtosTicks = 0;
  fakeTaskCreateFails = fakeSemaphoreFails = fakeReadyTimesOut = fakeIoWrongCore = false;
  fakeTaskCore = -1; fakeTaskStackBytes = 0;
  fakePulseTask = {}; fakeReadySemaphore = {};
}
