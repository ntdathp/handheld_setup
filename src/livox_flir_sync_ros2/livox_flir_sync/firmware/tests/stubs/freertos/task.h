#pragma once
#include "FreeRTOS.h"
inline BaseType_t xTaskCreatePinnedToCore(void (*entry)(void *), const char *, uint32_t stack,
                                        void *argument, unsigned, TaskHandle_t *handle, BaseType_t core) {
  fakeTaskCore = core;
  fakeTaskStackBytes = stack;
  if (fakeTaskCreateFails) return pdFALSE;
  fakePulseTask.core = core;
  *handle = &fakePulseTask;
  const int previousCore = fakeCurrentCore;
  fakeCurrentCore = core;
  try { entry(argument); }
  catch (const FakeTaskSuspended &) {}
  catch (...) { fakeCurrentCore = previousCore; throw; }
  fakeCurrentCore = previousCore;
  return pdPASS;
}
