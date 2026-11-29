#pragma once
#include "FreeRTOS.h"
inline SemaphoreHandle_t xSemaphoreCreateBinary() {
  if (fakeSemaphoreFails) return nullptr;
  fakeReadySemaphore = {};
  return &fakeReadySemaphore;
}
inline BaseType_t xSemaphoreGive(SemaphoreHandle_t semaphore) { semaphore->given = true; return pdTRUE; }
inline BaseType_t xSemaphoreTake(SemaphoreHandle_t semaphore, TickType_t) {
  return !fakeReadyTimesOut && semaphore->given ? pdTRUE : pdFALSE;
}
inline void vSemaphoreDelete(SemaphoreHandle_t semaphore) { semaphore->deleted = true; }
