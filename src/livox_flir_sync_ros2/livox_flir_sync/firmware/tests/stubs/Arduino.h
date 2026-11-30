#pragma once
#include <cstdint>
#include <cstddef>
#include <cstdio>
#include <cstdarg>
#include <cstring>
#include <deque>
#include <string>
#include <freertos/FreeRTOS.h>

#define IRAM_ATTR
#define OUTPUT 1
#define SERIAL_8N1 0
#define CONFIG_IDF_TARGET_ESP32 1
#define ESP_ARDUINO_VERSION_MAJOR 3
#define ARDUINO_RUNNING_CORE 1
#define portMUX_INITIALIZER_UNLOCKED 0
using portMUX_TYPE = int;
#define portENTER_CRITICAL(p) ((void)(p))
#define portEXIT_CRITICAL(p) ((void)(p))
#define portENTER_CRITICAL_ISR(p) ((void)(p))
#define portEXIT_CRITICAL_ISR(p) ((void)(p))

struct HardwareSerial {
  std::string output;
  std::deque<char> incoming;
  bool fail_write = false;
  explicit HardwareSerial(int = 0) {}
  void begin(unsigned, unsigned = 0, int = -1, int = -1) { if (fakeCurrentCore != 1) fakeIoWrongCore = true; }
  void flush() { if (fakeCurrentCore != 1) fakeIoWrongCore = true; }
  size_t write(const uint8_t *bytes, size_t size) {
    if (fakeCurrentCore != 1) fakeIoWrongCore = true;
    if (fail_write) return 0;
    output.append(reinterpret_cast<const char *>(bytes), size);
    return size;
  }
  void printf(const char *format, ...) {
    if (fakeCurrentCore != 1) fakeIoWrongCore = true;
    char text[512];
    va_list args;
    va_start(args, format);
    vsnprintf(text, sizeof(text), format, args);
    va_end(args);
    output += text;
  }
  int available() const { return incoming.size(); }
  int read() {
    if (incoming.empty()) return -1;
    int value = incoming.front(); incoming.pop_front(); return value;
  }
};
extern HardwareSerial Serial;
struct hw_timer_t { unsigned frequency; int core; void (*callback)(); };
inline hw_timer_t fakeTimer;
inline bool fakeTimerFails = false, fakeTimerNoInterrupt = false;
inline int fakeForcedIsrCore = -1, fakeTimerBeginCore = -1, fakeTimerAttachCore = -1, fakeTimerAlarmCore = -1;
inline void fakeFireTimerInterrupt() {
  const int previous = fakeCurrentCore;
  fakeCurrentCore = fakeForcedIsrCore >= 0 ? fakeForcedIsrCore : fakeTimer.core;
  fakeTimer.callback();
  fakeCurrentCore = previous;
}
inline hw_timer_t *timerBegin(unsigned frequency) {
  fakeTimerBeginCore = fakeCurrentCore;
  if (fakeTimerFails) return nullptr;
  fakeTimer = {frequency, fakeCurrentCore, nullptr}; return &fakeTimer;
}
inline void timerAttachInterrupt(hw_timer_t *timer, void (*callback)()) {
  fakeTimerAttachCore = fakeCurrentCore; timer->callback = callback; timer->core = fakeCurrentCore;
}
inline void timerAlarm(hw_timer_t *, uint64_t, bool, uint64_t) {
  fakeTimerAlarmCore = fakeCurrentCore;
  if (!fakeTimerNoInterrupt) fakeFireTimerInterrupt();
}
void recordPinMode(int pin, int mode);
inline void pinMode(int pin, int mode) { recordPinMode(pin, mode); }
inline void delay(unsigned ms) { if (ms == 100) throw FakeStartupStopped{}; }
inline void resetFakeHardware() {
  resetFakeRtos();
  fakeTimerFails = fakeTimerNoInterrupt = false;
  fakeForcedIsrCore = fakeTimerBeginCore = fakeTimerAttachCore = fakeTimerAlarmCore = -1;
}
