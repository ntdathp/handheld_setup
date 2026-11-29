/* MID-360 + FLIR clock, classic ESP32 WROOM/DevKit, Arduino-ESP32 3.x.
 * WIRING (the labelled breakout cables supplied by the user):
 * GPIO25 -> LiDAR BROWN, "second pulse" PPS, direct 3.3V LVTTL.
 * GPIO17 TX -> LiDAR WHITE, "GPS input", UART 9600 8N1.
 * ESP32 GND -> LiDAR BLACK, "Ground".
 * Do NOT route these signals through the Horizon Converter 2.0.
 * GPIO26 -> FLIR BFS-U3-51S5C-C pin1/Line3, RED on this cable.
 * GPIO27 -> Jetson A603 W8 physical pin29 input, direct 3.3V test mirror.
 * Use a common GND (e.g. A603 W8 pin30); verify pinmux/input before wiring.
 * GPIO27 is spare in this sketch; confirm it is free on your actual board.
 * ESP32 GND -> FLIR pin6/GND, BLACK on this cable.
 * These cable colours differ from the standard FLIR/MID-360 assemblies.
 * Match the printed pin/function labels, not a different cable's colours.
 * Never connect camera auxiliary power to an ESP32 output.
 * MID-360 needs its own suitable power supply, not power from a GPIO.
 *
 * 1 Hz PPS (20 ms high), 10 Hz camera trigger (1 ms high), same ISR timer.
 * GPIO26 and GPIO27 rise/fall in the SAME GPIO register write, including
 * stop/fault clears. The mirror adds no timer, event or serial traffic.
 * CORE 0: pinned pulse owner task allocates the timer/interrupt, then sleeps.
 * CORE 1: Arduino setup/loop handle USB commands, events and GPS UART/GPRMC.
 * Shared clock state and the event ring use an SMP critical section.
 * Adds synthetic GPRMC after each PPS. This is a time-source emulator,
 * NOT a GPS receiver, position fix, or UTC-disciplined oscillator.
 * RMC position fields are dummy values; never use them as navigation data.
 *
 * HOST PROTOCOL (USB 115200): payload*CRC16_HEX\n, CRC16-CCITT-FALSE.
 * Q,id -> R,id,rx_esp_us,tx_esp_us (same as original).
 * A,id,target_esp_us,epoch_seconds -> A,id,target_esp_us
 *   NEW REQUIRED FOURTH FIELD: Unix seconds assigned to first PPS.
 *   target must be 0.2..10s ahead in esp_timer_get_time() clock.
 *   epoch range: 2000-01-01 .. 2099-12-31. Old 3-field A gets F,5.
 *   The first edge is on the first 1ms timer tick at/after target:
 *   use the returned P event's actual edge time, not target, for mapping.
 * K,id keeps the session alive; send at least once a second (timeout 3s).
 * X stops outputs. P/T event formats and CRC are unchanged.
 * HELLO,2,10 indicates the new arm-command protocol.
 * F,1 queue overflow; F,2 heartbeat timeout; F,3 start out of range;
 * F,4 timer failure; F,5 invalid/missing epoch; F,6 RMC too late/error.
 * F,7 timer deadline missed (>500 us from the active 1ms schedule).
 * F,8 wrong CPU core for pulse interrupts or Serial processing.
 *
 * Host workflow: Q exchange -> choose future target and matching epoch ->
 * A with four fields -> K every second -> X to stop. No auto-start.
 * All sensors must use the SAME chosen epoch. A made-up epoch is allowed
 * for relative experiments but is not wall-clock/ROS system time.
 * Camera frame n should be associated with its T event, then stamped:
 * epoch_seconds + (T.us - first_P.us)/1e6 (nominally n/10 seconds).
 * Requires host-side frame/event matching; detect missing frames/triggers.
 * This file does not modify a FLIR ROS driver or rewrite camera timestamps.
 *
 * ROS: use Livox-SDK2 + livox_ros_driver2, MID360 configuration/launch.
 * UART sync needs no host GPRMC forwarding. Stop PTP master when testing
 * this mode: PTP has priority over GPS. Verify GPS in Livox Viewer or
 * raw packet timestamp_type==2 before recording; discard startup data.
 * PPS aligns time; it does not trigger a LiDAR scan start.
 * Confirm PPS/trigger widths and jitter on an oscilloscope before use.
 * Compile and host-test results are recorded in BUILD_VERIFICATION.json.
 * Physical pulse widths/jitter and LiDAR GPS lock still require hardware checks.
 * References:
 * https://livox-wiki-en.readthedocs.io/en/latest/tutorials/new_product/common/time_sync.html
 * https://github.com/Livox-SDK/livox_ros_driver2
 */
#include <Arduino.h>
#include <esp_arduino_version.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/semphr.h>
#include <time.h>
#include "soc/soc.h"
#include "soc/gpio_reg.h"
#if !defined(CONFIG_IDF_TARGET_ESP32)
#error "Select classic ESP32 Dev Module / WROOM-32, Arduino-ESP32 3.x"
#endif
#if ESP_ARDUINO_VERSION_MAJOR < 3
#error "This sketch requires Arduino-ESP32 3.x timer APIs"
#endif
#if defined(CONFIG_FREERTOS_UNICORE) && CONFIG_FREERTOS_UNICORE
#error "This sketch requires a dual-core ESP32 WROOM-32"
#endif
#if ARDUINO_RUNNING_CORE != 1
#error "Select Tools > Arduino Runs On > Core 1"
#endif
static_assert(sizeof(time_t) >= 8, "64-bit time_t is required for the 2000..2099 epoch range");

constexpr uint32_t PPS = 1UL << 25, CAM = 1UL << 26, CAM_TEST = 1UL << 27;
constexpr uint32_t CAMERA_OUTPUTS = CAM | CAM_TEST;
constexpr uint32_t ALL_OUTPUTS = PPS | CAMERA_OUTPUTS;
constexpr unsigned QUEUE_SIZE = 128;
constexpr BaseType_t PULSE_CORE = 0, SERIAL_CORE = 1;
HardwareSerial gpsSerial(1);
uint64_t sessionEpoch = 0; // Set in loop context, constant while armed.
struct Edge { char kind; uint32_t session, index, second; uint64_t us; };
bool sendRmc(const Edge &event); // Keep Arduino's generated prototypes after this type.
Edge queueEdges[QUEUE_SIZE];
volatile unsigned head = 0, tail = 0;
volatile bool active = false;
volatile uint8_t fault = 0;
volatile uint64_t startUs = 0, keepUs = 0;
volatile uint64_t nextTickUs = 0;
volatile uint32_t sessionId = 0, phase = 0, secondId = 0, frameId = 0;
portMUX_TYPE stateMux = portMUX_INITIALIZER_UNLOCKED;
hw_timer_t *timer = nullptr;
TaskHandle_t pulseTaskHandle = nullptr;
SemaphoreHandle_t pulseReadySemaphore = nullptr;
volatile int pulseIsrCore = -1;
volatile uint8_t pulseStartupFault = 4;

void IRAM_ATTR pushEdge(char kind, uint32_t index, uint64_t us) {
  unsigned next = (head + 1) % QUEUE_SIZE;
  if (next == tail) { fault = 1; active = false; return; }
  queueEdges[head] = {kind, sessionId, index, secondId, us};
  head = next;
}

void IRAM_ATTR tick() {
  const BaseType_t currentCore = xPortGetCoreID();
  portENTER_CRITICAL_ISR(&stateMux);
  pulseIsrCore = currentCore;
  if (!active) { portEXIT_CRITICAL_ISR(&stateMux); return; }
  if (currentCore != PULSE_CORE) {
    fault = 8; active = false;
    REG_WRITE(GPIO_OUT_W1TC_REG, ALL_OUTPUTS);
    portEXIT_CRITICAL_ISR(&stateMux); return;
  }
  const uint64_t now = esp_timer_get_time();
  if (now - keepUs > 3000000ULL) {
    fault = 2; active = false;
    REG_WRITE(GPIO_OUT_W1TC_REG, ALL_OUTPUTS);
    portEXIT_CRITICAL_ISR(&stateMux); return;
  }
  if (now < startUs) { portEXIT_CRITICAL_ISR(&stateMux); return; }
  // Counting callbacks alone silently stretches the clock if an alarm is missed.
  // Anchor the expected schedule once and fail closed instead of catching up.
  if (!nextTickUs) {
    if (now - startUs > 1500) {
      fault = 7; active = false;
      REG_WRITE(GPIO_OUT_W1TC_REG, ALL_OUTPUTS);
      portEXIT_CRITICAL_ISR(&stateMux); return;
    }
    nextTickUs = now;
  }
  if (now > nextTickUs + 500 || now + 500 < nextTickUs) {
    fault = 7; active = false;
    REG_WRITE(GPIO_OUT_W1TC_REG, ALL_OUTPUTS);
    portEXIT_CRITICAL_ISR(&stateMux); return;
  }
  nextTickUs = nextTickUs + 1000;
  uint32_t set = 0, clear = 0;
  if (phase == 0) set |= PPS;
  if (phase == 20) clear |= PPS;
  if (phase % 100 == 0) set |= CAMERA_OUTPUTS;
  if (phase % 100 == 1) clear |= CAMERA_OUTPUTS;
  if (clear) REG_WRITE(GPIO_OUT_W1TC_REG, clear);
  if (set) {
    REG_WRITE(GPIO_OUT_W1TS_REG, set);
    const uint64_t edgeUs = esp_timer_get_time();
    if (set & PPS) pushEdge('P', secondId, edgeUs);
    if (set & CAM) {
      const uint32_t index = frameId;
      frameId = index + 1;
      pushEdge('T', index, edgeUs);
    }
  }
  if (!active) REG_WRITE(GPIO_OUT_W1TC_REG, ALL_OUTPUTS);
  phase = phase + 1;
  if (phase == 1000) { phase = 0; secondId = secondId + 1; }
  portEXIT_CRITICAL_ISR(&stateMux);
}

uint16_t crc16(const char *payload, size_t size) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < size; ++i) {
    crc ^= uint16_t(uint8_t(payload[i])) << 8;
    for (int bit = 0; bit < 8; ++bit)
      crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : crc << 1;
  }
  return crc;
}

void sendLine(const char *payload) {
  Serial.printf("%s*%04X\n", payload, crc16(payload, strlen(payload)));
}

void stopClock() {
  portENTER_CRITICAL(&stateMux);
  active = false; head = 0; tail = 0; fault = 0; nextTickUs = 0;
  REG_WRITE(GPIO_OUT_W1TC_REG, ALL_OUTPUTS);
  portEXIT_CRITICAL(&stateMux);
}

// Called outside ISR; UART transmission must never run in tick().
bool sendRmc(const Edge &event) {
  if (uint64_t(esp_timer_get_time()) - event.us > 430000ULL) return false;
  time_t seconds = static_cast<time_t>(sessionEpoch + event.second);
  struct tm utc{};
  if (!gmtime_r(&seconds, &utc)) return false;
  char body[96], sentence[112];
  // A = valid for the LiDAR parser; coordinates are placeholders, not a fix.
  snprintf(body, sizeof(body),
           "GPRMC,%02d%02d%02d.00,A,0000.0000,N,00000.0000,E,0.0,0.0,%02d%02d%02d,,,A",
           utc.tm_hour, utc.tm_min, utc.tm_sec,
           utc.tm_mday, utc.tm_mon + 1, (utc.tm_year + 1900) % 100);
  uint8_t checksum = 0;
  for (const char *p = body; *p; ++p) checksum ^= uint8_t(*p);
  int count = snprintf(sentence, sizeof(sentence), "$%s*%02X\r\n", body, checksum);
  if (count <= 0 || size_t(count) >= sizeof(sentence)) return false;
  return gpsSerial.write(reinterpret_cast<const uint8_t *>(sentence), count) == size_t(count);
}

// Decimal protocol fields must not accept signs, suffixes or integer overflow.
bool readUnsigned(const char *&cursor, uint64_t maximum, uint64_t &value) {
  if (*cursor < '0' || *cursor > '9') return false;
  uint64_t parsed = 0;
  while (*cursor >= '0' && *cursor <= '9') {
    unsigned digit = unsigned(*cursor - '0');
    if (parsed > (maximum - digit) / 10) return false;
    parsed = parsed * 10 + digit;
    ++cursor;
  }
  value = parsed;
  return true;
}

void command(char *line, uint64_t rxUs) {
  char *star = strchr(line, '*');
  if (!star || strlen(star + 1) != 4) return;
  uint16_t crc = crc16(line, star - line);
  unsigned supplied = 0;
  for (unsigned i = 1; i <= 4; ++i) {
    char c = star[i];
    unsigned digit;
    if (c >= '0' && c <= '9') digit = c - '0';
    else if (c >= 'a' && c <= 'f') digit = c - 'a' + 10;
    else if (c >= 'A' && c <= 'F') digit = c - 'A' + 10;
    else return;
    supplied = (supplied << 4) | digit;
  }
  if (supplied != crc) return;
  *star = 0;
  char out[160]; uint64_t id = 0, target = 0;
  if (line[0] == 'Q' && line[1] == ',') {
    const char *cursor = line + 2;
    if (!readUnsigned(cursor, UINT32_MAX, id) || *cursor) return;
    uint64_t txUs = esp_timer_get_time();
    snprintf(out, sizeof(out), "R,%u,%llu,%llu", unsigned(id),
             (unsigned long long)rxUs, (unsigned long long)txUs);
    sendLine(out);
  } else if (line[0] == 'A' && line[1] == ',') {
    uint64_t epoch = 0;
    const char *cursor = line + 2;
    if (!readUnsigned(cursor, UINT32_MAX, id) || *cursor++ != ',' ||
        !readUnsigned(cursor, UINT64_MAX, target) || *cursor++ != ',' ||
        !readUnsigned(cursor, 4102444799ULL, epoch) || *cursor || epoch < 946684800ULL) {
      sendLine("F,5"); return;
    }
    uint64_t now = esp_timer_get_time();
    if (target < now + 200000 || target > now + 10000000) {
      sendLine("F,3"); return;
    }
    stopClock();
    gpsSerial.flush(); // Finish any previous session sentence before rearming.
    sessionEpoch = epoch;
    portENTER_CRITICAL(&stateMux);
    sessionId = id; startUs = target; keepUs = now;
    phase = 0; secondId = 0; frameId = 0; fault = 0; active = true;
    portEXIT_CRITICAL(&stateMux);
    snprintf(out, sizeof(out), "A,%u,%llu", unsigned(id), (unsigned long long)target); sendLine(out);
  } else if (line[0] == 'K' && line[1] == ',') {
    const char *cursor = line + 2;
    if (!readUnsigned(cursor, UINT32_MAX, id) || *cursor) return;
    portENTER_CRITICAL(&stateMux);
    if (id == sessionId) keepUs = esp_timer_get_time();
    portEXIT_CRITICAL(&stateMux);
  } else if (strcmp(line, "X") == 0) {
    stopClock(); sendLine("X");
  }
}

// External interrupts are allocated on the calling core. All timer operations
// stay in this pinned task so the ISR belongs to core 0, not Arduino's core 1.
void pulseCoreTask(void *argument) {
  uint8_t startupFault = 4;
  if (xPortGetCoreID() != PULSE_CORE) {
    startupFault = 8;
  } else {
    timer = timerBegin(1000000);
    if (timer) {
      timerAttachInterrupt(timer, &tick);
      timerAlarm(timer, 1000, true, 0);
      const TickType_t started = xTaskGetTickCount();
      int observedCore = -1;
      for (;;) {
        portENTER_CRITICAL(&stateMux);
        observedCore = pulseIsrCore;
        portEXIT_CRITICAL(&stateMux);
        if (observedCore >= 0 || xTaskGetTickCount() - started >= pdMS_TO_TICKS(100)) break;
        vTaskDelay(1);
      }
      if (observedCore == PULSE_CORE) startupFault = 0;
      else if (observedCore >= 0) startupFault = 8;
    }
  }
  pulseStartupFault = startupFault;
  xSemaphoreGive(static_cast<SemaphoreHandle_t>(argument));
  // Hardware interrupts continue while the owner task is suspended; no busy loop.
  for (;;) vTaskSuspend(nullptr);
}

void startupFailure(uint8_t code) {
  stopClock();
  char out[16];
  snprintf(out, sizeof(out), "F,%u", unsigned(code));
  sendLine(out);
  for (;;) delay(100);
}

void setup() {
  Serial.begin(115200);
  // Preload LOW before enabling the drivers; reset/boot still needs board checks.
  REG_WRITE(GPIO_OUT_W1TC_REG, ALL_OUTPUTS);
  pinMode(25, OUTPUT); pinMode(26, OUTPUT); pinMode(27, OUTPUT);
  if (xPortGetCoreID() != SERIAL_CORE) startupFailure(8);
  gpsSerial.begin(9600, SERIAL_8N1, -1, 17);
  pulseIsrCore = -1;
  pulseStartupFault = 4;
  pulseReadySemaphore = xSemaphoreCreateBinary();
  if (!pulseReadySemaphore) startupFailure(4);
  if (xTaskCreatePinnedToCore(pulseCoreTask, "pulseClock", 4096, pulseReadySemaphore,
                            3, &pulseTaskHandle, PULSE_CORE) != pdPASS) {
    vSemaphoreDelete(pulseReadySemaphore);
    pulseReadySemaphore = nullptr;
    startupFailure(4);
  }
  if (xSemaphoreTake(pulseReadySemaphore, pdMS_TO_TICKS(2000)) != pdTRUE) {
    // Keep the semaphore valid: a delayed core-0 startup may still signal it.
    startupFailure(4);
  }
  // Boot-lifetime object: core 0 may still be returning from xSemaphoreGive.
  // Do not free the handshake queue from the receiving core.
  if (pulseStartupFault) startupFailure(pulseStartupFault);
  sendLine("HELLO,2,10");
}

void loop() {
  static char input[160]; static size_t length = 0; static bool discard = false;
  // Bound input processing so an unsolicited serial flood cannot starve events.
  for (unsigned n = 0; n < 160 && Serial.available(); ++n) {
    char c = Serial.read();
    if (c == '\n') {
      if (!discard) { input[length] = 0; command(input, esp_timer_get_time()); }
      length = 0; discard = false;
    } else if (c != '\r' && !discard) {
      if (length < sizeof(input) - 1) input[length++] = c;
      else { length = 0; discard = true; }
    }
  }
  Edge event{}; bool available = false; uint8_t failure;
  portENTER_CRITICAL(&stateMux);
  failure = fault; fault = 0;
  if (tail != head) {
    event = queueEdges[tail]; tail = (tail + 1) % QUEUE_SIZE; available = true;
  }
  portEXIT_CRITICAL(&stateMux);
  char out[160];
  if (failure) {
    stopClock();
    snprintf(out, sizeof(out), "F,%u", failure); sendLine(out);
    return;
  }
  if (available) {
    if (event.kind == 'P' && !sendRmc(event)) {
      stopClock(); sendLine("F,6"); return;
    }
    snprintf(out, sizeof(out), "%c,%u,%u,%u,%llu", event.kind,
             unsigned(event.session), unsigned(event.index), unsigned(event.second), (unsigned long long)event.us);
    sendLine(out);
  }
  delay(1);
}
