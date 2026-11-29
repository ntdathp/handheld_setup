// Deterministic host checks. These do not model interrupt latency or electrical IO.
#include "Arduino.h"
#include <algorithm>
#include <iostream>
#include <stdexcept>
#include <vector>

HardwareSerial Serial;
uint64_t simulatedUs = 0;
uint32_t gpioState = 0;
struct Transition { uint64_t us; uint32_t before, after; int core; };
std::vector<Transition> transitions;
int64_t esp_timer_get_time() { return simulatedUs; }
void recordRegisterWrite(unsigned reg, uint32_t bits) {
  const uint32_t before = gpioState;
  if (reg == 1) gpioState |= bits; else gpioState &= ~bits;
  if (before != gpioState) transitions.push_back({simulatedUs, before, gpioState, fakeCurrentCore});
}

#ifdef FIRMWARE_UNDER_TEST
#include FIRMWARE_UNDER_TEST
#else
#include "../mid360_flir_clock/mid360_flir_clock.ino"
#endif

void fireTick() { fakeFireTimerInterrupt(); }

void require(bool value, const char *message) { if (!value) throw std::runtime_error(message); }
void send(const std::string &payload) {
  char packet[256];
  snprintf(packet, sizeof(packet), "%s*%04X", payload.c_str(), crc16(payload.data(), payload.size()));
  command(packet, simulatedUs);
}
void reset() {
  resetFakeHardware();
  stopClock(); fault = 0; phase = secondId = frameId = sessionId = 0;
  sessionEpoch = startUs = keepUs = simulatedUs = 0;
  gpioState = 0; transitions.clear();
  Serial = HardwareSerial(); gpsSerial = HardwareSerial(1);
  setup();
}
void arm() { send("A,42,200000,1767225600"); require(active, "ARM was not accepted"); }
void expectStartupFault(unsigned code) {
  Serial.output.clear();
  bool stopped = false;
  try { setup(); } catch (const FakeStartupStopped &) { stopped = true; }
  require(stopped, "Unsafe startup was accepted");
  require(Serial.output.find("F," + std::to_string(code) + "*") != std::string::npos, "Wrong startup fault");
  require(Serial.output.find("HELLO") == std::string::npos, "HELLO sent before successful core/IRQ startup");
  require(!active && gpioState == 0, "Failed startup left outputs active");
}
size_t lineCount(const std::string &text, char kind) {
  size_t count = 0;
  for (size_t start = 0; start < text.size();) {
    if (text[start] == kind && text[start + 1] == ',') ++count;
    size_t end = text.find('\n', start); if (end == std::string::npos) break; start = end + 1;
  }
  return count;
}
void normal_timing() {
  arm();
  for (unsigned tickIndex = 0; tickIndex < 2200; ++tickIndex) {
    simulatedUs = 200000 + uint64_t(tickIndex) * 1000;
    if (tickIndex % 1000 == 0) send("K,42");
    fireTick(); loop();
  }
  require(active && fault == 0, "Healthy clock stopped");
  require(!fakeIoWrongCore, "Serial or GPS UART ran outside core 1");
  require(lineCount(Serial.output, 'P') == 3, "Expected three PPS events");
  require(lineCount(Serial.output, 'T') == 22, "Expected 22 camera triggers");
  for (auto pin : {PPS, CAM}) {
    std::vector<uint64_t> rises, falls;
    for (const auto &event : transitions) {
      if (!(event.before & pin) && (event.after & pin)) require(event.core == 0, "Pulse edge generated outside core 0");
      if (!(event.before & pin) && (event.after & pin)) rises.push_back(event.us);
      if ((event.before & pin) && !(event.after & pin)) falls.push_back(event.us);
    }
    require(rises.size() == falls.size(), "Unterminated pulse");
    for (size_t i = 0; i < rises.size(); ++i) {
      require(falls[i] - rises[i] == (pin == PPS ? 20000 : 1000), "Wrong pulse width");
      if (i) require(rises[i] - rises[i-1] == (pin == PPS ? 1000000 : 100000), "Wrong pulse period");
    }
  }
  require(gpsSerial.output.find("$GPRMC,000000.00,A,") == 0, "Incorrect first GPS UTC second");
  require(gpsSerial.output.find("$GPRMC,000002.00,A,") != std::string::npos, "GPS UTC did not advance");
  for (size_t start = 0; start < gpsSerial.output.size();) {
    size_t end = gpsSerial.output.find("\r\n", start);
    std::string sentence = gpsSerial.output.substr(start, end - start);
    size_t star = sentence.find('*'); unsigned checksum = 0;
    for (size_t i = 1; i < star; ++i) checksum ^= uint8_t(sentence[i]);
    require(std::stoul(sentence.substr(star + 1), nullptr, 16) == checksum, "Bad NMEA checksum");
    start = end + 2;
  }
}

int main() {
  unsigned failed = 0, passed = 0;
  auto check = [&](const char *name, auto test) {
    reset();
    try { test(); ++passed; std::cout << "PASS " << name << '\n'; }
    catch (const std::exception &error) { ++failed; std::cout << "FAIL " << name << ": " << error.what() << '\n'; }
  };
  check("boot waits for ARM", [] { fireTick(); loop(); require(!active && gpioState == 0, "Boot generated pulses"); });
  check("timer allocation and first IRQ belong to core 0; IO stays on core 1", [] {
    require(fakeTaskCore == 0 && fakeTaskStackBytes == 4096, "Pulse task was not pinned to core 0");
    require(fakeTimerBeginCore == 0 && fakeTimerAttachCore == 0 && fakeTimerAlarmCore == 0, "Timer configured on wrong core");
    require(pulseIsrCore == 0 && pulseStartupFault == 0, "First IRQ did not verify core 0");
    require(!fakeReadySemaphore.deleted, "Handshake was freed before the core-0 sender was known to be finished");
    require(fakeCurrentCore == 1 && !fakeIoWrongCore, "Serial setup did not remain on core 1");
  });
  check("pulse task creation failure prevents startup", [] { fakeTaskCreateFails = true; expectStartupFault(4); });
  check("startup semaphore failure prevents startup", [] { fakeSemaphoreFails = true; expectStartupFault(4); });
  check("timer allocation failure prevents startup", [] { fakeTimerFails = true; expectStartupFault(4); });
  check("missing first IRQ prevents HELLO", [] { fakeTimerNoInterrupt = true; expectStartupFault(4); });
  check("wrong startup IRQ core prevents HELLO", [] { fakeForcedIsrCore = 1; expectStartupFault(8); });
  check("startup timeout keeps semaphore valid for a late worker", [] {
    fakeReadyTimesOut = true; expectStartupFault(4);
    require(!fakeReadySemaphore.deleted, "Semaphore was deleted while a late worker could still use it");
  });
  check("wrong Arduino task core prevents startup", [] { fakeCurrentCore = 0; expectStartupFault(8); });
  check("wrong runtime IRQ core stops both outputs", [] {
    arm(); fakeForcedIsrCore = 1; simulatedUs = 200000; fireTick();
    require(!active && fault == 8 && gpioState == 0, "Wrong-core ISR was allowed to generate pulses");
    loop(); require(Serial.output.find("F,8*") != std::string::npos, "Wrong-core fault was not reported");
  });
  check("CRC matches host protocol reference", [] { require(crc16("123456789", 9) == 0x29B1, "Wrong CRC-CCITT-FALSE"); });
  check("PPS, trigger, GPRMC timing and checksums", normal_timing);
  check("old ARM and invalid CRC are rejected", [] {
    send("A,42,200000"); require(!active && Serial.output.find("F,5*") != std::string::npos, "Old ARM accepted");
    char bad[] = "A,42,200000,1767225600*0000"; command(bad, simulatedUs); require(!active, "Bad CRC armed clock");
  });
  check("unsigned overflow in session is rejected", [] { send("A,4294967296,200000,1767225600"); require(!active, "Overflowed session was accepted"); });
  check("malformed heartbeat cannot feed watchdog", [] {
    arm(); const uint64_t previous = keepUs; simulatedUs = 12345; send("K,42garbage");
    require(keepUs == previous, "Malformed K fed watchdog");
  });
  check("malformed query is ignored", [] {
    const auto before = Serial.output; send("Q,1garbage"); require(Serial.output == before, "Malformed Q was accepted");
  });
  check("new session clears stale fault", [] {
    fault = 2; arm(); require(fault == 0, "Old watchdog fault leaked into new ARM"); loop(); require(active, "Fresh ARM stopped");
  });
  check("late timer cannot silently stretch sensor clock", [] {
    arm(); simulatedUs = 200000; fireTick(); simulatedUs += 3000; fireTick();
    require(!active && fault == 7 && gpioState == 0, "Missed timer ticks were silently counted as one");
  });
  check("late first alarm cannot silently shift epoch", [] {
    arm(); simulatedUs = 202000; fireTick(); require(!active && fault == 7 && gpioState == 0, "Late first PPS accepted");
  });
  check("bounded ISR jitter stays active", [] {
    arm();
    for (unsigned index = 0; index < 1200; ++index) {
      simulatedUs = 200000 + uint64_t(index) * 1000 + (index % 3 == 1 ? 100 : 0);
      fireTick(); loop();
    }
    require(active && fault == 0, "Small ISR jitter incorrectly stopped clock");
  });
  check("heartbeat loss lowers both outputs", [] {
    arm(); simulatedUs = 200000; fireTick(); simulatedUs = 3001000; fireTick();
    require(!active && fault == 2 && gpioState == 0, "Watchdog failed");
  });
  check("queue overflow lowers outputs and is reported", [] {
    arm();
    for (unsigned index = 0; index < 15000 && active; ++index) {
      simulatedUs = 200000 + uint64_t(index) * 1000;
      if (index % 1000 == 0) send("K,42");
      fireTick();
    }
    require(!active && fault == 1 && gpioState == 0, "Queue overflow did not stop clock");
    loop(); require(Serial.output.find("F,1*") != std::string::npos, "Overflow was not reported");
  });
  check("UART failure stops pulses", [] {
    arm(); gpsSerial.fail_write = true; simulatedUs = 200000; fireTick(); loop();
    require(!active && gpioState == 0 && Serial.output.find("F,6*") != std::string::npos, "UART failure was ignored");
  });
  check("X clears pending error and outputs", [] { fault = 2; send("X"); require(!active && fault == 0 && gpioState == 0, "X left a stale error"); });
  std::cout << passed << " passed, " << failed << " failed\n";
  return failed ? 1 : 0;
}
