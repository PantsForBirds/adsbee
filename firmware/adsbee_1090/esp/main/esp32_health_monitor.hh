#pragma once
// ESP32 health monitor (t-0532): main-loop stage and timing, bounded-wait timeouts, stack / heap low-water marks, and a
// panic record that survives the reset (RTC memory, then NVS). Read by the RP2040 through the object dictionary
// (kAddrESP32Health, ESP32RebootInfo): AT+DEVICE_INFO? and AT+ESP32_REBOOT_INFO?. Layouts: esp32_health.hh.
#include <cstdint>

#include "esp32_health.hh"

namespace Esp32HealthMonitor {

// app_main, first thing: remembers the main task and takes a panic record left in RTC memory by the last reset (RAM
// only). The boot count and keeping the record in NVS are done from PassDone() 60 s after boot, never during start-up.
void Init();

// Main task: the step about to run (ESP32Health::Stage). Cheap: two stores and a timer read.
void SetStage(uint8_t stage);
// Main task: a pass of the main loop finished (subscribes the main task to the task watchdog on the first pass, then
// feeds it).
void PassDone();

// A bounded wait gave up at site (any task; not from an ISR).
void NoteTimeout(uint8_t site);
// The number of timeouts noted at site since boot.
uint16_t TimeoutCount(uint8_t site);

void GetHealth(ESP32Health::Health& out);
// The last panic: this boot's reset, or an earlier one kept in NVS. valid = 0 if none was ever recorded.
void GetPanicRecord(ESP32Health::PanicRecord& out);

}  // namespace Esp32HealthMonitor
