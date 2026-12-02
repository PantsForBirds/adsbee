#pragma once
// ESP32 self-tests run on request from the RP2040 (AT+ESP32_TEST, ObjectDictionary kAddrESP32Test), in their own
// low-priority task so they also run while the main loop is stuck. Results go to the console (CONSOLE_WARNING /
// CONSOLE_ERROR). Any board; nothing here touches the buzzer or any other peripheral.
//
// FLASH_RAM[,<cycles>[,<psram_kb>]]: fills PSRAM (default 256 KB) and internal RAM (16 KB) with a pattern, checks heap
// integrity, then does <cycles> (default 20, max 500) NVS writes + commits of one scratch key (namespace "esp_selftest")
// and re-checks the pattern after each one. FAIL names the cycle, the first changed address and value, and whether the
// changed bytes look like text (flash content showing up in RAM). t-0532: a flash write corrupted RAM on the Winglet.

#include "object_dictionary.hh"

namespace Esp32SelfTest {

// app_main: creates the request queue (ObjectDictionary::esp32_test_request_queue).
void Init();
// SPI task (ObjectDictionary kAddrESP32Test): queues a request, creating the test task on first use (so a board that
// never runs a test doesn't spend its 4 KB stack). False if busy or out of memory.
bool Submit(const ObjectDictionary::ESP32TestRequest& request);

}  // namespace Esp32SelfTest
