#pragma once
// ADSBee Winglet peripheral I2C bus: one bounded timeout for every transaction and a bus reset after a timeout
// (t-0532). With the driver's "wait forever" (-1) a transaction that never completes (a slave holding SDA or SCL low,
// e.g. after the ESP32 reset in the middle of a transfer) froze the main task, the UI, the LEDs and the keys.
#include "driver/i2c_master.h"
#include "esp_err.h"

namespace WingletI2c {

// Per transaction: the longest Winglet transfer (a few bytes at 100-400 kHz plus clock stretching) takes < 5 ms.
constexpr int kXferTimeoutMs = 100;

// Wraps a transaction's result: a timeout is counted (ESP32Health kSiteI2c) and asks for a bus reset.
esp_err_t Check(esp_err_t ret);
// Main loop, between peripheral updates: resets the bus once if a transaction timed out since the last call.
void RecoverIfNeeded();

}  // namespace WingletI2c
