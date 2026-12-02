#pragma once
// ADSBee Winglet peripheral I2C bus: every transaction goes through here (t-0532).
//
// - Bounded: with the driver's "wait forever" (-1) a transaction that never completes froze the main task.
// - Never continues on a desynced driver. In ESP-IDF 5.4 i2c_master, a transaction that times out returns while the
//   hardware and the ISR still run it (on the op list in the caller's stack frame and the caller's buffers), and its
//   late DONE event stays queued and completes the next transaction early. Continuing after that corrupted memory
//   (driver lists, stacks). So after a timeout the controller is reset at once and the bus is not used again until
//   the ESP32 restarts; the timeout is counted (ESP32Health kSiteI2c) and callers see ESP_ERR_INVALID_STATE.
// - Flash writes: the I2C ISR stays out of internal RAM (as for the other Winglet-only drivers, linker.lf), so while the
//   flash cache is off (NVS commit / sector erase, ~40 ms max measured; a 64 KB block erase, 2 s max per flash datasheet)
//   it is held off and runs afterwards. The timeout is longer than any flash operation, so a flash write delays a
//   transaction but never times it out (t-0545: an IRAM-safe ISR cost every ADSBee 1090 ~2.4 KB of internal RAM).
// - Costs a board without a Winglet nothing but a pointer: the bounce buffers and the mutex are allocated (PSRAM) on
//   first use. The bounce buffers keep a transaction the driver gave up on from writing into a caller's stack.
#include <cstddef>
#include <cstdint>

#include "driver/i2c_master.h"
#include "esp_err.h"

namespace WingletI2c {

// Per transaction. The longest Winglet transfer takes < 5 ms; the margin is for the ISR being held off by a flash
// operation (a 64 KB block erase takes up to 2 s by datasheet).
constexpr int kXferTimeoutMs = 3000;
constexpr size_t kMaxXferBytes = 64;

esp_err_t Transmit(i2c_master_dev_handle_t dev, const uint8_t* tx, size_t tx_len);
esp_err_t Receive(i2c_master_dev_handle_t dev, uint8_t* rx, size_t rx_len);
esp_err_t TransmitReceive(i2c_master_dev_handle_t dev, const uint8_t* tx, size_t tx_len, uint8_t* rx, size_t rx_len);

// True once a transaction has timed out: the bus is out of use until restart.
bool Disabled();

// Since boot: transactions, those over 50 ms (held off, e.g. by a flash operation) and the longest. False if the bus
// was never used (no Winglet).
bool Stats(uint32_t* transactions, uint32_t* slow, uint32_t* longest_ms);

}  // namespace WingletI2c
