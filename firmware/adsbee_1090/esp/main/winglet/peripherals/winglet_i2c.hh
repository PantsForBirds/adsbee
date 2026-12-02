#pragma once
// ADSBee Winglet peripheral I2C bus: every transaction goes through here (t-0532).
//
// - Bounded: with the driver's "wait forever" (-1) a transaction that never completes froze the main task.
// - Never continues on a desynced driver. In ESP-IDF 5.4 i2c_master, a transaction that times out returns while the
//   hardware and the ISR still run it (on the op list in the caller's stack frame and the caller's buffers), and its
//   late DONE event stays queued and completes the next transaction early. Continuing after that corrupted memory
//   (driver lists, stacks). So after a timeout the controller is reset at once and the bus is not used again until
//   the ESP32 restarts; the timeout is counted (ESP32Health kSiteI2c) and callers see ESP_ERR_INVALID_STATE.
// - Flash-safe: the I2C ISR is IRAM-safe (CONFIG_I2C_ISR_IRAM_SAFE), so a flash write (NVS commit, page erase) no
//   longer holds it off long enough to time a transaction out. The driver then may only touch internal RAM: data is
//   copied through static internal bounce buffers here (callers' buffers may be in PSRAM, e.g. in WingletApp).
#include <cstddef>
#include <cstdint>

#include "driver/i2c_master.h"
#include "esp_err.h"

namespace WingletI2c {

// Per transaction. The longest Winglet transfer takes < 5 ms; with an IRAM-safe ISR nothing legitimate comes close.
constexpr int kXferTimeoutMs = 1000;
constexpr size_t kMaxXferBytes = 64;

esp_err_t Transmit(i2c_master_dev_handle_t dev, const uint8_t* tx, size_t tx_len);
esp_err_t Receive(i2c_master_dev_handle_t dev, uint8_t* rx, size_t rx_len);
esp_err_t TransmitReceive(i2c_master_dev_handle_t dev, const uint8_t* tx, size_t tx_len, uint8_t* rx, size_t rx_len);

// True once a transaction has timed out: the bus is out of use until restart.
bool Disabled();

}  // namespace WingletI2c
