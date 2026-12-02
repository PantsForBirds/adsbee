#pragma once
// ADSBee Winglet: the SPI host the e-paper and the IMU share (t-0532). Both take this lock, with a timeout, before
// spi_device_acquire_bus(), which only accepts portMAX_DELAY: so the driver's acquire never waits on the other device
// and a holder that never lets go makes the next user give up (counted as ESP32Health kSiteSpiBus) instead of freezing
// the main task. Recursive: the owner may take it again.
#include <cstdint>

namespace WingletSpiBus {

constexpr uint32_t kLockTimeoutMs = 200;  // the longest holder (two e-paper RAM banks, ~10 KB) takes ~10 ms

// true when the lock is held; false after timeout_ms (the timeout is counted).
bool Lock(uint32_t timeout_ms = kLockTimeoutMs);
void Unlock();

}  // namespace WingletSpiBus
