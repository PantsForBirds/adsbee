#pragma once
// ADSBee Winglet: the SPI host the e-paper and the IMU share (t-0532). Both take this lock, with a timeout, before
// spi_device_acquire_bus(), which only accepts portMAX_DELAY: so the driver's acquire never waits on the other device
// and a holder that never lets go makes the next user give up (counted as ESP32Health kSiteSpiBus) instead of freezing
// the main task. Recursive: the owner may take it again.
//
// t-0579: per-user statistics (AT+WINGLET_TEST=AHRS,STATS): how often each user found the lock taken, how long it
// waited, how long it held it. Kept in the same heap block as the mutex (no static RAM beyond the one pointer).
#include <cstdint>

namespace WingletSpiBus {

constexpr uint32_t kLockTimeoutMs = 200;  // the longest holder (two e-paper RAM banks, ~10 KB) takes ~10 ms

enum User : uint8_t { kImu = 0, kEpd = 1, kNumUsers = 2 };

struct UserStats {
    uint32_t locks = 0;        // outermost Lock() calls that got the lock
    uint32_t waits = 0;        // ... of which found it held by someone else
    uint32_t timeouts = 0;     // Lock() gave up
    uint32_t wait_max_us = 0;  // longest wait for the lock
    uint64_t wait_sum_us = 0;
    uint32_t hold_max_us = 0;  // longest outermost Lock() -> Unlock()
    uint64_t hold_sum_us = 0;
};

// true when the lock is held; false after timeout_ms (the timeout is counted).
bool Lock(uint32_t timeout_ms = kLockTimeoutMs, User who = kImu);
void Unlock();

// Copy of the statistics since boot / the last ResetStats(); false before the first Lock().
bool GetStats(UserStats out[kNumUsers]);
void ResetStats();

}  // namespace WingletSpiBus
