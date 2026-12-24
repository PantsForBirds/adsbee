#pragma once

#include <stdint.h>

/**
 * Converts a watchdog timeout in seconds to the CC1314 watchdog's load value.
 *
 * The watchdog counts down at the 48 MHz MCU clock / 32. Its first timeout only reloads the counter (and raises an
 * interrupt we don't use); the second one resets the chip. So the load value is half the timeout. The counter stops in
 * STANDBY (CC13x4 Technical Reference Manual SWCU194, 7.5.2.3, 7.6 and chapter 19).
 */
namespace WatchdogTimeout {

static constexpr uint32_t kClockHz = 48'000'000 / 32;
static constexpr uint32_t kNumCountdownsToReset = 2;
static constexpr uint32_t kLoadPerSec = kClockHz / kNumCountdownsToReset;

// Erasing a flash sector can't be interrupted to feed the watchdog. It takes 10 ms when new and up to 4 s after 30,000
// erases, more beyond that (CC1314R10 datasheet 7.7; a single sector lasts 60,000). Saving settings costs one erase.
static constexpr uint32_t kMinSec = 5;
static constexpr uint32_t kMaxSec = UINT32_MAX / kLoadPerSec;

// 0 turns the watchdog off.
static constexpr bool IsValid(uint32_t timeout_sec) {
    return timeout_sec == 0 || (timeout_sec >= kMinSec && timeout_sec <= kMaxSec);
}

// The nearest valid timeout. Settings can hold any value: older firmware accepted timeouts below kMinSec.
static constexpr uint32_t Clamp(uint32_t timeout_sec) {
    if (IsValid(timeout_sec)) return timeout_sec;
    return timeout_sec < kMinSec ? kMinSec : kMaxSec;
}

// timeout_sec must be valid and not 0.
static constexpr uint32_t LoadValue(uint32_t timeout_sec) { return timeout_sec * kLoadPerSec; }

}  // namespace WatchdogTimeout
