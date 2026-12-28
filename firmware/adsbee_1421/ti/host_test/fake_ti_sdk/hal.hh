#pragma once

// Time for host tests of code that busy-waits: every look at the clock takes 1 us.

#include <cstdint>

inline uint64_t get_time_since_boot_us() {
    static uint64_t time_us = 0;
    return time_us++;
}
inline uint32_t get_time_since_boot_ms() { return static_cast<uint32_t>(get_time_since_boot_us() / 1000); }
