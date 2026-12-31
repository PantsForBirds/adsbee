#pragma once

// Time for the report tests: every look at the clock costs host_clock_look_us.

#include <cstdint>

inline uint64_t host_time_us = 0;
inline uint32_t host_clock_look_us = 0;
inline bool host_ms_frozen = false;  // The milliseconds stand still: reports that print times come out the same.

inline uint64_t get_time_since_boot_us() { return host_time_us += host_clock_look_us; }
inline uint32_t get_time_since_boot_ms() {
    return host_ms_frozen ? 100000 : static_cast<uint32_t>(get_time_since_boot_us() / 1000);
}
