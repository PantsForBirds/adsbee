#pragma once

// Just enough of the Pico SDK for cc1312.cc and the RP2040's half of spi_coprocessor.cpp. The test provides the clock.

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "hardware/gpio.h"

#define __force_inline inline __attribute__((always_inline))

typedef unsigned int uint;
typedef uint64_t absolute_time_t;

absolute_time_t get_absolute_time();
inline uint64_t to_us_since_boot(absolute_time_t time_us) { return time_us; }
inline uint32_t to_ms_since_boot(absolute_time_t time_us) { return time_us / 1000; }
inline void sleep_ms(uint32_t ms) {
    const absolute_time_t start_us = get_absolute_time();
    while (get_absolute_time() - start_us < ms * 1000ull) {
    }
}
