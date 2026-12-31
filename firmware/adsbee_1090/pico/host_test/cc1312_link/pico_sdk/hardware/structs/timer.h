#pragma once

#include <cstdint>

struct timer_hw_t {
    uint32_t timerawl;
};
inline timer_hw_t timer_stopped = {};
inline timer_hw_t* const timer_hw = &timer_stopped;  // Only the CPU usage is measured with it.
