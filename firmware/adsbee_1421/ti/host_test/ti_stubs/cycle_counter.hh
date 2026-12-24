#pragma once

// Host stub of utils/cycle_counter.hh, which reads SysTick registers. Every reading is one microsecond later.

#include <cstdint>

namespace CycleCounter {

static constexpr uint32_t kCpuHz = 48000000u;
inline uint32_t Now() {
    static uint32_t now = 0;
    return now += kCpuHz / 1000000u;
}
inline uint32_t Since(uint32_t start) { return Now() - start; }

}  // namespace CycleCounter
