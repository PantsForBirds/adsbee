#pragma once

// The part of the TI GPIO driver that lr2021/ uses, for host tests: every input reads 0 and outputs go nowhere.

#include <cstdint>

enum GPIO_PinConfig : uint32_t {
    GPIO_CFG_NO_DIR = 0,
    GPIO_CFG_INPUT_INTERNAL = 0,
    GPIO_CFG_IN_INT_NONE = 0,
    GPIO_CFG_PULL_UP_INTERNAL = 0,
    GPIO_CFG_PULL_DOWN_INTERNAL = 0,
    GPIO_CFG_OUTPUT_INTERNAL = 0,
    GPIO_CFG_OUT_STR_MED = 0,
    GPIO_CFG_OUT_HIGH = 0,
    GPIO_CFG_OUT_LOW = 0,
};

inline void GPIO_setConfig(uint_least8_t, uint32_t) {}
inline void GPIO_resetConfig(uint_least8_t) {}
inline void GPIO_write(uint_least8_t, unsigned int) {}
inline unsigned int GPIO_read(uint_least8_t) { return 0; }
