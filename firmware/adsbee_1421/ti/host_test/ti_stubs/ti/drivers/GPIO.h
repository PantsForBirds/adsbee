#pragma once

// Host stub: the part of the TI GPIO driver that the LR2021 driver uses (test_lr2021_drain.cc implements it).

#include <cstdint>

enum : uint32_t {
    GPIO_CFG_NO_DIR = 0,
    GPIO_CFG_INPUT_INTERNAL = 0,
    GPIO_CFG_OUTPUT_INTERNAL = 0,
    GPIO_CFG_IN_INT_NONE = 0,
    GPIO_CFG_PULL_UP_INTERNAL = 0,
    GPIO_CFG_PULL_DOWN_INTERNAL = 0,
    GPIO_CFG_OUT_STR_MED = 0,
    GPIO_CFG_OUT_HIGH = 0,
    GPIO_CFG_OUT_LOW = 0,
};

unsigned GPIO_read(uint_least8_t index);
void GPIO_write(uint_least8_t index, unsigned value);
void GPIO_enableInt(uint_least8_t index);
void GPIO_disableInt(uint_least8_t index);
void GPIO_clearInt(uint_least8_t index);
int GPIO_setConfig(uint_least8_t index, uint32_t config);
int GPIO_resetConfig(uint_least8_t index);
