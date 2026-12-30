#pragma once

#include <cstdint>

enum gpio_num_t { GPIO_NUM_0 = 0, GPIO_NUM_5 = 5, GPIO_NUM_39 = 39, GPIO_NUM_40, GPIO_NUM_41, GPIO_NUM_42 };
enum { GPIO_MODE_OUTPUT, GPIO_PULLUP_DISABLE, GPIO_PULLDOWN_DISABLE, GPIO_INTR_DISABLE, GPIO_PULLDOWN_ONLY,
       GPIO_PULLUP_ONLY, GPIO_DRIVE_CAP_MAX };
struct gpio_config_t {
    uint64_t pin_bit_mask;
    int mode, pull_up_en, pull_down_en, intr_type;
};
inline void gpio_config(const gpio_config_t*) {}
inline void gpio_set_direction(gpio_num_t, int) {}
inline void gpio_set_pull_mode(gpio_num_t, int) {}
inline void gpio_set_drive_capability(gpio_num_t, int) {}
void gpio_set_level(gpio_num_t pin, uint32_t level);
