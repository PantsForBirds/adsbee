#pragma once

enum gpio_drive_strength { GPIO_DRIVE_STRENGTH_2MA, GPIO_DRIVE_STRENGTH_4MA };
enum { GPIO_IN, GPIO_OUT, GPIO_FUNC_SPI };

bool gpio_get(unsigned int pin);
inline void gpio_put(unsigned int, bool) {}
inline void gpio_init(unsigned int) {}
inline void gpio_set_dir(unsigned int, bool) {}
inline void gpio_set_pulls(unsigned int, bool, bool) {}
inline void gpio_set_function(unsigned int, int) {}
inline void gpio_set_drive_strength(unsigned int, gpio_drive_strength) {}
