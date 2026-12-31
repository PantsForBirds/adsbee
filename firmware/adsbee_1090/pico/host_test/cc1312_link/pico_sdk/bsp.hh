#pragma once

#include "hardware/spi.h"
#include "pico/stdlib.h"
#include "settings.hh"

// The pins and clocks that cc1312.hh takes from the board support package.
struct BSP {
    spi_inst_t* copro_spi_handle = nullptr;
    uint16_t copro_spi_clk_pin = 10;
    uint16_t copro_spi_mosi_pin = 11;
    uint16_t copro_spi_miso_pin = 12;
    gpio_drive_strength copro_spi_drive_strength = GPIO_DRIVE_STRENGTH_4MA;
    bool copro_spi_pullup = false;
    bool copro_spi_pulldown = true;
    uint32_t subg_spi_clk_freq_hz = 4e6;
    uint16_t subg_enable_pin = 6;
    uint16_t subg_irq_pin = 7;
    uint16_t subg_cs_pin = 8;
    uint16_t subg_led_pin = 9;
    uint16_t subg_bootloader_backdoor_pin = 5;
    uint16_t sync_pin = 25;
    uint16_t r1090_led_pin = 15;
};

extern BSP bsp;
