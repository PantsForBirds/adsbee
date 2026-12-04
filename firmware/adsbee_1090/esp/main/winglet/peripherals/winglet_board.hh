#pragma once

#include <cstdint>

#include "winglet_bsp.hh"
#include "driver/gpio.h"
#include "peripherals/fxl6408_pin_config.hh"

// Winglet hardware revision, from the revision letter in the part code (part_code[9], e.g. "010260008B-...").
enum class WingletRev : uint8_t { kRevA = 0, kRevB = 1 };

// Revision-dependent wiring and parts. Everything not listed here is identical on Rev A and Rev B.
struct WingletBoardConfig {
    WingletRev rev;
    char rev_letter;           // Letter read from the part code ('?' if missing).
    bool rev_from_part_code;   // False when the part code had no usable letter and the default was used.

    // Rev A only: FC-CO-5000 carbon monoxide sensor (ADC on GPIO1/2) and AHT20 humidity sensor (I2C 0x38).
    bool has_co_sensor;
    bool has_aht20;

    // Buzzer drive. Rev A: low-side MOSFET on GPIO21 (LEDC square wave). Rev B: NS4168 I2S class-D amplifier
    // (BCLK GPIO1, LRCLK GPIO21, SDATA GPIO2) whose CTRL pin is expander A pin 2.
    enum class BuzzerDrive : uint8_t { kLedcPwm, kI2sAmplifier } buzzer_drive;

    // Front light. Rev A: PWM on the AP3019A CTRL pin (duty = brightness, max 2 kHz). Rev B: CTRL is tied to
    // +3V3 and the PWM is RC-filtered into the FB pin, so a higher duty dims the light and 100% is "very dim",
    // not off.
    bool front_light_inverted;
    int front_light_pwm_hz;

    // microSD card-detect polarity on expander A pin 7 (100k pull-up, R48).
    bool sd_cd_active_low;

    // MMC5603 magnetometer bus. Rev B default population (R87/R88 fitted, R85/R86 not) puts it on the LSM6DSV
    // sensor hub (I2C master on SDx/SCx), so the ESP32 reaches it through the IMU over SPI.
    bool mag_on_imu_sensor_hub;

    // Rev B adds D23 between SW7 and ~USB_BOOT, so expander B pin 0 reads SW7 only and no longer sees the
    // RP2040 flash chip-select. It must stay an input: driving it low would assert ~USB_BOOT through D23.
    bool button0_isolated_from_usb_boot;

    // Battery pack (BQ27427 fuel gauge configuration).
    uint16_t battery_design_capacity_mah;
};

// Returns the configuration for a part code revision letter. Unknown letters map to Rev A: Rev B wiring on a
// Rev A board would drive I2S into the buzzer MOSFET and CO sensor pins, while Rev A wiring on Rev B is harmless
// (amplifier stays off through its CTRL pull-down) but leaves the Rev B parts untested.
const WingletBoardConfig& WingletBoardConfigForRevLetter(char rev_letter);

const char* WingletRevName(WingletRev rev);
