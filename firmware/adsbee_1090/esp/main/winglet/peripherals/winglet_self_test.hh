#pragma once

#include <cstdint>

#include "peripherals/bq27427.hh"
#include "peripherals/buzzer.hh"
#include "peripherals/epd/epaper_display/Display_EPD_W21_spi.hh"
#include "peripherals/fxl6408.hh"
#include "peripherals/lsm6dsv.hh"
#include "peripherals/mmc5603.hh"
#include "peripherals/mp2722.hh"
#include "peripherals/sd_card.hh"
#include "peripherals/sensor_fusion.hh"
#include "peripherals/winglet_board.hh"
#include "peripherals/winglet_leds.hh"

// Hardware bring-up tests for Winglet boards, started with AT+WINGLET_TEST=<test>[,<args>] on the RP2040
// console. Results are printed to that console. See firmware/adsbee_1090/WINGLET_REV_B.md.
class WingletSelfTest {
   public:
    struct Peripherals {
        const WingletBoardConfig& board;
        Fxl6408& gpio_b;  // Buttons.
        Buzzer& buzzer;
        SdCard& sd;
        Mmc5603& mag;
        Lsm6dsv& imu;
        Bq27427& fuel_gauge;
        Mp2722& charger;
        DisplayEpdW21& epd;
        SensorFusion& fusion;
        WingletLeds& leds;
    };

    explicit WingletSelfTest(const Peripherals& p) : p_(p) {}

    // Runs one test. Short tests finish before returning; timed ones (SIREN, LIGHT, BUTTONS) continue in Update().
    void Run(const char* command);

    // Call every main-loop iteration. Ends timed tests and reports button changes.
    void Update(uint8_t button_bits);

    // True while LIGHT holds the front light at a fixed level (the main loop must not apply auto-brightness).
    bool FrontLightOverrideActive() const { return light_until_us_ != 0; }

   private:
    void Help();
    void Rev();
    void I2cScan();
    void Battery();
    void Mag(uint32_t num_samples);
    void Imu(uint32_t num_samples);
    void Ahrs(uint32_t duration_s);
    void Sd(uint32_t size_kb);
    void Beep(uint32_t freq_hz, uint32_t duration_ms, uint32_t volume_pct);
    void Siren(uint32_t duration_ms);
    void Light(uint32_t level_pct, uint32_t duration_s);
    void Buttons(uint32_t duration_s);
    void Epd(char* args[], int num_args);
    void Leds(char* args[], int num_args);

    const Peripherals p_;

    int64_t siren_until_us_ = 0;
    int64_t light_until_us_ = 0;
    int64_t buttons_until_us_ = 0;
    uint8_t last_button_bits_ = 0xFF;
    uint32_t button0_presses_ = 0;
};
