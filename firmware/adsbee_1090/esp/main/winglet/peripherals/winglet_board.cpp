#include <new>

#include "esp_heap_caps.h"
#include "peripherals/winglet_board.hh"

namespace {

constexpr WingletBoardConfig kRevA = {
    .rev = WingletRev::kRevA,
    .rev_letter = 'A',
    .rev_from_part_code = true,
    .has_co_sensor = true,
    .has_aht20 = true,
    .buzzer_drive = WingletBoardConfig::BuzzerDrive::kLedcPwm,
    .front_light_inverted = false,
    .front_light_pwm_hz = 1000,  // AP3019A CTRL accepts at most 2 kHz.
    .sd_cd_active_low = true,    // Molex 104031-0811: DET_A shorts to grounded DET with a card inserted.
    .mag_on_imu_sensor_hub = false,
    .button0_isolated_from_usb_boot = false,
    .battery_design_capacity_mah = 5000,
};

constexpr WingletBoardConfig kRevB = {
    .rev = WingletRev::kRevB,
    .rev_letter = 'B',
    .rev_from_part_code = true,
    .has_co_sensor = false,
    .has_aht20 = false,
    .buzzer_drive = WingletBoardConfig::BuzzerDrive::kI2sAmplifier,
    .front_light_inverted = true,
    .front_light_pwm_hz = 20000,  // Well above the 159 Hz corner of the R67/C17 filter into FB.
    // SHOU HAN TF PUSH: DET (pin 9) is assumed to close to the grounded shell with a card inserted. Unconfirmed:
    // AT+WINGLET_TEST=SD prints the raw level with and without a card.
    .sd_cd_active_low = true,
    .mag_on_imu_sensor_hub = true,
    .button0_isolated_from_usb_boot = true,
    .battery_design_capacity_mah = 6700,  // 706292 semi-solid cell.
};


}  // namespace

const WingletBoardConfig& WingletBoardConfigForRevLetter(char rev_letter) {
    switch (rev_letter) {
        case 'A':
        case 'a':
            return kRevA;
        case 'B':
        case 'b':
            return kRevB;
        default: {
            // Rev A wiring under the unknown letter. Kept in PSRAM (Winglet only), not in every board's static RAM.
            static WingletBoardConfig* unknown_rev_config = nullptr;
            if (unknown_rev_config == nullptr) {
                void* p = heap_caps_malloc(sizeof(WingletBoardConfig), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
                if (p == nullptr) p = heap_caps_malloc(sizeof(WingletBoardConfig), MALLOC_CAP_8BIT);  // Host tests.
                unknown_rev_config = new (p) WingletBoardConfig(kRevA);
            }
            unknown_rev_config->rev_letter = (rev_letter >= ' ' && rev_letter <= '~') ? rev_letter : '?';
            unknown_rev_config->rev_from_part_code = false;
            return *unknown_rev_config;
        }
    }
}

const char* WingletRevName(WingletRev rev) {
    switch (rev) {
        case WingletRev::kRevA:
            return "Rev A";
        case WingletRev::kRevB:
            return "Rev B";
    }
    return "Rev ?";
}
