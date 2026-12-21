#include <cstring>

#include "../application/peripherals/esp32/esp32_module.hh"
#include "gtest/gtest.h"

TEST(ESP32Module, HasPSRAMFromPartCode) {
    SettingsManager::DeviceInfo device_info;
    EXPECT_FALSE(ESP32ModuleHasPSRAM(device_info));  // Unprovisioned.
    memset(device_info.part_code, 0xFF, SettingsManager::DeviceInfo::kPartCodeLen);  // Erased EEPROM.
    EXPECT_FALSE(ESP32ModuleHasPSRAM(device_info));
    const struct {
        const char* part_code;
        bool expected;
    } cases[] = {
        {"010250002D-20250601-000001", false},  // 1090U rev D: ESP32-S3-MINI-1U-N8.
        {"010250002G-20260301-000001", false},  // 1090U rev G: -N8.
        {"010250002H-20261201-000001", true},   // 1090U rev H: -N4R2.
        {"010250002J-20270101-000001", true},   // Later 1090U revisions keep the -N4R2.
        {"010260008A-20260901-000001", false},  // Winglet rev A: -N8.
        {"010260008B-20261113-000001", true},   // Winglet rev B: -N4R2.
        {"010240002H-20240907-986541", false},  // ADSBee 1090: no PSRAM on any revision.
        {"040250001F-20250601-000001", false},  // GS3M PoE.
        {"010250007B-20260301-000001", false},  // m1090.
    };
    for (const auto& c : cases) {
        strncpy(device_info.part_code, c.part_code, SettingsManager::DeviceInfo::kPartCodeLen + 1);
        ASSERT_TRUE(device_info.PartCodeIsValid()) << c.part_code;
        EXPECT_EQ(ESP32ModuleHasPSRAM(device_info), c.expected) << c.part_code;
    }
}
