#pragma once

#include "settings.hh"

/**
 * True if the board's ESP32-S3 module has PSRAM (ESP32-S3-MINI-1U-N4R2): ADSBee 1090U rev H and later, Winglet rev B
 * and later. Earlier revisions and the other boards use the -N8 (no PSRAM).
 * @param[in] device_info Device info with the board's part code.
 * @retval False for an invalid part code or a board without PSRAM.
 */
inline bool ESP32ModuleHasPSRAM(SettingsManager::DeviceInfo& device_info) {
    if (!device_info.PartCodeIsValid()) return false;
    const char rev = device_info.GetPartRev();
    switch (device_info.GetPartNumber()) {
        case SettingsManager::DeviceInfo::kPNADSBee1090U:
            return rev >= 'H';
        case SettingsManager::DeviceInfo::kPNADSBeeWinglet:
            return rev >= 'B';
    }
    return false;
}
