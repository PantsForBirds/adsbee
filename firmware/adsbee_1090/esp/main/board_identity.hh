#pragma once

#include <cstdint>

#include "settings.hh"

/**
 * Which ADSBee 1090 family board this is, from the device identity the RP2040 sends. Valid once adsbee_server.Init()
 * has returned. The same ESP32 image runs on every board of the family; board-specific behaviour checks these at run
 * time (see also HardwareCapabilities for the PSRAM check).
 */
class BoardIdentity {
   public:
    // Called by ObjectDictionary::SetBytes() with each bounds-checked chunk of the device identity.
    static void SetBytes(const uint8_t* buf, uint16_t buf_len, uint16_t offset);

    // True once the RP2040 sent the whole device identity.
    static bool HasIdentity() { return has_identity_; }
    // Unique ID, part code and OTA keys, for auto-update and swarm.
    static const SettingsManager::DeviceIdentity& Identity() { return identity_; }

    // True if the RP2040 sent a valid part code.
    static bool IsKnown() { return part_number_ != 0; }
    static uint32_t PartNumber() { return part_number_; }
    static char PartRev() { return part_rev_; }
    // SettingsManager::DeviceInfo::kSerialNumberInvalid if unknown.
    static uint64_t SerialNumber() { return serial_number_; }
    // E.g. "ADSBee 1090U"; "ADSBee" if unknown.
    static const char* ProductName() { return SettingsManager::DeviceInfo::ProductName(part_number_); }

    // The one run-time check for the ADSBee Winglet: its code (winglet/) runs only when this is true.
    static bool IsWinglet() { return part_number_ == SettingsManager::DeviceInfo::kPNADSBeeWinglet; }

   private:
    static SettingsManager::DeviceIdentity identity_;
    static volatile bool has_identity_;  // Written in the SPI task, read by others.
    static uint32_t part_number_;
    static char part_rev_;
    static uint64_t serial_number_;
};
