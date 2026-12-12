#pragma once

#include <cstdint>

#include "settings.hh"

/**
 * Which ADSBee 1090 family board this is, from the part code in the RP2040's device info. Set when the device identity
 * arrives over SPI (ObjectDictionary::SetBytes), which adsbee_server.Init() waits for: valid once Init() has returned,
 * unknown before. The same ESP32 image runs on every board of the family; board-specific behaviour checks these at run
 * time (see also HardwareCapabilities for the PSRAM check).
 */
class BoardIdentity {
   public:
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
    friend class ObjectDictionary;
    // From ObjectDictionary::SetBytes() (SPI task) when the device identity is complete. The ESP32 asks for it once, in
    // adsbee_server.Init(). An invalid part code leaves the board unknown (IsWinglet() false).
    static void Store(const char* part_code);

    static uint32_t part_number_;
    static char part_rev_;
    static uint64_t serial_number_;
};
