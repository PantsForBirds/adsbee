#pragma once

#include <cstdint>

#include "settings.hh"

/**
 * Which ADSBee 1090 family board this is, from the part code in the RP2040's device info. Read once at boot. The same
 * ESP32 image runs on every board of the family; board-specific behaviour checks these at run time (see also
 * HardwareCapabilities for the PSRAM check).
 */
class BoardIdentity {
   public:
    /**
     * Asks the RP2040 for the device identity (one SPI request, the one the auto-updater uses) and keeps only the part
     * number, revision and serial number; the OTA keys are wiped. Call once from app_main(), after adsbee_server.Init()
     * (the SPI link) and before the main loop. Without an answer the board is unknown and IsWinglet() stays false.
     * @retval False if the RP2040 didn't answer (true for an answer without a valid part code: unprovisioned board).
     */
    static bool Detect();
    /**
     * Detect(), and while the RP2040 doesn't answer, Detect() again every kRetryIntervalMs from a background task. A
     * failed request blocks for up to 5 s, so the retries stay out of the main loop.
     */
    static void DetectWithRetry();
    static constexpr uint32_t kRetryIntervalMs = 5000;
    // Sets the identity (Detect(); host tests).
    static void Set(uint32_t part_number, char part_rev, uint64_t serial_number) {
        part_number_ = part_number;
        part_rev_ = part_rev;
        serial_number_ = serial_number;
    }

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
    static inline uint32_t part_number_ = 0;
    static inline char part_rev_ = '\0';
    static inline uint64_t serial_number_ = SettingsManager::DeviceInfo::kSerialNumberInvalid;
};
