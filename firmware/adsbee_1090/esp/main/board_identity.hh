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
     * (the SPI link) and before the main loop. Blocks up to AutoUpdateManager::kIdentityTimeoutMs. Without a valid
     * answer the board stays unknown (IsWinglet() false) and Poll() retries.
     */
    static void Detect();

    /**
     * Main loop: while the board is unknown after Detect(), asks the RP2040 again without blocking (the request is sent,
     * the answer is picked up on a later pass), up to kMaxRetries times with growing gaps (5 s, 10 s, 20 s, 40 s, 60 s,
     * 60 s: ~3 min). Each failed try is counted (ESP32Health kSiteBoardIdentity). Returns true on the pass the board
     * became known, so the caller can start board-specific code late (t-0532: a late or failed read at boot used to
     * leave an ADSBee Winglet without its UI until the next reset).
     */
    static bool Poll(uint32_t now_ms);
    static constexpr int kMaxRetries = 6;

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
    // Keeps the part number, revision and serial from a part code; false if the code is invalid.
    static bool Apply(const char* part_code);

    static uint32_t part_number_;
    static char part_rev_;
    static uint64_t serial_number_;
};
