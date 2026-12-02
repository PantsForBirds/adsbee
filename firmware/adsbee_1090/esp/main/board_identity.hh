#pragma once

#include <cstdint>
#include <cstring>

#include "settings.hh"

/**
 * Which ADSBee 1090 family board this is, from the part code in the RP2040's device info. Read once at boot. The same
 * ESP32 image runs on every board of the family; board-specific behavior checks these at run time (see also
 * HardwareCapabilities for the PSRAM check).
 */
class BoardIdentity {
   public:
    static constexpr uint32_t kRequestTimeoutMs = 5000;

    /**
     * Asks the RP2040 for the key-free device identity and keeps the part code, part number, revision and serial
     * number. Call from app_main(), after adsbee_server.Init() (the SPI link). Without an answer the board is unknown and
     * IsWinglet() stays false.
     * @retval False if the RP2040 didn't answer (true for an answer without a valid part code: unprovisioned board).
     */
    static bool Detect();
    /**
     * Detect(), and while the RP2040 doesn't answer, Detect() again every kRetryIntervalMs from a background task. A
     * failed request blocks for up to 5 s, so the retries stay out of the main loop.
     */
    static void DetectWithRetry();
    static constexpr uint32_t kRetryIntervalMs = 5000;

    /**
     * Asks the RP2040 for the device identity and copies it to `identity`. Without keys only the unique ID and part
     * code are sent. The shared reply buffer in the object dictionary is wiped before this returns, so the OTA keys
     * are held only by the caller (the auto-updater). One request at a time (Detect() may retry from its own task).
     * Blocks for up to kRequestTimeoutMs.
     */
    static bool Request(SettingsManager::DeviceIdentity& identity, bool with_keys);

    // Sets the identity from a part code (Detect(); host tests). False, and nothing changes, if the code is invalid.
    static bool SetFromPartCode(const char* part_code) {
        SettingsManager::DeviceInfo device_info;
        strncpy(device_info.part_code, part_code, SettingsManager::DeviceInfo::kPartCodeLen);
        if (!device_info.PartCodeIsValid()) return false;
        strncpy(part_code_, device_info.part_code, SettingsManager::DeviceInfo::kPartCodeLen);
        Set(device_info.GetPartNumber(), device_info.GetPartRev(), device_info.GetSerialNumber());
        return true;
    }
    // Sets the identity (host tests).
    static void Set(uint32_t part_number, char part_rev, uint64_t serial_number) {
        part_number_ = part_number;
        part_rev_ = part_rev;
        serial_number_ = serial_number;
    }

    // True if the RP2040 sent a valid part code.
    static bool IsKnown() { return part_number_ != 0; }
    // Empty if unknown.
    static const char* PartCode() { return part_code_; }
    static uint32_t PartNumber() { return part_number_; }
    static char PartRev() { return part_rev_; }
    // SettingsManager::DeviceInfo::kSerialNumberInvalid if unknown.
    static uint64_t SerialNumber() { return serial_number_; }
    // E.g. "ADSBee 1090U"; "ADSBee" if unknown.
    static const char* ProductName() { return SettingsManager::DeviceInfo::ProductName(part_number_); }

    // The one run-time check for the ADSBee Winglet: its code (winglet/) runs only when this is true.
    static bool IsWinglet() { return part_number_ == SettingsManager::DeviceInfo::kPNADSBeeWinglet; }

   private:
    static inline char part_code_[SettingsManager::DeviceInfo::kPartCodeLen + 1] = {0};
    static inline uint32_t part_number_ = 0;
    static inline char part_rev_ = '\0';
    static inline uint64_t serial_number_ = SettingsManager::DeviceInfo::kSerialNumberInvalid;
};
