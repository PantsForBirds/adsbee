#pragma once

#include <cstdint>
#include <cstring>

#include "object_dictionary.hh"
#include "settings.hh"

/**
 * Which ADSBee 1090 family board this is, from the part code in the RP2040's device info. The RP2040 sends it once
 * per ESP32 start (ObjectDictionary::BoardInfo), right before the settings ADSBeeServer::Init() waits for, so it is
 * set before anything reads it. The same ESP32 image runs on every board of the family; board-specific behavior
 * checks these at run time (see also HardwareCapabilities for the PSRAM check).
 */
class BoardIdentity {
   public:
    /**
     * Sets the identity from the board info the RP2040 wrote (kAddrBoardInfo). An empty or invalid part code
     * (unprovisioned board) leaves the board unknown.
     * @retval False if the write isn't one whole BoardInfo.
     */
    static bool SetFromBoardInfo(const uint8_t* buf, uint16_t len, uint16_t offset) {
        if (len != sizeof(ObjectDictionary::BoardInfo) || offset != 0) return false;
        ObjectDictionary::BoardInfo board_info;
        memcpy(&board_info, buf, sizeof(board_info));
        board_info.part_code[SettingsManager::DeviceInfo::kPartCodeLen] = '\0';
        SetFromPartCode(board_info.part_code);
        return true;
    }

    // Sets the identity from a part code. False, and nothing changes, if the code is invalid.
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
