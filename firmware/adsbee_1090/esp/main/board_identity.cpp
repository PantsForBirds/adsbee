#include "board_identity.hh"

#include <cstring>

#include "comms.hh"  // Logging.

uint32_t BoardIdentity::part_number_ = 0;
char BoardIdentity::part_rev_ = '\0';
uint64_t BoardIdentity::serial_number_ = SettingsManager::DeviceInfo::kSerialNumberInvalid;

void BoardIdentity::Store(const char* part_code) {
    SettingsManager::DeviceInfo device_info;
    memcpy(device_info.part_code, part_code, SettingsManager::DeviceInfo::kPartCodeLen);
    if (!device_info.PartCodeIsValid()) {
        CONSOLE_WARNING("BoardIdentity::Store", "No valid part code from the RP2040: board unknown.");
        return;
    }
    part_number_ = device_info.GetPartNumber();
    part_rev_ = device_info.GetPartRev();
    serial_number_ = device_info.GetSerialNumber();
    CONSOLE_INFO("BoardIdentity::Store", "%s, part number %lu rev %c.", ProductName(), (unsigned long)part_number_,
                 part_rev_);
}
