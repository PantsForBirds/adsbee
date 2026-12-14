#include "board_identity.hh"

#include <cstring>

#include "comms.hh"  // Logging.

SettingsManager::DeviceIdentity BoardIdentity::identity_ = {};
bool BoardIdentity::has_identity_ = false;
uint32_t BoardIdentity::part_number_ = 0;
char BoardIdentity::part_rev_ = '\0';
uint64_t BoardIdentity::serial_number_ = SettingsManager::DeviceInfo::kSerialNumberInvalid;

bool BoardIdentity::SetBytes(const uint8_t* buf, uint16_t buf_len, uint16_t offset) {
    if ((size_t)offset + buf_len > sizeof(identity_)) {
        CONSOLE_ERROR("BoardIdentity::SetBytes", "%d Bytes at offset %d exceed the %d Byte device identity.", buf_len,
                      offset, (int)sizeof(identity_));
        return false;
    }
    memcpy((uint8_t*)&identity_ + offset, buf, buf_len);
    if (offset + buf_len < sizeof(identity_)) return true;
    has_identity_ = true;

    SettingsManager::DeviceInfo device_info;
    memcpy(device_info.part_code, identity_.part_code, SettingsManager::DeviceInfo::kPartCodeLen);
    if (!device_info.PartCodeIsValid()) {
        CONSOLE_WARNING("BoardIdentity::SetBytes", "No valid part code from the RP2040: board unknown.");
        return true;
    }
    part_number_ = device_info.GetPartNumber();
    part_rev_ = device_info.GetPartRev();
    serial_number_ = device_info.GetSerialNumber();
    CONSOLE_INFO("BoardIdentity::SetBytes", "%s, part number %lu rev %c.", ProductName(), (unsigned long)part_number_,
                 part_rev_);
    return true;
}
