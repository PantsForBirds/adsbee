#include "board_identity.hh"

#include <cstring>

#include "auto_update_manager.hh"
#include "comms.hh"  // Logging.

uint32_t BoardIdentity::part_number_ = 0;
char BoardIdentity::part_rev_ = '\0';
uint64_t BoardIdentity::serial_number_ = SettingsManager::DeviceInfo::kSerialNumberInvalid;

void BoardIdentity::Detect() {
    AutoUpdatePlatform::Identity identity;
    bool ok = auto_update_manager.GetIdentity(identity);
    // Keep nothing of the OTA keys (as SwarmManager::GetIdentity() does): neither the RP2040's reply nor our copy.
    object_dictionary.device_identity_valid = false;
    memset(&object_dictionary.device_identity, 0, sizeof(object_dictionary.device_identity));
    SettingsManager::DeviceInfo device_info;
    if (ok) memcpy(device_info.part_code, identity.part_code, SettingsManager::DeviceInfo::kPartCodeLen);
    memset(&identity, 0, sizeof(identity));
    if (!ok || !device_info.PartCodeIsValid()) {
        CONSOLE_WARNING("BoardIdentity::Detect", "No valid part code from the RP2040: board unknown.");
        return;
    }
    part_number_ = device_info.GetPartNumber();
    part_rev_ = device_info.GetPartRev();
    serial_number_ = device_info.GetSerialNumber();
    CONSOLE_INFO("BoardIdentity::Detect", "%s, part number %lu rev %c.", ProductName(), (unsigned long)part_number_,
                 part_rev_);
}
