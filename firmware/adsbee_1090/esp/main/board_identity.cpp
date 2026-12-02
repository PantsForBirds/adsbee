#include "board_identity.hh"

#include <cstring>

#include "auto_update_manager.hh"
#include "comms.hh"  // Logging.
#include "esp32_health_monitor.hh"
#include "object_dictionary.hh"

uint32_t BoardIdentity::part_number_ = 0;
char BoardIdentity::part_rev_ = '\0';
uint64_t BoardIdentity::serial_number_ = SettingsManager::DeviceInfo::kSerialNumberInvalid;

namespace {
// Poll() state.
int retries = 0;
bool request_pending = false;
uint32_t request_ms = 0;
uint32_t next_try_ms = 0;
bool detect_failed = false;  // Detect() ran and found nothing: Poll() may retry
}  // namespace

bool BoardIdentity::Apply(const char* part_code) {
    SettingsManager::DeviceInfo device_info;
    memcpy(device_info.part_code, part_code, SettingsManager::DeviceInfo::kPartCodeLen);
    if (!device_info.PartCodeIsValid()) return false;
    part_number_ = device_info.GetPartNumber();
    part_rev_ = device_info.GetPartRev();
    serial_number_ = device_info.GetSerialNumber();
    CONSOLE_INFO("BoardIdentity", "%s, part number %lu rev %c.", ProductName(), (unsigned long)part_number_, part_rev_);
    return true;
}

void BoardIdentity::Detect() {
    AutoUpdatePlatform::Identity identity;
    bool ok = auto_update_manager.GetIdentity(identity);
    // Keep nothing of the OTA keys (as SwarmManager::GetIdentity() does): neither the RP2040's reply nor our copy.
    object_dictionary.device_identity_valid = false;
    memset(&object_dictionary.device_identity, 0, sizeof(object_dictionary.device_identity));
    char part_code[SettingsManager::DeviceInfo::kPartCodeLen] = {};
    if (ok) memcpy(part_code, identity.part_code, sizeof(part_code));
    memset(&identity, 0, sizeof(identity));
    if (!ok || !Apply(part_code)) {
        CONSOLE_WARNING("BoardIdentity::Detect", "No valid part code from the RP2040: board unknown, will retry.");
        Esp32HealthMonitor::NoteTimeout(ESP32Health::kSiteBoardIdentity);
        detect_failed = true;
        next_try_ms = 0;  // first retry on the first Poll() at least 5 s from now (set there)
    }
}

bool BoardIdentity::Poll(uint32_t now_ms) {
    if (!detect_failed || IsKnown()) return false;
    if (request_pending) {
        if (object_dictionary.device_identity_valid) {
            request_pending = false;
            char part_code[SettingsManager::DeviceInfo::kPartCodeLen];
            memcpy(part_code, object_dictionary.device_identity.part_code, sizeof(part_code));
            // Keep nothing of the OTA keys, as in Detect().
            object_dictionary.device_identity_valid = false;
            memset(&object_dictionary.device_identity, 0, sizeof(object_dictionary.device_identity));
            if (Apply(part_code)) return true;
        } else if (now_ms - request_ms <= AutoUpdateManager::kIdentityTimeoutMs) {
            return false;  // still waiting
        } else {
            request_pending = false;
        }
        Esp32HealthMonitor::NoteTimeout(ESP32Health::kSiteBoardIdentity);
        CONSOLE_WARNING("BoardIdentity::Poll", "Retry %d of %d: no valid part code.", retries, kMaxRetries);
    }
    if (retries >= kMaxRetries) return false;
    if (next_try_ms == 0) {
        next_try_ms = now_ms + 5000;
        return false;
    }
    if ((int32_t)(now_ms - next_try_ms) < 0) return false;
    retries++;
    uint32_t gap_ms = 5000u << retries;  // 10 s, 20 s, 40 s, then 60 s
    next_try_ms = now_ms + (gap_ms > 60000 ? 60000 : gap_ms);
    object_dictionary.device_identity_valid = false;
    request_pending = object_dictionary.RequestSCCommand(ObjectDictionary::SCCommandRequest{
        .command = ObjectDictionary::SCCommand::kCmdWriteToSlaveRequireAck,
        .addr = ObjectDictionary::Address::kAddrDeviceIdentity,
        .offset = 0,
        .len = sizeof(SettingsManager::DeviceIdentity)});
    request_ms = now_ms;
    if (!request_pending) Esp32HealthMonitor::NoteTimeout(ESP32Health::kSiteBoardIdentity);
    return false;
}
