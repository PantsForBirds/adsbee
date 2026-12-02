#include "board_identity.hh"

#include <cstring>

#include "auto_update_manager.hh"
#include "comms.hh"  // Logging.
#include "esp32_health_monitor.hh"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

bool BoardIdentity::Detect() {
    AutoUpdatePlatform::Identity identity;
    bool ok = auto_update_manager.GetIdentity(identity);
    // Keep nothing of the OTA keys (as SwarmManager::GetIdentity() does): neither the RP2040's reply nor our copy.
    object_dictionary.device_identity_valid = false;
    memset(&object_dictionary.device_identity, 0, sizeof(object_dictionary.device_identity));
    SettingsManager::DeviceInfo device_info;
    if (ok) memcpy(device_info.part_code, identity.part_code, SettingsManager::DeviceInfo::kPartCodeLen);
    memset(&identity, 0, sizeof(identity));
    if (!ok || !device_info.PartCodeIsValid()) {
        CONSOLE_WARNING("BoardIdentity::Detect", "No valid part code from the RP2040: board unknown%s.",
                        ok ? "" : ", will retry");
        // Each unanswered read is counted (ESP32Health kSiteBoardIdentity, AT+ESP32_REBOOT_INFO? BOARD_ID; t-0532).
        if (!ok) Esp32HealthMonitor::NoteTimeout(ESP32Health::kSiteBoardIdentity);
        return ok;
    }
    Set(device_info.GetPartNumber(), device_info.GetPartRev(), device_info.GetSerialNumber());
    CONSOLE_INFO("BoardIdentity::Detect", "%s, part number %lu rev %c.", ProductName(), (unsigned long)part_number_,
                 part_rev_);
    return true;
}

void BoardIdentity::DetectWithRetry() {
    if (Detect()) return;
    xTaskCreate(
        [](void*) {
            do {
                vTaskDelay(pdMS_TO_TICKS(kRetryIntervalMs));
            } while (!Detect());
            vTaskDelete(nullptr);
        },
        "BoardIdentity", 3072, nullptr, tskIDLE_PRIORITY, nullptr);
}
