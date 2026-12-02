#include "board_identity.hh"

#include <cstring>

#include "comms.hh"  // Logging.
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "hal.hh"
#include "mdns.h"
#include "object_dictionary.hh"

// One request at a time: the reply lands in a single buffer in the object dictionary.
static SemaphoreHandle_t request_mutex = xSemaphoreCreateMutex();

bool BoardIdentity::Request(SettingsManager::DeviceIdentity& identity, bool with_keys) {
    uint16_t len = with_keys ? sizeof(identity) : SettingsManager::kDeviceIdentityNoKeysLen;
    identity = SettingsManager::DeviceIdentity();
    xSemaphoreTake(request_mutex, portMAX_DELAY);
    object_dictionary.device_identity_valid = false;
    bool ok = object_dictionary.RequestSCCommand(
        ObjectDictionary::SCCommandRequest{.command = ObjectDictionary::SCCommand::kCmdWriteToSlaveRequireAck,
                                           .addr = ObjectDictionary::Address::kAddrDeviceIdentity,
                                           .offset = 0,
                                           .len = len});
    uint32_t start_ms = get_time_since_boot_ms();
    while (ok && !object_dictionary.device_identity_valid) {
        if (get_time_since_boot_ms() - start_ms > kRequestTimeoutMs) {
            ok = false;
        } else {
            vTaskDelay(pdMS_TO_TICKS(50));
        }
    }
    if (ok) memcpy(&identity, &object_dictionary.device_identity, len);
    object_dictionary.device_identity_valid = false;
    memset(&object_dictionary.device_identity, 0, sizeof(object_dictionary.device_identity));
    xSemaphoreGive(request_mutex);
    if (!ok) {
        CONSOLE_ERROR("BoardIdentity::Request", "No device identity from the RP2040.");  // The macro is two statements.
    }
    return ok;
}

bool BoardIdentity::Detect() {
    SettingsManager::DeviceIdentity identity;
    if (!Request(identity, /*with_keys=*/false)) return false;
    if (!SetFromPartCode(identity.part_code)) {
        CONSOLE_WARNING("BoardIdentity::Detect", "No valid part code from the RP2040: board unknown.");
        return true;
    }
    // CommsManager::IPInit() may have set the mDNS name before the board was known.
    mdns_instance_name_set(ProductName());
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
