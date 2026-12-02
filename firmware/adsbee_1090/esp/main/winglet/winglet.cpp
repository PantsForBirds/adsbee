#include "winglet.hh"

#include <new>

#include "board_identity.hh"
#include "comms.hh"  // Logging.
#include "esp_heap_caps.h"
#include "esp_task_wdt.h"
#include "hardware_capabilities.hh"
#include "winglet_app.hh"

namespace Winglet {

namespace {
WingletApp* app = nullptr;  // In PSRAM, only on a Winglet.
}  // namespace

void Start() {
    if (app != nullptr || !BoardIdentity::IsWinglet()) return;
    if (!HardwareCapabilities::HasPSRAM()) {
        CONSOLE_ERROR("Winglet::Start", "No PSRAM: Winglet peripherals stay off.");
        return;
    }
    void* mem =
        heap_caps_aligned_alloc(alignof(WingletApp), sizeof(WingletApp), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (mem == nullptr) {
        CONSOLE_ERROR("Winglet::Start", "Can't allocate %u bytes of PSRAM: Winglet peripherals stay off.",
                      (unsigned)sizeof(WingletApp));
        return;
    }
    app = new (mem) WingletApp();
    app->Init(BoardIdentity::PartRev());
    // t-0532: on the ADSBee Winglet a stalled main loop is a frozen UI (screen, keys, LEDs), so the task watchdog
    // resets it instead of only warning: the panic record (AT+ESP32_REBOOT_INFO?) names the stage it was stuck in, and
    // the UI is back a few seconds later. Only the main task is watched (it subscribes on its first pass): the idle
    // tasks' starvation check, warn-only before, is dropped so a busy core can't reboot the board. Other boards keep
    // the warn-only watchdog of sdkconfig.
    const esp_task_wdt_config_t twdt = {
        .timeout_ms = CONFIG_ESP_TASK_WDT_TIMEOUT_S * 1000, .idle_core_mask = 0, .trigger_panic = true};
    if (esp_task_wdt_reconfigure(&twdt) != ESP_OK) {
        CONSOLE_ERROR("Winglet::Start", "Task watchdog reconfiguration failed: a stalled main loop only warns.");
    }
}

void Update() {
    if (app != nullptr) app->Update();
}

}  // namespace Winglet
