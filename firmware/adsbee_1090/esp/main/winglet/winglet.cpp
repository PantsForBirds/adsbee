#include "winglet.hh"

#include <new>

#include "board_identity.hh"
#include "comms.hh"  // Logging.
#include "esp_heap_caps.h"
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
}

void Update() {
    if (app != nullptr) app->Update();
}

}  // namespace Winglet
