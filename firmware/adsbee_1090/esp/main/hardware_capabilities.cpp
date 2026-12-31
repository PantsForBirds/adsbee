#include "hardware_capabilities.hh"

#include <atomic>

#include "comms.hh"  // Logging.
#include "object_dictionary.hh"
#include "psram_alloc.hh"
#include "sdkconfig.h"

#ifdef CONFIG_SPIRAM
#include "esp_psram.h"
#endif

bool HardwareCapabilities::has_psram_ = false;
size_t HardwareCapabilities::psram_total_bytes_ = 0;

void HardwareCapabilities::Detect() {
#ifdef CONFIG_SPIRAM
    // Startup code already probed PSRAM; without it, esp_psram_is_initialized() is false.
    if (esp_psram_is_initialized()) {
        psram_total_bytes_ = heap_caps_get_total_size(MALLOC_CAP_SPIRAM);
    }
#endif
    has_psram_ = psram_total_bytes_ >= kMinPSRAMHeapBytes;

    // The static buffers moved to PSRAM: their static arena becomes internal heap. Without PSRAM they use it.
    const size_t donated_bytes = PSRAMAlloc::DonateStaticArena();
    if (donated_bytes > 0) {
        CONSOLE_INFO("HardwareCapabilities::Detect", "Buffers in PSRAM, their %lu KB static arena added to the heap.",
                     (unsigned long)(donated_bytes / 1024));
    } else if (PSRAMAlloc::StaticArenaUsedBytes() != PSRAMAlloc::StaticArenaBytes()) {
        CONSOLE_WARNING("HardwareCapabilities::Detect", "Static arena: %lu of %lu Bytes used. Update psram_alloc.cpp.",
                        (unsigned long)PSRAMAlloc::StaticArenaUsedBytes(),
                        (unsigned long)PSRAMAlloc::StaticArenaBytes());
    }

    if (has_psram_) {
        CONSOLE_INFO("HardwareCapabilities::Detect", "PSRAM detected: %lu KB heap (%lu KB free). Internal RAM: %lu KB free.",
                     (unsigned long)(psram_total_bytes_ / 1024), (unsigned long)(GetPSRAMFreeBytes() / 1024),
                     (unsigned long)(GetInternalFreeBytes() / 1024));
    } else if (psram_total_bytes_ > 0) {
        CONSOLE_WARNING("HardwareCapabilities::Detect",
                        "PSRAM detected but only %lu KB (< %lu KB), treating as no PSRAM for feature gating.",
                        (unsigned long)(psram_total_bytes_ / 1024), (unsigned long)(kMinPSRAMHeapBytes / 1024));
    } else {
        CONSOLE_INFO("HardwareCapabilities::Detect", "No PSRAM. Internal RAM: %lu KB free.",
                     (unsigned long)(GetInternalFreeBytes() / 1024));
    }
}

size_t HardwareCapabilities::GetInternalLargestFreeBlockBytes() {
    static std::atomic<size_t> largest_free_block_bytes = 0;  // 0 until the first walk.
    static std::atomic<uint32_t> last_walk_timestamp_ms = 0;

    const uint32_t timestamp_ms = get_time_since_boot_ms();
    if (largest_free_block_bytes == 0 || timestamp_ms - last_walk_timestamp_ms > kLargestFreeBlockMaxAgeMs) {
        last_walk_timestamp_ms = timestamp_ms;  // First, so that a task on the other core doesn't walk as well.
        largest_free_block_bytes = heap_caps_get_largest_free_block(kInternalHeapCaps);
    }
    return largest_free_block_bytes;
}

uint8_t HardwareCapabilities::GetCapabilitiesBitfield() {
    uint8_t caps = ObjectDictionary::kESP32HWCapReported;
    if (has_psram_) caps |= ObjectDictionary::kESP32HWCapPSRAM;
    return caps;
}
