#include "psram_alloc.hh"

#include "adsbee_server.hh"
#include "comms.hh"
#include "esp_heap_caps_init.h"  // heap_caps_add_region()
#include "sdkconfig.h"

namespace {

// Static storage for the AllocStatic() users, which are all built during static initialization: the aircraft
// dictionary and the raw packet queues of ADSBeeServer and CommsManager. Without PSRAM they take their slices of it,
// exactly the bytes their static arrays used to take. With PSRAM they are in PSRAM and the whole arena becomes
// internal heap. Keep the list in step with the users: DonateStaticArena()'s caller warns about a mismatch.
constexpr size_t kSliceAlign = 8;
constexpr size_t Slice(size_t num_bytes) { return (num_bytes + kSliceAlign - 1) / kSliceAlign * kSliceAlign; }
constexpr size_t kArenaBytes = Slice(sizeof(AircraftDictionary)) +
                               Slice(ADSBeeServer::kMaxNumModeSPackets * sizeof(RawModeSPacket)) +
                               Slice(ADSBeeServer::kMaxNumUATADSBPackets * sizeof(RawSubGHzPacket)) +
                               Slice(ADSBeeServer::kMaxNumUATUplinkPackets * sizeof(RawUATUplinkPacket)) +
                               Slice(CommsManager::kMaxNumModeSPackets * sizeof(RawModeSPacket)) +
                               Slice(CommsManager::kMaxNumUATADSBPackets * sizeof(RawSubGHzPacket)) +
                               Slice(CommsManager::kMaxNumUATUplinkPackets * sizeof(RawUATUplinkPacket));

// Zero-initialized and constant-initialized, so usable before any constructor runs.
alignas(kSliceAlign) uint8_t arena[kArenaBytes];
size_t arena_used = 0;
bool arena_donated = false;

bool InArena(const void* p) { return p >= arena && p < arena + kArenaBytes; }

}  // namespace

namespace PSRAMAlloc {

void* AllocStatic(size_t num_bytes, size_t alignment) {
    if (HavePSRAM()) {
        void* mem = heap_caps_aligned_alloc(alignment < sizeof(void*) ? sizeof(void*) : alignment, num_bytes,
                                            kPSRAMCaps);
        if (mem != nullptr) return mem;
    }
    if (!arena_donated && alignment <= kSliceAlign && arena_used + Slice(num_bytes) <= kArenaBytes) {
        void* mem = &arena[arena_used];
        arena_used += Slice(num_bytes);
        return mem;
    }
    return heap_caps_aligned_alloc(alignment < sizeof(void*) ? sizeof(void*) : alignment, num_bytes, kInternalCaps);
}

void FreeStatic(void* mem) {
    if (mem != nullptr && !InArena(mem)) heap_caps_free(mem);
}

size_t DonateStaticArena() {
    if (arena_donated || arena_used != 0) return 0;
    if (heap_caps_add_region(reinterpret_cast<intptr_t>(arena), reinterpret_cast<intptr_t>(arena + kArenaBytes)) !=
        ESP_OK) {
        return 0;
    }
    arena_donated = true;
    return kArenaBytes;
}

size_t StaticArenaBytes() { return kArenaBytes; }
size_t StaticArenaUsedBytes() { return arena_used; }

}  // namespace PSRAMAlloc

#if CONFIG_MBEDTLS_CUSTOM_MEM_ALLOC
// mbedTLS memory (TLS record buffers, handshake and certificate contexts): PSRAM if the module has it, else internal
// RAM as with CONFIG_MBEDTLS_INTERNAL_MEM_ALLOC. The crypto drivers copy PSRAM buffers for their DMA themselves.
extern "C" void* esp_mbedtls_mem_calloc(size_t n, size_t size) {
    return heap_caps_calloc_prefer(n, size, 2, PSRAMAlloc::kPSRAMCaps, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
}

extern "C" void esp_mbedtls_mem_free(void* ptr) { heap_caps_free(ptr); }
#endif
