#pragma once

#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <new>
#include <utility>

#include "esp_heap_caps.h"
#include "esp_memory_utils.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/stream_buffer.h"

/**
 * Buffers that live in PSRAM when the module has it (ESP32-S3-MINI-1U-N4R2), so one image frees internal RAM on boards
 * with PSRAM and leaves boards without it (-N8) as they were.
 *
 * Only for data that tasks use. PSRAM is reached through the cache, so never put here: DMA buffers, anything an IRAM
 * interrupt touches, anything used while the flash cache is off, FreeRTOS objects or locks used from interrupts.
 *
 * Works during static initialization: ESP-IDF adds PSRAM to the heap before the global constructors run.
 */
namespace PSRAMAlloc {

constexpr uint32_t kPSRAMCaps = MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT;
// The fallback asks for MALLOC_CAP_DEFAULT like malloc(), so it never takes the internal pool that ESP-IDF reserves for
// DMA and internal-only allocations on modules with PSRAM (CONFIG_SPIRAM_MALLOC_RESERVE_INTERNAL).
constexpr uint32_t kInternalCaps = MALLOC_CAP_INTERNAL | MALLOC_CAP_DEFAULT;

inline bool HavePSRAM() { return heap_caps_get_total_size(MALLOC_CAP_SPIRAM) > 0; }

/**
 * For buffers that were heap allocations anyway: PSRAM if the module has it (and it has room), else internal RAM.
 * Free with heap_caps_free().
 * @retval nullptr if neither has room.
 */
inline void* Alloc(size_t num_bytes) {
    // Without PSRAM a failed first try would also be reported to the alloc-failed hook.
    if (HavePSRAM()) {
        void* mem = heap_caps_malloc(num_bytes, kPSRAMCaps);
        if (mem != nullptr) return mem;
    }
    return heap_caps_malloc(num_bytes, kInternalCaps);
}

/**
 * For buffers that would otherwise be static arrays: PSRAM if the module has it, else a slice of a static arena in
 * internal RAM (psram_alloc.cpp), so a module without PSRAM keeps the RAM layout of plain static arrays (heap blocks
 * would cost their headers on top). On a module with PSRAM the unused arena is given to the heap by
 * DonateStaticArena(). Falls back to the internal heap if the arena is full. Release with FreeStatic().
 * @retval nullptr if nothing has room.
 */
void* AllocStatic(size_t num_bytes, size_t alignment);

/**
 * Releases memory from AllocStatic(). Arena slices are never reused.
 */
void FreeStatic(void* mem);

/**
 * Gives the static arena to the internal heap if nothing took a slice of it (the module has PSRAM). Call once at the
 * start of app_main(), after the global constructors.
 * @retval Bytes given to the heap (0 if none).
 */
size_t DonateStaticArena();

size_t StaticArenaBytes();
size_t StaticArenaUsedBytes();

/**
 * Constructs a T with AllocStatic(). For members of the global servers built during static initialization: aborts if
 * there is no room at all.
 */
template <typename T, typename... Args>
T& NewStaticOrAbort(Args&&... args) {
    void* mem = AllocStatic(sizeof(T), alignof(T));
    if (mem == nullptr) abort();
    return *new (mem) T(std::forward<Args>(args)...);
}

template <typename T>
void DeleteStatic(T& object) {
    object.~T();
    FreeStatic(&object);
}

/**
 * Owns an array of num_elements default-constructed T from AllocStatic(). For queue storage inside the global servers:
 * declare it before the member that takes data(). Aborts if there is no room at all.
 */
template <typename T>
class StaticArray {
   public:
    explicit StaticArray(size_t num_elements)
        : data_(static_cast<T*>(AllocStatic(num_elements * sizeof(T), alignof(T)))), num_elements_(num_elements) {
        if (data_ == nullptr) abort();
        for (size_t i = 0; i < num_elements_; i++) new (&data_[i]) T();
    }
    ~StaticArray() {
        for (size_t i = 0; i < num_elements_; i++) data_[i].~T();
        FreeStatic(data_);
    }
    StaticArray(const StaticArray&) = delete;
    StaticArray& operator=(const StaticArray&) = delete;

    T* data() { return data_; }

   private:
    T* data_;
    size_t num_elements_;
};

/**
 * A FreeRTOS queue for tasks only (never used from an interrupt). With PSRAM its items are stored there and its own
 * state, which the scheduler and its lock use, stays internal; without PSRAM it is a plain xQueueCreate() queue.
 * Delete with QueueDelete().
 * @retval nullptr if there is no room.
 */
inline QueueHandle_t QueueCreate(UBaseType_t queue_length, UBaseType_t item_size) {
    if (!HavePSRAM()) return xQueueCreate(queue_length, item_size);
    auto* queue_buffer =
        static_cast<StaticQueue_t*>(heap_caps_malloc(sizeof(StaticQueue_t), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    auto* storage = static_cast<uint8_t*>(Alloc(queue_length * item_size));
    QueueHandle_t queue = nullptr;
    if (queue_buffer != nullptr && storage != nullptr) {
        queue = xQueueCreateStatic(queue_length, item_size, storage, queue_buffer);
    }
    if (queue == nullptr) {
        heap_caps_free(storage);
        heap_caps_free(queue_buffer);
    }
    return queue;
}

inline void QueueDelete(QueueHandle_t queue) {
    StaticQueue_t* queue_buffer = nullptr;
    uint8_t* storage = nullptr;
    const bool is_static = xQueueGetStaticBuffers(queue, &storage, &queue_buffer) == pdTRUE;
    vQueueDelete(queue);
    if (is_static) {
        heap_caps_free(storage);
        heap_caps_free(queue_buffer);
    }
}

/**
 * A FreeRTOS stream buffer, like QueueCreate(): bytes in PSRAM and state internal with PSRAM, else a plain
 * xStreamBufferCreate() one. Delete with StreamBufferDelete().
 */
inline StreamBufferHandle_t StreamBufferCreate(size_t size_bytes, size_t trigger_level_bytes) {
    if (!HavePSRAM()) return xStreamBufferCreate(size_bytes, trigger_level_bytes);
    auto* stream_buffer = static_cast<StaticStreamBuffer_t*>(
        heap_caps_malloc(sizeof(StaticStreamBuffer_t), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    // The static variant holds one byte less than its storage.
    auto* storage = static_cast<uint8_t*>(Alloc(size_bytes + 1));
    StreamBufferHandle_t handle = nullptr;
    if (stream_buffer != nullptr && storage != nullptr) {
        handle = xStreamBufferCreateStatic(size_bytes + 1, trigger_level_bytes, storage, stream_buffer);
    }
    if (handle == nullptr) {
        heap_caps_free(storage);
        heap_caps_free(stream_buffer);
    }
    return handle;
}

inline void StreamBufferDelete(StreamBufferHandle_t handle) {
    StaticStreamBuffer_t* stream_buffer = nullptr;
    uint8_t* storage = nullptr;
    const bool is_static = xStreamBufferGetStaticBuffers(handle, &storage, &stream_buffer) == pdTRUE;
    vStreamBufferDelete(handle);
    if (is_static) {
        heap_caps_free(storage);
        heap_caps_free(stream_buffer);
    }
}

/**
 * True if p points into PSRAM.
 */
inline bool InPSRAM(const void* p) { return esp_ptr_external_ram(p); }

}  // namespace PSRAMAlloc
