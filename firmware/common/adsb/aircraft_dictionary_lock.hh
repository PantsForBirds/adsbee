#pragma once

// The aircraft dictionary's mutex. On the ESP32 two tasks use the dictionary: the main task adds, changes and removes
// aircraft, the feed task (ip_wan_task) reports them. Elsewhere one loop does both: AIRCRAFT_DICTIONARY_HAS_MUTEX is not
// defined, there is no mutex, and AircraftDictionary::Lock compiles to nothing. The host tests lock, to test this.
#if defined(ON_ESP32)
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#define AIRCRAFT_DICTIONARY_HAS_MUTEX

class AircraftDictionaryMutex {
   public:
    void Lock() { xSemaphoreTake(handle_, portMAX_DELAY); }
    void Unlock() { xSemaphoreGive(handle_); }

   private:
    // In internal RAM, where FreeRTOS creates it. The dictionary itself can be in PSRAM.
    SemaphoreHandle_t handle_ = xSemaphoreCreateMutex();
};

#elif defined(ON_HOST)
#include <atomic>
#include <mutex>
#include <thread>
#define AIRCRAFT_DICTIONARY_HAS_MUTEX

class AircraftDictionaryMutex {
   public:
    void Lock() {
        mutex_.lock();
        holder_ = std::this_thread::get_id();
    }
    void Unlock() {
        holder_ = std::thread::id();
        mutex_.unlock();
    }
    bool IsHeldByThisThread() const { return holder_ == std::this_thread::get_id(); }

   private:
    std::mutex mutex_;
    std::atomic<std::thread::id> holder_{};
};
#endif
