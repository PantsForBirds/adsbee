#pragma once

// The aircraft dictionary's mutex. On the ESP32 two tasks use the dictionary: the main task adds, changes and removes
// aircraft, the feed task (ip_wan_task) reports them. Elsewhere one loop does both and nothing is locked. The host
// tests lock, to test this.
#if defined(ON_ESP32)
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

class AircraftDictionaryMutex {
   public:
    void Lock() { xSemaphoreTake(handle_, portMAX_DELAY); }
    void Unlock() { xSemaphoreGive(handle_); }

   private:
    // In internal RAM, where FreeRTOS creates it. The dictionary itself can be in PSRAM.
    SemaphoreHandle_t handle_ = xSemaphoreCreateMutex();
};

#elif defined(ON_HOST)
#include <mutex>

class AircraftDictionaryMutex {
   public:
    void Lock() { mutex_.lock(); }
    void Unlock() { mutex_.unlock(); }

   private:
    std::mutex mutex_;
};

#else

class AircraftDictionaryMutex {
   public:
    void Lock() {}
    void Unlock() {}
};

#endif
