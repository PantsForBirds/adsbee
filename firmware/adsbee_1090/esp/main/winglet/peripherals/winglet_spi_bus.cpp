#include "winglet_spi_bus.hh"

#include <new>

#include "esp32_health_monitor.hh"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

namespace WingletSpiBus {

namespace {
// Created on first use (WingletApp::Init on the main task, before any other user): a plain pointer, no static-local
// guard variable (t-0545: Winglet-only code costs other boards as little RAM as possible). The statistics live in the
// same heap block (t-0579).
struct Bus {
    SemaphoreHandle_t mutex = nullptr;
    TaskHandle_t owner = nullptr;  // outermost holder (written / read only by the holder)
    uint32_t depth = 0;            // recursion depth of the holder
    User owner_user = kImu;
    int64_t held_since_us = 0;
    UserStats stats[kNumUsers];
};
Bus* bus = nullptr;
Bus* Get() {
    if (bus == nullptr) {
        void* mem = pvPortMalloc(sizeof(Bus));
        if (mem == nullptr) return nullptr;
        Bus* b = new (mem) Bus();
        b->mutex = xSemaphoreCreateRecursiveMutex();
        bus = b;
    }
    return bus;
}
}  // namespace

bool Lock(uint32_t timeout_ms, User who) {
    Bus* b = Get();
    if (b == nullptr || b->mutex == nullptr) return false;
    if (who >= kNumUsers) who = kImu;
    UserStats& s = b->stats[who];
    const TaskHandle_t me = xTaskGetCurrentTaskHandle();
    const bool nested = b->owner == me && b->depth > 0;  // only the holder can see itself as the owner
    bool waited = false;
    int64_t t0 = 0;
    if (xSemaphoreTakeRecursive(b->mutex, 0) != pdTRUE) {
        waited = true;
        t0 = esp_timer_get_time();
        if (xSemaphoreTakeRecursive(b->mutex, pdMS_TO_TICKS(timeout_ms)) != pdTRUE) {
            s.timeouts++;  // not the holder: these counters are only written while holding the lock, except this one
            Esp32HealthMonitor::NoteTimeout(ESP32Health::kSiteSpiBus);
            return false;
        }
    }
    if (nested) {
        b->depth++;
        return true;
    }
    const int64_t now = esp_timer_get_time();
    b->owner = me;
    b->depth = 1;
    b->owner_user = who;
    b->held_since_us = now;
    s.locks++;
    if (waited) {
        const uint32_t w = (uint32_t)(now - t0);
        s.waits++;
        s.wait_sum_us += w;
        if (w > s.wait_max_us) s.wait_max_us = w;
    }
    return true;
}

void Unlock() {
    Bus* b = bus;
    if (b == nullptr || b->mutex == nullptr) return;
    if (b->depth > 0 && --b->depth == 0) {
        UserStats& s = b->stats[b->owner_user];
        const uint32_t h = (uint32_t)(esp_timer_get_time() - b->held_since_us);
        s.hold_sum_us += h;
        if (h > s.hold_max_us) s.hold_max_us = h;
        b->owner = nullptr;
    }
    xSemaphoreGiveRecursive(b->mutex);
}

bool GetStats(UserStats out[kNumUsers]) {
    Bus* b = bus;
    if (b == nullptr) return false;
    for (int i = 0; i < kNumUsers; i++) out[i] = b->stats[i];  // a torn read only blurs one diagnostic sample
    return true;
}

void ResetStats() {
    Bus* b = bus;
    if (b == nullptr) return;
    if (xSemaphoreTakeRecursive(b->mutex, pdMS_TO_TICKS(kLockTimeoutMs)) != pdTRUE) return;
    for (int i = 0; i < kNumUsers; i++) b->stats[i] = UserStats{};
    xSemaphoreGiveRecursive(b->mutex);
}

}  // namespace WingletSpiBus
