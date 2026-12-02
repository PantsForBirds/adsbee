#include "winglet_spi_bus.hh"

#include "esp32_health_monitor.hh"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

namespace WingletSpiBus {

namespace {
// Created on first use (WingletApp::Init on the main task, before any other user): a plain pointer, no static-local
// guard variable (t-0545: Winglet-only code costs other boards as little RAM as possible).
SemaphoreHandle_t m = nullptr;
SemaphoreHandle_t Mutex() {
    if (m == nullptr) m = xSemaphoreCreateRecursiveMutex();
    return m;
}
}  // namespace

bool Lock(uint32_t timeout_ms) {
    if (xSemaphoreTakeRecursive(Mutex(), pdMS_TO_TICKS(timeout_ms)) == pdTRUE) return true;
    Esp32HealthMonitor::NoteTimeout(ESP32Health::kSiteSpiBus);
    return false;
}

void Unlock() { xSemaphoreGiveRecursive(Mutex()); }

}  // namespace WingletSpiBus
