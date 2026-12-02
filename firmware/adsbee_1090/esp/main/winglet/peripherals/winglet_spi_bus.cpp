#include "winglet_spi_bus.hh"

#include "esp32_health_monitor.hh"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

namespace WingletSpiBus {

namespace {
SemaphoreHandle_t Mutex() {
    static SemaphoreHandle_t m = xSemaphoreCreateRecursiveMutex();  // first use: WingletApp::Init on the main task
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
