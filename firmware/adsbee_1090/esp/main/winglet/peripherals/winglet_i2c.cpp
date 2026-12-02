#include "winglet_i2c.hh"

#include <atomic>

#include "esp32_health_monitor.hh"
#include "esp_log.h"
#include "winglet_bsp.hh"

namespace WingletI2c {

namespace {
std::atomic<bool> reset_wanted{false};
}

esp_err_t Check(esp_err_t ret) {
    if (ret == ESP_ERR_TIMEOUT) {
        Esp32HealthMonitor::NoteTimeout(ESP32Health::kSiteI2c);
        reset_wanted = true;
    }
    return ret;
}

void RecoverIfNeeded() {
    if (!reset_wanted.exchange(false)) return;
    i2c_master_bus_handle_t bus = nullptr;
    if (i2c_master_get_bus_handle(WingletBSP::periph_i2c_port, &bus) != ESP_OK || bus == nullptr) return;
    const esp_err_t ret = i2c_master_bus_reset(bus);  // clocks a stuck slave free, resets the controller
    ESP_LOGW("WingletI2c", "I2C transaction timed out: bus reset %s", esp_err_to_name(ret));
}

}  // namespace WingletI2c
