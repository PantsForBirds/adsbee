#include "winglet_i2c.hh"

#include <atomic>
#include <cstring>

#include "esp32_health_monitor.hh"
#include "esp_attr.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "winglet_bsp.hh"

namespace WingletI2c {

namespace {

// Internal RAM (.bss): what the driver and its ISR read and write.
uint8_t tx_bounce[kMaxXferBytes];
uint8_t rx_bounce[kMaxXferBytes];
std::atomic<bool> disabled{false};
SemaphoreHandle_t mutex = nullptr;
StaticSemaphore_t mutex_storage;

bool Lock() {
    if (mutex == nullptr) mutex = xSemaphoreCreateMutexStatic(&mutex_storage);  // first use is on the main task
    return xSemaphoreTake(mutex, portMAX_DELAY) == pdTRUE;
}

esp_err_t Finish(esp_err_t ret) {
    if (ret == ESP_ERR_TIMEOUT) {
        // Stop the transaction the driver gave up on before anything else runs, and never use the bus again.
        disabled = true;
        i2c_master_bus_handle_t bus = nullptr;
        esp_err_t reset = ESP_ERR_INVALID_STATE;
        if (i2c_master_get_bus_handle(WingletBSP::periph_i2c_port, &bus) == ESP_OK && bus != nullptr) {
            reset = i2c_master_bus_reset(bus);
        }
        Esp32HealthMonitor::NoteTimeout(ESP32Health::kSiteI2c);
        ESP_LOGE("WingletI2c", "I2C transaction timed out: controller reset (%s); I2C off until restart.",
                 esp_err_to_name(reset));
    }
    return ret;
}

}  // namespace

bool Disabled() { return disabled; }

esp_err_t Transmit(i2c_master_dev_handle_t dev, const uint8_t* tx, size_t tx_len) {
    if (tx_len == 0 || tx_len > kMaxXferBytes) return ESP_ERR_INVALID_SIZE;
    if (disabled) return ESP_ERR_INVALID_STATE;
    if (!Lock()) return ESP_ERR_TIMEOUT;
    memcpy(tx_bounce, tx, tx_len);
    const esp_err_t ret = Finish(i2c_master_transmit(dev, tx_bounce, tx_len, kXferTimeoutMs));
    xSemaphoreGive(mutex);
    return ret;
}

esp_err_t Receive(i2c_master_dev_handle_t dev, uint8_t* rx, size_t rx_len) {
    if (rx_len == 0 || rx_len > kMaxXferBytes) return ESP_ERR_INVALID_SIZE;
    if (disabled) return ESP_ERR_INVALID_STATE;
    if (!Lock()) return ESP_ERR_TIMEOUT;
    const esp_err_t ret = Finish(i2c_master_receive(dev, rx_bounce, rx_len, kXferTimeoutMs));
    if (ret == ESP_OK) memcpy(rx, rx_bounce, rx_len);
    xSemaphoreGive(mutex);
    return ret;
}

esp_err_t TransmitReceive(i2c_master_dev_handle_t dev, const uint8_t* tx, size_t tx_len, uint8_t* rx, size_t rx_len) {
    if (tx_len == 0 || tx_len > kMaxXferBytes || rx_len == 0 || rx_len > kMaxXferBytes) return ESP_ERR_INVALID_SIZE;
    if (disabled) return ESP_ERR_INVALID_STATE;
    if (!Lock()) return ESP_ERR_TIMEOUT;
    memcpy(tx_bounce, tx, tx_len);
    const esp_err_t ret = Finish(i2c_master_transmit_receive(dev, tx_bounce, tx_len, rx_bounce, rx_len, kXferTimeoutMs));
    if (ret == ESP_OK) memcpy(rx, rx_bounce, rx_len);
    xSemaphoreGive(mutex);
    return ret;
}

}  // namespace WingletI2c
