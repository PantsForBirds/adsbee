#include "winglet_i2c.hh"

#include <atomic>
#include <cstring>

#include "esp32_health_monitor.hh"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "winglet_bsp.hh"

namespace WingletI2c {

namespace {

// Allocated on first use (only a Winglet gets here): a board without one keeps only this pointer. PSRAM is fine: the
// ISR is not IRAM-safe, so it never runs while the cache is off.
struct State {
    uint8_t tx_bounce[kMaxXferBytes];
    uint8_t rx_bounce[kMaxXferBytes];
    SemaphoreHandle_t mutex;
    int64_t start_us;  // of the transaction in progress
    uint32_t transactions, slow, longest_us;
};
State* state = nullptr;
std::atomic<bool> disabled{false};

// First use is on the main task (sensor init), before any other task uses the bus.
bool Lock() {
    if (state == nullptr) {
        State* s = static_cast<State*>(heap_caps_calloc(1, sizeof(State), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
        if (s == nullptr) s = static_cast<State*>(heap_caps_calloc(1, sizeof(State), MALLOC_CAP_8BIT));
        if (s == nullptr) return false;
        s->mutex = xSemaphoreCreateMutex();
        if (s->mutex == nullptr) {
            heap_caps_free(s);
            return false;
        }
        state = s;
    }
    if (xSemaphoreTake(state->mutex, portMAX_DELAY) != pdTRUE) return false;
    state->start_us = esp_timer_get_time();
    return true;
}

void Unlock() {
    const uint32_t us = static_cast<uint32_t>(esp_timer_get_time() - state->start_us);
    state->transactions++;
    if (us > 50000) state->slow++;
    if (us > state->longest_us) state->longest_us = us;
    xSemaphoreGive(state->mutex);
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

bool Stats(uint32_t* transactions, uint32_t* slow, uint32_t* longest_ms) {
    const State* s = state;
    if (s == nullptr) return false;
    *transactions = s->transactions;
    *slow = s->slow;
    *longest_ms = s->longest_us / 1000;
    return true;
}

esp_err_t Transmit(i2c_master_dev_handle_t dev, const uint8_t* tx, size_t tx_len) {
    if (tx_len == 0 || tx_len > kMaxXferBytes) return ESP_ERR_INVALID_SIZE;
    if (disabled) return ESP_ERR_INVALID_STATE;
    if (!Lock()) return ESP_ERR_NO_MEM;
    memcpy(state->tx_bounce, tx, tx_len);
    const esp_err_t ret = Finish(i2c_master_transmit(dev, state->tx_bounce, tx_len, kXferTimeoutMs));
    Unlock();
    return ret;
}

esp_err_t Receive(i2c_master_dev_handle_t dev, uint8_t* rx, size_t rx_len) {
    if (rx_len == 0 || rx_len > kMaxXferBytes) return ESP_ERR_INVALID_SIZE;
    if (disabled) return ESP_ERR_INVALID_STATE;
    if (!Lock()) return ESP_ERR_NO_MEM;
    const esp_err_t ret = Finish(i2c_master_receive(dev, state->rx_bounce, rx_len, kXferTimeoutMs));
    if (ret == ESP_OK) memcpy(rx, state->rx_bounce, rx_len);
    Unlock();
    return ret;
}

esp_err_t TransmitReceive(i2c_master_dev_handle_t dev, const uint8_t* tx, size_t tx_len, uint8_t* rx, size_t rx_len) {
    if (tx_len == 0 || tx_len > kMaxXferBytes || rx_len == 0 || rx_len > kMaxXferBytes) return ESP_ERR_INVALID_SIZE;
    if (disabled) return ESP_ERR_INVALID_STATE;
    if (!Lock()) return ESP_ERR_NO_MEM;
    memcpy(state->tx_bounce, tx, tx_len);
    const esp_err_t ret = Finish(i2c_master_transmit_receive(dev, state->tx_bounce, tx_len, state->rx_bounce, rx_len, kXferTimeoutMs));
    if (ret == ESP_OK) memcpy(rx, state->rx_bounce, rx_len);
    Unlock();
    return ret;
}

}  // namespace WingletI2c
