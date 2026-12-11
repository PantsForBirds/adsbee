#pragma once

#include <cstdint>

class GDL90ReportSchedule {
   public:
    struct Due {
        bool wifi;
        bool ble;
    };

    Due Update(uint32_t now_ms, uint16_t wifi_interval_ms) {
        const bool wifi = now_ms - last_wifi_ms_ >= wifi_interval_ms;
        const bool ble = now_ms - last_ble_ms_ >= 1000;
        if (wifi) last_wifi_ms_ = now_ms;
        if (ble) last_ble_ms_ = now_ms;
        return {wifi, ble};
    }

   private:
    uint32_t last_wifi_ms_ = 0;
    uint32_t last_ble_ms_ = 0;
};
