#pragma once

#include <cstdint>
#include <cstddef>

#include "freertos/FreeRTOS.h"
#include "freertos/portmacro.h"

class BMP280Sensor {
   public:
    static constexpr uint32_t kMaxSampleAgeMs = 3000;

    struct Readout {
        bool enabled = false;
        bool valid = false;
        float pressure_hpa = 0.0f;
        float temperature_deg_c = 0.0f;
        int32_t pressure_altitude_ft = 0;
        uint32_t sample_age_ms = UINT32_MAX;
    };

    bool Init();
    Readout GetReadout() const;

   private:
    struct Calibration {
        uint16_t t1 = 0;
        int16_t t2 = 0;
        int16_t t3 = 0;
        uint16_t p1 = 0;
        int16_t p2 = 0;
        int16_t p3 = 0;
        int16_t p4 = 0;
        int16_t p5 = 0;
        int16_t p6 = 0;
        int16_t p7 = 0;
        int16_t p8 = 0;
        int16_t p9 = 0;
    };

    static void Task(void* context);
    bool InitializeSensor();
    bool ReadSample(float& pressure_hpa, float& temperature_deg_c);
    bool ReadRegister(uint8_t reg, uint8_t* data, size_t len);
    bool WriteRegister(uint8_t reg, uint8_t value);
    void DeinitializeBus();
    void ClearReadout();

    Calibration calibration_;
    bool task_started_ = false;
    bool bus_initialized_ = false;
    bool init_error_logged_ = false;
    bool read_error_logged_ = false;
    float pressure_hpa_ = 0.0f;
    float temperature_deg_c_ = 0.0f;
    int32_t pressure_altitude_ft_ = 0;
    uint32_t sample_timestamp_ms_ = 0;
    mutable portMUX_TYPE readout_lock_ = portMUX_INITIALIZER_UNLOCKED;
};

extern BMP280Sensor bmp280_sensor;
