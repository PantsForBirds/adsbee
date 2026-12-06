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
        const char* sensor_type = "Not detected";
        float pressure_hpa = 0.0f;
        float temperature_deg_c = 0.0f;
        int32_t pressure_altitude_ft = 0;
        uint32_t sample_age_ms = UINT32_MAX;
    };

    bool Init();
    Readout GetReadout() const;

   private:
    enum class SensorType : uint8_t { kUnknown, kBmp280, kBme280, kBmp581 };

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
    bool InitializeBmp280();
    bool InitializeBmp581();
    bool ReadSample(float& pressure_hpa, float& temperature_deg_c);
    bool ReadBmp280Sample(float& pressure_hpa, float& temperature_deg_c);
    bool ReadBmp581Sample(float& pressure_hpa, float& temperature_deg_c);
    bool ReadRegisterAt(uint8_t address, uint8_t reg, uint8_t* data, size_t len);
    bool WriteRegisterAt(uint8_t address, uint8_t reg, uint8_t value);
    bool ReadRegister(uint8_t reg, uint8_t* data, size_t len);
    bool WriteRegister(uint8_t reg, uint8_t value);
    void DeinitializeBus();
    void ClearReadout();

    Calibration calibration_;
    SensorType sensor_type_ = SensorType::kUnknown;
    uint8_t sensor_address_ = 0;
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
