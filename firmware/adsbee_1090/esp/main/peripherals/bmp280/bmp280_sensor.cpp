#include "bmp280_sensor.hh"

#include <cmath>

#include "driver/gpio.h"
#include "driver/i2c.h"
#include "bmp581_utils.hh"
#include "comms.hh"
#include "hal.hh"
#include "pressure_altitude.hh"
#include "settings.hh"

namespace {

constexpr i2c_port_t kI2CPort = I2C_NUM_0;
constexpr uint8_t kBMP280Address = 0x76;
constexpr uint8_t kBMP280ID = 0x58;
constexpr uint8_t kBME280ID = 0x60;
constexpr uint8_t kBMP581AddressPrimary = 0x46;
constexpr uint8_t kBMP581AddressSecondary = 0x47;
constexpr uint8_t kBMP581ID = 0x50;
constexpr uint8_t kBMP581SecondaryID = 0x51;
constexpr uint8_t kBMP581ChipIdRegister = 0x01;
constexpr uint8_t kBMP581StatusRegister = 0x28;
constexpr uint8_t kBMP581NvmReadyMask = 0x02;
constexpr uint8_t kBMP581NvmErrorMask = 0x04;
constexpr uint8_t kBMP581OsrConfigRegister = 0x36;
constexpr uint8_t kBMP581OdrConfigRegister = 0x37;
constexpr uint8_t kBMP581PressureAndTempOsr = 0x51;
constexpr uint8_t kBMP581Odr2Hz = 0x1B;
constexpr uint8_t kBMP581PowerModeNormal = 0x01;
constexpr uint8_t kBMP581DeepStandbyDisable = 0x80;
constexpr uint32_t kBMP581NvmReadyTimeoutMs = 100;
constexpr gpio_num_t kSDAPin = GPIO_NUM_48;
constexpr gpio_num_t kSCLPin = GPIO_NUM_47;
constexpr uint32_t kI2CClockHz = 100000;
constexpr uint32_t kSampleIntervalMs = 1000;
constexpr uint32_t kInitRetryIntervalMs = 5000;

uint16_t ReadU16(const uint8_t* data) { return static_cast<uint16_t>(data[0] | (data[1] << 8)); }
int16_t ReadI16(const uint8_t* data) { return static_cast<int16_t>(ReadU16(data)); }

}  // namespace

BMP280Sensor bmp280_sensor;

bool BMP280Sensor::Init() {
    if (task_started_) return true;

    BaseType_t result = xTaskCreate(Task, "Barometer", 4096, this, 4, nullptr);
    if (result != pdPASS) {
        CONSOLE_ERROR("BMP280Sensor::Init", "Failed to create barometer task.");
        return false;
    }
    task_started_ = true;
    return true;
}

BMP280Sensor::Readout BMP280Sensor::GetReadout() const {
    Readout readout;
    readout.enabled = settings_manager.settings.bmp280_enabled;
    if (!readout.enabled) return readout;

    portENTER_CRITICAL(&readout_lock_);
    switch (sensor_type_) {
        case SensorType::kBmp280:
            readout.sensor_type = "BMP280";
            break;
        case SensorType::kBme280:
            readout.sensor_type = "BME280";
            break;
        case SensorType::kBmp581:
            readout.sensor_type = "BMP581";
            break;
        case SensorType::kUnknown:
        default:
            readout.sensor_type = "Not detected";
            break;
    }
    readout.pressure_hpa = pressure_hpa_;
    readout.temperature_deg_c = temperature_deg_c_;
    readout.pressure_altitude_ft = pressure_altitude_ft_;
    readout.sample_age_ms = sample_timestamp_ms_ == 0 ? UINT32_MAX : get_time_since_boot_ms() - sample_timestamp_ms_;
    portEXIT_CRITICAL(&readout_lock_);
    readout.valid = readout.sample_age_ms <= kMaxSampleAgeMs;
    return readout;
}

void BMP280Sensor::Task(void* context) {
    BMP280Sensor* sensor = static_cast<BMP280Sensor*>(context);
    uint32_t last_init_attempt_ms = 0;

    while (true) {
        if (settings_manager.settings.bmp280_enabled && comms_manager.EthernetIsInitialized()) {
            sensor->ClearReadout();
            vTaskDelay(pdMS_TO_TICKS(kSampleIntervalMs));
            continue;
        }

        if (!settings_manager.settings.bmp280_enabled) {
            if (sensor->bus_initialized_) sensor->DeinitializeBus();
            sensor->ClearReadout();
            sensor->init_error_logged_ = false;
            sensor->read_error_logged_ = false;
            vTaskDelay(pdMS_TO_TICKS(kSampleIntervalMs));
            continue;
        }

        const uint32_t now_ms = get_time_since_boot_ms();
        if (!sensor->bus_initialized_) {
            if (last_init_attempt_ms == 0 || now_ms - last_init_attempt_ms >= kInitRetryIntervalMs) {
                last_init_attempt_ms = now_ms;
                if (!sensor->InitializeSensor()) {
                    if (!sensor->init_error_logged_) {
                        CONSOLE_WARNING("BMP280Sensor::Task",
                                        "No supported BMP280, BME280, or BMP581 initialized; retrying.");
                        sensor->init_error_logged_ = true;
                    }
                    sensor->DeinitializeBus();
                } else {
                    sensor->init_error_logged_ = false;
                    const char* sensor_name = sensor->sensor_type_ == SensorType::kBmp581
                                                  ? "BMP581"
                                                  : sensor->sensor_type_ == SensorType::kBme280 ? "BME280" : "BMP280";
                    CONSOLE_INFO("BMP280Sensor::Task", "%s initialized on GPIO 48/47 at I2C address 0x%02X.",
                                 sensor_name, sensor->sensor_address_);
                }
            }
            vTaskDelay(pdMS_TO_TICKS(kSampleIntervalMs));
            continue;
        }

        float pressure_hpa = 0.0f;
        float temperature_deg_c = 0.0f;
        if (sensor->ReadSample(pressure_hpa, temperature_deg_c)) {
            int32_t altitude_ft = 0;
            if (PressureAltitude::CalculateFeet(pressure_hpa, settings_manager.settings.pressure_reference_hpa,
                                                altitude_ft)) {
                portENTER_CRITICAL(&sensor->readout_lock_);
                sensor->pressure_hpa_ = pressure_hpa;
                sensor->temperature_deg_c_ = temperature_deg_c;
                sensor->pressure_altitude_ft_ = altitude_ft;
                sensor->sample_timestamp_ms_ = get_time_since_boot_ms();
                portEXIT_CRITICAL(&sensor->readout_lock_);
                sensor->read_error_logged_ = false;
            }
        } else if (!sensor->read_error_logged_) {
            CONSOLE_WARNING("BMP280Sensor::Task", "Barometer sample read failed; waiting for the next sample.");
            sensor->read_error_logged_ = true;
        }
        vTaskDelay(pdMS_TO_TICKS(kSampleIntervalMs));
    }
}

bool BMP280Sensor::InitializeSensor() {
    i2c_config_t config = {};
    config.mode = I2C_MODE_MASTER;
    config.sda_io_num = kSDAPin;
    config.scl_io_num = kSCLPin;
    config.sda_pullup_en = GPIO_PULLUP_ENABLE;
    config.scl_pullup_en = GPIO_PULLUP_ENABLE;
    config.master.clk_speed = kI2CClockHz;

    esp_err_t result = i2c_param_config(kI2CPort, &config);
    if (result != ESP_OK) {
        CONSOLE_ERROR("BMP280Sensor::InitializeSensor", "I2C configuration failed: %s.", esp_err_to_name(result));
        return false;
    }
    result = i2c_driver_install(kI2CPort, I2C_MODE_MASTER, 0, 0, 0);
    if (result != ESP_OK) {
        CONSOLE_ERROR("BMP280Sensor::InitializeSensor", "I2C driver install failed: %s.", esp_err_to_name(result));
        return false;
    }
    bus_initialized_ = true;

    uint8_t chip_id = 0;
    if (ReadRegisterAt(kBMP280Address, 0xD0, &chip_id, 1) && (chip_id == kBMP280ID || chip_id == kBME280ID)) {
        portENTER_CRITICAL(&readout_lock_);
        sensor_type_ = chip_id == kBME280ID ? SensorType::kBme280 : SensorType::kBmp280;
        portEXIT_CRITICAL(&readout_lock_);
        sensor_address_ = kBMP280Address;
        return InitializeBmp280();
    }

    const uint8_t bmp581_addresses[] = {kBMP581AddressPrimary, kBMP581AddressSecondary};
    for (uint8_t address : bmp581_addresses) {
        if (ReadRegisterAt(address, kBMP581ChipIdRegister, &chip_id, 1) &&
            (chip_id == kBMP581ID || chip_id == kBMP581SecondaryID)) {
            portENTER_CRITICAL(&readout_lock_);
            sensor_type_ = SensorType::kBmp581;
            portEXIT_CRITICAL(&readout_lock_);
            sensor_address_ = address;
            return InitializeBmp581();
        }
    }

    return false;
}

bool BMP280Sensor::InitializeBmp280() {
    if (!WriteRegister(0xE0, 0xB6)) return false;
    vTaskDelay(pdMS_TO_TICKS(10));

    uint8_t calibration_data[24] = {};
    if (!ReadRegister(0x88, calibration_data, sizeof(calibration_data))) return false;
    calibration_.t1 = ReadU16(calibration_data + 0);
    calibration_.t2 = ReadI16(calibration_data + 2);
    calibration_.t3 = ReadI16(calibration_data + 4);
    calibration_.p1 = ReadU16(calibration_data + 6);
    calibration_.p2 = ReadI16(calibration_data + 8);
    calibration_.p3 = ReadI16(calibration_data + 10);
    calibration_.p4 = ReadI16(calibration_data + 12);
    calibration_.p5 = ReadI16(calibration_data + 14);
    calibration_.p6 = ReadI16(calibration_data + 16);
    calibration_.p7 = ReadI16(calibration_data + 18);
    calibration_.p8 = ReadI16(calibration_data + 20);
    calibration_.p9 = ReadI16(calibration_data + 22);
    if (calibration_.p1 == 0) return false;

    return WriteRegister(0xF5, 0x00) && WriteRegister(0xF4, 0x27);
}

bool BMP280Sensor::ReadSample(float& pressure_hpa, float& temperature_deg_c) {
    switch (sensor_type_) {
        case SensorType::kBmp280:
        case SensorType::kBme280:
            return ReadBmp280Sample(pressure_hpa, temperature_deg_c);
        case SensorType::kBmp581:
            return ReadBmp581Sample(pressure_hpa, temperature_deg_c);
        case SensorType::kUnknown:
        default:
            return false;
    }
}

bool BMP280Sensor::ReadBmp280Sample(float& pressure_hpa, float& temperature_deg_c) {
    uint8_t sample[6] = {};
    if (!ReadRegister(0xF7, sample, sizeof(sample))) return false;
    const int32_t adc_pressure = (static_cast<int32_t>(sample[0]) << 12) |
                                 (static_cast<int32_t>(sample[1]) << 4) | (sample[2] >> 4);
    const int32_t adc_temperature = (static_cast<int32_t>(sample[3]) << 12) |
                                   (static_cast<int32_t>(sample[4]) << 4) | (sample[5] >> 4);
    if (adc_pressure == 0x80000 || adc_temperature == 0x80000) return false;

    int64_t var1 = (static_cast<int64_t>(adc_temperature >> 3) -
                    (static_cast<int64_t>(calibration_.t1) << 1)) *
                   calibration_.t2 >> 11;
    int64_t var2 = ((static_cast<int64_t>(adc_temperature >> 4) - calibration_.t1) *
                    (static_cast<int64_t>(adc_temperature >> 4) - calibration_.t1) >>
                    12) *
                   calibration_.t3 >> 14;
    const int32_t t_fine = static_cast<int32_t>(var1 + var2);
    const int32_t temperature_centi_deg = (t_fine * 5 + 128) >> 8;

    var1 = static_cast<int64_t>(t_fine) - 128000;
    var2 = var1 * var1 * calibration_.p6;
    var2 += (var1 * calibration_.p5) * 131072;
    var2 += static_cast<int64_t>(calibration_.p4) * 34359738368LL;
    var1 = ((var1 * var1 * calibration_.p3) >> 8) + ((var1 * calibration_.p2) * 4096);
    var1 = (((static_cast<int64_t>(1) << 47) + var1) * calibration_.p1) >> 33;
    if (var1 == 0) return false;

    int64_t pressure = 1048576 - adc_pressure;
    pressure = (((pressure << 31) - var2) * 3125) / var1;
    var1 = (static_cast<int64_t>(calibration_.p9) * (pressure >> 13) * (pressure >> 13)) >> 25;
    var2 = (static_cast<int64_t>(calibration_.p8) * pressure) >> 19;
    pressure = ((pressure + var1 + var2) >> 8) + (static_cast<int64_t>(calibration_.p7) << 4);

    pressure_hpa = static_cast<float>(pressure) / 25600.0f;
    temperature_deg_c = static_cast<float>(temperature_centi_deg) / 100.0f;
    return std::isfinite(pressure_hpa) && std::isfinite(temperature_deg_c) &&
           temperature_deg_c >= -40.0f && temperature_deg_c <= 85.0f;
}

bool BMP280Sensor::InitializeBmp581() {
    uint8_t status = 0;
    bool nvm_ready = false;
    for (uint32_t elapsed_ms = 0; elapsed_ms < kBMP581NvmReadyTimeoutMs; ++elapsed_ms) {
        if (!ReadRegister(kBMP581StatusRegister, &status, 1)) return false;
        if ((status & kBMP581NvmReadyMask) != 0) {
            nvm_ready = (status & kBMP581NvmErrorMask) == 0;
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(1));
    }
    if (!nvm_ready) return false;

    uint8_t odr_config = 0;
    if (!ReadRegister(kBMP581OdrConfigRegister, &odr_config, 1)) return false;
    odr_config = static_cast<uint8_t>((odr_config & 0x7C) | kBMP581DeepStandbyDisable);
    if (!WriteRegister(kBMP581OdrConfigRegister, odr_config)) return false;
    vTaskDelay(pdMS_TO_TICKS(3));

    uint8_t osr_config = 0;
    if (!ReadRegister(kBMP581OsrConfigRegister, &osr_config, 1)) return false;
    osr_config = static_cast<uint8_t>((osr_config & 0x80) | kBMP581PressureAndTempOsr);
    if (!WriteRegister(kBMP581OsrConfigRegister, osr_config)) return false;

    if (!ReadRegister(kBMP581OdrConfigRegister, &odr_config, 1)) return false;
    odr_config = static_cast<uint8_t>((odr_config & 0x83) | (kBMP581Odr2Hz << 2));
    if (!WriteRegister(kBMP581OdrConfigRegister, odr_config)) return false;
    odr_config = static_cast<uint8_t>((odr_config & 0xFC) | kBMP581PowerModeNormal);
    if (!WriteRegister(kBMP581OdrConfigRegister, odr_config)) return false;

    vTaskDelay(pdMS_TO_TICKS(10));
    return true;
}

bool BMP280Sensor::ReadBmp581Sample(float& pressure_hpa, float& temperature_deg_c) {
    uint8_t sample[6] = {};
    if (!ReadRegister(0x1D, sample, sizeof(sample))) return false;
    return BMP581::DecodeSample(sample, pressure_hpa, temperature_deg_c);
}

bool BMP280Sensor::ReadRegister(uint8_t reg, uint8_t* data, size_t len) {
    return ReadRegisterAt(sensor_address_, reg, data, len);
}

bool BMP280Sensor::WriteRegister(uint8_t reg, uint8_t value) {
    return WriteRegisterAt(sensor_address_, reg, value);
}

bool BMP280Sensor::ReadRegisterAt(uint8_t address, uint8_t reg, uint8_t* data, size_t len) {
    return i2c_master_write_read_device(kI2CPort, address, &reg, 1, data, len, pdMS_TO_TICKS(100)) == ESP_OK;
}

bool BMP280Sensor::WriteRegisterAt(uint8_t address, uint8_t reg, uint8_t value) {
    const uint8_t data[] = {reg, value};
    return i2c_master_write_to_device(kI2CPort, address, data, sizeof(data), pdMS_TO_TICKS(100)) == ESP_OK;
}

void BMP280Sensor::DeinitializeBus() {
    if (!bus_initialized_) return;
    esp_err_t result = i2c_driver_delete(kI2CPort);
    if (result != ESP_OK) {
        CONSOLE_ERROR("BMP280Sensor::DeinitializeBus", "I2C driver removal failed: %s.", esp_err_to_name(result));
    }
    bus_initialized_ = false;
    portENTER_CRITICAL(&readout_lock_);
    sensor_type_ = SensorType::kUnknown;
    portEXIT_CRITICAL(&readout_lock_);
    sensor_address_ = 0;
}

void BMP280Sensor::ClearReadout() {
    portENTER_CRITICAL(&readout_lock_);
    pressure_hpa_ = 0.0f;
    temperature_deg_c_ = 0.0f;
    pressure_altitude_ft_ = 0;
    sample_timestamp_ms_ = 0;
    portEXIT_CRITICAL(&readout_lock_);
}
