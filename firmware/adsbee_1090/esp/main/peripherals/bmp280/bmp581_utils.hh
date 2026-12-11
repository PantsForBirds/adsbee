#pragma once

#include <cmath>
#include <cstdint>

namespace BMP581 {

inline bool DecodeSample(const uint8_t sample[6], float& pressure_hpa, float& temperature_deg_c) {
    const uint32_t temperature_u24 = (static_cast<uint32_t>(sample[2]) << 16) |
                                     (static_cast<uint32_t>(sample[1]) << 8) | sample[0];
    const uint32_t pressure_raw = (static_cast<uint32_t>(sample[5]) << 16) |
                                  (static_cast<uint32_t>(sample[4]) << 8) | sample[3];
    const int32_t temperature_raw = (temperature_u24 & 0x800000U) != 0
                                        ? static_cast<int32_t>(temperature_u24) - 0x1000000
                                        : static_cast<int32_t>(temperature_u24);
    const float decoded_temperature = static_cast<float>(temperature_raw) / 65536.0f;
    const float decoded_pressure = static_cast<float>(pressure_raw) / 6400.0f;

    if (pressure_raw == 0 || !std::isfinite(decoded_pressure) || !std::isfinite(decoded_temperature) ||
        decoded_pressure < 300.0f || decoded_pressure > 1250.0f || decoded_temperature < -40.0f ||
        decoded_temperature > 85.0f) {
        return false;
    }

    pressure_hpa = decoded_pressure;
    temperature_deg_c = decoded_temperature;
    return true;
}

}  // namespace BMP581
