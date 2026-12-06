#pragma once

#include <cmath>
#include <cstdint>

namespace PressureAltitude {

static constexpr float kMinPressureHpa = 300.0f;
static constexpr float kMaxPressureHpa = 1100.0f;
static constexpr float kMinReferencePressureHpa = 800.0f;
static constexpr float kMaxReferencePressureHpa = 1100.0f;

inline bool CalculateFeet(float pressure_hpa, float reference_hpa, int32_t& altitude_ft) {
    if (!(pressure_hpa >= kMinPressureHpa && pressure_hpa <= kMaxPressureHpa) ||
        !(reference_hpa >= kMinReferencePressureHpa && reference_hpa <= kMaxReferencePressureHpa)) {
        return false;
    }

    const double ratio = static_cast<double>(pressure_hpa) / reference_hpa;
    const double altitude = 145366.45 * (1.0 - std::pow(ratio, 0.190284));
    if (!std::isfinite(altitude)) {
        return false;
    }
    altitude_ft = static_cast<int32_t>(std::lround(altitude));
    return true;
}

}  // namespace PressureAltitude
