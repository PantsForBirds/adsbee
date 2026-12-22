#pragma once

#include <cstdint>

/**
 * Converts a geometric altitude (WGS-84) to baro altitude with the median geometric-minus-baro difference of nearby
 * ADS-B aircraft at a similar altitude. AircraftDictionary::Update() refills it; an empty one is never available.
 */
class BaroAltitude {
   public:
    static constexpr uint32_t kMaxDistanceM = 92600;  // 50 NM.
    static constexpr int32_t kAltitudeBandFt = 5000;  // The difference grows with altitude: compare like with like.
    static constexpr uint16_t kMinAircraft = 3;
    static constexpr uint16_t kMaxAircraft = 16;  // The nearest are kept.

    void Clear() { num_ = 0; }

    // True with at least kMinAircraft aircraft; FromGeometric() still needs them within kAltitudeBandFt.
    bool IsAvailable() const { return num_ >= kMinAircraft; }

    // Adds a ModeSAircraft or UATAircraft if it is airborne, within kMaxDistanceM and reports both altitudes.
    template <typename T>
    void AddAircraft(const T& aircraft) {
        if (!aircraft.HasBitFlag(T::kBitFlagIsAirborne) || !aircraft.HasBitFlag(T::kBitFlagBaroAltitudeValid) ||
            !aircraft.HasBitFlag(T::kBitFlagGNSSAltitudeValid) || aircraft.distance_m > kMaxDistanceM) {
            return;
        }
        uint16_t i = num_;
        if (num_ == kMaxAircraft) {  // Full: replace the farthest if this one is nearer.
            i = 0;
            for (uint16_t j = 1; j < kMaxAircraft; j++) {
                if (samples_[j].distance_m > samples_[i].distance_m) i = j;
            }
            if (aircraft.distance_m >= samples_[i].distance_m) return;
        } else {
            num_++;
        }
        samples_[i] = {aircraft.gnss_altitude_ft, aircraft.gnss_altitude_ft - aircraft.baro_altitude_ft,
                       aircraft.distance_m};
    }

    // False if fewer than kMinAircraft aircraft are within kAltitudeBandFt of geometric_ft; baro_ft is unchanged.
    bool FromGeometric(int32_t geometric_ft, int32_t& baro_ft) const {
        if (!IsAvailable()) return false;
        int32_t sorted[kMaxAircraft];
        uint16_t n = 0;
        for (uint16_t i = 0; i < num_; i++) {
            const int32_t d = samples_[i].geometric_ft - geometric_ft;
            if (d > kAltitudeBandFt || d < -kAltitudeBandFt) continue;
            uint16_t j = n++;  // Insertion sort.
            for (; j > 0 && sorted[j - 1] > samples_[i].difference_ft; j--) sorted[j] = sorted[j - 1];
            sorted[j] = samples_[i].difference_ft;
        }
        if (n < kMinAircraft) return false;
        baro_ft = geometric_ft - (n % 2 ? sorted[n / 2] : (sorted[n / 2 - 1] + sorted[n / 2]) / 2);
        return true;
    }

   private:
    struct Sample {
        int32_t geometric_ft;
        int32_t difference_ft;
        uint32_t distance_m;
    };
    Sample samples_[kMaxAircraft] = {};
    uint16_t num_ = 0;
};
