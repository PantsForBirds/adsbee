#pragma once

#include <cstdint>

/**
 * Pressure altitude from a geometric altitude (height above the WGS-84 ellipsoid), for outputs whose altitude field is
 * pressure altitude: subtracts the local geometric-minus-pressure difference reported by nearby ADS-B aircraft (the
 * median of those at a similar altitude, since the difference grows with altitude), or measured by a barometer of our
 * own. AircraftDictionary::Update() refills it.
 */
class PressureAltitude {
   public:
    static constexpr uint32_t kMaxDistanceM = 92600;   // 50 NM: farther aircraft are under another pressure.
    static constexpr uint32_t kMaxAgeMs = 30000;       // Aircraft last heard longer ago don't count.
    static constexpr int32_t kAltitudeBandFt = 5000;   // Only aircraft this close to the queried altitude count.
    static constexpr uint16_t kMinAircraft = 3;        // Fewer in the band: no estimate.
    static constexpr int32_t kMaxDifferenceFt = 5000;  // Larger differences are bad data.
    static constexpr uint16_t kMaxSamples = 16;        // The nearest aircraft are kept.
    static constexpr uint32_t kMaxBarometerAgeMs = 5000;

    struct Sample {
        int32_t geometric_ft;
        int32_t difference_ft;  // Geometric minus pressure altitude.
        uint32_t distance_m;
    };

    // Starts a refill: forgets every aircraft, and the barometer once it is older than kMaxBarometerAgeMs.
    void Begin(uint32_t timestamp_ms) {
        num_samples_ = 0;
        if (barometer_valid_ && timestamp_ms - barometer_timestamp_ms_ > kMaxBarometerAgeMs) barometer_valid_ = false;
    }

    /**
     * Adds an ADS-B aircraft (ModeSAircraft or UATAircraft) if it qualifies: airborne, heard within kMaxAgeMs, within
     * kMaxDistanceM, both altitudes valid and a plausible difference. Keeps the kMaxSamples nearest.
     */
    template <typename T>
    void AddAircraft(const T& aircraft, uint32_t timestamp_ms) {
        if (!aircraft.HasBitFlag(T::kBitFlagIsAirborne) || !aircraft.HasBitFlag(T::kBitFlagBaroAltitudeValid) ||
            !aircraft.HasBitFlag(T::kBitFlagGNSSAltitudeValid) ||
            static_cast<int32_t>(timestamp_ms - aircraft.last_message_timestamp_ms) > static_cast<int32_t>(kMaxAgeMs) ||
            aircraft.distance_m > kMaxDistanceM) {
            return;
        }
        AddSample(
            {aircraft.gnss_altitude_ft, aircraft.gnss_altitude_ft - aircraft.baro_altitude_ft, aircraft.distance_m});
    }

    void AddSample(const Sample& sample) {
        if (sample.difference_ft > kMaxDifferenceFt || sample.difference_ft < -kMaxDifferenceFt) return;
        uint16_t slot = num_samples_;
        if (num_samples_ == kMaxSamples) {
            slot = 0;  // Full: replace the farthest, if this one is nearer.
            for (uint16_t i = 1; i < kMaxSamples; i++) {
                if (samples_[i].distance_m > samples_[slot].distance_m) slot = i;
            }
            if (sample.distance_m >= samples_[slot].distance_m) return;
        } else {
            num_samples_++;
        }
        samples_[slot] = sample;
    }

    // A barometer of our own (Winglet): its pressure altitude at our geometric altitude. Beats the aircraft in its
    // band.
    void SetBarometer(int32_t geometric_ft, int32_t pressure_ft, uint32_t timestamp_ms) {
        barometer_valid_ = true;
        barometer_geometric_ft_ = geometric_ft;
        barometer_difference_ft_ = geometric_ft - pressure_ft;
        barometer_timestamp_ms_ = timestamp_ms;
    }

    /**
     * @param[in] geometric_ft Height above the WGS-84 ellipsoid.
     * @param[out] pressure_ft Pressure altitude (29.92 inHg).
     * @retval False without an estimate for this altitude: pressure_ft is unchanged.
     */
    bool FromGeometric(int32_t geometric_ft, int32_t& pressure_ft) const {
        if (barometer_valid_ && InBand(barometer_geometric_ft_, geometric_ft)) {
            pressure_ft = geometric_ft - barometer_difference_ft_;
            return true;
        }
        int32_t differences[kMaxSamples];
        uint16_t n = 0;
        for (uint16_t i = 0; i < num_samples_; i++) {
            if (!InBand(samples_[i].geometric_ft, geometric_ft)) continue;
            // Insertion sort: at most kMaxSamples.
            uint16_t j = n++;
            for (; j > 0 && differences[j - 1] > samples_[i].difference_ft; j--) differences[j] = differences[j - 1];
            differences[j] = samples_[i].difference_ft;
        }
        if (n < kMinAircraft) return false;
        const int32_t median = n % 2 ? differences[n / 2] : (differences[n / 2 - 1] + differences[n / 2]) / 2;
        pressure_ft = geometric_ft - median;
        return true;
    }

    // Pressure altitude when there is an estimate, else the geometric altitude unchanged.
    int32_t FromGeometricOrSame(int32_t geometric_ft) const {
        int32_t pressure_ft = geometric_ft;
        FromGeometric(geometric_ft, pressure_ft);
        return pressure_ft;
    }

    uint16_t NumSamples() const { return num_samples_; }

   private:
    static bool InBand(int32_t a_ft, int32_t b_ft) {
        return a_ft - b_ft <= kAltitudeBandFt && b_ft - a_ft <= kAltitudeBandFt;
    }

    Sample samples_[kMaxSamples] = {};
    uint16_t num_samples_ = 0;
    bool barometer_valid_ = false;
    int32_t barometer_geometric_ft_ = 0;
    int32_t barometer_difference_ft_ = 0;
    uint32_t barometer_timestamp_ms_ = 0;
};
