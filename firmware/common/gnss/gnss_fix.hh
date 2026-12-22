#pragma once

#include <cstdint>

#include "macros.hh"            // Clamp.
#include "unit_conversions.hh"  // CentimetersToFeetRounded.

/**
 * One GNSS snapshot as the RP2040 saw it at a given time (GNSSReceiver::Snapshot). Every *_valid means "reported by
 * the receiver AND fresh at snapshot time", so consumers never apply timeouts. All defaults = no GNSS.
 *
 * Part of ObjectDictionary::RP2040DeviceStatus: the RP2040 and ESP32 images change together. Bump kLayoutVersion with
 * any layout change, so an ESP32 that is not yet reflashed rejects the status instead of misreading it.
 */
struct __attribute__((packed)) GNSSFix {
    static constexpr uint8_t kLayoutVersion = 1;
    static constexpr uint32_t kStaleTimeoutMs = 5000;  // A value older than this is not valid.

    uint8_t layout_version = kLayoutVersion;
    bool enabled = false;         // Receiver configured and active.
    bool position_valid = false;  // Position fix.
    uint32_t latitude_awb = 0;    // WGS-84, AWB (see geo_utils.hh).
    uint32_t longitude_awb = 0;
    int32_t altitude_msl_ft = 0;  // GGA altitude, above mean sea level.
    float heading_deg = 0.0f;     // Course over ground, degrees from true north.
    int32_t speed_kts = 0;
    uint8_t num_satellites = 0;
    bool hdop_valid = false;
    uint16_t hdop_hundredths = 0;  // Horizontal dilution of precision x 100.
    // GGA geoid separation: height of the geoid (MSL) above the WGS-84 ellipsoid.
    bool geoid_separation_valid = false;
    int32_t geoid_separation_cm = 0;
    bool altitude_std_dev_valid = false;  // GST altitude error, 1 sigma.
    int32_t altitude_std_dev_cm = 0;
    bool utc_valid = false;
    uint32_t utc_ms_of_day = 0;  // UTC at the snapshot time.

    /**
     * Height above the WGS-84 ellipsoid (HAE) of a GNSS altitude above MSL: MSL + geoid separation. Integer math only.
     * @param[in] msl_altitude_ft GNSS altitude above MSL, feet.
     * @param[out] hae_ft Height above the ellipsoid, feet.
     * @retval False without a valid geoid separation, or with one outside the real +/-110 m (a bad sentence).
     */
    bool HeightAboveEllipsoidFt(int32_t msl_altitude_ft, int32_t& hae_ft) const {
        const int32_t kMaxGeoidSeparationCm = 100000;
        // Far outside the 16-bit GDL90 field (+/-163,840 ft); bounds the sum below.
        const int32_t kMaxAltitudeFt = 1000000;
        if (!geoid_separation_valid || geoid_separation_cm > kMaxGeoidSeparationCm ||
            geoid_separation_cm < -kMaxGeoidSeparationCm) {
            return false;
        }
        hae_ft =
            Clamp(msl_altitude_ft, -kMaxAltitudeFt, kMaxAltitudeFt) + CentimetersToFeetRounded(geoid_separation_cm);
        return true;
    }
    bool HeightAboveEllipsoidFt(int32_t& hae_ft) const { return HeightAboveEllipsoidFt(altitude_msl_ft, hae_ft); }
};
static_assert(sizeof(GNSSFix) == 42, "GNSSFix is part of RP2040DeviceStatus: bump kLayoutVersion with its layout.");
