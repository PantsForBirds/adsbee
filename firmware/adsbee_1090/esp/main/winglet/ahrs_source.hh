#pragma once

#include <stdint.h>

#include "hal.hh"

/**
 * Attitude for the GDL90 AHRS messages: SensorFusion on the ADSBee Winglet, a fake in the host tests. IsValid() is the
 * one validity rule for those messages.
 */
class AHRSSource {
   public:
    // No fresh fused sample for this long = stalled source. 3 periods of the slowest attitude input (the 30 Hz IMU
    // quaternion), 10 main-loop periods, and half the 200 ms AHRS message interval, so at most one message carries
    // the last attitude of a stalled IMU.
    static constexpr uint64_t kStaleTimeoutUs = 100'000;

    // Attitude usable: the source has one and its last fused sample is under kStaleTimeoutUs old. Valid again by
    // itself when samples return.
    bool IsValid() const {
        const uint64_t sample_us = LastFusedSampleUs();
        return HasAttitude() && sample_us != 0 && get_time_since_boot_us() - sample_us <= kStaleTimeoutUs;
    }

    // Time of the newest input of the current attitude, us since boot (0: none yet); t-0577 KEYLAT sample age / rate.
    uint64_t FusedSampleUs() const { return LastFusedSampleUs(); }

    // Attitude good enough to report as valid (GDL90 0x7FFF / 0xFFFF fields otherwise).
    virtual bool IsAttitudeValid() const = 0;
    virtual float GetRollDeg() const = 0;   // + = right side down
    virtual float GetPitchDeg() const = 0;  // + = nose up
    virtual float GetHeadingDeg() const = 0;  // magnetic, 0..360
    virtual bool IsHeadingValid() const = 0;
    virtual float GetTrackHeadingDeg() const = 0;  // gyro heading slaved to the GNSS track, deg true 0..360
    virtual bool IsTrackHeadingValid() const = 0;
    virtual float GetSlipSkidDeg() const = 0;  // NAN if not available, as the getters below
    virtual float GetTurnRateDps() const = 0;
    virtual float GetGLoad() const = 0;

   protected:
    ~AHRSSource() = default;
    virtual bool HasAttitude() const = 0;
    // get_time_since_boot_us() of the newest input the current attitude is fused from, 0 = none yet.
    virtual uint64_t LastFusedSampleUs() const = 0;
};
