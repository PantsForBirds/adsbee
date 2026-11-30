#include "winglet_gdl90.hh"

#include <math.h>

#include "peripherals/sensor_fusion.hh"
#include "peripherals/spa06_003.hh"
#include "unit_conversions.hh"

namespace WingletGDL90 {

namespace {
SensorFusion* fusion_ = nullptr;
Spl06003* barometer_ = nullptr;
uint32_t last_ahrs_timestamp_ms_ = 0;
bool ahrs_due_ = false;
}  // namespace

void SetSources(SensorFusion* fusion, Spl06003* barometer) {
    fusion_ = fusion;
    barometer_ = barometer;
}

void SetOwnshipPressureAltitude(GDL90Reporter::GDL90TargetReportData& ownship_data) {
    if (barometer_ != nullptr && barometer_->IsInitialized()) {
        ownship_data.altitude_ft = MetersToFeet(static_cast<int>(barometer_->GetAltitudeMeters()));
    }
}

uint16_t WriteMessage(GDL90Reporter& gdl90, uint32_t timestamp_ms, uint16_t index, uint8_t* buf, uint16_t buf_len) {
    if (fusion_ == nullptr || !fusion_->IsValid()) return 0;
    if (index == 0) {
        ahrs_due_ = timestamp_ms - last_ahrs_timestamp_ms_ > kAHRSReportingIntervalMs;
        if (ahrs_due_) last_ahrs_timestamp_ms_ = timestamp_ms;
    }
    // Both AHRS dialects, so every client is covered: the Stratux/iLevil 0x4C message (AvareX) and the ForeFlight
    // 0x65 message. No airspeed source on this hardware. The ForeFlight message negates roll relative to the Stratux
    // convention. Heading as Stratux does it: the 0x4C heading is the gyro heading slaved to the GNSS track; the 0x65
    // heading must be a (magnetic) heading, not a track, so it is invalid unless the magnetometer heading is valid.
    // The 0x4C slip/skid is sent negated, as Stratux does.
    const bool attitude_valid = fusion_->IsAttitudeValid();
    switch (index) {
        case 0:
            if (!ahrs_due_) return 0;
            return gdl90.WriteGDL90StratuxAHRSMessage(
                buf, buf_len, fusion_->GetRollDeg(), fusion_->GetPitchDeg(),
                fusion_->IsTrackHeadingValid() ? fusion_->GetTrackHeadingDeg() : NAN, attitude_valid,
                -fusion_->GetSlipSkidDeg(), fusion_->GetTurnRateDps(), fusion_->GetGLoad());
        case 1:
            if (!ahrs_due_) return 0;
            return gdl90.WriteGDL90ForeFlightAHRSMessage(buf, buf_len, -fusion_->GetRollDeg(), fusion_->GetPitchDeg(),
                                                         fusion_->IsHeadingValid() ? fusion_->GetHeadingDeg() : NAN,
                                                         /*heading_is_magnetic=*/true, attitude_valid);
        default:
            return 0;
    }
}

}  // namespace WingletGDL90
