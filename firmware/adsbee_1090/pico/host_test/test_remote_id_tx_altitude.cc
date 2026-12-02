#include "gtest/gtest.h"
#include "remote_id_tx.hh"

// ASTM F3411 geodetic altitude is height above the WGS-84 ellipsoid (HAE); a GNSS receiver reports MSL.
TEST(RemoteIDTransmitter, GeodeticAltitudeFromGNSSIsHeightAboveEllipsoid) {
    SettingsManager::RxPosition pos;
    pos.source = SettingsManager::RxPosition::kPositionSourceGNSS;
    pos.gnss_altitude_ft = 1000;  // MSL.
    GNSSFix gnss;
    gnss.position_valid = true;
    gnss.altitude_msl_ft = 1000;
    gnss.geoid_separation_valid = true;
    gnss.geoid_separation_cm = -3250;  // -106.6 ft.

    float altitude_m = 0;
    ASSERT_TRUE(RemoteIDTransmitter::GeodeticAltitudeM(pos, gnss, altitude_m));
    EXPECT_NEAR(altitude_m, 893 * 0.3048f, 0.01f);

    // Without a fresh geoid separation the altitude is unknown, not MSL.
    gnss.geoid_separation_valid = false;
    altitude_m = 123;
    EXPECT_FALSE(RemoteIDTransmitter::GeodeticAltitudeM(pos, gnss, altitude_m));
    EXPECT_EQ(altitude_m, 123);
}

TEST(RemoteIDTransmitter, GeodeticAltitudeOfOtherSources) {
    SettingsManager::RxPosition pos;
    pos.gnss_altitude_ft = 1000;
    GNSSFix no_gnss;
    float altitude_m = 0;

    // A fixed position is sent as entered.
    pos.source = SettingsManager::RxPosition::kPositionSourceFixed;
    ASSERT_TRUE(RemoteIDTransmitter::GeodeticAltitudeM(pos, no_gnss, altitude_m));
    EXPECT_NEAR(altitude_m, 304.8f, 0.01f);

    // Never transmitted as our own position.
    for (auto source : {SettingsManager::RxPosition::kPositionSourceNone,
                        SettingsManager::RxPosition::kPositionSourceLowestAircraft,
                        SettingsManager::RxPosition::kPositionSourceAircraftMatchingICAO}) {
        pos.source = source;
        EXPECT_FALSE(RemoteIDTransmitter::GeodeticAltitudeM(pos, no_gnss, altitude_m)) << static_cast<int>(source);
    }
}
