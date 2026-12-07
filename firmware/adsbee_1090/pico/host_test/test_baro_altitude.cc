#include "aircraft_dictionary.hh"
#include "awb_test_utils.hh"
#include "flarm_nmea.hh"
#include "gdl90_utils.hh"
#include "gtest/gtest.h"
#include "baro_altitude.hh"

// An airborne Mode S aircraft 10 km away reporting both altitudes.
static ModeSAircraft Nearby(int32_t geometric_ft, int32_t difference_ft, uint32_t icao = 0xBEE001) {
    ModeSAircraft aircraft(icao);
    aircraft.gnss_altitude_ft = geometric_ft;
    aircraft.baro_altitude_ft = geometric_ft - difference_ft;
    aircraft.distance_m = 10000;
    aircraft.WriteBitFlag(ModeSAircraft::kBitFlagIsAirborne, true);
    aircraft.WriteBitFlag(ModeSAircraft::kBitFlagBaroAltitudeValid, true);
    aircraft.WriteBitFlag(ModeSAircraft::kBitFlagGNSSAltitudeValid, true);
    return aircraft;
}

TEST(BaroAltitude, MedianOfAtLeastThreeAtSimilarAltitude) {
    BaroAltitude ba;
    int32_t baro_ft = 12345;
    EXPECT_FALSE(ba.IsAvailable());
    ba.AddAircraft(Nearby(3000, 200));
    ba.AddAircraft(Nearby(4000, 250));
    EXPECT_FALSE(ba.IsAvailable());
    ba.AddAircraft(Nearby(35000, 1500));  // Cruising: outside the band at 4000 ft.
    EXPECT_TRUE(ba.IsAvailable());
    EXPECT_FALSE(ba.FromGeometric(4000, baro_ft));
    EXPECT_EQ(baro_ft, 12345);
    ba.AddAircraft(Nearby(5000, 3000));  // Bad data: the median ignores it.
    ASSERT_TRUE(ba.FromGeometric(4000, baro_ft));
    EXPECT_EQ(baro_ft, 4000 - 250);

    ModeSAircraft far = Nearby(4000, 100), on_ground = Nearby(4000, 100), no_baro = Nearby(4000, 100);
    far.distance_m = Aircraft::kDistanceUnknown;
    on_ground.WriteBitFlag(ModeSAircraft::kBitFlagIsAirborne, false);
    no_baro.WriteBitFlag(ModeSAircraft::kBitFlagBaroAltitudeValid, false);
    for (const ModeSAircraft& a : {far, on_ground, no_baro}) ba.AddAircraft(a);
    ASSERT_TRUE(ba.FromGeometric(4000, baro_ft));
    EXPECT_EQ(baro_ft, 4000 - 250);  // None of them counted.

    for (uint16_t i = 0; i < BaroAltitude::kMaxAircraft; i++) {  // Nearer ones replace the farther.
        ModeSAircraft near = Nearby(4000, 100);
        near.distance_m = 1000;
        ba.AddAircraft(near);
    }
    ASSERT_TRUE(ba.FromGeometric(4000, baro_ft));
    EXPECT_EQ(baro_ft, 3900);
}

TEST(BaroAltitude, DictionaryUpdateUsesNearbyADSB) {
    AircraftDictionary dictionary;
    dictionary.SetReferencePosition(DegToAWB(37.5f), DegToAWB(-122.0f));
    const float latitudes[] = {37.55f, 37.6f, 37.45f, 39.5f};  // The last is ~220 km away.
    for (uint32_t i = 0; i < 4; i++) {
        ModeSAircraft* aircraft = dictionary.InsertAircraft(Nearby(3150 + 10 * i, 150 + 10 * i, 0xBEE010 + i));
        ASSERT_NE(aircraft, nullptr);
        aircraft->latitude_awb = DegToAWB(latitudes[i]);
        aircraft->longitude_awb = DegToAWB(-122.0f);
        aircraft->distance_m = Aircraft::kDistanceUnknown;  // Update() measures it.
        aircraft->distance_reference_epoch = UINT16_MAX;
        aircraft->WriteBitFlag(ModeSAircraft::kBitFlagPositionValid, true);
        aircraft->last_message_timestamp_ms = 1000;
    }
    dictionary.Update(1000);
    int32_t baro_ft;
    ASSERT_TRUE(dictionary.baro_altitude.FromGeometric(3160, baro_ft));
    EXPECT_EQ(baro_ft, 3000);  // Median of 150, 160, 170; not the far one's 180.
}

TEST(BaroAltitude, GDL90AndFLARMOwnshipAndTraffic) {
    BaroAltitude ba;
    for (int i = 0; i < 3; i++) ba.AddAircraft(Nearby(2000, 200));
    SettingsManager::RxPosition rx_position;
    rx_position.source = SettingsManager::RxPosition::kPositionSourceGNSS;
    rx_position.gnss_altitude_ft = 2100;  // MSL.
    GNSSFix gnss;
    gnss.geoid_separation_valid = true;
    gnss.geoid_separation_cm = -3048;  // HAE = 2100 - 100 = 2000 ft.

    // GDL90 ownship: baro altitude when available, else invalid (0xFFF) as before.
    GDL90Reporter::GDL90TargetReportData data;
    ASSERT_TRUE(GDL90Reporter::BuildOwnshipReportData(data, rx_position, true, gnss, ba));
    EXPECT_EQ(data.altitude_ft, 1800);
    ASSERT_TRUE(GDL90Reporter::BuildOwnshipReportData(data, rx_position, true, gnss));
    EXPECT_EQ(data.altitude_ft, INT32_MIN);

    // GDL90 Remote ID / ADS-L traffic: converted with an estimate, else geometric as before.
    // The reporter reads the dictionary's estimate by reference, so a refill is seen without copying.
    BaroAltitude dictionary_baro_altitude;
    GDL90Reporter reporter(dictionary_baro_altitude);
    EXPECT_EQ(reporter.BaroFt(2000), 2000);
    dictionary_baro_altitude = ba;
    EXPECT_EQ(reporter.BaroFt(2000), 1800);
    EXPECT_EQ(reporter.BaroFt(20000), 20000);  // No aircraft in that band.

    // FLARM GNSS ownship gets a baro altitude (PGRMZ).
    FLARMNMEAReporter::Ownship own;
    ASSERT_TRUE(FLARMNMEAReporter::OwnshipFromRxPosition(own, rx_position, true, gnss, ba));
    EXPECT_TRUE(own.baro_altitude_valid);
    EXPECT_EQ(own.baro_altitude_ft, 1800);
    ASSERT_TRUE(FLARMNMEAReporter::OwnshipFromRxPosition(own, rx_position, true, gnss));
    EXPECT_FALSE(own.baro_altitude_valid);
}
