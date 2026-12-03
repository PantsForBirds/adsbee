#include "aircraft_dictionary.hh"
#include "awb_test_utils.hh"
#include "gtest/gtest.h"
#include "pressure_altitude.hh"

namespace {

constexpr uint32_t kNowMs = 100000;

// An airborne Mode S aircraft heard just now, 10 km away, reporting both altitudes.
ModeSAircraft Qualified(int32_t baro_ft, int32_t geometric_ft, uint32_t icao = 0xBEE001) {
    ModeSAircraft aircraft(icao);
    aircraft.baro_altitude_ft = baro_ft;
    aircraft.gnss_altitude_ft = geometric_ft;
    aircraft.distance_m = 10000;
    aircraft.last_message_timestamp_ms = kNowMs;
    aircraft.WriteBitFlag(ModeSAircraft::kBitFlagIsAirborne, true);
    aircraft.WriteBitFlag(ModeSAircraft::kBitFlagBaroAltitudeValid, true);
    aircraft.WriteBitFlag(ModeSAircraft::kBitFlagGNSSAltitudeValid, true);
    return aircraft;
}

}  // namespace

TEST(PressureAltitude, MedianOfNearbyAircraftRejectsAnOutlier) {
    PressureAltitude pa;
    pa.Begin(kNowMs);
    pa.AddSample({3000, 200, 1000});
    pa.AddSample({4000, 225, 2000});
    pa.AddSample({5000, 250, 3000});
    pa.AddSample({4500, 3000, 4000});  // A transmitter reporting nonsense.
    int32_t pressure_ft = 0;
    ASSERT_TRUE(pa.FromGeometric(4000, pressure_ft));
    EXPECT_EQ(pressure_ft, 4000 - (225 + 250) / 2);  // Even count: mean of the middle two.
    pa.AddSample({4200, 230, 5000});
    ASSERT_TRUE(pa.FromGeometric(4000, pressure_ft));
    EXPECT_EQ(pressure_ft, 4000 - 230);
}

TEST(PressureAltitude, NoEstimateWithFewerThanThreeAircraftInTheBand) {
    PressureAltitude pa;
    pa.Begin(kNowMs);
    int32_t pressure_ft = 12345;
    EXPECT_FALSE(pa.FromGeometric(1000, pressure_ft));
    pa.AddSample({1500, 100, 1000});
    pa.AddSample({2500, 100, 1000});
    pa.AddSample({35000, 1500, 1000});  // Cruising: the difference grows with altitude, so it doesn't count at 1000 ft.
    pa.AddSample({36000, 1500, 1000});
    EXPECT_FALSE(pa.FromGeometric(1000, pressure_ft));
    EXPECT_EQ(pressure_ft, 12345);  // Unchanged.
    EXPECT_EQ(pa.FromGeometricOrSame(1000), 1000);
    pa.AddSample({6000, 100, 1000});  // Exactly kAltitudeBandFt above.
    EXPECT_TRUE(pa.FromGeometric(1000, pressure_ft));
    EXPECT_EQ(pressure_ft, 900);
    EXPECT_EQ(pa.FromGeometricOrSame(1000), 900);
}

TEST(PressureAltitude, ImplausibleDifferenceIgnored) {
    PressureAltitude pa;
    pa.Begin(kNowMs);
    pa.AddSample({1000, PressureAltitude::kMaxDifferenceFt + 1, 1000});
    pa.AddSample({1000, -PressureAltitude::kMaxDifferenceFt - 1, 1000});
    EXPECT_EQ(pa.NumSamples(), 0);
}

TEST(PressureAltitude, KeepsTheNearestAircraft) {
    PressureAltitude pa;
    pa.Begin(kNowMs);
    for (uint16_t i = 0; i < PressureAltitude::kMaxSamples; i++) pa.AddSample({1000, 500, 50000});
    pa.AddSample({1000, 100, 60000});  // Farther than all: dropped.
    EXPECT_EQ(pa.FromGeometricOrSame(1000), 500);
    for (uint16_t i = 0; i < PressureAltitude::kMaxSamples; i++) pa.AddSample({1000, 100, 1000});  // Nearer: replace.
    EXPECT_EQ(pa.NumSamples(), PressureAltitude::kMaxSamples);
    EXPECT_EQ(pa.FromGeometricOrSame(1000), 900);
}

TEST(PressureAltitude, WhichAircraftQualify) {
    PressureAltitude pa;
    pa.Begin(kNowMs);
    pa.AddAircraft(Qualified(1000, 1100), kNowMs);
    EXPECT_EQ(pa.NumSamples(), 1);

    ModeSAircraft on_ground = Qualified(1000, 1100);
    on_ground.WriteBitFlag(ModeSAircraft::kBitFlagIsAirborne, false);
    ModeSAircraft no_baro = Qualified(1000, 1100);
    no_baro.WriteBitFlag(ModeSAircraft::kBitFlagBaroAltitudeValid, false);
    ModeSAircraft no_geometric = Qualified(1000, 1100);
    no_geometric.WriteBitFlag(ModeSAircraft::kBitFlagGNSSAltitudeValid, false);
    ModeSAircraft old = Qualified(1000, 1100);
    old.last_message_timestamp_ms = kNowMs - PressureAltitude::kMaxAgeMs - 1;
    ModeSAircraft far = Qualified(1000, 1100);
    far.distance_m = PressureAltitude::kMaxDistanceM + 1;
    ModeSAircraft unknown_distance = Qualified(1000, 1100);
    unknown_distance.distance_m = Aircraft::kDistanceUnknown;
    for (const ModeSAircraft* aircraft : {&on_ground, &no_baro, &no_geometric, &old, &far, &unknown_distance}) {
        pa.AddAircraft(*aircraft, kNowMs);
    }
    EXPECT_EQ(pa.NumSamples(), 1);

    ModeSAircraft just_heard = Qualified(1000, 1100);
    just_heard.last_message_timestamp_ms = kNowMs + 5;  // Heard after the update started: not "old".
    pa.AddAircraft(just_heard, kNowMs);
    UATAircraft uat(0xBEE002);
    uat.baro_altitude_ft = 1000;
    uat.gnss_altitude_ft = 1100;
    uat.distance_m = 1000;
    uat.last_message_timestamp_ms = kNowMs;
    uat.WriteBitFlag(UATAircraft::kBitFlagIsAirborne, true);
    uat.WriteBitFlag(UATAircraft::kBitFlagBaroAltitudeValid, true);
    uat.WriteBitFlag(UATAircraft::kBitFlagGNSSAltitudeValid, true);
    pa.AddAircraft(uat, kNowMs);
    EXPECT_EQ(pa.NumSamples(), 3);
    EXPECT_EQ(pa.FromGeometricOrSame(1100), 1000);

    pa.Begin(kNowMs + 1000);  // A new update starts empty.
    EXPECT_EQ(pa.NumSamples(), 0);
}

TEST(PressureAltitude, OwnBarometerBeatsAircraftInItsBandUntilStale) {
    PressureAltitude pa;
    pa.Begin(kNowMs);
    for (int i = 0; i < 3; i++) pa.AddSample({1000, 100, 1000});
    pa.SetBarometer(1200, 1150, kNowMs);
    EXPECT_EQ(pa.FromGeometricOrSame(1000), 950);     // 50 ft from the barometer, not 100 from the aircraft.
    EXPECT_EQ(pa.FromGeometricOrSame(20000), 20000);  // Outside its band, and no aircraft there.
    pa.Begin(kNowMs + PressureAltitude::kMaxBarometerAgeMs);
    for (int i = 0; i < 3; i++) pa.AddSample({1000, 100, 1000});
    EXPECT_EQ(pa.FromGeometricOrSame(1000), 950);
    pa.Begin(kNowMs + PressureAltitude::kMaxBarometerAgeMs + 1);
    for (int i = 0; i < 3; i++) pa.AddSample({1000, 100, 1000});
    EXPECT_EQ(pa.FromGeometricOrSame(1000), 900);
}

TEST(PressureAltitude, DictionaryUpdateFillsItFromNearbyADSB) {
    AircraftDictionary dictionary;
    dictionary.SetReferencePosition(DegToAWB(37.5f), DegToAWB(-122.0f));
    const float latitudes[] = {37.55f, 37.6f, 37.45f, 39.5f};  // The last is ~220 km away.
    for (uint32_t i = 0; i < 4; i++) {
        ModeSAircraft* aircraft = dictionary.InsertAircraft(Qualified(3000, 3000 + 150 + 10 * i, 0xBEE010 + i));
        ASSERT_NE(aircraft, nullptr);
        aircraft->latitude_awb = DegToAWB(latitudes[i]);
        aircraft->longitude_awb = DegToAWB(-122.0f);
        aircraft->distance_m = Aircraft::kDistanceUnknown;  // Update() measures it.
        aircraft->distance_reference_epoch = UINT16_MAX;    // Not measured yet.
        aircraft->WriteBitFlag(ModeSAircraft::kBitFlagPositionValid, true);
    }
    dictionary.Update(kNowMs);
    EXPECT_EQ(dictionary.pressure_altitude.NumSamples(), 3);
    EXPECT_EQ(dictionary.pressure_altitude.FromGeometricOrSame(3160), 3000);  // Median difference 160 ft.
}
