#include <algorithm>
#include <cstring>
#include <vector>

#include "aircraft_dictionary.hh"
#include "awb_test_utils.hh"
#include "beast_utils.hh"
#include "decode_utils.hh"  // for location calculation utility functions
#include "gtest/gtest.h"
#include "hal_god_powers.hh"  // for changing timestamp
#include "mode_s_packet.hh"
#include "raw_utils.hh"
#include "settings.hh"

constexpr float kLatDegCloseEnough = 0.001f;
constexpr float kLonDegCloseEnough = 0.0001f;
constexpr float kFloatCloseEnough = 0.0001f;  // FOr generic floats.

TEST(AircraftDictionary, BasicInsertRemove) {
    AircraftDictionary dictionary = AircraftDictionary();
    EXPECT_EQ(dictionary.GetNumAircraft(), 0);
    EXPECT_FALSE(dictionary.RemoveAircraft(12345));

    ModeSAircraft test_aircraft = ModeSAircraft(12345);
    test_aircraft.emitter_category = ADSBTypes::kEmitterCategoryRotorcraft;
    dictionary.InsertAircraft(test_aircraft);
    EXPECT_EQ(dictionary.GetNumAircraft(), 1);
    EXPECT_TRUE(dictionary.ContainsAircraft(test_aircraft.icao_address));

    ModeSAircraft aircraft_out = ModeSAircraft(0);
    EXPECT_NE(aircraft_out.icao_address, test_aircraft.icao_address);
    EXPECT_NE(aircraft_out.emitter_category, test_aircraft.emitter_category);
    EXPECT_TRUE(dictionary.GetAircraft(test_aircraft.icao_address, aircraft_out));
    EXPECT_EQ(aircraft_out.icao_address, test_aircraft.icao_address);
    EXPECT_EQ(aircraft_out.emitter_category, test_aircraft.emitter_category);

    EXPECT_TRUE(dictionary.RemoveAircraft(12345));
    EXPECT_EQ(dictionary.GetNumAircraft(), 0);
}

TEST(AircraftDictionary, InsertThenRemoveTooMany) {
    AircraftDictionary dictionary = AircraftDictionary();
    EXPECT_EQ(dictionary.GetNumAircraft(), 0);

    ModeSAircraft test_aircraft = ModeSAircraft(0);
    test_aircraft.emitter_category = ADSBTypes::kEmitterCategoryGliderSailplane;

    // Insert maximum number of aircraft.
    for (uint16_t i = 0; i < AircraftDictionary::kMaxNumAircraft; i++) {
        test_aircraft.icao_address = i * 599;
        EXPECT_TRUE(dictionary.InsertAircraft(test_aircraft));
        EXPECT_EQ(dictionary.GetNumAircraft(), i + 1);
    }

    // Changing an existing aircraft should be fine.
    test_aircraft.icao_address = 3 * 599;
    EXPECT_TRUE(dictionary.InsertAircraft(test_aircraft));
    EXPECT_TRUE(dictionary.GetAircraftPtr<ModeSAircraft>(
        Aircraft::ICAOToUID(test_aircraft.icao_address, Aircraft::kAircraftTypeModeS)));

    // Remove all aircraft.
    for (uint16_t i = 0; i < AircraftDictionary::kMaxNumAircraft; i++) {
        test_aircraft.icao_address = (AircraftDictionary::kMaxNumAircraft - 1 - i) * 599;
        EXPECT_TRUE(dictionary.RemoveAircraft(test_aircraft.icao_address));
        EXPECT_EQ(dictionary.GetNumAircraft(), AircraftDictionary::kMaxNumAircraft - i - 1);
    }

    // Removing a nonexistent aircraft with a previously valid ICAO address should fail.
    EXPECT_EQ(dictionary.GetNumAircraft(), 0);
    EXPECT_FALSE(dictionary.RemoveAircraft(0));
}

TEST(AircraftDictionary, UseAircraftPtr) {
    AircraftDictionary dictionary = AircraftDictionary();
    ModeSAircraft* aircraft =
        dictionary.GetAircraftPtr<ModeSAircraft>(Aircraft::ICAOToUID(12345, Aircraft::kAircraftTypeModeS));
    EXPECT_TRUE(aircraft);  // aircraft should have been automatically inserted just fine
    aircraft->emitter_category = ADSBTypes::kEmitterCategoryLineObstacle;
    ModeSAircraft aircraft_out;
    ASSERT_TRUE(dictionary.GetAircraft(12345, aircraft_out));
    ASSERT_EQ(aircraft_out.emitter_category, ADSBTypes::kEmitterCategoryLineObstacle);
    aircraft->emitter_category = ADSBTypes::kEmitterCategoryHeavy;
    ASSERT_TRUE(dictionary.GetAircraft(12345, aircraft_out));
    ASSERT_EQ(aircraft_out.emitter_category, ADSBTypes::kEmitterCategoryHeavy);
}

TEST(AircraftDictionary, AccessFakeAircraft) {
    AircraftDictionary dictionary = AircraftDictionary();
    EXPECT_EQ(dictionary.GetNumAircraft(), 0);

    ModeSAircraft test_aircraft = ModeSAircraft(0);
    EXPECT_FALSE(dictionary.GetAircraft(0, test_aircraft));
}

TEST(AircraftDictionary, ApplyAircraftIDMessage) {
    AircraftDictionary dictionary = AircraftDictionary();
    DecodedModeSPacket tpacket = DecodedModeSPacket((char*)"8D76CE88204C9072CB48209A504D");
    EXPECT_TRUE(dictionary.IngestDecodedModeSPacket(tpacket));
    EXPECT_EQ(dictionary.GetNumAircraft(), 1);
    ModeSAircraft aircraft;
    EXPECT_TRUE(dictionary.GetAircraft(0x76CE88, aircraft));
    EXPECT_EQ(aircraft.icao_address, 0x76CE88u);
    EXPECT_EQ(aircraft.transponder_capability, 5);
    EXPECT_EQ(aircraft.emitter_category, ADSBTypes::kEmitterCategoryNoCategoryInfo);
    EXPECT_STREQ(aircraft.callsign, "SIA224  ");

    tpacket = DecodedModeSPacket((char*)"8D7C7181215D01A08208204D8BF1");
    EXPECT_TRUE(dictionary.IngestDecodedModeSPacket(tpacket));
    EXPECT_EQ(dictionary.GetNumAircraft(), 2);
    EXPECT_TRUE(dictionary.GetAircraft(0x7C7181, aircraft));
    EXPECT_EQ(aircraft.icao_address, 0x7C7181u);
    EXPECT_EQ(aircraft.transponder_capability, 5);
    EXPECT_EQ(aircraft.emitter_category, ADSBTypes::kEmitterCategoryLight);
    EXPECT_STREQ(aircraft.callsign, "WPF     ");

    tpacket = DecodedModeSPacket((char*)"8D7C7745226151A08208205CE9C2");
    EXPECT_TRUE(dictionary.IngestDecodedModeSPacket(tpacket));
    EXPECT_EQ(dictionary.GetNumAircraft(), 3);
    EXPECT_TRUE(dictionary.GetAircraft(0x7C7745, aircraft));
    EXPECT_EQ(aircraft.icao_address, 0x7C7745u);
    EXPECT_EQ(aircraft.transponder_capability, 5);
    EXPECT_EQ(aircraft.emitter_category, ADSBTypes::kEmitterCategoryMedium1);
    EXPECT_STREQ(aircraft.callsign, "XUF     ");

    tpacket = DecodedModeSPacket((char*)"8D7C80AD2358F6B1E35C60FF1925");
    EXPECT_TRUE(dictionary.IngestDecodedModeSPacket(tpacket));
    EXPECT_EQ(dictionary.GetNumAircraft(), 4);
    EXPECT_TRUE(dictionary.GetAircraft(0x7C80AD, aircraft));
    EXPECT_EQ(aircraft.icao_address, 0x7C80ADu);
    EXPECT_EQ(aircraft.transponder_capability, 5);
    EXPECT_EQ(aircraft.emitter_category, ADSBTypes::kEmitterCategoryMedium2);
    EXPECT_STREQ(aircraft.callsign, "VOZ1851 ");

    tpacket = DecodedModeSPacket((char*)"8D7C146525446074DF5820738E90");
    EXPECT_TRUE(dictionary.IngestDecodedModeSPacket(tpacket));
    EXPECT_EQ(dictionary.GetNumAircraft(), 5);
    EXPECT_TRUE(dictionary.GetAircraft(0x7C1465, aircraft));
    EXPECT_EQ(aircraft.icao_address, 0x7C1465u);
    EXPECT_EQ(aircraft.transponder_capability, 5);
    EXPECT_EQ(aircraft.emitter_category, ADSBTypes::kEmitterCategoryHeavy);
    EXPECT_STREQ(aircraft.callsign, "QFA475  ");

    tpacket = DecodedModeSPacket((char*)"8D4840D6202CC371C32CE0576098");
    EXPECT_TRUE(dictionary.IngestDecodedModeSPacket(tpacket));
    EXPECT_TRUE(dictionary.GetAircraft(0x4840D6, aircraft));
    EXPECT_STREQ(aircraft.callsign, "KLM1023 ");
}

TEST(AircraftDictionary, IngestInvalidAircrfaftIDMessage) {
    AircraftDictionary dictionary = AircraftDictionary();
    DecodedModeSPacket tpacket = DecodedModeSPacket((char*)"7D76CE88204C9072CB48209A504D");
    EXPECT_FALSE(dictionary.IngestDecodedModeSPacket(tpacket));
    EXPECT_EQ(dictionary.GetNumAircraft(), 0);
}

TEST(ModeSAircraft, SetCPRLatLon) {
    ModeSAircraft aircraft;
    EXPECT_FALSE(aircraft.HasBitFlag(ModeSAircraft::BitFlag::kBitFlagPositionValid));

    // Send n_lat_cpr out of bounds (bigger than 2^17 bits max value).
    EXPECT_FALSE(aircraft.SetCPRLatLon(0xFFFFFF, 53663, true, get_time_since_boot_ms()));
    EXPECT_FALSE(aircraft.SetCPRLatLon(0xFFFFFF, 53663, false, get_time_since_boot_ms()));
    // Send n_lon_cpr out of bounds (bigger than 2^17 bits max value).
    EXPECT_FALSE(aircraft.SetCPRLatLon(52455, 0xFFFFFF, false, get_time_since_boot_ms()));
    EXPECT_FALSE(aircraft.SetCPRLatLon(52455, 0xFFFFFF, true, get_time_since_boot_ms()));

    // Send two even packets at startup, no odd packets.
    aircraft = ModeSAircraft();  // clear everything
    EXPECT_FALSE(aircraft.HasBitFlag(ModeSAircraft::BitFlag::kBitFlagUpdatedPosition));
    inc_time_since_boot_ms();
    EXPECT_TRUE(aircraft.SetCPRLatLon(578, 13425, false, get_time_since_boot_ms()));
    inc_time_since_boot_ms();
    EXPECT_TRUE(aircraft.SetCPRLatLon(578, 4651, false, get_time_since_boot_ms()));
    EXPECT_FALSE(aircraft.DecodeAirbornePosition());
    EXPECT_FALSE(aircraft.HasBitFlag(ModeSAircraft::BitFlag::kBitFlagPositionValid));

    // Send two odd packets at startup, no even packets.
    aircraft = ModeSAircraft();  // clear everything
    inc_time_since_boot_ms();
    EXPECT_TRUE(aircraft.SetCPRLatLon(236, 13425, true, get_time_since_boot_ms()));
    inc_time_since_boot_ms();
    EXPECT_TRUE(aircraft.SetCPRLatLon(236, 857, true, get_time_since_boot_ms()));
    EXPECT_FALSE(aircraft.DecodeAirbornePosition());
    EXPECT_FALSE(aircraft.HasBitFlag(ModeSAircraft::BitFlag::kBitFlagPositionValid));

    // Send one odd packet and one even packet at startup.
    aircraft = ModeSAircraft();  // clear everything
    inc_time_since_boot_ms();
    EXPECT_TRUE(aircraft.SetCPRLatLon(74158, 50194, true, get_time_since_boot_ms()));
    inc_time_since_boot_ms();
    EXPECT_TRUE(aircraft.SetCPRLatLon(93000, 51372, false, get_time_since_boot_ms()));
    EXPECT_TRUE(aircraft.DecodeAirbornePosition());
    EXPECT_TRUE(aircraft.HasBitFlag(ModeSAircraft::BitFlag::kBitFlagPositionValid));
    EXPECT_NEAR(AWBToDeg(aircraft.latitude_awb), 52.25720f, 1e-4);  // even latitude
    EXPECT_NEAR(AWBToDeg(aircraft.longitude_awb), 3.91937f, 1e-4);  // longitude calculated from even latitude

    // Send one even packet and one odd packet at startup.
    aircraft = ModeSAircraft();  // clear everything
    inc_time_since_boot_ms();
    EXPECT_TRUE(aircraft.SetCPRLatLon(93000, 51372, false, get_time_since_boot_ms()));
    inc_time_since_boot_ms();
    EXPECT_TRUE(aircraft.SetCPRLatLon(74158, 50194, true, get_time_since_boot_ms()));
    EXPECT_TRUE(aircraft.DecodeAirbornePosition());
    EXPECT_TRUE(aircraft.HasBitFlag(ModeSAircraft::BitFlag::kBitFlagPositionValid));
    EXPECT_NEAR(AWBToDeg(aircraft.latitude_awb), 52.26578f, 1e-4);  // odd latitude
    // don't have a test value available for the longitude calculated from odd latitude

    // Straddle two position packets between different latitude bands.
    aircraft = ModeSAircraft();  // clear everything
    EXPECT_TRUE(aircraft.SetCPRLatLon(93006, 50194, true, get_time_since_boot_ms()));
    inc_time_since_boot_ms(1000);
    EXPECT_TRUE(aircraft.SetCPRLatLon(93000, 51372, false, get_time_since_boot_ms()));
    inc_time_since_boot_ms(1000);
    EXPECT_TRUE(aircraft.DecodeAirbornePosition());
    inc_time_since_boot_ms(1000);
    // Position established, now send the curveball.
    EXPECT_TRUE(aircraft.SetCPRLatLon(93000 - 5000, 50194, true, get_time_since_boot_ms()));
    inc_time_since_boot_ms(1000);
// Re-decode the previous even CPR packet with the new zone.
#ifdef FILTER_CPR_POSITIONS
    EXPECT_FALSE(aircraft.DecodeAirbornePosition());  // This should fail due to the CPR filter.
#else
    EXPECT_TRUE(aircraft.DecodeAirbornePosition());
#endif
}

TEST(AircraftDictionary, ApplyAirbornePositionMessage) {
    AircraftDictionary dictionary = AircraftDictionary();
    DecodedModeSPacket even_tpacket = DecodedModeSPacket((char*)"8da6147f5859f18cdf4d244ac6fa");
    ASSERT_TRUE(even_tpacket.is_valid);
    DecodedModeSPacket odd_tpacket = DecodedModeSPacket((char*)"8da6147f585b05533e2ba73e43cb");
    ASSERT_TRUE(odd_tpacket.is_valid);

    ASSERT_EQ(dictionary.GetNumAircraft(), 0);

    // Set time since boot to something positive so packet ingestion time looks legit.
    set_time_since_boot_ms(1e3);
    even_tpacket.raw.mlat_48mhz_64bit_counts = get_time_since_boot_ms() * 48e3;

    // Ingest even packet.
    ASSERT_TRUE(dictionary.IngestDecodedModeSPacket(even_tpacket));
    ASSERT_EQ(dictionary.GetNumAircraft(), 1);
    auto itr = dictionary.dict.begin();
    auto& aircraft = std::get<ModeSAircraft>(itr->second);

    // Aircraft should exist but not have its location filled out.
    EXPECT_TRUE(aircraft.HasBitFlag(ModeSAircraft::BitFlag::kBitFlagIsAirborne));
    EXPECT_FALSE(aircraft.HasBitFlag(ModeSAircraft::BitFlag::kBitFlagUpdatedPosition));
    ASSERT_EQ(aircraft.icao_address, (uint32_t)0xA6147F);
    EXPECT_FLOAT_EQ(AWBToDeg(aircraft.latitude_awb), 0.0f);
    EXPECT_FLOAT_EQ(AWBToDeg(aircraft.longitude_awb), 0.0f);
    // Altitude should be filled out.
    EXPECT_EQ(aircraft.altitude_source, ADSBTypes::kAltitudeSourceBaro);
    EXPECT_EQ(aircraft.baro_altitude_ft, 16975);

    inc_time_since_boot_ms(1e3);  // Simulate time passing between odd and even packet ingestion.
    odd_tpacket.raw.mlat_48mhz_64bit_counts = get_time_since_boot_ms() * 48e3;

    // Ingest odd packet.
    ASSERT_TRUE(dictionary.IngestDecodedModeSPacket(odd_tpacket));

    // Aircraft should now have a valid location.
    EXPECT_TRUE(aircraft.HasBitFlag(ModeSAircraft::BitFlag::kBitFlagUpdatedPosition));
    ASSERT_EQ(aircraft.icao_address, 0xA6147Fu);
    EXPECT_NEAR(AWBToDeg(aircraft.latitude_awb), 20.326522568524894f, kLatDegCloseEnough);
    EXPECT_NEAR(AWBToDeg(aircraft.longitude_awb), -156.5328535600142f, kLonDegCloseEnough);
    // Altitude should be filled out.
    EXPECT_TRUE(aircraft.HasBitFlag(ModeSAircraft::BitFlag::kBitFlagUpdatedBaroAltitude));
    EXPECT_EQ(aircraft.altitude_source, ADSBTypes::kAltitudeSourceBaro);
    EXPECT_EQ(aircraft.baro_altitude_ft, 17000);
}

TEST(ModeSAircraft, CalculateMaxAllowedCPRInterval) {
    ModeSAircraft aircraft;
    // CPR interval enforced at reference limit when aircraft is not initialized.
    EXPECT_EQ(aircraft.GetMaxAllowedCPRIntervalMs(get_time_since_boot_ms()), ModeSAircraft::kDefaultCPRIntervalMs);

    // Setting velocity source to something other than kSpeedSourceNotAvailable or kSpeedSourceNotSet should
    // return CPR interval as a calculated function of aircraft velocity.
    aircraft.speed_source = ADSBTypes::kSpeedSourceGroundSpeed;

    // Stale track enforces default CPR interval.
    set_time_since_boot_ms(100e3);
    aircraft.last_track_update_timestamp_ms = 100e3 - ModeSAircraft::kMaxTrackUpdateIntervalMs - 1;
    EXPECT_EQ(aircraft.GetMaxAllowedCPRIntervalMs(get_time_since_boot_ms()), ModeSAircraft::kDefaultCPRIntervalMs);

    // Set track to be fresh.
    aircraft.last_track_update_timestamp_ms = 100e3;

    // Stationary aircraft = maximum allowed CPR interval.
    aircraft.speed_kts = 0;
    EXPECT_EQ(aircraft.GetMaxAllowedCPRIntervalMs(get_time_since_boot_ms()), ModeSAircraft::kMaxCPRIntervalMs);

    // DO-260C 2.2.10.3.1: X = MIN(20, 10000 / V) seconds.
    // Aircraft at or below 500kts = 20 seconds.
    aircraft.speed_kts = 250;
    EXPECT_EQ(aircraft.GetMaxAllowedCPRIntervalMs(get_time_since_boot_ms()), 20000u);
    aircraft.speed_kts = 400;
    EXPECT_EQ(aircraft.GetMaxAllowedCPRIntervalMs(get_time_since_boot_ms()), 20000u);
    aircraft.speed_kts = 500;
    EXPECT_EQ(aircraft.GetMaxAllowedCPRIntervalMs(get_time_since_boot_ms()), 20000u);

    // Very fast aircraft = same equation, no minimum interval enforced.
    aircraft.speed_kts = 1000;
    EXPECT_EQ(aircraft.GetMaxAllowedCPRIntervalMs(get_time_since_boot_ms()), 10000u);
    EXPECT_EQ(aircraft.GetMaxAllowedCPRIntervalMs(get_time_since_boot_ms()), ModeSAircraft::kRefCPRIntervalMs * 500 / aircraft.speed_kts);
}

// On the ESP32, packets carry RP2040 timestamps but the local clock counts from the ESP32's boot. Track freshness must
// use packet time.
TEST(ModeSAircraft, CPRIntervalUsesPacketTimeNotLocalClock) {
    ModeSAircraft aircraft;
    aircraft.speed_source = ADSBTypes::kSpeedSourceGroundSpeed;
    aircraft.speed_kts = 400;  // Fresh track: 20 s window; stale: 10 s default.
    const uint32_t mlat_now_ms = 25000e3;           // RP2040 up for ~7 h.
    aircraft.last_track_update_timestamp_ms = mlat_now_ms - 5e3;  // Fresh track in packet time.

    set_time_since_boot_ms(35e3);  // ESP32 rebooted 35 s ago.
    EXPECT_EQ(aircraft.GetMaxAllowedCPRIntervalMs(mlat_now_ms), 20000u);
    set_time_since_boot_ms(mlat_now_ms - 3500);  // ESP32 booted 3.5 s after the RP2040.
    EXPECT_EQ(aircraft.GetMaxAllowedCPRIntervalMs(mlat_now_ms), 20000u);

    // Stale in packet time is still stale.
    EXPECT_EQ(aircraft.GetMaxAllowedCPRIntervalMs(mlat_now_ms + ModeSAircraft::kMaxTrackUpdateIntervalMs),
              ModeSAircraft::kDefaultCPRIntervalMs);
    // A packet slightly older than the last track update is not treated as stale.
    EXPECT_EQ(aircraft.GetMaxAllowedCPRIntervalMs(mlat_now_ms - 6e3), 20000u);
}

// This test case verifies that you can't ingest airborne position messages that are too far apart in time, which could
// lead to an invalid decode.
TEST(AircraftDictionary, TimeFilterAirbornePositionMessages) {
    AircraftDictionary dictionary = AircraftDictionary();
    RawModeSPacket even_tpacket = RawModeSPacket((char*)"8da6147f5859f18cdf4d244ac6fa");
    RawModeSPacket odd_tpacket = RawModeSPacket((char*)"8da6147f585b05533e2ba73e43cb");

    even_tpacket.mlat_48mhz_64bit_counts = 0;
    DecodedModeSPacket even_packet = DecodedModeSPacket(even_tpacket);

    // Ingest the even position packet. This should add the aircraft to the dictionary but not provide a valid
    // position.
    ASSERT_TRUE(dictionary.IngestDecodedModeSPacket(even_packet));
    ASSERT_EQ(dictionary.GetNumAircraft(), 1);
    auto aircraft = std::get<ModeSAircraft>(dictionary.dict.begin()->second);
    ASSERT_FALSE(aircraft.HasBitFlag(ModeSAircraft::BitFlag::kBitFlagPositionValid));

    // Ensure that the system timer and aircraft track updated timestamp are in sync and won't get in the way.
    set_time_since_boot_ms(100e3);
    aircraft.last_track_update_timestamp_ms = 99e3;

    // Case 1: Aircraft has no speed data. Default packet valid interval should be used.
    ASSERT_EQ(aircraft.speed_source, ADSBTypes::kSpeedSourceNotSet);
    EXPECT_EQ(aircraft.GetMaxAllowedCPRIntervalMs(get_time_since_boot_ms()), ModeSAircraft::kDefaultCPRIntervalMs);
    // Ingest the odd position packet. This should be rejected since the timestamp is too far apart from the even
    // packet. Ingestion will succeed, and the packet will be retained, but the aircraft will still not have a valid
    // location.
    odd_tpacket.mlat_48mhz_64bit_counts =
        even_tpacket.mlat_48mhz_64bit_counts + ModeSAircraft::kDefaultCPRIntervalMs * 48e9;
    DecodedModeSPacket odd_packet = DecodedModeSPacket(odd_tpacket);
    ASSERT_TRUE(dictionary.IngestDecodedModeSPacket(odd_packet));
    EXPECT_FALSE(aircraft.HasBitFlag(ModeSAircraft::BitFlag::kBitFlagPositionValid));

    // Reset by ingesting even packet again.
    ASSERT_TRUE(dictionary.IngestDecodedModeSPacket(even_packet));

    // Case 2: Aircraft has speed data and is traveling at 1000 knots.
    aircraft.speed_kts = 1000;
    aircraft.speed_source = ADSBTypes::kSpeedSourceGroundSpeed;
    EXPECT_EQ(aircraft.GetMaxAllowedCPRIntervalMs(get_time_since_boot_ms()), ModeSAircraft::kRefCPRIntervalMs * 500 / aircraft.speed_kts);

    // Case 3: Aircraft is flying slowly but has a stale track.
    aircraft.speed_kts = 0;
    aircraft.speed_source = ADSBTypes::kSpeedSourceGroundSpeed;
    // Stationary aircraft should get the max interval.
    EXPECT_EQ(aircraft.GetMaxAllowedCPRIntervalMs(get_time_since_boot_ms()), ModeSAircraft::kMaxCPRIntervalMs);
    // Set the track update timestamp to be too old. This should enforce the default CPR interval.
    aircraft.last_track_update_timestamp_ms = get_time_since_boot_ms() - ModeSAircraft::kMaxTrackUpdateIntervalMs - 1;
    EXPECT_EQ(aircraft.GetMaxAllowedCPRIntervalMs(get_time_since_boot_ms()), ModeSAircraft::kDefaultCPRIntervalMs);
}

TEST(AircraftDictionary, IngestAirbornePositionBaroAltitudeNonGillham) {
    AircraftDictionary dictionary = AircraftDictionary();
    DecodedModeSPacket tpacket = DecodedModeSPacket((char*)"8d89611348db01c6ea41c4c7b8bf");
    ASSERT_TRUE(tpacket.is_valid);
    EXPECT_TRUE(dictionary.IngestDecodedModeSPacket(tpacket));
    EXPECT_EQ(dictionary.GetNumAircraft(), 1);
    auto itr = dictionary.dict.begin();
    auto& aircraft = std::get<ModeSAircraft>(itr->second);
    EXPECT_TRUE(aircraft.HasBitFlag(ModeSAircraft::BitFlag::kBitFlagUpdatedBaroAltitude));
    EXPECT_EQ(aircraft.altitude_source, ADSBTypes::kAltitudeSourceBaro);
    EXPECT_EQ(aircraft.baro_altitude_ft, 42600);
}

TEST(AircraftDictionary, IngestAirbornePositionNonGillhamMax) {
    // Test with an an altitude code of 0b111'11111111, which corresponds to 0b1111'11111111 with a "Q" bit of 1, which
    // inicates baro altitude encoding as 25*N - 1000ft, where N is the value of the altitude code with the Q bit
    // removed.
    // The maximum altitude encodeable as a baro altitude in this manner is 50175 ft.
    AircraftDictionary dictionary = AircraftDictionary();
    DecodedModeSPacket tpacket = DecodedModeSPacket((char*)"8d89611348fff1c6ea41c4a16b95");
    // EXPECT_EQ(tpacket.CalculateCRC24(), 0xfff);  // Use this to get the CRC.
    EXPECT_TRUE(dictionary.IngestDecodedModeSPacket(tpacket));
    EXPECT_EQ(dictionary.GetNumAircraft(), 1);
    auto itr = dictionary.dict.begin();
    auto& aircraft = std::get<ModeSAircraft>(itr->second);
    EXPECT_TRUE(aircraft.HasBitFlag(ModeSAircraft::BitFlag::kBitFlagUpdatedBaroAltitude));
    EXPECT_TRUE(aircraft.HasBitFlag(ModeSAircraft::BitFlag::kBitFlagBaroAltitudeValid));
    EXPECT_EQ(aircraft.altitude_source, ADSBTypes::AltitudeSource::kAltitudeSourceBaro);
    EXPECT_EQ(aircraft.baro_altitude_ft, 50175);
}

TEST(AircraftDictionary, IngestAirbornePositionBaroAltitudeInvalidOrUnavailable) {
    AircraftDictionary dictionary = AircraftDictionary();
    DecodedModeSPacket tpacket = DecodedModeSPacket((char*)"8d896113480001c6ea41c4c7b8bf");
    // We messed with the altitude code without changing the CRC, so paper that over before ingesting.
    tpacket.is_valid = true;
    EXPECT_TRUE(dictionary.IngestDecodedModeSPacket(tpacket));
    EXPECT_EQ(dictionary.GetNumAircraft(), 1);
    auto itr = dictionary.dict.begin();
    auto& aircraft = std::get<ModeSAircraft>(itr->second);
    EXPECT_TRUE(aircraft.HasBitFlag(ModeSAircraft::BitFlag::kBitFlagUpdatedBaroAltitude));
    EXPECT_FALSE(aircraft.HasBitFlag(ModeSAircraft::BitFlag::kBitFlagBaroAltitudeValid));
    EXPECT_EQ(aircraft.altitude_source, ADSBTypes::kAltitudeSourceNotAvailable);
}

TEST(AircraftDictionary, IngestAirbornePositionBaroAltitudeGillham) {
    // Test with a gillham code of 0b0111000110110, which corresponds to 21950 ft.
    //                                   M Q
    //                             M Q                 Q
    // Remove extra "M" bit: 0b0111000110110 -> 0b011100110110 = 0x736.
    // Note that the "Q" bit is 0, which means the altitude is gillham encoded just like the Mode C reply, but without
    // an "M" bit.
    AircraftDictionary dictionary = AircraftDictionary();
    DecodedModeSPacket tpacket = DecodedModeSPacket((char*)"8d896113487361c6ea41c40703ed");
    // EXPECT_EQ(tpacket.CalculateCRC24(), 0xfff); // Use this to get the CRC.
    EXPECT_TRUE(dictionary.IngestDecodedModeSPacket(tpacket));
    EXPECT_EQ(dictionary.GetNumAircraft(), 1);
    auto itr = dictionary.dict.begin();
    auto& aircraft = std::get<ModeSAircraft>(itr->second);
    EXPECT_TRUE(aircraft.HasBitFlag(ModeSAircraft::BitFlag::kBitFlagUpdatedBaroAltitude));
    EXPECT_TRUE(aircraft.HasBitFlag(ModeSAircraft::BitFlag::kBitFlagBaroAltitudeValid));
    EXPECT_EQ(aircraft.altitude_source, ADSBTypes::AltitudeSource::kAltitudeSourceBaro);
    EXPECT_EQ(aircraft.baro_altitude_ft, 21950);
}

TEST(AircraftDictionary, IngestAirbornePositionGNSSAltitude) {
    AircraftDictionary dictionary = AircraftDictionary();
    // DF = 17, TC = 20-22 indicates airborne position with GNSS altitude.
    DecodedModeSPacket tpacket = DecodedModeSPacket((char*)"8E7C6296A0A0A59C64468D6F4EDD");
    // EXPECT_EQ(tpacket.CalculateCRC24(), 0xfff);  // Use this to get the CRC.
    EXPECT_TRUE(dictionary.IngestDecodedModeSPacket(tpacket));
    EXPECT_EQ(dictionary.GetNumAircraft(), 1);
    auto itr = dictionary.dict.begin();
    auto& aircraft = std::get<ModeSAircraft>(itr->second);
    EXPECT_TRUE(aircraft.HasBitFlag(ModeSAircraft::BitFlag::kBitFlagUpdatedGNSSAltitude));
    EXPECT_TRUE(aircraft.HasBitFlag(ModeSAircraft::BitFlag::kBitFlagGNSSAltitudeValid));
    EXPECT_EQ(aircraft.altitude_source, ADSBTypes::AltitudeSource::kAltitudeSourceGNSS);
    // Altitude subfield is 0xA0A: Q=0, so it's Gillham coded like a barometric altitude (DO-260B 2.2.3.2.3.4.2).
    EXPECT_EQ(aircraft.gnss_altitude_ft, GillhamToAltitudeFt(AltitudeCodeToGillham(0b1010000001010)));
}

TEST(AircraftDictionary, IngestAirbornePositionGNSSAltitudeQBit) {
    AircraftDictionary dictionary = AircraftDictionary();
    // DF=17, TC=20, altitude subfield 0xB50: Q=1, N=1440 -> 25 * 1440 - 1000 = 35000ft GNSS height.
    DecodedModeSPacket tpacket = DecodedModeSPacket((char*)"8DABCDEFA0B502468AABCD71F32A");
    ASSERT_TRUE(tpacket.is_valid);
    EXPECT_TRUE(dictionary.IngestDecodedModeSPacket(tpacket));
    ModeSAircraft* aircraft = dictionary.GetAircraftPtr<ModeSAircraft>(
        Aircraft::ICAOToUID(0xABCDEF, Aircraft::kAircraftTypeModeS));
    ASSERT_NE(aircraft, nullptr);
    EXPECT_TRUE(aircraft->HasBitFlag(ModeSAircraft::BitFlag::kBitFlagGNSSAltitudeValid));
    EXPECT_EQ(aircraft->altitude_source, ADSBTypes::AltitudeSource::kAltitudeSourceGNSS);
    EXPECT_EQ(aircraft->gnss_altitude_ft, 35000);

    // Same message with an all zeros altitude subfield: GNSS height not available.
    tpacket = DecodedModeSPacket((char*)"8DABCDEFA00002468AABCD37D5AC");
    ASSERT_TRUE(tpacket.is_valid);
    EXPECT_TRUE(dictionary.IngestDecodedModeSPacket(tpacket));
    EXPECT_FALSE(aircraft->HasBitFlag(ModeSAircraft::BitFlag::kBitFlagGNSSAltitudeValid));
    EXPECT_EQ(aircraft->altitude_source, ADSBTypes::AltitudeSource::kAltitudeSourceNotAvailable);
}

TEST(AircraftDictionary, IngestAirborneVelocityMessage) {
    AircraftDictionary dictionary = AircraftDictionary();
    DecodedModeSPacket tpacket = DecodedModeSPacket((char*)"8dae56bc99246508b8080b6c230f");
    ASSERT_TRUE(tpacket.is_valid);
    ModeSADSBPacket packet = ModeSADSBPacket(tpacket);
    ASSERT_EQ(packet.GetTypeCodeEnum(), ModeSADSBPacket::TypeCode::kTypeCodeAirborneVelocities);

    // Ingest the airborne velocities packet.
    ASSERT_TRUE(dictionary.IngestModeSADSBPacket(packet));
    ASSERT_EQ(dictionary.GetNumAircraft(), 1);
    auto itr = dictionary.dict.begin();
    auto& aircraft =
        std::get<ModeSAircraft>(itr->second);  // NOTE: Aircraft is a mutable reference until we get to Message A!

    EXPECT_TRUE(aircraft.HasBitFlag(ModeSAircraft::BitFlag::kBitFlagDirectionValid));
    EXPECT_TRUE(aircraft.HasBitFlag(ModeSAircraft::BitFlag::kBitFlagHorizontalSpeedValid));
    EXPECT_TRUE(aircraft.HasBitFlag(ModeSAircraft::BitFlag::kBitFlagBaroVerticalRateValid));

    // Aircraft should now have velocities populated.
    EXPECT_TRUE(aircraft.HasBitFlag(ModeSAircraft::BitFlag::kBitFlagUpdatedDirection));
    EXPECT_NEAR(aircraft.direction_deg, 304.2157021324374, 0.001);
    EXPECT_TRUE(aircraft.HasBitFlag(ModeSAircraft::BitFlag::kBitFlagUpdatedHorizontalSpeed));
    EXPECT_EQ(aircraft.speed_kts, 121);
    EXPECT_EQ(aircraft.speed_source, ADSBTypes::kSpeedSourceGroundSpeed);
    EXPECT_TRUE(aircraft.HasBitFlag(ModeSAircraft::BitFlag::kBitFlagUpdatedBaroVerticalRate));
    EXPECT_EQ(aircraft.baro_vertical_rate_fpm, -64);
    EXPECT_TRUE(aircraft.HasBitFlag(ModeSAircraft::BitFlag::kBitFlagBaroVerticalRateValid));

    // Test Message A from https://mode-s.org/decode/content/ads-b/5-airborne-velocity.html
    tpacket = DecodedModeSPacket((char*)"8D485020994409940838175B284F");
    ASSERT_TRUE(tpacket.is_valid);
    packet = ModeSADSBPacket(tpacket);
    ASSERT_EQ(packet.GetTypeCodeEnum(), ModeSADSBPacket::TypeCode::kTypeCodeAirborneVelocities);
    ASSERT_TRUE(dictionary.IngestModeSADSBPacket(packet));
    uint32_t message_a_icao = 0x485020;
    ASSERT_TRUE(dictionary.ContainsAircraft(message_a_icao));
    ASSERT_TRUE(dictionary.GetAircraft(message_a_icao, aircraft));  // NOTE: Aircraft is read-only now!

    // Check values for Message A
    EXPECT_TRUE(aircraft.HasBitFlag(ModeSAircraft::BitFlag::kBitFlagUpdatedGNSSVerticalRate));
    EXPECT_TRUE(aircraft.HasBitFlag(ModeSAircraft::BitFlag::kBitFlagUpdatedHorizontalSpeed));
    EXPECT_TRUE(aircraft.HasBitFlag(ModeSAircraft::BitFlag::kBitFlagUpdatedDirection));
    EXPECT_EQ(aircraft.gnss_vertical_rate_fpm, -832);
    EXPECT_EQ(aircraft.speed_source, ADSBTypes::kSpeedSourceGroundSpeed);
    EXPECT_NEAR(aircraft.direction_deg, 182.88f, 0.01);
    EXPECT_EQ(aircraft.speed_kts, 159);

    // Test altitude difference between baro and GNSS altitude for Message A by re-ingesting.
    ModeSAircraft* aircraft_ptr =
        dictionary.GetAircraftPtr<ModeSAircraft>(Aircraft::ICAOToUID(0x485020, Aircraft::kAircraftTypeModeS));
    aircraft_ptr->baro_altitude_ft = 2000;
    aircraft_ptr->altitude_source = ADSBTypes::kAltitudeSourceBaro;
    aircraft_ptr->WriteBitFlag(ModeSAircraft::BitFlag::kBitFlagBaroAltitudeValid, true);
    // Re-ingest message A to make sure the GNSS altitude gets corrected.
    ASSERT_TRUE(dictionary.IngestModeSADSBPacket(packet));
    EXPECT_FALSE(aircraft_ptr->HasBitFlag(ModeSAircraft::BitFlag::kBitFlagUpdatedBaroAltitude));
    EXPECT_TRUE(aircraft_ptr->HasBitFlag(ModeSAircraft::BitFlag::kBitFlagUpdatedGNSSAltitude));
    ASSERT_EQ(aircraft_ptr->gnss_altitude_ft, 2000 + 550);  // GNSS altitude is 550ft above baro altitude.

    // Test Message B from https://mode-s.org/decode/content/ads-b/5-airborne-velocity.html
    tpacket = DecodedModeSPacket((char*)"8DA05F219B06B6AF189400CBC33F");
    ASSERT_TRUE(tpacket.is_valid);
    packet = ModeSADSBPacket(tpacket);
    ASSERT_EQ(packet.GetTypeCodeEnum(), ModeSADSBPacket::TypeCode::kTypeCodeAirborneVelocities);
    ASSERT_TRUE(dictionary.IngestModeSADSBPacket(packet));
    uint32_t message_b_icao = 0xA05F21;
    ASSERT_TRUE(dictionary.ContainsAircraft(message_b_icao));
    ASSERT_TRUE(dictionary.GetAircraft(message_b_icao, aircraft));

    // Check values for Message B
    EXPECT_TRUE(aircraft.HasBitFlag(ModeSAircraft::BitFlag::kBitFlagUpdatedBaroVerticalRate));
    EXPECT_TRUE(aircraft.HasBitFlag(ModeSAircraft::BitFlag::kBitFlagUpdatedHorizontalSpeed));
    EXPECT_TRUE(aircraft.HasBitFlag(ModeSAircraft::BitFlag::kBitFlagUpdatedDirection));
    EXPECT_EQ(aircraft.baro_vertical_rate_fpm, -2304);
    EXPECT_EQ(aircraft.speed_source, ADSBTypes::kSpeedSourceAirspeedTrue);
    EXPECT_NEAR(aircraft.direction_deg, 243.98f, 0.01);
    EXPECT_NEAR(aircraft.speed_kts, 375.0f, 0.01);
}

TEST(AircraftDictionary, IngestAirborneVelocityMessageNotAvailable) {
    AircraftDictionary dictionary = AircraftDictionary();
    uint32_t uid = Aircraft::ICAOToUID(0xABCDEF, Aircraft::kAircraftTypeModeS);

    // Subtype 1 (ground speed), 100kts east and 100kts north: speed and direction available.
    DecodedModeSPacket tpacket = DecodedModeSPacket((char*)"8DABCDEF9900650CB00000514EEC");
    ASSERT_TRUE(tpacket.is_valid);
    ASSERT_TRUE(dictionary.IngestDecodedModeSPacket(tpacket));
    ModeSAircraft* aircraft = dictionary.GetAircraftPtr<ModeSAircraft>(uid);
    ASSERT_NE(aircraft, nullptr);
    EXPECT_TRUE(aircraft->HasBitFlag(ModeSAircraft::BitFlag::kBitFlagHorizontalSpeedValid));
    EXPECT_TRUE(aircraft->HasBitFlag(ModeSAircraft::BitFlag::kBitFlagDirectionValid));
    EXPECT_EQ(aircraft->speed_kts, 141);
    EXPECT_NEAR(aircraft->direction_deg, 45.0f, 0.01f);

    // Subtype 1 with the east-west velocity subfield set to 0 (not available): neither speed nor track is known.
    tpacket = DecodedModeSPacket((char*)"8DABCDEF9900000CB00000FD855A");
    ASSERT_TRUE(tpacket.is_valid);
    ASSERT_TRUE(dictionary.IngestDecodedModeSPacket(tpacket));
    EXPECT_FALSE(aircraft->HasBitFlag(ModeSAircraft::BitFlag::kBitFlagHorizontalSpeedValid));
    EXPECT_FALSE(aircraft->HasBitFlag(ModeSAircraft::BitFlag::kBitFlagDirectionValid));
    EXPECT_EQ(aircraft->speed_source, ADSBTypes::kSpeedSourceNotAvailable);

    // Subtype 3 (airspeed), heading status bit = 0, IAS 250kts: speed is available but heading is not.
    tpacket = DecodedModeSPacket((char*)"8DABCDEF9B00001F70000019B69C");
    ASSERT_TRUE(tpacket.is_valid);
    ASSERT_TRUE(dictionary.IngestDecodedModeSPacket(tpacket));
    EXPECT_TRUE(aircraft->HasBitFlag(ModeSAircraft::BitFlag::kBitFlagHorizontalSpeedValid));
    EXPECT_EQ(aircraft->speed_kts, 250);
    EXPECT_EQ(aircraft->speed_source, ADSBTypes::kSpeedSourceAirspeedIndicated);
    EXPECT_FALSE(aircraft->HasBitFlag(ModeSAircraft::BitFlag::kBitFlagDirectionValid));

    // Subtype 3, heading status bit = 1 with heading 90 degrees, airspeed subfield 0 (not available).
    tpacket = DecodedModeSPacket((char*)"8DABCDEF9B050000100000C441AC");
    ASSERT_TRUE(tpacket.is_valid);
    ASSERT_TRUE(dictionary.IngestDecodedModeSPacket(tpacket));
    EXPECT_FALSE(aircraft->HasBitFlag(ModeSAircraft::BitFlag::kBitFlagHorizontalSpeedValid));
    EXPECT_TRUE(aircraft->HasBitFlag(ModeSAircraft::BitFlag::kBitFlagDirectionValid));
    EXPECT_NEAR(aircraft->direction_deg, 90.0f, 0.01f);
}


TEST(AircraftDictionary, AirborneVelocityDifferenceFromBaroAltitude) {
    // DO-260C N.4.2.4: the geometric altitude is only derived from the Difference From Baro Altitude subfield when the
    // barometric altitude is valid and the difference isn't all ones (>= 3137.5ft).
    AircraftDictionary dictionary;
    ModeSAircraft* aircraft = dictionary.InsertAircraft<ModeSAircraft>(ModeSAircraft(0xABCDEFu));
    ASSERT_TRUE(aircraft);

    // TC=11, baro altitude 35000ft.
    DecodedModeSPacket tpacket = DecodedModeSPacket((char*)"8DABCDEF58B50024685678F135E9");
    ASSERT_TRUE(tpacket.is_valid);
    EXPECT_TRUE(dictionary.IngestDecodedModeSPacket(tpacket));
    ASSERT_TRUE(aircraft->HasBitFlag(ModeSAircraft::BitFlag::kBitFlagBaroAltitudeValid));
    ASSERT_EQ(aircraft->baro_altitude_ft, 35000);
    EXPECT_FALSE(aircraft->HasBitFlag(ModeSAircraft::BitFlag::kBitFlagGNSSAltitudeValid));

    // Velocity with the difference subfield all ones: geometric altitude is not derived.
    tpacket = DecodedModeSPacket((char*)"8DABCDEF9900650CB0047F947AAC");
    ASSERT_TRUE(tpacket.is_valid);
    EXPECT_TRUE(dictionary.IngestDecodedModeSPacket(tpacket));
    EXPECT_FALSE(aircraft->HasBitFlag(ModeSAircraft::BitFlag::kBitFlagGNSSAltitudeValid));

    // Velocity with GNSS 550ft above baro.
    tpacket = DecodedModeSPacket((char*)"8DABCDEF9900650CB00417964810");
    ASSERT_TRUE(tpacket.is_valid);
    EXPECT_TRUE(dictionary.IngestDecodedModeSPacket(tpacket));
    EXPECT_TRUE(aircraft->HasBitFlag(ModeSAircraft::BitFlag::kBitFlagGNSSAltitudeValid));
    EXPECT_EQ(aircraft->gnss_altitude_ft, 35550);

    // TC=11 with an undecodable Gillham altitude: the next difference must not apply to the stale 35000ft.
    aircraft->WriteBitFlag(ModeSAircraft::BitFlag::kBitFlagGNSSAltitudeValid, false);
    tpacket = DecodedModeSPacket((char*)"8DABCDEF5800102468567887BF8F");
    ASSERT_TRUE(tpacket.is_valid);
    dictionary.IngestDecodedModeSPacket(tpacket);
    ASSERT_FALSE(aircraft->HasBitFlag(ModeSAircraft::BitFlag::kBitFlagBaroAltitudeValid));
    tpacket = DecodedModeSPacket((char*)"8DABCDEF9900650CB00417964810");
    EXPECT_TRUE(dictionary.IngestDecodedModeSPacket(tpacket));
    EXPECT_FALSE(aircraft->HasBitFlag(ModeSAircraft::BitFlag::kBitFlagGNSSAltitudeValid));
}

TEST(AircraftDictionary, AirborneVelocityDifferenceFromBaroAltitudeWithGNSSPosition) {
    // With GNSS height positions (TC=20-22), the difference may be relative to zero pressure altitude (DO-260C N.4.2.4,
    // Note), so baro altitude must not be derived from it.
    AircraftDictionary dictionary;
    ModeSAircraft* aircraft = dictionary.InsertAircraft<ModeSAircraft>(ModeSAircraft(0xABCDEFu));
    ASSERT_TRUE(aircraft);

    // TC=20, GNSS height 35000ft.
    DecodedModeSPacket tpacket = DecodedModeSPacket((char*)"8DABCDEFA0B5002468567885D284");
    ASSERT_TRUE(tpacket.is_valid);
    EXPECT_TRUE(dictionary.IngestDecodedModeSPacket(tpacket));
    ASSERT_TRUE(aircraft->HasBitFlag(ModeSAircraft::BitFlag::kBitFlagGNSSAltitudeValid));
    ASSERT_EQ(aircraft->gnss_altitude_ft, 35000);

    // Velocity with GNSS 550ft below baro.
    tpacket = DecodedModeSPacket((char*)"8DABCDEF9900650CB00497914ED0");
    ASSERT_TRUE(tpacket.is_valid);
    EXPECT_TRUE(dictionary.IngestDecodedModeSPacket(tpacket));
    EXPECT_FALSE(aircraft->HasBitFlag(ModeSAircraft::BitFlag::kBitFlagBaroAltitudeValid));
    EXPECT_EQ(aircraft->gnss_altitude_ft, 35000);
}

TEST(AircraftDictionary, AirborneVelocityNACv) {
    // Airborne NACv is Airborne Velocity ME[11-13] in all versions (NUCr in v0). DO-260C 2.2.3.2.6.1.5, Table N-26.
    AircraftDictionary dictionary;
    ModeSAircraft* aircraft = dictionary.InsertAircraft<ModeSAircraft>(ModeSAircraft(0xABCDEFu));
    ASSERT_TRUE(aircraft);

    // DF17 TC=19 subtype 1, NACv=2 (< 3 m/s).
    DecodedModeSPacket tpacket = DecodedModeSPacket((char*)"8DABCDEF9910650CB00400C4B984");
    ASSERT_TRUE(tpacket.is_valid);
    EXPECT_TRUE(dictionary.IngestDecodedModeSPacket(tpacket));
    EXPECT_EQ(aircraft->navigation_accuracy_category_velocity, ADSBTypes::kHVELessThan3MetersPerSecond);

    // DF18 CF=2 (fine TIS-B): ME[10-13] are NACp in TIS-B velocity messages (DO-260C 2.2.17.3.4.4), not NACv.
    tpacket = DecodedModeSPacket((char*)"92ABCDEF9918650CB004005FB735");
    ASSERT_TRUE(tpacket.is_valid);
    EXPECT_TRUE(dictionary.IngestDecodedModeSPacket(tpacket));
    EXPECT_EQ(aircraft->navigation_accuracy_category_velocity, ADSBTypes::kHVELessThan3MetersPerSecond);

    // v2 airborne Operational Status with ME[33-35] = 110 (reserved): NACv from the velocity message is kept.
    tpacket = DecodedModeSPacket((char*)"8DABCDEFF8302036C0576A000000");
    tpacket.is_valid = true;
    EXPECT_TRUE(dictionary.IngestDecodedModeSPacket(tpacket));
    EXPECT_EQ(aircraft->adsb_version, 2);
    EXPECT_EQ(aircraft->navigation_accuracy_category_velocity, ADSBTypes::kHVELessThan3MetersPerSecond);

    // NACv=0 (unknown or >= 10 m/s).
    tpacket = DecodedModeSPacket((char*)"8DABCDEF9900650CB004006978EC");
    ASSERT_TRUE(tpacket.is_valid);
    EXPECT_TRUE(dictionary.IngestDecodedModeSPacket(tpacket));
    EXPECT_EQ(aircraft->navigation_accuracy_category_velocity,
              ADSBTypes::kHVEUnknownOrGreaterThanOrEqualTo10MetersPerSecond);
}
TEST(AircraftDictionary, IngestAltitudeReply) {
    ModeSAircraft* aircraft_ptr;
    // Try ingesting a altitude reply packet that's marked as valid so that it doesn't require a cross-check with the
    // dictionary.
    AircraftDictionary dictionary = AircraftDictionary();
    DecodedModeSPacket tpacket = DecodedModeSPacket((char*)"200006A2DE8B1C");
    EXPECT_EQ(tpacket.icao_address, 0x7C1B28u);
    aircraft_ptr = dictionary.InsertAircraft<ModeSAircraft>(
        ModeSAircraft(0x7C1B28u));  // Put aircraft in the dictionary so the packet can be ingested.
    ASSERT_TRUE(aircraft_ptr);
    EXPECT_FALSE(aircraft_ptr->HasBitFlag(ModeSAircraft::BitFlag::kBitFlagBaroAltitudeValid));
    EXPECT_FALSE(aircraft_ptr->HasBitFlag(ModeSAircraft::BitFlag::kBitFlagUpdatedBaroAltitude));
    EXPECT_TRUE(dictionary.IngestDecodedModeSPacket(tpacket));

    // Check that the aircraft has the right altitude.
    EXPECT_FALSE(aircraft_ptr->HasBitFlag(ModeSAircraft::BitFlag::kBitFlagIdent));
    EXPECT_EQ(aircraft_ptr->baro_altitude_ft, 10000);
    EXPECT_TRUE(aircraft_ptr->HasBitFlag(ModeSAircraft::BitFlag::kBitFlagBaroAltitudeValid));
    EXPECT_TRUE(aircraft_ptr->HasBitFlag(ModeSAircraft::BitFlag::kBitFlagUpdatedBaroAltitude));
    EXPECT_TRUE(aircraft_ptr->HasBitFlag(ModeSAircraft::BitFlag::kBitFlagIsAirborne));
    EXPECT_FALSE(aircraft_ptr->HasBitFlag(ModeSAircraft::BitFlag::kBitFlagIdent));
    EXPECT_FALSE(aircraft_ptr->HasBitFlag(ModeSAircraft::BitFlag::kBitFlagAlert));

    // Ingest a altitude reply packet with an alert and ident.
    tpacket = DecodedModeSPacket((char*)"24000E3956BBA1");
    // Add aircraft to dictionary so packet can be ingested.
    dictionary.InsertAircraft(ModeSAircraft(tpacket.icao_address));
    aircraft_ptr =
        dictionary.GetAircraftPtr<ModeSAircraft>(Aircraft::ICAOToUID(0xD3CCBFu, Aircraft::kAircraftTypeModeS));
    EXPECT_FALSE(aircraft_ptr->HasBitFlag(ModeSAircraft::BitFlag::kBitFlagBaroAltitudeValid));
    EXPECT_TRUE(dictionary.IngestDecodedModeSPacket(tpacket));
    EXPECT_EQ(aircraft_ptr->baro_altitude_ft, 22025);
    EXPECT_FALSE(aircraft_ptr->HasBitFlag(ModeSAircraft::BitFlag::kBitFlagIsAirborne));
    EXPECT_TRUE(aircraft_ptr->HasBitFlag(ModeSAircraft::BitFlag::kBitFlagIdent));
    EXPECT_TRUE(aircraft_ptr->HasBitFlag(ModeSAircraft::BitFlag::kBitFlagAlert));

    // Ingest a altitude reply packet with aircraft on the ground.
    tpacket = DecodedModeSPacket((char*)"210000992F8C48");
    // Add aircraft to dictionary so packet can be ingested.
    dictionary.InsertAircraft(ModeSAircraft(tpacket.icao_address));
    aircraft_ptr =
        dictionary.GetAircraftPtr<ModeSAircraft>(Aircraft::ICAOToUID(0x7C7539u, Aircraft::kAircraftTypeModeS));
    EXPECT_FALSE(aircraft_ptr->HasBitFlag(ModeSAircraft::BitFlag::kBitFlagBaroAltitudeValid));
    EXPECT_TRUE(dictionary.IngestDecodedModeSPacket(tpacket));
    EXPECT_EQ(aircraft_ptr->baro_altitude_ft, 25);
    EXPECT_FALSE(aircraft_ptr->HasBitFlag(ModeSAircraft::BitFlag::kBitFlagIsAirborne));
    EXPECT_FALSE(aircraft_ptr->HasBitFlag(ModeSAircraft::BitFlag::kBitFlagIdent));
    EXPECT_FALSE(aircraft_ptr->HasBitFlag(ModeSAircraft::BitFlag::kBitFlagAlert));
    EXPECT_TRUE(aircraft_ptr->HasBitFlag(ModeSAircraft::BitFlag::kBitFlagBaroAltitudeValid));
}

TEST(AircraftDictionary, IngestAltitudeReplyAltitudeNotAvailable) {
    AircraftDictionary dictionary = AircraftDictionary();
    ModeSAircraft* aircraft_ptr = dictionary.InsertAircraft<ModeSAircraft>(ModeSAircraft(0x7C1B28u));
    ASSERT_TRUE(aircraft_ptr);
    // DF=4 from 0x7C1B28 with a 10000ft altitude.
    DecodedModeSPacket tpacket = DecodedModeSPacket((char*)"200006A2DE8B1C");
    EXPECT_TRUE(dictionary.IngestDecodedModeSPacket(tpacket));
    EXPECT_EQ(aircraft_ptr->baro_altitude_ft, 10000);
    EXPECT_TRUE(aircraft_ptr->HasBitFlag(ModeSAircraft::BitFlag::kBitFlagBaroAltitudeValid));

    // Same aircraft, AC field all zeros: altitude not available. Must not be reported as a valid altitude.
    tpacket = DecodedModeSPacket((char*)"20000000FC7D77");
    EXPECT_EQ(tpacket.icao_address, 0x7C1B28u);
    EXPECT_TRUE(dictionary.IngestDecodedModeSPacket(tpacket));
    EXPECT_FALSE(aircraft_ptr->HasBitFlag(ModeSAircraft::BitFlag::kBitFlagBaroAltitudeValid));
    EXPECT_GT(aircraft_ptr->baro_altitude_ft, kAltitudeDecodeErrorInvalid);  // Error code was not written.
}

// Valid extended squitters with nothing to apply are ingested: the ESP32 logs an error for every forwarded packet that
// fails to ingest.
TEST(AircraftDictionary, IngestValidADSBPacketsWithNothingToApply) {
    AircraftDictionary dictionary = AircraftDictionary();
    const uint32_t icao = 0xBEE000;

    // TC=0 (no position information) with barometric altitude 850ft.
    DecodedModeSPacket packet = DecodedModeSPacket((char*)"8DBEE0000009A000000000837D28");
    ASSERT_TRUE(packet.is_valid);
    EXPECT_TRUE(dictionary.IngestDecodedModeSPacket(packet));
    ModeSAircraft* aircraft =
        dictionary.GetAircraftPtr<ModeSAircraft>(Aircraft::ICAOToUID(icao, Aircraft::kAircraftTypeModeS));
    ASSERT_TRUE(aircraft);
    EXPECT_TRUE(aircraft->HasBitFlag(ModeSAircraft::BitFlag::kBitFlagBaroAltitudeValid));
    EXPECT_EQ(aircraft->baro_altitude_ft, 850);
    EXPECT_FALSE(aircraft->HasBitFlag(ModeSAircraft::BitFlag::kBitFlagPositionValid));
    EXPECT_FALSE(aircraft->CanDecodePosition());  // The all-zero position subfields are not a CPR frame.

    // TC=0 without altitude keeps the last altitude, marked invalid.
    packet = DecodedModeSPacket((char*)"8DBEE000000000000000003B7147");
    ASSERT_TRUE(packet.is_valid);
    EXPECT_TRUE(dictionary.IngestDecodedModeSPacket(packet));
    EXPECT_FALSE(aircraft->HasBitFlag(ModeSAircraft::BitFlag::kBitFlagBaroAltitudeValid));
    EXPECT_EQ(aircraft->baro_altitude_ft, 850);

    // TC=19 with reserved subtypes 0 and 5, then TC=30 (reserved).
    for (const char* hex :
         {"8DBEE00098000000000000DFFCE0", "8DBEE0009D0000000000008D85D9", "8DBEE000F0000000000000AC65BF"}) {
        packet = DecodedModeSPacket(hex);
        ASSERT_TRUE(packet.is_valid);
        EXPECT_TRUE(dictionary.IngestDecodedModeSPacket(packet));
    }
    EXPECT_EQ(aircraft->num_frames_received, 5);
}

TEST(AircraftDictionary, IngestAirAirSurveillanceAndCommBReplies) {
    AircraftDictionary dictionary = AircraftDictionary();

    // Address parity packets from an aircraft that isn't in the dictionary are dropped.
    DecodedModeSPacket tpacket = DecodedModeSPacket((char*)"020186A2FDD380");  // DF=0, 10000ft, airborne.
    EXPECT_FALSE(dictionary.IngestDecodedModeSPacket(tpacket));
    EXPECT_EQ(dictionary.GetNumAircraft(), 0);

    ModeSAircraft* aircraft_ptr = dictionary.InsertAircraft<ModeSAircraft>(ModeSAircraft(0x7C1B28u));
    ASSERT_TRUE(aircraft_ptr);

    // DF=0 (short air-air surveillance), VS=1 (on ground), AC=10000ft.
    set_time_since_boot_ms(1000);
    tpacket = DecodedModeSPacket((char*)"060186A25226CC");
    EXPECT_TRUE(dictionary.IngestDecodedModeSPacket(tpacket));
    EXPECT_TRUE(tpacket.is_valid);
    EXPECT_FALSE(aircraft_ptr->HasBitFlag(ModeSAircraft::BitFlag::kBitFlagIsAirborne));
    EXPECT_TRUE(aircraft_ptr->HasBitFlag(ModeSAircraft::BitFlag::kBitFlagBaroAltitudeValid));
    EXPECT_EQ(aircraft_ptr->baro_altitude_ft, 10000);
    EXPECT_EQ(aircraft_ptr->last_message_timestamp_ms, 1000u);

    // DF=0, VS=0 (airborne).
    tpacket = DecodedModeSPacket((char*)"020186A2FDD380");
    EXPECT_TRUE(dictionary.IngestDecodedModeSPacket(tpacket));
    EXPECT_TRUE(aircraft_ptr->HasBitFlag(ModeSAircraft::BitFlag::kBitFlagIsAirborne));

    // DF=16 (long air-air surveillance), VS=0, AC=10000ft.
    aircraft_ptr->baro_altitude_ft = 0;
    aircraft_ptr->WriteBitFlag(ModeSAircraft::BitFlag::kBitFlagBaroAltitudeValid, false);
    tpacket = DecodedModeSPacket((char*)"800186A20000000000000065791D");
    EXPECT_TRUE(dictionary.IngestDecodedModeSPacket(tpacket));
    EXPECT_TRUE(aircraft_ptr->HasBitFlag(ModeSAircraft::BitFlag::kBitFlagBaroAltitudeValid));
    EXPECT_EQ(aircraft_ptr->baro_altitude_ft, 10000);

    // DF=20 (Comm-B altitude reply), FS=0 (airborne), AC=10000ft.
    aircraft_ptr->baro_altitude_ft = 0;
    aircraft_ptr->WriteBitFlag(ModeSAircraft::BitFlag::kBitFlagBaroAltitudeValid, false);
    set_time_since_boot_ms(2000);
    tpacket = DecodedModeSPacket((char*)"A00006A2000000000000002CBC7D");
    EXPECT_TRUE(dictionary.IngestDecodedModeSPacket(tpacket));
    EXPECT_TRUE(aircraft_ptr->HasBitFlag(ModeSAircraft::BitFlag::kBitFlagBaroAltitudeValid));
    EXPECT_EQ(aircraft_ptr->baro_altitude_ft, 10000);
    EXPECT_EQ(aircraft_ptr->last_message_timestamp_ms, 2000u);

    // DF=21 (Comm-B identity reply), same ID field as the DF=5 packet 2C0006A2DEE500.
    tpacket = DecodedModeSPacket((char*)"A80006A200000000000000EF2BA6");
    EXPECT_TRUE(dictionary.IngestDecodedModeSPacket(tpacket));
    EXPECT_EQ(aircraft_ptr->squawk, IdentityCodeToSquawk(0x6A2));
}

TEST(AircraftDictionary, IngestIdentityReply) {
    // Ingest a identity reply packet with an alert and ident.
    AircraftDictionary dictionary = AircraftDictionary();
    DecodedModeSPacket tpacket = DecodedModeSPacket((char*)"2C0006A2DEE500");
    // Add aircraft to dictioanry so packet can be ingested.
    dictionary.InsertAircraft(ModeSAircraft(tpacket.icao_address));
    EXPECT_TRUE(dictionary.IngestDecodedModeSPacket(tpacket));
    ModeSAircraft aircraft;
    EXPECT_TRUE(dictionary.GetAircraft(0x739EE9u, aircraft));
    EXPECT_EQ(aircraft.squawk, 6520u);
    EXPECT_TRUE(aircraft.HasBitFlag(ModeSAircraft::BitFlag::kBitFlagAlert));
    EXPECT_TRUE(aircraft.HasBitFlag(ModeSAircraft::BitFlag::kBitFlagIdent));

    // Ingest a identity reply packet with an ident but no alert.
    tpacket = DecodedModeSPacket((char*)"2D0006A2DEE500");
    // Add aircraft to dictioanry so packet can be ingested.
    dictionary.InsertAircraft(ModeSAircraft(tpacket.icao_address));
    EXPECT_TRUE(dictionary.IngestDecodedModeSPacket(tpacket));
    EXPECT_TRUE(dictionary.GetAircraft(0x5863BAu, aircraft));
    EXPECT_EQ(aircraft.squawk, 6520u);
    EXPECT_FALSE(aircraft.HasBitFlag(ModeSAircraft::BitFlag::kBitFlagAlert));
    EXPECT_TRUE(aircraft.HasBitFlag(ModeSAircraft::BitFlag::kBitFlagIdent));

    // Ingest a identity reply packet with no ident and no alert. Aircraft is airborne.
    tpacket = DecodedModeSPacket((char*)"28000D08CEE4C5");
    // Add aircraft to dictioanry so packet can be ingested.
    dictionary.InsertAircraft(ModeSAircraft(tpacket.icao_address));
    EXPECT_TRUE(dictionary.IngestDecodedModeSPacket(tpacket));
    EXPECT_TRUE(dictionary.GetAircraft(0xA8BBE7u, aircraft));
    EXPECT_EQ(aircraft.squawk, 1260);
    EXPECT_FALSE(aircraft.HasBitFlag(ModeSAircraft::BitFlag::kBitFlagAlert));
    EXPECT_FALSE(aircraft.HasBitFlag(ModeSAircraft::BitFlag::kBitFlagIdent));
    EXPECT_TRUE(aircraft.HasBitFlag(ModeSAircraft::BitFlag::kBitFlagIsAirborne));

    // Ingest a identity reply packet with no ident and no alert. Aircraft is on ground.
    tpacket = DecodedModeSPacket((char*)"29001E0D3CB4BF");
    // Add aircraft to dictioanry so packet can be ingested.
    dictionary.InsertAircraft(ModeSAircraft(tpacket.icao_address));
    EXPECT_TRUE(dictionary.IngestDecodedModeSPacket(tpacket));
    EXPECT_TRUE(dictionary.GetAircraft(0x7C1471u, aircraft));
    EXPECT_EQ(aircraft.squawk, 3236);
    EXPECT_FALSE(aircraft.HasBitFlag(ModeSAircraft::BitFlag::kBitFlagAlert));
    EXPECT_FALSE(aircraft.HasBitFlag(ModeSAircraft::BitFlag::kBitFlagIdent));
    EXPECT_FALSE(aircraft.HasBitFlag(ModeSAircraft::BitFlag::kBitFlagIsAirborne));
}

TEST(AircraftDictionary, AmbiguousFlightStatusDoesNotClearAirborneFlag) {
    // An aircraft already known to be airborne must stay airborne when an ambiguous FS packet
    // (FS=0b100 or 0b101) arrives. Previously these packets incorrectly reset the airborne flag.
    AircraftDictionary dictionary = AircraftDictionary();
    ModeSAircraft* aircraft_ptr;

    // --- Altitude Reply, FS=0b100 (Alert+SPI, ambiguous) ---
    // Packet "24000E3956BBA1" is DF=4, FS=0b100.
    DecodedModeSPacket tpacket = DecodedModeSPacket((char*)"24000E3956BBA1");
    dictionary.InsertAircraft(ModeSAircraft(tpacket.icao_address));
    aircraft_ptr =
        dictionary.GetAircraftPtr<ModeSAircraft>(Aircraft::ICAOToUID(0xD3CCBFu, Aircraft::kAircraftTypeModeS));
    ASSERT_TRUE(aircraft_ptr);
    // Simulate an earlier position message having set the aircraft airborne.
    aircraft_ptr->WriteBitFlag(ModeSAircraft::BitFlag::kBitFlagIsAirborne, true);
    ASSERT_TRUE(aircraft_ptr->HasBitFlag(ModeSAircraft::BitFlag::kBitFlagIsAirborne));
    // Ingest the ambiguous packet — airborne flag must not be overwritten.
    EXPECT_TRUE(dictionary.IngestDecodedModeSPacket(tpacket));
    EXPECT_TRUE(aircraft_ptr->HasBitFlag(ModeSAircraft::BitFlag::kBitFlagIsAirborne));
    EXPECT_TRUE(aircraft_ptr->HasBitFlag(ModeSAircraft::BitFlag::kBitFlagIdent));
    EXPECT_TRUE(aircraft_ptr->HasBitFlag(ModeSAircraft::BitFlag::kBitFlagAlert));

    // --- Identity Reply, FS=0b101 (No Alert+SPI, ambiguous) ---
    // Packet "2D0006A2DEE500" is DF=5, FS=0b101.
    tpacket = DecodedModeSPacket((char*)"2D0006A2DEE500");
    dictionary.InsertAircraft(ModeSAircraft(tpacket.icao_address));
    aircraft_ptr =
        dictionary.GetAircraftPtr<ModeSAircraft>(Aircraft::ICAOToUID(0x5863BAu, Aircraft::kAircraftTypeModeS));
    ASSERT_TRUE(aircraft_ptr);
    aircraft_ptr->WriteBitFlag(ModeSAircraft::BitFlag::kBitFlagIsAirborne, true);
    ASSERT_TRUE(aircraft_ptr->HasBitFlag(ModeSAircraft::BitFlag::kBitFlagIsAirborne));
    EXPECT_TRUE(dictionary.IngestDecodedModeSPacket(tpacket));
    EXPECT_TRUE(aircraft_ptr->HasBitFlag(ModeSAircraft::BitFlag::kBitFlagIsAirborne));
    EXPECT_TRUE(aircraft_ptr->HasBitFlag(ModeSAircraft::BitFlag::kBitFlagIdent));
    EXPECT_FALSE(aircraft_ptr->HasBitFlag(ModeSAircraft::BitFlag::kBitFlagAlert));
}

TEST(AircraftDictionary, NICAssignment) {
    // Verify airborne NIC lookup uses NIC_A (bit 0) and NIC_B (bit 1) with mask 0b011.
    // NIC_A comes from TC=31 status messages; we pre-set it via WriteNICBit.
    // NIC_B comes from the airborne position message (ME[7]).
    AircraftDictionary dictionary;
    ModeSAircraft* aircraft_ptr;

    // TC=9, NIC_A=0, NIC_B=0: RC < 7.5m → kROCLessThan7p5Meters (NIC=11).
    {
        const uint32_t icao = 0x896113u;
        aircraft_ptr = dictionary.GetAircraftPtr<ModeSAircraft>(
            Aircraft::ICAOToUID(icao, Aircraft::kAircraftTypeModeS));
        ASSERT_TRUE(aircraft_ptr);
        aircraft_ptr->WriteNICBit(ADSBTypes::kNICBitA, 0);
        DecodedModeSPacket packet((char*)"8d89611348db01c6ea41c4c7b8bf");
        ASSERT_TRUE(packet.is_valid);
        ASSERT_TRUE(dictionary.IngestDecodedModeSPacket(packet));
        EXPECT_EQ(aircraft_ptr->navigation_integrity_category, ADSBTypes::kROCLessThan7p5Meters);
    }

    // TC=11, NIC_A=0, NIC_B=0: RC < 0.1 NM → kROCLessThan0p1NauticalMiles (NIC=8).
    {
        const uint32_t icao = 0x40621Du;
        aircraft_ptr = dictionary.GetAircraftPtr<ModeSAircraft>(
            Aircraft::ICAOToUID(icao, Aircraft::kAircraftTypeModeS));
        ASSERT_TRUE(aircraft_ptr);
        aircraft_ptr->WriteNICBit(ADSBTypes::kNICBitA, 0);
        DecodedModeSPacket packet((char*)"8D40621D58C382D690C8AC2863A7");
        ASSERT_TRUE(packet.is_valid);
        ASSERT_TRUE(dictionary.IngestDecodedModeSPacket(packet));
        EXPECT_EQ(aircraft_ptr->navigation_integrity_category, ADSBTypes::kROCLessThan0p1NauticalMiles);
    }

    // TC=11 needs NIC_A=1 and NIC_B=1 for RC < 75m (NIC=9); NIC_A=0, NIC_B=1 is not a defined combination.
    // DO-260C Table 2-11. Bit 7 of ME[0] toggled: 0x58 → 0x59 (NIC_B=1). CRC invalid; force is_valid.
    {
        const uint32_t icao = 0x40621Du;
        aircraft_ptr = dictionary.GetAircraftPtr<ModeSAircraft>(
            Aircraft::ICAOToUID(icao, Aircraft::kAircraftTypeModeS));
        ASSERT_TRUE(aircraft_ptr);
        DecodedModeSPacket packet((char*)"8D40621D59C382D690C8AC2863A7");
        packet.is_valid = true;
        ASSERT_TRUE(dictionary.IngestDecodedModeSPacket(packet));
        EXPECT_EQ(aircraft_ptr->navigation_integrity_category, ADSBTypes::kROCLessThan0p1NauticalMiles);  // Unchanged.
        aircraft_ptr->WriteNICBit(ADSBTypes::kNICBitA, 1);
        ASSERT_TRUE(dictionary.IngestDecodedModeSPacket(packet));
        EXPECT_EQ(aircraft_ptr->navigation_integrity_category, ADSBTypes::kROCLessThan75Meters);
    }

    // TC=16, NIC_A=0, NIC_B=0: RC < 8 NM → kROCLessThan8NauticalMiles (NIC=2).
    // ME[0] changed to 0x80 (TypeCode=16, NIC_B=0). Force is_valid.
    {
        const uint32_t icao = 0x40621Du;
        aircraft_ptr = dictionary.GetAircraftPtr<ModeSAircraft>(
            Aircraft::ICAOToUID(icao, Aircraft::kAircraftTypeModeS));
        ASSERT_TRUE(aircraft_ptr);
        aircraft_ptr->WriteNICBit(ADSBTypes::kNICBitA, 0);
        DecodedModeSPacket packet((char*)"8D40621D80C382D690C8AC2863A7");
        packet.is_valid = true;
        ASSERT_TRUE(dictionary.IngestDecodedModeSPacket(packet));
        EXPECT_EQ(aircraft_ptr->navigation_integrity_category, ADSBTypes::kROCLessThan8NauticalMiles);
    }

    // TC=16, NIC_A=1, NIC_B=1: RC < 4 NM → kROCLessThan4NauticalMiles (NIC=3). ME[0] = 0x81 (NIC_B=1).
    {
        const uint32_t icao = 0x40621Du;
        aircraft_ptr = dictionary.GetAircraftPtr<ModeSAircraft>(
            Aircraft::ICAOToUID(icao, Aircraft::kAircraftTypeModeS));
        ASSERT_TRUE(aircraft_ptr);
        aircraft_ptr->WriteNICBit(ADSBTypes::kNICBitA, 1);
        DecodedModeSPacket packet((char*)"8D40621D81C382D690C8AC2863A7");
        packet.is_valid = true;
        ASSERT_TRUE(dictionary.IngestDecodedModeSPacket(packet));
        EXPECT_EQ(aircraft_ptr->navigation_integrity_category, ADSBTypes::kROCLessThan4NauticalMiles);
    }

    // Version 1: ME[8] is the single antenna flag, not NIC_B, so TC=16 with NIC_A=1 is RC < 4 NM. DO-260C Table N-16.
    {
        const uint32_t icao = 0x40621Du;
        aircraft_ptr = dictionary.GetAircraftPtr<ModeSAircraft>(
            Aircraft::ICAOToUID(icao, Aircraft::kAircraftTypeModeS));
        ASSERT_TRUE(aircraft_ptr);
        aircraft_ptr->adsb_version = 1;
        aircraft_ptr->WriteNICBit(ADSBTypes::kNICBitA, 1);
        DecodedModeSPacket packet((char*)"8D40621D80C382D690C8AC2863A7");
        packet.is_valid = true;
        ASSERT_TRUE(dictionary.IngestDecodedModeSPacket(packet));
        EXPECT_EQ(aircraft_ptr->navigation_integrity_category, ADSBTypes::kROCLessThan4NauticalMiles);
        aircraft_ptr->WriteNICBit(ADSBTypes::kNICBitA, 0);
        ASSERT_TRUE(dictionary.IngestDecodedModeSPacket(packet));
        EXPECT_EQ(aircraft_ptr->navigation_integrity_category, ADSBTypes::kROCLessThan8NauticalMiles);
    }
}

TEST(AircraftDictionary, GNSSPositionNICVersion3) {
    // v3 NIC for TC=20-22: TC=21 is NIC 7; TC=20/22 use NIC supplement D (Airborne Velocity ME[47-48]). DO-260C Tables
    // 2-11, 2-28. v0-2: TC=20/21/22 are NIC 11/10/0 (Table N-24).
    AircraftDictionary dictionary;
    ModeSAircraft* aircraft = dictionary.InsertAircraft<ModeSAircraft>(ModeSAircraft(0xABCDEFu));
    ASSERT_TRUE(aircraft);
    DecodedModeSPacket tc20((char*)"8DABCDEFA0B5002468567885D284");
    DecodedModeSPacket tc21((char*)"8DABCDEFA8B50024685678662111");
    DecodedModeSPacket tc22((char*)"8DABCDEFB0B50024685678BDC1A7");
    DecodedModeSPacket velocity_nic_d_2((char*)"8DABCDEF9900650CB006007563EC");
    ASSERT_TRUE(tc20.is_valid && tc21.is_valid && tc22.is_valid && velocity_nic_d_2.is_valid);

    // Version 2 Operational Status (NIC_A=1).
    DecodedModeSPacket status((char*)"8DABCDEFF8302036C0576A000000");
    status.is_valid = true;
    ASSERT_TRUE(dictionary.IngestDecodedModeSPacket(status));
    ASSERT_EQ(aircraft->adsb_version, 2);
    dictionary.IngestDecodedModeSPacket(tc21);
    EXPECT_EQ(aircraft->navigation_integrity_category, ADSBTypes::kROCLessThan25Meters);
    dictionary.IngestDecodedModeSPacket(tc20);
    EXPECT_EQ(aircraft->navigation_integrity_category, ADSBTypes::kROCLessThan7p5Meters);

    // Version 3 Operational Status.
    status = DecodedModeSPacket((char*)"8DABCDEFF8302036C0776A000000");
    status.is_valid = true;
    ASSERT_TRUE(dictionary.IngestDecodedModeSPacket(status));
    ASSERT_EQ(aircraft->adsb_version, 3);
    dictionary.IngestDecodedModeSPacket(tc21);
    EXPECT_EQ(aircraft->navigation_integrity_category, ADSBTypes::kROCLessThan0p2NauticalMiles);
    // No NIC supplement D received yet: lowest NIC for the TYPE code.
    dictionary.IngestDecodedModeSPacket(tc20);
    EXPECT_EQ(aircraft->navigation_integrity_category, ADSBTypes::kROCLessThan0p1NauticalMiles);
    dictionary.IngestDecodedModeSPacket(tc22);
    EXPECT_EQ(aircraft->navigation_integrity_category, ADSBTypes::kROCUnknown);

    // Velocity with NIC supplement D = 2 (difference from baro altitude not available).
    EXPECT_TRUE(dictionary.IngestDecodedModeSPacket(velocity_nic_d_2));
    dictionary.IngestDecodedModeSPacket(tc20);
    EXPECT_EQ(aircraft->navigation_integrity_category, ADSBTypes::kROCLessThan25Meters);
    dictionary.IngestDecodedModeSPacket(tc22);
    EXPECT_EQ(aircraft->navigation_integrity_category, ADSBTypes::kROCLessThan1NauticalMile);
    dictionary.IngestDecodedModeSPacket(tc21);
    EXPECT_EQ(aircraft->navigation_integrity_category, ADSBTypes::kROCLessThan0p2NauticalMiles);
}

TEST(AircraftDictionary, SurfaceNICAssignment) {
    // Surface position NIC from TYPE code, NIC_A and NIC_C. DO-260C Table 2-11: TC=7 is RC < 75m with NIC_A=1,
    // NIC_C=0 and RC < 0.1NM with NIC_A=0, NIC_C=0. ME[0] = 0x38 (TC=7). Force is_valid.
    AircraftDictionary dictionary;
    ModeSAircraft* aircraft_ptr = dictionary.InsertAircraft<ModeSAircraft>(ModeSAircraft(0x40621Du));
    ASSERT_TRUE(aircraft_ptr);
    DecodedModeSPacket packet((char*)"8D40621D38C382D690C8AC2863A7");
    packet.is_valid = true;

    aircraft_ptr->WriteNICBit(ADSBTypes::kNICBitA, 0);
    aircraft_ptr->WriteNICBit(ADSBTypes::kNICBitC, 0);
    dictionary.IngestDecodedModeSPacket(packet);
    EXPECT_EQ(aircraft_ptr->navigation_integrity_category, ADSBTypes::kROCLessThan0p1NauticalMiles);

    aircraft_ptr->WriteNICBit(ADSBTypes::kNICBitA, 1);
    dictionary.IngestDecodedModeSPacket(packet);
    EXPECT_EQ(aircraft_ptr->navigation_integrity_category, ADSBTypes::kROCLessThan75Meters);

    // NIC_A=0, NIC_C=1 is not a defined TC=7 combination: NIC is left unchanged.
    aircraft_ptr->WriteNICBit(ADSBTypes::kNICBitA, 0);
    aircraft_ptr->WriteNICBit(ADSBTypes::kNICBitC, 1);
    dictionary.IngestDecodedModeSPacket(packet);
    EXPECT_EQ(aircraft_ptr->navigation_integrity_category, ADSBTypes::kROCLessThan75Meters);
}

TEST(AircraftDictionary, IngestAllCallReply) {
    AircraftDictionary dictionary = AircraftDictionary();
    DecodedModeSPacket tpacket = DecodedModeSPacket((char*)"5D7C0B6DB05076");
    ASSERT_TRUE(tpacket.is_valid);
    EXPECT_TRUE(dictionary.IngestDecodedModeSPacket(tpacket));
    ModeSAircraft aircraft;
    EXPECT_TRUE(dictionary.GetAircraft(0x7C0B6Du, aircraft));
    EXPECT_EQ(aircraft.transponder_capability, 5);
}

TEST(AircraftDictionary, IngestAllCallReplyWithInterrogatorCode) {
    AircraftDictionary dictionary = AircraftDictionary();
    // DF=11 reply to an interrogator with II=5. Its CRC can't be checked on its own, so it must not create an aircraft.
    DecodedModeSPacket iid_packet = DecodedModeSPacket((const char*)"5D7C0B6DB05073");
    EXPECT_FALSE(dictionary.IngestDecodedModeSPacket(iid_packet));
    EXPECT_FALSE(iid_packet.is_valid);
    EXPECT_EQ(dictionary.GetNumAircraft(), 0);

    // Once the aircraft is known (acquisition squitter with II=0), the same reply is accepted.
    DecodedModeSPacket squitter = DecodedModeSPacket((const char*)"5D7C0B6DB05076");
    EXPECT_TRUE(dictionary.IngestDecodedModeSPacket(squitter));
    EXPECT_EQ(dictionary.GetNumAircraft(), 1);
    iid_packet = DecodedModeSPacket((const char*)"5D7C0B6DB05073");
    EXPECT_TRUE(dictionary.IngestDecodedModeSPacket(iid_packet));
    EXPECT_TRUE(iid_packet.is_valid);
    EXPECT_EQ(dictionary.GetNumAircraft(), 1);
}

TEST(AircraftDictionary, MetricsToJSON) {
    AircraftDictionary::Metrics metrics = {.raw_squitter_frames = 10,
                                           .valid_squitter_frames = 7,
                                           .raw_extended_squitter_frames = 30,
                                           .valid_extended_squitter_frames = 16,
                                           .demods_1090 = 50,
                                           .raw_squitter_frames_by_source = {2, 3, 5, 0},
                                           .valid_squitter_frames_by_source = {1, 2, 4, 0},
                                           .raw_extended_squitter_frames_by_source = {10, 11, 9, 0},
                                           .valid_extended_squitter_frames_by_source = {3, 5, 8, 0},
                                           .demods_1090_by_source = {19, 10, 21, 0}};
    char buf[AircraftDictionary::Metrics::kMetricsJSONMaxLen] = {'\0'};
    const char* expected_result =
        "{ \"raw_squitter_frames\": 10, \
\"valid_squitter_frames\": 7, \
\"raw_extended_squitter_frames\": 30, \
\"valid_extended_squitter_frames\": 16, \
\"demods_1090\": 50, \
\"raw_squitter_frames_by_source\": [2, 3, 5, 0], \
\"valid_squitter_frames_by_source\": [1, 2, 4, 0], \
\"raw_extended_squitter_frames_by_source\": [10, 11, 9, 0], \
\"valid_extended_squitter_frames_by_source\": [3, 5, 8, 0], \
\"demods_1090_by_source\": [19, 10, 21, 0], \
\"raw_uat_adsb_frames\": 0, \"valid_uat_adsb_frames\": 0, \
\"raw_uat_uplink_frames\": 0, \"valid_uat_uplink_frames\": 0, \
\"raw_remote_id_frames\": 0, \"valid_remote_id_frames\": 0, \
\"raw_adsl_frames\": 0, \"valid_adsl_frames\": 0, \
\"valid_contact_frames\": 0, \
\"num_mode_s_aircraft\": 0, \"num_uat_aircraft\": 0, \"num_remote_id_aircraft\": 0, \"num_adsl_aircraft\": 0, \
\"num_contact_aircraft\": 0, \
\"corrected_frames\": {\"extended_squitter_1_bit\": 0, \"extended_squitter_2_bit\": 0, \
\"address_parity_1_bit\": 0, \"address_parity_2_bit\": 0, \"rejected\": 0, \"skipped\": 0, \
\"offset_retry\": 0, \"offset_retry_address_parity\": 0}\
}";
    EXPECT_EQ(metrics.ToJSON(buf, AircraftDictionary::Metrics::kMetricsJSONMaxLen), strlen(expected_result));
    EXPECT_STREQ(buf, expected_result);
}

TEST(ModeSAircraft, AircraftStats) {
    ModeSAircraft aircraft;
    aircraft.IncrementNumFramesReceived();
    EXPECT_EQ(aircraft.metrics.valid_extended_squitter_frames + aircraft.metrics.valid_squitter_frames, 0);
    aircraft.UpdateMetrics();
    EXPECT_EQ(aircraft.metrics.valid_extended_squitter_frames + aircraft.metrics.valid_squitter_frames, 1);
    EXPECT_EQ(aircraft.metrics.valid_extended_squitter_frames, 0);
    EXPECT_EQ(aircraft.metrics.valid_squitter_frames, 1);
    aircraft.IncrementNumFramesReceived(false);
    aircraft.IncrementNumFramesReceived(true);
    aircraft.UpdateMetrics();
    EXPECT_EQ(aircraft.metrics.valid_extended_squitter_frames + aircraft.metrics.valid_squitter_frames, 2);
    EXPECT_EQ(aircraft.metrics.valid_extended_squitter_frames, 1);
    EXPECT_EQ(aircraft.metrics.valid_squitter_frames, 1);
}

TEST(AircraftDictionary, FilterCPRLocations) {
    AircraftDictionary dictionary;

    /**  Test Case 0 **/
    DecodedModeSPacket packet = DecodedModeSPacket((char*)"8D48922358C387D91DF354DCCCB8");  // even
    uint32_t icao = packet.icao_address;
    inc_time_since_boot_ms(1000);
    packet.raw.mlat_48mhz_64bit_counts = get_time_since_boot_ms() * 48'000;
    bool decode_result = dictionary.IngestDecodedModeSPacket(packet);
    EXPECT_TRUE(decode_result);

    // Aircraft should now exist in the dictionary.
    ModeSAircraft* aircraft =
        dictionary.GetAircraftPtr<ModeSAircraft>(Aircraft::ICAOToUID(icao, Aircraft::kAircraftTypeModeS));
    ASSERT_TRUE(aircraft);

    // Send another valid position packet and ensure a valid location decode.
    packet = DecodedModeSPacket((char*)"8D48922358C38066020D8401D571");  // odd
    inc_time_since_boot_ms(1000);
    packet.raw.mlat_48mhz_64bit_counts = get_time_since_boot_ms() * 48'000;
    EXPECT_TRUE(dictionary.IngestDecodedModeSPacket(packet));
    EXPECT_TRUE(aircraft->CanDecodePosition());
    EXPECT_FALSE(aircraft->DecodeAirbornePosition());  // Double decode fails without a new packet fails.
    EXPECT_NEAR(AWBToDeg(aircraft->latitude_awb), 48.5977f, 0.0001f);
    EXPECT_NEAR(AWBToDeg(aircraft->longitude_awb), 18.70521f, 0.001f);

    // Make it look like the aircraft already has a valid location so that the CPR filter is active.
    aircraft->WriteBitFlag(ModeSAircraft::BitFlag::kBitFlagPositionValid, true);

    // Ingest a packet pair that causes an invalid decode.
    packet = DecodedModeSPacket((char*)"8D48922358C3806C3E0C8BC657BB");  // even
    inc_time_since_boot_ms(1000);
    packet.raw.mlat_48mhz_64bit_counts = get_time_since_boot_ms() * 48'000;
    EXPECT_TRUE(dictionary.IngestDecodedModeSPacket(packet));
    // Aircraft has all the ingredients to decode its location, but the decoded location is not valid.
    EXPECT_TRUE(aircraft->CanDecodePosition());
    EXPECT_FALSE(aircraft->DecodeAirbornePosition());

    // Previous position is persisted.
    EXPECT_NEAR(AWBToDeg(aircraft->latitude_awb), 48.5977f, 0.0001f);
    EXPECT_NEAR(AWBToDeg(aircraft->longitude_awb), 18.70521f, 0.001f);

    /**  Test Case 1 **/
    // Valid position pair.
    packet = DecodedModeSPacket((char*)"8D48C22D60AB00DEABC5DB78FCD6");  // odd
    icao = packet.icao_address;
    inc_time_since_boot_ms(1000);
    packet.raw.mlat_48mhz_64bit_counts = get_time_since_boot_ms() * 48'000;
    EXPECT_TRUE(dictionary.IngestDecodedModeSPacket(packet));
    aircraft = dictionary.GetAircraftPtr<ModeSAircraft>(Aircraft::ICAOToUID(icao, Aircraft::kAircraftTypeModeS));
    packet = DecodedModeSPacket((char*)"8D48C22D60AB0452BFAD19A695E0");  // even
    inc_time_since_boot_ms(1000);
    packet.raw.mlat_48mhz_64bit_counts = get_time_since_boot_ms() * 48'000;
    EXPECT_TRUE(dictionary.IngestDecodedModeSPacket(packet));
    EXPECT_TRUE(aircraft->CanDecodePosition());
    EXPECT_FALSE(aircraft->DecodeAirbornePosition());  // Double decode fails without new packet.
    EXPECT_NEAR(AWBToDeg(aircraft->latitude_awb), 49.30659f, 0.0001f);
    EXPECT_NEAR(AWBToDeg(aircraft->longitude_awb), 17.4134f, 0.0001f);

    // Invalid position pair.
    packet = DecodedModeSPacket((char*)"8D48C22D60AB00E705C60B37E092");  // even
    inc_time_since_boot_ms(1000);
    packet.raw.mlat_48mhz_64bit_counts = get_time_since_boot_ms() * 48'000;
    EXPECT_TRUE(dictionary.IngestDecodedModeSPacket(packet));
    packet = DecodedModeSPacket((char*)"8D48C22D60B104710F94F963E8B6");  // odd
    inc_time_since_boot_ms(1000);
    packet.raw.mlat_48mhz_64bit_counts = get_time_since_boot_ms() * 48'000;
    EXPECT_TRUE(dictionary.IngestDecodedModeSPacket(packet));

    // Confirm new location by re-receiving the even packet.
    inc_time_since_boot_ms(1000);
    packet = DecodedModeSPacket((char*)"8D48C22D60AB00E705C60B37E092");  // even
    packet.raw.mlat_48mhz_64bit_counts = get_time_since_boot_ms() * 48'000;
    EXPECT_TRUE(dictionary.IngestDecodedModeSPacket(packet));
}

TEST(AircraftDictionary, GetLowestAircraftPositionModeS) {
    AircraftDictionary dictionary = AircraftDictionary();
    uint32_t latitude_awb, longitude_awb;
    float heading_deg;
    int32_t gnss_altitude_ft, baro_altitude_ft, speed_kts;

    // No aircraft in dictionary, should return false.
    EXPECT_FALSE(dictionary.GetLowestAircraftPosition(latitude_awb, longitude_awb, gnss_altitude_ft, baro_altitude_ft,
                                                      heading_deg, speed_kts));
    EXPECT_EQ(dictionary.lowest_aircraft_entry, nullptr);

    // Add an aircraft without GNSS altitude - should not be selected as lowest.
    ModeSAircraft aircraft1(0x123456);
    aircraft1.latitude_awb = DegToAWB(37.0f);
    aircraft1.longitude_awb = DegToAWB(-122.0f);
    aircraft1.baro_altitude_ft = 10000;
    aircraft1.WriteBitFlag(ModeSAircraft::BitFlag::kBitFlagPositionValid, true);
    aircraft1.WriteBitFlag(ModeSAircraft::BitFlag::kBitFlagBaroAltitudeValid, true);
    aircraft1.last_message_timestamp_ms = get_time_since_boot_ms();
    dictionary.InsertAircraft(aircraft1);

    // Update the dictionary to process the aircraft.
    dictionary.Update(get_time_since_boot_ms());

    // Still no valid GNSS altitude, so should return false.
    EXPECT_FALSE(dictionary.GetLowestAircraftPosition(latitude_awb, longitude_awb, gnss_altitude_ft, baro_altitude_ft,
                                                      heading_deg, speed_kts));

    // Add an aircraft with GNSS altitude at 5000ft.
    ModeSAircraft aircraft2(0x234567);
    aircraft2.latitude_awb = DegToAWB(38.0f);
    aircraft2.longitude_awb = DegToAWB(-121.0f);
    aircraft2.gnss_altitude_ft = 5000;
    aircraft2.baro_altitude_ft = 4900;
    aircraft2.direction_deg = 90.0f;
    aircraft2.speed_kts = 250;
    aircraft2.WriteBitFlag(ModeSAircraft::BitFlag::kBitFlagPositionValid, true);
    aircraft2.WriteBitFlag(ModeSAircraft::BitFlag::kBitFlagGNSSAltitudeValid, true);
    aircraft2.WriteBitFlag(ModeSAircraft::BitFlag::kBitFlagBaroAltitudeValid, true);
    aircraft2.WriteBitFlag(ModeSAircraft::BitFlag::kBitFlagDirectionValid, true);
    aircraft2.WriteBitFlag(ModeSAircraft::BitFlag::kBitFlagHorizontalSpeedValid, true);
    aircraft2.WriteBitFlag(ModeSAircraft::BitFlag::kBitFlagIsAirborne, true);
    aircraft2.last_message_timestamp_ms = get_time_since_boot_ms();
    dictionary.InsertAircraft(aircraft2);

    // Update the dictionary.
    dictionary.Update(get_time_since_boot_ms());

    // Should now return the aircraft with GNSS altitude.
    EXPECT_TRUE(dictionary.GetLowestAircraftPosition(latitude_awb, longitude_awb, gnss_altitude_ft, baro_altitude_ft,
                                                     heading_deg, speed_kts));
    EXPECT_NEAR(AWBToDeg(latitude_awb), 38.0f, kFloatCloseEnough);
    EXPECT_NEAR(AWBToDeg(longitude_awb), -121.0f, kFloatCloseEnough);
    EXPECT_EQ(gnss_altitude_ft, 5000);
    EXPECT_EQ(baro_altitude_ft, 4900);
    EXPECT_NEAR(heading_deg, 90.0f, kFloatCloseEnough);
    EXPECT_EQ(speed_kts, 250);

    // Add another aircraft with lower GNSS altitude at 2000ft.
    ModeSAircraft aircraft3(0x345678);
    aircraft3.latitude_awb = DegToAWB(39.0f);
    aircraft3.longitude_awb = DegToAWB(-120.0f);
    aircraft3.gnss_altitude_ft = 2000;
    aircraft3.baro_altitude_ft = 1900;
    aircraft3.direction_deg = 180.0f;
    aircraft3.speed_kts = 150;
    aircraft3.WriteBitFlag(ModeSAircraft::BitFlag::kBitFlagPositionValid, true);
    aircraft3.WriteBitFlag(ModeSAircraft::BitFlag::kBitFlagGNSSAltitudeValid, true);
    aircraft3.WriteBitFlag(ModeSAircraft::BitFlag::kBitFlagBaroAltitudeValid, true);
    aircraft3.WriteBitFlag(ModeSAircraft::BitFlag::kBitFlagDirectionValid, true);
    aircraft3.WriteBitFlag(ModeSAircraft::BitFlag::kBitFlagHorizontalSpeedValid, true);
    aircraft3.WriteBitFlag(ModeSAircraft::BitFlag::kBitFlagIsAirborne, true);
    aircraft3.last_message_timestamp_ms = get_time_since_boot_ms();
    dictionary.InsertAircraft(aircraft3);

    // Update the dictionary.
    dictionary.Update(get_time_since_boot_ms());

    // Should now return the lower aircraft.
    EXPECT_TRUE(dictionary.GetLowestAircraftPosition(latitude_awb, longitude_awb, gnss_altitude_ft, baro_altitude_ft,
                                                     heading_deg, speed_kts));
    EXPECT_NEAR(AWBToDeg(latitude_awb), 39.0f, kFloatCloseEnough);
    EXPECT_NEAR(AWBToDeg(longitude_awb), -120.0f, kFloatCloseEnough);
    EXPECT_EQ(gnss_altitude_ft, 2000);
    EXPECT_EQ(baro_altitude_ft, 1900);
    EXPECT_NEAR(heading_deg, 180.0f, kFloatCloseEnough);
    EXPECT_EQ(speed_kts, 150);

    // Add a fourth aircraft with even lower GNSS altitude at 500ft.
    ModeSAircraft aircraft4(0x456789);
    aircraft4.latitude_awb = DegToAWB(40.0f);
    aircraft4.longitude_awb = DegToAWB(-119.0f);
    aircraft4.gnss_altitude_ft = 500;
    aircraft4.direction_deg = 270.0f;
    aircraft4.speed_kts = 100;
    aircraft4.WriteBitFlag(ModeSAircraft::BitFlag::kBitFlagPositionValid, true);
    aircraft4.WriteBitFlag(ModeSAircraft::BitFlag::kBitFlagGNSSAltitudeValid, true);
    // No baro altitude valid.
    aircraft4.WriteBitFlag(ModeSAircraft::BitFlag::kBitFlagDirectionValid, true);
    aircraft4.WriteBitFlag(ModeSAircraft::BitFlag::kBitFlagHorizontalSpeedValid, true);
    aircraft4.WriteBitFlag(ModeSAircraft::BitFlag::kBitFlagIsAirborne, true);
    aircraft4.last_message_timestamp_ms = get_time_since_boot_ms();
    dictionary.InsertAircraft(aircraft4);

    // Update the dictionary.
    dictionary.Update(get_time_since_boot_ms());

    // Should now return the lowest aircraft (500ft).
    EXPECT_TRUE(dictionary.GetLowestAircraftPosition(latitude_awb, longitude_awb, gnss_altitude_ft, baro_altitude_ft,
                                                     heading_deg, speed_kts));
    EXPECT_NEAR(AWBToDeg(latitude_awb), 40.0f, kFloatCloseEnough);
    EXPECT_NEAR(AWBToDeg(longitude_awb), -119.0f, kFloatCloseEnough);
    EXPECT_EQ(gnss_altitude_ft, 500);
    EXPECT_EQ(baro_altitude_ft, INT32_MIN);  // No baro altitude available.
    EXPECT_NEAR(heading_deg, 270.0f, kFloatCloseEnough);
    EXPECT_EQ(speed_kts, 100);
}

TEST(AircraftDictionary, LowestAircraftPtrClearedOnPrune) {
    AircraftDictionary::AircraftDictionaryConfig config;
    config.aircraft_prune_interval_ms = 1000;  // Short prune interval for testing.
    AircraftDictionary dictionary(config);

    uint32_t latitude_awb, longitude_awb;
    float heading_deg;
    int32_t gnss_altitude_ft, baro_altitude_ft, speed_kts;

    set_time_since_boot_ms(10000);

    // Add an aircraft with valid GNSS altitude.
    ModeSAircraft aircraft(0x123456);
    aircraft.latitude_awb = DegToAWB(37.0f);
    aircraft.longitude_awb = DegToAWB(-122.0f);
    aircraft.gnss_altitude_ft = 1000;
    aircraft.direction_deg = 45.0f;
    aircraft.speed_kts = 200;
    aircraft.WriteBitFlag(ModeSAircraft::BitFlag::kBitFlagPositionValid, true);
    aircraft.WriteBitFlag(ModeSAircraft::BitFlag::kBitFlagGNSSAltitudeValid, true);
    aircraft.WriteBitFlag(ModeSAircraft::BitFlag::kBitFlagDirectionValid, true);
    aircraft.WriteBitFlag(ModeSAircraft::BitFlag::kBitFlagHorizontalSpeedValid, true);
    aircraft.WriteBitFlag(ModeSAircraft::BitFlag::kBitFlagIsAirborne, true);
    aircraft.last_message_timestamp_ms = get_time_since_boot_ms();
    dictionary.InsertAircraft(aircraft);

    // Update the dictionary.
    dictionary.Update(get_time_since_boot_ms());

    // Should return the aircraft.
    EXPECT_TRUE(dictionary.GetLowestAircraftPosition(latitude_awb, longitude_awb, gnss_altitude_ft, baro_altitude_ft,
                                                     heading_deg, speed_kts));
    EXPECT_NE(dictionary.lowest_aircraft_entry, nullptr);
    EXPECT_NEAR(heading_deg, 45.0f, kFloatCloseEnough);
    EXPECT_NEAR(speed_kts, 200.0f, kFloatCloseEnough);

    // Advance time past prune interval.
    inc_time_since_boot_ms(2000);

    // Update the dictionary - aircraft should be pruned.
    dictionary.Update(get_time_since_boot_ms());

    // Lowest aircraft pointer should be cleared.
    EXPECT_EQ(dictionary.lowest_aircraft_entry, nullptr);
    EXPECT_EQ(dictionary.GetNumAircraft(), 0);

    // GetLowestAircraftPosition should return false.
    EXPECT_FALSE(dictionary.GetLowestAircraftPosition(latitude_awb, longitude_awb, gnss_altitude_ft, baro_altitude_ft,
                                                      heading_deg, speed_kts));
}

TEST(AircraftDictionary, IngestSurfacePositionMessagesOnGround) {
    // Ingest a pair of surface position messages and verify that the position is decoded correctly.
    // First packet: 8C4841753AAB238733C8CD4020B1
    // Second packet: 8C4841753A8A35323FAEBDAC702D
    // Reference Location:
    //  Lat: 51.990 deg
    //  Lon: 4.375 deg
    // Decoded Location:
    //  Lat: 52.320607 deg
    //  Lon: 4.734735 deg

    AircraftDictionary::AircraftDictionaryConfig config;
    AircraftDictionary dictionary(config);
    dictionary.SetReferencePosition(DegToAWB(51.990f),
                                    DegToAWB(4.375f));  // Set reference latitude for surface position CPR decoding.
    DecodedModeSPacket packet_0 = DecodedModeSPacket((char*)"8C4841753AAB238733C8CD4020B1");
    DecodedModeSPacket packet_1 = DecodedModeSPacket((char*)"8C4841753A8A35323FAEBDAC702D");

    // Set packet timestamp to nonzero values close together to pass packet filter.
    packet_0.raw.mlat_48mhz_64bit_counts = 50123;
    packet_1.raw.mlat_48mhz_64bit_counts =
        100000;  // Needs to be at least 1ms * 48,000 counts / ms later to count as most recent packet.

    uint32_t uid = Aircraft::ICAOToUID(0x484175, Aircraft::AircraftType::kAircraftTypeModeS);

    // Ingest the first surface position packet.
    EXPECT_TRUE(dictionary.IngestDecodedModeSPacket(packet_0));

    // After ingesting the first packet, the aircraft should exist in the dictionary, but should be marked as on ground
    // with an invalid position.
    ModeSAircraft* aircraft_ptr = dictionary.GetAircraftPtr<ModeSAircraft>(uid, false);
    ASSERT_TRUE(aircraft_ptr);
    EXPECT_FALSE(aircraft_ptr->HasBitFlag(ModeSAircraft::BitFlag::kBitFlagPositionValid));
    EXPECT_FALSE(aircraft_ptr->HasBitFlag(ModeSAircraft::BitFlag::kBitFlagIsAirborne));

    // Ingest the second surface position packet.
    EXPECT_TRUE(dictionary.IngestDecodedModeSPacket(packet_1));
    EXPECT_TRUE(aircraft_ptr->HasBitFlag(ModeSAircraft::BitFlag::kBitFlagPositionValid));
    EXPECT_FALSE(aircraft_ptr->HasBitFlag(ModeSAircraft::BitFlag::kBitFlagIsAirborne));

    // Verify that the decoded position is correct.
    EXPECT_NEAR(AWBToDeg(aircraft_ptr->latitude_awb), 52.320607f, 0.001f);
    EXPECT_NEAR(AWBToDeg(aircraft_ptr->longitude_awb), 4.734735f, 0.001f);

    // Now change the reference position and observe that the decoded surface position tracks with it.
    dictionary.Init();
    dictionary.SetReferencePosition(DegToAWB(51.990f), DegToAWB(4.375f + 90.0f));
    packet_0.raw.mlat_48mhz_64bit_counts += 100e3;
    packet_1.raw.mlat_48mhz_64bit_counts += 100e3;
    EXPECT_TRUE(dictionary.IngestDecodedModeSPacket(packet_0));
    EXPECT_TRUE(dictionary.IngestDecodedModeSPacket(packet_1));
    aircraft_ptr = dictionary.GetAircraftPtr<ModeSAircraft>(uid, false);
    EXPECT_NEAR(AWBToDeg(aircraft_ptr->latitude_awb), 52.320607f, 0.001f);
    EXPECT_NEAR(AWBToDeg(aircraft_ptr->longitude_awb), WrapCPRDecodeLongitude(4.734735f + 90.0f), 0.001f);

    dictionary.Init();
    dictionary.SetReferencePosition(DegToAWB(51.990f), DegToAWB(4.375f + 180.0f));
    packet_0.raw.mlat_48mhz_64bit_counts += 100e3;
    packet_1.raw.mlat_48mhz_64bit_counts += 100e3;
    EXPECT_TRUE(dictionary.IngestDecodedModeSPacket(packet_0));
    EXPECT_TRUE(dictionary.IngestDecodedModeSPacket(packet_1));
    aircraft_ptr = dictionary.GetAircraftPtr<ModeSAircraft>(uid, false);
    EXPECT_NEAR(AWBToDeg(aircraft_ptr->latitude_awb), 52.320607f, 0.001f);
    EXPECT_NEAR(AWBToDeg(aircraft_ptr->longitude_awb), WrapCPRDecodeLongitude(4.734735f + 180.0f), 0.001f);

    dictionary.Init();
    dictionary.SetReferencePosition(DegToAWB(51.990f), DegToAWB(4.375f - 90.0f));
    packet_0.raw.mlat_48mhz_64bit_counts += 100e3;
    packet_1.raw.mlat_48mhz_64bit_counts += 100e3;
    EXPECT_TRUE(dictionary.IngestDecodedModeSPacket(packet_0));
    EXPECT_TRUE(dictionary.IngestDecodedModeSPacket(packet_1));
    aircraft_ptr = dictionary.GetAircraftPtr<ModeSAircraft>(uid, false);
    EXPECT_NEAR(AWBToDeg(aircraft_ptr->latitude_awb), 52.320607f, 0.001f);
    EXPECT_NEAR(AWBToDeg(aircraft_ptr->longitude_awb), WrapCPRDecodeLongitude(4.734735f - 90.0f), 0.001f);

    dictionary.Init();
    dictionary.SetReferencePosition(DegToAWB(51.990f), DegToAWB(4.375f - 180.0f));
    packet_0.raw.mlat_48mhz_64bit_counts += 100e3;
    packet_1.raw.mlat_48mhz_64bit_counts += 100e3;
    EXPECT_TRUE(dictionary.IngestDecodedModeSPacket(packet_0));
    EXPECT_TRUE(dictionary.IngestDecodedModeSPacket(packet_1));
    aircraft_ptr = dictionary.GetAircraftPtr<ModeSAircraft>(uid, false);
    EXPECT_NEAR(AWBToDeg(aircraft_ptr->latitude_awb), 52.320607f, 0.001f);
    EXPECT_NEAR(AWBToDeg(aircraft_ptr->longitude_awb), WrapCPRDecodeLongitude(4.734735f - 180.0f), 0.001f);
}

TEST(AircraftDictionary, SurfacePositionSkippedWithoutReference) {
    // Without a valid reference position, surface CPR would resolve its 90x90 degree ambiguity against the
    // default (0, 0) reference and silently produce a wrong position. Verify that the position decode is
    // skipped until a reference is set, while the rest of the message (air/ground state) still applies.
    AircraftDictionary::AircraftDictionaryConfig config;
    AircraftDictionary dictionary(config);
    // NOTE: No SetReferencePosition call — the dictionary starts with no valid reference.
    DecodedModeSPacket packet_0 = DecodedModeSPacket((char*)"8C4841753AAB238733C8CD4020B1");
    DecodedModeSPacket packet_1 = DecodedModeSPacket((char*)"8C4841753A8A35323FAEBDAC702D");
    packet_0.raw.mlat_48mhz_64bit_counts = 50123;
    packet_1.raw.mlat_48mhz_64bit_counts = 100000;

    uint32_t uid = Aircraft::ICAOToUID(0x484175, Aircraft::AircraftType::kAircraftTypeModeS);

    // Both packets ingest successfully (not an error), but no position is decoded.
    EXPECT_FALSE(dictionary.ReferencePositionValid());
    EXPECT_TRUE(dictionary.IngestDecodedModeSPacket(packet_0));
    EXPECT_TRUE(dictionary.IngestDecodedModeSPacket(packet_1));
    ModeSAircraft* aircraft_ptr = dictionary.GetAircraftPtr<ModeSAircraft>(uid, false);
    ASSERT_TRUE(aircraft_ptr);
    EXPECT_FALSE(aircraft_ptr->HasBitFlag(ModeSAircraft::BitFlag::kBitFlagPositionValid));
    EXPECT_FALSE(aircraft_ptr->HasBitFlag(ModeSAircraft::BitFlag::kBitFlagIsAirborne));  // Air/ground still applied.

    // Once a reference appears, re-ingesting decodes the position (CPR frames were cached).
    dictionary.SetReferencePosition(DegToAWB(51.990f), DegToAWB(4.375f));
    EXPECT_TRUE(dictionary.ReferencePositionValid());
    packet_0.raw.mlat_48mhz_64bit_counts += 100e3;
    packet_1.raw.mlat_48mhz_64bit_counts += 100e3;
    EXPECT_TRUE(dictionary.IngestDecodedModeSPacket(packet_0));
    EXPECT_TRUE(dictionary.IngestDecodedModeSPacket(packet_1));
    EXPECT_TRUE(aircraft_ptr->HasBitFlag(ModeSAircraft::BitFlag::kBitFlagPositionValid));
    EXPECT_NEAR(AWBToDeg(aircraft_ptr->latitude_awb), 52.320607f, 0.001f);
    EXPECT_NEAR(AWBToDeg(aircraft_ptr->longitude_awb), 4.734735f, 0.001f);

    // Clearing the reference pauses surface position decoding again (existing position stays latched).
    dictionary.ClearReferencePosition();
    EXPECT_FALSE(dictionary.ReferencePositionValid());
    packet_0.raw.mlat_48mhz_64bit_counts += 100e3;
    packet_1.raw.mlat_48mhz_64bit_counts += 100e3;
    EXPECT_TRUE(dictionary.IngestDecodedModeSPacket(packet_0));
    EXPECT_TRUE(dictionary.IngestDecodedModeSPacket(packet_1));
}

TEST(AircraftDictionary, IngestSurfacePositionMovementAndTrack) {
    AircraftDictionary::AircraftDictionaryConfig config;
    AircraftDictionary dictionary(config);

    DecodedModeSPacket packet_0 = DecodedModeSPacket((char*)"8C4841753A9A153237AEF0F275BE");
    uint32_t uid = Aircraft::ICAOToUID(0x484175, Aircraft::AircraftType::kAircraftTypeModeS);

    EXPECT_TRUE(dictionary.IngestModeSADSBPacket(packet_0));
    ModeSAircraft* aircraft_ptr = dictionary.GetAircraftPtr<ModeSAircraft>(uid, false);

    EXPECT_FALSE(aircraft_ptr->HasBitFlag(ModeSAircraft::BitFlag::kBitFlagPositionValid));
    EXPECT_FALSE(aircraft_ptr->HasBitFlag(ModeSAircraft::BitFlag::kBitFlagIsAirborne));

    EXPECT_NEAR(aircraft_ptr->direction_deg, 92.8f, 0.1f);
    EXPECT_EQ(aircraft_ptr->speed_kts, 17);
    EXPECT_EQ(aircraft_ptr->baro_vertical_rate_fpm, 0);
    EXPECT_EQ(aircraft_ptr->gnss_vertical_rate_fpm, 0);
    EXPECT_EQ(aircraft_ptr->speed_source, ADSBTypes::SpeedSource::kSpeedSourceGroundSpeed);
}

TEST(AircraftDictionary, RemoveOldestAircraftEmpty) {
    AircraftDictionary dictionary;
    EXPECT_FALSE(dictionary.RemoveOldestAircraft());
}

TEST(AircraftDictionary, RemoveOldestAircraftRemovesOldest) {
    AircraftDictionary dictionary;

    ModeSAircraft aircraft_a(0x111111);
    aircraft_a.last_message_timestamp_ms = 1000;  // oldest
    dictionary.InsertAircraft(aircraft_a);

    ModeSAircraft aircraft_b(0x222222);
    aircraft_b.last_message_timestamp_ms = 2000;
    dictionary.InsertAircraft(aircraft_b);

    ModeSAircraft aircraft_c(0x333333);
    aircraft_c.last_message_timestamp_ms = 3000;  // newest
    dictionary.InsertAircraft(aircraft_c);

    ASSERT_EQ(dictionary.GetNumAircraft(), 3);
    EXPECT_TRUE(dictionary.RemoveOldestAircraft());
    EXPECT_EQ(dictionary.GetNumAircraft(), 2);
    EXPECT_FALSE(dictionary.ContainsAircraft(0x111111));
    EXPECT_TRUE(dictionary.ContainsAircraft(0x222222));
    EXPECT_TRUE(dictionary.ContainsAircraft(0x333333));
}

TEST(AircraftDictionary, RemoveOldestAircraftClearsLowestEntry) {
    AircraftDictionary dictionary;

    // Aircraft with the lowest GNSS altitude and the oldest timestamp.
    ModeSAircraft aircraft_old(0x111111);
    aircraft_old.gnss_altitude_ft = 500;
    aircraft_old.last_message_timestamp_ms = 100;
    aircraft_old.WriteBitFlag(ModeSAircraft::BitFlag::kBitFlagGNSSAltitudeValid, true);
    aircraft_old.WriteBitFlag(ModeSAircraft::BitFlag::kBitFlagPositionValid, true);
    aircraft_old.WriteBitFlag(ModeSAircraft::BitFlag::kBitFlagIsAirborne, true);
    dictionary.InsertAircraft(aircraft_old);

    ModeSAircraft aircraft_new(0x222222);
    aircraft_new.gnss_altitude_ft = 5000;
    aircraft_new.last_message_timestamp_ms = 5000;
    aircraft_new.WriteBitFlag(ModeSAircraft::BitFlag::kBitFlagGNSSAltitudeValid, true);
    aircraft_new.WriteBitFlag(ModeSAircraft::BitFlag::kBitFlagPositionValid, true);
    aircraft_new.WriteBitFlag(ModeSAircraft::BitFlag::kBitFlagIsAirborne, true);
    dictionary.InsertAircraft(aircraft_new);

    // Update so lowest_aircraft_entry is set (it will point to aircraft_old, lowest GNSS altitude).
    dictionary.Update(5000);
    EXPECT_NE(dictionary.lowest_aircraft_entry, nullptr);

    // Removing the oldest aircraft should also clear lowest_aircraft_entry.
    EXPECT_TRUE(dictionary.RemoveOldestAircraft());
    EXPECT_EQ(dictionary.lowest_aircraft_entry, nullptr);
    EXPECT_FALSE(dictionary.ContainsAircraft(0x111111));
    EXPECT_TRUE(dictionary.ContainsAircraft(0x222222));
}

TEST(AircraftDictionary, InsertAircraftEvictsOldestWhenFull) {
    AircraftDictionary dictionary;

    // Fill to capacity: aircraft i has ICAO (i+1) and timestamp (i+1), so ICAO 1 is the oldest.
    for (uint16_t i = 0; i < AircraftDictionary::kMaxNumAircraft; i++) {
        ModeSAircraft aircraft(i + 1);
        aircraft.last_message_timestamp_ms = i + 1;
        ASSERT_TRUE(dictionary.InsertAircraft(aircraft));
    }
    ASSERT_EQ(dictionary.GetNumAircraft(), AircraftDictionary::kMaxNumAircraft);

    // Inserting a new aircraft when full should evict the oldest (ICAO 1, ts=1) and succeed.
    ModeSAircraft new_aircraft(0xBEEB);
    new_aircraft.last_message_timestamp_ms = AircraftDictionary::kMaxNumAircraft + 1;
    EXPECT_TRUE(dictionary.InsertAircraft(new_aircraft));

    EXPECT_EQ(dictionary.GetNumAircraft(), AircraftDictionary::kMaxNumAircraft);
    EXPECT_TRUE(dictionary.ContainsAircraft(0xBEEB));
    EXPECT_FALSE(dictionary.ContainsAircraft(1));  // ICAO 1 was the oldest, now evicted
    EXPECT_TRUE(dictionary.ContainsAircraft(2));   // ICAO 2 was the second oldest, still present
}

// TC=31 Operation Status Message tests — one per ADS-B version (0, 1, 2).
//
// Packet layout (14 bytes = 28 hex chars):
//   Byte 0:     DF/CA = 0x8D (DF=17, CA=5)
//   Bytes 1-3:  ICAO = 0x123456
//   Byte 4:     ME[0-7]  = 0xF8 (TC=31=0b11111, ST=0=airborne)
//   Byte 5:     ME[8-15] = CC high  (ME[10]=TCAS Op, ME[11]=1090ES In, ME[14-15]=ARV/TS)
//   Byte 6:     ME[16-23]= CC low   (ME[18]=UAT In)
//   Byte 7:     ME[24-31]= OM high  (ME[26]=TCAS RA, ME[27]=IDENT, ME[29]=SingleAnt, ME[30-31]=SDA)
//   Byte 8:     ME[32-39]= OM low   (ME[32-34]=NACv in v2 airborne OM)
//   Byte 9:     ME[40-47]= ME[40-42]=version, ME[43]=NICa, ME[44-47]=NACp
//   Byte 10:    ME[48-55]= ME[48-49]=GVA/BAQ, ME[50-51]=SIL, ME[52]=NICbaro, ME[53]=HRD, ME[54]=SILs
//   Bytes 11-13: CRC (zeroed; is_valid forced to true)
//
// Bit indexing: GetNBitWordFromMessage(n,k) reads n bits at ME offset k, MSB-first.

TEST(AircraftDictionary, OperationStatusMessageVersion0) {
    // Version 0 (DO-260): ME[40-55] are all reserved; CC/OM have different semantics.
    // Verify that NICa, NACp, SIL, and GVA are NOT populated (remain at defaults).
    // Packet: all zeros except TC=31, ST=0 (airborne), version field = 000 (implied by 0x00 in byte 9).
    AircraftDictionary dictionary;
    DecodedModeSPacket tpacket = DecodedModeSPacket((char*)"8D123456F8000000000000000000");
    tpacket.is_valid = true;
    ASSERT_TRUE(dictionary.IngestDecodedModeSPacket(tpacket));
    ASSERT_EQ(dictionary.GetNumAircraft(), 1);
    auto& aircraft = std::get<ModeSAircraft>(dictionary.dict.begin()->second);

    EXPECT_EQ(aircraft.adsb_version, 0);
    // NICa should not be set — ME[43] is reserved in v0.
    EXPECT_FALSE(aircraft.NICBitIsValid(ADSBTypes::kNICBitA));
    // NACp should remain at default (unknown) — ME[44-47] reserved in v0.
    EXPECT_EQ(aircraft.navigation_accuracy_category_position,
              ADSBTypes::kEPUUnknownOrGreaterThanOrEqualTo10NauticalMiles);
    // SIL should remain at default (unknown) — ME[50-51] reserved in v0.
    EXPECT_EQ(aircraft.surveillance_integrity_level,
              ADSBTypes::kPOERCUnknownOrGreaterThan1em3PerFlightHour);
    // GVA should remain at default — ME[48-49] reserved in v0.
    EXPECT_EQ(aircraft.geometric_vertical_accuracy, ADSBTypes::kGVAUnknownOrGreaterThan150Meters);
}

TEST(AircraftDictionary, OperationStatusMessageVersion1) {
    // Version 1 (DO-260A): individual CC/OM flags; ME[48-49] = BAQ (different encoding from GVA).
    // Packet byte layout (ICAO=0x123456, airborne ST=0):
    //   Byte 5  = 0x30: ME[10]=1 (Not-TCAS in v1: TCAS not operational), ME[11]=1 (CDTI, same as 1090ES In)
    //   Byte 6  = 0x20: ME[18]=1 (not defined in v1, not UAT In)
    //   Byte 7  = 0x36: ME[26]=1 (TCAS RA), ME[27]=1 (IDENT), ME[29]=1 (SingleAnt), ME[30]=1 (SDA=2)
    //   Byte 8  = 0x00: OM lower (NACv not present in v1 airborne)
    //   Byte 9  = 0x37: ME[40-42]=001 (v1), ME[43]=1 (NICa), ME[44-47]=0111 (NACp=7)
    //   Byte 10 = 0x6A: ME[48-49]=01 (BAQ; skip), ME[50-51]=10 (SIL=2), ME[52]=1 (NICbaro), ME[54]=1 (SILs, NOT applied in v1)
    AircraftDictionary dictionary;
    DecodedModeSPacket tpacket = DecodedModeSPacket((char*)"8D123456F830203600376A000000");
    tpacket.is_valid = true;
    ASSERT_TRUE(dictionary.IngestDecodedModeSPacket(tpacket));
    ASSERT_EQ(dictionary.GetNumAircraft(), 1);
    auto& aircraft = std::get<ModeSAircraft>(dictionary.dict.begin()->second);

    EXPECT_EQ(aircraft.adsb_version, 1);
    // NICa set from ME[43].
    EXPECT_TRUE(aircraft.NICBitIsValid(ADSBTypes::kNICBitA));
    // NACp=7 from ME[44-47].
    EXPECT_EQ(aircraft.navigation_accuracy_category_position, ADSBTypes::kEPULessThan0p1NauticalMiles);
    // SIL=2 from ME[50-51]; SIL supplement NOT applied (v1 has no supplement), so result = 0b010.
    EXPECT_EQ(aircraft.surveillance_integrity_level,
              ADSBTypes::kPOERCLessThanOrEqualTo1em5PerFlightHour);
    // GVA must remain at default — ME[48-49] is BAQ in v1, not parsed as GVA.
    EXPECT_EQ(aircraft.geometric_vertical_accuracy, ADSBTypes::kGVAUnknownOrGreaterThan150Meters);
    // NACv must remain at default — not present in v1 airborne OM.
    EXPECT_EQ(aircraft.navigation_accuracy_category_velocity,
              ADSBTypes::kHVEUnknownOrGreaterThanOrEqualTo10MetersPerSecond);
    // NIC Baro set from ME[52].
    EXPECT_EQ(aircraft.navigation_integrity_category_baro,
              ADSBTypes::kBAIGillHamInputCrossCheckedOrNonGillhamSource);
    // Flags from CC/OM. The v1 CC bit ME[10] is "Not-TCAS" and maps inversely; v1 has no UAT In bit. DO-260C Table
    // N-20.
    EXPECT_TRUE(aircraft.HasBitFlag(ModeSAircraft::BitFlag::kBitFlagHas1090ESIn));
    EXPECT_TRUE(aircraft.HasBitFlag(ModeSAircraft::BitFlag::kBitFlagTCASRA));
    EXPECT_FALSE(aircraft.HasBitFlag(ModeSAircraft::BitFlag::kBitFlagTCASOperational));
    EXPECT_FALSE(aircraft.HasBitFlag(ModeSAircraft::BitFlag::kBitFlagHasUATIn));

    // Not-TCAS = 0: TCAS operational.
    tpacket = DecodedModeSPacket((char*)"8D123456F810203600376A000000");
    tpacket.is_valid = true;
    ASSERT_TRUE(dictionary.IngestDecodedModeSPacket(tpacket));
    EXPECT_TRUE(aircraft.HasBitFlag(ModeSAircraft::BitFlag::kBitFlagTCASOperational));
}

TEST(AircraftDictionary, OperationStatusSurfaceVersion1) {
    // The version 1 surface CC has no UAT In, NACv or NIC supplement C (DO-260C Table N-20).
    // Byte 6 = 0x50: ME[16-18]=010 (NACv=2 in v2+), ME[19]=1 (NIC_C in v2+). Byte 9: version 1 (0x20) / 2 (0x40).
    AircraftDictionary dictionary;
    ModeSAircraft* aircraft = dictionary.InsertAircraft<ModeSAircraft>(ModeSAircraft(0x123456u));
    ASSERT_TRUE(aircraft);
    DecodedModeSPacket tpacket = DecodedModeSPacket((char*)"8D123456F9005000002000000000");
    tpacket.is_valid = true;
    ASSERT_TRUE(dictionary.IngestDecodedModeSPacket(tpacket));
    EXPECT_EQ(aircraft->adsb_version, 1);
    EXPECT_EQ(aircraft->navigation_accuracy_category_velocity,
              ADSBTypes::kHVEUnknownOrGreaterThanOrEqualTo10MetersPerSecond);
    EXPECT_FALSE(aircraft->NICBitIsValid(ADSBTypes::kNICBitC));

    tpacket = DecodedModeSPacket((char*)"8D123456F9005000004000000000");
    tpacket.is_valid = true;
    ASSERT_TRUE(dictionary.IngestDecodedModeSPacket(tpacket));
    EXPECT_EQ(aircraft->adsb_version, 2);
    EXPECT_EQ(aircraft->navigation_accuracy_category_velocity, ADSBTypes::kHVELessThan3MetersPerSecond);
    EXPECT_TRUE(aircraft->NICBitIsValid(ADSBTypes::kNICBitC));
}

TEST(AircraftDictionary, OperationStatusMessageVersion2) {
    // Version 2 (DO-260B): GVA at ME[48-49]; SIL supplement at ME[54]. Airborne OM ME[32-39] are reserved.
    // Packet byte layout (ICAO=0x123456, airborne ST=0):
    //   Byte 5  = 0x30: ME[10]=1 (TCAS Op), ME[11]=1 (1090ES In)
    //   Byte 6  = 0x20: ME[18]=1 (UAT In)
    //   Byte 7  = 0x36: ME[26]=1 (TCAS RA), ME[27]=1 (IDENT), ME[29]=1 (SingleAnt), ME[30]=1 (SDA=2)
    //   Byte 8  = 0xC0: ME[32-34]=110 (reserved in the v2 airborne OM, must not be read as NACv)
    //   Byte 9  = 0x57: ME[40-42]=010 (v2), ME[43]=1 (NICa), ME[44-47]=0111 (NACp=7)
    //   Byte 10 = 0x6A: ME[48-49]=01 (GVA=1 = <=150m), ME[50-51]=10 (SIL=2), ME[52]=1 (NICbaro), ME[54]=1 (SILs=1)
    //   Combined SIL: (SILs<<2)|SIL = (1<<2)|2 = 6 = kPOERCLessThanOrEqualTo1em5PerSample
    AircraftDictionary dictionary;
    DecodedModeSPacket tpacket = DecodedModeSPacket((char*)"8D123456F8302036C0576A000000");
    tpacket.is_valid = true;
    ASSERT_TRUE(dictionary.IngestDecodedModeSPacket(tpacket));
    ASSERT_EQ(dictionary.GetNumAircraft(), 1);
    auto& aircraft = std::get<ModeSAircraft>(dictionary.dict.begin()->second);

    EXPECT_EQ(aircraft.adsb_version, 2);
    // NICa set from ME[43].
    EXPECT_TRUE(aircraft.NICBitIsValid(ADSBTypes::kNICBitA));
    // NACp=7 from ME[44-47].
    EXPECT_EQ(aircraft.navigation_accuracy_category_position, ADSBTypes::kEPULessThan0p1NauticalMiles);
    // GVA=1 from ME[48-49] (v2 only).
    EXPECT_EQ(aircraft.geometric_vertical_accuracy, ADSBTypes::GVALessThanOrEqualTo150Meters);
    // SIL 3-bit composite: (SILs<<2)|SIL = (1<<2)|2 = 6.
    EXPECT_EQ(aircraft.surveillance_integrity_level,
              ADSBTypes::kPOERCLessThanOrEqualTo1em5PerSample);
    // NACv is not carried by the airborne OM; it comes from the Airborne Velocity message. DO-260C Table N-26/N-27.
    EXPECT_EQ(aircraft.navigation_accuracy_category_velocity,
              ADSBTypes::kHVEUnknownOrGreaterThanOrEqualTo10MetersPerSecond);
    // NIC Baro set from ME[52].
    EXPECT_EQ(aircraft.navigation_integrity_category_baro,
              ADSBTypes::kBAIGillHamInputCrossCheckedOrNonGillhamSource);
}

TEST(AircraftDictionary, OperationStatusMessageVersion3) {
    // Version 3 (DO-260C): same as v2 except that airborne ME[52] (NICbaro in v1/v2) is reserved and ME[32-38] hold the
    // CA Coordination Capability Bits. DO-260C Figure 2-12, Table 2-55.
    // Same packet as the v2 test with the version number set to 3 (byte 9 = 0x77).
    AircraftDictionary dictionary;
    DecodedModeSPacket tpacket = DecodedModeSPacket((char*)"8D123456F8302036C0776A000000");
    tpacket.is_valid = true;
    ASSERT_TRUE(dictionary.IngestDecodedModeSPacket(tpacket));
    ASSERT_EQ(dictionary.GetNumAircraft(), 1);
    auto& aircraft = std::get<ModeSAircraft>(dictionary.dict.begin()->second);

    EXPECT_EQ(aircraft.adsb_version, 3);
    EXPECT_TRUE(aircraft.NICBitIsValid(ADSBTypes::kNICBitA));
    EXPECT_EQ(aircraft.navigation_accuracy_category_position, ADSBTypes::kEPULessThan0p1NauticalMiles);
    EXPECT_EQ(aircraft.geometric_vertical_accuracy, ADSBTypes::GVALessThanOrEqualTo150Meters);
    EXPECT_EQ(aircraft.surveillance_integrity_level, ADSBTypes::kPOERCLessThanOrEqualTo1em5PerSample);
    // ME[52] is reserved in v3: NICbaro keeps its default.
    EXPECT_EQ(aircraft.navigation_integrity_category_baro, ADSBTypes::kBAIGillhamInputNotCrossChecked);
    // CCCB bits are not NACv.
    EXPECT_EQ(aircraft.navigation_accuracy_category_velocity,
              ADSBTypes::kHVEUnknownOrGreaterThanOrEqualTo10MetersPerSecond);
}

TEST(AircraftDictionary, OperationStatusSurfaceGPSAntennaOffset) {
    // Surface Operational Status (TC=31, ST=1, v2). The GPS antenna offset is ME[33-40]: 3 lateral bits followed by 5
    // longitudinal bits. DO-260B 2.2.3.2.7.2.4.7.
    AircraftDictionary dictionary;
    ModeSAircraft* aircraft_ptr = dictionary.InsertAircraft<ModeSAircraft>(ModeSAircraft(0xABCDEFu));
    ASSERT_TRUE(aircraft_ptr);

    // ME[33-40] = 0b101'00011: 2m right of the roll axis, 6m aft of the nose.
    DecodedModeSPacket tpacket = DecodedModeSPacket((char*)"8DABCDEFF9000000A34000D5B48C");
    ASSERT_TRUE(tpacket.is_valid);
    EXPECT_TRUE(dictionary.IngestDecodedModeSPacket(tpacket));
    EXPECT_EQ(aircraft_ptr->gnss_antenna_offset_right_of_reference_point_m, 2);

    // ME[33-40] = 0b010'00000: 4m left of the roll axis, no longitudinal data.
    tpacket = DecodedModeSPacket((char*)"8DABCDEFF9000000404000E64899");
    ASSERT_TRUE(tpacket.is_valid);
    EXPECT_TRUE(dictionary.IngestDecodedModeSPacket(tpacket));
    EXPECT_EQ(aircraft_ptr->gnss_antenna_offset_right_of_reference_point_m, -4);
}

// One corrupt but CRC-valid position packet, decoded against two complementary packets, must not confirm itself.
TEST(AircraftDictionary, SingleCorruptCPRPacketCannotConfirmItself) {
    const uint32_t kEvenLat = 93000, kEvenLon = 51372, kOddLat = 74158, kOddLon = 50194;  // ~52.26N, 3.92E
    for (uint32_t corrupt_lat_delta : {3000u, 6000u, 12000u, 24000u}) {
        SCOPED_TRACE(corrupt_lat_delta);
        ModeSAircraft aircraft;
        set_time_since_boot_ms(100e3);
        uint32_t t = 100e3;
        // Establish a track.
        ASSERT_TRUE(aircraft.SetCPRLatLon(kEvenLat, kEvenLon, false, t += 500));
        ASSERT_TRUE(aircraft.SetCPRLatLon(kOddLat, kOddLon, true, t += 500));
        ASSERT_TRUE(aircraft.DecodeAirbornePosition());
        const float lat0 = AWBToDeg(aircraft.latitude_awb), lon0 = AWBToDeg(aircraft.longitude_awb);

        // Corrupted odd packet, decoded against the current even packet and then against the next even packet.
        ASSERT_TRUE(aircraft.SetCPRLatLon((kOddLat + corrupt_lat_delta) & 0x1FFFF, kOddLon, true, t += 500));
        bool first = aircraft.DecodeAirbornePosition();
        ASSERT_TRUE(aircraft.SetCPRLatLon(kEvenLat, kEvenLon, false, t += 500));
        bool second = aircraft.DecodeAirbornePosition();
        EXPECT_NEAR(AWBToDeg(aircraft.latitude_awb), lat0, 0.05) << "first=" << first << " second=" << second;
        EXPECT_NEAR(AWBToDeg(aircraft.longitude_awb), lon0, 0.05);
        EXPECT_GE(AWBToDeg(aircraft.latitude_awb), -90.0f);
        EXPECT_LE(AWBToDeg(aircraft.latitude_awb), 90.0f);

        // Good packets resume; the track continues from the real position.
        for (int i = 0; i < 4; i++) {
            ASSERT_TRUE(aircraft.SetCPRLatLon(kOddLat, kOddLon, true, t += 500));
            aircraft.DecodeAirbornePosition();
            ASSERT_TRUE(aircraft.SetCPRLatLon(kEvenLat, kEvenLon, false, t += 500));
            aircraft.DecodeAirbornePosition();
        }
        EXPECT_NEAR(AWBToDeg(aircraft.latitude_awb), lat0, 0.05);
        EXPECT_NEAR(AWBToDeg(aircraft.longitude_awb), lon0, 0.05);
        EXPECT_TRUE(aircraft.HasBitFlag(ModeSAircraft::BitFlag::kBitFlagPositionValid));
    }
}

// Ingests the even/odd pair from FilterCPRLocations, which decodes to 48.5977 N, 18.70521 E.
static ModeSAircraft* IngestPositionPair(AircraftDictionary& dictionary) {
    DecodedModeSPacket packet = DecodedModeSPacket((char*)"8D48922358C387D91DF354DCCCB8");  // even
    inc_time_since_boot_ms(1000);
    packet.raw.mlat_48mhz_64bit_counts = get_time_since_boot_ms() * 48'000;
    EXPECT_TRUE(dictionary.IngestDecodedModeSPacket(packet));
    packet = DecodedModeSPacket((char*)"8D48922358C38066020D8401D571");  // odd
    inc_time_since_boot_ms(1000);
    packet.raw.mlat_48mhz_64bit_counts = get_time_since_boot_ms() * 48'000;
    EXPECT_TRUE(dictionary.IngestDecodedModeSPacket(packet));
    return dictionary.GetAircraftPtr<ModeSAircraft>(Aircraft::ICAOToUID(packet.icao_address, Aircraft::kAircraftTypeModeS),
                                                    false);
}

TEST(AircraftDictionary, DistanceAndBearingFromReceiver) {
    AircraftDictionary dictionary;
    dictionary.SetReferencePosition(DegToAWB(48.0f), DegToAWB(18.0f));
    ModeSAircraft* aircraft = IngestPositionPair(dictionary);
    ASSERT_TRUE(aircraft);
    // WGS-84 geodesic from 48 N 18 E: 84585 m at 37.95 deg.
    EXPECT_NEAR(aircraft->distance_m, 84585, 30);
    EXPECT_NEAR(Bam16ToDeg(aircraft->bearing_bam16), 37.95f, 0.2f);

    // Distance filter: 0 is off, aircraft beyond the limit are left out.
    EXPECT_FALSE(aircraft->IsBeyondDistance(0));
    EXPECT_FALSE(aircraft->IsBeyondDistance(100000));
    EXPECT_TRUE(aircraft->IsBeyondDistance(50000));

    // The reference is the exact AWB of the given floats, as FLARM's ownship is.
    const AircraftDictionary::AircraftEntry& entry = dictionary.dict.begin()->second;
    EXPECT_TRUE(dictionary.DistanceReferenceIs(FloatDegToAWB(48.0f), FloatDegToAWB(18.0f)));
    EXPECT_FALSE(dictionary.DistanceReferenceIs(FloatDegToAWB(48.0005f), FloatDegToAWB(18.0f)));
    EXPECT_TRUE(dictionary.DistanceIsCurrent(entry));

    // Any move of the receiver makes the next Update() recompute every distance: 56 m north takes 56 cos(37.95 deg) =
    // 44 m off the distance to this aircraft.
    const uint32_t distance_before_m = aircraft->distance_m;
    dictionary.SetReferencePosition(DegToAWB(48.0005f), DegToAWB(18.0f));
    EXPECT_FALSE(dictionary.DistanceIsCurrent(entry));
    EXPECT_EQ(aircraft->distance_m, distance_before_m);  // Until Update().
    dictionary.Update(get_time_since_boot_ms());
    EXPECT_TRUE(dictionary.DistanceIsCurrent(entry));
    EXPECT_NEAR(static_cast<int32_t>(distance_before_m - aircraft->distance_m), 44, 1);

    // The same position again (a FIXED source, or a unit that got no new fix) recomputes nothing.
    const uint32_t distance_moved_m = aircraft->distance_m;
    aircraft->distance_m = 1;  // A recompute would overwrite it.
    dictionary.SetReferencePosition(DegToAWB(48.0005f), DegToAWB(18.0f));
    EXPECT_TRUE(dictionary.DistanceIsCurrent(entry));
    dictionary.Update(get_time_since_boot_ms());
    EXPECT_EQ(aircraft->distance_m, 1u);
    aircraft->distance_m = distance_moved_m;

    dictionary.SetReferencePosition(DegToAWB(48.5f), DegToAWB(18.6f));
    dictionary.Update(get_time_since_boot_ms());
    EXPECT_NEAR(aircraft->distance_m, 13356, 10);  // Geodesic: 13355.6 m at 35.52 deg.
    EXPECT_NEAR(Bam16ToDeg(aircraft->bearing_bam16), 35.52f, 0.2f);

    // Without a receiver position the distance is unknown and the filter keeps the aircraft.
    dictionary.ClearReferencePosition();
    dictionary.Update(get_time_since_boot_ms());
    EXPECT_EQ(aircraft->distance_m, Aircraft::kDistanceUnknown);
    EXPECT_FALSE(aircraft->IsBeyondDistance(1));
}

// AT+FILTER_DISTANCE_NM gates aircraft reports only. An aircraft 45.7 nm out with the filter at 35 nm is left out of
// the report UID snapshot (CSBee, MAVLink, GDL90, aircraft JSON), while its packets still make the same Raw and Beast
// frames, which take no filter at all.
TEST(AircraftDictionary, DistanceFilterGatesAircraftReportsNotRawPackets) {
    AircraftDictionary dictionary;
    dictionary.SetReferencePosition(DegToAWB(48.0f), DegToAWB(18.0f));
    ModeSAircraft* far = IngestPositionPair(dictionary);  // 84.6 km = 45.7 nm.
    ASSERT_TRUE(far);
    ModeSAircraft* near = dictionary.InsertAircraft<ModeSAircraft>(ModeSAircraft(0xBEE001));
    near->distance_m = 20000;
    ModeSAircraft* unknown = dictionary.InsertAircraft<ModeSAircraft>(ModeSAircraft(0xBEE002));  // No position.

    SettingsManager::Settings settings;
    settings.filter_distance_deci_nm = 350;
    uint32_t uids[10];
    for (bool enabled : {false, true}) {
        settings.filter_distance_enabled = enabled;
        uint16_t n = dictionary.GetReportUIDs(uids, 10, dictionary.GetReportFilter(settings));
        std::vector<uint32_t> reported(uids, uids + n);
        auto has = [&](const ModeSAircraft* a) {
            return std::find(reported.begin(), reported.end(), a->GetUID()) != reported.end();
        };
        EXPECT_TRUE(has(near));
        EXPECT_TRUE(has(unknown));  // Unknown distance: always kept.
        EXPECT_EQ(has(far), !enabled);
    }
    EXPECT_EQ(dictionary.GetReportUIDs(uids, 1, AircraftReportFilter()), 1u);  // Capacity respected.

    // The far aircraft's packet still encodes to the full Raw and Beast frames with the filter on.
    DecodedModeSPacket packet = DecodedModeSPacket((char*)"8D48922358C387D91DF354DCCCB8");
    ASSERT_TRUE(far->IsBeyondDistance(settings.FilterDistanceMeters()));
    char raw_frame[kRawModeSFrameMaxNumChars];
    EXPECT_GT(BuildRawModeSFrame(packet.raw, raw_frame), 0);
    EXPECT_NE(strstr(raw_frame, "8D48922358C387D91DF354DCCCB8"), nullptr);
    uint8_t beast_frame[BeastReporter::kModeSBeastFrameMaxLenBytes];
    EXPECT_GT(BeastReporter::BuildModeSBeastFrame(beast_frame, packet), 0);
}

// Report UIDs as a set of ICAO addresses, for the altitude filter tests below.
static std::vector<uint32_t> ReportedICAOs(const AircraftDictionary& dictionary, const AircraftReportFilter& filter) {
    uint32_t uids[kAircraftDictionaryMaxNumAircraft];
    uint16_t n = dictionary.GetReportUIDs(uids, kAircraftDictionaryMaxNumAircraft, filter);
    std::vector<uint32_t> icaos;
    for (uint16_t i = 0; i < n; i++) icaos.push_back(Aircraft::UIDToICAOAddress(uids[i]));
    std::sort(icaos.begin(), icaos.end());
    return icaos;
}

// Mode S aircraft with the given altitudes; INT32_MIN leaves that altitude unknown.
static ModeSAircraft* InsertAircraftAtAltitude(AircraftDictionary& dictionary, uint32_t icao, int32_t baro_ft,
                                               int32_t gnss_ft = INT32_MIN) {
    ModeSAircraft* a = dictionary.InsertAircraft<ModeSAircraft>(ModeSAircraft(icao));
    if (baro_ft != INT32_MIN) {
        a->baro_altitude_ft = baro_ft;
        a->WriteBitFlag(ModeSAircraft::kBitFlagBaroAltitudeValid, true);
    }
    if (gnss_ft != INT32_MIN) {
        a->gnss_altitude_ft = gnss_ft;
        a->WriteBitFlag(ModeSAircraft::kBitFlagGNSSAltitudeValid, true);
    }
    return a;
}

TEST(AltitudeFilter, ModeStrings) {
    struct {
        const char* str;
        uint8_t mode;
    } good[] = {{"OFF", kAltitudeFilterOff},          {"above", kAltitudeFilterAbove}, {"Below", kAltitudeFilterBelow},
                {"BETWEEN", kAltitudeFilterBetween}, {"near_rx", kAltitudeFilterNearRx}, {"Near_Rx", kAltitudeFilterNearRx}};
    for (const auto& g : good) {
        uint8_t mode = 0xFF;
        EXPECT_TRUE(ParseAltitudeFilterMode(g.str, strlen(g.str), mode)) << g.str;
        EXPECT_EQ(mode, g.mode) << g.str;
        EXPECT_STREQ(AltitudeFilterModeStr(mode), kAltitudeFilterModeStrs[g.mode]);
    }
    // Numbers, unknown words, prefixes and longer words are rejected and leave mode alone.
    for (const char* bad : {"0", "1", "3", "4", "", "RANGE", "NEAR", "NEAR RX", "ABOVEX", "ABOV", "OFF ", "\x7f"}) {
        uint8_t mode = kAltitudeFilterAbove;
        EXPECT_FALSE(ParseAltitudeFilterMode(bad, strlen(bad), mode)) << bad;
        EXPECT_EQ(mode, kAltitudeFilterAbove);
    }
    // Only the given length counts (AT arguments are string views, not terminated).
    uint8_t mode = 0;
    EXPECT_TRUE(ParseAltitudeFilterMode("BELOW,5000", 5, mode));
    EXPECT_EQ(mode, kAltitudeFilterBelow);
    EXPECT_STREQ(AltitudeFilterModeStr(kNumAltitudeFilterModes), "INVALID");
}

TEST(AltitudeFilter, Validation) {
    EXPECT_TRUE(AltitudeFilterIsValid(kAltitudeFilterOff, 0, 10000));
    EXPECT_TRUE(AltitudeFilterIsValid(kAltitudeFilterAbove, -2000, 100000));
    EXPECT_TRUE(AltitudeFilterIsValid(kAltitudeFilterBelow, 100000, -2000));  // b is unused.
    EXPECT_TRUE(AltitudeFilterIsValid(kAltitudeFilterBetween, 5000, 5000));
    EXPECT_TRUE(AltitudeFilterIsValid(kAltitudeFilterNearRx, 1, 0));
    EXPECT_FALSE(AltitudeFilterIsValid(kNumAltitudeFilterModes, 0, 0));
    EXPECT_FALSE(AltitudeFilterIsValid(kAltitudeFilterAbove, -2001, 0));
    EXPECT_FALSE(AltitudeFilterIsValid(kAltitudeFilterAbove, 100001, 0));
    EXPECT_FALSE(AltitudeFilterIsValid(kAltitudeFilterOff, 0, -2001));
    EXPECT_FALSE(AltitudeFilterIsValid(kAltitudeFilterBetween, 5001, 5000));
    EXPECT_FALSE(AltitudeFilterIsValid(kAltitudeFilterNearRx, 0, 0));
    EXPECT_FALSE(AltitudeFilterIsValid(kAltitudeFilterNearRx, -500, 0));

    // Invalid settings resolve to no filter.
    EXPECT_FALSE(AltitudeFilterBounds::Of(kAltitudeFilterBetween, 6000, 5000, false, 0).enabled);
    EXPECT_FALSE(AltitudeFilterBounds::Of(kAltitudeFilterOff, 0, 0, true, 0).enabled);
    AltitudeFilterBounds near = AltitudeFilterBounds::Of(kAltitudeFilterNearRx, 100000, 0, true, 100000);
    EXPECT_EQ(near.min_ft, 0);
    EXPECT_EQ(near.max_ft, 200000);
}

// Each AT+FILTER_ALTITUDE_FT mode on aircraft at known, barometric-only, GNSS-only and unknown altitudes. Bounds are
// inclusive; the barometric altitude wins over GNSS; aircraft with no altitude are kept.
TEST(AircraftDictionary, AltitudeFilterModes) {
    AircraftDictionary dictionary;
    InsertAircraftAtAltitude(dictionary, 0xBEE001, 1000);
    InsertAircraftAtAltitude(dictionary, 0xBEE002, 5000);
    InsertAircraftAtAltitude(dictionary, 0xBEE003, 30000);
    InsertAircraftAtAltitude(dictionary, 0xBEE004, INT32_MIN, 20000);  // GNSS only.
    InsertAircraftAtAltitude(dictionary, 0xBEE005, 3000, 40000);       // Barometric wins.
    InsertAircraftAtAltitude(dictionary, 0xBEE006, INT32_MIN);         // No altitude.
    InsertAircraftAtAltitude(dictionary, 0xBEE007, -1500);

    using V = std::vector<uint32_t>;
    const V all = {0xBEE001, 0xBEE002, 0xBEE003, 0xBEE004, 0xBEE005, 0xBEE006, 0xBEE007};
    EXPECT_EQ(ReportedICAOs(dictionary, AircraftReportFilter()), all);
    EXPECT_EQ(ReportedICAOs(dictionary, dictionary.GetReportFilter(0, kAltitudeFilterOff, 5000, 6000)), all);
    EXPECT_EQ(ReportedICAOs(dictionary, dictionary.GetReportFilter(0, kAltitudeFilterAbove, 5000, 0)),
              (V{0xBEE002, 0xBEE003, 0xBEE004, 0xBEE006}));
    EXPECT_EQ(ReportedICAOs(dictionary, dictionary.GetReportFilter(0, kAltitudeFilterBelow, 5000, 0)),
              (V{0xBEE001, 0xBEE002, 0xBEE005, 0xBEE006, 0xBEE007}));
    EXPECT_EQ(ReportedICAOs(dictionary, dictionary.GetReportFilter(0, kAltitudeFilterBelow, 0, 0)),
              (V{0xBEE006, 0xBEE007}));
    EXPECT_EQ(ReportedICAOs(dictionary, dictionary.GetReportFilter(0, kAltitudeFilterBetween, 1000, 5000)),
              (V{0xBEE001, 0xBEE002, 0xBEE005, 0xBEE006}));
    EXPECT_EQ(ReportedICAOs(dictionary, dictionary.GetReportFilter(0, kAltitudeFilterBetween, 20000, 20000)),
              (V{0xBEE004, 0xBEE006}));

    // Near receiver filters nothing until the receiver has a position and an altitude.
    const AircraftReportFilter near_filter = dictionary.GetReportFilter(0, kAltitudeFilterNearRx, 2000, 0);
    EXPECT_FALSE(near_filter.altitude.enabled);
    EXPECT_EQ(ReportedICAOs(dictionary, near_filter), all);
    dictionary.SetReferenceAltitudeFt(4000);
    EXPECT_EQ(ReportedICAOs(dictionary, dictionary.GetReportFilter(0, kAltitudeFilterNearRx, 2000, 0)), all);
    dictionary.SetReferencePosition(DegToAWB(48.0f), DegToAWB(18.0f));
    EXPECT_EQ(ReportedICAOs(dictionary, dictionary.GetReportFilter(0, kAltitudeFilterNearRx, 2000, 0)),
              (V{0xBEE002, 0xBEE005, 0xBEE006}));  // 2000 to 6000 ft.
    dictionary.SetReferenceAltitudeFt(0);
    EXPECT_EQ(ReportedICAOs(dictionary, dictionary.GetReportFilter(0, kAltitudeFilterNearRx, 1500, 0)),
              (V{0xBEE001, 0xBEE006, 0xBEE007}));  // -1500 to 1500 ft.
    dictionary.ClearReferenceAltitude();
    EXPECT_EQ(ReportedICAOs(dictionary, dictionary.GetReportFilter(0, kAltitudeFilterNearRx, 2000, 0)), all);
    dictionary.SetReferenceAltitudeFt(4000);
    dictionary.ClearReferencePosition();  // Clears the receiver altitude too.
    dictionary.SetReferencePosition(DegToAWB(48.0f), DegToAWB(18.0f));
    EXPECT_EQ(ReportedICAOs(dictionary, dictionary.GetReportFilter(0, kAltitudeFilterNearRx, 2000, 0)), all);
}

// UAT aircraft use the same barometric-then-GNSS rule; Remote ID aircraft only carry a GNSS altitude.
TEST(AircraftDictionary, AltitudeFilterOtherAircraftTypes) {
    AircraftDictionary dictionary;
    UATAircraft* uat_baro = dictionary.InsertAircraft<UATAircraft>(UATAircraft(0xBEE011));
    uat_baro->baro_altitude_ft = 2000;
    uat_baro->WriteBitFlag(UATAircraft::kBitFlagBaroAltitudeValid, true);
    UATAircraft* uat_gnss = dictionary.InsertAircraft<UATAircraft>(UATAircraft(0xBEE012));
    uat_gnss->gnss_altitude_ft = 9000;
    uat_gnss->WriteBitFlag(UATAircraft::kBitFlagGNSSAltitudeValid, true);
    RemoteIDAircraft* drone = dictionary.InsertAircraft<RemoteIDAircraft>(RemoteIDAircraft(0xBEE013));
    drone->gnss_altitude_ft = 400;
    drone->WriteBitFlag(RemoteIDAircraft::kBitFlagGNSSAltitudeValid, true);
    RemoteIDAircraft* drone_no_alt = dictionary.InsertAircraft<RemoteIDAircraft>(RemoteIDAircraft(0xBEE014));
    drone_no_alt->baro_altitude_ft = 50000;  // Not a Remote ID altitude: ignored.

    using V = std::vector<uint32_t>;
    EXPECT_EQ(ReportedICAOs(dictionary, dictionary.GetReportFilter(0, kAltitudeFilterBetween, 1000, 10000)),
              (V{0xBEE011, 0xBEE012, 0xBEE014}));
    EXPECT_EQ(ReportedICAOs(dictionary, dictionary.GetReportFilter(0, kAltitudeFilterBelow, 1000, 0)),
              (V{0xBEE013, 0xBEE014}));
}

// An aircraft is reported only if it passes both the distance and the altitude filter, and raw frames of filtered
// aircraft are unchanged.
TEST(AircraftDictionary, AltitudeAndDistanceFiltersCombine) {
    AircraftDictionary dictionary;
    dictionary.SetReferencePosition(DegToAWB(48.0f), DegToAWB(18.0f));
    ModeSAircraft* far = IngestPositionPair(dictionary);  // 45.7 nm out.
    ASSERT_TRUE(far);
    ASSERT_TRUE(far->HasBitFlag(ModeSAircraft::kBitFlagBaroAltitudeValid));
    const int32_t far_ft = far->baro_altitude_ft;
    ModeSAircraft* near_low = InsertAircraftAtAltitude(dictionary, 0xBEE001, far_ft - 10000);
    near_low->distance_m = 20000;
    ModeSAircraft* near_high = InsertAircraftAtAltitude(dictionary, 0xBEE002, far_ft);
    near_high->distance_m = 20000;

    SettingsManager::Settings settings;
    settings.filter_distance_deci_nm = 350;
    settings.filter_altitude_a_ft = far_ft - 1000;
    using V = std::vector<uint32_t>;
    const uint32_t far_icao = far->icao_address;
    V all = {0xBEE001, 0xBEE002, far_icao};
    std::sort(all.begin(), all.end());
    EXPECT_EQ(ReportedICAOs(dictionary, dictionary.GetReportFilter(settings)), all);  // Both off.
    settings.filter_distance_enabled = true;
    EXPECT_EQ(ReportedICAOs(dictionary, dictionary.GetReportFilter(settings)), (V{0xBEE001, 0xBEE002}));
    settings.filter_distance_enabled = false;
    settings.filter_altitude_mode = kAltitudeFilterAbove;
    V high = {0xBEE002, far_icao};
    std::sort(high.begin(), high.end());
    EXPECT_EQ(ReportedICAOs(dictionary, dictionary.GetReportFilter(settings)), high);
    settings.filter_distance_enabled = true;
    EXPECT_EQ(ReportedICAOs(dictionary, dictionary.GetReportFilter(settings)), (V{0xBEE002}));

    // The filtered aircraft's packets still encode to the full Raw and Beast frames.
    ASSERT_TRUE(dictionary.GetReportFilter(settings).Excludes(*far));
    ASSERT_TRUE(dictionary.GetReportFilter(settings).Excludes(*near_low));
    DecodedModeSPacket packet = DecodedModeSPacket((char*)"8D48922358C387D91DF354DCCCB8");
    char raw_frame[kRawModeSFrameMaxNumChars];
    EXPECT_GT(BuildRawModeSFrame(packet.raw, raw_frame), 0);
    EXPECT_NE(strstr(raw_frame, "8D48922358C387D91DF354DCCCB8"), nullptr);
    uint8_t beast_frame[BeastReporter::kModeSBeastFrameMaxLenBytes];
    EXPECT_GT(BeastReporter::BuildModeSBeastFrame(beast_frame, packet), 0);
}

// The receiver altitude for the near-receiver mode: GNSS for a GNSS fix, otherwise barometric unless that is 0.
TEST(AltitudeFilter, ReceiverAltitudeFromRxPosition) {
    SettingsManager::RxPosition rx;
    rx.gnss_altitude_ft = 1200;
    rx.baro_altitude_ft = 1100;
    rx.source = SettingsManager::RxPosition::kPositionSourceFixed;
    EXPECT_EQ(rx.FilterAltitudeFt(), 1100);
    rx.source = SettingsManager::RxPosition::kPositionSourceGNSS;
    EXPECT_EQ(rx.FilterAltitudeFt(), 1200);
    rx.source = SettingsManager::RxPosition::kPositionSourceLowestAircraft;
    rx.baro_altitude_ft = 0;
    EXPECT_EQ(rx.FilterAltitudeFt(), 1200);
}

TEST(AircraftDictionary, DistanceUnknownWithoutReceiverPosition) {
    AircraftDictionary dictionary;
    ModeSAircraft* aircraft = IngestPositionPair(dictionary);
    ASSERT_TRUE(aircraft);
    EXPECT_TRUE(aircraft->HasBitFlag(ModeSAircraft::kBitFlagPositionValid));
    EXPECT_EQ(aircraft->distance_m, Aircraft::kDistanceUnknown);

    // Once the receiver position arrives, the next Update() fills in the distance.
    dictionary.SetReferencePosition(DegToAWB(48.0f), DegToAWB(18.0f));
    dictionary.Update(get_time_since_boot_ms());
    EXPECT_NEAR(aircraft->distance_m, 84585, 30);
}

TEST(AircraftDictionary, DistanceFollowsMovesOnUpdate) {
    AircraftDictionary dictionary;
    dictionary.SetReferencePosition(DegToAWB(48.0f), DegToAWB(18.0f));
    auto ingest = [&](const char* hex) {
        DecodedModeSPacket packet = DecodedModeSPacket((char*)hex);
        inc_time_since_boot_ms(500);
        packet.raw.mlat_48mhz_64bit_counts = get_time_since_boot_ms() * 48'000;
        EXPECT_TRUE(dictionary.IngestDecodedModeSPacket(packet));
    };
    // 48.3 N 18.2 E: the first position gets its distance right away (geodesic 36527 m at 23.97 deg).
    ingest("8DBEE001589B803335F17E3806C1");
    ingest("8DBEE001589B87A9D1D79C757A00");
    ModeSAircraft* aircraft =
        dictionary.GetAircraftPtr<ModeSAircraft>(Aircraft::ICAOToUID(0xBEE001, Aircraft::kAircraftTypeModeS), false);
    ASSERT_TRUE(aircraft);
    EXPECT_NEAR(aircraft->distance_m, 36527, 15);
    EXPECT_NEAR(Bam16ToDeg(aircraft->bearing_bam16), 23.97f, 0.2f);

    // Moved to 48.4 N: the distance is refreshed by the next Update(), not per position message.
    for (int i = 0; i < 2; i++) {  // A pair mixing the old and new positions doesn't count; the next ones do.
        ingest("8DBEE001589B804445F17E39A3D0");
        ingest("8DBEE001589B87BA99D79C52EE84");
    }
    EXPECT_NEAR(AWBToDeg(aircraft->latitude_awb), 48.4f, 0.001f);
    EXPECT_NEAR(aircraft->distance_m, 36527, 15);
    dictionary.Update(get_time_since_boot_ms());
    EXPECT_NEAR(aircraft->distance_m, 46897, 15);  // Geodesic: 46897 m at 18.41 deg.
    EXPECT_NEAR(Bam16ToDeg(aircraft->bearing_bam16), 18.41f, 0.2f);
}

// Reports that say data is not available mark the last value invalid and keep it (issue #470). Frames are DF17 from
// bench address 0xBEE001: altitude 5000ft, vertical rate +640fpm, GNSS altitude 200ft above barometric.
class ValidityFlags : public ::testing::Test {
   protected:
    static constexpr const char* kNoPositionWithAltitude = "8DBEE001001F00000000007564DC";  // TC=0.
    static constexpr const char* kNoPositionNoAltitude = "8DBEE0010000000000000045AB65";    // TC=0.
    static constexpr const char* kPositionNoAltitude = "8DBEE001580000000000007E075F";      // TC=11.
    static constexpr const char* kPositionGNSSAltitude = "8DBEE001A01F800000000040BC82";    // TC=20, 5200ft.
    static constexpr const char* kVelocityBaroRate = "8DBEE00199086519302C005D7BEE";
    static constexpr const char* kVelocityGNSSRate = "8DBEE00199086519202C00803FFE";
    static constexpr const char* kVelocityNoRate = "8DBEE001990865193000002B65E7";
    static constexpr const char* kVelocityDifference = "8DBEE00199086519302C09A2FF8B";
    static constexpr const char* kVelocityDifferenceTooLarge = "8DBEE00199086519302C7FA079AE";

    // Returns false if the frame was kept from the aircraft dictionary.
    bool Ingest(const char* hex, uint8_t num_corrected_bits = 0) {
        DecodedModeSPacket packet(hex);
        EXPECT_TRUE(packet.is_valid);
        packet.num_corrected_bits = num_corrected_bits;
        dictionary.IngestDecodedModeSPacket(packet);
        if (aircraft == nullptr) {
            aircraft = dictionary.GetAircraftPtr<ModeSAircraft>(
                Aircraft::ICAOToUID(0xBEE001, Aircraft::kAircraftTypeModeS), false);
        }
        return packet.is_valid && !(packet.raw.flags & RawModeSPacket::kFlagSkipAircraftDictionary);
    }
    bool Has(ModeSAircraft::BitFlag flag) { return aircraft->HasBitFlag(flag); }

    AircraftDictionary dictionary;
    ModeSAircraft* aircraft = nullptr;
};

TEST_F(ValidityFlags, NoPositionMessageMarksPositionInvalid) {
    Ingest(kNoPositionWithAltitude);
    ASSERT_NE(aircraft, nullptr);
    aircraft->latitude_awb = 1234;
    aircraft->longitude_awb = 5678;
    aircraft->WriteBitFlag(ModeSAircraft::kBitFlagPositionValid, true);

    EXPECT_TRUE(Ingest(kNoPositionWithAltitude));
    EXPECT_FALSE(Has(ModeSAircraft::kBitFlagPositionValid));
    EXPECT_EQ(aircraft->latitude_awb, 1234u);  // The last position is kept.
    EXPECT_EQ(aircraft->longitude_awb, 5678u);
    EXPECT_TRUE(Has(ModeSAircraft::kBitFlagBaroAltitudeValid));
    EXPECT_EQ(aircraft->baro_altitude_ft, 5000);

    // A corrected frame can't be checked against the track, so it changes nothing.
    aircraft->WriteBitFlag(ModeSAircraft::kBitFlagPositionValid, true);
    EXPECT_FALSE(Ingest(kNoPositionNoAltitude, 1));
    EXPECT_TRUE(Has(ModeSAircraft::kBitFlagPositionValid));
    EXPECT_TRUE(Has(ModeSAircraft::kBitFlagBaroAltitudeValid));
}

TEST_F(ValidityFlags, VerticalRateNotAvailable) {
    Ingest(kVelocityBaroRate);
    ASSERT_NE(aircraft, nullptr);
    EXPECT_TRUE(Has(ModeSAircraft::kBitFlagBaroVerticalRateValid));
    EXPECT_EQ(aircraft->baro_vertical_rate_fpm, 640);

    Ingest(kVelocityNoRate);
    EXPECT_FALSE(Has(ModeSAircraft::kBitFlagBaroVerticalRateValid));
    EXPECT_FALSE(Has(ModeSAircraft::kBitFlagGNSSVerticalRateValid));
    EXPECT_EQ(aircraft->baro_vertical_rate_fpm, 640);
    EXPECT_TRUE(Has(ModeSAircraft::kBitFlagHorizontalSpeedValid));  // The rest of the message still applies.

    // A rate from the other source replaces the last one.
    Ingest(kVelocityBaroRate);
    Ingest(kVelocityGNSSRate);
    EXPECT_FALSE(Has(ModeSAircraft::kBitFlagBaroVerticalRateValid));
    EXPECT_TRUE(Has(ModeSAircraft::kBitFlagGNSSVerticalRateValid));
    EXPECT_EQ(aircraft->gnss_vertical_rate_fpm, 640);
}

TEST_F(ValidityFlags, AltitudeNotAvailable) {
    Ingest(kNoPositionWithAltitude);
    Ingest(kVelocityDifference);
    ASSERT_NE(aircraft, nullptr);
    EXPECT_TRUE(Has(ModeSAircraft::kBitFlagBaroAltitudeValid));
    EXPECT_TRUE(Has(ModeSAircraft::kBitFlagGNSSAltitudeValid));
    EXPECT_EQ(aircraft->gnss_altitude_ft, 5200);

    // The GNSS altitude was derived from the barometric altitude, so it goes with it.
    for (const char* no_altitude : {kNoPositionNoAltitude, kPositionNoAltitude}) {
        Ingest(kNoPositionWithAltitude);
        Ingest(kVelocityDifference);
        Ingest(no_altitude);
        EXPECT_FALSE(Has(ModeSAircraft::kBitFlagBaroAltitudeValid)) << no_altitude;
        EXPECT_FALSE(Has(ModeSAircraft::kBitFlagGNSSAltitudeValid)) << no_altitude;
        EXPECT_EQ(aircraft->baro_altitude_ft, 5000);
        EXPECT_EQ(aircraft->gnss_altitude_ft, 5200);
    }

    // A velocity message can't bring it back without a barometric altitude.
    Ingest(kVelocityDifference);
    EXPECT_FALSE(Has(ModeSAircraft::kBitFlagGNSSAltitudeValid));
}

TEST_F(ValidityFlags, DerivedGNSSAltitudeNeedsDifference) {
    for (const char* no_difference : {kVelocityBaroRate, kVelocityDifferenceTooLarge}) {
        Ingest(kNoPositionWithAltitude);
        Ingest(kVelocityDifference);
        ASSERT_NE(aircraft, nullptr);
        EXPECT_TRUE(Has(ModeSAircraft::kBitFlagGNSSAltitudeValid));
        Ingest(no_difference);
        EXPECT_FALSE(Has(ModeSAircraft::kBitFlagGNSSAltitudeValid)) << no_difference;
        EXPECT_EQ(aircraft->gnss_altitude_ft, 5200);
        EXPECT_TRUE(Has(ModeSAircraft::kBitFlagBaroAltitudeValid));
    }

    // A GNSS altitude from a position message doesn't depend on the difference.
    Ingest(kPositionGNSSAltitude);
    Ingest(kVelocityBaroRate);
    EXPECT_TRUE(Has(ModeSAircraft::kBitFlagGNSSAltitudeValid));
    EXPECT_EQ(aircraft->gnss_altitude_ft, 5200);
}

TEST_F(ValidityFlags, CorrectedVelocityFrameKeepsFlags) {
    Ingest(kNoPositionWithAltitude);
    Ingest(kVelocityDifference);
    ASSERT_NE(aircraft, nullptr);

    // Speed and direction fit the track, but a wrong fix could read as "not available".
    EXPECT_FALSE(Ingest(kVelocityNoRate, 1));
    EXPECT_TRUE(Has(ModeSAircraft::kBitFlagBaroVerticalRateValid));
    EXPECT_TRUE(Has(ModeSAircraft::kBitFlagGNSSAltitudeValid));
    EXPECT_TRUE(Ingest(kVelocityDifference, 1));  // Takes nothing away: applied.

    EXPECT_TRUE(Ingest(kVelocityNoRate));  // Passed the parity check as received.
    EXPECT_FALSE(Has(ModeSAircraft::kBitFlagBaroVerticalRateValid));
    EXPECT_FALSE(Has(ModeSAircraft::kBitFlagGNSSAltitudeValid));
}

TEST(AircraftDictionaryMetrics, TakeRP2040CountsKeepsLocalDecodesAndTakesRP2040OnlyCounts) {
    AircraftDictionary::Metrics local, rp2040;
    local.valid_squitter_frames = 7;  // Decoded here: kept.
    local.num_remote_id_aircraft = 3;
    local.demods_1090_by_source[0] = 2;
    rp2040.demods_1090 = 50;
    rp2040.demods_1090_by_source[0] = 20;
    rp2040.raw_squitter_frames = 10;
    rp2040.raw_extended_squitter_frames = 30;
    rp2040.raw_uat_adsb_frames = 4;
    rp2040.valid_uat_uplink_frames = 1;
    rp2040.raw_adsl_frames = 6;
    rp2040.valid_adsl_frames = 5;
    rp2040.corrected_frames[0] = 9;
    rp2040.valid_squitter_frames = 99;  // Not taken.
    local.TakeRP2040Counts(rp2040);
    EXPECT_EQ(local.demods_1090, 50u);
    EXPECT_EQ(local.demods_1090_by_source[0], 22);
    EXPECT_EQ(local.raw_squitter_frames, 10u);
    EXPECT_EQ(local.raw_extended_squitter_frames, 30u);
    EXPECT_EQ(local.raw_uat_adsb_frames, 4);
    EXPECT_EQ(local.valid_uat_uplink_frames, 1);
    EXPECT_EQ(local.raw_adsl_frames, 6);
    EXPECT_EQ(local.valid_adsl_frames, 5);
    EXPECT_EQ(local.corrected_frames[0], 9);
    EXPECT_EQ(local.valid_squitter_frames, 7u);
    EXPECT_EQ(local.num_remote_id_aircraft, 3);
}
