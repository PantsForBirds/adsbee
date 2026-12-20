#include "aircraft_dictionary.hh"
#include "awb_test_utils.hh"
#include "aircraftjson_utils.hh"
#include "gtest/gtest.h"

#include <string>
#include <string_view>
#include <vector>

// Returns the JSON value (as a string) for the given key in a single-line JSON object, or an empty
// string if the key is not present.  Handles string values ("key":"val") and numeric values
// ("key":123).
static std::string GetJSONValue(std::string_view json, const char* key) {
    std::string search = std::string("\"") + key + "\":";
    size_t pos = json.find(search);
    if (pos == std::string_view::npos) return "";
    pos += search.size();
    if (pos >= json.size()) return "";

    if (json[pos] == '"') {
        // String value: find closing quote.
        size_t start = pos + 1;
        size_t end = json.find('"', start);
        if (end == std::string_view::npos) return "";
        return std::string(json.substr(start, end - start));
    } else {
        // Numeric value: find next comma, } or \n.
        size_t start = pos;
        size_t end = json.find_first_of(",}\n", start);
        if (end == std::string_view::npos) end = json.size();
        return std::string(json.substr(start, end - start));
    }
}

static bool HasJSONKey(std::string_view json, const char* key) {
    std::string search = std::string("\"") + key + "\":";
    return json.find(search) != std::string_view::npos;
}

// ─── Mode S ────────────────────────────────────────────────────────────────

TEST(AircraftJSON, ModeSAircraftAllFields) {
    char buf[kAircraftJSONMessageStrMaxLen];

    ModeSAircraft ac;
    ac.icao_address = 0xABCDEF;
    strcpy(ac.callsign, "UAL123");
    ac.squawk = 1234;
    ac.emitter_category = ADSBTypes::kEmitterCategoryMedium2;  // 3 → "A3"
    ac.latitude_awb = DegToAWB(37.12345f);
    ac.longitude_awb = DegToAWB(-122.54321f);
    ac.baro_altitude_ft = 35000;
    ac.gnss_altitude_ft = 35200;
    ac.speed_kts = 450;
    ac.direction_deg = 270.5f;
    ac.baro_vertical_rate_fpm = -64;
    ac.gnss_vertical_rate_fpm = -128;
    ac.navigation_integrity_category = static_cast<ADSBTypes::NICRadiusOfContainment>(8);
    ac.navigation_integrity_category_baro = static_cast<ADSBTypes::NICBarometricAltitudeIntegrity>(1);
    ac.navigation_accuracy_category_position = static_cast<ADSBTypes::NACEstimatedPositionUncertainty>(9);
    ac.navigation_accuracy_category_velocity = static_cast<ADSBTypes::NACHorizontalVelocityError>(2);
    ac.surveillance_integrity_level =
        static_cast<ADSBTypes::SILProbabilityOfExceedingNICRadiusOfContainmnent>(3);
    ac.geometric_vertical_accuracy = static_cast<ADSBTypes::GVA>(2);
    ac.system_design_assurance = static_cast<ADSBTypes::SystemDesignAssurance>(2);
    ac.adsb_version = 2;
    ac.last_message_signal_strength_dbm = -75;
    ac.WriteBitFlag(ModeSAircraft::kBitFlagSignalStrengthValid, true);
    ac.num_frames_received = 15;

    // Set validity flags.
    ac.WriteBitFlag(ModeSAircraft::kBitFlagPositionValid, true);
    ac.WriteBitFlag(ModeSAircraft::kBitFlagBaroAltitudeValid, true);
    ac.WriteBitFlag(ModeSAircraft::kBitFlagGNSSAltitudeValid, true);
    ac.WriteBitFlag(ModeSAircraft::kBitFlagHorizontalSpeedValid, true);
    ac.WriteBitFlag(ModeSAircraft::kBitFlagDirectionValid, true);
    ac.WriteBitFlag(ModeSAircraft::kBitFlagBaroVerticalRateValid, true);
    ac.WriteBitFlag(ModeSAircraft::kBitFlagGNSSVerticalRateValid, true);

    int16_t len = WriteAircraftJSONModeSAircraftStr(buf, ac);
    ASSERT_GT(len, 0);

    std::string_view json(buf, len);
    printf("ModeSAircraftAllFields: %.*s", len, buf);

    EXPECT_EQ(GetJSONValue(json, "hex"), "abcdef");
    EXPECT_EQ(GetJSONValue(json, "type"), "adsb_icao");
    EXPECT_EQ(GetJSONValue(json, "flight"), "UAL123");
    EXPECT_EQ(GetJSONValue(json, "squawk"), "1234");
    EXPECT_EQ(GetJSONValue(json, "category"), "A3");
    EXPECT_EQ(GetJSONValue(json, "alt_baro"), "35000");
    EXPECT_EQ(GetJSONValue(json, "alt_geom"), "35200");
    EXPECT_EQ(GetJSONValue(json, "gs"), "450");
    EXPECT_EQ(GetJSONValue(json, "track"), "270.5");
    EXPECT_EQ(GetJSONValue(json, "baro_rate"), "-64");
    EXPECT_EQ(GetJSONValue(json, "geom_rate"), "-128");
    EXPECT_EQ(GetJSONValue(json, "nic"), "8");
    EXPECT_EQ(GetJSONValue(json, "nic_baro"), "1");
    EXPECT_EQ(GetJSONValue(json, "nac_p"), "9");
    EXPECT_EQ(GetJSONValue(json, "nac_v"), "2");
    EXPECT_EQ(GetJSONValue(json, "sil"), "3");
    EXPECT_EQ(GetJSONValue(json, "gva"), "2");
    EXPECT_EQ(GetJSONValue(json, "sda"), "2");
    EXPECT_EQ(GetJSONValue(json, "version"), "2");
    EXPECT_EQ(GetJSONValue(json, "rssi"), "-75");
    EXPECT_EQ(GetJSONValue(json, "messages"), "15");

    // alert and spi absent when flags not set.
    EXPECT_FALSE(HasJSONKey(json, "alert"));
    EXPECT_FALSE(HasJSONKey(json, "spi"));

    // Ends with newline.
    EXPECT_EQ(buf[len - 1], '\n');
}

TEST(AircraftJSON, ModeSAircraftPartialFields) {
    char buf[kAircraftJSONMessageStrMaxLen];

    // Default-constructed: no flags set, default callsign "?", squawk not received.
    ModeSAircraft ac;
    ac.icao_address = 0x123456;
    ac.last_message_signal_strength_dbm = -80;
    ac.WriteBitFlag(ModeSAircraft::kBitFlagSignalStrengthValid, true);

    int16_t len = WriteAircraftJSONModeSAircraftStr(buf, ac);
    ASSERT_GT(len, 0);

    std::string_view json(buf, len);
    printf("ModeSAircraftPartialFields: %.*s", len, buf);

    EXPECT_EQ(GetJSONValue(json, "hex"), "123456");
    EXPECT_EQ(GetJSONValue(json, "type"), "mode_s");  // No extended squitter yet.

    // Optional fields absent when flags not set.
    EXPECT_FALSE(HasJSONKey(json, "flight"));
    EXPECT_FALSE(HasJSONKey(json, "squawk"));
    EXPECT_FALSE(HasJSONKey(json, "lat"));
    EXPECT_FALSE(HasJSONKey(json, "lon"));
    EXPECT_FALSE(HasJSONKey(json, "alt_baro"));
    EXPECT_FALSE(HasJSONKey(json, "alt_geom"));
    EXPECT_FALSE(HasJSONKey(json, "gs"));
    EXPECT_FALSE(HasJSONKey(json, "track"));
    EXPECT_FALSE(HasJSONKey(json, "baro_rate"));
    EXPECT_FALSE(HasJSONKey(json, "geom_rate"));
    EXPECT_FALSE(HasJSONKey(json, "alert"));
    EXPECT_FALSE(HasJSONKey(json, "spi"));

    // Always-present fields are still there.
    EXPECT_TRUE(HasJSONKey(json, "nic"));
    EXPECT_TRUE(HasJSONKey(json, "rssi"));
    EXPECT_TRUE(HasJSONKey(json, "messages"));
}

TEST(AircraftJSON, ModeSAircraftSignalStrength) {
    char buf[kAircraftJSONMessageStrMaxLen];
    ModeSAircraft ac;
    ac.icao_address = 0x123456;
    RawModeSPacket raw;
    auto json = [&]() {
        int16_t len = WriteAircraftJSONModeSAircraftStr(buf, ac);
        return std::string(buf, len > 0 ? len : 0);
    };

    // No reading yet: no rssi key.
    raw.sigs_dbm = INT16_MIN;
    ac.RecordSignalStrength(raw);
    EXPECT_FALSE(HasJSONKey(json(), "rssi"));
    EXPECT_FALSE(HasJSONKey(json(), "rssi_sat"));

    raw.sigs_dbm = -70;
    ac.RecordSignalStrength(raw);
    EXPECT_EQ(GetJSONValue(json(), "rssi"), "-70");
    EXPECT_FALSE(HasJSONKey(json(), "rssi_sat"));

    // A saturated reading is marked; a packet without a reading keeps it.
    raw.sigs_dbm = -53;
    raw.flags = RawModeSPacket::kFlagSigsSaturated;
    ac.RecordSignalStrength(raw);
    raw.sigs_dbm = INT16_MIN;
    raw.flags = 0;
    ac.RecordSignalStrength(raw);
    EXPECT_EQ(GetJSONValue(json(), "rssi"), "-53");
    EXPECT_EQ(GetJSONValue(json(), "rssi_sat"), "true");

    raw.sigs_dbm = -60;
    ac.RecordSignalStrength(raw);
    EXPECT_EQ(GetJSONValue(json(), "rssi"), "-60");
    EXPECT_FALSE(HasJSONKey(json(), "rssi_sat"));
}

TEST(AircraftJSON, ModeSAircraftAddressTypes) {
    char buf[kAircraftJSONMessageStrMaxLen];
    const struct {
        ModeSAircraft::AddressType type;
        const char* hex;
        const char* type_str;
    } kCases[] = {
        {ModeSAircraft::kAddressTypeADSBICAO, "111111", "adsb_icao"},
        {ModeSAircraft::kAddressTypeADSBICAONonTransponder, "111111", "adsb_icao_nt"},
        {ModeSAircraft::kAddressTypeADSRICAO, "111111", "adsr_icao"},
        {ModeSAircraft::kAddressTypeTISBICAO, "111111", "tisb_icao"},
        {ModeSAircraft::kAddressTypeModeS, "111111", "mode_s"},
        {ModeSAircraft::kAddressTypeADSBOther, "~111111", "adsb_other"},
        {ModeSAircraft::kAddressTypeADSROther, "~111111", "adsr_other"},
        {ModeSAircraft::kAddressTypeTISBTrackFile, "~111111", "tisb_trackfile"},
        {ModeSAircraft::kAddressTypeTISBOther, "~111111", "tisb_other"},
    };
    for (const auto& c : kCases) {
        // Without a position the last extended squitter's type is reported, with one the position's.
        ModeSAircraft ac(Aircraft::UIDToICAOAddress(ModeSAircraft::AddressToUID(0x111111, c.type)));
        ac.last_address_type = c.type;
        WriteAircraftJSONModeSAircraftStr(buf, ac);
        EXPECT_EQ(GetJSONValue(std::string_view(buf), "hex"), c.hex);
        EXPECT_EQ(GetJSONValue(std::string_view(buf), "type"), c.type_str);

        ModeSAircraft positioned(0x111111);
        positioned.position_address_type = c.type;
        positioned.WriteBitFlag(ModeSAircraft::kBitFlagPositionValid, true);
        WriteAircraftJSONModeSAircraftStr(buf, positioned);
        EXPECT_EQ(GetJSONValue(std::string_view(buf), "type"), c.type_str);
    }
}

TEST(AircraftJSON, ModeSAircraftHeadingFields) {
    char buf[kAircraftJSONMessageStrMaxLen];
    ModeSAircraft ac;
    ac.icao_address = 0x222222;
    ac.direction_deg = 180.0f;
    ac.WriteBitFlag(ModeSAircraft::kBitFlagDirectionValid, true);

    // Track (default: not a heading)
    WriteAircraftJSONModeSAircraftStr(buf, ac);
    EXPECT_TRUE(HasJSONKey(std::string_view(buf), "track"));
    EXPECT_FALSE(HasJSONKey(std::string_view(buf), "mag_heading"));
    EXPECT_FALSE(HasJSONKey(std::string_view(buf), "true_heading"));

    // Magnetic heading
    ac.WriteBitFlag(ModeSAircraft::kBitFlagDirectionIsHeading, true);
    ac.WriteBitFlag(ModeSAircraft::kBitFlagHeadingUsesMagneticNorth, true);
    WriteAircraftJSONModeSAircraftStr(buf, ac);
    EXPECT_FALSE(HasJSONKey(std::string_view(buf), "track"));
    EXPECT_TRUE(HasJSONKey(std::string_view(buf), "mag_heading"));
    EXPECT_FALSE(HasJSONKey(std::string_view(buf), "true_heading"));

    // True heading
    ac.WriteBitFlag(ModeSAircraft::kBitFlagHeadingUsesMagneticNorth, false);
    WriteAircraftJSONModeSAircraftStr(buf, ac);
    EXPECT_FALSE(HasJSONKey(std::string_view(buf), "track"));
    EXPECT_FALSE(HasJSONKey(std::string_view(buf), "mag_heading"));
    EXPECT_TRUE(HasJSONKey(std::string_view(buf), "true_heading"));
}

TEST(AircraftJSON, ModeSAircraftAlertSpi) {
    char buf[kAircraftJSONMessageStrMaxLen];
    ModeSAircraft ac;
    ac.icao_address = 0x333333;
    ac.WriteBitFlag(ModeSAircraft::kBitFlagAlert, true);
    ac.WriteBitFlag(ModeSAircraft::kBitFlagIdent, true);

    WriteAircraftJSONModeSAircraftStr(buf, ac);
    std::string_view json(buf);
    EXPECT_EQ(GetJSONValue(json, "alert"), "1");
    EXPECT_EQ(GetJSONValue(json, "spi"), "1");
}

// ─── UAT ───────────────────────────────────────────────────────────────────

TEST(AircraftJSON, UATAircraftAllFields) {
    char buf[kAircraftJSONMessageStrMaxLen];

    UATAircraft ac;
    // Use kADSBTargetWithICAO24BitAddress (AQ=0) so no '~' prefix, no upper bits set.
    ac.icao_address = 0xABCDEF;
    strcpy(ac.callsign, "AAL456");
    ac.squawk = 7654;
    ac.emitter_category = ADSBTypes::kEmitterCategoryGliderSailplane;  // 9 → "B1"
    ac.latitude_awb = DegToAWB(40.0f);
    ac.longitude_awb = DegToAWB(-75.0f);
    ac.baro_altitude_ft = 10000;
    ac.gnss_altitude_ft = 10200;
    ac.speed_kts = 200;
    ac.direction_deg = 90.0f;
    ac.baro_vertical_rate_fpm = 500;
    ac.gnss_vertical_rate_fpm = 480;
    ac.navigation_integrity_category = static_cast<ADSBTypes::NICRadiusOfContainment>(7);
    ac.navigation_integrity_category_baro = static_cast<ADSBTypes::NICBarometricAltitudeIntegrity>(1);
    ac.navigation_accuracy_category_position = static_cast<ADSBTypes::NACEstimatedPositionUncertainty>(8);
    ac.navigation_accuracy_category_velocity = static_cast<ADSBTypes::NACHorizontalVelocityError>(1);
    ac.surveillance_integrity_level =
        static_cast<ADSBTypes::SILProbabilityOfExceedingNICRadiusOfContainmnent>(2);
    ac.geometric_vertical_accuracy = static_cast<ADSBTypes::GVA>(1);
    ac.system_design_assurance = static_cast<ADSBTypes::SystemDesignAssurance>(1);
    ac.uat_version = 0;
    ac.last_message_signal_strength_dbm = -60;
    ac.num_frames_received = 7;
    ac.emergency_priority_status = UATAircraft::kEmergencyStatusMinimumFuel;

    ac.WriteBitFlag(UATAircraft::kBitFlagPositionValid, true);
    ac.WriteBitFlag(UATAircraft::kBitFlagBaroAltitudeValid, true);
    ac.WriteBitFlag(UATAircraft::kBitFlagGNSSAltitudeValid, true);
    ac.WriteBitFlag(UATAircraft::kBitFlagHorizontalSpeedValid, true);
    ac.WriteBitFlag(UATAircraft::kBitFlagDirectionValid, true);
    ac.WriteBitFlag(UATAircraft::kBitFlagBaroVerticalRateValid, true);
    ac.WriteBitFlag(UATAircraft::kBitFlagGNSSVerticalRateValid, true);

    int16_t len = WriteAircraftJSONUATAircraftStr(buf, ac);
    ASSERT_GT(len, 0);

    std::string_view json(buf, len);
    printf("UATAircraftAllFields: %.*s", len, buf);

    EXPECT_EQ(GetJSONValue(json, "hex"), "abcdef");
    EXPECT_EQ(GetJSONValue(json, "type"), "adsb_icao");
    EXPECT_EQ(GetJSONValue(json, "flight"), "AAL456");
    EXPECT_EQ(GetJSONValue(json, "squawk"), "7654");
    EXPECT_EQ(GetJSONValue(json, "category"), "B1");
    EXPECT_EQ(GetJSONValue(json, "alt_baro"), "10000");
    EXPECT_EQ(GetJSONValue(json, "alt_geom"), "10200");
    EXPECT_EQ(GetJSONValue(json, "gs"), "200");
    EXPECT_EQ(GetJSONValue(json, "track"), "90.0");
    EXPECT_EQ(GetJSONValue(json, "baro_rate"), "500");
    EXPECT_EQ(GetJSONValue(json, "geom_rate"), "480");
    EXPECT_EQ(GetJSONValue(json, "nic"), "7");
    EXPECT_EQ(GetJSONValue(json, "nic_baro"), "1");
    EXPECT_EQ(GetJSONValue(json, "nac_p"), "8");
    EXPECT_EQ(GetJSONValue(json, "nac_v"), "1");
    EXPECT_EQ(GetJSONValue(json, "sil"), "2");
    EXPECT_EQ(GetJSONValue(json, "gva"), "1");
    EXPECT_EQ(GetJSONValue(json, "sda"), "1");
    EXPECT_EQ(GetJSONValue(json, "version"), "0");
    EXPECT_EQ(GetJSONValue(json, "rssi"), "-60");
    EXPECT_EQ(GetJSONValue(json, "messages"), "7");
    EXPECT_EQ(GetJSONValue(json, "emergency"), "minfuel");

    EXPECT_EQ(buf[len - 1], '\n');
}

TEST(AircraftJSON, UATAircraftNonICAOHexPrefix) {
    char buf[kAircraftJSONMessageStrMaxLen];
    UATAircraft ac;

    // Self-assigned temporary address → '~' prefix.
    ac.icao_address =
        0x112233 | ((UATAircraft::kADSBTargetWithSelfAssignedTemporaryAddress << Aircraft::kAddressQualifierBitShift) &
                    Aircraft::kAddressQualifierMask);
    WriteAircraftJSONUATAircraftStr(buf, ac);
    std::string hex = GetJSONValue(std::string_view(buf), "hex");
    EXPECT_EQ(hex[0], '~');
    EXPECT_EQ(hex.substr(1), "112233");
    EXPECT_EQ(GetJSONValue(std::string_view(buf), "type"), "adsb_other");

    // TIS-B track file identifier → '~' prefix.
    ac.icao_address =
        0x445566 | ((UATAircraft::kTISBTargetWithTrackFileIdentifier << Aircraft::kAddressQualifierBitShift) &
                    Aircraft::kAddressQualifierMask);
    WriteAircraftJSONUATAircraftStr(buf, ac);
    hex = GetJSONValue(std::string_view(buf), "hex");
    EXPECT_EQ(hex[0], '~');
    EXPECT_EQ(hex.substr(1), "445566");
    EXPECT_EQ(GetJSONValue(std::string_view(buf), "type"), "tisb_trackfile");

    // TIS-B with ICAO address → no '~'.
    ac.icao_address =
        0x778899 | ((UATAircraft::kTISBTargetWithICAO24BitAddress << Aircraft::kAddressQualifierBitShift) &
                    Aircraft::kAddressQualifierMask);
    WriteAircraftJSONUATAircraftStr(buf, ac);
    hex = GetJSONValue(std::string_view(buf), "hex");
    EXPECT_NE(hex[0], '~');
    EXPECT_EQ(hex, "778899");
    EXPECT_EQ(GetJSONValue(std::string_view(buf), "type"), "tisb_icao");
}

TEST(AircraftJSON, UATAircraftNoEmergencyField) {
    char buf[kAircraftJSONMessageStrMaxLen];
    UATAircraft ac;
    ac.icao_address = 0xAAAAAA;
    // Default emergency_priority_status is kEmergencyPriorityStatusNone.
    WriteAircraftJSONUATAircraftStr(buf, ac);
    EXPECT_FALSE(HasJSONKey(std::string_view(buf), "emergency"));
}

TEST(AircraftJSON, UATAircraftVersionOmittedWhenUnset) {
    char buf[kAircraftJSONMessageStrMaxLen];
    UATAircraft ac;
    ac.icao_address = 0xBBBBBB;
    ac.uat_version = -1;  // Unset.
    WriteAircraftJSONUATAircraftStr(buf, ac);
    EXPECT_FALSE(HasJSONKey(std::string_view(buf), "version"));

    ac.uat_version = 0;
    WriteAircraftJSONUATAircraftStr(buf, ac);
    EXPECT_TRUE(HasJSONKey(std::string_view(buf), "version"));
    EXPECT_EQ(GetJSONValue(std::string_view(buf), "version"), "0");
}

// ─── EmitterCategory string conversion ─────────────────────────────────────

TEST(AircraftJSON, EmitterCategoryStrings) {
    char cat[4];

    // A0 — no category info
    EXPECT_TRUE(EmitterCategoryToStr(cat, sizeof(cat), ADSBTypes::kEmitterCategoryNoCategoryInfo));
    EXPECT_STREQ(cat, "A0");

    // A3 — medium2
    EXPECT_TRUE(EmitterCategoryToStr(cat, sizeof(cat), ADSBTypes::kEmitterCategoryMedium2));
    EXPECT_STREQ(cat, "A3");

    // A7 — rotorcraft
    EXPECT_TRUE(EmitterCategoryToStr(cat, sizeof(cat), ADSBTypes::kEmitterCategoryRotorcraft));
    EXPECT_STREQ(cat, "A7");

    // B1 — glider/sailplane (enum value 9)
    EXPECT_TRUE(EmitterCategoryToStr(cat, sizeof(cat), ADSBTypes::kEmitterCategoryGliderSailplane));
    EXPECT_STREQ(cat, "B1");

    // B6 — UAV (enum value 14)
    EXPECT_TRUE(EmitterCategoryToStr(cat, sizeof(cat), ADSBTypes::kEmitterCategoryUnmannedAerialVehicle));
    EXPECT_STREQ(cat, "B6");

    // C1 — surface emergency vehicle (enum value 17)
    EXPECT_TRUE(EmitterCategoryToStr(cat, sizeof(cat), ADSBTypes::kEmitterCategorySurfaceEmergencyVehicle));
    EXPECT_STREQ(cat, "C1");

    // C3 — point obstacle (enum value 19)
    EXPECT_TRUE(EmitterCategoryToStr(cat, sizeof(cat), ADSBTypes::kEmitterCategoryPointObstacle));
    EXPECT_STREQ(cat, "C3");

    // Invalid → returns false.
    EXPECT_FALSE(EmitterCategoryToStr(cat, sizeof(cat), ADSBTypes::kEmitterCategoryInvalid));
}

// ─── Squawk formatting ─────────────────────────────────────────────────────

// Squawks are stored as the decimal value of their octal digits, so codes with leading zeros must be zero-padded
// back to four characters (readsb / tar1090 expect exactly four digits).
TEST(AircraftJSON, SquawkLeadingZeros) {
    char buf[kAircraftJSONMessageStrMaxLen];

    ModeSAircraft mode_s;
    mode_s.icao_address = 0x444444;
    mode_s.squawk = 400;
    WriteAircraftJSONModeSAircraftStr(buf, mode_s);
    EXPECT_EQ(GetJSONValue(buf, "squawk"), "0400");
    mode_s.squawk = 356;
    WriteAircraftJSONModeSAircraftStr(buf, mode_s);
    EXPECT_EQ(GetJSONValue(buf, "squawk"), "0356");
    mode_s.squawk = 0;
    WriteAircraftJSONModeSAircraftStr(buf, mode_s);
    EXPECT_EQ(GetJSONValue(buf, "squawk"), "0000");

    UATAircraft uat;
    uat.icao_address = 0x555555;
    uat.squawk = 400;
    WriteAircraftJSONUATAircraftStr(buf, uat);
    EXPECT_EQ(GetJSONValue(buf, "squawk"), "0400");
    uat.squawk = 7700;  // Printed as decimal digits, not octal ("7024" before the squawk rework).
    WriteAircraftJSONUATAircraftStr(buf, uat);
    EXPECT_EQ(GetJSONValue(buf, "squawk"), "7700");
}

// "messages" follows readsb: it is a running total for the aircraft that keeps counting across 1 s metrics intervals.
TEST(AircraftJSON, MessagesIsCumulativeAcrossMetricsIntervals) {
    char buf[kAircraftJSONMessageStrMaxLen];

    ModeSAircraft mode_s_ac(0xabcdef);
    for (int i = 0; i < 3; i++) mode_s_ac.IncrementNumFramesReceived(false);
    for (int i = 0; i < 4; i++) mode_s_ac.IncrementNumFramesReceived(true);
    mode_s_ac.UpdateMetrics();
    mode_s_ac.IncrementNumFramesReceived(true);
    mode_s_ac.UpdateMetrics();  // Last interval only saw 1 frame.
    int16_t len = WriteAircraftJSONModeSAircraftStr(buf, mode_s_ac);
    ASSERT_GT(len, 0);
    EXPECT_EQ(GetJSONValue(std::string_view(buf, len), "messages"), "8");
    mode_s_ac.UpdateMetrics();  // Nothing received in this interval.
    len = WriteAircraftJSONModeSAircraftStr(buf, mode_s_ac);
    EXPECT_EQ(GetJSONValue(std::string_view(buf, len), "messages"), "8");

    UATAircraft uat_ac(0x123456);
    for (int i = 0; i < 5; i++) uat_ac.IncrementNumFramesReceived();
    uat_ac.UpdateMetrics();
    uat_ac.UpdateMetrics();
    len = WriteAircraftJSONUATAircraftStr(buf, uat_ac);
    ASSERT_GT(len, 0);
    EXPECT_EQ(GetJSONValue(std::string_view(buf, len), "messages"), "5");
}

// DO-282B address qualifier 6 is an ADS-R target with a non-ICAO address, not a direct "adsb_icao".
TEST(AircraftJSON, UATAircraftADSRNonICAOAddress) {
    char buf[kAircraftJSONMessageStrMaxLen];
    UATAircraft ac;
    ac.icao_address =
        0x778899 | ((UATAircraft::kADSRTargetWithNonICAOAddress << Aircraft::kAddressQualifierBitShift) &
                    Aircraft::kAddressQualifierMask);
    WriteAircraftJSONUATAircraftStr(buf, ac);
    EXPECT_EQ(GetJSONValue(std::string_view(buf), "hex"), "~778899");
    EXPECT_EQ(GetJSONValue(std::string_view(buf), "type"), "adsr_other");
}

// An address can have direct and rebroadcast (TIS-B/ADS-R) entries. Only one is reported per address, so clients
// keyed by hex don't flip between them.
class PreferredReportForAddress : public ::testing::Test {
   protected:
    static constexpr uint32_t kICAO = 0xA41090;
    static constexpr uint32_t kNowMs = 1000000;

    ModeSAircraft* AddModeS(bool position_valid, uint32_t position_age_ms,
                            ModeSAircraft::AddressType type = ModeSAircraft::kAddressTypeADSBICAO) {
        ModeSAircraft* ac = dictionary.InsertAircraft<ModeSAircraft>(ModeSAircraft(kICAO));
        ac->WriteBitFlag(ModeSAircraft::BitFlag::kBitFlagPositionValid, position_valid);
        ac->position_address_type = type;
        ac->last_position_update_ms = kNowMs - position_age_ms;
        return ac;
    }
    UATAircraft* AddUAT(UATAircraft::AddressQualifier aq, bool position_valid, uint32_t position_age_ms) {
        UATAircraft* ac = dictionary.InsertAircraft<UATAircraft>(
            UATAircraft(kICAO | (static_cast<uint32_t>(aq) << Aircraft::kAddressQualifierBitShift)));
        ac->WriteBitFlag(UATAircraft::BitFlag::kBitFlagPositionValid, position_valid);
        ac->last_position_update_ms = kNowMs - position_age_ms;
        return ac;
    }
    bool Preferred(uint32_t uid) { return dictionary.IsPreferredReportForAddress(uid, kNowMs); }

    AircraftDictionary dictionary;
};

TEST_F(PreferredReportForAddress, DirectADSBBeatsFreshTISB) {
    ModeSAircraft* mode_s = AddModeS(true, 1000);
    UATAircraft* tisb = AddUAT(UATAircraft::kTISBTargetWithICAO24BitAddress, true, 500);
    EXPECT_TRUE(Preferred(mode_s->GetUID()));
    EXPECT_FALSE(Preferred(tisb->GetUID()));
}

TEST_F(PreferredReportForAddress, ADSLWithTheSameICAOAddressDefersToFreshADSB) {
    ADSLAircraft* adsl = dictionary.InsertAircraft<ADSLAircraft>(
        ADSLAircraft(kICAO | (DecodedADSLPacket::kAddressMappingICAO << Aircraft::kAddressQualifierBitShift)));
    adsl->WriteBitFlag(ADSLAircraft::kBitFlagPositionValid, true);
    adsl->last_position_update_ms = kNowMs - 500;
    EXPECT_TRUE(Preferred(adsl->GetUID()));
    ModeSAircraft* mode_s = AddModeS(true, 1000);
    EXPECT_TRUE(Preferred(mode_s->GetUID()));
    EXPECT_FALSE(Preferred(adsl->GetUID()));
    // A stale ADS-B position gives way to ADS-L.
    mode_s->last_position_update_ms = kNowMs - AircraftDictionary::kPreferredReportPositionFreshMs - 1;
    EXPECT_TRUE(Preferred(adsl->GetUID()));
    // A FLARM address with the same 24 bits is another sender.
    ADSLAircraft* flarm = dictionary.InsertAircraft<ADSLAircraft>(
        ADSLAircraft(kICAO | (DecodedADSLPacket::kAddressMappingFLARM << Aircraft::kAddressQualifierBitShift)));
    EXPECT_TRUE(Preferred(flarm->GetUID()));
    EXPECT_TRUE(AircraftDictionary::IsOwnship(adsl->GetUID(), kICAO));
    EXPECT_FALSE(AircraftDictionary::IsOwnship(flarm->GetUID(), kICAO));
}

TEST_F(PreferredReportForAddress, FreshTISBBeatsStaleDirectPosition) {
    // Other Mode S replies can keep a direct entry alive with a frozen position.
    ModeSAircraft* mode_s = AddModeS(true, AircraftDictionary::kPreferredReportPositionFreshMs + 1);
    UATAircraft* tisb = AddUAT(UATAircraft::kTISBTargetWithICAO24BitAddress, true, 4000);
    EXPECT_FALSE(Preferred(mode_s->GetUID()));
    EXPECT_TRUE(Preferred(tisb->GetUID()));
}

TEST_F(PreferredReportForAddress, TISBBeatsDirectWithoutPosition) {
    ModeSAircraft* mode_s = AddModeS(false, 0);  // Only DF4/DF5/DF11 so far.
    UATAircraft* tisb = AddUAT(UATAircraft::kTISBTargetWithICAO24BitAddress, true, 4000);
    EXPECT_FALSE(Preferred(mode_s->GetUID()));
    EXPECT_TRUE(Preferred(tisb->GetUID()));
}

TEST_F(PreferredReportForAddress, NewestPositionWinsWhenNothingIsFresh) {
    // Neither position is fresh: the newer TIS-B position wins over a 72 s old direct one.
    ModeSAircraft* mode_s = AddModeS(true, 72000);
    UATAircraft* tisb = AddUAT(UATAircraft::kTISBTargetWithICAO24BitAddress, true, 16000);
    EXPECT_FALSE(Preferred(mode_s->GetUID()));
    EXPECT_TRUE(Preferred(tisb->GetUID()));

    tisb->last_position_update_ms = kNowMs - 80000;  // Now the direct position is the newer one.
    EXPECT_TRUE(Preferred(mode_s->GetUID()));
    EXPECT_FALSE(Preferred(tisb->GetUID()));
}

TEST_F(PreferredReportForAddress, DirectWinsWhenNoEntryHasAPosition) {
    ModeSAircraft* mode_s = AddModeS(false, 0);
    UATAircraft* tisb = AddUAT(UATAircraft::kTISBTargetWithICAO24BitAddress, false, 0);
    EXPECT_TRUE(Preferred(mode_s->GetUID()));
    EXPECT_FALSE(Preferred(tisb->GetUID()));
}

TEST_F(PreferredReportForAddress, UATDirectBeatsDF18Rebroadcast) {
    ModeSAircraft* df18 = AddModeS(true, 500, ModeSAircraft::kAddressTypeADSRICAO);
    UATAircraft* uat = AddUAT(UATAircraft::kADSBTargetWithICAO24BitAddress, true, 900);
    EXPECT_FALSE(Preferred(df18->GetUID()));
    EXPECT_TRUE(Preferred(uat->GetUID()));
}

TEST_F(PreferredReportForAddress, DF18NonTransponderIsDirect) {
    ModeSAircraft* df18 = AddModeS(true, 900, ModeSAircraft::kAddressTypeADSBICAONonTransponder);
    UATAircraft* tisb = AddUAT(UATAircraft::kTISBTargetWithICAO24BitAddress, true, 100);
    EXPECT_TRUE(Preferred(df18->GetUID()));
    EXPECT_FALSE(Preferred(tisb->GetUID()));
}

TEST_F(PreferredReportForAddress, DF18TISBRanksWithUATTISB) {
    ModeSAircraft* df18 = AddModeS(true, 900, ModeSAircraft::kAddressTypeTISBICAO);
    UATAircraft* tisb = AddUAT(UATAircraft::kTISBTargetWithICAO24BitAddress, true, 100);
    EXPECT_FALSE(Preferred(df18->GetUID()));  // Same rank: the newer position wins.
    EXPECT_TRUE(Preferred(tisb->GetUID()));
}

TEST_F(PreferredReportForAddress, LoneAndNonICAOEntriesAreAlwaysReported) {
    UATAircraft* tisb = AddUAT(UATAircraft::kTISBTargetWithICAO24BitAddress, false, 0);
    EXPECT_TRUE(Preferred(tisb->GetUID()));  // Only entry for its address.
    UATAircraft* track_file = AddUAT(UATAircraft::kTISBTargetWithTrackFileIdentifier, true, 0);
    ModeSAircraft* mode_s = AddModeS(true, 0);
    EXPECT_TRUE(Preferred(track_file->GetUID()));  // Track file IDs aren't ICAO addresses.
    EXPECT_TRUE(Preferred(mode_s->GetUID()));
    EXPECT_FALSE(Preferred(tisb->GetUID()));
}

// "link" names the source link (both report direct targets as "adsb_icao"); "seen_pos" is the position's age.
TEST(AircraftJSON, LinkAndSeenPos) {
    char buf[kAircraftJSONMessageStrMaxLen];
    ModeSAircraft mode_s(0xA41090);
    mode_s.WriteBitFlag(ModeSAircraft::kBitFlagPositionValid, true);
    mode_s.last_position_update_ms = 100000;
    ASSERT_GT(WriteAircraftJSONModeSAircraftStr(buf, mode_s, 283456), 0);
    EXPECT_EQ(GetJSONValue(std::string_view(buf), "link"), "1090");
    EXPECT_EQ(GetJSONValue(std::string_view(buf), "seen_pos"), "183.4");

    ASSERT_GT(WriteAircraftJSONModeSAircraftStr(buf, mode_s), 0);  // No timestamp: no seen_pos.
    EXPECT_EQ(GetJSONValue(std::string_view(buf), "seen_pos"), "");

    UATAircraft uat(0xA41090 | (UATAircraft::kTISBTargetWithICAO24BitAddress << Aircraft::kAddressQualifierBitShift));
    uat.WriteBitFlag(UATAircraft::kBitFlagPositionValid, true);
    uat.last_position_update_ms = 280000;
    ASSERT_GT(WriteAircraftJSONUATAircraftStr(buf, uat, 283456), 0);
    EXPECT_EQ(GetJSONValue(std::string_view(buf), "type"), "tisb_icao");
    EXPECT_EQ(GetJSONValue(std::string_view(buf), "link"), "uat");
    EXPECT_EQ(GetJSONValue(std::string_view(buf), "seen_pos"), "3.4");

    uat.WriteBitFlag(UATAircraft::kBitFlagPositionValid, false);  // No position: no seen_pos.
    ASSERT_GT(WriteAircraftJSONUATAircraftStr(buf, uat, 283456), 0);
    EXPECT_EQ(GetJSONValue(std::string_view(buf), "seen_pos"), "");
}

// Writes a whole Live Map report the way the ESP32 does, one array per call.
static std::vector<std::string> WriteLiveMapReport(const AircraftDictionary& dictionary, uint32_t timestamp_ms,
                                                   char buf[], uint16_t buf_len) {
    uint32_t uids[kAircraftDictionaryMaxNumAircraft];
    uint16_t num_uids = ListAircraftJSONLiveMapUIDs(dictionary, timestamp_ms, uids, kAircraftDictionaryMaxNumAircraft);
    std::vector<std::string> arrays;
    uint16_t next = 0;
    while (uint16_t len = WriteAircraftJSONLiveMapArray(dictionary, timestamp_ms, uids, num_uids, next, buf, buf_len)) {
        arrays.emplace_back(buf, len);
    }
    return arrays;
}

// The Live Map (/aircraft) gets one record per ICAO address, the preferred source, in whole-object JSON arrays.
TEST_F(PreferredReportForAddress, LiveMapArraysHaveOneRecordPerAddress) {
    AddModeS(true, 1000);                                              // a41090 direct 1090ES: preferred.
    AddUAT(UATAircraft::kTISBTargetWithICAO24BitAddress, true, 500);  // a41090 TIS-B: suppressed.
    UATAircraft* other = dictionary.InsertAircraft<UATAircraft>(
        UATAircraft(0xA00001 | (UATAircraft::kTISBTargetWithICAO24BitAddress << Aircraft::kAddressQualifierBitShift)));
    other->WriteBitFlag(UATAircraft::BitFlag::kBitFlagPositionValid, true);  // TIS-B only: reported as TIS-B.
    other->last_position_update_ms = kNowMs - 20000;

    char buf[4000];
    std::vector<std::string> arrays = WriteLiveMapReport(dictionary, kNowMs, buf, sizeof(buf));
    ASSERT_EQ(arrays.size(), 1u);
    const std::string& a = arrays[0];
    EXPECT_EQ(a.front(), '[');
    EXPECT_EQ(a.back(), ']');
    auto count = [&](std::string_view needle) {
        size_t n = 0;
        for (size_t pos = a.find(needle); pos != std::string::npos; pos = a.find(needle, pos + 1)) n++;
        return n;
    };
    EXPECT_EQ(count("\"hex\":\"a41090\""), 1u);
    EXPECT_EQ(count("\"hex\":\"a00001\""), 1u);
    EXPECT_EQ(count("\"type\":\"adsb_icao\",\"link\":\"1090\""), 1u);  // a41090 from its own ADS-B.
    EXPECT_EQ(count("\"type\":\"tisb_icao\",\"link\":\"uat\""), 1u);   // a00001 from TIS-B.
    EXPECT_EQ(count("\"seen_pos\":20.0"), 1u);
}

// Arrays split between whole objects and never exceed the buffer.
TEST_F(PreferredReportForAddress, LiveMapArraysSplitAtObjectBoundaries) {
    for (uint32_t i = 0; i < 40; i++) {
        ModeSAircraft* ac = dictionary.InsertAircraft<ModeSAircraft>(ModeSAircraft(0xB00000 + i));
        ac->WriteBitFlag(ModeSAircraft::BitFlag::kBitFlagPositionValid, true);
        ac->last_position_update_ms = kNowMs;
    }
    char buf[1000];
    std::vector<std::string> arrays = WriteLiveMapReport(dictionary, kNowMs, buf, sizeof(buf));
    EXPECT_GT(arrays.size(), 1u);
    size_t records = 0;
    for (const std::string& a : arrays) {
        EXPECT_LE(a.size(), sizeof(buf));
        EXPECT_EQ(a.front(), '[');
        EXPECT_EQ(a.back(), ']');
        for (size_t pos = a.find("\"hex\""); pos != std::string::npos; pos = a.find("\"hex\"", pos + 1)) records++;
    }
    EXPECT_EQ(records, 40u);
}

TEST(AircraftJSON, DistanceAndBearingFromReceiver) {
    char buf[kAircraftJSONMessageStrMaxLen];
    ModeSAircraft mode_s(0xA41090);
    mode_s.WriteBitFlag(ModeSAircraft::kBitFlagPositionValid, true);
    ASSERT_GT(WriteAircraftJSONModeSAircraftStr(buf, mode_s), 0);
    EXPECT_EQ(GetJSONValue(std::string_view(buf), "r_dst"), "");  // Unknown distance: left out.
    EXPECT_EQ(GetJSONValue(std::string_view(buf), "r_dir"), "");

    mode_s.distance_m = 84585;      // 45.672 nm.
    mode_s.bearing_bam16 = 0xFFFF;  // 359.995 deg rounds to 0.0.
    ASSERT_GT(WriteAircraftJSONModeSAircraftStr(buf, mode_s), 0);
    EXPECT_EQ(GetJSONValue(std::string_view(buf), "r_dst"), "45.672");
    EXPECT_EQ(GetJSONValue(std::string_view(buf), "r_dir"), "0.0");

    UATAircraft uat(0xA41090);
    uat.WriteBitFlag(UATAircraft::kBitFlagPositionValid, true);
    uat.distance_m = 926;           // 0.5 nm.
    uat.bearing_bam16 = 0x4000;     // 90 deg.
    ASSERT_GT(WriteAircraftJSONUATAircraftStr(buf, uat), 0);
    EXPECT_EQ(GetJSONValue(std::string_view(buf), "r_dst"), "0.500");
    EXPECT_EQ(GetJSONValue(std::string_view(buf), "r_dir"), "90.0");
}

// The Live Map list leaves out aircraft beyond the distance filter and keeps those at an unknown distance.
TEST_F(PreferredReportForAddress, LiveMapListAppliesDistanceFilter) {
    ModeSAircraft* near = dictionary.InsertAircraft<ModeSAircraft>(ModeSAircraft(0xB00001));
    near->distance_m = 10000;
    ModeSAircraft* far = dictionary.InsertAircraft<ModeSAircraft>(ModeSAircraft(0xB00002));
    far->distance_m = 90000;
    dictionary.InsertAircraft<ModeSAircraft>(ModeSAircraft(0xB00003));  // Unknown distance.

    for (uint32_t filter_distance_m : {0u, 50000u}) {
        uint32_t uids[kAircraftDictionaryMaxNumAircraft];
        AircraftReportFilter filter;
        filter.max_distance_m = filter_distance_m;
        uint16_t num_uids = ListAircraftJSONLiveMapUIDs(dictionary, kNowMs, uids, kAircraftDictionaryMaxNumAircraft, filter);
        std::string all;
        char buf[4000];
        uint16_t next = 0, len;
        while ((len = WriteAircraftJSONLiveMapArray(dictionary, kNowMs, uids, num_uids, next, buf, sizeof(buf))) > 0) {
            all.append(buf, len);
        }
        EXPECT_NE(all.find("\"hex\":\"b00001\""), std::string::npos);
        EXPECT_EQ(all.find("\"hex\":\"b00002\"") != std::string::npos, filter_distance_m == 0);
        EXPECT_NE(all.find("\"hex\":\"b00003\""), std::string::npos);
    }
}

// The Live Map list applies the altitude filter too and keeps aircraft with no altitude.
TEST_F(PreferredReportForAddress, LiveMapListAppliesAltitudeFilter) {
    ModeSAircraft* low = dictionary.InsertAircraft<ModeSAircraft>(ModeSAircraft(0xB00001));
    low->baro_altitude_ft = 2000;
    low->WriteBitFlag(ModeSAircraft::kBitFlagBaroAltitudeValid, true);
    ModeSAircraft* high = dictionary.InsertAircraft<ModeSAircraft>(ModeSAircraft(0xB00002));
    high->gnss_altitude_ft = 35000;
    high->WriteBitFlag(ModeSAircraft::kBitFlagGNSSAltitudeValid, true);
    dictionary.InsertAircraft<ModeSAircraft>(ModeSAircraft(0xB00003));  // Unknown altitude.

    for (uint8_t mode : {kAltitudeFilterOff, kAltitudeFilterBelow}) {
        uint32_t uids[kAircraftDictionaryMaxNumAircraft];
        uint16_t num_uids = ListAircraftJSONLiveMapUIDs(dictionary, kNowMs, uids, kAircraftDictionaryMaxNumAircraft,
                                                        dictionary.GetReportFilter(0, mode, 10000, 0));
        std::string all;
        char buf[4000];
        uint16_t next = 0, len;
        while ((len = WriteAircraftJSONLiveMapArray(dictionary, kNowMs, uids, num_uids, next, buf, sizeof(buf))) > 0) {
            all.append(buf, len);
        }
        EXPECT_NE(all.find("\"hex\":\"b00001\""), std::string::npos);
        EXPECT_EQ(all.find("\"hex\":\"b00002\"") != std::string::npos, mode == kAltitudeFilterOff);
        EXPECT_NE(all.find("\"hex\":\"b00003\""), std::string::npos);
    }
}

// A report written over several calls skips aircraft removed since it started and sends the rest once each.
TEST_F(PreferredReportForAddress, LiveMapReportSkipsRemovedAircraft) {
    for (uint32_t i = 0; i < 40; i++) {
        ModeSAircraft* ac = dictionary.InsertAircraft<ModeSAircraft>(ModeSAircraft(0xB00000 + i));
        ac->WriteBitFlag(ModeSAircraft::BitFlag::kBitFlagPositionValid, true);
        ac->last_position_update_ms = kNowMs;
    }
    uint32_t uids[kAircraftDictionaryMaxNumAircraft];
    uint16_t num_uids = ListAircraftJSONLiveMapUIDs(dictionary, kNowMs, uids, kAircraftDictionaryMaxNumAircraft);
    ASSERT_EQ(num_uids, 40u);
    char buf[1000];
    uint16_t next = 0;
    std::string report;
    uint16_t len = WriteAircraftJSONLiveMapArray(dictionary, kNowMs, uids, num_uids, next, buf, sizeof(buf));
    ASSERT_GT(len, 0u);
    report.append(buf, len);
    ASSERT_LT(next, num_uids);
    uint32_t removed_uid = uids[num_uids - 1];
    ASSERT_TRUE(dictionary.RemoveAircraft(removed_uid));
    while ((len = WriteAircraftJSONLiveMapArray(dictionary, kNowMs, uids, num_uids, next, buf, sizeof(buf))) > 0) {
        EXPECT_LE(len, sizeof(buf));
        report.append(buf, len);
    }
    EXPECT_EQ(next, num_uids);
    size_t records = 0;
    for (size_t pos = report.find("\"hex\""); pos != std::string::npos; pos = report.find("\"hex\"", pos + 1)) {
        records++;
    }
    EXPECT_EQ(records, 39u);
    char removed_hex[16];
    snprintf(removed_hex, sizeof(removed_hex), "\"%06x\"", Aircraft::UIDToICAOAddress(removed_uid));
    EXPECT_EQ(report.find(removed_hex), std::string::npos);
}

// The list stops at its capacity.
TEST_F(PreferredReportForAddress, LiveMapUIDListCapped) {
    for (uint32_t i = 0; i < 10; i++) {
        dictionary.InsertAircraft<ModeSAircraft>(ModeSAircraft(0xB00000 + i));
    }
    uint32_t uids[4];
    EXPECT_EQ(ListAircraftJSONLiveMapUIDs(dictionary, kNowMs, uids, 4), 4u);
}

TEST(AircraftJSON, RemoteIDTextFieldsStayValidJSON) {
    RemoteIDAircraft aircraft(0xBEE042);
    aircraft.WriteBitFlag(RemoteIDAircraft::kBitFlagBasicIDValid, true);
    aircraft.WriteBitFlag(RemoteIDAircraft::kBitFlagOperatorIDValid, true);
    strcpy(aircraft.uas_id, "AB\"C\\D\x01");
    strcpy(aircraft.operator_id, "OP\"1");
    char buf[kAircraftJSONMessageStrMaxLen];
    ASSERT_GT(WriteAircraftJSONRemoteIDAircraftStr(buf, aircraft), 0);
    std::string json(buf);
    EXPECT_NE(json.find("\"flight\":\"AB_C_D_\""), std::string::npos) << json;
    EXPECT_NE(json.find("\"rid_uas_id\":\"AB_C_D_\""), std::string::npos) << json;
    EXPECT_NE(json.find("\"rid_operator_id\":\"OP_1\""), std::string::npos) << json;
}
