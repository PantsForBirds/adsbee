#include <cstring>
#include <string>
#include <vector>

#include "aircraft_dictionary.hh"
#include "awb_test_utils.hh"
#include "csbee_utils.hh"
#include "gtest/gtest.h"

std::string_view GetNextToken(std::string_view* message_in = nullptr, char delimiter = ',') {
    static uint16_t token_start;
    static std::string_view* message;
    if (message_in != nullptr) {
        message = message_in;
        token_start = 0;
    }
    std::string_view token = message->substr(token_start, message->find(delimiter, token_start) - token_start);
    token_start += token.length() + 1;
    return token;
}

TEST(CSBeeUtils, ModeSAircraftToCSBeeString) {
    char message[kCSBeeMessageStrMaxLen];

    ModeSAircraft aircraft;
    aircraft.flags = UINT32_MAX;  // Set allll the flags.
    aircraft.last_message_timestamp_ms = 1000;
    aircraft.last_message_signal_strength_dbm = -75;
    aircraft.last_message_signal_quality_db = 2;
    aircraft.metrics.valid_squitter_frames = 1;
    aircraft.metrics.valid_extended_squitter_frames = 3;
    aircraft.transponder_capability = ModeSADSBPacket::Capability::kCALevel2PlusTransponderOnSurfaceCanSetCA7;
    aircraft.icao_address = 0x12345E;
    strcpy(aircraft.callsign, "ABCDEFG");
    aircraft.squawk = 1234;
    aircraft.emitter_category = ADSBTypes::kEmitterCategoryGliderSailplane;
    aircraft.baro_altitude_ft = 1000;
    aircraft.gnss_altitude_ft = 997;
    aircraft.altitude_source = ADSBTypes::kAltitudeSourceBaro;
    aircraft.latitude_awb = DegToAWB(-120.654321);
    aircraft.longitude_awb = DegToAWB(-80.123456);
    aircraft.direction_deg = 300.5678;
    aircraft.speed_kts = 123.45;
    aircraft.speed_source = ADSBTypes::kSpeedSourceAirspeedTrue;
    aircraft.baro_vertical_rate_fpm = -200;
    aircraft.gnss_vertical_rate_fpm = -205;
    aircraft.navigation_integrity_category = static_cast<ADSBTypes::NICRadiusOfContainment>(0b1011);
    aircraft.navigation_integrity_category_baro = static_cast<ADSBTypes::NICBarometricAltitudeIntegrity>(0b1);
    aircraft.navigation_accuracy_category_velocity = static_cast<ADSBTypes::NACHorizontalVelocityError>(0b101);
    aircraft.navigation_accuracy_category_position = static_cast<ADSBTypes::NACEstimatedPositionUncertainty>(0b1101);
    aircraft.geometric_vertical_accuracy = static_cast<ADSBTypes::GVA>(0b11);
    aircraft.surveillance_integrity_level = static_cast<ADSBTypes::SILProbabilityOfExceedingNICRadiusOfContainmnent>(
        ADSBTypes::kPOERCLessThanOrEqualTo1em5PerFlightHour);
    aircraft.system_design_assurance = static_cast<ADSBTypes::SystemDesignAssurance>(0b11);
    aircraft.gnss_antenna_offset_right_of_reference_point_m = -6;
    aircraft.length_m = 10;
    aircraft.width_m = 20;
    aircraft.adsb_version = 3;

    char expected_nicnac_str[100];
    sprintf(expected_nicnac_str, "%X",
            aircraft.navigation_integrity_category | (aircraft.navigation_integrity_category_baro << 4) |
                (aircraft.navigation_accuracy_category_velocity << 5) |
                (aircraft.navigation_accuracy_category_position << 8) | (aircraft.geometric_vertical_accuracy << 12) |
                (aircraft.surveillance_integrity_level << 14));

    char expected_acdims_str[100];
    sprintf(expected_acdims_str, "%X",
            aircraft.system_design_assurance | (aircraft.width_m << 2) | (aircraft.length_m << 9) |
                (aircraft.gnss_antenna_offset_right_of_reference_point_m << 16) | (0 << 24));

    WriteCSBeeModeSAircraftMessageStr(message, aircraft);
    std::string_view message_view(message);
    printf("%s\r\n", message_view.data());
    std::string_view token = GetNextToken(&message_view);
    EXPECT_EQ(token.compare("#A:12345E"), 0);                   // ICAO Address
    EXPECT_EQ(GetNextToken().compare("FFFFFFFF"), 0);           // Flags
    EXPECT_EQ(GetNextToken().compare("ABCDEFG"), 0);            // Callsign
    EXPECT_EQ(GetNextToken().compare("1234"), 0);               // Squawk
    EXPECT_EQ(GetNextToken().compare("9"), 0);                  // Emitter Category
    EXPECT_EQ(GetNextToken().compare("-120.65432"), 0);         // Latitude [deg]
    EXPECT_EQ(GetNextToken().compare("-80.12346"), 0);          // Longitude [deg]
    EXPECT_EQ(GetNextToken().compare("1000"), 0);               // Baro Altitude [ft]
    EXPECT_EQ(GetNextToken().compare("997"), 0);                // GNSS Altitude [ft]
    EXPECT_EQ(GetNextToken().compare("301"), 0);                // Direction [deg]
    EXPECT_EQ(GetNextToken().compare("123"), 0);                // Horizontal Speed [kts]
    EXPECT_EQ(GetNextToken().compare("-200"), 0);               // Baro Vertical Rate [fpm]
    EXPECT_EQ(GetNextToken().compare("-205"), 0);               // GNSS Vertical Rate [fpm]
    EXPECT_EQ(GetNextToken().compare(expected_nicnac_str), 0);  // NICNAC
    EXPECT_EQ(GetNextToken().compare(expected_acdims_str), 0);  // ACDIMS
    EXPECT_EQ(GetNextToken().compare("3"), 0);                  // ADS-B Version
    EXPECT_EQ(GetNextToken().compare("-75"), 0);                // Signal Strength [dBm]
    EXPECT_EQ(GetNextToken().compare("2"), 0);                  // Signal Qualtiy [dB]
    EXPECT_EQ(GetNextToken().compare("1"), 0);                  // Squitter Frames Per Second
    EXPECT_EQ(GetNextToken().compare("3"), 0);                  // Extended Squitter Frames Per Second

    // Check CRC
    std::string_view crc_str = GetNextToken();
    char calculated_crc_string[kCRCMaxNumChars + kEOLNumChars + 1];  // CRC hex digits + "\r\n" + null terminator.
    snprintf(calculated_crc_string, sizeof(calculated_crc_string), "%X\r\n",
             CalculateCRC16((uint8_t*)message, message_view.length() - crc_str.length()));
    printf("Reported CRC=%s Calculated CRC=%s\r\n", std::string(crc_str).c_str(), calculated_crc_string);
    EXPECT_EQ(crc_str.compare(calculated_crc_string), 0);
}

TEST(CSBeeUtils, UATAircraftToCSBeeString) {
    char message[kCSBeeMessageStrMaxLen];

    UATAircraft aircraft;
    aircraft.flags = UINT32_MAX;  // Set allll the flags.
    aircraft.last_message_timestamp_ms = 1000;
    aircraft.last_message_signal_strength_dbm = -75;
    aircraft.last_message_signal_quality_bits = 2;
    aircraft.metrics.valid_frames = 1;
    aircraft.transponder_capability = ModeSADSBPacket::Capability::kCALevel2PlusTransponderOnSurfaceCanSetCA7;
    aircraft.icao_address = 0x12345E;
    strcpy(aircraft.callsign, "ABCDEFG");
    aircraft.squawk = 1234;
    aircraft.emitter_category = ADSBTypes::kEmitterCategoryGliderSailplane;
    aircraft.baro_altitude_ft = 1000;
    aircraft.gnss_altitude_ft = 997;
    aircraft.latitude_awb = DegToAWB(-120.654321);
    aircraft.longitude_awb = DegToAWB(-80.123456);
    aircraft.direction_deg = 300.5678;
    aircraft.speed_kts = 123.45;
    aircraft.baro_vertical_rate_fpm = -200;
    aircraft.gnss_vertical_rate_fpm = -205;
    aircraft.emergency_priority_status = static_cast<UATAircraft::EmergencyPriorityStatus>(6);
    aircraft.navigation_integrity_category = static_cast<ADSBTypes::NICRadiusOfContainment>(0b1011);
    aircraft.navigation_integrity_category_baro = static_cast<ADSBTypes::NICBarometricAltitudeIntegrity>(0b1);
    aircraft.navigation_accuracy_category_velocity = static_cast<ADSBTypes::NACHorizontalVelocityError>(0b101);
    aircraft.navigation_accuracy_category_position = static_cast<ADSBTypes::NACEstimatedPositionUncertainty>(0b1101);
    aircraft.geometric_vertical_accuracy = static_cast<ADSBTypes::GVA>(0b11);
    aircraft.surveillance_integrity_level = static_cast<ADSBTypes::SILProbabilityOfExceedingNICRadiusOfContainmnent>(
        ADSBTypes::kPOERCLessThanOrEqualTo1em5PerFlightHour);
    aircraft.system_design_assurance = static_cast<ADSBTypes::SystemDesignAssurance>(0b11);
    aircraft.gnss_antenna_offset_right_of_reference_point_m = -6;
    aircraft.gnss_antenna_offset_forward_of_reference_point_m = -127;
    aircraft.length_m = 10;
    aircraft.width_m = 20;
    aircraft.uat_version = 3;

    char expected_nicnac_str[100];
    sprintf(expected_nicnac_str, "%X",
            aircraft.navigation_integrity_category | (aircraft.navigation_integrity_category_baro << 4) |
                (aircraft.navigation_accuracy_category_velocity << 5) |
                (aircraft.navigation_accuracy_category_position << 8) | (aircraft.geometric_vertical_accuracy << 12) |
                (aircraft.surveillance_integrity_level << 14));

    char expected_acdims_str[100];
    sprintf(expected_acdims_str, "%X",
            aircraft.system_design_assurance | (aircraft.width_m << 2) | (aircraft.length_m << 9) |
                (aircraft.gnss_antenna_offset_right_of_reference_point_m << 16) |
                (aircraft.gnss_antenna_offset_forward_of_reference_point_m << 24));

    WriteCSBeeUATAircraftMessageStr(message, aircraft);
    std::string_view message_view(message);
    printf("%s\r\n", message_view.data());
    std::string_view token = GetNextToken(&message_view);
    EXPECT_EQ(token.compare("#U:12345E"), 0);                   // ICAO Address
    EXPECT_EQ(GetNextToken().compare("FFFFFFFF"), 0);           // Flags
    EXPECT_EQ(GetNextToken().compare("ABCDEFG"), 0);            // Callsign
    EXPECT_EQ(GetNextToken().compare("1234"), 0);               // Squawk
    EXPECT_EQ(GetNextToken().compare("9"), 0);                  // Emitter Category
    EXPECT_EQ(GetNextToken().compare("-120.65432"), 0);         // Latitude [deg]
    EXPECT_EQ(GetNextToken().compare("-80.12346"), 0);          // Longitude [deg]
    EXPECT_EQ(GetNextToken().compare("1000"), 0);               // Baro Altitude [ft]
    EXPECT_EQ(GetNextToken().compare("997"), 0);                // GNSS Altitude [ft]
    EXPECT_EQ(GetNextToken().compare("301"), 0);                // Direction [deg]
    EXPECT_EQ(GetNextToken().compare("123"), 0);                // Horizontal Speed [kts]
    EXPECT_EQ(GetNextToken().compare("-200"), 0);               // Baro Vertical Rate [fpm]
    EXPECT_EQ(GetNextToken().compare("-205"), 0);               // GNSS Vertical Rate [fpm]
    EXPECT_EQ(GetNextToken().compare("6"), 0);                  // Emergency Priority Status
    EXPECT_EQ(GetNextToken().compare(expected_nicnac_str), 0);  // NICNAC
    EXPECT_EQ(GetNextToken().compare(expected_acdims_str), 0);  // ACDIMS
    EXPECT_EQ(GetNextToken().compare("3"), 0);                  // ADS-B Version
    EXPECT_EQ(GetNextToken().compare("-75"), 0);                // Signal Strength [dBm]
    EXPECT_EQ(GetNextToken().compare("2"), 0);                  // Signal Qualtiy [bits]
    EXPECT_EQ(GetNextToken().compare("1"), 0);                  // UAT Frames Per Second

    // Check CRC
    std::string_view crc_str = GetNextToken();
    char calculated_crc_string[kCRCMaxNumChars + kEOLNumChars + 1];  // CRC hex digits + "\r\n" + null terminator.
    snprintf(calculated_crc_string, sizeof(calculated_crc_string), "%X\r\n",
             CalculateCRC16((uint8_t*)message, message_view.length() - crc_str.length()));
    printf("Reported CRC=%s Calculated CRC=%s\r\n", std::string(crc_str).c_str(), calculated_crc_string);
    EXPECT_EQ(crc_str.compare(calculated_crc_string), 0);
}

TEST(CSBeeUtils, UATAircraftWithAddressQualifierToCSBeeString) {
    char message[kCSBeeMessageStrMaxLen];

    UATAircraft aircraft;
    aircraft.flags = 0;
    aircraft.last_message_timestamp_ms = 1000;
    aircraft.last_message_signal_strength_dbm = -80;
    aircraft.last_message_signal_quality_bits = 3;
    aircraft.metrics.valid_frames = 2;
    // Pack the address qualifier into the upper bits of icao_address.
    aircraft.icao_address =
        0x12345E | ((UATAircraft::kTISBTargetWithICAO24BitAddress << Aircraft::kAddressQualifierBitShift) &
                    Aircraft::kAddressQualifierMask);
    // Make sure we did the packing right.
    ASSERT_EQ(aircraft.GetAddressQualifier(), UATAircraft::kTISBTargetWithICAO24BitAddress);
    ASSERT_EQ(aircraft.icao_address & (~Aircraft::kAddressQualifierMask), 0x12345Eu);

    WriteCSBeeUATAircraftMessageStr(message, aircraft);
    std::string_view message_view(message);
    printf("%s\r\n", message_view.data());
    std::string_view token = GetNextToken(&message_view);
    // Address qualifier 2 (kTISBTargetWithICAO24BitAddress) is packed into bits 24-26, so ICAO prints as 2<<24 |
    // 0x12345E = 0x212345E.
    EXPECT_EQ(token.compare("#U:212345E"), 0);  // ICAO with address qualifier prepended

    // Advance past the remaining data fields to reach the CRC.
    for (int i = 0; i < 19; i++) {
        GetNextToken();
    }

    // Check CRC
    std::string_view crc_str = GetNextToken();
    char calculated_crc_string[kCRCMaxNumChars + kEOLNumChars + 1];  // CRC hex digits + "\r\n" + null terminator.
    snprintf(calculated_crc_string, sizeof(calculated_crc_string), "%X\r\n",
             CalculateCRC16((uint8_t*)message, message_view.length() - crc_str.length()));
    printf("Reported CRC=%s Calculated CRC=%s\r\n", std::string(crc_str).c_str(), calculated_crc_string);
    EXPECT_EQ(crc_str.compare(calculated_crc_string), 0);
}

TEST(CSBeeUtils, CSBeeStatisticsMessage) {
    char message[kCSBeeMessageStrMaxLen];
    WriteCSBeeStatisticsMessageStr(message,
                                   10,      // sdps
                                   20,      // raw_sfps
                                   18,      // sfps
                                   10,      // raw_esfps
                                   8,       // esfps
                                   5,       // raw_uatfps
                                   4,       // uatfps
                                   10,      // num_aircraft
                                   123456,  // tscal
                                   654321   // uptime
    );

    std::string_view message_view(message);
    printf("%s\r\n", message_view.data());
    std::string_view token = GetNextToken(&message_view);

    // Version 4 adds #R (ADS-L and Remote ID); the datasheets' CSBee Protocol Version History must list it.
    EXPECT_EQ(kCSBeeProtocolVersion, 4);
    EXPECT_EQ(token.compare("#S:4"), 0);  // Start of statistics message with the protocol version.
    EXPECT_EQ(GetNextToken().compare("10"), 0);      // sdps
    EXPECT_EQ(GetNextToken().compare("20"), 0);      // raw_sfps
    EXPECT_EQ(GetNextToken().compare("18"), 0);      // sfps
    EXPECT_EQ(GetNextToken().compare("10"), 0);      // raw_esfps
    EXPECT_EQ(GetNextToken().compare("8"), 0);       // esfps
    EXPECT_EQ(GetNextToken().compare("5"), 0);       // raw_uatfps
    EXPECT_EQ(GetNextToken().compare("4"), 0);       // uatfps
    EXPECT_EQ(GetNextToken().compare("10"), 0);      // num_aircraft
    EXPECT_EQ(GetNextToken().compare("123456"), 0);  // tscal
    EXPECT_EQ(GetNextToken().compare("654321"), 0);  // uptime

    // Check CRC
    std::string_view crc_str = GetNextToken();
    char calculated_crc_string[kCRCMaxNumChars + kEOLNumChars + 1];  // CRC hex digits + "\r\n" + null terminator.
    snprintf(calculated_crc_string, sizeof(calculated_crc_string), "%X\r\n",
             CalculateCRC16((uint8_t*)message, message_view.length() - crc_str.length()));
    printf("Reported CRC=%s Calculated CRC=%s\r\n", std::string(crc_str).c_str(), calculated_crc_string);
    EXPECT_EQ(crc_str.compare(calculated_crc_string), 0);
}
// Squawks with leading zeros keep all four digits in the CSBee SQUAWK field; an unknown squawk prints "?".
TEST(CSBeeUtils, SquawkLeadingZeros) {
    char message[kCSBeeMessageStrMaxLen];

    ModeSAircraft mode_s;
    mode_s.icao_address = 0x12345E;
    mode_s.squawk = 400;
    WriteCSBeeModeSAircraftMessageStr(message, mode_s);
    std::string_view message_view(message);
    GetNextToken(&message_view);  // ICAO address
    GetNextToken();               // Flags
    GetNextToken();               // Callsign
    EXPECT_EQ(GetNextToken().compare("0400"), 0);

    mode_s.squawk = ADSBTypes::kSquawkCodeNotYetReceived;
    WriteCSBeeModeSAircraftMessageStr(message, mode_s);
    message_view = std::string_view(message);
    GetNextToken(&message_view);
    GetNextToken();
    GetNextToken();
    EXPECT_EQ(GetNextToken().compare("?"), 0);

    UATAircraft uat;
    uat.icao_address = 0x12345E;
    uat.squawk = 356;
    WriteCSBeeUATAircraftMessageStr(message, uat);
    message_view = std::string_view(message);
    GetNextToken(&message_view);
    GetNextToken();
    GetNextToken();
    EXPECT_EQ(GetNextToken().compare("0356"), 0);
}

// The flags field carries the validity bits as they are: a TC=0 message clears position valid and the last position
// stays in the sentence (issue #470).
TEST(CSBeeUtils, NoPositionMessageClearsPositionValidFlag) {
    AircraftDictionary dictionary;
    DecodedModeSPacket packet((char*)"8DBEE001001F00000000007564DC");  // TC=0, barometric altitude 5000ft.
    ASSERT_TRUE(dictionary.IngestDecodedModeSPacket(packet));
    ModeSAircraft* aircraft =
        dictionary.GetAircraftPtr<ModeSAircraft>(Aircraft::ICAOToUID(0xBEE001, Aircraft::kAircraftTypeModeS), false);
    ASSERT_NE(aircraft, nullptr);
    aircraft->latitude_awb = DegToAWB(10.0);
    aircraft->WriteBitFlag(ModeSAircraft::kBitFlagPositionValid, true);
    ASSERT_TRUE(dictionary.IngestDecodedModeSPacket(packet));

    char message[kCSBeeMessageStrMaxLen];
    WriteCSBeeModeSAircraftMessageStr(message, *aircraft);
    std::string_view message_view(message);
    GetNextToken(&message_view);  // ICAO address.
    uint32_t flags = strtoul(std::string(GetNextToken()).c_str(), nullptr, 16);
    EXPECT_FALSE(flags & (1 << ModeSAircraft::kBitFlagPositionValid));
    EXPECT_TRUE(flags & (1 << ModeSAircraft::kBitFlagBaroAltitudeValid));
    for (int i = 0; i < 3; i++) GetNextToken();        // Callsign, squawk, emitter category.
    EXPECT_EQ(GetNextToken().compare("10.00000"), 0);  // Latitude [deg]
}

// Splits a CSBee sentence into its fields (the last one is the CRC and line ending).
static std::vector<std::string> CSBeeFields(const char* message) {
    std::vector<std::string> fields;
    std::string s(message);
    size_t start = 0, comma;
    while ((comma = s.find(',', start)) != std::string::npos) {
        fields.push_back(s.substr(start, comma - start));
        start = comma + 1;
    }
    fields.push_back(s.substr(start));
    return fields;
}

static bool CSBeeCRCMatches(const char* message, const std::string& crc_field) {
    char expected[kCRCMaxNumChars + kEOLNumChars + 1];
    snprintf(expected, sizeof(expected), "%X\r\n",
             CalculateCRC16((const uint8_t*)message, strlen(message) - crc_field.length()));
    return crc_field == expected;
}

// #R field indices.
enum RField {
    kRAddr = 0, kRSrc, kRAddrType, kRFlags, kRID, kRIDType, kRType, kRECat, kRLat, kRLon, kRGNSSAlt, kRHeight,
    kRHeightRef, kRDir, kRSpeed, kRGNSSVRate, kRStatus, kREmerg, kRNICNAC, kRVersion, kROpID, kROpLat, kROpLon,
    kROpAlt, kRSigs, kRSigq, kRFPS, kRCRC, kRNumFields
};

TEST(CSBeeUtils, ADSLAircraftToCSBeeRSentence) {
    ADSLAircraft aircraft(ADSLAircraft::AddressToUID(0xBEE001, DecodedADSLPacket::kAddressMappingFLARM));
    aircraft.WriteBitFlag(ADSLAircraft::kBitFlagPositionValid, true);
    aircraft.WriteBitFlag(ADSLAircraft::kBitFlagIsAirborne, true);
    aircraft.WriteBitFlag(ADSLAircraft::kBitFlagRelayed, true);
    aircraft.category = DecodedADSLPacket::kCategoryGlider;
    aircraft.latitude_awb = DegToAWB(46.512345);
    aircraft.longitude_awb = DegToAWB(-7.654321);
    aircraft.gnss_altitude_ft = 6512;
    aircraft.direction_deg = 359.6f;
    aircraft.speed_kts = 54;
    aircraft.gnss_vertical_rate_fpm = -394;
    aircraft.flight_state = DecodedADSLPacket::kFlightStateAirborne;
    aircraft.emergency = DecodedADSLPacket::kEmergencyNone;
    aircraft.navigation_integrity = 9;  // NIC 8.
    aircraft.horizontal_accuracy = 5;   // NACp 9.
    aircraft.velocity_accuracy = 2;
    aircraft.vertical_accuracy = 1;
    aircraft.source_integrity_level = 3;
    aircraft.protocol_version = 1;
    aircraft.last_message_signal_strength_dbm = -71;
    aircraft.last_message_signal_quality_bits = 3;
    aircraft.metrics.valid_frames = 2;

    char message[kCSBeeMessageStrMaxLen];
    int16_t len = WriteCSBeeADSLAircraftMessageStr(message, aircraft);
    printf("%s", message);
    ASSERT_GT(len, 0);
    ASSERT_LT(len, kCSBeeMessageStrMaxLen);
    EXPECT_EQ(len, (int16_t)strlen(message));
    std::vector<std::string> f = CSBeeFields(message);
    ASSERT_EQ(f.size(), (size_t)kRNumFields);
    EXPECT_EQ(f[kRAddr], "#R:BEE001");
    EXPECT_EQ(f[kRSrc], "ADSL");
    EXPECT_EQ(f[kRAddrType], "6");  // FLARM.
    char flags[12];
    snprintf(flags, sizeof(flags), "%X", (unsigned)aircraft.flags);
    EXPECT_EQ(f[kRFlags], flags);
    EXPECT_EQ(f[kRID], "");
    EXPECT_EQ(f[kRIDType], "");
    EXPECT_EQ(f[kRType], "4");   // ADS-L glider.
    EXPECT_EQ(f[kRECat], "9");   // ADS-B glider / sailplane.
    EXPECT_EQ(f[kRLat], "46.51235");
    EXPECT_EQ(f[kRLon], "-7.65432");
    EXPECT_EQ(f[kRGNSSAlt], "6512");
    EXPECT_EQ(f[kRHeight], "");
    EXPECT_EQ(f[kRHeightRef], "");
    EXPECT_EQ(f[kRDir], "360");
    EXPECT_EQ(f[kRSpeed], "54");
    EXPECT_EQ(f[kRGNSSVRate], "-394");
    EXPECT_EQ(f[kRStatus], "2");  // Airborne.
    EXPECT_EQ(f[kREmerg], "1");   // No emergency.
    char nicnac[8];
    snprintf(nicnac, sizeof(nicnac), "%X", (3 << 14) | (1 << 12) | (9 << 8) | (2 << 5) | 8);
    EXPECT_EQ(f[kRNICNAC], nicnac);
    EXPECT_EQ(f[kRVersion], "1");
    EXPECT_EQ(f[kROpID], "");
    EXPECT_EQ(f[kROpLat], "");
    EXPECT_EQ(f[kROpLon], "");
    EXPECT_EQ(f[kROpAlt], "");
    EXPECT_EQ(f[kRSigs], "-71");
    EXPECT_EQ(f[kRSigq], "3");
    EXPECT_EQ(f[kRFPS], "2");
    EXPECT_TRUE(CSBeeCRCMatches(message, f[kRCRC]));
}

TEST(CSBeeUtils, ADSLICAOAddressToCSBeeRSentence) {
    ADSLAircraft aircraft(ADSLAircraft::AddressToUID(0xBEE0FF, DecodedADSLPacket::kAddressMappingICAO));
    char message[kCSBeeMessageStrMaxLen];
    ASSERT_GT(WriteCSBeeADSLAircraftMessageStr(message, aircraft), 0);
    std::vector<std::string> f = CSBeeFields(message);
    ASSERT_EQ(f.size(), (size_t)kRNumFields);
    EXPECT_EQ(f[kRAddr], "#R:BEE0FF");
    EXPECT_EQ(f[kRAddrType], "5");  // ICAO.
    EXPECT_TRUE(CSBeeCRCMatches(message, f[kRCRC]));
}

TEST(CSBeeUtils, RemoteIDAircraftToCSBeeRSentence) {
    RemoteIDAircraft aircraft(0xBEE042);
    aircraft.WriteBitFlag(RemoteIDAircraft::kBitFlagBasicIDValid, true);
    aircraft.WriteBitFlag(RemoteIDAircraft::kBitFlagPositionValid, true);
    aircraft.WriteBitFlag(RemoteIDAircraft::kBitFlagOperatorIDValid, true);
    aircraft.WriteBitFlag(RemoteIDAircraft::kBitFlagOperatorPositionValid, true);
    aircraft.WriteBitFlag(RemoteIDAircraft::kBitFlagHeightValid, true);
    strcpy(aircraft.uas_id, "1581F,BEE\x01" "TEST");  // Comma and a control character are replaced.
    strcpy(aircraft.operator_id, "FIN87astrdge12k8");
    aircraft.uas_id_type = 1;  // Serial number.
    aircraft.ua_type = 2;      // Helicopter or multirotor.
    aircraft.operational_status = 2;
    aircraft.latitude_awb = DegToAWB(37.123456);
    aircraft.longitude_awb = DegToAWB(-122.654321);
    aircraft.gnss_altitude_ft = 420;
    aircraft.height_above_takeoff_ft = 197;
    aircraft.height_type = 1;  // Above ground.
    aircraft.direction_deg = 90.2f;
    aircraft.speed_kts = 12;
    aircraft.gnss_vertical_rate_fpm = 98;
    aircraft.operator_latitude_awb = DegToAWB(37.1);
    aircraft.operator_longitude_awb = DegToAWB(-122.6);
    aircraft.operator_altitude_geo_ft = 230;
    aircraft.last_message_signal_strength_dbm = -63;
    aircraft.metrics.valid_frames = 7;

    char message[kCSBeeMessageStrMaxLen];
    int16_t len = WriteCSBeeRemoteIDAircraftMessageStr(message, aircraft);
    printf("%s", message);
    ASSERT_GT(len, 0);
    ASSERT_LT(len, kCSBeeMessageStrMaxLen);
    std::vector<std::string> f = CSBeeFields(message);
    ASSERT_EQ(f.size(), (size_t)kRNumFields);
    EXPECT_EQ(f[kRAddr], "#R:BEE042");
    EXPECT_EQ(f[kRSrc], "RID");
    EXPECT_EQ(f[kRAddrType], "");
    char flags[12];
    snprintf(flags, sizeof(flags), "%X", (unsigned)aircraft.flags);
    EXPECT_EQ(f[kRFlags], flags);
    EXPECT_EQ(f[kRID], "1581F_BEE_TEST");
    EXPECT_EQ(f[kRIDType], "1");
    EXPECT_EQ(f[kRType], "2");
    EXPECT_EQ(f[kRECat], "14");  // UAV.
    EXPECT_EQ(f[kRLat], "37.12346");
    EXPECT_EQ(f[kRLon], "-122.65432");
    EXPECT_EQ(f[kRGNSSAlt], "420");
    EXPECT_EQ(f[kRHeight], "197");
    EXPECT_EQ(f[kRHeightRef], "1");
    EXPECT_EQ(f[kRDir], "90");
    EXPECT_EQ(f[kRSpeed], "12");
    EXPECT_EQ(f[kRGNSSVRate], "98");
    EXPECT_EQ(f[kRStatus], "2");
    EXPECT_EQ(f[kREmerg], "");
    EXPECT_EQ(f[kRNICNAC], "");
    EXPECT_EQ(f[kRVersion], "");
    EXPECT_EQ(f[kROpID], "FIN87astrdge12k8");
    EXPECT_EQ(f[kROpLat], "37.10000");
    EXPECT_EQ(f[kROpLon], "-122.60000");
    EXPECT_EQ(f[kROpAlt], "230");
    EXPECT_EQ(f[kRSigs], "-63");
    EXPECT_EQ(f[kRSigq], "");
    EXPECT_EQ(f[kRFPS], "7");
    EXPECT_TRUE(CSBeeCRCMatches(message, f[kRCRC]));
}

TEST(CSBeeUtils, RemoteIDLongestRSentenceFits) {
    RemoteIDAircraft aircraft(0xFFFFFF);
    aircraft.flags = (1u << RemoteIDAircraft::kBitFlagNumFlagBits) - 1;
    memset(aircraft.uas_id, 'W', RemoteIDAircraft::kIDLenChars);
    memset(aircraft.operator_id, 'W', RemoteIDAircraft::kIDLenChars);
    aircraft.uas_id_type = 255;
    aircraft.ua_type = 255;
    aircraft.latitude_awb = DegToAWB(-89.999999);
    aircraft.longitude_awb = DegToAWB(-179.999999);
    aircraft.operator_latitude_awb = aircraft.latitude_awb;
    aircraft.operator_longitude_awb = aircraft.longitude_awb;
    aircraft.gnss_altitude_ft = 104222;  // Open Drone ID altitudes: -1000 to 31767 m.
    aircraft.height_above_takeoff_ft = 104222;
    aircraft.operator_altitude_geo_ft = 104222;
    aircraft.direction_deg = 359;
    aircraft.speed_kts = 494;  // 254.25 m/s.
    aircraft.gnss_vertical_rate_fpm = -12205;  // -62 m/s.
    aircraft.height_type = 255;
    aircraft.operational_status = 255;
    aircraft.last_message_signal_strength_dbm = -128;
    aircraft.metrics.valid_frames = UINT16_MAX;
    char message[kCSBeeMessageStrMaxLen];
    int16_t len = WriteCSBeeRemoteIDAircraftMessageStr(message, aircraft);
    printf("%d chars: %s", len, message);
    ASSERT_GT(len, 0);
    ASSERT_LT(len, kCSBeeMessageStrMaxLen);
    std::vector<std::string> f = CSBeeFields(message);
    ASSERT_EQ(f.size(), (size_t)kRNumFields);
    EXPECT_TRUE(CSBeeCRCMatches(message, f[kRCRC]));
}

TEST(CSBeeUtils, RSentenceTooLongIsReportedNotOverrun) {
    RemoteIDAircraft aircraft(0xFFFFFF);
    aircraft.flags = UINT32_MAX;
    memset(aircraft.uas_id, 'W', RemoteIDAircraft::kIDLenChars);
    memset(aircraft.operator_id, 'W', RemoteIDAircraft::kIDLenChars);
    aircraft.latitude_awb = DegToAWB(-89.999999);
    aircraft.longitude_awb = DegToAWB(-179.999999);
    aircraft.gnss_altitude_ft = INT32_MIN;
    aircraft.height_above_takeoff_ft = INT32_MIN;
    aircraft.speed_kts = INT32_MIN;
    aircraft.gnss_vertical_rate_fpm = INT32_MIN;
    aircraft.operator_altitude_geo_ft = INT32_MIN;
    aircraft.uas_id_type = aircraft.ua_type = aircraft.height_type = aircraft.operational_status = 255;
    aircraft.last_message_signal_strength_dbm = -128;
    aircraft.metrics.valid_frames = UINT16_MAX;
    struct {
        char message[kCSBeeMessageStrMaxLen];
        char canary[16];
    } buf;
    memset(buf.canary, 0x5A, sizeof(buf.canary));
    EXPECT_EQ(WriteCSBeeRemoteIDAircraftMessageStr(buf.message, aircraft), kCSBeeMessageStrMaxLen);
    for (char c : buf.canary) EXPECT_EQ(c, 0x5A);
}
