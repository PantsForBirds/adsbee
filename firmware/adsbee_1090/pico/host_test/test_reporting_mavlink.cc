#include <cstring>  // For memcpy.

#include "aircraft_dictionary.hh"
#include "awb_test_utils.hh"
#include "hal_god_powers.hh"
#include "gtest/gtest.h"
#include "mavlink_utils.hh"

// MAVLink ADSB_VEHICLE.squawk carries the Mode A code as the decimal value of its four octal digits (squawk 7700 is
// sent as 7700 = 0x1E14), and ADSB_FLAGS_VALID_SQUAWK tells the receiver whether the field is meaningful.

TEST(MAVLinkUtils, ModeSSquawkValid) {
    ModeSAircraft aircraft;
    aircraft.squawk = 7700;
    mavlink_adsb_vehicle_t msg = ModeSAircraftToMAVLINKADSBVehicleMessage(aircraft);
    EXPECT_EQ(msg.squawk, 7700);
    EXPECT_TRUE(msg.flags & ADSB_FLAGS_VALID_SQUAWK);

    // Leading zeros are not significant in the numeric field: 0356 -> 356.
    aircraft.squawk = 356;
    msg = ModeSAircraftToMAVLINKADSBVehicleMessage(aircraft);
    EXPECT_EQ(msg.squawk, 356);
    EXPECT_TRUE(msg.flags & ADSB_FLAGS_VALID_SQUAWK);
}

TEST(MAVLinkUtils, ModeSSquawkZeroIsValid) {
    ModeSAircraft aircraft;
    aircraft.squawk = 0;  // 0000 is a real (if unusual) Mode A code.
    mavlink_adsb_vehicle_t msg = ModeSAircraftToMAVLINKADSBVehicleMessage(aircraft);
    EXPECT_EQ(msg.squawk, 0);
    EXPECT_TRUE(msg.flags & ADSB_FLAGS_VALID_SQUAWK);
}

TEST(MAVLinkUtils, ModeSSquawkNotYetReceived) {
    ModeSAircraft aircraft;
    ASSERT_EQ(aircraft.squawk, ADSBTypes::kSquawkCodeNotYetReceived);  // Default-constructed.
    mavlink_adsb_vehicle_t msg = ModeSAircraftToMAVLINKADSBVehicleMessage(aircraft);
    EXPECT_EQ(msg.squawk, 0);  // The 0xFFFF sentinel must never leak onto the wire.
    EXPECT_FALSE(msg.flags & ADSB_FLAGS_VALID_SQUAWK);
}

TEST(MAVLinkUtils, UATSquawk) {
    UATAircraft aircraft;
    aircraft.squawk = 7700;
    mavlink_adsb_vehicle_t msg = UATAircraftToMAVLINKADSBVehicleMessage(aircraft);
    EXPECT_EQ(msg.squawk, 7700);
    EXPECT_TRUE(msg.flags & ADSB_FLAGS_VALID_SQUAWK);
    EXPECT_TRUE(msg.flags & ADSB_FLAGS_SOURCE_UAT);

    aircraft.squawk = 0;
    msg = UATAircraftToMAVLINKADSBVehicleMessage(aircraft);
    EXPECT_EQ(msg.squawk, 0);
    EXPECT_TRUE(msg.flags & ADSB_FLAGS_VALID_SQUAWK);

    aircraft.squawk = ADSBTypes::kSquawkCodeNotYetReceived;
    msg = UATAircraftToMAVLINKADSBVehicleMessage(aircraft);
    EXPECT_EQ(msg.squawk, 0);
    EXPECT_FALSE(msg.flags & ADSB_FLAGS_VALID_SQUAWK);
}

TEST(MAVLinkUtils, HeartbeatFields) {
    mavlink_heartbeat_t hb = MAVLINKHeartbeatMessage();
    EXPECT_EQ(hb.type, MAV_TYPE_ADSB);
    EXPECT_EQ(hb.autopilot, MAV_AUTOPILOT_INVALID);
    EXPECT_EQ(hb.base_mode, 0);
    EXPECT_EQ(hb.custom_mode, 0u);
    EXPECT_EQ(hb.system_status, MAV_STATE_ACTIVE);
    // Always 3, per the MAVLink spec.
    EXPECT_EQ(hb.mavlink_version, 3);
}

// Frames the heartbeat as mavlink_msg_heartbeat_send_struct does on the device; returns the length.
static uint16_t FrameHeartbeat(bool mavlink1, uint8_t* buf) {
    mavlink_heartbeat_t hb = MAVLINKHeartbeatMessage();
    mavlink_message_t msg = {};
    msg.msgid = MAVLINK_MSG_ID_HEARTBEAT;
    memcpy(_MAV_PAYLOAD_NON_CONST(&msg), &hb, MAVLINK_MSG_ID_HEARTBEAT_LEN);
    mavlink_status_t status = {};
    if (mavlink1) {
        status.flags |= MAVLINK_STATUS_FLAG_OUT_MAVLINK1;
    }
    mavlink_finalize_message_buffer(&msg, 1, 156, &status, MAVLINK_MSG_ID_HEARTBEAT_MIN_LEN,
                                    MAVLINK_MSG_ID_HEARTBEAT_LEN, MAVLINK_MSG_ID_HEARTBEAT_CRC);
    return mavlink_msg_to_send_buffer(buf, &msg);
}

// Expected frames are from pymavlink: MAVLink_heartbeat_message(27, 8, 0, 0, 4, 3) packed with srcSystem=1,
// srcComponent=156, seq=0.
TEST(MAVLinkUtils, HeartbeatFrameMAVLink2) {
    const uint8_t expected[] = {0xFD, 0x09, 0x00, 0x00, 0x00, 0x01, 0x9C, 0x00, 0x00, 0x00, 0x00,
                                0x00, 0x00, 0x00, 0x1B, 0x08, 0x00, 0x04, 0x03, 0x5C, 0xC5};
    uint8_t buf[MAVLINK_MAX_PACKET_LEN];
    ASSERT_EQ(FrameHeartbeat(false, buf), sizeof(expected));
    EXPECT_EQ(memcmp(buf, expected, sizeof(expected)), 0);
}

TEST(MAVLinkUtils, HeartbeatFrameMAVLink1) {
    const uint8_t expected[] = {0xFE, 0x09, 0x00, 0x01, 0x9C, 0x00, 0x00, 0x00, 0x00,
                                0x00, 0x1B, 0x08, 0x00, 0x04, 0x03, 0x28, 0x05};
    uint8_t buf[MAVLINK_MAX_PACKET_LEN];
    ASSERT_EQ(FrameHeartbeat(true, buf), sizeof(expected));
    EXPECT_EQ(memcmp(buf, expected, sizeof(expected)), 0);
}

// Each feed slot is a MAVLink channel with a version and sequence number of its own.
TEST(MAVLinkUtils, EveryFeedSlotHasItsOwnChannel) {
    static constexpr uint16_t kNumSlots = SettingsManager::Settings::kMaxNumFeeds;
    static_assert(MAVLINK_COMM_NUM_BUFFERS == kNumSlots);
    for (uint16_t slot = 0; slot < kNumSlots; slot++) {
        ASSERT_EQ(mavlink_get_channel_status(slot), mavlink_get_channel_status(0) + slot);
        mavlink_set_proto_version(slot, slot % 2 + 1);
        mavlink_get_channel_status(slot)->current_tx_seq = slot;
    }
    for (uint16_t slot = 0; slot < kNumSlots; slot++) {
        EXPECT_EQ(mavlink_get_proto_version(slot), slot % 2 + 1u);
        EXPECT_EQ(mavlink_get_channel_status(slot)->current_tx_seq, slot);
        EXPECT_EQ(mavlink_get_channel_status(slot)->signing, nullptr);
    }
}

// Values marked invalid are flagged as such (issue #470).
TEST(MAVLinkUtils, ModeSValidityFlags) {
    ModeSAircraft aircraft;
    aircraft.baro_altitude_ft = 5000;
    aircraft.baro_vertical_rate_fpm = 640;
    const uint16_t kFlags = ADSB_FLAGS_VALID_COORDS | ADSB_FLAGS_VALID_ALTITUDE | ADSB_FLAGS_VERTICAL_VELOCITY_VALID;
    EXPECT_EQ(ModeSAircraftToMAVLINKADSBVehicleMessage(aircraft).flags & kFlags, 0);

    aircraft.WriteBitFlag(ModeSAircraft::kBitFlagPositionValid, true);
    aircraft.WriteBitFlag(ModeSAircraft::kBitFlagBaroAltitudeValid, true);
    aircraft.WriteBitFlag(ModeSAircraft::kBitFlagBaroVerticalRateValid, true);
    EXPECT_EQ(ModeSAircraftToMAVLINKADSBVehicleMessage(aircraft).flags & kFlags, kFlags);
}

TEST(MAVLinkUtils, ADSLAircraftToADSBVehicle) {
    set_time_since_boot_ms(10000);
    ADSLAircraft aircraft(ADSLAircraft::AddressToUID(0xBEE001, DecodedADSLPacket::kAddressMappingICAO));
    aircraft.WriteBitFlag(ADSLAircraft::kBitFlagPositionValid, true);
    aircraft.WriteBitFlag(ADSLAircraft::kBitFlagGNSSAltitudeValid, true);
    aircraft.WriteBitFlag(ADSLAircraft::kBitFlagDirectionValid, true);
    aircraft.WriteBitFlag(ADSLAircraft::kBitFlagHorizontalSpeedValid, true);
    aircraft.WriteBitFlag(ADSLAircraft::kBitFlagGNSSVerticalRateValid, true);
    aircraft.latitude_awb = DegToAWB(46.5);
    aircraft.longitude_awb = DegToAWB(7.25);
    aircraft.gnss_altitude_ft = 3281;  // 1000 m.
    aircraft.direction_deg = 123.45f;
    aircraft.speed_kts = 97;  // 49.9 m/s, sent in whole m/s as for Mode S and UAT.
    aircraft.gnss_vertical_rate_fpm = -197;
    aircraft.category = DecodedADSLPacket::kCategoryGlider;
    aircraft.last_message_timestamp_ms = 8000;

    mavlink_adsb_vehicle_t msg = GeometricAircraftToMAVLINKADSBVehicleMessage(aircraft);
    EXPECT_EQ(msg.ICAO_address, 0xBEE001u);  // ICAO address mapping: the plain address.
    EXPECT_NEAR(msg.lat, 465000000, 2);
    EXPECT_NEAR(msg.lon, 72500000, 2);
    EXPECT_NEAR(msg.altitude, 1000000, 1000);  // [mm]
    EXPECT_EQ(msg.heading, 12345);
    EXPECT_EQ(msg.hor_velocity, 4900);
    EXPECT_NEAR(msg.ver_velocity, -100, 2);
    EXPECT_EQ(msg.altitude_type, ADSB_ALTITUDE_TYPE_GEOMETRIC);
    EXPECT_EQ(msg.emitter_type, 9);  // ADSB_EMITTER_TYPE_GLIDER.
    EXPECT_EQ(msg.tslc, 2);
    EXPECT_EQ(msg.squawk, 0);
    EXPECT_EQ(msg.callsign[0], '\0');
    EXPECT_EQ(msg.flags, ADSB_FLAGS_VALID_COORDS | ADSB_FLAGS_VALID_ALTITUDE | ADSB_FLAGS_VALID_HEADING |
                             ADSB_FLAGS_VALID_VELOCITY | ADSB_FLAGS_VERTICAL_VELOCITY_VALID);
}

TEST(MAVLinkUtils, ADSLNonICAOAddressKeepsTypeAndMappingBits) {
    ADSLAircraft flarm(ADSLAircraft::AddressToUID(0xBEE001, DecodedADSLPacket::kAddressMappingFLARM));
    EXPECT_EQ(GeometricAircraftToMAVLINKADSBVehicleMessage(flarm).ICAO_address, 0x36BEE001u);
    ADSLAircraft random(ADSLAircraft::AddressToUID(0xBEE001, DecodedADSLPacket::kAddressMappingRandom));
    EXPECT_EQ(GeometricAircraftToMAVLINKADSBVehicleMessage(random).ICAO_address, 0x30BEE001u);
    // Nothing valid yet: no flags.
    EXPECT_EQ(GeometricAircraftToMAVLINKADSBVehicleMessage(random).flags, 0);
}

TEST(MAVLinkUtils, RemoteIDAircraftToADSBVehicle) {
    set_time_since_boot_ms(10000);
    RemoteIDAircraft aircraft(0xBEE042);
    aircraft.WriteBitFlag(RemoteIDAircraft::kBitFlagBasicIDValid, true);
    strcpy(aircraft.uas_id, "ADSBEEBENCHB");
    aircraft.last_message_timestamp_ms = 9500;

    // Basic ID only, as on the bench: identity, no position.
    mavlink_adsb_vehicle_t msg = RemoteIDAircraftToMAVLINKADSBVehicleMessage(aircraft);
    EXPECT_EQ(msg.ICAO_address, 0x20BEE042u);  // Remote ID type bits: never an ICAO address.
    EXPECT_EQ(msg.emitter_type, ADSB_EMITTER_TYPE_UAV);
    EXPECT_EQ(msg.altitude_type, ADSB_ALTITUDE_TYPE_GEOMETRIC);
    EXPECT_STREQ(msg.callsign, "EEBENCHB");  // Last 8 characters of the UAS ID.
    EXPECT_EQ(msg.flags, ADSB_FLAGS_VALID_CALLSIGN);
    EXPECT_EQ(msg.tslc, 0);

    aircraft.WriteBitFlag(RemoteIDAircraft::kBitFlagPositionValid, true);
    aircraft.WriteBitFlag(RemoteIDAircraft::kBitFlagGNSSAltitudeValid, true);
    aircraft.WriteBitFlag(RemoteIDAircraft::kBitFlagDirectionValid, true);
    aircraft.WriteBitFlag(RemoteIDAircraft::kBitFlagHorizontalSpeedValid, true);
    aircraft.WriteBitFlag(RemoteIDAircraft::kBitFlagVerticalRateValid, true);
    aircraft.latitude_awb = DegToAWB(37.5);
    aircraft.longitude_awb = DegToAWB(-122.25);
    aircraft.gnss_altitude_ft = 328;  // 100 m.
    aircraft.direction_deg = 270;
    aircraft.speed_kts = 10;
    aircraft.gnss_vertical_rate_fpm = 197;
    msg = RemoteIDAircraftToMAVLINKADSBVehicleMessage(aircraft);
    EXPECT_NEAR(msg.lat, 375000000, 2);
    EXPECT_NEAR(msg.lon, -1222500000, 2);
    EXPECT_NEAR(msg.altitude, 100000, 1000);
    EXPECT_EQ(msg.heading, 27000);
    EXPECT_NEAR(msg.ver_velocity, 100, 2);
    EXPECT_EQ(msg.flags, ADSB_FLAGS_VALID_COORDS | ADSB_FLAGS_VALID_ALTITUDE | ADSB_FLAGS_VALID_HEADING |
                             ADSB_FLAGS_VALID_VELOCITY | ADSB_FLAGS_VERTICAL_VELOCITY_VALID |
                             ADSB_FLAGS_VALID_CALLSIGN);

    // A short UAS ID is used whole.
    strcpy(aircraft.uas_id, "ABC");
    EXPECT_STREQ(RemoteIDAircraftToMAVLINKADSBVehicleMessage(aircraft).callsign, "ABC");
}
