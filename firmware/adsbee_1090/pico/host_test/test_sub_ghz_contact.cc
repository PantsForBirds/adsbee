#include <cmath>
#include <cstring>
#include <map>
#include <string>
#include <vector>

#include "aircraft_dictionary.hh"
#include "aircraftjson_utils.hh"
#include "asterix_utils.hh"
#include "awb_test_utils.hh"
#include "beast_utils.hh"
#include "composite_array.hh"
#include "contact_test.hh"
#include "csbee_utils.hh"
#include "flarm_nmea.hh"
#include "gdl90_utils.hh"
#include "gtest/gtest.h"
#include "hal_god_powers.hh"
#include "mavlink_utils.hh"
#include "raw_utils.hh"
#include "settings.hh"

namespace {
using AD = AircraftDictionary;

// A contact from a receiver, with every field set.
SubGHzContact Contact(uint32_t address = 0x123456, SubGHzContact::AddressType type = SubGHzContact::kAddressDevice) {
    SubGHzContact c;
    c.address = address;
    c.address_type = type;
    c.latitude_e7 = 465000000;
    c.longitude_e7 = 72500000;
    c.altitude_m = 1500;
    c.track_cdeg = 9000;
    c.speed_cmps = 5000;
    c.climb_cmps = -150;
    c.emitter_category = ADSBTypes::kEmitterCategoryGliderSailplane;
    c.horizontal_accuracy_m = 10;
    c.flags |= SubGHzContact::kPositionValid | SubGHzContact::kAltitudeValid | SubGHzContact::kTrackValid |
               SubGHzContact::kSpeedValid | SubGHzContact::kClimbValid;
    return c;
}

SubGHzContact TestContact(uint8_t index = 0, uint16_t extra_flags = SubGHzContact::kLocalOnly) {
    SubGHzContact c = Contact(SubGHzContact::kTestAddressBase + index, SubGHzContact::kAddressTest);
    c.flags = (c.flags & ~SubGHzContact::kLocalOnly) | SubGHzContact::kTest | extra_flags;
    return c;
}

uint32_t UID(const SubGHzContact& c) { return ContactAircraft::AddressToUID(c.address, c.source, c.address_type); }

ContactAircraft* Ingest(AD& dict, const SubGHzContact& c, int16_t rssi = -70) {
    EXPECT_TRUE(dict.IngestSubGHzPacket(c.ToPacket(rssi, 1)));
    return dict.GetAircraftPtr<ContactAircraft>(UID(c), false);
}

AD::AircraftEntry Entry(const SubGHzContact& c) {
    ContactAircraft aircraft(UID(c) & ~Aircraft::kAircraftTypeMask);
    aircraft.ApplyContact(c);
    return aircraft;
}

std::string CSBee(const ContactAircraft& aircraft) {
    char buf[kCSBeeMessageStrMaxLen];
    int16_t len = WriteCSBeeContactAircraftMessageStr(buf, aircraft);
    return std::string(buf, len);
}
std::string JSON(const ContactAircraft& aircraft, uint32_t now_ms = 0) {
    char buf[kAircraftJSONMessageStrMaxLen];
    int16_t len = WriteAircraftJSONContactAircraftStr(buf, aircraft, now_ms);
    return len < 0 ? "" : std::string(buf, len);
}
}  // namespace

/** Contact **/

TEST(SubGHzContact, PacketRoundTripThroughCompositeArray) {
    const SubGHzContact in = Contact();
    RawSubGHzPacket buf[2];
    PFBQueue<RawSubGHzPacket> queue({.buf_len_num_elements = 2, .buffer = buf});
    ASSERT_TRUE(queue.Enqueue(in.ToPacket(-71, 3)));
    uint8_t array_buf[CompositeArray::RawPackets::kMaxLenBytes];
    CompositeArray::PackRawPacketsBuffer(array_buf, sizeof(array_buf), nullptr, &queue, nullptr);
    CompositeArray::RawPackets packets;
    ASSERT_TRUE(CompositeArray::UnpackRawPacketsBuffer(packets, array_buf, sizeof(array_buf)));
    ASSERT_EQ(packets.header->num_sub_ghz_packets, 1);
    EXPECT_EQ(packets.sub_ghz_packets[0].sigs_dbm, -71);
    SubGHzContact out;
    ASSERT_TRUE(SubGHzContact::FromPacket(packets.sub_ghz_packets[0], out));
    EXPECT_EQ(memcmp(&in, &out, sizeof(in)), 0);
}

TEST(SubGHzContact, LocalOnlyByDefault) {
    EXPECT_TRUE(SubGHzContact().HasFlag(SubGHzContact::kLocalOnly));
    EXPECT_FALSE(SubGHzContact().HasFlag(SubGHzContact::kTest));
}

TEST(SubGHzContact, RefusesMalformedContacts) {
    AD dict;
    auto refused = [&dict](SubGHzContact c) {
        return !c.IsValid() && !dict.IngestSubGHzPacket(c.ToPacket()) && dict.GetNumAircraft() == 0;
    };
    SubGHzContact c = Contact();
    EXPECT_TRUE(c.IsValid());
    c.address = 0x1000000;
    EXPECT_TRUE(refused(c));
    c = Contact();
    c.latitude_e7 = 900000001;
    EXPECT_TRUE(refused(c));
    c = Contact();
    c.longitude_e7 = INT32_MIN;
    EXPECT_TRUE(refused(c));
    c = Contact();
    c.altitude_m = INT32_MIN;
    EXPECT_TRUE(refused(c));
    c = Contact();
    c.track_cdeg = 36000;
    EXPECT_TRUE(refused(c));
    c = Contact();
    c.source = SubGHzContact::kNumSources;
    EXPECT_TRUE(refused(c));
    c = Contact();
    c.emitter_category = 200;
    EXPECT_TRUE(refused(c));

    RawSubGHzPacket short_packet = Contact().ToPacket();
    short_packet.buffer_len_bytes--;
    EXPECT_FALSE(dict.IngestSubGHzPacket(short_packet));
    EXPECT_EQ(dict.GetNumAircraft(), 0);
}

// The test flag, address type and address go together: a test contact can't take a real aircraft's entry, and a
// receiver can't make one.
TEST(SubGHzContact, TestMarksAgree) {
    EXPECT_TRUE(TestContact().IsValid());
    EXPECT_TRUE(TestContact(15).IsValid());
    EXPECT_FALSE(TestContact(16).IsValid());  // Address outside the reserved ones.
    SubGHzContact c = TestContact();
    c.address = 0xBEE001;
    EXPECT_FALSE(c.IsValid());
    c = TestContact();
    c.address_type = SubGHzContact::kAddressICAO;
    EXPECT_FALSE(c.IsValid());
    c = TestContact();
    c.flags &= ~SubGHzContact::kTest;
    EXPECT_FALSE(c.IsValid());
    c = Contact();
    c.flags |= SubGHzContact::kTestAllOutputs;
    EXPECT_FALSE(c.IsValid());
    c = Contact();
    c.flags |= SubGHzContact::kTestRemove;
    EXPECT_FALSE(c.IsValid());
}

/** Dictionary **/

TEST(ContactAircraft, ContactCreatesAircraft) {
    set_time_since_boot_ms(5000);
    AD dict;
    ContactAircraft* ac = Ingest(dict, Contact());
    ASSERT_NE(ac, nullptr);
    EXPECT_EQ(Aircraft::UIDToAircraftType(ac->GetUID()), Aircraft::kAircraftTypeContact);
    EXPECT_EQ(ac->address, 0x123456u);
    EXPECT_FALSE(ac->HasICAOAddress());
    EXPECT_NEAR(AWBToDeg(ac->latitude_awb), 46.5, 1e-6);
    EXPECT_NEAR(AWBToDeg(ac->longitude_awb), 7.25, 1e-6);
    EXPECT_EQ(ac->gnss_altitude_ft, 4921);
    EXPECT_EQ(ac->speed_kts, 97);
    EXPECT_FLOAT_EQ(ac->direction_deg, 90.0f);
    EXPECT_EQ(ac->gnss_vertical_rate_fpm, -295);
    EXPECT_EQ(ac->GetEmitterCategory(), ADSBTypes::kEmitterCategoryGliderSailplane);
    EXPECT_EQ(ac->GetQuality().nac_p, 9);
    EXPECT_FALSE(ac->IsOnGround());
    EXPECT_TRUE(ac->HasBitFlag(ContactAircraft::kBitFlagLocalOnly));
    EXPECT_FALSE(ac->HasBitFlag(ContactAircraft::kBitFlagTest));
    EXPECT_EQ(ac->last_message_signal_strength_dbm, -70);
    EXPECT_EQ(ac->last_position_update_ms, 5000u);

    // A contact without fields marks them invalid.
    SubGHzContact bare;
    bare.address = 0x123456;
    bare.flags |= SubGHzContact::kOnGround;
    ac = Ingest(dict, bare);
    EXPECT_EQ(dict.GetNumAircraft(), 1);
    EXPECT_TRUE(ac->IsOnGround());
    EXPECT_EQ(ac->flags, 1u << ContactAircraft::kBitFlagLocalOnly);

    dict.Update(5000);
    EXPECT_EQ(dict.metrics.num_contact_aircraft, 1);
    EXPECT_EQ(dict.metrics.valid_contact_frames, 2);
    EXPECT_EQ(dict.metrics.num_adsl_aircraft + dict.metrics.num_mode_s_aircraft + dict.metrics.num_uat_aircraft, 0);
    EXPECT_EQ(ac->metrics.valid_frames, 2);
}

TEST(ContactAircraft, NACpFromAccuracy) {
    const std::map<uint8_t, uint8_t> kNACp = {{0, 0}, {2, 11}, {3, 10}, {9, 10}, {10, 9}, {29, 9},
                                              {30, 8}, {92, 8}, {93, 7}, {185, 7}, {186, 6}, {255, 6}};
    for (const auto& [accuracy_m, nac_p] : kNACp) {
        ContactAircraft ac;
        ac.horizontal_accuracy_m = accuracy_m;
        EXPECT_EQ(ac.GetQuality().nac_p, nac_p) << int{accuracy_m};
    }
}

TEST(ContactAircraft, AddressTypesDontShareEntries) {
    AD dict;
    Ingest(dict, Contact(0xFFFF00, SubGHzContact::kAddressICAO));
    Ingest(dict, Contact(0xFFFF00, SubGHzContact::kAddressDevice));
    Ingest(dict, Contact(0xFFFF00, SubGHzContact::kAddressRandom));
    Ingest(dict, TestContact(0));
    EXPECT_EQ(dict.GetNumAircraft(), 4);
}

TEST(ContactAircraft, PrunedLikeOtherAircraftButTestContactsSooner) {
    set_time_since_boot_ms(1000);
    AD dict;
    Ingest(dict, Contact());
    Ingest(dict, TestContact());
    dict.Update(1000 + AD::kTestContactPruneIntervalMs);
    EXPECT_EQ(dict.GetNumAircraft(), 2);
    dict.Update(1001 + AD::kTestContactPruneIntervalMs);
    EXPECT_EQ(dict.GetNumAircraft(), 1);
    EXPECT_TRUE(dict.ContainsAircraft(UID(Contact())));
    dict.Update(61000);
    EXPECT_EQ(dict.GetNumAircraft(), 1);
    dict.Update(61001);
    EXPECT_EQ(dict.GetNumAircraft(), 0);
}

TEST(ContactAircraft, NeverAReceiverPositionReference) {
    AD dict;
    Ingest(dict, Contact());
    dict.Update(get_time_since_boot_ms());
    uint32_t lat, lon;
    int32_t gnss_ft, baro_ft, speed_kts;
    float heading_deg;
    EXPECT_FALSE(dict.GetLowestAircraftPosition(lat, lon, gnss_ft, baro_ft, heading_deg, speed_kts));
}

TEST(ContactAircraft, TestContactsLeaveAFullDictionaryAlone) {
    AD dict;
    for (uint32_t i = 0; i < AD::kMaxNumAircraft; i++) dict.InsertAircraft(ModeSAircraft(0x400000 + i));
    ASSERT_EQ(dict.GetNumAircraft(), AD::kMaxNumAircraft);
    EXPECT_EQ(Ingest(dict, TestContact()), nullptr);
    for (uint32_t i = 0; i < AD::kMaxNumAircraft; i++) ASSERT_TRUE(dict.ContainsAircraft(0x400000 + i));
}

// A running test has the newest reports in the dictionary, and still gives way.
TEST(ContactAircraft, TestContactsMakeRoomForRealAircraft) {
    set_time_since_boot_ms(1000);
    AD dict;
    const uint32_t kNumReal = AD::kMaxNumAircraft - 16;
    for (uint32_t i = 0; i < kNumReal; i++) dict.InsertAircraft(ModeSAircraft(0x400000 + i));
    set_time_since_boot_ms(2000);
    for (uint8_t i = 0; i < 16; i++) ASSERT_NE(Ingest(dict, TestContact(i)), nullptr);
    ASSERT_EQ(dict.GetNumAircraft(), AD::kMaxNumAircraft);

    // 16 more real aircraft, with the test reporting on: each takes the place of a test aircraft, for good.
    for (uint32_t i = 0; i < 16; i++) {
        ASSERT_NE(dict.GetAircraftPtr<ModeSAircraft>(0x500000 + i), nullptr);
        for (uint8_t j = 0; j < 16; j++) Ingest(dict, TestContact(j));
        uint32_t num_tests = 0;
        for (const auto& [uid, entry] : dict.dict) num_tests += AD::IsTestContact(entry);
        ASSERT_EQ(num_tests, 15 - i);
        ASSERT_EQ(dict.GetNumAircraft(), AD::kMaxNumAircraft);
    }
    for (uint32_t i = 0; i < kNumReal; i++) ASSERT_TRUE(dict.ContainsAircraft(0x400000 + i));

    // None left: one real aircraft goes, as without a test.
    dict.GetAircraftPtr<ModeSAircraft>(0x600000);
    EXPECT_EQ(dict.GetNumAircraft(), AD::kMaxNumAircraft);
    EXPECT_TRUE(dict.ContainsAircraft(0x600000));

    // With a place free, the test is back, and gives way again.
    dict.RemoveAircraft(0x600000);
    EXPECT_NE(Ingest(dict, TestContact()), nullptr);
    dict.GetAircraftPtr<ModeSAircraft>(0x600001);
    EXPECT_FALSE(dict.ContainsAircraft(UID(TestContact())));
    EXPECT_TRUE(dict.ContainsAircraft(0x600001));
}

// Contacts from a receiver are real aircraft: they don't give way to others.
TEST(ContactAircraft, ReceivedContactsKeepTheirPlaces) {
    set_time_since_boot_ms(1000);
    AD dict;
    for (uint32_t i = 0; i < AD::kMaxNumAircraft - 2; i++) dict.InsertAircraft(ModeSAircraft(0x400000 + i));
    set_time_since_boot_ms(2000);
    Ingest(dict, Contact());
    Ingest(dict, TestContact());
    dict.GetAircraftPtr<ModeSAircraft>(0x500000);
    dict.GetAircraftPtr<ModeSAircraft>(0x500001);
    EXPECT_TRUE(dict.ContainsAircraft(UID(Contact())));
    EXPECT_FALSE(dict.ContainsAircraft(UID(TestContact())));
}

// One ICAO address: direct ADS-B, then ADS-L, then the contact, as long as their positions are fresh.
TEST(ContactAircraft, ReportedOnlyWithoutABetterSource) {
    set_time_since_boot_ms(10000);
    AD dict;
    const uint32_t kICAO = 0xBEE001;
    const uint32_t contact_uid = UID(Contact(kICAO, SubGHzContact::kAddressICAO));
    Ingest(dict, Contact(kICAO, SubGHzContact::kAddressICAO));
    Ingest(dict, Contact(kICAO, SubGHzContact::kAddressDevice));
    EXPECT_TRUE(dict.IsPreferredReportForAddress(contact_uid, 10000));

    const uint32_t adsl_uid = ADSLAircraft::AddressToUID(kICAO, DecodedADSLPacket::kAddressMappingICAO);
    ADSLAircraft* adsl = dict.GetAircraftPtr<ADSLAircraft>(adsl_uid);
    adsl->WriteBitFlag(ADSLAircraft::kBitFlagPositionValid, true);
    adsl->last_position_update_ms = 10000;
    EXPECT_FALSE(dict.IsPreferredReportForAddress(contact_uid, 10000));
    EXPECT_TRUE(dict.IsPreferredReportForAddress(adsl_uid, 10000));

    ModeSAircraft* mode_s = dict.GetAircraftPtr<ModeSAircraft>(kICAO);
    mode_s->WriteBitFlag(ModeSAircraft::kBitFlagPositionValid, true);
    mode_s->last_position_update_ms = 10000;
    EXPECT_TRUE(dict.IsPreferredReportForAddress(kICAO, 10000));
    EXPECT_FALSE(dict.IsPreferredReportForAddress(adsl_uid, 10000));

    // The contact takes over once the others are stale.
    set_time_since_boot_ms(26000);
    Ingest(dict, Contact(kICAO, SubGHzContact::kAddressICAO));
    EXPECT_TRUE(dict.IsPreferredReportForAddress(contact_uid, 26000));
    EXPECT_FALSE(dict.IsPreferredReportForAddress(kICAO, 26000));

    // A device address with the same digits is another aircraft.
    EXPECT_TRUE(dict.IsPreferredReportForAddress(UID(Contact(kICAO, SubGHzContact::kAddressDevice)), 10000));
}

// A local only contact isn't on network feeds, so it can't replace an aircraft there.
TEST(ContactAircraft, LocalOnlyContactHidesNoAircraftFromNetworkFeeds) {
    const uint32_t kICAO = 0xBEE001;
    const uint32_t adsl_uid = ADSLAircraft::AddressToUID(kICAO, DecodedADSLPacket::kAddressMappingICAO);
    SubGHzContact contact = Contact(kICAO, SubGHzContact::kAddressICAO);
    // What one report sends for the address: the entries that pass both checks, as in comms_reporting.cpp.
    auto reported = [](const AD& dict, uint32_t now_ms, bool network_feed) {
        std::vector<uint32_t> uids;
        for (const auto& [uid, entry] : dict.dict) {
            if (AD::MayReport(entry, AD::kTestMarkClear, network_feed) &&
                dict.IsPreferredReportForAddress(uid, now_ms, network_feed)) {
                uids.push_back(uid);
            }
        }
        return uids;
    };
    for (uint32_t real_uid : {kICAO, adsl_uid}) {
        for (bool local_only : {true, false}) {
            set_time_since_boot_ms(10000);
            AD dict;
            if (real_uid == kICAO) {
                ModeSAircraft* mode_s = dict.GetAircraftPtr<ModeSAircraft>(kICAO);
                mode_s->WriteBitFlag(ModeSAircraft::kBitFlagPositionValid, true);
                mode_s->last_position_update_ms = 10000;
            } else {
                ADSLAircraft* adsl = dict.GetAircraftPtr<ADSLAircraft>(adsl_uid);
                adsl->WriteBitFlag(ADSLAircraft::kBitFlagPositionValid, true);
                adsl->last_position_update_ms = 10000;
            }
            // Its position is old, the contact's is new.
            set_time_since_boot_ms(30000);
            contact.flags = local_only ? contact.flags | SubGHzContact::kLocalOnly
                                       : contact.flags & ~SubGHzContact::kLocalOnly;
            Ingest(dict, contact);
            EXPECT_EQ(reported(dict, 30000, false), std::vector<uint32_t>{UID(contact)});
            EXPECT_EQ(reported(dict, 30000, true), std::vector<uint32_t>{local_only ? real_uid : UID(contact)});
        }
    }
}

// NUM_AIRCRAFT of the CSBee statistics and the MQTT metrics, on network feeds.
TEST(ContactAircraft, LocalOnlyContactsDontCountOnNetworkFeeds) {
    set_time_since_boot_ms(1000);
    AD dict;
    dict.InsertAircraft(ModeSAircraft(0x400000));
    dict.GetAircraftPtr<ModeSAircraft>(0x400000)->last_message_timestamp_ms = 1000;
    dict.Update(1000);
    EXPECT_EQ(dict.GetNumNetworkFeedAircraft(), 1);
    for (uint8_t i = 0; i < 4; i++) Ingest(dict, TestContact(i));  // LOCAL
    Ingest(dict, Contact());                                       // A receiver's, local only.
    EXPECT_EQ(dict.GetNumNetworkFeedAircraft(), 1);                // Not even before the next Update().
    dict.Update(1001);
    EXPECT_EQ(dict.GetNumAircraft(), 6);
    EXPECT_EQ(dict.GetNumNetworkFeedAircraft(), 1);
    for (uint8_t i = 0; i < 4; i++) Ingest(dict, TestContact(i, 0));  // FEEDS: they are on the feed, too.
    dict.Update(1002);
    EXPECT_EQ(dict.GetNumNetworkFeedAircraft(), 5);
}

TEST(ContactAircraft, Ownship) {
    EXPECT_TRUE(AD::IsOwnship(UID(Contact(0xBEE001, SubGHzContact::kAddressICAO)), 0xBEE001));
    EXPECT_FALSE(AD::IsOwnship(UID(Contact(0xBEE001, SubGHzContact::kAddressDevice)), 0xBEE001));
    EXPECT_FALSE(AD::IsOwnship(UID(TestContact()), SubGHzContact::kTestAddressBase));
}

/** Where contacts may go **/

TEST(ContactOutputs, LocalOnlyContactsStayOffNetworkFeeds) {
    SubGHzContact c = Contact();
    for (AD::TestMark mark : {AD::kTestMarkClear, AD::kTestMarkSimulatedFlag, AD::kTestMarkNone}) {
        EXPECT_TRUE(AD::MayReport(Entry(c), mark, false));
        EXPECT_FALSE(AD::MayReport(Entry(c), mark, true));
    }
    c.flags &= ~SubGHzContact::kLocalOnly;
    for (AD::TestMark mark : {AD::kTestMarkClear, AD::kTestMarkSimulatedFlag, AD::kTestMarkNone}) {
        EXPECT_TRUE(AD::MayReport(Entry(c), mark, false));
        EXPECT_TRUE(AD::MayReport(Entry(c), mark, true));
    }
}

TEST(ContactOutputs, TestContacts) {
    struct Case {
        uint16_t flags;
        bool local[3], feed[3];  // By TestMark.
    };
    const Case kCases[] = {
        {SubGHzContact::kLocalOnly, {true, false, false}, {false, false, false}},  // LOCAL
        {0, {true, false, false}, {true, false, false}},                           // FEEDS
        {SubGHzContact::kTestAllOutputs, {true, true, true}, {true, true, false}}, // ALL: never GDL90 on a feed.
    };
    for (const Case& c : kCases) {
        const AD::AircraftEntry entry = Entry(TestContact(0, c.flags));
        for (uint8_t mark = 0; mark < 3; mark++) {
            const AD::TestMark m = static_cast<AD::TestMark>(mark);
            EXPECT_EQ(AD::MayReport(entry, m, false), c.local[mark]) << c.flags << " " << int{mark};
            EXPECT_EQ(AD::MayReport(entry, m, true), c.feed[mark]) << c.flags << " " << int{mark};
        }
    }
}

TEST(ContactOutputs, OtherAircraftGoEverywhere) {
    for (const AD::AircraftEntry& entry : {AD::AircraftEntry(ModeSAircraft()), AD::AircraftEntry(UATAircraft()),
                                           AD::AircraftEntry(RemoteIDAircraft()), AD::AircraftEntry(ADSLAircraft())}) {
        for (uint8_t mark = 0; mark < 3; mark++) {
            EXPECT_TRUE(AD::MayReport(entry, static_cast<AD::TestMark>(mark), false));
            EXPECT_TRUE(AD::MayReport(entry, static_cast<AD::TestMark>(mark), true));
        }
    }
}

// GDL90 on Bluetooth and the device's WiFi goes through IsReportedTraffic(), like FLARM NMEA (see its test).
TEST(ContactOutputs, PilotTrafficReportsLeaveTestContactsOut) {
    AD dict;
    auto reported = [&dict](const SubGHzContact& c) {
        Ingest(dict, c);
        auto itr = dict.dict.find(UID(c));
        return dict.IsReportedTraffic(itr->first, itr->second, get_time_since_boot_ms(), AircraftReportFilter(),
                                      AD::kNoOwnshipICAOAddress);
    };
    EXPECT_TRUE(reported(Contact()));
    EXPECT_FALSE(reported(TestContact()));
    EXPECT_FALSE(reported(TestContact(0, 0)));
    EXPECT_TRUE(reported(TestContact(0, SubGHzContact::kTestAllOutputs)));
    EXPECT_FALSE(reported(TestContact()));  // The next report withdraws it.
}

TEST(ContactOutputs, NoRawOrBeastFrames) {
    char buf[kRawUATADSBFrameMaxNumChars] = "untouched";
    const RawSubGHzPacket packet = Contact().ToPacket();
    EXPECT_FALSE(SubGHzPacketHasRawFrame(packet));
    EXPECT_EQ(BuildRawSubGHzFrame(packet, buf), 0);
    EXPECT_STREQ(buf, "untouched");
    EXPECT_NE(packet.protocol, RawSubGHzPacket::kProtocolUATADSB);  // ReportBeast() takes only these.
}

TEST(ContactOutputs, UnknownProtocolIsDropped) {
    // The bytes of a valid UAT packet under an unknown tag: neither decoded nor printed as UAT.
    RawSubGHzPacket packet("00a66ef135445d525a0c05191190212048006cb82bc4d53a5b2bb0a8ec6e", -60, 0, 0x123456);
    ASSERT_TRUE(DecodedUATADSBPacket(packet).is_valid);
    AD dict;
    EXPECT_TRUE(dict.IngestSubGHzPacket(packet));
    EXPECT_EQ(dict.GetNumAircraft(), 1);
    packet.protocol = 3;
    AD other;
    EXPECT_FALSE(other.IngestSubGHzPacket(packet));
    EXPECT_EQ(other.GetNumAircraft(), 0);
    char buf[kRawUATADSBFrameMaxNumChars];
    EXPECT_FALSE(SubGHzPacketHasRawFrame(packet));
    EXPECT_EQ(BuildRawSubGHzFrame(packet, buf), 0);
}

/** Encoders **/

TEST(ContactOutputs, CSBee) {
    AD dict;
    ContactAircraft* ac = Ingest(dict, Contact());
    ac->UpdateMetrics();
    EXPECT_EQ(CSBee(*ac), "#X:123456,1,23F,9,46.50000,7.25000,4921,90,97,-295,10,-70,1,1,C3CC\r\n");
    ac = Ingest(dict, TestContact(1, SubGHzContact::kTestAllOutputs));
    EXPECT_EQ(CSBee(*ac).substr(0, 18), "#X:FFFF01,3,C3F,9,");
}

TEST(ContactOutputs, AircraftJSON) {
    set_time_since_boot_ms(1000);
    AD dict;
    EXPECT_EQ(JSON(*Ingest(dict, Contact()), 1500),
              "{\"hex\":\"~123456\",\"type\":\"custom\",\"link\":\"custom\",\"addr_type\":\"device\",\"local_only\":true,"
              "\"category\":\"B1\",\"lat\":46.50000,\"lon\":7.25000,\"seen_pos\":0.5,\"alt_geom\":4921,\"gs\":97,"
              "\"track\":90.0,\"geom_rate\":-295,\"nac_p\":9,\"hacc\":10,\"rssi\":-70,\"messages\":1}\n");
    EXPECT_EQ(JSON(*Ingest(dict, TestContact(9, 0))),
              "{\"hex\":\"~ffff09\",\"type\":\"custom\",\"link\":\"custom\",\"addr_type\":\"test\",\"test\":true,"
              "\"flight\":\"TEST10\",\"category\":\"B1\",\"lat\":46.50000,\"lon\":7.25000,\"alt_geom\":4921,\"gs\":97,"
              "\"track\":90.0,\"geom_rate\":-295,\"nac_p\":9,\"hacc\":10,\"rssi\":-70,\"messages\":1}\n");
    SubGHzContact icao;
    icao.address = 0xBEE001;
    icao.address_type = SubGHzContact::kAddressICAO;
    icao.flags = SubGHzContact::kOnGround;
    EXPECT_EQ(JSON(*Ingest(dict, icao)),
              "{\"hex\":\"bee001\",\"type\":\"custom\",\"link\":\"custom\",\"addr_type\":\"icao\",\"category\":\"A0\","
              "\"on_ground\":1,\"rssi\":-70,\"messages\":1}\n");
}

TEST(ContactOutputs, LiveMapShowsContacts) {
    AD dict;
    Ingest(dict, Contact());
    Ingest(dict, TestContact());
    uint32_t uids[4];
    const uint16_t num_uids = ListAircraftJSONLiveMapUIDs(dict, get_time_since_boot_ms(), uids, 4);
    ASSERT_EQ(num_uids, 2);
    char buf[2 * kAircraftJSONMessageStrMaxLen];
    uint16_t next = 0;
    const uint16_t len =
        WriteAircraftJSONLiveMapArray(dict, get_time_since_boot_ms(), uids, num_uids, next, buf, sizeof(buf));
    const std::string array(buf, len);
    EXPECT_NE(array.find("\"~123456\""), std::string::npos);
    EXPECT_NE(array.find("\"flight\":\"TEST01\""), std::string::npos);
}

TEST(ContactOutputs, MAVLink) {
    set_time_since_boot_ms(1000);
    AD dict;
    mavlink_adsb_vehicle_t msg = GeometricAircraftToMAVLINKADSBVehicleMessage(*Ingest(dict, Contact()));
    EXPECT_EQ(msg.ICAO_address, 0x41123456u);  // Keeps the type bits: no ICAO address.
    EXPECT_EQ(msg.lat, 465000000);
    EXPECT_EQ(msg.lon, 72500000);
    EXPECT_NEAR(msg.altitude, 1500000, 1000);
    EXPECT_EQ(msg.altitude_type, ADSB_ALTITUDE_TYPE_GEOMETRIC);
    EXPECT_EQ(msg.heading, 9000);
    EXPECT_NEAR(msg.hor_velocity, 5000, 100);
    EXPECT_NEAR(msg.ver_velocity, -150, 100);  // Whole m/s, like every aircraft type.
    EXPECT_EQ(msg.emitter_type, ADSB_EMITTER_TYPE_GLIDER);
    EXPECT_EQ(msg.flags, ADSB_FLAGS_VALID_COORDS | ADSB_FLAGS_VALID_ALTITUDE | ADSB_FLAGS_VALID_HEADING |
                             ADSB_FLAGS_VALID_VELOCITY | ADSB_FLAGS_VERTICAL_VELOCITY_VALID);
    EXPECT_STREQ(msg.callsign, "");

    msg = GeometricAircraftToMAVLINKADSBVehicleMessage(*Ingest(dict, TestContact(2)));
    EXPECT_EQ(msg.ICAO_address, 0x43FFFF02u);
    EXPECT_TRUE(msg.flags & ADSB_FLAGS_SIMULATED);
    EXPECT_TRUE(msg.flags & ADSB_FLAGS_VALID_CALLSIGN);
    EXPECT_STREQ(msg.callsign, "TEST03");

    msg = GeometricAircraftToMAVLINKADSBVehicleMessage(*Ingest(dict, Contact(0xBEE001, SubGHzContact::kAddressICAO)));
    EXPECT_EQ(msg.ICAO_address, 0xBEE001u);
}

TEST(ContactOutputs, GDL90) {
    AD dict;
    BaroAltitude no_baro_altitude;
    GDL90Reporter gdl90(no_baro_altitude);
    auto message = [&gdl90](const ContactAircraft& ac) {
        uint8_t frame[GDL90Reporter::kGDL90MessageMaxLenBytes];
        const uint16_t len = gdl90.WriteGDL90TargetReportMessage(frame, sizeof(frame), ac, false);
        std::string out;
        for (uint16_t i = 1; i + 1 < len; i++) {
            out += static_cast<char>(frame[i] == 0x7D ? frame[++i] ^ 0x20 : frame[i]);
        }
        return out;
    };
    std::string m = message(*Ingest(dict, Contact()));
    ASSERT_EQ(m.size(), 30u);
    EXPECT_EQ(m[0], 20);
    EXPECT_EQ(m[1] & 0xF, GDL90Reporter::GDL90TargetReportData::kAddressTypeADSBWithSelfAssignedAddress);
    EXPECT_EQ(m.substr(2, 3), "\x12\x34\x56");
    EXPECT_EQ(m[13], 9);  // NIC 0 (unknown), NACp 9.
    EXPECT_EQ(m[18], ADSBTypes::kEmitterCategoryGliderSailplane);
    EXPECT_EQ(m.substr(19, 8), "123456  ");
    EXPECT_EQ(message(*Ingest(dict, TestContact(15))).substr(19, 8), "TEST16  ");
    EXPECT_EQ(message(*Ingest(dict, Contact(0xBEE001, SubGHzContact::kAddressICAO)))[1] & 0xF,
              GDL90Reporter::GDL90TargetReportData::kAddressTypeADSBWithICAOAddress);
}

TEST(ContactOutputs, ASTERIX) {
    set_time_since_boot_ms(1000);
    AD dict;
    ASTERIXReporter::ReportContext ctx;
    ctx.timestamp_ms = 1000;
    ASTERIXReporter::CAT021TargetReport r;
    ASSERT_TRUE(ASTERIXReporter::BuildCAT021Report(r, *Ingest(dict, Contact()), ctx));
    EXPECT_EQ(r.address, 0x123456u);
    EXPECT_EQ(r.address_type, ASTERIXReporter::kAddressTypeAnonymous);
    EXPECT_EQ(r.service_id, 7);
    EXPECT_FALSE(r.simulated);
    EXPECT_FALSE(r.has_callsign);
    EXPECT_FALSE(r.has_flight_level);
    EXPECT_EQ(r.geometric_height_ft, 4921);
    EXPECT_EQ(r.nac_p, 9);
    EXPECT_FALSE(r.has_target_status);

    ASSERT_TRUE(ASTERIXReporter::BuildCAT021Report(r, *Ingest(dict, TestContact()), ctx));
    EXPECT_TRUE(r.simulated);
    EXPECT_STREQ(r.callsign, "TEST01");
    uint8_t record[ASTERIXReporter::kCAT021RecordMaxLenBytes];
    ASSERT_GT(ASTERIXReporter::WriteCAT021Record(record, sizeof(record), r), 0);
    uint8_t fspec_len = 1;
    while (record[fspec_len - 1] & 1) fspec_len++;
    // I021/010 takes 2 bytes, then I021/040: ATP and extension, then SIM.
    EXPECT_EQ(record[fspec_len + 2] >> 5, ASTERIXReporter::kAddressTypeAnonymous);
    EXPECT_EQ(record[fspec_len + 3] & 0x20, 0x20);

    SubGHzContact no_position;
    no_position.address = 0x654321;
    EXPECT_FALSE(ASTERIXReporter::BuildCAT021Report(r, *Ingest(dict, no_position), ctx));
}

TEST(ContactOutputs, FLARMNMEA) {
    AD dict;
    dict.SetReferencePosition(DegToAWB(46.5), DegToAWB(7.2));
    FLARMNMEAReporter::Target target;
    ASSERT_TRUE(FLARMNMEAReporter::TargetFromAircraft(target, *Ingest(dict, Contact())));
    EXPECT_EQ(target.id, 0x123456u);
    EXPECT_EQ(target.id_type, FLARMNMEAReporter::kIDTypeRandom);
    EXPECT_EQ(target.source, FLARMNMEAReporter::kSourceNone);
    EXPECT_EQ(target.type, FLARMNMEAReporter::kAircraftTypeGlider);
    EXPECT_TRUE(target.distance_valid);
    EXPECT_NEAR(target.distance_m, 3837, 10);
    EXPECT_EQ(target.geometric_altitude_ft, 4921);
    ASSERT_TRUE(FLARMNMEAReporter::TargetFromAircraft(target,
                                                      *Ingest(dict, Contact(0xBEE001, SubGHzContact::kAddressICAO))));
    EXPECT_EQ(target.id_type, FLARMNMEAReporter::kIDTypeICAO);

    // Never a test contact, whatever the test covers.
    for (uint16_t flags : {uint16_t{SubGHzContact::kLocalOnly}, uint16_t{0}, uint16_t{SubGHzContact::kTestAllOutputs}}) {
        EXPECT_FALSE(FLARMNMEAReporter::TargetFromAircraft(target, *Ingest(dict, TestContact(0, flags)))) << flags;
    }
}

/** AT+CONTACT_TEST **/

namespace {
const char* Parse(std::vector<std::string_view> args, ContactTest::Config& config) {
    return ContactTest::ParseArgs(args.data(), args.size(), config);
}

const GeoReference kCenter(DegToAWB(46.5), DegToAWB(7.25));

// Runs the test like the main loop does, up to (not at) end_ms, and puts what it sends into the dictionary.
uint32_t RunTest(ContactTest& test, AD& dict, uint32_t from_ms, uint32_t end_ms, bool position_is_fixed = true) {
    uint32_t num_packets = 0;
    for (uint32_t now_ms = from_ms; now_ms < end_ms; now_ms += 5) {
        set_time_since_boot_ms(now_ms);
        RawSubGHzPacket packet;
        if (test.Next(now_ms, position_is_fixed, packet)) {
            EXPECT_TRUE(dict.IngestSubGHzPacket(packet));
            num_packets++;
        }
        if (now_ms % 1000 == 0) dict.Update(now_ms);
    }
    return num_packets;
}

ContactTest::Config Config(uint8_t count, uint16_t duration_s = ContactTest::kDefaultDurationS,
                           ContactTest::Outputs outputs = ContactTest::kOutputsLocal) {
    ContactTest::Config config;
    config.count = count;
    config.duration_s = duration_s;
    config.outputs = outputs;
    return config;
}

ContactAircraft* TestAircraft(AD& dict, uint8_t index) {
    return dict.GetAircraftPtr<ContactAircraft>(UID(TestContact(index)), false);
}
}  // namespace

TEST(ContactTest, ParseArgs) {
    ContactTest::Config c;
    EXPECT_EQ(Parse({"4"}, c), nullptr);
    EXPECT_EQ(c.count, 4);
    EXPECT_EQ(c.source, SubGHzContact::kSourceCustom);
    EXPECT_EQ(c.duration_s, 60);
    EXPECT_EQ(c.outputs, ContactTest::kOutputsLocal);
    EXPECT_EQ(Parse({"16", "CUSTOM", "600", "ALL"}, c), nullptr);
    EXPECT_EQ(c.count, 16);
    EXPECT_EQ(c.duration_s, 600);
    EXPECT_EQ(c.outputs, ContactTest::kOutputsAll);
    EXPECT_EQ(Parse({"1", "", "", "FEEDS"}, c), nullptr);
    EXPECT_EQ(c.duration_s, 60);
    EXPECT_EQ(c.outputs, ContactTest::kOutputsFeeds);
    EXPECT_EQ(Parse({"0"}, c), nullptr);
    EXPECT_EQ(c.count, 0);

    for (const char* count : {"", "17", "-1", "x", "4x", "99999999999"}) EXPECT_NE(Parse({count}, c), nullptr) << count;
    EXPECT_NE(Parse({}, c), nullptr);
    EXPECT_NE(Parse({"4", "OTHER"}, c), nullptr);
    for (const char* seconds : {"0", "601", "1e3", "65596"}) {
        EXPECT_NE(Parse({"4", "", seconds}, c), nullptr) << seconds;
    }
    for (const char* outputs : {"all", "NONE", "1"}) EXPECT_NE(Parse({"4", "", "", outputs}, c), nullptr) << outputs;
}

TEST(ContactTest, NothingRunsAfterBoot) {
    ContactTest test;
    RawSubGHzPacket packet;
    EXPECT_FALSE(test.IsActive());
    EXPECT_FALSE(test.Next(1000, true, packet));
    EXPECT_FALSE(test.Next(100000, true, packet));
}

TEST(ContactTest, AircraftCircleTheReceiver) {
    for (double lat : {46.5, -33.0, 0.0, 78.0}) {
        for (double lon : {7.25, 179.99, -179.99}) {
            AD dict;
            dict.SetReferencePosition(DegToAWB(lat), DegToAWB(lon));
            ContactTest test;
            test.Start(Config(16, 600), GeoReference(DegToAWB(lat), DegToAWB(lon)), 500, 0);
            RunTest(test, dict, 0, 1000);
            std::vector<uint32_t> lat0;
            for (uint8_t i = 0; i < 16; i++) lat0.push_back(TestAircraft(dict, i)->latitude_awb);
            RunTest(test, dict, 1000, 60000);
            dict.Update(60000);
            ASSERT_EQ(dict.GetNumAircraft(), 16);
            for (uint8_t i = 0; i < 16; i++) {
                const ContactAircraft* ac = TestAircraft(dict, i);
                ASSERT_NE(ac, nullptr);
                const double radius_m = 2000 + 500 * i;
                EXPECT_NEAR(ac->distance_m, radius_m, radius_m * 0.01) << lat << "," << lon << " " << int{i};
                EXPECT_NEAR(ac->gnss_altitude_ft * 0.3048, 800 + 150 * i, 101);
                EXPECT_NEAR(ac->speed_kts, (30 + 5 * i) * 1.94384, 0.6);
                // Flies along the circle.
                const double across = ac->direction_deg - ac->bearing_bam16 * 360.0 / 65536;
                EXPECT_NEAR(std::cos(across * M_PI / 180), 0, 0.02);
                EXPECT_NE(ac->latitude_awb, lat0[i]);
                EXPECT_TRUE(ac->HasBitFlag(ContactAircraft::kBitFlagTest));
            }
        }
    }
}

// Track, speed and climb match the movement between two reports.
TEST(ContactTest, MotionIsConsistent) {
    for (uint8_t i = 0; i < 4; i++) {
        AD d;
        ContactTest t;
        t.Start(Config(4, 600), kCenter, 0, 0);
        RunTest(t, d, 0, 20000);
        const ContactAircraft a = *TestAircraft(d, i);
        RunTest(t, d, 20000, 21000);
        const ContactAircraft b = *TestAircraft(d, i);
        uint32_t distance_m;
        uint16_t bearing;
        CalculateDistanceAndBearing(GeoReference(a.latitude_awb, a.longitude_awb), b.latitude_awb, b.longitude_awb,
                                    distance_m, bearing);
        EXPECT_NEAR(distance_m, a.speed_kts * 0.514444, 1.5) << int{i};
        EXPECT_NEAR(std::cos((bearing * 360.0 / 65536 - a.direction_deg) * M_PI / 180), 1, 0.001) << int{i};
        EXPECT_NEAR(b.gnss_altitude_ft - a.gnss_altitude_ft, a.gnss_vertical_rate_fpm / 60.0, 3.4) << int{i};  // Whole m.
    }
}

TEST(ContactTest, EndsAfterItsTime) {
    set_time_since_boot_ms(0);
    AD dict;
    Ingest(dict, Contact());  // A real contact outlives the test.
    ContactTest test;
    test.Start(Config(4, 10), kCenter, 0, 0);
    EXPECT_EQ(test.RemainingS(0), 10);
    EXPECT_EQ(RunTest(test, dict, 0, 10000), 40u);  // Once a second each.
    EXPECT_EQ(dict.GetNumAircraft(), 5);
    EXPECT_EQ(test.RemainingS(9999), 1);
    EXPECT_EQ(RunTest(test, dict, 10000, 10050), 4u);  // Removed at once, not when they go stale.
    EXPECT_EQ(dict.GetNumAircraft(), 1);
    EXPECT_FALSE(test.IsActive());
    EXPECT_EQ(test.RemainingS(10050), 0);
    EXPECT_EQ(RunTest(test, dict, 10050, 30000), 0u);
}

TEST(ContactTest, LongestTest) {
    AD dict;
    ContactTest test;
    const uint32_t start_ms = UINT32_MAX - 300000;  // The clock wraps halfway.
    test.Start(Config(1, ContactTest::kMaxDurationS), kCenter, 0, start_ms);
    uint32_t num_packets = 0;
    RawSubGHzPacket packet;
    for (uint32_t elapsed_ms = 0; elapsed_ms < 700000; elapsed_ms += 50) {
        if (test.Next(start_ms + elapsed_ms, true, packet)) num_packets++;
    }
    EXPECT_EQ(num_packets, 601u);  // 600 reports and the removal.
    EXPECT_FALSE(test.IsActive());
}

TEST(ContactTest, StopAndRestart) {
    AD dict;
    ContactTest test;
    test.Start(Config(8), kCenter, 0, 0);
    RunTest(test, dict, 0, 3000);
    EXPECT_EQ(dict.GetNumAircraft(), 8);
    // Fewer aircraft: the others go.
    test.Start(Config(3), kCenter, 0, 3000);
    RunTest(test, dict, 3000, 3100);
    EXPECT_EQ(dict.GetNumAircraft(), 3);
    EXPECT_NE(TestAircraft(dict, 2), nullptr);
    test.Stop();
    EXPECT_TRUE(test.IsActive());
    RunTest(test, dict, 3100, 3200);
    EXPECT_EQ(dict.GetNumAircraft(), 0);
    EXPECT_FALSE(test.IsActive());
}

// The processor that makes the contacts reboots: nothing sends them any more, and they go within seconds.
TEST(ContactTest, GoneSoonAfterTheLastReport) {
    AD dict;
    {
        ContactTest test;
        test.Start(Config(4, 600), kCenter, 0, 0);
        RunTest(test, dict, 0, 3000);
    }
    EXPECT_EQ(dict.GetNumAircraft(), 4);
    ContactTest after_reboot;
    EXPECT_EQ(RunTest(after_reboot, dict, 3000, 9000), 0u);
    EXPECT_EQ(dict.GetNumAircraft(), 0);
}

TEST(ContactTest, AllOutputsOnlyWithAFixedPosition) {
    auto flags = [](ContactTest::Outputs outputs, bool position_is_fixed) {
        AD dict;
        ContactTest test;
        test.Start(Config(1, 60, outputs), kCenter, 0, 0);
        RunTest(test, dict, 0, 1000, position_is_fixed);
        const ContactAircraft* ac = TestAircraft(dict, 0);
        EXPECT_TRUE(ac->HasBitFlag(ContactAircraft::kBitFlagTest));
        return std::make_pair(ac->HasBitFlag(ContactAircraft::kBitFlagLocalOnly),
                              ac->HasBitFlag(ContactAircraft::kBitFlagTestAllOutputs));
    };
    for (bool fixed : {false, true}) {
        EXPECT_EQ(flags(ContactTest::kOutputsLocal, fixed), std::make_pair(true, false));
        EXPECT_EQ(flags(ContactTest::kOutputsFeeds, fixed), std::make_pair(false, false));
        EXPECT_EQ(flags(ContactTest::kOutputsAll, fixed), std::make_pair(false, fixed));
    }

    // The position source changes during a test: within a second the pilot outputs stop, and the others go on.
    AD dict;
    ContactTest test;
    test.Start(Config(16, 60, ContactTest::kOutputsAll), kCenter, 0, 0);
    auto num_all_outputs = [&dict]() {
        uint8_t num = 0;
        for (uint8_t i = 0; i < 16; i++) num += TestAircraft(dict, i)->HasBitFlag(ContactAircraft::kBitFlagTestAllOutputs);
        return num;
    };
    RunTest(test, dict, 0, 2500, true);
    EXPECT_EQ(num_all_outputs(), 16);
    RunTest(test, dict, 2500, 3500, false);
    EXPECT_EQ(num_all_outputs(), 0);
    EXPECT_EQ(dict.GetNumAircraft(), 16);
}

// Only a position the user entered: a GNSS or ICAO source may be in an aircraft, moving, standing or without a fix.
TEST(ContactTest, PositionSources) {
    using RxPosition = SettingsManager::RxPosition;
    const ContactTest::Config local = Config(4), feeds = Config(4, 60, ContactTest::kOutputsFeeds),
                              all = Config(4, 60, ContactTest::kOutputsAll);
    for (int source = 0; source < RxPosition::kNumPositionSources; source++) {
        RxPosition position;
        position.source = static_cast<RxPosition::PositionSource>(source);
        const bool fixed = source == RxPosition::kPositionSourceFixed;
        for (int32_t speed_kts : {0, 15, 100}) {
            position.speed_kts = speed_kts;
            EXPECT_EQ(ContactTest::IsFixedPosition(position), fixed) << source;
            for (bool available : {false, true}) {
                EXPECT_EQ(ContactTest::CheckPosition(local, position, available) == nullptr, available) << source;
                EXPECT_EQ(ContactTest::CheckPosition(feeds, position, available) == nullptr, available) << source;
                EXPECT_EQ(ContactTest::CheckPosition(all, position, available) == nullptr, fixed && available) << source;
                if (!fixed) EXPECT_EQ(std::string(ContactTest::CheckPosition(all, position, available)).find("ALL "), 0u);
            }
        }
    }
}

TEST(ContactTest, CenterAltitude) {
    EXPECT_EQ(ContactTest::CenterAltitudeM(1000), 305);
    EXPECT_EQ(ContactTest::CenterAltitudeM(INT32_MIN), 0);
}
