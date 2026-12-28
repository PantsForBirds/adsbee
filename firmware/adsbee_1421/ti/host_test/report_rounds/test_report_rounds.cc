// Aircraft reports on the 1421's console (common/comms/comms_reporting.cpp) with a simulated UART: a round goes out in
// short passes of the main loop, never waits for the UART and reports every aircraft once.

#include <algorithm>
#include <functional>
#include <map>
#include <string>
#include <vector>

#include "adsbee.hh"
#include "comms.hh"
#include "gtest/gtest.h"
#include "mavlink_utils.hh"

ADSBee adsbee;
CommsManager comms_manager;
SettingsManager settings_manager;

namespace {

using Protocol = SettingsManager::ReportingProtocol;

constexpr Protocol kProtocols[] = {SettingsManager::kCSBee, SettingsManager::kMAVLINK1,     SettingsManager::kMAVLINK2,
                                   SettingsManager::kGDL90, SettingsManager::kAircraftJSON, SettingsManager::kASTERIX};

// Addresses without the bytes that GDL90 escapes.
uint32_t Address(int i) {
    return 0xA10101 + (static_cast<uint32_t>(i / 100) << 16) + static_cast<uint32_t>(i % 100) * 0x0101;
}

void AddAircraft(int i) {
    ModeSAircraft aircraft(Address(i));
    snprintf(aircraft.callsign, sizeof(aircraft.callsign), "TST%04d", i);
    aircraft.latitude_awb = FloatDegToAWB(30.0f + 0.01f * static_cast<float>(i));
    aircraft.longitude_awb = FloatDegToAWB(-120.0f + 0.01f * static_cast<float>(i));
    aircraft.baro_altitude_ft = 1000 + 25 * i;
    aircraft.speed_kts = 100 + i;
    aircraft.direction_deg = static_cast<float>(i % 360);
    aircraft.last_message_timestamp_ms = aircraft.last_position_update_ms = 100000;
    aircraft.last_velocity_update_ms = aircraft.last_track_update_timestamp_ms = 100000;
    for (ModeSAircraft::BitFlag flag : {ModeSAircraft::kBitFlagIsAirborne, ModeSAircraft::kBitFlagBaroAltitudeValid,
                                        ModeSAircraft::kBitFlagPositionValid, ModeSAircraft::kBitFlagDirectionValid,
                                        ModeSAircraft::kBitFlagHorizontalSpeedValid}) {
        aircraft.WriteBitFlag(flag, true);
    }
    adsbee.aircraft_dictionary.dict.emplace(aircraft.GetUID(), aircraft);
}

void RemoveAircraft(int i) {
    adsbee.aircraft_dictionary.dict.erase(Aircraft::ICAOToUID(Address(i), Aircraft::kAircraftTypeModeS));
}

// How often an aircraft is in a report.
int TimesReported(const std::string& report, Protocol protocol, int i) {
    const uint32_t address = Address(i);
    const char bytes[] = {static_cast<char>(address >> 16), static_cast<char>(address >> 8),
                          static_cast<char>(address)};
    std::string key;
    char text[24];
    switch (protocol) {
        case SettingsManager::kCSBee:
            snprintf(text, sizeof(text), "#A:%06X,", static_cast<unsigned>(address));
            key = text;
            break;
        case SettingsManager::kAircraftJSON:
            snprintf(text, sizeof(text), "\"hex\":\"%06x\"", static_cast<unsigned>(address));
            key = text;
            break;
        case SettingsManager::kMAVLINK1:
        case SettingsManager::kMAVLINK2:
            key = std::string{bytes[2], bytes[1], bytes[0], '\0'};
            break;
        default:
            key = std::string(bytes, 3);
    }
    int times = 0;
    for (size_t at = report.find(key); at != std::string::npos; at = report.find(key, at + 1)) times++;
    return times;
}

// The kinds of the messages in a report, in order, and whether it is made of whole messages.
std::vector<int> Messages(const std::string& report, Protocol protocol) {
    std::vector<int> kinds;
    auto byte = [&](size_t i) { return i < report.size() ? static_cast<uint8_t>(report[i]) : 0; };
    for (size_t i = 0; i < report.size();) {
        size_t len = 0;
        switch (protocol) {
            case SettingsManager::kMAVLINK1:
            case SettingsManager::kMAVLINK2: {
                const bool v2 = byte(i) == 0xFD;
                len = byte(i + 1) + (v2 ? 12u : 8u);
                kinds.push_back(v2 ? byte(i + 7) | byte(i + 8) << 8 : byte(i + 5));
                break;
            }
            case SettingsManager::kASTERIX:
                len = static_cast<size_t>(byte(i + 1) << 8 | byte(i + 2));
                kinds.push_back(byte(i));
                break;
            case SettingsManager::kGDL90:
                len = report.find('\x7e', i + 1) - i + 1;
                kinds.push_back(byte(i + 1));
                break;
            default:
                len = report.find('\n', i) - i + 1;
                kinds.push_back(byte(i + 1));
        }
        if (len == 0 || i + len > report.size()) return {-1};
        i += len;
    }
    return kinds;
}

// One header and one end per round, at their places, and nothing but aircraft in between.
void ExpectOneRound(const std::string& report, Protocol protocol) {
    const std::vector<int> kinds = Messages(report, protocol);
    ASSERT_FALSE(kinds.empty());
    int first = -1, last = -1, aircraft = 0;
    switch (protocol) {
        case SettingsManager::kCSBee:
            aircraft = 'A', last = 'S';
            break;
        case SettingsManager::kMAVLINK1:
            first = MAVLINK_MSG_ID_HEARTBEAT, aircraft = MAVLINK_MSG_ID_ADSB_VEHICLE,
            last = MAVLINK_MSG_ID_REQUEST_DATA_STREAM;
            break;
        case SettingsManager::kMAVLINK2:
            first = MAVLINK_MSG_ID_HEARTBEAT, aircraft = MAVLINK_MSG_ID_ADSB_VEHICLE,
            last = MAVLINK_MSG_ID_MESSAGE_INTERVAL;
            break;
        case SettingsManager::kGDL90:
            first = 0, aircraft = 20;
            break;
        case SettingsManager::kASTERIX:
            first = 23, aircraft = 21;
            break;
        default:
            aircraft = '"';
    }
    if (first >= 0) EXPECT_EQ(kinds.front(), first);
    if (last >= 0) EXPECT_EQ(kinds.back(), last);
    size_t others = 0;
    for (int kind : kinds) others += kind != aircraft;
    // GDL90 sends the ownship report after its heartbeat.
    EXPECT_EQ(others, (first >= 0 ? 1u : 0u) + (last >= 0 ? 1u : 0u) + (protocol == SettingsManager::kGDL90 ? 1u : 0u));
}

// A report without what counts on from round to round: MAVLink's sequence numbers and the checksums over them.
std::string Comparable(std::string report, Protocol protocol) {
    if (protocol != SettingsManager::kMAVLINK1 && protocol != SettingsManager::kMAVLINK2) return report;
    for (size_t i = 0; i + 8 <= report.size();) {
        const bool v2 = static_cast<uint8_t>(report[i]) == 0xFD;
        const size_t len = static_cast<uint8_t>(report[i + 1]) + (v2 ? 12u : 8u);
        if (i + len > report.size()) return "torn frame";
        report[i + (v2 ? 4 : 2)] = report[i + len - 2] = report[i + len - 1] = 0;
        i += len;
    }
    return report;
}

class ReportRounds : public ::testing::TestWithParam<Protocol> {
   protected:
    void SetUp() override {
        Reset();
        Round();  // The first ASTERIX status after boot says so.
        Reset();
    }
    void TearDown() override { host_ms_frozen = false; }

    void Reset() {
        host_time_us = 100000000;
        host_clock_look_us = 0;
        host_ms_frozen = false;
        adsbee.aircraft_dictionary.dict.clear();
        comms_manager = CommsManager();
        settings_manager.settings.log_level = SettingsManager::kErrors;
    }

    // Starts a round and drives it to its end. Returns the number of passes.
    int Round(std::function<void(int)> between = nullptr, uint32_t rest_of_loop_us = 200) {
        comms_manager.MakeRoundDue();
        comms_manager.StartOrGoOn(GetParam());
        int passes = 1;
        while (comms_manager.ReportRoundActive()) {
            host_time_us += rest_of_loop_us;
            if (between) between(passes);
            comms_manager.Update(GetParam());
            if (++passes > 1000000) {
                ADD_FAILURE() << "the round doesn't end";
                break;
            }
        }
        return passes;
    }

    // The report in one go: no limit is reached.
    std::string WholeReport(int num_aircraft) {
        Reset();
        for (int i = 0; i < num_aircraft; i++) AddAircraft(i);
        host_ms_frozen = true;
        EXPECT_EQ(Round(), 1);
        return comms_manager.sent;
    }
};

TEST_P(ReportRounds, SameBytesInShortPasses) {
    for (int num_aircraft : {0, 1, 2, 50, 400}) {
        const std::string whole = WholeReport(num_aircraft);
        for (uint32_t baud : {9600u, 115200u, 1000000u, 3000000u}) {
            Reset();
            for (int i = 0; i < num_aircraft; i++) AddAircraft(i);
            host_ms_frozen = true;
            comms_manager.baud = baud;
            comms_manager.cost_us = 300;
            const int passes = Round();
            EXPECT_TRUE(Comparable(comms_manager.sent, GetParam()) == Comparable(whole, GetParam()))
                << num_aircraft << " aircraft at " << baud << " baud: " << comms_manager.sent.size() << " of "
                << whole.size() << " bytes";
            if (num_aircraft == 400) EXPECT_GT(passes, 20);
        }
    }
}

TEST_P(ReportRounds, NeverWaitsAndKeepsPassesShort) {
    for (uint32_t baud : {9600u, 115200u, 460800u, 1000000u, 3000000u}) {
        Reset();
        for (int i = 0; i < 400; i++) AddAircraft(i);
        comms_manager.baud = baud;
        comms_manager.cost_us = 300;
        comms_manager.MakeRoundDue();
        uint64_t longest_us = 0;
        do {
            const uint64_t start_us = host_time_us;
            comms_manager.Update(GetParam());
            longest_us = std::max(longest_us, host_time_us - start_us);
            host_time_us += 200;
        } while (comms_manager.ReportRoundActive());
        // The budget, the aircraft that passes it, and what frames a round.
        EXPECT_LE(longest_us, CommsManager::kReportPassBudgetUs + 9 * comms_manager.cost_us) << baud;
        EXPECT_EQ(comms_manager.waits, 0u) << baud;
        // Room for the longest console answers stays free.
        EXPECT_LE(comms_manager.most_queued, ReportPacing::kTxRingBytes / 2) << baud;
        ExpectOneRound(comms_manager.sent, GetParam());
        for (int i = 0; i < 400; i++)
            ASSERT_EQ(TimesReported(comms_manager.sent, GetParam(), i), 1) << i << " at " << baud;
    }
}

TEST_P(ReportRounds, OneRoundASecondOrBackToBack) {
    for (uint32_t baud : {19200u, 1000000u}) {
        Reset();
        for (int i = 0; i < 200; i++) AddAircraft(i);
        comms_manager.baud = baud;
        comms_manager.cost_us = 200;
        comms_manager.MakeRoundDue();
        const uint64_t start_us = host_time_us;
        std::vector<uint64_t> rounds_us;
        bool active = false;
        while (rounds_us.size() < 5) {
            comms_manager.Update(GetParam());
            if (comms_manager.ReportRoundActive() != active) {
                active = !active;
                if (active) rounds_us.push_back(host_time_us - start_us);
            }
            host_time_us += 200;
            ASSERT_LT(host_time_us - start_us, 200000000u);
        }
        const uint64_t mean_us = (rounds_us[4] - rounds_us[1]) / 3;
        const uint64_t line_us = comms_manager.sent.size() / 4 * 10000000 / baud;
        if (line_us < 700000) {
            EXPECT_NEAR(static_cast<double>(mean_us), 1e6, 6e4) << baud;
        } else {
            // The line is busy all the time: a round takes as long as its bytes.
            EXPECT_NEAR(static_cast<double>(mean_us), static_cast<double>(std::max<uint64_t>(line_us, 1000000)),
                        0.12 * static_cast<double>(line_us))
                << baud;
        }
        EXPECT_EQ(comms_manager.waits, 0u);
    }
}

TEST_P(ReportRounds, ListChangesDuringARound) {
    for (int i = 0; i < 300; i++) AddAircraft(i);
    comms_manager.baud = 115200;
    comms_manager.cost_us = 300;
    std::map<int, size_t> removed;  // Aircraft: bytes sent by then.
    Round([&](int pass) {
        const int i = (pass * 37) % 300;
        if (pass % 5 == 1 && pass < 400) {
            RemoveAircraft(i);
            removed.emplace(i, comms_manager.sent.size());
        }
        if (pass % 5 == 2 && pass < 400 && adsbee.aircraft_dictionary.dict.size() < 390)
            AddAircraft(300 + (pass / 5) % 100);
        if (pass % 5 == 3) {  // Gone and back.
            const int back = (pass * 11) % 300;
            if (!removed.count(back)) {
                RemoveAircraft(back);
                AddAircraft(back);
            }
        }
    });
    ASSERT_GT(removed.size(), 10u);
    const std::string first = comms_manager.sent;
    for (int i = 0; i < 300; i++) {
        const int times = TimesReported(first, GetParam(), i);
        if (removed.count(i)) {
            // ASTERIX aircraft may wait in the block that is being filled.
            const size_t slack =
                GetParam() == SettingsManager::kASTERIX ? CommsManager::kASTERIXDataBlockMaxLenBytes : 0;
            EXPECT_LE(times, 1) << i;
            EXPECT_EQ(TimesReported(first.substr(std::min(first.size(), removed[i] + slack)), GetParam(), i), 0) << i;
        } else {
            EXPECT_EQ(times, 1) << i;
        }
    }
    for (int i = 300; i < 400; i++)
        EXPECT_EQ(TimesReported(first, GetParam(), i), 0) << "new aircraft wait for the next round";
    ExpectOneRound(first, GetParam());

    // The next round has exactly the list as it is now.
    comms_manager.sent.clear();
    Round();
    for (int i = 0; i < 400; i++) {
        const bool listed =
            adsbee.aircraft_dictionary.dict.count(Aircraft::ICAOToUID(Address(i), Aircraft::kAircraftTypeModeS)) != 0;
        EXPECT_EQ(TimesReported(comms_manager.sent, GetParam(), i), listed ? 1 : 0) << i;
    }
}

// The list is full, and every new aircraft pushes one out while a round goes on: those without a position first.
TEST_P(ReportRounds, FullListDuringARound) {
    auto& dictionary = adsbee.aircraft_dictionary;
    constexpr int kWithoutPosition = 100;
    for (int i = 0; i < 400; i++) {
        AddAircraft(i);
        if (i % 4 == 0) {
            dictionary.GetAircraftPtr<ModeSAircraft>(Address(i), false)
                ->WriteBitFlag(ModeSAircraft::kBitFlagPositionValid, false);
        }
    }
    ASSERT_EQ(dictionary.dict.size(), 400u);
    comms_manager.baud = 460800;
    comms_manager.cost_us = 300;
    int pushed_out = 0;
    Round([&](int pass) {
        if (pass % 3 == 0 && pushed_out < kWithoutPosition) {
            dictionary.GetAircraftPtr<ModeSAircraft>(0xB00000 + pushed_out++)->last_message_timestamp_ms = 100001;
            ASSERT_EQ(dictionary.dict.size(), 400u);
        }
    });
    ASSERT_GT(pushed_out, 20);
    ExpectOneRound(comms_manager.sent, GetParam());
    const std::string first = comms_manager.sent;
    int still_listed = 0;
    for (int i = 0; i < 400; i++) {
        const bool listed = dictionary.ContainsAircraft(Address(i));
        still_listed += listed;
        const int times = TimesReported(first, GetParam(), i);
        if (i % 4 != 0) {
            EXPECT_TRUE(listed) << i;
            EXPECT_EQ(times, 1) << i;
        } else {
            EXPECT_LE(times, 1) << i;
        }
    }
    EXPECT_EQ(still_listed, 400 - pushed_out);
}

TEST_P(ReportRounds, ProtocolChangesDuringARound) {
    const std::string whole = WholeReport(120);
    for (Protocol other :
         {SettingsManager::kNoReports, SettingsManager::kRaw, SettingsManager::kCSBee, SettingsManager::kASTERIX}) {
        if (other == GetParam()) continue;
        Reset();
        for (int i = 0; i < 120; i++) AddAircraft(i);
        host_ms_frozen = true;
        comms_manager.baud = 115200;
        comms_manager.cost_us = 300;
        comms_manager.MakeRoundDue();
        for (int pass = 0; pass < 12; pass++) comms_manager.StartOrGoOn(GetParam());
        ASSERT_TRUE(comms_manager.ReportRoundActive());
        comms_manager.StartOrGoOn(other);
        while (comms_manager.ReportRoundActive()) {
            host_time_us += 200;
            comms_manager.StartOrGoOn(other);
        }
        // Back again: a whole report, with nothing left over from the first one.
        comms_manager.sent.clear();
        Round();
        EXPECT_TRUE(Comparable(comms_manager.sent, GetParam()) == Comparable(whole, GetParam()));
    }
}

TEST_P(ReportRounds, FullConsoleBufferHoldsARoundBack) {
    for (int i = 0; i < 3; i++) AddAircraft(i);
    comms_manager.baud = 9600;
    const std::string answer(ReportPacing::kMaxQueuedTxBytes + 1500, 'x');  // A long console answer.
    comms_manager.SendBuf(0, answer.data(), static_cast<uint16_t>(answer.size()));
    comms_manager.sent.clear();
    comms_manager.MakeRoundDue();
    for (int pass = 0; pass < 100; pass++) {
        comms_manager.StartOrGoOn(GetParam());
        host_time_us += 1000;
    }
    EXPECT_EQ(comms_manager.sent, "");
    EXPECT_TRUE(comms_manager.ReportRoundActive());
    while (comms_manager.ReportRoundActive()) {
        host_time_us += 1000;
        comms_manager.StartOrGoOn(GetParam());
    }
    for (int i = 0; i < 3; i++) EXPECT_EQ(TimesReported(comms_manager.sent, GetParam(), i), 1);
    EXPECT_EQ(comms_manager.waits, 0u);
}

INSTANTIATE_TEST_SUITE_P(Protocols, ReportRounds, ::testing::ValuesIn(kProtocols), [](const auto& info) {
    return std::string(SettingsManager::kReportingProtocolStrs[info.param]);
});

}  // namespace
