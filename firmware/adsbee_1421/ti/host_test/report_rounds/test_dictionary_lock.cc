// The ESP32's feed task reports aircraft while its main task changes the aircraft dictionary. These tests hold the
// dictionary's lock and check that every function that must take it waits, one by one, and that the reports send without
// it. They use the same reporting functions as the ESP32, in the 1421's test program. A missing lock is found every time;
// test_aircraft_dictionary_two_tasks.cc (1090 host tests) lets two threads run into each other.
#include <atomic>
#include <chrono>
#include <functional>
#include <string>
#include <thread>

#include "adsbee.hh"
#include "comms.hh"
#include "gtest/gtest.h"

namespace {

using Protocol = SettingsManager::ReportingProtocol;

// Runs task in a thread of its own while the dictionary is locked. True if it waits for the lock, and then ends.
// while_waiting looks at what it did before.
bool WaitsForTheLock(const std::function<void()>& task, const std::function<void()>& while_waiting = nullptr) {
    std::atomic<bool> done = false;
    AircraftDictionary::Lock lock(adsbee.aircraft_dictionary);
    std::thread other_task([&] {
        task();
        done = true;
    });
    for (int ms = 0; ms < 150 && !done; ms++) std::this_thread::sleep_for(std::chrono::milliseconds(1));
    const bool waits = !done;
    if (waits && while_waiting) while_waiting();
    lock.Unlock();
    other_task.join();
    return waits;
}

void AddAircraft(int num_aircraft) {
    for (int i = 0; i < num_aircraft; i++) {
        ModeSAircraft aircraft(0xA10101 + i);
        aircraft.last_message_timestamp_ms = 100000;
        aircraft.emitter_category = ADSBTypes::kEmitterCategoryLight;
        aircraft.latitude_awb = FloatDegToAWB(30.0f + 0.01f * static_cast<float>(i));  // ASTERIX leaves others out.
        aircraft.longitude_awb = FloatDegToAWB(-120.0f);
        aircraft.last_position_update_ms = 100000;
        aircraft.WriteBitFlag(ModeSAircraft::kBitFlagPositionValid, true);
        adsbee.aircraft_dictionary.dict.emplace(aircraft.GetUID(), aircraft);
    }
}

void Reset() {
    host_time_us = 100000000;
    host_clock_look_us = 0;
    host_ms_frozen = false;
    adsbee.aircraft_dictionary.dict.clear();
    comms_manager = CommsManager();
}

TEST(DictionaryLock, EverythingThatChangesOrListsTheDictionaryTakesIt) {
    Reset();
    AircraftDictionary& dictionary = adsbee.aircraft_dictionary;
    DecodedModeSPacket mode_s("8D4840D6202CC371C32CE0576098");
    const DecodedUATADSBPacket uat("00a66ef135445d525a0c0519119021204800");
    EXPECT_TRUE(WaitsForTheLock([&] { dictionary.IngestDecodedModeSPacket(mode_s); }));
    EXPECT_TRUE(WaitsForTheLock([&] { dictionary.IngestDecodedUATADSBPacket(uat); }));
    EXPECT_TRUE(WaitsForTheLock([&] { dictionary.IngestRawRemoteIDPacket(RawRemoteIDPacket()); }));
    EXPECT_TRUE(WaitsForTheLock([&] { dictionary.IngestADSLPacket(RawADSLPacket()); }));
    EXPECT_TRUE(WaitsForTheLock([&] { dictionary.Update(get_time_since_boot_ms()); }));
    EXPECT_TRUE(WaitsForTheLock([&] {
        uint32_t uids[4];
        dictionary.GetReportUIDs(uids, 4, AircraftReportFilter());
    }));
    EXPECT_TRUE(WaitsForTheLock([&] { dictionary.Init(); }));
}

class DictionaryLockReports : public ::testing::TestWithParam<Protocol> {};

TEST_P(DictionaryLockReports, TakeItPerAircraftAndSendWithoutIt) {
    const Protocol protocol = GetParam();
    Reset();
    AddAircraft(40);
    uint32_t num_sends_with_lock = 0;
    comms_manager.on_send = [&] { num_sends_with_lock += adsbee.aircraft_dictionary.IsLockedByThisThread(); };

    // A full console holds the round back once its list is made: from here on only the report itself needs the lock.
    comms_manager.baud = 9600;
    const std::string answer(ReportPacing::kMaxQueuedTxBytes + 1500, 'x');
    comms_manager.SendBuf(0, answer.data(), static_cast<uint16_t>(answer.size()));
    comms_manager.MakeRoundDue();
    comms_manager.StartOrGoOn(protocol);
    ASSERT_TRUE(comms_manager.ReportRoundActive());
    comms_manager.baud = 0;
    comms_manager.sends = 0;
    comms_manager.cost_us = 1000;  // One or two aircraft per pass.

    // The start of the round. The heartbeat (MAVLink) or status (ASTERIX) before the first aircraft needs no lock; GDL90
    // starts with the ownship report, which reads baro_altitude.
    const uint32_t sends_before_lock =
        protocol == SettingsManager::kMAVLINK1 || protocol == SettingsManager::kMAVLINK2 ? 3  // Header, payload, checksum.
        : protocol == SettingsManager::kASTERIX                                          ? 1
                                                                                         : 0;
    EXPECT_TRUE(WaitsForTheLock([&] { comms_manager.StartOrGoOn(protocol); },
                                [&] { EXPECT_EQ(comms_manager.sends, sends_before_lock); }));

    // Then every aircraft. ASTERIX collects them in a block and is done after one pass here.
    if (protocol != SettingsManager::kASTERIX) {
        ASSERT_TRUE(comms_manager.ReportRoundActive());
        const uint32_t sends = comms_manager.sends;
        EXPECT_GT(sends, sends_before_lock);
        EXPECT_TRUE(WaitsForTheLock([&] { comms_manager.StartOrGoOn(protocol); },
                                    [&] { EXPECT_EQ(comms_manager.sends, sends); }));
    }
    while (comms_manager.ReportRoundActive()) comms_manager.StartOrGoOn(protocol);
    EXPECT_GT(comms_manager.sends, sends_before_lock);
    EXPECT_EQ(num_sends_with_lock, 0u);
    Reset();
}

INSTANTIATE_TEST_SUITE_P(Protocols, DictionaryLockReports,
                         ::testing::Values(SettingsManager::kCSBee, SettingsManager::kMAVLINK1, SettingsManager::kMAVLINK2,
                                           SettingsManager::kGDL90, SettingsManager::kAircraftJSON,
                                           SettingsManager::kASTERIX),
                         [](const auto& info) { return std::string(SettingsManager::kReportingProtocolStrs[info.param]); });

}  // namespace
