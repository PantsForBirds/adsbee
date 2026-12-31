// The ESP32's two tasks on the aircraft dictionary: one ingests frames of more aircraft than fit, so that entries are
// removed all the time, the other one lists and reports them (CommsManager::UpdateReporting()). Without the lock this
// crashes within seconds: an entry that is being destroyed or built has no valid vtable, and the CSBee and MAVLink
// reports call the virtual GetUID(). GetReportUIDs() can meet an entry whose variant holds nothing.
#include <atomic>
#include <chrono>
#include <cstdio>
#include <string>
#include <thread>
#include <vector>

#include "aircraft_dictionary.hh"
#include "crc.hh"
#include "csbee_utils.hh"
#include "gtest/gtest.h"
#include "hal_god_powers.hh"

// A DF17 frame with another aircraft's address.
static std::string FrameFrom(const char* frame, uint32_t icao_address) {
    uint8_t bytes[14];
    for (int i = 0; i < 14; i++) sscanf(frame + 2 * i, "%2hhx", &bytes[i]);
    for (int i = 0; i < 3; i++) bytes[1 + i] = icao_address >> (16 - 8 * i);
    uint32_t crc = crc24(bytes, 11);
    for (int i = 0; i < 3; i++) bytes[11 + i] = crc >> (16 - 8 * i);
    std::string hex;
    char byte_str[3];
    for (uint8_t b : bytes) {
        snprintf(byte_str, sizeof(byte_str), "%02X", b);
        hex += byte_str;
    }
    return hex;
}

TEST(AircraftDictionaryTwoTasks, ReportWhileAircraftComeAndGo) {
    static AircraftDictionary dictionary;
    dictionary.Init();
    const uint32_t num_aircraft = 2 * AircraftDictionary::kMaxNumAircraft;
    std::vector<RawModeSPacket> frames;
    for (uint32_t i = 0; i < num_aircraft; i++) {
        frames.emplace_back(FrameFrom("8D4840D6202CC371C32CE0576098", 0xBEE100 + i).c_str(), 0, -60, 10, 0);  // Callsign.
    }
    auto ingest_all = [&](uint32_t round) {
        set_time_since_boot_ms(1000 + round);
        for (const RawModeSPacket& frame : frames) {
            DecodedModeSPacket packet(frame);
            ASSERT_TRUE(packet.is_valid);
            dictionary.IngestDecodedModeSPacket(packet);
        }
        dictionary.Update(1000 + round);
    };
    ingest_all(0);
    ASSERT_EQ(dictionary.GetNumAircraft(), AircraftDictionary::kMaxNumAircraft);

    std::atomic<bool> done = false;
    std::thread main_task([&] {
        const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(2);
        for (uint32_t round = 1; std::chrono::steady_clock::now() < end; round++) ingest_all(round);
        done = true;
    });

    uint32_t uids[AircraftDictionary::kMaxNumAircraft];
    uint32_t num_rounds = 0, num_crashes = 0, num_short_lists = 0, num_reported = 0, num_gone = 0, num_bad = 0;
    while (!done) {
        num_rounds++;
        uint16_t num_uids = 0;
        try {
            num_uids = dictionary.GetReportUIDs(uids, AircraftDictionary::kMaxNumAircraft, AircraftReportFilter());
        } catch (const std::bad_variant_access&) {  // The ESP32 has no exceptions: abort().
            num_crashes++;
            continue;
        }
        // An aircraft makes room right before the next one takes its place.
        if (num_uids < AircraftDictionary::kMaxNumAircraft - 1) num_short_lists++;
        for (uint16_t i = 0; i < num_uids; i++) {
            AircraftDictionary::Lock lock(dictionary);
            auto itr = dictionary.dict.find(uids[i]);
            if (itr == dictionary.dict.end()) {
                num_gone++;
                continue;
            }
            const ModeSAircraft* aircraft = std::get_if<ModeSAircraft>(&itr->second);
            char message[kCSBeeMessageStrMaxLen];
            if (aircraft == nullptr || aircraft->GetUID() != uids[i] ||
                WriteCSBeeModeSAircraftMessageStr(message, *aircraft) <= 0) {
                num_bad++;
            } else {
                num_reported++;
            }
        }
    }
    main_task.join();
    printf("%u rounds: %u reported, %u gone since the list was made\n", num_rounds, num_reported, num_gone);
    EXPECT_EQ(num_crashes, 0u);
    EXPECT_EQ(num_short_lists, 0u);
    EXPECT_EQ(num_bad, 0u);
    // It did run side by side.
    EXPECT_GT(num_rounds, 10u);
    EXPECT_GT(num_reported, 1000u);
    EXPECT_GT(num_gone, 0u);
    set_time_since_boot_ms(0);
}
