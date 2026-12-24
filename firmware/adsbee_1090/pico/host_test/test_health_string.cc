// The encoder of AT+HS? writes scripts/health_string/vectors_1090.txt, which the decoders' tests read.
#include <algorithm>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <string>

#include "gtest/gtest.h"
#include "../application/health_string.hh"

static constexpr auto kFeedOff = HealthReport::kFeedOff, kFeedDown = HealthReport::kFeedDown,
                      kFeedIdle = HealthReport::kFeedIdle, kFeedSending = HealthReport::kFeedSending,
                      kFeedDropping = HealthReport::kFeedDropping;

static void SetFeeds(HealthReport& r, std::initializer_list<HealthReport::Feed> feeds) {
    std::fill(std::begin(r.feeds), std::end(r.feeds), HealthReport::kFeedOff);
    std::copy(feeds.begin(), feeds.end(), r.feeds);
}

static HealthReport Healthy() {
    HealthReport r;
    r.version_minor = 10;
    r.version_rc = 6;
    r.board = HealthReport::k1090U;
    r.revision = 'H';
    r.board_flags = HealthReport::kBoardFlagPSRAM;
    r.start_cause = HealthReport::kStartPowerOn;
    r.receiver_on = true;
    r.uptime_s = 2 * 86400 + 5 * 3600;
    r.valid_packets = 4200;
    r.valid_percent = 71;
    r.extended_squitters = 900;
    r.strongest_dbm = -34;
    r.average_dbm = -66;
    r.noise_dbm = -84;
    r.trigger_offset_mv = 450;
    r.comparator_permille = 60;
    r.core_0_percent = 22;
    r.core_1_percent = 14;
    r.esp32 = HealthReport::kAnswering;
    r.esp32_reset = HealthReport::kESP32ResetPowerOn;
    r.esp32_s = r.uptime_s;
    r.esp32_heap_kb = 118;
    r.wifi = HealthReport::kLinkUp;
    r.network_time = true;
    r.wifi_dbm = -58;
    SetFeeds(r, {kFeedSending, kFeedSending, kFeedOff, kFeedSending});
    r.subg = HealthReport::kAnswering;
    r.subg_packets = 25;
    r.time_flags = HealthReport::kTimeFlagPosition | HealthReport::kTimeFlagESP32 | HealthReport::kTimeFlagSubG;
    r.aircraft = 87;
    r.aircraft_with_position = 61;
    r.temperature_c = 41;
    return r;
}

static HealthReport ESP32Restarting() {
    HealthReport r = Healthy();
    r.uptime_s = 3 * 3600;
    r.esp32_reset = HealthReport::kESP32ResetCrash;
    r.esp32_restarts = 1020;
    r.esp32_s = 6;
    r.wifi = HealthReport::kLinkDown;
    r.wifi_dbm = HealthString::kNoLevel;
    r.network_time = false;
    SetFeeds(r, {kFeedDown, kFeedDown, kFeedOff, kFeedDown});
    return r;
}

static HealthReport Deaf() {
    HealthReport r = Healthy();
    r.valid_packets = r.extended_squitters = 0;
    r.valid_percent = 0;
    r.strongest_dbm = r.average_dbm = HealthString::kNoLevel;
    r.aircraft = r.aircraft_with_position = 0;
    r.subg_packets = 0;
    return r;
}

static HealthReport FeedsDown() {
    HealthReport r = Healthy();
    SetFeeds(r, {kFeedSending, kFeedDown, kFeedOff, kFeedDropping, kFeedOff, kFeedDown, kFeedIdle});
    r.feed_messages_dropped = 40;
    r.flags = HealthReport::kFlagFeedsDropped;
    r.wifi_dbm = -86;
    return r;
}

static HealthReport Maximum() {
    HealthReport r;
    r.version_major = r.version_minor = r.version_patch = r.version_rc = 255;
    r.board = HealthReport::kWinglet;
    r.revision = 'Z';
    r.board_flags = r.time_flags = r.flags = 255;
    r.start_cause = HealthReport::kStartCore1Stalled;
    r.receiver_on = r.learning_trigger = r.wifi_ap = r.network_time = r.list_full = true;
    r.uptime_s = r.valid_packets = r.extended_squitters = r.packet_losses = r.esp32_restarts = r.esp32_s =
        r.feed_messages_dropped = r.subg_restarts = r.subg_packets = UINT32_MAX;
    r.valid_percent = r.core_0_percent = r.core_1_percent = 100;
    r.strongest_dbm = r.average_dbm = r.noise_dbm = r.wifi_dbm = r.temperature_c = 32767;
    r.trigger_offset_mv = r.comparator_permille = r.esp32_heap_kb = r.aircraft = r.aircraft_with_position = 65535;
    r.esp32 = r.subg = HealthReport::kAnswering;
    r.esp32_reset = HealthReport::kESP32ResetOther;
    r.wifi = r.ethernet = HealthReport::kLinkUp;
    std::fill(std::begin(r.feeds), std::end(r.feeds), HealthReport::kFeedDropping);
    r.remote_id_rx = r.remote_id_tx = r.bluetooth = HealthReport::kServiceNotRunning;
    r.subg_mode = 255;
    r.gnss = HealthReport::kGNSSFix;
    return r;
}

static std::string Encode(const HealthReport& r) {
    char out[HealthReport::kNumChars + 2];
    out[HealthReport::kNumChars + 1] = '#';
    r.Encode(out);
    EXPECT_EQ(out[HealthReport::kNumChars], '\0');
    EXPECT_EQ(out[HealthReport::kNumChars + 1], '#');
    EXPECT_EQ(std::string(out).size(), HealthReport::kNumChars);
    for (const char* c = out; *c; c++) EXPECT_TRUE(std::isalnum(*c) || *c == '-' || *c == '_') << out;
    return out;
}

static std::string Line(const std::string& name, const HealthReport& r) {
    std::ostringstream s;
    s << name << ' ' << Encode(r) << " major=" << +r.version_major << " minor=" << +r.version_minor
      << " patch=" << +r.version_patch << " rc=" << +r.version_rc << " board=" << +r.board
      << " revision=" << +r.revision << " board_flags=" << +r.board_flags << " start=" << +r.start_cause
      << " receiver_on=" << r.receiver_on << " learning=" << r.learning_trigger << " uptime_s=" << r.uptime_s
      << " valid_packets=" << r.valid_packets << " valid_percent=" << +r.valid_percent
      << " extended_squitters=" << r.extended_squitters << " strongest_dbm=" << r.strongest_dbm
      << " average_dbm=" << r.average_dbm << " noise_dbm=" << r.noise_dbm
      << " trigger_offset_mv=" << r.trigger_offset_mv << " comparator_permille=" << r.comparator_permille
      << " packet_losses=" << r.packet_losses << " core_0_percent=" << +r.core_0_percent
      << " core_1_percent=" << +r.core_1_percent << " esp32=" << +r.esp32 << " esp32_reset=" << +r.esp32_reset
      << " esp32_restarts=" << r.esp32_restarts << " esp32_s=" << r.esp32_s << " esp32_heap_kb=" << r.esp32_heap_kb
      << " wifi=" << +r.wifi << " ethernet=" << +r.ethernet << " wifi_ap=" << r.wifi_ap
      << " network_time=" << r.network_time << " wifi_dbm=" << r.wifi_dbm;
    for (int i = 0; i < HealthReport::kNumFeeds; i++) s << " feed" << i << '=' << +r.feeds[i];
    s << " feed_messages_dropped=" << r.feed_messages_dropped << " remote_id_rx=" << +r.remote_id_rx
      << " remote_id_tx=" << +r.remote_id_tx << " bluetooth=" << +r.bluetooth << " subg=" << +r.subg
      << " subg_mode=" << +r.subg_mode << " subg_restarts=" << r.subg_restarts << " subg_packets=" << r.subg_packets
      << " gnss=" << +r.gnss << " time_flags=" << +r.time_flags << " aircraft=" << r.aircraft
      << " list_full=" << r.list_full << " with_position=" << r.aircraft_with_position << " flags=" << +r.flags
      << " temperature_c=" << r.temperature_c;
    return s.str() + '\n';
}

TEST(HealthString, WritesTheDecodersVectors) {
    std::string lines = Line("zero", HealthReport()) + Line("healthy", Healthy()) +
                        Line("esp32_restarting", ESP32Restarting()) + Line("deaf", Deaf()) +
                        Line("feeds_down", FeedsDown()) + Line("maximum", Maximum());
    // ESP32 held in reset: the last known network and feeds.
    HealthReport silent = Healthy();
    silent.esp32 = HealthReport::kSilent;
    silent.esp32_restarts = 23;
    silent.esp32_s = 125;
    HealthReport never = silent;
    never.uptime_s = never.esp32_s = 700;
    never.esp32 = HealthReport::kNeverAnswered;
    never.esp32_heap_kb = 0;
    SetFeeds(never, {kFeedDown, kFeedDown, kFeedOff, kFeedDown});
    never.wifi = HealthReport::kLinkDown;
    never.wifi_dbm = HealthString::kNoLevel;
    never.start_cause = HealthReport::kStartWatchdog;
    HealthReport failed = never;
    failed.esp32 = failed.subg = HealthReport::kFailed;
    failed.esp32_restarts = 0;
    failed.start_cause = HealthReport::kStartReboot;
    // A board without coprocessors, its receiver off.
    HealthReport bare = Deaf();
    bare.board = HealthReport::km1090;
    bare.revision = 'C';
    bare.board_flags = bare.time_flags = 0;
    bare.receiver_on = false;
    bare.esp32 = bare.subg = HealthReport::kNotFitted;
    bare.esp32_reset = HealthReport::kESP32ResetUnknown;
    bare.esp32_s = bare.esp32_heap_kb = 0;
    bare.wifi = HealthReport::kLinkOff;
    bare.wifi_dbm = HealthString::kNoLevel;
    SetFeeds(bare, {});
    HealthReport off = bare;
    off.board = HealthReport::k1090;
    off.receiver_on = true;
    off.esp32 = off.subg = HealthReport::kOff;
    HealthReport busy = Healthy();
    busy.valid_packets = 31000;
    busy.valid_percent = 9;
    busy.extended_squitters = 6000;
    busy.packet_losses = 12;
    busy.core_0_percent = 97;
    busy.core_1_percent = 99;
    busy.aircraft = 400;
    busy.list_full = true;
    busy.aircraft_with_position = 260;
    SetFeeds(busy, {kFeedSending, kFeedIdle, kFeedOff, kFeedDropping});
    busy.flags = HealthReport::kFlagPacketsLost | HealthReport::kFlagListFull | HealthReport::kFlagOutputDropped;
    HealthReport trouble = Healthy();
    trouble.board = HealthReport::kPoEFeeder;
    trouble.board_flags = HealthReport::kBoardFlagPSRAMMissing | HealthReport::kBoardFlagBiasTee;
    trouble.start_cause = HealthReport::kStartFault;
    trouble.uptime_s = 340;
    trouble.learning_trigger = true;
    trouble.valid_packets = 30;
    trouble.valid_percent = 2;
    trouble.extended_squitters = 0;
    trouble.noise_dbm = -52;
    trouble.trigger_offset_mv = 1200;
    trouble.comparator_permille = 400;
    trouble.esp32_heap_kb = 17;
    trouble.wifi = HealthReport::kLinkNoAddress;
    trouble.ethernet = HealthReport::kLinkDown;
    trouble.wifi_ap = true;
    SetFeeds(trouble, {kFeedOff, kFeedOff, kFeedOff, kFeedDown});
    trouble.remote_id_rx = HealthReport::kServicePausedLowHeap;
    trouble.remote_id_tx = HealthReport::kServiceNotRunning;
    trouble.bluetooth = HealthReport::kServicePausedLowHeap;
    trouble.subg = HealthReport::kSilent;
    trouble.subg_mode = 1;
    trouble.subg_restarts = 9;
    trouble.gnss = HealthReport::kGNSSNoData;
    trouble.flags = HealthReport::kFlagSubGRestarted | HealthReport::kFlagFaulted;
    trouble.temperature_c = 84;
    lines += Line("esp32_silent", silent) + Line("esp32_never_answered", never) + Line("coprocessors_failed", failed) +
             Line("bare", bare) + Line("off", off) + Line("busy", busy) + Line("trouble", trouble);
    // Every field over its range, from a fixed sequence.
    uint32_t state = 1;
    auto random = [&state](uint32_t bits) {
        state = state * 1664525u + 1013904223u;
        return (state >> 8) & ((1u << bits) - 1);
    };
    auto count = [&random] { return random(18) >> random(4); };
    auto dbm = [&random] {
        return random(3) ? static_cast<int16_t>(-static_cast<int16_t>(random(7))) : HealthString::kNoLevel;
    };
    for (int i = 0; i < 40; i++) {
        HealthReport r;
        r.version_major = random(3), r.version_minor = random(5), r.version_patch = random(5), r.version_rc = random(5);
        r.board = static_cast<HealthReport::Board>(random(3));
        r.revision = i % 4 ? 'A' + random(8) % 26 : 0;
        r.board_flags = random(3), r.start_cause = static_cast<HealthReport::StartCause>(random(8) % 7);
        r.receiver_on = random(8) % 5, r.learning_trigger = random(1), r.uptime_s = random(24) >> random(4);
        r.valid_packets = count(), r.extended_squitters = count(), r.packet_losses = count();
        r.valid_percent = i % 7 ? random(8) % 101 : HealthReport::kNoShare;
        r.strongest_dbm = dbm(), r.average_dbm = dbm(), r.noise_dbm = dbm(), r.wifi_dbm = dbm();
        r.trigger_offset_mv = random(11), r.comparator_permille = random(16) % 1001;
        r.core_0_percent = random(8) % 101, r.core_1_percent = random(8) % 101;
        r.esp32 = static_cast<HealthReport::Coprocessor>(random(8) % 6);
        r.esp32_reset = static_cast<HealthReport::ESP32Reset>(random(8) % 7);
        r.esp32_restarts = count(), r.esp32_s = count(), r.esp32_heap_kb = random(9);
        r.wifi = static_cast<HealthReport::Link>(random(2)), r.ethernet = static_cast<HealthReport::Link>(random(2));
        r.wifi_ap = random(1), r.network_time = random(1);
        for (auto& feed : r.feeds) feed = static_cast<HealthReport::Feed>(random(8) % 5);
        r.feed_messages_dropped = count();
        r.remote_id_rx = static_cast<HealthReport::Service>(random(2));
        r.remote_id_tx = static_cast<HealthReport::Service>(random(2));
        r.bluetooth = static_cast<HealthReport::Service>(random(2));
        r.subg = static_cast<HealthReport::Coprocessor>(random(8) % 6), r.subg_mode = random(8) % 4;
        r.subg_restarts = count(), r.subg_packets = count();
        r.gnss = static_cast<HealthReport::GNSS>(random(2)), r.time_flags = random(4);
        r.aircraft = random(9) % 401, r.aircraft_with_position = random(9) % 401, r.list_full = r.aircraft == 400;
        r.flags = random(6), r.temperature_c = static_cast<int16_t>(random(8) % 186) - 63;
        lines += Line("random" + std::to_string(i), r);
    }
    if (std::getenv("UPDATE_HEALTH_STRING_VECTORS")) std::ofstream(HEALTH_STRING_VECTORS) << lines;
    std::stringstream file;
    file << std::ifstream(HEALTH_STRING_VECTORS).rdbuf();
    EXPECT_EQ(file.str(), lines) << "Run once with UPDATE_HEALTH_STRING_VECTORS=1, then the decoders' tests.";
}

class HealthMonitorTest : public ::testing::Test {
   protected:
    HealthMonitor monitor;
    uint32_t now_ms = 0, esp32_start_ms = 0;
    bool esp32_answers = true;
    HealthMonitor::Second second = {.packets = 100, .valid_packets = 80, .subg_packets = 2, .core_0_percent = 20};
    ObjectDictionary::ESP32DeviceStatus status;

    HealthReport Run(uint32_t seconds, uint32_t extended_squitters = 20) {
        for (uint32_t i = 0; i < seconds; i++) {
            for (uint32_t n = 0; n < second.valid_packets; n++) {
                monitor.AddValidPacket(n < extended_squitters ? 17 : 11, -60);
            }
            for (int n = 0; n < 10; n++) {
                now_ms += 100;
                status.timestamp_ms = now_ms - esp32_start_ms;
                if (esp32_answers) monitor.AddESP32Status(now_ms, status);
            }
            monitor.Update(now_ms, second);
        }
        return Report();
    }
    HealthReport Report() {
        HealthReport r;
        monitor.Fill(now_ms, r);
        return r;
    }
};

TEST_F(HealthMonitorTest, RatesHoldFromTheFirstSecondsOnAndAreGoneAfterAMinute) {
    for (uint32_t seconds : {3, 30, 1, 29, 1, 100}) {
        const HealthReport r = Run(seconds);
        EXPECT_NEAR(r.valid_packets, 800, 30);
        EXPECT_NEAR(r.extended_squitters, 200, 8);
        EXPECT_NEAR(r.subg_packets, 20, 1);
        EXPECT_EQ(r.valid_percent, 80);
        EXPECT_EQ(r.average_dbm, -60);
        EXPECT_EQ(r.strongest_dbm, -60);
        EXPECT_EQ(r.core_0_percent, 20);
    }
    second = {};
    const HealthReport r = Run(61);
    EXPECT_EQ(r.valid_packets, 0u);
    EXPECT_EQ(r.valid_percent, HealthReport::kNoShare);
    EXPECT_EQ(r.strongest_dbm, HealthString::kNoLevel);
}

TEST_F(HealthMonitorTest, ReadingChangesNothing) {
    Run(45);
    const std::string first = Encode(Report());
    for (int i = 0; i < 5; i++) EXPECT_EQ(Encode(Report()), first);
}

TEST_F(HealthMonitorTest, EventsShowInTheWindowAndStayInTheFlags) {
    Run(40);
    monitor.AddPacketLoss();
    monitor.AddSubGStatus(now_ms, 5000);
    monitor.AddSubGStatus(now_ms, 100);
    second.list_full = true;
    second.output_dropped = 3;
    status.feed_messages_dropped = 50;
    status.heap_free_bytes = 20 * 1024;
    status.feeds_connected = 0b111;
    status.feeds_sending = 0b011;
    status.feeds_dropping = 0b010;
    Run(1);
    second.list_full = false;
    status.heap_free_bytes = 90 * 1024;
    status.feeds_sending = status.feeds_dropping = 0;
    HealthReport r = Run(1);
    EXPECT_GE(r.packet_losses, 1u);
    EXPECT_GE(r.feed_messages_dropped, 8u);
    EXPECT_TRUE(r.list_full);
    EXPECT_EQ(r.esp32_heap_kb, 20);
    EXPECT_EQ(r.feeds[0], HealthReport::kFeedSending);
    EXPECT_EQ(r.feeds[1], HealthReport::kFeedDropping);
    EXPECT_EQ(r.feeds[2], HealthReport::kFeedIdle);
    EXPECT_EQ(r.feeds[3], HealthReport::kFeedDown);
    EXPECT_EQ(r.subg_restarts, 1u);
    EXPECT_EQ(r.flags, 0x1F);
    r = Run(61);
    EXPECT_EQ(r.packet_losses, 0u);
    EXPECT_EQ(r.feed_messages_dropped, 0u);
    EXPECT_FALSE(r.list_full);
    EXPECT_EQ(r.esp32_heap_kb, 90);
    EXPECT_EQ(r.feeds[0], HealthReport::kFeedIdle);
    EXPECT_EQ(r.feeds[1], HealthReport::kFeedIdle);
    EXPECT_EQ(r.subg_restarts, 1u);
    EXPECT_EQ(r.flags, 0x1F & ~HealthReport::kFlagSubGRestarted);
}

TEST_F(HealthMonitorTest, AnESP32ThatKeepsCrashing) {
    status.reset_reason = 1;
    status.feed_messages_dropped = 10;
    EXPECT_EQ(Run(20).esp32_restarts, 0u);
    status.reset_reason = 4;
    for (int i = 0; i < 5; i++) {
        esp32_start_ms = now_ms;
        status.feed_messages_dropped = 0;
        Run(10);
    }
    const HealthReport r = Report();
    EXPECT_EQ(r.esp32, HealthReport::kAnswering);
    EXPECT_EQ(r.esp32_restarts, 5u);
    EXPECT_EQ(r.esp32_reset, HealthReport::kESP32ResetCrash);
    EXPECT_EQ(r.esp32_s, 10u);
}

TEST_F(HealthMonitorTest, AnESP32ThatStopsAnswering) {
    status.feeds_connected = 0b10;
    status.heap_free_bytes = 70 * 1024;
    Run(100);
    esp32_answers = false;
    for (int i = 0; i < 12; i++) {
        Run(5);
        monitor.AddESP32PowerCycle();
    }
    HealthReport r = Report();
    EXPECT_EQ(r.esp32, HealthReport::kSilent);
    EXPECT_EQ(r.esp32_s, 60u);
    EXPECT_EQ(r.esp32_restarts, 11u);  // The twelfth may still answer.
    EXPECT_EQ(r.feeds[1], kFeedIdle);  // Last known.
    EXPECT_EQ(Run(5).esp32_heap_kb, 70);
    esp32_answers = true;
    esp32_start_ms = now_ms;
    r = Run(3);
    EXPECT_EQ(r.esp32, HealthReport::kAnswering);
    EXPECT_EQ(r.esp32_restarts, 12u);
    EXPECT_EQ(r.esp32_s, 3u);
}

TEST_F(HealthMonitorTest, AnESP32ThatNeverAnswered) {
    esp32_answers = false;
    const HealthReport r = Run(30);
    EXPECT_EQ(r.esp32, HealthReport::kNeverAnswered);
    EXPECT_EQ(r.esp32_s, 30u);
    EXPECT_EQ(r.esp32_heap_kb, 0);
    EXPECT_EQ(r.esp32_reset, HealthReport::kESP32ResetUnknown);
}

TEST_F(HealthMonitorTest, TheMillisecondCountersWrapWithoutARestart) {
    now_ms = UINT32_MAX - 20000;
    Run(5);
    const HealthReport r = Run(60);
    EXPECT_NEAR(r.valid_packets, 800, 30);
    EXPECT_EQ(r.esp32, HealthReport::kAnswering);
    EXPECT_EQ(r.esp32_restarts, 0u);
}
