// The encoder of AT+HS? writes scripts/health_string/vectors.txt, which the decoders' tests read.
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <sstream>
#include <string>

#include "gtest/gtest.h"
#include "health_string.hh"

static HealthReport Healthy() {
    HealthReport r;
    r.version_minor = 4;
    r.version_rc = 7;
    r.receiver = HealthReport::kModeS;
    r.reset_cause = 0;
    r.subg_mode = 1;
    r.uptime_s = 3 * 3600 + 720;
    r.packets = 6100;
    r.valid_percent = 92;
    r.extended_squitters = 1300;
    r.strongest_dbm = -58;
    r.average_dbm = -80;
    r.noise_dbm = -98;
    r.aircraft = 120;
    r.aircraft_with_position = 96;
    r.subg_packets = 42;
    r.max_loop_us = 1500;
    r.temperature_c = 24;
    r.receiver_start_temperature_c = 21;
    r.min_supply_mv = 3280;
    return r;
}

static HealthReport Swamped() {
    HealthReport r = Healthy();
    r.packets = 41000;
    r.valid_percent = 88;
    r.extended_squitters = 1200;
    r.strongest_dbm = -53;
    r.frames_lost = 3;
    r.flags = HealthReport::kFlagFramesLost | HealthReport::kFlagListFull;
    r.aircraft = 400;
    r.list_full = true;
    r.aircraft_with_position = 240;
    r.temperature_c = -30;
    return r;
}

static HealthReport Deaf() {
    HealthReport r = Healthy();
    r.packets = 0;
    r.valid_percent = HealthReport::kNoShare;
    r.extended_squitters = 0;
    r.strongest_dbm = r.average_dbm = HealthReport::kNoLevel;
    r.aircraft = r.aircraft_with_position = 0;
    r.subg_packets = 0;
    return r;
}

static HealthReport Maximum() {
    HealthReport r;
    std::memset(static_cast<void*>(&r), 0xFF, sizeof(r));
    r.receiver = HealthReport::kDF17;
    r.gnss = HealthReport::kGNSSFix;
    r.valid_percent = 100;
    r.strongest_dbm = r.average_dbm = r.noise_dbm = 32767;
    r.temperature_c = r.receiver_start_temperature_c = 32767;
    r.list_full = true;
    return r;
}

static std::string Encode(const HealthReport& r) {
    char out[HealthReport::kNumChars + 2];
    out[HealthReport::kNumChars + 1] = '#';
    r.Encode(out);
    EXPECT_EQ(out[HealthReport::kNumChars], '\0');
    EXPECT_EQ(out[HealthReport::kNumChars + 1], '#');
    EXPECT_EQ(std::strlen(out), HealthReport::kNumChars);
    for (const char* c = out; *c; c++) EXPECT_TRUE(std::isalnum(*c) || *c == '-' || *c == '_') << out;
    return out;
}

static std::string Line(const std::string& name, const HealthReport& r) {
    std::ostringstream s;
    s << name << ' ' << Encode(r) << " major=" << +r.version_major << " minor=" << +r.version_minor
      << " patch=" << +r.version_patch << " rc=" << +r.version_rc << " receiver=" << +r.receiver
      << " boost=" << +r.rx_boost << " gain=" << +r.gain << " gnss=" << +r.gnss << " reset=" << +r.reset_cause
      << " subg_mode=" << +r.subg_mode << " uptime_s=" << r.uptime_s << " packets=" << r.packets
      << " valid_percent=" << +r.valid_percent << " extended_squitters=" << r.extended_squitters
      << " strongest_dbm=" << r.strongest_dbm << " average_dbm=" << r.average_dbm << " noise_dbm=" << r.noise_dbm
      << " frames_lost=" << r.frames_lost << " radio_restarts=" << r.radio_restarts << " flags=" << +r.flags
      << " aircraft=" << r.aircraft << " list_full=" << r.list_full << " with_position=" << r.aircraft_with_position
      << " output_dropped=" << r.output_dropped << " subg_packets=" << r.subg_packets
      << " max_loop_us=" << r.max_loop_us << " temperature_c=" << r.temperature_c
      << " receiver_start_temperature_c=" << r.receiver_start_temperature_c << " min_supply_mv=" << r.min_supply_mv;
    return s.str() + '\n';
}

TEST(HealthString, WritesTheDecodersVectors) {
    std::string lines = Line("zero", HealthReport()) + Line("healthy", Healthy()) + Line("swamped", Swamped()) +
                        Line("deaf", Deaf()) + Line("maximum", Maximum());
    HealthReport off = Deaf();
    off.receiver = HealthReport::kOff;
    HealthReport released = Deaf();
    released.receiver = HealthReport::kReleased;
    HealthReport fault = Deaf();
    fault.receiver = HealthReport::kFault;
    fault.radio_restarts = 40;
    fault.flags = HealthReport::kFlagRadioRestarted | HealthReport::kFlagSubGRestarted;
    HealthReport noise = Deaf();
    noise.packets = 900;
    noise.valid_percent = 1;
    noise.gain = 4;
    HealthReport trouble = Healthy();
    trouble.uptime_s = 95;
    trouble.reset_cause = 2;
    trouble.output_dropped = 25;
    trouble.max_loop_us = 251000;
    trouble.temperature_c = -41;
    trouble.min_supply_mv = 1810;
    trouble.gnss = HealthReport::kGNSSNoData;
    HealthReport garbled = Healthy();
    garbled.receiver = HealthReport::kDF17;
    garbled.packets = 31000;
    garbled.valid_percent = 2;
    garbled.extended_squitters = 580;
    garbled.reset_cause = 7;
    HealthReport interference = Deaf();
    interference.noise_dbm = -78;
    lines += Line("garbled", garbled) + Line("interference", interference);
    lines += Line("off", off) + Line("released", released) + Line("fault", fault) + Line("noise", noise) +
             Line("trouble", trouble);
    // Every field over its range, from a fixed sequence.
    uint32_t state = 1;
    auto random = [&state](uint32_t bits) {
        state = state * 1664525u + 1013904223u;
        return (state >> 8) & ((1u << bits) - 1);
    };
    auto count = [&random] { return random(18) >> random(4); };
    for (int i = 0; i < 40; i++) {
        HealthReport r;
        r.version_major = random(3), r.version_minor = random(5), r.version_patch = random(5), r.version_rc = random(5);
        r.receiver = static_cast<HealthReport::Receiver>(random(8) % 5);
        r.rx_boost = random(3), r.gain = random(4), r.reset_cause = random(3), r.subg_mode = random(8) % 5;
        r.gnss = static_cast<HealthReport::GNSS>(random(2));
        r.uptime_s = random(24) >> random(4);
        r.packets = count(), r.extended_squitters = count(), r.frames_lost = count(), r.radio_restarts = count();
        r.valid_percent = random(8) % 101;
        r.strongest_dbm = -static_cast<int16_t>(random(7)), r.average_dbm = -static_cast<int16_t>(random(7));
        r.noise_dbm = i % 5 ? -static_cast<int16_t>(random(7)) : HealthReport::kNoLevel;
        r.flags = random(5);
        r.aircraft = random(9) % 401, r.aircraft_with_position = random(9) % 401, r.list_full = r.aircraft == 400;
        r.output_dropped = count(), r.subg_packets = count(), r.max_loop_us = random(20);
        r.temperature_c = static_cast<int16_t>(random(8) % 186) - 63;
        r.receiver_start_temperature_c = static_cast<int16_t>(random(8) % 186) - 63;
        r.min_supply_mv = 1600 + random(11);
        lines += Line("random" + std::to_string(i), r);
    }
    if (std::getenv("UPDATE_HEALTH_STRING_VECTORS")) std::ofstream(HEALTH_STRING_VECTORS) << lines;
    std::stringstream file;
    file << std::ifstream(HEALTH_STRING_VECTORS).rdbuf();
    EXPECT_EQ(file.str(), lines) << "Run once with UPDATE_HEALTH_STRING_VECTORS=1, then the decoders' tests.";
}

TEST(HealthString, StepsAreExactWhenSmallAndNeverMoreThanAQuarterApart) {
    for (uint32_t v = 0; v < 8; v++) EXPECT_EQ(HealthString::Steps(v), v);
    uint32_t start = 8;
    for (uint32_t v = 9; v < 200000; v++) {
        const uint32_t code = HealthString::Steps(v), before = HealthString::Steps(v - 1);
        ASSERT_TRUE(code == before || code == before + 1) << v;
        if (code != before) {
            EXPECT_LE(v - start, start / 4);
            start = v;
        }
    }
    EXPECT_EQ(HealthString::Steps(114687), 62u);
    EXPECT_EQ(HealthString::Steps(114688), 63u);
    EXPECT_EQ(HealthString::Steps(UINT32_MAX), 63u);
}

class HealthMonitorTest : public ::testing::Test {
   protected:
    HealthMonitor monitor;
    uint32_t now_ms = 0, config = 1;
    uint32_t totals[HealthMonitor::kNumCounters] = {0};
    uint16_t supply_mv = 3300;
    bool list_full = false;

    HealthReport Run(uint32_t seconds, uint32_t packets, uint32_t valid, uint32_t extended_squitters = 0) {
        for (uint32_t i = 0; i < seconds; i++) {
            for (uint32_t n = 0; n < valid; n++) monitor.AddValidPacket(n < extended_squitters ? 17 : 11, -80);
            now_ms += 1000;
            monitor.Update(now_ms, config, totals, packets, valid, 2, list_full, supply_mv);
        }
        return Report();
    }
    HealthReport Report() {
        HealthReport r;
        monitor.Fill(r);
        return r;
    }
};

TEST_F(HealthMonitorTest, RatesHoldFromTheFirstSecondsOn) {
    HealthReport r = Run(3, 100, 80, 20);
    EXPECT_EQ(r.packets, 1000u);
    for (uint32_t seconds : {30, 1, 29, 1, 100}) {
        r = Run(seconds, 100, 80, 20);
        EXPECT_NEAR(r.packets, 1000, 40);
        EXPECT_NEAR(r.extended_squitters, 200, 8);
        EXPECT_NEAR(r.subg_packets, 20, 1);
        EXPECT_EQ(r.valid_percent, 80);
        EXPECT_EQ(r.average_dbm, -80);
        EXPECT_EQ(r.strongest_dbm, -80);
    }
}

TEST_F(HealthMonitorTest, OldTrafficIsGoneAfterAMinute) {
    Run(300, 100, 80, 20);
    const HealthReport r = Run(61, 0, 0);
    EXPECT_EQ(r.packets, 0u);
    EXPECT_EQ(r.valid_percent, HealthReport::kNoShare);
    EXPECT_EQ(r.strongest_dbm, HealthReport::kNoLevel);
    EXPECT_EQ(r.average_dbm, HealthReport::kNoLevel);
}

TEST_F(HealthMonitorTest, ReadingChangesNothing) {
    Run(45, 100, 80, 20);
    const std::string first = Encode(Report());
    for (int i = 0; i < 5; i++) EXPECT_EQ(Encode(Report()), first);
}

TEST_F(HealthMonitorTest, EventsShowInTheWindowAndStayInTheFlags) {
    Run(40, 100, 80);
    totals[HealthMonitor::kFramesLost] = 5;
    totals[HealthMonitor::kRadioRestarts] = 2;
    totals[HealthMonitor::kOutputDropped] = 7;
    totals[HealthMonitor::kSubGRestarts] = 1;
    list_full = true;
    supply_mv = 2900;
    Run(1, 100, 80);
    list_full = false;
    supply_mv = 3300;
    monitor.AddLoop(12000);
    HealthReport r = Run(1, 100, 80);
    EXPECT_GE(r.frames_lost, 1u);
    EXPECT_GE(r.output_dropped, 1u);
    EXPECT_EQ(r.radio_restarts, 2u);
    EXPECT_EQ(r.flags, 0x1F);
    EXPECT_TRUE(r.list_full);
    EXPECT_EQ(r.max_loop_us, 12000u);
    EXPECT_EQ(r.min_supply_mv, 2900);
    r = Run(61, 100, 80);
    EXPECT_EQ(r.frames_lost, 0u);
    EXPECT_EQ(r.output_dropped, 0u);
    EXPECT_EQ(r.radio_restarts, 2u);
    EXPECT_EQ(r.flags, 0x1F & ~HealthReport::kFlagRadioRestarted);
    EXPECT_FALSE(r.list_full);
    EXPECT_EQ(r.max_loop_us, 0u);
    EXPECT_EQ(r.min_supply_mv, 3300);
}

TEST_F(HealthMonitorTest, AResetOfTheTotalsIsNoEvent) {
    totals[HealthMonitor::kRadioRestarts] = 3;
    Run(10, 100, 80);
    totals[HealthMonitor::kRadioRestarts] = 0;  // AT+RX_STATS=RESET
    EXPECT_EQ(Run(10, 100, 80).radio_restarts, 3u);
    totals[HealthMonitor::kRadioRestarts] = 1;
    EXPECT_EQ(Run(10, 100, 80).radio_restarts, 4u);
}

TEST_F(HealthMonitorTest, AnotherConfigOrALongSleepStartsOver) {
    Run(100, 1000, 900);
    config = 2;
    EXPECT_NEAR(Run(10, 10, 5).packets, 100, 15);
    now_ms += 3600000;
    EXPECT_NEAR(Run(10, 50, 5).packets, 500, 60);
}

TEST_F(HealthMonitorTest, SurvivesTheMillisecondCounterWrapping) {
    now_ms = UINT32_MAX - 20000;
    Run(5, 100, 80);
    EXPECT_NEAR(Run(60, 100, 80).packets, 1000, 40);
}
