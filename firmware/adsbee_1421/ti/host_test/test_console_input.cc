// A host that sends without pause must not keep the main loop from running, and loses no commands in the first
// kMaxPassMs.
#include <string>

#include "comms/console_input.hh"
#include "gtest/gtest.h"
#include "utils/watchdog_timeout.hh"

namespace {
// A host that sends at least as fast as the module reads: 40 us per byte, measured on the CC1314.
struct Host {
    static constexpr uint32_t kReadUs = 40;
    uint64_t now_us = 0;
    uint32_t num_clock_reads = 0;
    std::string data;  // Sent again and again.
    uint64_t pos = 0;
    uint64_t end = ~0ull;  // Bytes sent in total.

    bool Read(char& c) {
        if (pos == end) return false;
        c = data[pos++ % data.size()];
        now_us += kReadUs;
        return true;
    }
    uint32_t NowMs() {
        num_clock_reads++;
        return static_cast<uint32_t>(now_us / 1000);
    }
    // One pass as in CommsManager::UpdateAT(). Returns its bytes.
    std::string Pass() {
        std::string got;
        auto read = [this](char& c) { return Read(c); };
        auto now_ms = [this] { return NowMs(); };
        ConsoleInput::PassLimit limit(NowMs());
        char c;
        while (ConsoleInput::NextByte(read, c)) {
            got += c;
            if (limit.Reached(c, now_ms)) break;
        }
        return got;
    }
};
}  // namespace

TEST(ConsoleInput, EndlessInputEndsThePass) {
    const std::string kInputs[] = {"AT+UPTIME?\r\n", "x", std::string(1, '\0'),
                                   std::string(ConsoleInput::kMaxIgnoredBytesPerRead - 1, '\0') + "x",
                                   std::string(ConsoleInput::kMaxIgnoredBytesPerRead, '\0') + "\n"};
    for (const std::string& input : kInputs) {
        Host host;
        host.data = input;
        for (int i = 0; i < 5; i++) {
            const uint64_t start_us = host.now_us;
            host.Pass();
            // Well under the shortest watchdog timeout, with 2.4 s to spare for the last command.
            EXPECT_LT(host.now_us - start_us, (WatchdogTimeout::kMinSec * 1000 - 2400) * 1000 / 2) << input.size();
        }
    }
}

TEST(ConsoleInput, NULsAloneTakeAFewMilliseconds) {
    Host host;
    host.data = std::string(1, '\0');
    EXPECT_EQ(host.Pass(), "");
    EXPECT_LE(host.now_us, 3000u);
}

TEST(ConsoleInput, NULsAreSkippedAndNothingElse) {
    Host host;
    host.data = std::string("\0AT+\0\0RX\0\r\n", 11);
    host.end = 11;
    EXPECT_EQ(host.Pass(), "AT+RX\r\n");
    // Commands after more NULs than one read skips come in a later pass.
    host = Host();
    host.data = std::string(ConsoleInput::kMaxIgnoredBytesPerRead + 10, '\0') + "AT\r\n";
    host.end = host.data.size();
    EXPECT_EQ(host.Pass() + host.Pass(), "AT\r\n");
}

TEST(ConsoleInput, PassesContinueWhereTheLastOneEnded) {
    Host host;
    for (int i = 0; i < 9000; i++) host.data += "AT+LED_ENABLE=" + std::to_string(10000 + i) + "\r\n";
    host.end = host.data.size();
    std::string got = host.Pass();
    EXPECT_GE(got.size(), ConsoleInput::kMaxPassMs * 1000 / Host::kReadUs);  // No break before the limit.
    int num_passes = 1;
    for (; host.pos < host.end; num_passes++) got += host.Pass();
    EXPECT_EQ(got, host.data);
    EXPECT_EQ(num_passes, static_cast<int>(host.now_us / 1000 / ConsoleInput::kMaxPassMs) + 1);
}

TEST(ConsoleInput, ClockIsReadRarely) {
    Host host;
    host.data = "x";
    host.end = 6400;
    host.Pass();
    EXPECT_EQ(host.num_clock_reads, 1u + 100u);
}

TEST(ConsoleInput, SlowCommandEndsThePass) {
    Host host;
    host.data = "AT+SETTINGS=SAVE\r\n";
    host.now_us = 4294967200000ull;  // The millisecond clock wraps during the pass.
    ConsoleInput::PassLimit limit(host.NowMs());
    auto now_ms = [&host] { return host.NowMs(); };
    EXPECT_FALSE(limit.Reached('\n', now_ms));
    host.now_us += 900000;
    EXPECT_FALSE(limit.Reached('\n', now_ms));
    host.now_us += 4000000;
    EXPECT_FALSE(limit.Reached('A', now_ms));
    EXPECT_TRUE(limit.Reached('\n', now_ms));
}
