#include <deque>
#include <map>
#include <vector>

#include "gnss/m10_receiver.hh"
#include "gtest/gtest.h"

namespace {

// A MAX-M10S on the other end of the UART: answers only at its own baud rate.
struct FakeM10 {
    bool present = true;
    uint32_t baud = 9600;
    std::map<uint32_t, uint8_t> ram;  // Profile keys only (all one byte).
    uint32_t bbr_baud = 0;
    std::deque<uint8_t> to_host;

    void Reply(uint8_t cls, uint8_t id, const std::vector<uint8_t>& payload) {
        uint8_t frame[256];
        uint16_t n = UBX::WriteFrame(cls, id, payload.data(), payload.size(), frame, sizeof(frame));
        to_host.insert(to_host.end(), frame, frame + n);
    }
    void Ack(uint8_t id, bool ack) { Reply(UBX::kClassAck, ack ? UBX::kIdAckAck : UBX::kIdAckNak, {UBX::kClassCfg, id}); }

    void Receive(uint32_t host_baud, uint8_t cls, uint8_t id, const uint8_t* p, uint16_t len) {
        if (!present || host_baud != baud) return;  // Framing errors at the wrong rate.
        if (cls == UBX::kClassMon && id == UBX::kIdMonVer) {
            Reply(cls, id, std::vector<uint8_t>(40, 'v'));
        } else if (cls == UBX::kClassCfg && id == UBX::kIdCfgValset) {
            for (uint16_t pos = 4; pos < len;) {
                uint32_t key = p[pos] | p[pos + 1] << 8 | p[pos + 2] << 16 | uint32_t(p[pos + 3]) << 24;
                if (key == M10Receiver::kCfgUart1Baudrate) {
                    uint32_t v = p[pos + 4] | p[pos + 5] << 8 | p[pos + 6] << 16 | uint32_t(p[pos + 7]) << 24;
                    Ack(id, true);
                    baud = v;
                    if (p[1] & 0x02) bbr_baud = v;
                    return;
                }
                ram[key] = p[pos + 4];
                pos += 5;
            }
            Ack(id, true);
        } else if (cls == UBX::kClassCfg && id == UBX::kIdCfgValget) {
            std::vector<uint8_t> out = {1, 0, 0, 0};
            for (uint16_t pos = 4; pos + 4 <= len; pos += 4) {
                for (int i = 0; i < 4; i++) out.push_back(p[pos + i]);
                uint32_t key = p[pos] | p[pos + 1] << 8 | p[pos + 2] << 16 | uint32_t(p[pos + 3]) << 24;
                out.push_back(ram.count(key) ? ram[key] : 0);
            }
            Reply(cls, id, out);
        }
    }
};

struct FakePort : M10Port {
    FakeM10& module;
    uint32_t baud = 115200;
    unsigned frames_sent = 0;
    unsigned valsets = 0;
    explicit FakePort(FakeM10& m) : module(m) {}
    bool SendUbx(uint8_t cls, uint8_t id, const uint8_t* payload, uint16_t length) override {
        frames_sent++;
        if (cls == UBX::kClassCfg && id == UBX::kIdCfgValset) valsets++;
        module.Receive(baud, cls, id, payload, length);
        return true;
    }
    bool Transmitting() const override { return false; }
    bool SetBaudrate(uint32_t b) override {
        baud = b;
        return true;
    }
    uint32_t baudrate() const override { return baud; }
};

constexpr uint32_t kRates[] = {9600, 38400, 115200};

struct Bench {
    FakeM10 module;
    FakePort port{module};
    M10Receiver receiver{port, kRates, 3};
    uint32_t now_ms = 1000;
    bool nmea = false;  // Module sends NMEA (fed as liveness) once a second when configured.

    void Run(uint32_t ms) {
        for (uint32_t end = now_ms + ms; now_ms < end; now_ms++) {
            receiver.Update(now_ms);
            while (!module.to_host.empty()) {
                // Bytes sent at the module's rate only reach us intact at the same rate.
                uint8_t b = module.to_host.front();
                module.to_host.pop_front();
                if (port.baud == module.baud) receiver.Ingest(b, now_ms);
            }
            if (nmea && module.present && port.baud == module.baud && now_ms % 1000 == 0 &&
                module.ram[M10Receiver::kProfile[0].key] == 1) {
                receiver.OnNMEASentence(now_ms);
            }
        }
    }
};

}  // namespace

TEST(M10Receiver, FindsReceiverAtPowerUpRateAndConfiguresIt) {
    Bench b;
    b.module.baud = 9600;
    b.receiver.Start(115200, b.now_ms);
    b.Run(5000);
    EXPECT_TRUE(b.receiver.IsConfigured());
    EXPECT_EQ(b.module.baud, 115200u);
    EXPECT_EQ(b.module.bbr_baud, 115200u);
    EXPECT_EQ(b.port.baud, 115200u);
    for (const auto& item : M10Receiver::kProfile) EXPECT_EQ(b.module.ram[item.key], item.value);
}

TEST(M10Receiver, ConfiguredReceiverIsOnlyReadBack) {
    Bench b;
    b.module.baud = 115200;
    for (const auto& item : M10Receiver::kProfile) b.module.ram[item.key] = item.value;
    b.receiver.Start(115200, b.now_ms);
    b.Run(3000);
    EXPECT_TRUE(b.receiver.IsConfigured());
    EXPECT_EQ(b.port.valsets, 0u);
    EXPECT_EQ(b.port.frames_sent, 2u);  // UBX-MON-VER and one UBX-CFG-VALGET.
}

TEST(M10Receiver, SendsNothingOnceConfiguredWhileNMEAFlows) {
    Bench b;
    b.nmea = true;
    b.receiver.Start(115200, b.now_ms);
    b.Run(5000);
    ASSERT_TRUE(b.receiver.IsConfigured());
    const unsigned sent = b.port.frames_sent;
    b.Run(600000);
    EXPECT_TRUE(b.receiver.IsConfigured());
    EXPECT_EQ(b.port.frames_sent, sent);
}

TEST(M10Receiver, AbsentReceiverProbesBackOff) {
    Bench b;
    b.module.present = false;
    b.receiver.Start(115200, b.now_ms);
    b.Run(10000);
    const unsigned early = b.port.frames_sent;
    EXPECT_GE(early, 3u);
    b.Run(600000);
    // Rounds of 3 probes at most kMaxBackoffMs apart: about 10 rounds in 10 minutes, not one probe a second.
    EXPECT_LE(b.port.frames_sent - early, 3u * (600000 / M10Receiver::kMaxBackoffMs + 4));
    EXPECT_EQ(b.receiver.backoff_ms(), M10Receiver::kMaxBackoffMs);
    // Found again after it appears.
    b.module.present = true;
    b.nmea = true;
    b.Run(2 * M10Receiver::kMaxBackoffMs);
    EXPECT_TRUE(b.receiver.IsConfigured());
    EXPECT_EQ(b.receiver.backoff_ms(), M10Receiver::kMinBackoffMs);
}

TEST(M10Receiver, SearchesAgainWhenNMEAStops) {
    Bench b;
    b.nmea = true;
    b.receiver.Start(115200, b.now_ms);
    b.Run(5000);
    ASSERT_TRUE(b.receiver.IsConfigured());
    // Power cycle without backup power: back at 9600 with the factory profile.
    b.module.baud = 9600;
    b.module.ram.clear();
    b.Run(M10Receiver::kSilenceTimeoutMs + 5000);
    EXPECT_TRUE(b.receiver.IsConfigured());
    EXPECT_EQ(b.module.baud, 115200u);
    EXPECT_EQ(b.module.ram[M10Receiver::kProfile[0].key], 1u);
}

TEST(M10Receiver, NewBaudRateMovesTheReceiver) {
    Bench b;
    b.nmea = true;
    b.receiver.Start(115200, b.now_ms);
    b.Run(5000);
    ASSERT_TRUE(b.receiver.IsConfigured());
    b.receiver.Start(38400, b.now_ms);
    b.Run(5000);
    EXPECT_TRUE(b.receiver.IsConfigured());
    EXPECT_EQ(b.module.baud, 38400u);
    EXPECT_EQ(b.port.baud, 38400u);
}

TEST(UBX, ParserSkipsNMEAAndChecksBadChecksums) {
    uint8_t frame[32];
    const uint8_t payload[2] = {UBX::kClassCfg, UBX::kIdCfgValset};
    uint16_t n = UBX::WriteFrame(UBX::kClassAck, UBX::kIdAckAck, payload, 2, frame, sizeof(frame));
    ASSERT_EQ(n, 10);
    UBX::Parser parser;
    UBX::Message m;
    int complete = 0;
    for (char c : std::string("$GPGGA,1*00\r\n")) complete += parser.IngestByte(c, 0, m);
    for (uint16_t i = 0; i < n; i++) complete += parser.IngestByte(frame[i], 0, m);
    EXPECT_EQ(complete, 1);
    EXPECT_TRUE(m.Is(UBX::kClassAck, UBX::kIdAckAck));
    frame[n - 1] ^= 1;
    for (uint16_t i = 0; i < n; i++) complete += parser.IngestByte(frame[i], 0, m);
    EXPECT_EQ(complete, 1);
    EXPECT_EQ(UBX::WriteFrame(1, 2, payload, 2, frame, 9), 0u);
}
