// The RP2040's half of the RP2040 <-> CC1312 link: the shipped cc1312.cc and spi_coprocessor.cpp, built with ON_PICO,
// on a model of the CC1312.
//
// The CC1312 has one main loop, which parses every packet and also decodes UAT uplinks. Its SPI peripheral has to be
// armed for each packet:
// - After the RP2040 has fetched an answer (a read's data, an ACK) that happens at once, in the interrupt.
// - After a write without an ACK it happens in the main loop. A packet that arrives before is lost.

#include <cstdint>
#include <cstring>
#include <vector>

#include "adsbee.hh"
#include "cc1312.hh"
#include "cpu_utils.hh"
#include "gtest/gtest.h"
#include "health_string.hh"

namespace {

using Command = ObjectDictionary::SCCommand;
using Address = ObjectDictionary::Address;

constexpr uint32_t kHandshakeTimeoutMs = 100;
constexpr uint64_t kNever = UINT64_MAX;

uint64_t time_us = 0;

class CC1312Model {
   public:
    void Send(const uint8_t* buf, size_t len) {
        if (state_ == kArmed) {
            packet_.assign(buf, buf + len);
            state_ = kReceived;
        } else {
            num_lost_packets++;
            if (state_ == kAnswering) state_ = kArmed;  // The interrupt drops the answer and arms the next receive.
        }
        if (busy_after_next_write_us > 0 && buf[0] != Command::kCmdReadFromSlave) {
            busy_until_us = busy_after_next_write_us == kNever ? kNever : time_us + busy_after_next_write_us;
            busy_after_next_write_us = 0;
        }
    }
    void Fetch(uint8_t* buf, size_t len) {
        memset(buf, 0, len);
        if (state_ != kAnswering) return;
        if (num_answers_to_lose > 0 && answer_[0] == Command::kCmdAck) {
            num_answers_to_lose--;
        } else {
            memcpy(buf, answer_.data(), std::min(len, answer_.size()));
        }
        state_ = kArmed;
    }
    // The main loop comes around, unless it is decoding.
    void Loop() {
        if (state_ != kReceived || time_us < busy_until_us) return;
        if (packet_[0] == Command::kCmdReadFromSlave) {
            SPICoprocessorPacket::SCReadRequestPacket request;
            request.ConstructFromBuffer(packet_.data(), packet_.size());
            static SPICoprocessorPacket::SCResponsePacket response;
            response.cmd = Command::kCmdDataBlock;
            response.data_len_bytes = request.len;
            memset(response.data, 0, request.len);
            if (request.addr == Address::kAddrDeviceStatus) {
                ObjectDictionary::SubGHzDeviceStatus status;
                status.pending_raw_packets_len_bytes = kPendingLenBytes;
                memcpy(response.data, &status, sizeof(status));
            } else if (request.addr == Address::kAddrCompositeArrayRawPackets) {
                num_packet_reads++;  // An array without packets.
            }
            response.PopulateCRC();
            Answer(response.GetBuf(), response.GetBufLenBytes());
            return;
        }
        static SPICoprocessorPacket::SCWritePacket write;
        write.ConstructFromBuffer(packet_.data(), packet_.size());
        if (write.addr == Address::kAddrSyncPulse) {
            ObjectDictionary::SyncPulse pulse;
            memcpy(&pulse, write.data, sizeof(pulse));
            counts.push_back(pulse.mlat_48mhz_counts);
        }
        if (packet_[0] == Command::kCmdWriteToSlaveRequireAck) {
            SPICoprocessorPacket::SCAckPacket ack;
            ack.ack = true;
            ack.PopulateCRC();
            Answer(ack.GetBuf(), ack.GetBufLenBytes());
        } else {
            state_ = kArmed;
        }
    }
    bool HasAnswer() const { return state_ == kAnswering; }

    static constexpr uint16_t kPendingLenBytes = sizeof(CompositeArray::RawPackets::Header) + 100;

    uint64_t busy_until_us = 0;             // The main loop decodes an uplink until then.
    uint64_t busy_after_next_write_us = 0;  // Starts decoding, for this long, as the next write arrives.
    uint32_t num_answers_to_lose = 0;       // ACKs that arrive damaged.

    std::vector<uint64_t> counts;  // Of the sync pulses.
    uint32_t num_packet_reads = 0;
    uint32_t num_lost_packets = 0;

   private:
    void Answer(const uint8_t* buf, size_t len) {
        answer_.assign(buf, buf + len);
        state_ = kAnswering;
    }

    enum State { kArmed, kReceived, kAnswering } state_ = kArmed;
    std::vector<uint8_t> packet_, answer_;
};

CC1312Model model;
spi_inst_t spi = {};

void Wait(uint32_t us) {
    for (uint32_t i = 0; i < us; i++) {
        time_us++;
        model.Loop();
    }
}

}  // namespace

BSP bsp;
ObjectDictionary object_dictionary;
HealthMonitor health_monitor;
CC1312 driver({.spi_handle = &spi});
ADSBee adsbee(driver);

absolute_time_t get_absolute_time() {
    Wait(1);
    return time_us;
}
bool gpio_get(unsigned int pin) { return pin != bsp.subg_irq_pin || !model.HasAnswer(); }  // Active low.
int spi_write_blocking(spi_inst_t*, const uint8_t* src, size_t len) {
    Wait(2 * len);  // 4 MHz.
    model.Send(src, len);
    return len;
}
int spi_read_blocking(spi_inst_t*, uint8_t, uint8_t* dst, size_t len) {
    Wait(2 * len);
    model.Fetch(dst, len);
    return len;
}

// Linked in, but nothing here depends on them.
CPUMonitor* CPUMonitor::ThisCore() {
    static CPUMonitor cpu_monitor({});
    return &cpu_monitor;
}
void HealthMonitor::AddSubGStatus(uint32_t, uint32_t) {}
uint32_t crc32_ieee_802_3(const uint8_t*, uint32_t, uint32_t) { return 0; }
uint16_t ObjectDictionary::UnpackLogMessages(uint8_t*, uint16_t, PFBQueue<LogMessage>&, uint16_t) { return 0; }
bool SettingsManager::GetDeviceIdentity(DeviceIdentity&) { return false; }
bool SettingsManager::GetDeviceInfo(DeviceInfo&) { return false; }

class CC1312Link : public ::testing::Test {
   protected:
    void SetUp() override {
        time_us += 10 * 1000000ull;  // Far from everything the last test did.
        model = CC1312Model();
        adsbee.subg_radio.Read(Address::kAddrDeviceStatus, driver.device_status);
        ASSERT_FALSE(adsbee.subg_radio.IsLinkDown());
        adsbee.sync_pulse_service.SetEmitter([]() -> uint64_t { return 48 * time_us; });
        adsbee.sync_pulse_service.Allow();
        time_us += 2 * SyncPulseService::kIntervalUs;
        adsbee.sync_pulse_service.Service(static_cast<uint32_t>(time_us));
    }
    uint64_t Count() const { return adsbee.sync_pulse_service.GetLastPulse().mlat_48mhz_counts; }
    // Runs Update() and returns how long it took.
    uint32_t UpdateMs(bool expected) {
        const uint64_t start_us = time_us;
        EXPECT_EQ(driver.Update(), expected);
        return (time_us - start_us) / 1000;
    }
};

TEST_F(CC1312Link, DeliversTheCountOfAPulseOnce) {
    EXPECT_LT(UpdateMs(true), 10u);
    EXPECT_LT(UpdateMs(true), 10u);
    EXPECT_EQ(model.counts, std::vector<uint64_t>{Count()});
    EXPECT_EQ(model.num_packet_reads, 2u);
}

// Seen with live ground stations: the count arrived just as an uplink was decoded, and the read right after it got
// lost.
TEST_F(CC1312Link, AnUplinkBeingDecodedLosesNoRequestAfterTheCount) {
    model.busy_after_next_write_us = 20 * 1000;
    EXPECT_LT(UpdateMs(true), kHandshakeTimeoutMs);
    EXPECT_EQ(model.num_lost_packets, 0u);
    EXPECT_EQ(model.counts, std::vector<uint64_t>{Count()});
    EXPECT_EQ(model.num_packet_reads, 1u);
}

// The count is sent again. The CC1312 ignores one that it has already (SyncPulsePairing).
TEST_F(CC1312Link, ALostAckOnlyCostsTime) {
    model.num_answers_to_lose = 1;
    EXPECT_LT(UpdateMs(true), 2 * kHandshakeTimeoutMs);
    EXPECT_EQ(model.counts, (std::vector<uint64_t>{Count(), Count()}));
    EXPECT_EQ(model.num_packet_reads, 1u);
    EXPECT_FALSE(adsbee.subg_radio.IsLinkDown());
}

// Three tries without an ACK: the link counts as down, so reads fail at once until the next probe.
TEST_F(CC1312Link, AFailedWriteTakesTheLinkDownForAWhile) {
    model.busy_after_next_write_us = kNever;
    EXPECT_LT(UpdateMs(false), 3 * kHandshakeTimeoutMs + 20);
    EXPECT_TRUE(adsbee.subg_radio.IsLinkDown());
    EXPECT_EQ(model.num_packet_reads, 0u);

    model.busy_until_us = 0;
    Wait(1000);
    EXPECT_EQ(UpdateMs(false), 0u);
    Wait(SPILinkGate::kProbeIntervalMs * 1000);
    UpdateMs(false);  // This probe meets the ACK that the CC1312 still had to give, and gets lost.
    Wait(SPILinkGate::kProbeIntervalMs * 1000);
    UpdateMs(true);
    EXPECT_FALSE(adsbee.subg_radio.IsLinkDown());
    EXPECT_EQ(model.num_packet_reads, 1u);
}
