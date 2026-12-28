// The ESP32's half of the RP2040 <-> ESP32 link: the shipped pico.cpp and spi_coprocessor.cpp, built with ON_ESP32, on a
// model of ESP-IDF's SPI slave driver. The RP2040 is a model too: it sends one packet at a time, up to 3 times.
//
// The model loses packets the way the driver does if a packet arrives while its receive is being armed: the length is
// reported, but the DMA writes only the packet's last bytes, or nothing.

#include <cstdint>
#include <cstring>
#include <deque>
#include <new>
#include <random>
#include <string>
#include <vector>

#include "gtest/gtest.h"
#include "pico.hh"
#include "spi_coprocessor.hh"

BSP bsp;
ObjectDictionary object_dictionary;
Pico pico_ll({});

namespace {

using Command = ObjectDictionary::SCCommand;
using Address = ObjectDictionary::Address;
using WritePacket = SPICoprocessorPacket::SCWritePacket;
using ReadRequestPacket = SPICoprocessorPacket::SCReadRequestPacket;

struct ScenarioDone {};  // Thrown out of the ESP32's blocking wait once the RP2040 has nothing left to send.

struct Exchange {
    bool is_write;
    std::vector<uint8_t> data;  // Write: what to write. Read: as many bytes are requested.
    bool require_ack = true;    // Write: without it the RP2040 never learns that the packet was lost.
};

struct Fault {
    bool lost = false;
    uint16_t num_last_bytes = 0;     // Lost packet: this many of its last bytes still land in the buffer.
    int32_t reported_len_bytes = -1;  // -1: the packet's own length.
};

std::vector<std::vector<uint8_t>> writes_done;  // What the ESP32 wrote into its object dictionary.

class RP2040Model {
   public:
    void Reset() { *this = RP2040Model(); }

    /** One step of the outside world, while the ESP32's task waits: a response is fetched or a packet is sent. */
    void Step() {
        if (awaiting_answer_) {
            awaiting_answer_ = false;
            if (exchanges[next_].is_write && !exchanges[next_].require_ack) {
                Finish(true);
            } else if (handshake && !armed.empty()) {
                FetchAnswer();
            } else {
                Finish(false);  // 100 ms without an answer.
            }
            return;
        }
        if (next_ == exchanges.size()) throw ScenarioDone();
        ASSERT_FALSE(armed.empty()) << "Nothing armed: the packet would be lost.";
        ASSERT_FALSE(handshake) << "Handshake high without an answer due.";
        SendPacket();
    }

    std::vector<Exchange> exchanges;
    std::deque<Fault> faults;  // One per packet sent, then none.
    std::deque<spi_slave_transaction_t*> armed, done;
    bool handshake = false;

    // Results.
    uint32_t acked = 0;
    uint32_t acked_but_not_done = 0;
    uint32_t wrong_writes = 0;
    uint32_t wrong_reads = 0;
    uint32_t gave_up = 0;

   private:
    static constexpr uint16_t kMaxTries = 3;

    void SendPacket() {
        const Exchange& exchange = exchanges[next_];
        std::vector<uint8_t> bytes;
        if (exchange.is_write) {
            static WritePacket packet;
            packet.cmd = exchange.require_ack ? Command::kCmdWriteToSlaveRequireAck : Command::kCmdWriteToSlave;
            packet.addr = Address::kAddrScratch;
            packet.offset = 0;
            packet.len = exchange.data.size();
            memcpy(packet.data, exchange.data.data(), exchange.data.size());
            packet.PopulateCRC();
            bytes.assign(packet.GetBuf(), packet.GetBuf() + packet.GetBufLenBytes());
        } else {
            ReadRequestPacket packet;
            packet.cmd = Command::kCmdReadFromSlave;
            packet.addr = Address::kAddrScratch;
            packet.len = exchange.data.size();
            packet.PopulateCRC();
            bytes.assign(packet.GetBuf(), packet.GetBuf() + packet.GetBufLenBytes());
        }

        Fault fault;
        if (!faults.empty()) {
            fault = faults.front();
            faults.pop_front();
        }
        spi_slave_transaction_t* receive = armed.front();
        armed.pop_front();
        uint8_t* buf = static_cast<uint8_t*>(receive->rx_buffer);
        if (!fault.lost) {
            memcpy(buf, bytes.data(), bytes.size());
        } else {
            memcpy(buf, bytes.data() + bytes.size() - fault.num_last_bytes, fault.num_last_bytes);
        }
        receive->trans_len = 8 * (fault.reported_len_bytes < 0 ? bytes.size() : fault.reported_len_bytes);
        done.push_back(receive);
        awaiting_answer_ = true;
        num_writes_before_ = writes_done.size();
    }

    void FetchAnswer() {
        spi_slave_transaction_t* response = armed.front();
        armed.pop_front();
        response->trans_len = response->length;
        const uint8_t* buf = static_cast<const uint8_t*>(response->tx_buffer);
        const Exchange& exchange = exchanges[next_];
        bool ok;
        if (exchange.is_write) {
            ok = buf[0] == Command::kCmdAck && buf[1] != 0;
            if (ok) {
                acked++;
                if (writes_done.size() == num_writes_before_ || writes_done.back() != exchange.data) {
                    acked_but_not_done++;
                }
            }
        } else {
            ok = buf[0] == Command::kCmdDataBlock && response->length / 8 == exchange.data.size() + 3;
            if (!ok) wrong_reads++;
        }
        handshake = false;
        done.push_back(response);
        Finish(ok);
    }

    void Finish(bool ok) {
        for (size_t i = num_writes_before_; i < writes_done.size(); i++) {
            if (!exchanges[next_].is_write || writes_done[i] != exchanges[next_].data) wrong_writes++;
        }
        num_writes_before_ = writes_done.size();
        if (!ok && ++tries_ < kMaxTries) return;  // Send it again.
        if (!ok) gave_up++;
        tries_ = 0;
        next_++;
    }

    size_t next_ = 0;
    uint16_t tries_ = 0;
    bool awaiting_answer_ = false;
    size_t num_writes_before_ = 0;
};

RP2040Model rp2040;

}  // namespace

// The driver, as far as pico.cpp uses it: transactions are armed in the order they were queued.
esp_err_t spi_slave_initialize(spi_host_device_t, const spi_bus_config_t*, const spi_slave_interface_config_t*, int) {
    return ESP_OK;
}
esp_err_t spi_slave_queue_trans(spi_host_device_t, spi_slave_transaction_t* trans, TickType_t) {
    rp2040.armed.push_back(trans);
    if (trans->user != nullptr) rp2040.handshake = true;  // Solicits a transfer.
    return ESP_OK;
}
esp_err_t spi_slave_get_trans_result(spi_host_device_t, spi_slave_transaction_t** trans, TickType_t) {
    while (rp2040.done.empty()) {
        rp2040.Step();
        if (::testing::Test::HasFatalFailure()) throw ScenarioDone();
    }
    *trans = rp2040.done.front();
    rp2040.done.pop_front();
    return ESP_OK;
}
void gpio_set_level(gpio_num_t, uint32_t) {}

// The object dictionary's contents don't matter here, only that a write is done once and with the right data.
bool ObjectDictionary::SetBytes(Address, uint8_t* buf, uint16_t buf_len, uint16_t) {
    writes_done.emplace_back(buf, buf + buf_len);
    return true;
}
bool ObjectDictionary::GetBytes(Address, uint8_t* buf, uint16_t buf_len, uint16_t) {
    memset(buf, 0x5A, buf_len);
    return true;
}

namespace {

class ESP32Link : public ::testing::Test {
   protected:
    void SetUp() override {
        rp2040.Reset();
        writes_done.clear();
        // A fresh object: the one before still has a receive queued.
        pico_ll.~Pico();
        new (&pico_ll) Pico({});
        ASSERT_TRUE(pico_ll.Init());
    }

    void Run() {
        SPICoprocessor coprocessor({.interface = pico_ll});
        ::testing::internal::CaptureStdout();  // Lost packets are logged.
        try {
            while (true) coprocessor.Update();
        } catch (const ScenarioDone&) {
        }
        log = ::testing::internal::GetCapturedStdout();
    }

    static Exchange Write(uint16_t len, uint8_t fill) { return {true, std::vector<uint8_t>(len, fill)}; }
    static Exchange Read(uint16_t len) { return {false, std::vector<uint8_t>(len)}; }

    static void ExpectNothingWrong() {
        EXPECT_EQ(rp2040.acked_but_not_done, 0u);
        EXPECT_EQ(rp2040.wrong_writes, 0u);
        EXPECT_EQ(rp2040.wrong_reads, 0u);
        EXPECT_EQ(rp2040.gave_up, 0u);
    }

    std::string log;
};

}  // namespace

TEST_F(ESP32Link, NothingLost) {
    rp2040.exchanges = {Read(40), Write(143, 1), Write(143, 2), Read(12), Write(1, 3)};
    Run();
    ExpectNothingWrong();
    EXPECT_EQ(writes_done.size(), 3u);
    EXPECT_EQ(log, "");
}

// The case on the bench: the status write after a status read is lost, the buffer still holds the read request.
TEST_F(ESP32Link, WriteLostAfterRead) {
    rp2040.exchanges = {Read(40), Write(143, 1)};
    rp2040.faults = {{}, {.lost = true}};
    Run();
    ExpectNothingWrong();
    EXPECT_EQ(writes_done.size(), 1u);
    EXPECT_NE(log.find("Lost a 151 Byte packet"), std::string::npos) << log;
}

// The write before has the same length: read again, even its CRC fits.
TEST_F(ESP32Link, WriteLostAfterWriteOfSameLength) {
    rp2040.exchanges = {Write(143, 1), Write(143, 2), Read(40)};
    rp2040.faults = {{}, {.lost = true}};
    Run();
    ExpectNothingWrong();
    EXPECT_EQ(writes_done, (std::vector<std::vector<uint8_t>>{Exchange(Write(143, 1)).data, Exchange(Write(143, 2)).data}));
}

// No answer, so the ESP32 queues the next receive only after it is done with the write.
TEST_F(ESP32Link, WriteLostAfterWriteWithoutAck) {
    Exchange first = Write(143, 1);
    first.require_ack = false;
    rp2040.exchanges = {first, Write(143, 2)};
    rp2040.faults = {{}, {.lost = true}};
    Run();
    ExpectNothingWrong();
    EXPECT_EQ(writes_done.size(), 2u);
}

// The last bytes of the lost packet land at the start of the buffer. Over all these packets each of them takes every
// value, the first bytes of the packet before it included.
TEST_F(ESP32Link, LastBytesOfLostWriteDontRevivePreviousWrite) {
    for (uint16_t num_last_bytes = 1; num_last_bytes < 8; num_last_bytes++) {
        for (uint16_t i = 0; i < 2000; i++) {
            Exchange previous = Write(20, 1), lost = Write(20, 2);
            lost.data[0] = i & 0xFF;
            lost.data[1] = i >> 8;
            rp2040.exchanges.push_back(previous);
            rp2040.exchanges.push_back(lost);
            rp2040.faults.push_back({});
            rp2040.faults.push_back({.lost = true, .num_last_bytes = num_last_bytes});
            rp2040.faults.push_back({});  // Sent again.
        }
    }
    Run();
    ExpectNothingWrong();
    EXPECT_EQ(rp2040.acked, 7 * 2000 * 2u);
}

// Too short for a packet: the write before it isn't done again.
TEST_F(ESP32Link, ShortLengthAfterWrite) {
    for (int32_t len = 0; len < 8; len++) {
        rp2040.exchanges.push_back(Write(20, 1 + len));
        rp2040.exchanges.push_back(Write(20, 101 + len));
        rp2040.faults.push_back({});
        // The first byte that arrives is a write command.
        rp2040.faults.push_back({.lost = false, .reported_len_bytes = len});
        rp2040.faults.push_back({});  // Sent again.
    }
    Run();
    ExpectNothingWrong();
    EXPECT_EQ(writes_done.size(), 16u);
}

TEST_F(ESP32Link, RandomTraffic) {
    std::mt19937 rng(1);
    auto below = [&rng](uint32_t n) { return static_cast<uint32_t>(rng() % n); };
    for (uint32_t i = 0; i < 20000; i++) {
        // Few lengths, so that packets of the same length often follow each other.
        const uint16_t len = 1 + 20 * below(4);
        rp2040.exchanges.push_back(below(2) ? Write(len, below(256)) : Read(len));
        // Each packet gets through on the 3rd try at the latest.
        for (uint16_t num_lost = 0; num_lost < 2 && below(5) == 0; num_lost++) {
            rp2040.faults.push_back({.lost = true, .num_last_bytes = static_cast<uint16_t>(below(2) ? 0 : below(8))});
        }
        rp2040.faults.push_back({});
    }
    Run();
    ExpectNothingWrong();
}
