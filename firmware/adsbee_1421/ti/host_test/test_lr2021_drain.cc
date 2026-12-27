// The RX drain (lr2021_async.cpp, lr2021_irq_drain.cpp) on a simulated board: the tests end the SPI frames and choose
// where in the main loop's code the BUSY, LR_IRQ and SPI interrupts run.
#include <ti/drivers/GPIO.h>
#include <ti/drivers/SPI.h>
#include <ti/drivers/dpl/HwiP.h>

#include <cstring>
#include <functional>
#include <utility>
#include <vector>

#include "gtest/gtest.h"
#include "lr2021.hh"
#include "mlat/mlat_capture.hh"
#include "mlat/mlat_clear_dma.hh"
#include "mlat/mlat_sweep_timer.hh"

uint64_t time_since_boot_us = 0;

namespace {

enum Pin : uint_least8_t { kNss = 1, kBusy, kEnable, kSclk, kPico, kIrq };

struct Board {
    bool busy = false;
    bool irq_line = false;
    bool clear_armed = false;
    SPI_CallbackFxn callback = nullptr;
    SPI_Transaction* frame = nullptr;  // On the bus.
    std::function<void()> after_busy_read;  // Interrupts that come just after the next read of the BUSY pin.
    std::function<void()> before_disable;   // Interrupts that come just before the next HwiP_disable().
};
Board board;

void RunOnce(std::function<void()>& interrupts) {
    std::function<void()> run = std::move(interrupts);
    interrupts = nullptr;
    if (run) {
        run();
    }
}

}  // namespace

// TI drivers.

void SPI_Params_init(SPI_Params* params) { *params = {}; }
SPI_Handle SPI_open(uint_least8_t, SPI_Params* params) {
    board.callback = params->transferCallbackFxn;
    return reinterpret_cast<SPI_Handle>(&board);
}
void SPI_close(SPI_Handle) {}
bool SPI_transfer(SPI_Handle, SPI_Transaction* transaction) {
    EXPECT_EQ(board.frame, nullptr) << "two frames on the bus";
    board.frame = transaction;
    return true;
}
void SPI_transferCancel(SPI_Handle handle) {
    if (SPI_Transaction* frame = std::exchange(board.frame, nullptr)) {
        frame->status = SPI_TRANSFER_CANCELED;
        board.callback(handle, frame);
    }
}

unsigned GPIO_read(uint_least8_t index) {
    if (index == kBusy) {
        const bool level = board.busy;
        RunOnce(board.after_busy_read);
        return level;
    }
    return index == kIrq && board.irq_line;
}
void GPIO_write(uint_least8_t, unsigned) {}
void GPIO_enableInt(uint_least8_t) {}
void GPIO_disableInt(uint_least8_t) {}
void GPIO_clearInt(uint_least8_t) {}
int GPIO_setConfig(uint_least8_t, uint32_t) { return 0; }
int GPIO_resetConfig(uint_least8_t) { return 0; }

uintptr_t HwiP_disable() {
    RunOnce(board.before_disable);
    return 0;
}
void HwiP_restore(uintptr_t) {}

// MLAT hardware.

namespace mlat_capture {
uint32_t Counter() { return 0; }
bool PinHigh() { return false; }
uint32_t NewestCaptureAge() { return kCounterMask; }
}  // namespace mlat_capture

namespace mlat_clear_dma {
void Arm() { board.clear_armed = true; }
bool Disarm() {
    board.clear_armed = false;
    return true;
}
bool Armed() { return board.clear_armed; }
bool ClearPending() { return false; }
}  // namespace mlat_clear_dma

namespace mlat_sweep_timer {
void Fire(uint32_t) {}
}  // namespace mlat_sweep_timer

class LR2021TestAccessor {
   public:
    explicit LR2021TestAccessor(LR2021& lr) : lr_(lr) {}
    void Open() { lr_.spi_handle_ = SPI_open(0, &lr_.spi_params_); }
    LR2021DrainState state() const { return lr_.drain_state_; }

   private:
    LR2021& lr_;
};

namespace {

using State = LR2021DrainState;
using Result = LR2021::DrainResult;
using Bytes = std::vector<uint8_t>;

constexpr uint16_t kPacketLen = LR2021::kOokFifoPacketLenBytes;

// Stat words of a chip in RX: the last command was a read and its data follows, or it was processed.
constexpr uint8_t kStatData[] = {0x06, 0x04};
constexpr uint8_t kStatOk[] = {0x04, 0x04};

class LR2021Drain : public testing::Test {
   protected:
    LR2021Drain() : lr({0, kNss, kBusy, kEnable, kSclk, kPico, kIrq}), acc(lr) {
        Restart();
    }

    void Restart() {
        lr.CancelAsync();
        lr.fifo_overflow_pending = false;
        lr.fifo_overflow_count = 0;
        board = Board();
        acc.Open();
    }

    // Ends the frame on the bus with the chip's bytes (zeros after them), as the SPI interrupt does. BUSY is high
    // while the chip processes the frame.
    void EndFrame(const uint8_t (&stat)[2], const Bytes& data = {}) {
        SPI_Transaction* frame = std::exchange(board.frame, nullptr);
        ASSERT_NE(frame, nullptr);
        ASSERT_LE(2 + data.size(), frame->count);
        uint8_t* rx = static_cast<uint8_t*>(frame->rxBuf);
        memset(rx, 0, frame->count);
        memcpy(rx, stat, 2);
        memcpy(rx + 2, data.data(), data.size());
        frame->status = SPI_TRANSFER_COMPLETED;
        board.busy = true;
        board.callback(nullptr, frame);
    }

    void BusyFalls(bool interrupt = true) {
        board.busy = false;
        if (interrupt) {
            lr.HandleBusyFall();
        }
    }

    static Bytes Level(uint16_t level) { return {static_cast<uint8_t>(level >> 8), static_cast<uint8_t>(level)}; }

    // One DF17 capture whose first two bytes would be a FIFO level of over 256.
    static Bytes Packet() {
        Bytes packet(kPacketLen, 0x5A);
        packet[0] = 0x8D;
        packet[1] = 0xBE;
        return packet;
    }

    // An MLAT sweep up to the end of its level answer: the BUSY-fall interrupt comes next.
    void SweepToLevelAnswer(uint16_t level) {
        lr.SetMlatSweepEnabled(true);
        ASSERT_TRUE(lr.StartRxDrain());
        ASSERT_EQ(lr.ServiceRxDrain(), Result::kInProgress);
        EndFrame(kStatOk);  // The request.
        BusyFalls();
        ASSERT_EQ(acc.state(), State::kLevelRsp);
        EndFrame(kStatData, Level(level));
        ASSERT_EQ(acc.state(), State::kLevelRsp);
    }

    // A drain without MLAT up to the wait for its level answer's end.
    void LoopDrainToLevelAnswer(uint16_t level) {
        ASSERT_TRUE(lr.StartRxDrain());
        ASSERT_EQ(lr.ServiceRxDrain(), Result::kInProgress);
        EndFrame(kStatOk);
        BusyFalls(false);
        ASSERT_EQ(lr.ServiceRxDrain(), Result::kInProgress);
        ASSERT_EQ(acc.state(), State::kLevelRsp);
        EndFrame(kStatData, Level(level));
        BusyFalls(false);
    }

    void ExpectOnePacketRead() {
        EXPECT_EQ(lr.drain_level(), kPacketLen);
        EXPECT_EQ(memcmp(lr.drain_payload(), Packet().data(), kPacketLen), 0);
        EXPECT_FALSE(lr.drain_fifo_was_full());
        EXPECT_FALSE(lr.fifo_overflow_pending);
    }

    LR2021 lr;
    LR2021TestAccessor acc;
};

}  // namespace

TEST_F(LR2021Drain, SweepReadsTheFifoFromTheInterrupts) {
    SweepToLevelAnswer(kPacketLen);
    BusyFalls();
    ASSERT_EQ(acc.state(), State::kFifoRead);
    EXPECT_EQ(lr.ServiceRxDrain(), Result::kInProgress);
    EndFrame(kStatOk, Packet());
    EXPECT_EQ(lr.ServiceRxDrain(), Result::kDataReady);
    ExpectOnePacketRead();
}

// The main loop is still looking at the level answer when the BUSY-fall interrupt posts the FIFO read, which ends
// before the loop runs on. The buffer then holds packets, not a level.
TEST_F(LR2021Drain, PacketsAreNotTakenForALevel) {
    SweepToLevelAnswer(kPacketLen);
    board.after_busy_read = [this] {
        BusyFalls();
        ASSERT_EQ(acc.state(), State::kFifoRead);
        EndFrame(kStatOk, Packet());
    };
    EXPECT_EQ(lr.ServiceRxDrain(), Result::kDataReady);
    ExpectOnePacketRead();
}

TEST_F(LR2021Drain, FullFifoIsFlushedWithMlat) {
    for (bool interrupt_during_loop : {false, true}) {
        SweepToLevelAnswer(LR2021::kRxFifoMaxDepthBytes);
        if (interrupt_during_loop) {
            board.after_busy_read = [this] { BusyFalls(); };
        } else {
            BusyFalls();
        }
        EXPECT_EQ(lr.ServiceRxDrain(), Result::kInProgress);
        EXPECT_TRUE(lr.fifo_overflow_pending);
        EXPECT_TRUE(lr.drain_fifo_was_full());
        Restart();
    }
}

TEST_F(LR2021Drain, FullFifoIsFlushedWithoutMlat) {
    LoopDrainToLevelAnswer(LR2021::kRxFifoMaxDepthBytes);
    EXPECT_EQ(lr.ServiceRxDrain(), Result::kInProgress);
    EXPECT_TRUE(lr.fifo_overflow_pending);
    EXPECT_TRUE(lr.drain_fifo_was_full());
    EXPECT_EQ(lr.drain_level(), 18 * kPacketLen);  // Whole packets only.
}

// The LR_IRQ interrupt takes over a drain whose FIFO flags the main loop is about to use: the overflow counts once.
TEST_F(LR2021Drain, OverflowFlagOfAStolenDrainCountsOnce) {
    for (bool stolen : {false, true}) {
        LoopDrainToLevelAnswer(0);
        board.irq_line = true;
        ASSERT_EQ(lr.ServiceRxDrain(), Result::kInProgress);  // Nothing to read, so the clear tail runs.
        ASSERT_EQ(acc.state(), State::kClearFifoCmd);
        EndFrame(kStatData);
        BusyFalls(false);
        ASSERT_EQ(lr.ServiceRxDrain(), Result::kInProgress);
        ASSERT_EQ(acc.state(), State::kClearFifoRsp);
        EndFrame(kStatData, {LR2021::kFifoIrqFlagsResyncMask, 0});
        if (stolen) {
            board.before_disable = [this] { lr.HandleIrqLine(); };
        }
        lr.ServiceRxDrain();
        EXPECT_EQ(LR2021DrainIsChainState(acc.state()), stolen);
        EXPECT_TRUE(lr.fifo_overflow_pending);
        EXPECT_EQ(lr.fifo_overflow_count, 1u);
        Restart();
    }
}
