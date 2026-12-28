// The RX drain (lr2021_async.cpp, lr2021_irq_drain.cpp) on a simulated board: the tests end the SPI frames and choose
// where in the main loop's code the BUSY, LR_IRQ and SPI interrupts run.
#include <ti/drivers/GPIO.h>
#include <ti/drivers/SPI.h>
#include <ti/drivers/dpl/HwiP.h>

#if defined(__linux__) && defined(__x86_64__)
#define CAN_STEP_INSTRUCTIONS
#include <signal.h>
#endif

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
    uint32_t now = 1000000;       // MLAT capture timer.
    uint32_t newest_edge = 0;     // Of the sync line.
    bool sync_line = false;       // High from an edge until its clear is done.
    bool clearing = false;        // Since clear_started_at. The line stays high meanwhile, and hides a new packet.
    uint32_t clear_started_at = 0;
    int pending_clears = 0;
    uint32_t timer_ticks = 0;     // The sweep timer's pending shot (0: none).
    bool nss = true;
    uint32_t nss_rose_at = 0;
    int disabled = 0;                       // HwiP_disable() calls not restored yet.
    bool nss_rose_masked = false;
    // Frames end at once, BUSY never shows, and time goes on by 1 us with every look at the newest edge.
    bool sync_frames = false;
    std::function<void()> each_age_look;
    std::function<void()> each_nss_rise;
    void NssRises() {
        nss_rose_at = now;
        nss_rose_masked = disabled > 0;
        if (each_nss_rise) {
            each_nss_rise();
        }
    }
    SPI_CallbackFxn callback = nullptr;
    SPI_Transaction* frame = nullptr;  // On the bus.
    std::function<void()> after_busy_read;  // Interrupts that come just after the next read of the BUSY pin.
    std::function<void()> before_disable;   // Interrupts that come just before the next HwiP_disable().
};
Board board;
constexpr uint32_t kUsTicks = LR2021PacketEnd::kTicksPerUs;
constexpr uint32_t kLineLowAfter = 41 * kUsTicks;  // The longest clear measured on the bench took 40.4 us.

void StartClear() {
    if (board.sync_line && !board.clearing) {
        board.clearing = true;
        board.clear_started_at = board.now;
    }
}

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
    if (board.sync_frames) {
        if (transaction->rxBuf != nullptr) {
            memset(transaction->rxBuf, 0x04, transaction->count);  // Stat "processed".
        }
        transaction->status = SPI_TRANSFER_COMPLETED;
        board.callback(nullptr, transaction);
        return true;
    }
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
        const bool level = board.busy && !board.sync_frames;
        RunOnce(board.after_busy_read);
        return level;
    }
    return index == kIrq && board.irq_line;
}
void GPIO_write(uint_least8_t index, unsigned value) {
    if (index != kNss) {
        return;
    }
    if (board.frame) {
        ADD_FAILURE() << "NSS moves during a frame";
    }
    if (!value && !board.nss) {
        ADD_FAILURE() << "no NSS edge before a frame";
    }
    if (value && !board.nss) {
        board.busy = true;  // The chip processes the frame.
        board.NssRises();
    }
    board.nss = value;
}
void GPIO_enableInt(uint_least8_t) {}
void GPIO_disableInt(uint_least8_t) {}
void GPIO_clearInt(uint_least8_t) {}
int GPIO_setConfig(uint_least8_t, uint32_t) { return 0; }
int GPIO_resetConfig(uint_least8_t) { return 0; }

uintptr_t HwiP_disable() {
    if (board.disabled == 0) {
        RunOnce(board.before_disable);
    }
    board.disabled++;
    return 0;
}
void HwiP_restore(uintptr_t) { board.disabled--; }

// MLAT hardware.

namespace mlat_capture {
uint32_t Counter() { return board.now; }
bool PinHigh() {
    if (board.clearing && board.now - board.clear_started_at >= kLineLowAfter) {
        board.clearing = false;
        board.sync_line = false;
    }
    return board.sync_line;
}
uint32_t NewestCaptureAge() {
    if (board.each_age_look) {
        board.each_age_look();
    }
    if (board.sync_frames) {
        board.now += kUsTicks;
    }
    return (board.now - board.newest_edge) & kCounterMask;
}
}  // namespace mlat_capture

namespace mlat_clear_dma {
void Arm() {
    board.clear_armed = true;
    StartClear();
}
bool Disarm() {
    board.clear_armed = false;
    return true;
}
bool Armed() { return board.clear_armed; }
bool ClearPending() {
    if (board.clear_armed || !mlat_capture::PinHigh()) {
        return false;
    }
    uintptr_t key = HwiP_disable();
    board.pending_clears++;
    StartClear();
    board.busy = true;
    HwiP_restore(key);
    return true;
}
}  // namespace mlat_clear_dma

namespace mlat_sweep_timer {
void Fire(uint32_t ticks) { board.timer_ticks = ticks; }
}  // namespace mlat_sweep_timer

class LR2021TestAccessor {
   public:
    explicit LR2021TestAccessor(LR2021& lr) : lr_(lr) {}
    void Open() { lr_.spi_handle_ = SPI_open(0, &lr_.spi_params_); }
    LR2021DrainState state() const { return lr_.drain_state_; }
    uint32_t UnseenTicks() const { return lr_.UnseenPacketTicks(); }

   private:
    LR2021& lr_;
};

namespace {

using State = LR2021DrainState;
using Result = LR2021::DrainResult;
using Bytes = std::vector<uint8_t>;

constexpr uint16_t kPacketLen = LR2021::kOokFifoPacketLenBytes;

#ifdef CAN_STEP_INSTRUCTIONS
// Interrupts at any point of the code, not only at its calls: the CPU traps after every instruction.
class InstructionStepper {
   public:
    // Runs `code`. `interrupts` come after its n-th instruction, or the first one after it at which interrupts are on and
    // `possible`. False: the code ended before.
    static bool Run(int n, std::function<void()> interrupts, std::function<bool()> possible,
                    const std::function<void()>& code) {
        countdown_ = n;
        interrupts_ = std::move(interrupts);
        possible_ = std::move(possible);
        struct sigaction action = {}, old_action;
        action.sa_handler = OnInstruction;
        sigaction(SIGTRAP, &action, &old_action);
        __asm__ volatile("pushfq; orq $0x100, (%%rsp); popfq" ::: "cc", "memory");  // Trap flag on.
        code();
        __asm__ volatile("pushfq; andq $~0x100, (%%rsp); popfq" ::: "cc", "memory");
        sigaction(SIGTRAP, &old_action, nullptr);
        return !interrupts_;
    }

   private:
    static void OnInstruction(int) {
        if (countdown_ > 0) {
            countdown_--;
        }
        if (countdown_ == 0 && interrupts_ && board.disabled == 0 && possible_()) {
            RunOnce(interrupts_);
        }
    }
    static inline int countdown_ = 0;
    static inline std::function<void()> interrupts_;
    static inline std::function<bool()> possible_;
};
#endif

// Stat words of a chip in RX: the last command was a read and its data follows, or it was processed.
constexpr uint8_t kStatData[] = {0x06, 0x04};
constexpr uint8_t kStatOk[] = {0x04, 0x04};

class LR2021Drain : public testing::Test {
   protected:
    LR2021Drain() : lr({0, kNss, kBusy, kEnable, kSclk, kPico, kIrq}), acc(lr) {
        board = Board();
        Restart();
    }

    void Restart() {
        lr.CancelAsync();
        lr.fifo_overflow_pending = false;
        lr.fifo_overflow_count = 0;
        board = Board();
        acc.Open();
    }

    // Ends the frame on the bus with the chip's bytes (zeros after them), as the SPI interrupt does.
    void EndFrame(const uint8_t (&stat)[2], const Bytes& data = {}) {
        SPI_Transaction* frame = nullptr;
        TakeFrame(stat, data, frame);
        board.callback(nullptr, frame);
    }

    void TakeFrame(const uint8_t (&stat)[2], const Bytes& data, SPI_Transaction*& frame) {
        frame = std::exchange(board.frame, nullptr);
        ASSERT_NE(frame, nullptr);
        ASSERT_LE(2 + data.size(), frame->count);
        uint8_t* rx = static_cast<uint8_t*>(frame->rxBuf);
        memset(rx, 0, frame->count);
        memcpy(rx, stat, 2);
        memcpy(rx + 2, data.data(), data.size());
        frame->status = SPI_TRANSFER_COMPLETED;
    }

    void BusyFalls(bool interrupt = true) {
        board.busy = false;
        if (interrupt) {
            lr.HandleBusyFall();
        }
    }

    static constexpr uint32_t kUs = LR2021PacketEnd::kTicksPerUs;
    static constexpr uint32_t kQuietToTicks = LR2021PacketEnd::kQuietToTicks;
    static constexpr uint32_t kMaxUnseenTicks = LR2021PacketEnd::kMaxUnseenTicks;

    // A sync edge came this long ago; latched: the bus was in use, so the line is still high.
    void SyncEdge(uint32_t us_ago, bool latched = false) {
        board.newest_edge = board.now - us_ago * kUs;
        board.sync_line = latched;
        board.clearing = false;
    }
    void TimerFires() {
        ASSERT_NE(board.timer_ticks, 0u);
        const bool nss_was_low = !board.nss;
        board.now += std::exchange(board.timer_ticks, 0);
        lr.TimedLevelRequestDue();
        board.busy = board.busy || (nss_was_low && board.nss);
    }

    // The interrupt chain up to the end of its FIFO read: its GetAndClearFifoIrqFlags request comes next.
    void ChainToFlagsRequest() {
        lr.SetMlatSweepEnabled(true);
        board.irq_line = true;
        lr.HandleIrqLine();
        ASSERT_EQ(acc.state(), State::kChainFifoRead);
        EndFrame(kStatOk);
        ASSERT_EQ(acc.state(), State::kChainClearFifoWait);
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

#ifdef CAN_STEP_INSTRUCTIONS
TEST_F(LR2021Drain, PacketsAreNotTakenForALevelAtAnyInstruction) {
    const Bytes packet = Packet();
    int n = 0;
    bool interrupted;
    do {
        SweepToLevelAnswer(kPacketLen);
        const auto interrupts = [&] {
            BusyFalls();
            EndFrame(kStatOk, packet);
        };
        Result result = Result::kIdle;
        interrupted = InstructionStepper::Run(
            ++n, interrupts, [] { return true; }, [&] { result = lr.ServiceRxDrain(); });
        if (!interrupted) {
            interrupts();
        }
        if (result == Result::kInProgress) {
            result = lr.ServiceRxDrain();
        }
        ASSERT_EQ(result, Result::kDataReady) << "interrupts after instruction " << n;
        ExpectOnePacketRead();
        Restart();
    } while (interrupted);
    EXPECT_GT(n, 20);
}

// BUSY falls while the SPI interrupt still runs that has raised NSS after the level request, and the BUSY interrupt posts
// the level answer's frame: that frame must not count as ended.
TEST_F(LR2021Drain, NextFrameDoesNotEndWithTheOneBefore) {
    int n = 0;
    bool interrupted;
    do {
        lr.SetMlatSweepEnabled(true);
        ASSERT_TRUE(lr.StartRxDrain());
        ASSERT_EQ(lr.ServiceRxDrain(), Result::kInProgress);
        SPI_Transaction* frame = nullptr;
        TakeFrame(kStatOk, {}, frame);
        interrupted = InstructionStepper::Run(
            ++n, [&] { BusyFalls(); }, [] { return board.nss; }, [&] { board.callback(nullptr, frame); });
        if (!interrupted) {
            BusyFalls();
        }
        ASSERT_EQ(acc.state(), State::kLevelRsp);
        ASSERT_EQ(lr.ServiceRxDrain(), Result::kInProgress) << "BUSY falls after instruction " << n;
        board.irq_line = true;
        lr.HandleIrqLine();  // Must leave the bus to the frame.
        ASSERT_EQ(acc.state(), State::kLevelRsp) << "BUSY falls after instruction " << n;
        Restart();
    } while (interrupted);
    EXPECT_GT(n, 20);
}

// The LR_IRQ interrupt comes while the SPI interrupt of a frame runs: the chain takes the bus only once NSS is up.
TEST_F(LR2021Drain, ChainWaitsForTheEndOfTheFrame) {
    int n = 0;
    bool interrupted;
    do {
        ASSERT_TRUE(lr.StartRxDrain());
        ASSERT_EQ(lr.ServiceRxDrain(), Result::kInProgress);
        SPI_Transaction* frame = nullptr;
        TakeFrame(kStatOk, {}, frame);
        const auto lr_irq = [&] {
            board.irq_line = true;
            lr.HandleIrqLine();
        };
        interrupted = InstructionStepper::Run(
            ++n, lr_irq, [] { return true; }, [&] { board.callback(nullptr, frame); });
        if (!interrupted) {
            lr_irq();
        }
        ASSERT_EQ(acc.state(), State::kChainFifoWait) << "LR_IRQ after instruction " << n;
        EXPECT_EQ(board.frame, nullptr);
        BusyFalls();
        EXPECT_EQ(acc.state(), State::kChainFifoRead);
        ASSERT_FALSE(HasFailure()) << "LR_IRQ after instruction " << n;
        Restart();
    } while (interrupted);
    EXPECT_GT(n, 20);
}
#endif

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

// The LR2021 starts to work on a frame when NSS rises: after a slow request that waits while a packet is about to end.
TEST_F(LR2021Drain, SlowRequestsDoNotEndWithAPacket) {
    for (uint32_t edge_us_ago : {0u, 69u, 70u, 100u, 117u, 118u, 300u}) {
        const auto end_frame = [&](State during, State after, const uint8_t(&stat)[2], const Bytes& data) {
            const bool slow = during == State::kLevelCmd || during == State::kClearFifoCmd ||
                              during == State::kIrqCmd || during == State::kChainClearFifo ||
                              during == State::kChainIrqCmd;
            const bool held = slow && edge_us_ago >= 70 && edge_us_ago < 118;
            ASSERT_EQ(acc.state(), during) << edge_us_ago;
            SyncEdge(edge_us_ago);
            EndFrame(stat, data);
            if (held) {
                EXPECT_EQ(acc.state(), during) << edge_us_ago;
                EXPECT_FALSE(board.nss);
                EXPECT_EQ(board.timer_ticks, kQuietToTicks - edge_us_ago * kUs);
                EXPECT_EQ(lr.ServiceRxDrain(), Result::kInProgress);  // The main loop leaves it alone,
                lr.HandleIrqLine();                                   // and so does another LR_IRQ edge.
                EXPECT_EQ(acc.state(), during);
                TimerFires();
            }
            EXPECT_TRUE(board.nss);
            if (slow) {
                EXPECT_TRUE(board.nss_rose_masked);  // An interrupt could delay NSS into the packet's end.
            }
            EXPECT_EQ(acc.state(), after) << edge_us_ago;
        };
        lr.SetMlatSweepEnabled(true);
        board.irq_line = true;
        lr.HandleIrqLine();
        end_frame(State::kChainFifoRead, State::kChainClearFifoWait, kStatOk, {});
        BusyFalls();
        end_frame(State::kChainClearFifo, State::kChainClearFifoRspWait, kStatOk, {});
        BusyFalls();
        end_frame(State::kChainClearFifoRsp, State::kChainIrqCmdWait, kStatData, {0, 0});
        BusyFalls();
        end_frame(State::kChainIrqCmd, State::kChainIrqRspWait, kStatOk, {});
        BusyFalls();
        board.irq_line = false;
        end_frame(State::kChainIrqRsp, State::kIdle, kStatData, {0, 0, 0, 0});
        lr.ReleaseSlot();
        Restart();

        lr.SetMlatSweepEnabled(true);
        ASSERT_TRUE(lr.StartRxDrain());
        ASSERT_EQ(lr.ServiceRxDrain(), Result::kInProgress);
        end_frame(State::kLevelCmd, State::kLevelRspWait, kStatOk, {});
        BusyFalls();
        end_frame(State::kLevelRsp, State::kLevelRsp, kStatData, Level(kPacketLen));
        BusyFalls();
        end_frame(State::kFifoRead, State::kFifoRead, kStatOk, Packet());
        EXPECT_EQ(lr.ServiceRxDrain(), Result::kDataReady);
        ExpectOnePacketRead();
        Restart();

        // The loop drain's own clear tail: an empty FIFO and LR_IRQ still high.
        SweepToLevelAnswer(0);
        board.irq_line = true;
        BusyFalls();
        ASSERT_EQ(lr.ServiceRxDrain(), Result::kInProgress);
        end_frame(State::kClearFifoCmd, State::kClearFifoCmd, kStatOk, {});
        BusyFalls(false);
        ASSERT_EQ(lr.ServiceRxDrain(), Result::kInProgress);
        end_frame(State::kClearFifoRsp, State::kClearFifoRsp, kStatData, {0, 0});
        BusyFalls(false);
        ASSERT_EQ(lr.ServiceRxDrain(), Result::kInProgress);
        end_frame(State::kIrqCmd, State::kIrqCmd, kStatOk, {});
        Restart();
    }
}

// Without the capture timer nothing is known about packets: requests end at once.
TEST_F(LR2021Drain, SlowRequestsEndAtOnceWithoutSyncEdges) {
    ASSERT_TRUE(lr.StartRxDrain());
    ASSERT_EQ(lr.ServiceRxDrain(), Result::kInProgress);
    SyncEdge(100);
    EndFrame(kStatOk);
    EXPECT_TRUE(board.nss);
}

TEST_F(LR2021Drain, HeldRequestEndsWhenTheSweepIsTurnedOffOrCancelled) {
    for (bool cancel : {false, true}) {
        lr.SetMlatSweepEnabled(true);
        ASSERT_TRUE(lr.StartRxDrain());
        ASSERT_EQ(lr.ServiceRxDrain(), Result::kInProgress);
        SyncEdge(100);
        EndFrame(kStatOk);
        ASSERT_FALSE(board.nss);
        if (cancel) {
            lr.CancelAsync();
            EXPECT_EQ(acc.state(), State::kIdle);
        } else {
            lr.SetMlatSweepEnabled(false);
        }
        EXPECT_TRUE(board.nss);
        board.timer_ticks = 0;
        lr.TimedLevelRequestDue();  // A late shot does nothing.
        if (cancel) {
            EXPECT_EQ(acc.state(), State::kIdle);
            ASSERT_TRUE(lr.StartRxDrain());
            board.busy = false;
            board.irq_line = true;
            lr.HandleIrqLine();  // No frame is on the bus any more: the chain may take over.
            EXPECT_EQ(acc.state(), State::kChainFifoRead);
        }
        Restart();
    }
}

// The line latched since a packet that is over: another one may have started unseen during the chain's FIFO read.
TEST_F(LR2021Drain, SlowRequestWaitsForAnUnseenPacket) {
    for (bool newer_edge : {false, true}) {
        ChainToFlagsRequest();
        SyncEdge(200, true);
        BusyFalls();
        ASSERT_EQ(acc.state(), State::kChainClearFifoWait);
        EXPECT_TRUE(board.clearing);
        EXPECT_EQ(board.timer_ticks, kMaxUnseenTicks);
        EXPECT_EQ(lr.ServiceRxDrain(), Result::kInProgress);
        EXPECT_EQ(lr.irq_thread_assist_posts, 0u);
        board.now += std::exchange(board.timer_ticks, 0);
        if (newer_edge) {
            SyncEdge(40);
        }
        lr.TimedLevelRequestDue();
        EXPECT_EQ(acc.state(), State::kChainClearFifo);
        lr.ReleaseSlot();
        Restart();
    }
}

// Whatever happens to the timer's shot, the loop drain goes on.
TEST_F(LR2021Drain, LostTimerShotDoesNotStopTheLoopDrain) {
    SweepToLevelAnswer(0);
    board.irq_line = true;
    SyncEdge(0);
    BusyFalls();
    SyncEdge(200, true);
    EXPECT_EQ(lr.ServiceRxDrain(), Result::kInProgress);
    ASSERT_EQ(acc.state(), State::kClearFifoWait);
    ASSERT_NE(board.timer_ticks, 0u);
    board.timer_ticks = 0;  // Lost.
    EXPECT_EQ(lr.ServiceRxDrain(), Result::kInProgress);
    EXPECT_EQ(acc.state(), State::kClearFifoWait);
    time_since_boot_us += 12000;
    board.now += 12000 * kUs;
    EXPECT_EQ(lr.ServiceRxDrain(), Result::kInProgress);
    EXPECT_EQ(acc.state(), State::kClearFifoCmd);
}

// A command from the console waits in place.
TEST_F(LR2021Drain, SynchronousCommandDoesNotEndWithAPacket) {
    for (bool sync_edges : {false, true}) {
        lr.SetMlatSweepEnabled(sync_edges);
        board.sync_frames = true;
        SyncEdge(85);
        LR2021::FifoLevelRsp level;
        EXPECT_TRUE(lr.GetRxFifoLevel(&level));
        const uint32_t age = board.nss_rose_at - board.newest_edge;  // Of its second frame, the answer.
        EXPECT_EQ(age >= kQuietToTicks, sync_edges);
        EXPECT_LT(age, 200 * kUs);
        Restart();
    }
}

// GetAndClearIrq clears the sync line, too. If the packet that had latched it was over, another one may have started
// unseen: the next drain's level request waits for that one's end.
TEST_F(LR2021Drain, LevelRequestWaitsForAPacketHiddenByGetAndClearIrq) {
    for (bool chain : {true, false}) {
        if (chain) {
            ChainToFlagsRequest();
            BusyFalls();
        } else {
            SweepToLevelAnswer(0);
            board.irq_line = true;
            BusyFalls();
            ASSERT_EQ(lr.ServiceRxDrain(), Result::kInProgress);
        }
        const auto next = [&] {
            BusyFalls(chain);
            if (!chain) {
                EXPECT_EQ(lr.ServiceRxDrain(), Result::kInProgress);
            }
        };
        ASSERT_EQ(acc.state(), chain ? State::kChainClearFifo : State::kClearFifoCmd);
        EndFrame(kStatOk);
        next();
        EndFrame(kStatData, {0, 0});
        next();
        ASSERT_EQ(acc.state(), chain ? State::kChainIrqCmd : State::kIrqCmd);
        SyncEdge(130);
        EndFrame(kStatOk);
        next();
        board.irq_line = false;
        EndFrame(kStatData, {0, 0, 0, 0});
        if (!chain) {
            BusyFalls(false);
            lr.ServiceRxDrain();
            lr.FinishRxDrain();
        }
        ASSERT_EQ(acc.state(), State::kIdle);

        board.busy = false;
        board.now += 20 * kUs;
        ASSERT_TRUE(lr.StartRxDrain());
        EXPECT_EQ(lr.ServiceRxDrain(), Result::kInProgress);
        EXPECT_EQ(acc.state(), State::kLevelCmdWait);
        EXPECT_EQ(board.timer_ticks, kQuietToTicks - 20 * kUs);
        TimerFires();
        EXPECT_EQ(acc.state(), State::kLevelCmd);
        if (chain) {
            lr.ReleaseSlot();
        }
        Restart();
    }
}

// A command from the console waits for the drain. It does not push out a level request that waits for an unseen packet,
// and it waits for that packet's end itself.
TEST_F(LR2021Drain, SynchronousCommandLeavesAWaitingLevelRequestAlone) {
    lr.SetMlatSweepEnabled(true);
    SyncEdge(200, true);
    ASSERT_TRUE(lr.StartRxDrain());
    EXPECT_EQ(lr.ServiceRxDrain(), Result::kInProgress);
    BusyFalls();
    ASSERT_EQ(acc.state(), State::kLevelCmdWait);
    ASSERT_GT(acc.UnseenTicks(), 0u);
    int waits = 0;
    const uint32_t held = lr.mlat_held_requests;
    board.after_busy_read = nullptr;
    board.before_disable = nullptr;
    board.each_age_look = [&] {
        if (acc.state() == State::kLevelCmdWait && ++waits == 20) {
            EXPECT_NE(board.timer_ticks, 0u);
            EXPECT_EQ(lr.mlat_held_requests, held);  // Not pushed out and held again.
            lr.CancelAsync();  // Enough seen: 20 looks later the request still waits.
        }
    };
    board.sync_frames = true;
    LR2021::FifoLevelRsp level;
    EXPECT_TRUE(lr.GetRxFifoLevel(&level));
    EXPECT_GE(waits, 20);
}

// However a slow request got on the bus: it does not end where a packet that started unseen may end.
TEST_F(LR2021Drain, SlowRequestDoesNotEndWithAnUnseenPacket) {
    for (bool console : {false, true}) {
        for (uint32_t edge_us : {130u, 200u, 900u}) {  // How long the line has been latched when its clear starts.
            for (uint32_t us : {0u, 1u, 40u, 80u, 120u, 162u, 163u, 300u}) {  // From there until the request ends.
                lr.SetMlatSweepEnabled(true);
                if (!console) {
                    ASSERT_TRUE(lr.StartRxDrain());
                    ASSERT_EQ(lr.ServiceRxDrain(), Result::kInProgress);
                    ASSERT_EQ(acc.state(), State::kLevelCmd);
                }
                SyncEdge(edge_us, true);
                lr.ArmMlatClear();
                // An unseen packet starts after the latched one is over and before the line is low.
                const uint32_t earliest = board.newest_edge + LR2021PacketEnd::kNextEdgeTicks;
                const uint32_t latest = board.now + kLineLowAfter;
                board.now += us * kUs;
                uint32_t ended = 0;
                board.each_nss_rise = [&] { ended = ended == 0 ? board.now : ended; };
                if (console) {
                    board.sync_frames = true;
                    LR2021::FifoLevelRsp level;
                    EXPECT_TRUE(lr.GetRxFifoLevel(&level));
                } else {
                    EndFrame(kStatOk);
                    if (!board.nss) {
                        TimerFires();
                    }
                }
                ASSERT_NE(ended, 0u);
                EXPECT_TRUE(ended < earliest + 85 * kUs || ended > latest + 117 * kUs)
                    << console << " " << edge_us << " " << us;
                Restart();
            }
        }
    }
}

// An LR_IRQ edge that came during a frame waits for that frame's end. Cancelling the frame does not start the chain's
// FIFO read: it would run into the receiver's next setup.
TEST_F(LR2021Drain, CancelLeavesNoFrameOnTheBus) {
    for (bool held : {false, true}) {
        lr.SetMlatSweepEnabled(held);
        ASSERT_TRUE(lr.StartRxDrain());
        ASSERT_EQ(lr.ServiceRxDrain(), Result::kInProgress);
        ASSERT_EQ(acc.state(), State::kLevelCmd);
        board.irq_line = true;
        const uint32_t skipped = lr.irq_drain_skip_busy;
        lr.HandleIrqLine();
        ASSERT_EQ(lr.irq_drain_skip_busy, skipped + 1);
        if (held) {
            SyncEdge(100);
            EndFrame(kStatOk);
            ASSERT_FALSE(board.nss);
            // Once nothing is left to cancel, the timer's shot comes.
            board.before_disable = [&] {
                board.before_disable = [&] {
                    board.now += std::exchange(board.timer_ticks, 0);
                    lr.TimedLevelRequestDue();
                };
            };
        } else {
            // Once the frame is cancelled, the next LR_IRQ edge comes.
            board.before_disable = [&] { board.before_disable = [&] { lr.HandleIrqLine(); }; };
        }
        lr.CancelAsync();
        EXPECT_EQ(lr.irq_drain_count, 0u);
        EXPECT_EQ(board.frame, nullptr);
        EXPECT_TRUE(board.nss);
        EXPECT_EQ(acc.state(), State::kIdle);
        Restart();
    }
}

// The sync line is low only some time after its clear has started. A packet that starts in between is not seen, either.
TEST_F(LR2021Drain, SlowRequestWaitsForAPacketThatStartsDuringTheClear) {
    for (uint32_t old_edge_us : {84u, 105u, 121u, 200u}) {  // The packet before it is over when the line gets low.
        ChainToFlagsRequest();
        SyncEdge(old_edge_us, true);
        lr.ArmMlatClear();
        ASSERT_TRUE(board.clearing);
        const uint32_t cleared_at = board.now + kLineLowAfter;
        const uint32_t hidden_edge = cleared_at - 1;
        board.now = hidden_edge;
        ASSERT_TRUE(mlat_capture::PinHigh());
        board.now = cleared_at;
        ASSERT_FALSE(mlat_capture::PinHigh());
        BusyFalls();
        ASSERT_EQ(acc.state(), State::kChainClearFifoWait) << old_edge_us;
        TimerFires();
        ASSERT_EQ(acc.state(), State::kChainClearFifo);
        EndFrame(kStatOk);
        ASSERT_TRUE(board.nss);
        EXPECT_GT(board.nss_rose_at - hidden_edge, 117 * kUs) << old_edge_us;  // Last harmful end of a request.
        lr.ReleaseSlot();
        Restart();
    }
}

// A clear that the main loop starts hides packets like any other.
TEST_F(LR2021Drain, NextLevelRequestWaitsAfterAClearOfTheLoop) {
    SweepToLevelAnswer(kPacketLen);
    SyncEdge(200, true);
    BusyFalls(false);  // The interrupt was missed: the loop takes the answer.
    EXPECT_EQ(lr.ServiceRxDrain(), Result::kInProgress);
    ASSERT_EQ(board.pending_clears, 1);
    const uint32_t cleared_at = board.now + kLineLowAfter;
    board.now = cleared_at;
    BusyFalls(false);
    EXPECT_EQ(lr.ServiceRxDrain(), Result::kInProgress);
    ASSERT_EQ(acc.state(), State::kFifoRead);
    EndFrame(kStatOk, Packet());
    BusyFalls(false);
    ASSERT_EQ(lr.ServiceRxDrain(), Result::kDataReady);
    lr.FinishRxDrain();
    ASSERT_TRUE(lr.StartRxDrain());
    EXPECT_EQ(lr.ServiceRxDrain(), Result::kInProgress);
    ASSERT_EQ(acc.state(), State::kLevelCmdWait);
    TimerFires();
    ASSERT_EQ(acc.state(), State::kLevelCmd);
    EXPECT_GT(board.now - (cleared_at - 1), 117 * kUs);
}

// The wait counts from the start of that clear: no interrupt comes between the two.
TEST_F(LR2021Drain, ClearOfTheLoopIsNotDelayedAfterItWasNoted) {
    SweepToLevelAnswer(kPacketLen);
    SyncEdge(200, true);
    BusyFalls(false);
    board.each_age_look = [] { board.before_disable = [] { board.now += 30 * kUs; }; };
    EXPECT_EQ(lr.ServiceRxDrain(), Result::kInProgress);
    board.each_age_look = nullptr;
    board.before_disable = nullptr;
    ASSERT_EQ(board.pending_clears, 1);
    const uint32_t cleared_at = board.clear_started_at + kLineLowAfter;
    EXPECT_GT(board.now + acc.UnseenTicks() - (cleared_at - 1), 117 * kUs);
}

// The same for the uDMA clear, which starts when it is armed.
TEST_F(LR2021Drain, UdmaClearIsNotDelayedAfterItWasNoted) {
    lr.SetMlatSweepEnabled(true);
    SyncEdge(200, true);
    board.each_age_look = [] { board.before_disable = [] { board.now += 30 * kUs; }; };
    lr.ArmMlatClear();
    board.each_age_look = nullptr;
    board.before_disable = nullptr;
    ASSERT_TRUE(board.clearing);
    const uint32_t cleared_at = board.clear_started_at + kLineLowAfter;
    EXPECT_GT(board.now + acc.UnseenTicks() - (cleared_at - 1), 117 * kUs);
}

// The chain's second slow request waits like its first one.
TEST_F(LR2021Drain, GetAndClearIrqOfTheChainWaitsForAnUnseenPacket) {
    ChainToFlagsRequest();
    BusyFalls();
    EndFrame(kStatOk);
    BusyFalls();
    EndFrame(kStatData, {0, 0});
    ASSERT_EQ(acc.state(), State::kChainIrqCmdWait);
    SyncEdge(200, true);
    BusyFalls();
    EXPECT_EQ(acc.state(), State::kChainIrqCmdWait);
    EXPECT_EQ(board.timer_ticks, kMaxUnseenTicks);
    TimerFires();
    EXPECT_EQ(acc.state(), State::kChainIrqCmd);
    lr.ReleaseSlot();
}

// The line may be latched again after every wait. The chain goes on after a few of them.
TEST_F(LR2021Drain, SlowRequestDoesNotWaitForever) {
    ChainToFlagsRequest();
    SyncEdge(200, true);
    const uint32_t start = board.now;
    BusyFalls();
    int waits = 0;
    while (acc.state() == State::kChainClearFifoWait && waits < 50) {
        waits++;
        board.now += std::exchange(board.timer_ticks, 0);
        SyncEdge(200, true);
        lr.TimedLevelRequestDue();
    }
    EXPECT_EQ(acc.state(), State::kChainClearFifo);
    EXPECT_LE(waits, 4);
    EXPECT_LE(board.now - start, 4 * kMaxUnseenTicks);
    lr.ReleaseSlot();
}

// The timer's interrupt can be an older shot's, pending when the hold set a new one.
TEST_F(LR2021Drain, EarlyTimerInterruptDoesNotEndAHold) {
    ChainToFlagsRequest();
    BusyFalls();
    SyncEdge(100);
    EndFrame(kStatOk);
    ASSERT_FALSE(board.nss);
    board.now += 5 * kUs;
    board.timer_ticks = 0;
    lr.TimedLevelRequestDue();
    EXPECT_FALSE(board.nss);
    EXPECT_EQ(board.timer_ticks, 13 * kUs);
    TimerFires();
    EXPECT_TRUE(board.nss);
    EXPECT_EQ(acc.state(), State::kChainClearFifoRspWait);
    lr.ReleaseSlot();
}

// A newer packet's edge is 65 us old when the timer looks: NSS may still rise, but not after another interrupt.
TEST_F(LR2021Drain, NoInterruptComesBetweenTheTimersCheckAndNss) {
    ChainToFlagsRequest();
    BusyFalls();
    SyncEdge(100);
    EndFrame(kStatOk);
    ASSERT_FALSE(board.nss);
    board.now += std::exchange(board.timer_ticks, 0);
    SyncEdge(65);
    board.each_age_look = [] { board.before_disable = [] { board.now += 10 * kUs; }; };
    lr.TimedLevelRequestDue();
    board.each_age_look = nullptr;
    board.before_disable = nullptr;
    EXPECT_TRUE(board.nss);
    EXPECT_TRUE(board.nss_rose_masked);
    EXPECT_LT(board.nss_rose_at - board.newest_edge, LR2021PacketEnd::kQuietFromTicks);
    lr.ReleaseSlot();
}

// The loop drain's request was held and the timer's shot lost: after the timeout nothing of the frame is left.
TEST_F(LR2021Drain, DrainTimeoutForgetsAHeldRequest) {
    lr.SetMlatSweepEnabled(true);
    ASSERT_TRUE(lr.StartRxDrain());
    ASSERT_EQ(lr.ServiceRxDrain(), Result::kInProgress);
    SyncEdge(100);
    EndFrame(kStatOk);
    ASSERT_FALSE(board.nss);
    board.timer_ticks = 0;  // Lost.
    time_since_boot_us += 101000;
    board.now += 101000 * kUs;
    ASSERT_EQ(lr.ServiceRxDrain(), Result::kError);
    EXPECT_TRUE(board.nss);
    lr.FinishRxDrain();
    BusyFalls(false);
    ASSERT_TRUE(lr.StartRxDrain());
    board.irq_line = true;
    lr.HandleIrqLine();  // No frame is on the bus any more: the chain may take over.
    ASSERT_EQ(acc.state(), State::kChainFifoRead);
    ASSERT_NE(board.frame, nullptr);
    lr.TimedLevelRequestDue();
    EXPECT_FALSE(board.nss) << "NSS rose inside a frame";
}

// The timer's shot was lost and the chain ran into its timeout: the hold is forgotten with it.
TEST_F(LR2021Drain, ChainTimeoutForgetsAHeldRequest) {
    ChainToFlagsRequest();
    BusyFalls();
    SyncEdge(100);
    EndFrame(kStatOk);
    ASSERT_FALSE(board.nss);
    board.timer_ticks = 0;  // Lost.
    time_since_boot_us += 12000;
    board.now += 12000 * kUs;
    lr.ServiceRxDrain();
    ASSERT_EQ(acc.state(), State::kIdle);
    EXPECT_TRUE(board.nss);
    lr.ReleaseSlot();

    BusyFalls(false);
    ASSERT_TRUE(lr.StartRxDrain());
    EXPECT_EQ(lr.ServiceRxDrain(), Result::kInProgress);
    ASSERT_NE(board.frame, nullptr);
    lr.TimedLevelRequestDue();
    EXPECT_FALSE(board.nss) << "NSS rose inside a frame";
}

// MLAT is turned off while the chain waits: the timer is gone, the main loop goes on at once.
TEST_F(LR2021Drain, SweepTurnedOffDuringAWait) {
    ChainToFlagsRequest();
    SyncEdge(200, true);
    BusyFalls();
    ASSERT_EQ(acc.state(), State::kChainClearFifoWait);
    board.timer_ticks = 0;
    lr.SetMlatSweepEnabled(false);
    EXPECT_EQ(lr.ServiceRxDrain(), Result::kInProgress);
    EXPECT_EQ(acc.state(), State::kChainClearFifo);
    lr.ReleaseSlot();
}
