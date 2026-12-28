// Async (DMA/callback-driven) RX drain for the LR2021 -- thread-paced loop drain.
//
// Replaces the blocking steady-state poll sequence with a state machine whose long SPI clocking
// happens via uDMA in the background:
//
//   - Thread level (ServiceRxDrain, called once per main-loop iteration) does all BUSY waiting,
//     protocol parsing, and state advancement for the LOOP drain. While a frame's DMA is in flight or
//     the chip is processing a command (BUSY high), the main loop is free to run the UAT re-arm,
//     decoders, and comms instead of spinning.
//   - SWI level (SPICallback) does the minimum: raise NSS to end the frame (so the LR2021's BUSY
//     pulse overlaps main-loop time) and set the completion flags. NoRTOS SWIs are non-preemptive,
//     and the UAT RF SWI must issue CMD_PROP_SET_LEN within ~15 us of sync detect (see
//     sub_ghz_radio.cpp) -- nothing heavier may run in the SWI band.
//
// The loop drain is an UNCONDITIONAL level-read sweep, started every ADSBee::kLR2021SweepIntervalUs:
// GetRxFifoLevel -> ReadRxFifo -> (only when the LR_IRQ line reads high) GetAndClearFifoIrqFlags +
// GetAndClearIrq. It deliberately does not gate on the
// kIrqRxFifo flag: with the FIFO high threshold at kIrqDrainThresholdBytes (11 packets), sub-threshold
// packets would otherwise never be read. The clear tail keeps the latched IRQ line (and its edge
// generation for the IRQ-paced chain, lr2021_irq_drain.cpp) healthy whenever it is seen high.
//
// Torn-packet guard: every FIFO read pops a multiple of kOokFifoPacketLenBytes so the FIFO front
// stays packet-aligned, without exception (256 % 14 != 0, so a "full flush" would itself misalign
// the stream). When a tear must be assumed (FIFO read back full, or any of the Full/Overflow/
// Underflow sub-flags observed in a drain tail), or packets are found shifted (lr2021_fifo_align.hh),
// fifo_overflow_pending schedules the thread-level ClearRxFifo flush in ADSBee::UpdateLR2021 -- the
// one true realignment mechanism.
//
// Concurrency: the IRQ-paced chain (lr2021_irq_drain.cpp) may STEAL a parked loop drain from a GPIO
// HWI whenever no DMA is in flight and the drain is not in a terminal state (LR2021ChainStealCheck). Every
// thread-side drain_state_ transition is therefore HwiP_disable-guarded and re-checks the snapshotted state; a
// stolen drain is restarted fresh by the next UpdateLR2021() pass. A FIFO read the stolen drain had completed is
// kept in async_rx_buf_ (kept_read_pending()) for the main loop to parse first.
//
// The loop drain's wait for the main loop must not hold up the FIFO while LR_IRQ is latched (no new edge can start
// a chain then). SPICallback hands the clear tail to the chain when a ReadRxFifo frame ends with the line high
// (HandLoopTailToChain), and retries an edge the chain had to skip (RetrySkippedEdge).

#include <ti/drivers/dpl/HwiP.h>

#include "cycle_counter.hh"
#include "hal.hh"
#include "lr2021.hh"
#include "mlat/mlat_capture.hh"
#include "mlat/mlat_clear_dma.hh"
#include "mlat/mlat_pairing.hh"
#include "mlat/mlat_sweep_timer.hh"

void LR2021::SPICallback(SPI_Handle handle, SPI_Transaction* transaction) {
    (void)handle;
    // SWI context: keep tiny. No logging, no busy-waiting, no heavy parsing.
    LR2021* self = static_cast<LR2021*>(transaction->arg);
    if (self == nullptr) {
        return;
    }
    if (self->mlat_sweep_enabled_ && transaction == &self->async_txn_ &&
        transaction->status == SPI_TRANSFER_COMPLETED && self->SlowRequestInFlight()) {
        // No interrupt between the look at the newest packet and NSS: it could delay NSS into that packet's end.
        uintptr_t key = HwiP_disable();
        if (!self->HoldFrameEnd()) {
            self->CompleteFrame(transaction);
        }
        HwiP_restore(key);
        return;
    }
    self->CompleteFrame(transaction);
}

void LR2021::CompleteFrame(SPI_Transaction* transaction) {
    // SPI completion SWI, or the sweep timer's HWI for a held frame.
    LR2021* self = this;
    if (transaction == &self->async_txn_) {
        if (IsChainState(self->drain_state_)) {
            // IRQ-paced chain frame: completion handling (slot marking, next-frame arm/post, restart
            // decision) lives in lr2021_irq_drain.cpp. It raises NSS itself with arm-before-NSS
            // ordering.
            self->async_ok_ = (transaction->status == SPI_TRANSFER_COMPLETED);
            self->async_frames_ended_ = self->async_frames_posted_;
            self->HandleChainFrameComplete();
        } else {
            self->async_ok_ = (transaction->status == SPI_TRANSFER_COMPLETED);
            if (self->HandLoopTailToChain()) {
                return;
            }
            // Loop-drain frame: end the NSS frame immediately so the chip starts processing (BUSY
            // pulse) during main-loop time instead of waiting for the next ServiceRxDrain() call.
            bool answer_done = false;
            bool stamp_busy_wait = false;
            if (self->level_irq_paced_) {
                if (self->drain_state_ == DrainState::kLevelCmd && self->async_ok_) {
                    // The answer goes from the BUSY-fall interrupt, armed before NSS rises (BUSY rises after it).
                    // The clock is read after NSS: it takes microseconds, and they cost MLAT timestamps here.
                    self->drain_state_ = DrainState::kLevelRspWait;
                    stamp_busy_wait = true;
                    self->level_answer_on_busy_fall_ = true;
                    self->ArmBusyInterrupt();
                } else if (self->drain_state_ == DrainState::kLevelRsp && self->async_ok_) {
                    // The level is in, and BUSY pulses after the answer too: once it falls, the BUSY-fall interrupt
                    // posts the FIFO read, or hands the answer to the loop and arms the uDMA clear.
                    self->level_irq_paced_ = false;
                    self->level_answer_done_on_busy_fall_ = true;
                    self->ArmBusyInterrupt();
                    answer_done = true;
                }
            }
            if (self->mlat_sweep_enabled_ && self->drain_state_ == DrainState::kFifoRead && self->async_ok_ &&
                !self->IrqLineHigh()) {
                // The sweep ends with this frame: hand the bus to the uDMA clear once BUSY falls (armed before NSS
                // rises, as for the chain).
                self->mlat_arm_on_busy_fall_ = true;
                self->ArmBusyInterrupt();
            }
            // Once NSS is up BUSY can fall, and its interrupt posts the next frame: nothing written after that may count
            // for the next frame. NSS itself must not wait: a later BUSY pulse costs MLAT timestamps.
            const uint8_t ended = self->async_frames_posted_;
            if (!answer_done) {  // Otherwise it waits for the BUSY-fall interrupt (or the loop's backstop).
                self->async_done_ = true;  // After async_ok_: thread level reads async_done_ first.
            }
            self->SetNSS(true);
            if (stamp_busy_wait) {
                self->busy_wait_start_ms_ = get_time_since_boot_ms();
            }
            self->async_frames_ended_ = ended;
            if (!answer_done) {
                self->RetrySkippedEdge();
            }
        }
    } else {
        // Synchronous shim transfer (SPITransfer in lr2021_ll.cpp): the caller owns NSS framing at
        // thread level; only report completion.
        self->sync_status_ = transaction->status;
        self->sync_done_ = true;
    }
}

bool LR2021::PostAsyncFrame(const uint8_t* tx_buf, size_t len, uint8_t* rx_buf) {
    if (spi_handle_ == nullptr) {
        return false;
    }
    async_done_ = false;
    async_ok_ = false;
    async_txn_ = {
        .count = len,
        .txBuf = const_cast<uint8_t*>(tx_buf),  // nullptr clocks the driver's 0x00 default.
        .rxBuf = (rx_buf != nullptr) ? rx_buf : async_rx_buf_,
        .arg = this,
        .status = SPI_TRANSFER_QUEUED,
    };
    status_tracker_.OnFrame(FrameOpcode(tx_buf, len));  // Which command the next Stat word reports on.
    if (mlat_clear_dma::Armed()) {
        // Armed from the BUSY-fall interrupt: a clear may have run since the caller saw BUSY low.
        mlat_arm_on_busy_fall_ = false;
        mlat_clear_dma::Disarm();
        WaitNotBusyUs(kMlatClearBusyWaitUs);
    }
    if (mlat_sweep_enabled_) {
        mlat_nss_counter_ = mlat_capture::Counter();  // Pairing places the level read by its NSS edge.
    }
    SetNSS(false);
    async_frames_posted_ = async_frames_posted_ + 1;
    if (!SPI_transfer(spi_handle_, &async_txn_)) {
        async_frames_ended_ = async_frames_posted_;
        SetNSS(true);
        return false;
    }
    return true;
}

void LR2021::EnterBusyWait(DrainState state) {
    busy_wait_start_ms_ = get_time_since_boot_ms();
    drain_state_ = state;
}

LR2021::DrainResult LR2021::EnterDrainError(DrainState s, const char* reason) {
    // A chain steal since the caller's snapshot reuses async_ok_ for its own frame, which reads as a failed
    // loop frame. The drain is then the chain's: writing kError over its state would orphan its FIFO read.
    uintptr_t key = HwiP_disable();
    if (drain_state_ != s) {
        HwiP_restore(key);
        return DrainResult::kInProgress;
    }
    drain_error_str_ = reason;
    drain_state_ = DrainState::kError;
    HwiP_restore(key);
    return DrainResult::kError;
}

LR2021::DrainResult LR2021::AsyncStillInFlight() {
    // busy_wait_start_ms_ was stamped on entering the preceding wait state, so the deadline spans the
    // BUSY wait plus the DMA flight -- generous against a worst-case ~0.2 ms 258-byte frame.
    if (get_time_since_boot_ms() - busy_wait_start_ms_ <= kBusyTimeoutMs) {
        return DrainResult::kInProgress;
    }
    // Lost SPI completion: without this the drain returns kInProgress forever and the IRQ chain
    // refuses to steal (AsyncInFlight() stays true) -- a silent, permanent 1090 wedge. Publish the
    // terminal state BEFORE cancelling: SPI_transferCancel ends the frame via the callback,
    // and until a terminal (never-stolen) state is visible an LR_IRQ edge could steal what it sees as
    // a parked wait state. HwiP-guarded re-check first: a completion SWI (or a completion followed by
    // a chain steal) landing between the caller's async_done_ read and here must not be clobbered
    // with kError.
    uintptr_t key = HwiP_disable();
    if (async_done_ || IsChainState(drain_state_)) {
        HwiP_restore(key);
        return DrainResult::kInProgress;  // Raced: completion (and possibly a steal) arrived.
    }
    drain_dma_timeouts = drain_dma_timeouts + 1;
    drain_error_str_ = "DMA completion timeout";
    DropHeldFrameEnd();
    drain_state_ = DrainState::kError;
    HwiP_restore(key);
    if (spi_handle_ != nullptr) {
        SPI_transferCancel(spi_handle_);
    }
    SetNSS(true);
    return DrainResult::kError;
}

bool LR2021::IrqLineHigh() { return GPIO_read(config_.gpio_irq) != 0; }

bool LR2021::StartRxDrain() {
    if (spi_handle_ == nullptr || abort_requested_) {
        return false;
    }
    uintptr_t key = HwiP_disable();
    if (drain_state_ != DrainState::kIdle || kept_read_pending_) {  // A new drain would overwrite a kept read.
        HwiP_restore(key);
        return false;
    }
    level_request_timed_ = false;
    level_irq_paced_ = false;
    level_answer_on_busy_fall_ = false;
    level_answer_done_on_busy_fall_ = false;
    level_request_on_busy_fall_ = false;
    level_request_tries_ = 0;
    level_request_holds_ = 0;
    slow_request_held_ = false;
    slow_request_holds_ = 0;
    EnterBusyWait(DrainState::kLevelCmdWait);
    HwiP_restore(key);
    if (!mlat_sweep_enabled_) {
        mlat_clear_dma::Disarm();  // Before the first BUSY check: a clear in progress ends with BUSY high.
    }  // MLAT: the uDMA clear stays armed until the request (TryLevelRequest disarms).
    // Field resets after the claim: if the chain steals the drain before they matter, they are
    // re-initialized by the next StartRxDrain anyway.
    drain_irq_flags_ = 0;
    drain_fifo_level_ = 0;
    drain_fifo_full_ = false;
    drain_rssi_valid_ = false;
    drain_error_str_ = nullptr;
    mlat_sweep_ = MlatSweep();
    return true;
}

bool LR2021::StartRxDrainAt(uint32_t request_counter) {
    if (!StartRxDrain()) {
        return false;
    }
    uintptr_t key = HwiP_disable();
    if (drain_state_ == DrainState::kLevelCmdWait) {
        level_request_counter_ = request_counter & mlat_capture::kCounterMask;
        level_request_timed_ = true;
    }
    HwiP_restore(key);
    return true;
}

bool LR2021::TimedLevelRequestWaiting() {
    if (!level_request_timed_) {
        return false;
    }
    // Signed 24-bit distance to the request time.
    const uint32_t ahead = (level_request_counter_ - mlat_capture::Counter()) & mlat_capture::kCounterMask;
    if (ahead != 0 && ahead < (mlat_capture::kCounterMask >> 1)) {
        return true;
    }
    level_request_timed_ = false;  // Due: the thread sends it (the timer could not).
    return false;
}

void LR2021::PostLevelRequest() {
    PackU16(async_tx_buf_, kOpcodeGetRxFifoLevel);
    level_irq_paced_ = mlat_sweep_enabled_;
    level_answer_on_busy_fall_ = false;
    if (PostAsyncFrame(async_tx_buf_, 2)) {
        mlat_sweep_.level_request_counter = mlat_nss_counter_;
        drain_state_ = DrainState::kLevelCmd;
    } else {
        level_irq_paced_ = false;
    }
}

bool LR2021::PostLevelAnswer() {
    // 2 (stat) + 2 (level); with the signal level patch + 1 (packet count) + the newest levels.
    level_answer_on_busy_fall_ = false;
    level_clears_ = 0;
    drain_rssi_num_levels_ = rssi_patch_loaded_ ? rssi_next_num_levels_ : 0;
    if (!PostAsyncFrame(nullptr, rssi_patch_loaded_ ? 5u + drain_rssi_num_levels_ : 4u)) {
        level_irq_paced_ = false;
        return false;
    }
    mlat_sweep_.level_answer_counter = mlat_nss_counter_;
    drain_state_ = DrainState::kLevelRsp;
    return true;
}

void LR2021::TimedLevelRequestDue() {
    // GPT1B HWI, same priority as the GPIO HWIs: no chain or loop-drain transition interleaves. Sends the request, or
    // leaves it to the BUSY-fall interrupt (TryLevelRequest) or, rarely, to the loop.
    if (frame_end_held_) {
        // As in SPICallback: no interrupt between the look at the newest packet and NSS. Those of the RF core and the SPI
        // have a higher priority than this one.
        uintptr_t key = HwiP_disable();
        if (!HoldFrameEnd()) {  // Too early if it is not the shot this hold waits for.
            frame_end_held_ = false;
            CompleteFrame(&async_txn_);
        }
        HwiP_restore(key);
        return;
    }
    if (slow_request_held_) {
        slow_request_held_ = false;
        if (drain_state_ == DrainState::kChainClearFifoWait || drain_state_ == DrainState::kChainIrqCmdWait) {
            PostChainFrame();
        }
        return;  // The loop drain's: ServiceRxDrain posts it on its next pass.
    }
    if (!level_request_timed_ || drain_state_ != DrainState::kLevelCmdWait) {
        return;
    }
    level_request_timed_ = false;
    if (TryLevelRequest()) {
        mlat_timed_requests = mlat_timed_requests + 1;
    } else if (!level_request_on_busy_fall_ && !level_request_timed_) {
        mlat_timed_late = mlat_timed_late + 1;  // The loop sends it.
    }
}

void LR2021::SetMlatSweepEnabled(bool enabled) {
    uintptr_t key = HwiP_disable();
    mlat_sweep_enabled_ = enabled;
    if (enabled) {
        packet_end_ = LR2021PacketEnd();
    } else {
        slow_request_held_ = false;  // The timer is off: the main loop posts the request on its next pass.
        if (frame_end_held_) {
            frame_end_held_ = false;
            CompleteFrame(&async_txn_);
        }
    }
    HwiP_restore(key);
}

uint32_t LR2021::PacketEndTicks() {
    return mlat_sweep_enabled_ ? packet_end_.EndHoldTicks(mlat_capture::Counter(), mlat_capture::NewestCaptureAge())
                               : 0;
}

bool LR2021::SlowRequestInFlight() const {
    const DrainState s = drain_state_;
    return s == DrainState::kLevelCmd || s == DrainState::kClearFifoCmd || s == DrainState::kIrqCmd ||
           s == DrainState::kChainClearFifo || s == DrainState::kChainIrqCmd;
}

bool LR2021::HoldFrameEnd() {
    // The LR2021 starts to work on the frame when NSS rises: not while a packet is about to end.
    const uint32_t left = PacketEndTicks();
    if (left == 0) {
        return false;
    }
    frame_end_held_ = true;
    mlat_sweep_timer::Fire(left);
    return true;
}

void LR2021::DropHeldFrameEnd() {
    if (frame_end_held_) {
        frame_end_held_ = false;
        async_frames_ended_ = async_frames_posted_;  // The transfer is done: SPI_transferCancel has nothing to cancel.
    }
}

void LR2021::AwaitPacketEnd() {
    const uint32_t start_cycles = CycleCounter::Now();
    while (PacketEndTicks() > 0 && CycleCounter::Since(start_cycles) < LR2021PacketEnd::kMaxUnseenTicks) {
    }
}

void LR2021::ArmMlatClear() {
    if (!mlat_sweep_enabled_) {
        return;  // Being turned off: the capture timer's registers may not be readable any more.
    }
    uintptr_t key = HwiP_disable();
    if (mlat_capture::PinHigh()) {
        packet_end_.OnClearStarted(mlat_capture::Counter(), mlat_capture::NewestCaptureAge());
    }
    mlat_clear_dma::Arm();
    HwiP_restore(key);
}

void LR2021::OnIrqsCleared() {
    if (mlat_sweep_enabled_) {
        packet_end_.OnLineCleared(mlat_capture::Counter(), mlat_capture::NewestCaptureAge());
    }
}

uint32_t LR2021::UnseenPacketTicks() {
    return packet_end_.UnseenTicks(mlat_capture::Counter(), mlat_capture::NewestCaptureAge());
}

bool LR2021::HoldSlowRequest() {
    if (!mlat_sweep_enabled_ || slow_request_holds_ >= kMaxSlowRequestHolds) {
        return false;
    }
    if (mlat_capture::PinHigh() && mlat_capture::NewestCaptureAge() >= LR2021PacketEnd::kNextEdgeTicks) {
        ArmMlatClear();  // Whatever came after that packet is unseen: clear the line, so the next edge is seen.
    }
    const uint32_t left = UnseenPacketTicks();
    if (left == 0) {
        return false;
    }
    if (!mlat_clear_dma::Armed()) {
        ArmMlatClear();
    }
    slow_request_holds_++;
    slow_request_held_ = true;
    mlat_sweep_timer::Fire(left);
    return true;
}

bool LR2021::LoopHoldsSlowRequest() {
    if (slow_request_held_ && get_time_since_boot_ms() - busy_wait_start_ms_ <= kIrqChainTimeoutMs) {
        return true;
    }
    slow_request_held_ = false;
    return HoldSlowRequest();
}

bool LR2021::HoldLevelRequest() {
    // The answer comes about 100 us after the request, and the level may count a packet whose sync edge was under
    // MlatPairer::kHereTicks old at the request: the read's edges and packets then differ and none is stamped. The
    // sweep's start only saw the edges of its loop pass; one may come later, or be the latched edge whose clear
    // delays the request. So the newest capture is checked when the request goes, and a young one times the request
    // for when it has aged (GPT1B, TimedLevelRequestDue), the uDMA clear armed meanwhile.
    if (level_request_holds_ >= kMaxLevelRequestHolds) {
        return false;
    }
    const uint32_t unseen = UnseenPacketTicks();
    uint32_t left = MlatPairer::RequestHoldTicks(mlat_capture::NewestCaptureAge());
    left = left > unseen ? left : unseen;
    if (left == 0) {
        return false;
    }
    if (!mlat_clear_dma::Armed()) {
        if (IsBusy()) {
            return false;  // TryLevelRequest waits for the BUSY fall and checks again.
        }
        ArmMlatClear();
    }
    level_request_holds_++;
    mlat_held_requests = mlat_held_requests + 1;
    level_request_counter_ = (mlat_capture::Counter() + left) & mlat_capture::kCounterMask;
    level_request_timed_ = true;
    mlat_sweep_timer::Fire(left);
    return true;
}

bool LR2021::TryLevelRequest() {
    // MLAT sweep, kLevelCmdWait; HWI, or thread with interrupts off. The uDMA clear stays armed until here, so no sync
    // edge waits for the sweep. Posts the request when BUSY is low and no edge is latched; otherwise waits for the
    // BUSY fall (of a clear in progress, or of one started here for a latched edge) and tries again from there.
    if (drain_state_ != DrainState::kLevelCmdWait || abort_requested_ || spi_handle_ == nullptr || sync_bus_.owned()) {
        return false;
    }
    level_request_on_busy_fall_ = false;
    if (HoldLevelRequest()) {
        return false;
    }
    mlat_clear_dma::Disarm();  // A clear in progress ends first (microseconds).
    if (!IsBusy() && !mlat_capture::PinHigh()) {
        PostLevelRequest();
        return drain_state_ == DrainState::kLevelCmd;
    }
    if (level_request_tries_ >= kMaxLevelClears) {
        return false;  // The loop goes on (mlat_clear_dma::ClearPending).
    }
    level_request_tries_++;
    level_request_on_busy_fall_ = true;
    ArmBusyInterrupt();
    if (!IsBusy()) {
        if (mlat_capture::PinHigh()) {
            ArmMlatClear();  // Starts the clear at once; BUSY rises after it.
        } else {
            // BUSY fell before the interrupt was armed.
            DisarmBusyInterrupt();
            level_request_on_busy_fall_ = false;
            PostLevelRequest();
            return drain_state_ == DrainState::kLevelCmd;
        }
    }
    return false;
}

LR2021::DrainResult LR2021::ServiceRxDrain() {
    while (true) {
        DrainState s = drain_state_;  // Snapshot: the chain may steal/advance concurrently.

        // IRQ-paced chain: the thread only backstops -- re-post a frame whose BUSY edge was missed,
        // and cancel a wedged chain.
        if (IsChainState(s)) {
            if (s == DrainState::kChainFifoWait || s == DrainState::kChainClearFifoWait ||
                s == DrainState::kChainClearFifoRspWait || s == DrainState::kChainIrqCmdWait ||
                s == DrainState::kChainIrqRspWait) {
                if (!IsBusy() && !abort_requested_ && !slow_request_held_) {
                    uintptr_t key = HwiP_disable();
                    if (drain_state_ == s) {
                        DisarmBusyInterrupt();
                        if (PostChainFrame()) {
                            irq_thread_assist_posts = irq_thread_assist_posts + 1;
                        }
                    }
                    HwiP_restore(key);
                    return DrainResult::kInProgress;
                }
            }
            if (abort_requested_ || (get_time_since_boot_ms() - chain_start_ms_ > kIrqChainTimeoutMs)) {
                // Wedged (or aborted) chain: cancel at thread level.
                uintptr_t key = HwiP_disable();
                bool claimed = (drain_state_ == s);
                if (claimed) {
                    DisarmBusyInterrupt();
                    EndChainRssiWait();
                    slow_request_held_ = false;
                    DropHeldFrameEnd();  // A later shot of the timer would raise NSS inside another frame.
                    drain_state_ = DrainState::kIdle;
                    if (!abort_requested_) {
                        irq_chain_timeouts = irq_chain_timeouts + 1;
                    }
                }
                HwiP_restore(key);
                if (claimed) {
                    if (AsyncInFlight() && spi_handle_ != nullptr) {
                        SPI_transferCancel(spi_handle_);  // Canceled callback lands in the legacy branch.
                    }
                    SetNSS(true);
                }
                return DrainResult::kIdle;
            }
            return DrainResult::kInProgress;
        }

        if (abort_requested_ && s != DrainState::kIdle && s != DrainState::kDataReady && s != DrainState::kError) {
            // The SYNC ISR handed the bus to the host mid-drain: unwind silently (expected, not an
            // error, matching WaitUntilReady's abort semantics).
            CancelAsync();
            return DrainResult::kIdle;
        }

        switch (s) {
            case DrainState::kIdle:
                return DrainResult::kIdle;
            case DrainState::kDataReady:
                return DrainResult::kDataReady;
            case DrainState::kError:
                return DrainResult::kError;

            // BUSY-wait states: post the next frame once the chip is ready. Post + transition are
            // HwiP-guarded so a chain steal can't interleave.
            case DrainState::kLevelCmdWait:
            case DrainState::kLevelRspWait:
            case DrainState::kFifoWait:
            case DrainState::kClearFifoWait:
            case DrainState::kClearFifoRspWait:
            case DrainState::kIrqCmdWait:
            case DrainState::kIrqRspWait: {
                if (s == DrainState::kLevelCmdWait && TimedLevelRequestWaiting()) {
                    return DrainResult::kInProgress;  // The timer sends it (StartRxDrainAt).
                }
                if (s == DrainState::kLevelCmdWait && mlat_sweep_enabled_) {
                    uintptr_t key = HwiP_disable();
                    const bool isr_waits = level_request_on_busy_fall_ && IsBusy() &&
                                           get_time_since_boot_ms() - busy_wait_start_ms_ <= kBusyTimeoutMs;
                    bool posted = false;
                    if (!isr_waits && drain_state_ == s) {
                        if (level_request_on_busy_fall_) {
                            DisarmBusyInterrupt();  // Missed BUSY fall.
                        }
                        posted = TryLevelRequest();
                    }
                    const bool goes_on =
                        posted || level_request_on_busy_fall_ || level_request_timed_ || drain_state_ != s;
                    HwiP_restore(key);
                    if (goes_on) {
                        return DrainResult::kInProgress;
                    }
                    // Tries used up: the steps below (clear, BUSY wait) as without MLAT pacing.
                }
                if (IsBusy()) {
                    if (get_time_since_boot_ms() - busy_wait_start_ms_ > kBusyTimeoutMs) {
                        return EnterDrainError(s, "BUSY timeout");
                    }
                    return DrainResult::kInProgress;
                }
                // An edge came while the sweep held the bus: its clear goes first. Only ahead of a command frame,
                // never between a command and its response frame (the response answers the frame before it).
                if (mlat_sweep_enabled_ && (s == DrainState::kLevelCmdWait || s == DrainState::kFifoWait) &&
                    mlat_capture::PinHigh()) {
                    uintptr_t clear_key = HwiP_disable();  // No interrupt may delay the clear once it is noted.
                    packet_end_.OnClearStarted(mlat_capture::Counter(), mlat_capture::NewestCaptureAge());
                    const bool clearing = mlat_clear_dma::ClearPending();
                    HwiP_restore(clear_key);
                    if (clearing) {
                        break;  // Wait for BUSY again.
                    }
                }
                uintptr_t key = HwiP_disable();
                if (drain_state_ != s) {  // Stolen by the chain: re-evaluate.
                    HwiP_restore(key);
                    break;
                }
                bool posted = false;
                DrainState next = s;
                switch (s) {
                    case DrainState::kLevelCmdWait:
                        level_request_timed_ = false;
                        if (mlat_sweep_enabled_ && HoldLevelRequest()) {
                            HwiP_restore(key);
                            return DrainResult::kInProgress;
                        }
                        PostLevelRequest();
                        posted = drain_state_ == DrainState::kLevelCmd;
                        next = DrainState::kLevelCmd;
                        break;
                    case DrainState::kLevelRspWait:
                        // BUSY is low, so the LR2021 has sampled the level. Paced: the BUSY-fall interrupt was
                        // missed or is late; the thread sends the answer.
                        if (level_answer_on_busy_fall_) {
                            DisarmBusyInterrupt();
                        }
                        posted = PostLevelAnswer();
                        next = DrainState::kLevelRsp;
                        break;
                    case DrainState::kFifoWait:
                        // Single NSS frame: opcode at [0:1], then [2..] clocks zeros while the payload
                        // streams back (async_tx_buf_[2..] is kept zeroed).
                        PackU16(async_tx_buf_, kOpcodeReadRxFifo);
                        posted = PostAsyncFrame(async_tx_buf_, 2u + drain_fifo_level_);
                        next = DrainState::kFifoRead;
                        break;
                    case DrainState::kClearFifoWait:
                        if (LoopHoldsSlowRequest()) {
                            HwiP_restore(key);
                            return DrainResult::kInProgress;
                        }
                        // Read-and-clear the (sticky) FIFO sub-flags BEFORE the global latch, so
                        // stale sub-flags can't instantly re-latch kIrqRxFifo. The readback (frame 2)
                        // is the only place the FIFO overflow sub-flag is observable.
                        PackU16(tail_tx_buf_, kOpcodeGetAndClearFifoIrqFlags);
                        posted = PostAsyncFrame(tail_tx_buf_, 2, tail_rx_buf_);
                        next = DrainState::kClearFifoCmd;
                        break;
                    case DrainState::kClearFifoRspWait:
                        posted = PostAsyncFrame(nullptr, 4, tail_rx_buf_);  // 2 (stat) + rx/tx flags.
                        next = DrainState::kClearFifoRsp;
                        break;
                    case DrainState::kIrqCmdWait:
                        if (LoopHoldsSlowRequest()) {
                            HwiP_restore(key);
                            return DrainResult::kInProgress;
                        }
                        PackU16(tail_tx_buf_, kOpcodeGetAndClearIrq);
                        posted = PostAsyncFrame(tail_tx_buf_, 2, tail_rx_buf_);
                        next = DrainState::kIrqCmd;
                        break;
                    default:  // kIrqRspWait
                        OnIrqsCleared();
                        posted = PostAsyncFrame(nullptr, 6, tail_rx_buf_);  // 2 (stat) + 4 (irq_flags).
                        next = DrainState::kIrqRsp;
                        break;
                }
                if (posted) {
                    drain_state_ = next;
                }
                HwiP_restore(key);
                if (!posted) {
                    return EnterDrainError(s, "SPI_transfer post failed");
                }
                return DrainResult::kInProgress;
            }

            // DMA-in-flight states: parse and advance on completion. Transitions are HwiP-guarded
            // (once AsyncInFlight() drops, the chain may steal this drain).
            case DrainState::kLevelCmd: {
                if (!async_done_) {
                    return AsyncStillInFlight();
                }
                if (!async_ok_) {
                    return EnterDrainError(s, "GetRxFifoLevel opcode frame failed");
                }
                ParseStat(UnpackU16(async_rx_buf_));
                uintptr_t key = HwiP_disable();
                if (drain_state_ == s) {
                    EnterBusyWait(DrainState::kLevelRspWait);
                }
                HwiP_restore(key);
                break;  // Loop: BUSY may already be low, or we were stolen.
            }
            case DrainState::kLevelRsp: {
                if (!async_done_ && level_answer_done_on_busy_fall_ && !AsyncInFlight() && !IsBusy()) {
                    // The BUSY-fall interrupt was missed: the loop takes the answer.
                    uintptr_t key = HwiP_disable();
                    if (level_answer_done_on_busy_fall_ && drain_state_ == s) {
                        level_answer_done_on_busy_fall_ = false;
                        DisarmBusyInterrupt();
                        async_done_ = true;
                    }
                    HwiP_restore(key);
                    if (drain_state_ != s) {
                        break;
                    }
                }
                if (!async_done_) {
                    return AsyncStillInFlight();
                }
                if (drain_state_ != s) {
                    // An interrupt took the drain on since the snapshot: async_rx_buf_ can hold the packets of the
                    // FIFO read it posted (FifoReadFromLevelAnswer) instead of the level.
                    break;
                }
                if (!async_ok_) {
                    return EnterDrainError(s, "GetRxFifoLevel response frame failed");
                }
                ParseStat(UnpackU16(async_rx_buf_));
                if (last_stat_.command_status != CommandStatus::kDat &&
                    last_stat_.command_status != CommandStatus::kOk) {
                    return EnterDrainError(s, "GetRxFifoLevel bad command status");
                }
                uint16_t level = UnpackU16(async_rx_buf_ + 2);
                // Full FIFO means the drain fell behind and the radio almost certainly dropped frames
                // on top of this; the consumer counts it (see ADSBee::UpdateLR2021).
                bool full = (level >= kRxFifoMaxDepthBytes);
                uint16_t read_len = (level > kRxFifoMaxDepthBytes) ? kRxFifoMaxDepthBytes : level;
                // Torn-packet guard: keep the FIFO front packet-aligned by only popping whole
                // packets -- WITH NO FULL-FIFO EXCEPTION. Popping all 256 bytes would itself
                // misalign the stream: 256 % 14 == 4, and the parser's discarded remainder is the
                // head of a packet whose tail is still in the FIFO. Realignment after a tear is
                // solely the thread-level ClearRxFifo resync, scheduled below.
                read_len -= read_len % kOokFifoPacketLenBytes;
                if (full) {
                    // A full FIFO means a tear must be assumed (writes raced a hard ceiling even if
                    // the overflow sub-flag hasn't latched yet): schedule the flush/realign.
                    fifo_overflow_pending = true;
                }
                uintptr_t key = HwiP_disable();
                if (drain_state_ == s) {
                    drain_fifo_full_ = full;
                    drain_fifo_level_ = read_len;
                    // The FIFO read reuses the buffer, so keep the signal levels that came with the level.
                    drain_rssi_valid_ = rssi_patch_loaded_;
                    if (rssi_patch_loaded_) {
                        drain_rssi_count_ = async_rx_buf_[4];
                        memcpy(drain_rssi_levels_, async_rx_buf_ + 5, drain_rssi_num_levels_);
                        const uint16_t want = read_len / kOokFifoPacketLenBytes + kRssiExtraLevels;
                        rssi_next_num_levels_ = static_cast<uint8_t>(
                            want < kRssiMinLevels ? kRssiMinLevels : (want > kRssiRingLen ? kRssiRingLen : want));
                    }
                    if (read_len > 0) {
                        EnterBusyWait(DrainState::kFifoWait);
                    } else if (IrqLineHigh()) {
                        // Nothing (whole) to read but the latched IRQ line is asserted: run the clear
                        // tail so edge generation recovers, then finish as kNoData.
                        EnterBusyWait(DrainState::kClearFifoWait);
                    } else {
                        drain_state_ = DrainState::kIdle;
                        HwiP_restore(key);
                        return DrainResult::kNoData;
                    }
                }
                HwiP_restore(key);
                break;
            }
            case DrainState::kFifoRead: {
                if (!async_done_) {
                    return AsyncStillInFlight();
                }
                if (!async_ok_) {
                    return EnterDrainError(s, "ReadRxFifo frame failed");
                }
                ParseStat(UnpackU16(async_rx_buf_));
                if (last_stat_.command_status != CommandStatus::kDat &&
                    last_stat_.command_status != CommandStatus::kOk) {
                    return EnterDrainError(s, "ReadRxFifo bad command status");
                }
                uintptr_t key = HwiP_disable();
                if (drain_state_ == s) {
                    if (IrqLineHigh()) {
                        // Payload is parked in async_rx_buf_ while the tail frames run into the
                        // dedicated tail buffers; kDataReady is entered at tail completion.
                        mlat_sweep_.clear_tail_ran = true;
                        EnterBusyWait(DrainState::kClearFifoWait);
                    } else {
                        drain_state_ = DrainState::kDataReady;
                        HwiP_restore(key);
                        return DrainResult::kDataReady;
                    }
                }
                HwiP_restore(key);
                break;
            }
            case DrainState::kClearFifoCmd: {
                if (!async_done_) {
                    return AsyncStillInFlight();
                }
                if (!async_ok_) {
                    return EnterDrainError(s, "GetAndClearFifoIrqFlags opcode frame failed");
                }
                // Stat in an opcode frame reflects the PREVIOUS command; informational only here.
                ParseStat(UnpackU16(tail_rx_buf_));
                uintptr_t key = HwiP_disable();
                if (drain_state_ == s) {
                    EnterBusyWait(DrainState::kClearFifoRspWait);
                }
                HwiP_restore(key);
                break;
            }
            case DrainState::kClearFifoRsp: {
                if (!async_done_) {
                    return AsyncStillInFlight();
                }
                if (!async_ok_) {
                    return EnterDrainError(s, "GetAndClearFifoIrqFlags response frame failed");
                }
                ParseStat(UnpackU16(tail_rx_buf_));
                if (last_stat_.command_status != CommandStatus::kDat &&
                    last_stat_.command_status != CommandStatus::kOk) {
                    return EnterDrainError(s, "GetAndClearFifoIrqFlags bad command status");
                }
                uintptr_t key = HwiP_disable();
                if (drain_state_ == s) {  // A chain that stole the drain has checked the flags (HandleIrqLine).
                    if (tail_rx_buf_[2] & kFifoIrqFlagsResyncMask) {
                        // Full/Overflow/Underflow may have torn the stream, leaving every subsequent
                        // 14-byte slice misaligned: flag for the thread-level FIFO flush/realign in
                        // ADSBee::UpdateLR2021.
                        fifo_overflow_count = fifo_overflow_count + 1;
                        fifo_overflow_pending = true;
                    }
                    EnterBusyWait(DrainState::kIrqCmdWait);
                }
                HwiP_restore(key);
                break;
            }
            case DrainState::kIrqCmd: {
                if (!async_done_) {
                    return AsyncStillInFlight();
                }
                if (!async_ok_) {
                    return EnterDrainError(s, "GetAndClearIrq opcode frame failed");
                }
                ParseStat(UnpackU16(tail_rx_buf_));
                uintptr_t key = HwiP_disable();
                if (drain_state_ == s) {
                    EnterBusyWait(DrainState::kIrqRspWait);
                }
                HwiP_restore(key);
                break;
            }
            case DrainState::kIrqRsp: {
                if (!async_done_) {
                    return AsyncStillInFlight();
                }
                if (!async_ok_) {
                    return EnterDrainError(s, "GetAndClearIrq response frame failed");
                }
                ParseStat(UnpackU16(tail_rx_buf_));
                if (last_stat_.command_status != CommandStatus::kDat &&
                    last_stat_.command_status != CommandStatus::kOk) {
                    return EnterDrainError(s, "GetAndClearIrq bad command status");
                }
                drain_irq_flags_ = UnpackU32(tail_rx_buf_ + 2);
                uintptr_t key = HwiP_disable();
                if (drain_state_ == s) {
                    if (drain_fifo_level_ > 0) {
                        drain_state_ = DrainState::kDataReady;
                        HwiP_restore(key);
                        return DrainResult::kDataReady;
                    }
                    drain_state_ = DrainState::kIdle;
                    HwiP_restore(key);
                    return DrainResult::kNoData;
                }
                HwiP_restore(key);
                break;
            }
            default:
                // Unreachable: chain states are handled above.
                return DrainResult::kInProgress;
        }
    }
}

void LR2021::FinishRxDrain() {
    if (drain_state_ == DrainState::kDataReady) {
        drain_state_ = DrainState::kIdle;
        RetrySkippedEdge();
    } else if (drain_state_ == DrainState::kError) {
        drain_state_ = DrainState::kIdle;
    }
}

void LR2021::ReleaseKeptRead() {
    ParseStat(UnpackU16(async_rx_buf_));
    kept_read_pending_ = false;
}

void LR2021::CancelAsync() {
    // Thread level only (SPI_transferCancel must not be called from an ISR here). If a DMA is in
    // flight, cancel it -- SPI_transferCancel invokes SPICallback with a canceled status, which ends
    // the frame. A completion racing the check is harmless: cancelling with nothing queued is a
    // no-op. The critical section keeps the flag reset atomic against a late-landing callback.
    DisarmBusyInterrupt();
    // First nothing may start a frame any more: the cancelled frame's callback retries a skipped LR_IRQ edge, the timer
    // ends a held frame, and an LR_IRQ edge steals every drain but a failed one.
    uintptr_t key = HwiP_disable();
    skipped_edge_pending_ = false;
    slow_request_held_ = false;
    level_request_timed_ = false;
    DropHeldFrameEnd();
    drain_state_ = DrainState::kError;
    HwiP_restore(key);
    if (spi_handle_ != nullptr && AsyncInFlight()) {
        SPI_transferCancel(spi_handle_);
    }
    key = HwiP_disable();
    async_done_ = false;
    async_ok_ = false;
    kept_read_pending_ = false;
    level_irq_paced_ = false;
    level_answer_on_busy_fall_ = false;
    level_answer_done_on_busy_fall_ = false;
    level_request_on_busy_fall_ = false;
    EndChainRssiWait();
    drain_state_ = DrainState::kIdle;
    HwiP_restore(key);
    SetNSS(true);  // Harmless DOUT update if the pin was tri-stated by the SYNC ISR.
}

bool LR2021::ConfigMlatSources(bool enabled) {
    PackU16(mlat_clear_tx_buf_, kOpcodeClearIrq);
    PackU32(mlat_clear_tx_buf_ + 2, HostIrqs::kIrqLoRaHeaderValid);  // Valid sync word.
    // DIO5 accepts no other pull setting.
    return SetDioFunction(DioNum::kDio5, enabled ? DioFunc::kDioFuncIrq : DioFunc::kDioFuncNone, PullDrive::kPullUp) &&
           SetDioIrqConfig(DioNum::kDio5, enabled ? static_cast<uint32_t>(HostIrqs::kIrqLoRaHeaderValid) : 0) &&
           ClearIrq(HostIrqs::kIrqLoRaHeaderValid) && CheckLastCommandStatus("LR2021::ConfigMlatSources");
}

bool LR2021::MlatClearMayArm(uint32_t max_wait_us) {
    if (drain_state_ != DrainState::kIdle || kept_read_pending_ || abort_requested_ || spi_handle_ == nullptr) {
        return false;
    }
    return WaitNotBusyUs(max_wait_us);
}

bool LR2021::WaitNotBusyUs(uint32_t max_us) {
    const uint32_t start_cycles = CycleCounter::Now();
    while (IsBusy()) {
        if (CycleCounter::Since(start_cycles) >= max_us * (CycleCounter::kCpuHz / 1000000)) {
            return false;
        }
    }
    return true;
}
