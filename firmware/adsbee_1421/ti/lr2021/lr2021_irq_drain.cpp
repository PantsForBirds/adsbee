// IRQ-paced LR2021 RX FIFO drain chain.
//
// The LR2021's DIO6 is configured (SetOokADSB) as an IRQ output for kIrqRxFifo, which latches when
// the RX FIFO crosses kIrqDrainThresholdBytes (11 packets). The line lands on the CC1314's LR_IRQ pin
// (rising-edge GPIO interrupt). When the edge fires, this chain empties the FIFO entirely from
// interrupt context -- no main-loop involvement, no busy-waiting:
//
//   LR_IRQ edge (GPIO HWI) ─ claim drain, post ReadRxFifo(2+154) DMA into a staging slot
//   SPI completion (SWI)   ─ mark slot filled, arm BUSY-fall interrupt, raise NSS
//   LR_BUSY falls (GPIO HWI) ─ post the next frame: GetAndClearFifoIrqFlags (2 frames, overflow
//                              check on the readback; with the signal level patch the readback also
//                              carries the levels of the read's packets, into the slot) -> GetAndClearIrq (2 frames)
//   final SWI              ─ drop to kIdle, or restart into the other slot if the line is still high
//
// The chain also takes over a loop drain: parked between frames (HandleIrqLine), or to run the clear tail after
// the loop drain's ReadRxFifo frame (HandLoopTailToChain). A read the loop drain had completed is kept for the main
// loop (kept_read_pending()).
//
// A synchronous command owns the bus from its request frame to its response frame (LR2021::BusLock): an edge while
// it holds the bus starts no chain, and ReleaseBus() retries it.
//
// The inter-frame BUSY pulses are absorbed by hardware edges instead of CPU spins. Each GPIO handler
// is a few microseconds; that matters because GPIO HWIs (0xC0) preempt the UAT RF SWI's ~15 us
// CMD_PROP_SET_LEN deadline. The main loop parses filled slots later (ADSBee::UpdateLR2021 ->
// NextFilledSlot/ReleaseSlot) and backstops the chain (missed-edge re-post + wedge timeout) in
// ServiceRxDrain.
//
// Why no level read: a fresh edge with the line STILL HIGH means the FIFO crossed the threshold and
// has not since been drained below it, so >= 154 bytes are present, and because every drain path
// pops whole 14-byte packets the leading 154 bytes are exactly 11 whole packets. HandleIrqLine
// enforces the "still high" part with a live line-level check -- the GPIO EVFLAGS latch outlives the
// chip-side line, and GPIO HWIs are the lowest NVIC priority (not 0xC0; ti_drivers_config.c sets
// ~0), so a delayed dispatch can arrive after the loop drain already cleared and drained. Restarts
// are gated on the line being high again AFTER this chain's own clear, which re-establishes the same
// guarantee.
//
// BUSY edge ordering: the BUSY-fall interrupt is armed (clearInt + enableInt) BEFORE NSS is raised,
// and BUSY cannot rise until NSS rises -- so the falling edge is always catchable. If a command
// produces no BUSY pulse at all, the thread backstop in ServiceRxDrain posts the frame within one
// main-loop iteration (irq_thread_assist_posts counts these).
//
// The chain never touches async_tx_buf_/async_rx_buf_ (they may hold a kept loop-drain payload)
// and never relies on async_done_ (a stale flag can be written by a preempted loop-drain SWI that a
// steal interrupted); chain progress is driven purely by SPICallback dispatch on drain_state_.

#include <ti/drivers/dpl/HwiP.h>

#include <cstring>

#include "hal.hh"
#include "lr2021.hh"
#include "mlat/mlat_capture.hh"
#include "mlat/mlat_clear_dma.hh"

// Minimal Stat validation for ISR context: command-status field (bits 11:9) must be CMD_OK / CMD_DAT.
// last_stat_ is thread-owned and must not be written from here.
static inline bool ChainStatOk(const uint8_t* rx) {
    uint8_t cs = (static_cast<uint16_t>((rx[0] << 8) | rx[1]) >> 9) & 0x7;
    return cs == LR2021::CommandStatus::kOk || cs == LR2021::CommandStatus::kDat;
}

bool LR2021::FifoReadFromLevelAnswer() {
    // BUSY-fall HWI after the MLAT sweep's level answer. Posts the FIFO read when nothing needs the loop first: a good
    // answer, whole packets, BUSY low, no sync edge latched (HandleBusyFall clears it first) and a FIFO not full (the
    // loop schedules the resync). Otherwise the loop parses the answer.
    if (!async_ok_ || !ChainStatOk(async_rx_buf_) || abort_requested_ || sync_bus_.owned() || IsBusy() ||
        mlat_capture::PinHigh() || mlat_clear_dma::Armed()) {
        return false;
    }
    const uint16_t level = UnpackU16(async_rx_buf_ + 2);
    const uint16_t read_len = level - level % kOokFifoPacketLenBytes;
    if (level >= kRxFifoMaxDepthBytes || read_len == 0) {
        return false;
    }
    drain_fifo_full_ = false;
    drain_fifo_level_ = read_len;
    // The FIFO read reuses the buffer, so keep the signal levels that came with the level.
    drain_rssi_valid_ = rssi_patch_loaded_;
    if (rssi_patch_loaded_) {
        drain_rssi_count_ = async_rx_buf_[4];
        memcpy(drain_rssi_levels_, async_rx_buf_ + 5, drain_rssi_num_levels_);
        const uint16_t want = read_len / kOokFifoPacketLenBytes + kRssiExtraLevels;
        rssi_next_num_levels_ =
            static_cast<uint8_t>(want < kRssiMinLevels ? kRssiMinLevels : (want > kRssiRingLen ? kRssiRingLen : want));
    }
    PackU16(async_tx_buf_, kOpcodeReadRxFifo);
    if (!PostAsyncFrame(async_tx_buf_, 2u + read_len)) {
        return false;  // async_rx_buf_ is untouched: the loop parses the answer again.
    }
    drain_state_ = DrainState::kFifoRead;
    return true;
}

void LR2021::ArmBusyInterrupt() {
    // Stale latched edges accumulate from every polled transaction: always clear before enabling.
    GPIO_clearInt(config_.gpio_busy);
    GPIO_enableInt(config_.gpio_busy);
}

void LR2021::DisarmBusyInterrupt() { GPIO_disableInt(config_.gpio_busy); }

void LR2021::EndChainRssiWait() {
    const uint8_t i = chain_rssi_slot_;
    if (i < kNumIrqDrainSlots) {
        irq_slots_[i].rssi_pending = false;
        chain_rssi_slot_ = kNumIrqDrainSlots;
    }
}

void LR2021::AbortChainFromIsr() {
    EndChainRssiWait();  // The read is parsed without levels.
    slow_request_held_ = false;
    DisarmBusyInterrupt();
    drain_state_ = DrainState::kIdle;
    SetNSS(true);  // Harmless if tri-stated.
}

bool LR2021::PostChainFrame() {
    // Caller guarantees atomicity (GPIO HWI, or HwiP_disable from SWI/thread) and a ready chip.
    bool posted = false;
    DrainState next = DrainState::kIdle;
    switch (drain_state_) {
        case DrainState::kChainFifoWait:
            posted = PostAsyncFrame(chain_fifo_tx_buf_, 2u + kIrqDrainThresholdBytes,
                                    irq_slots_[irq_slot_fill_idx_].buf);
            next = DrainState::kChainFifoRead;
            break;
        case DrainState::kChainClearFifoWait:
            if (slow_request_held_ || HoldSlowRequest()) {
                return true;  // The sweep timer posts it once a packet that started unseen is over.
            }
            posted = PostAsyncFrame(chain_clear_tx_buf_, 2, chain_rx_scratch_);
            next = DrainState::kChainClearFifo;
            break;
        case DrainState::kChainClearFifoRspWait:
            if (chain_rssi_slot_ < kNumIrqDrainSlots) {
                // 2 (stat) + rx/tx flags + the packet count and levels the patch adds.
                posted = PostAsyncFrame(nullptr, kRssiFifoFlagsRspLen, irq_slots_[chain_rssi_slot_].rssi_rsp);
            } else {
                posted = PostAsyncFrame(nullptr, 4, chain_rx_scratch_);  // 2 (stat) + rx/tx flags.
            }
            next = DrainState::kChainClearFifoRsp;
            break;
        case DrainState::kChainIrqCmdWait:
            if (slow_request_held_ || HoldSlowRequest()) {
                return true;
            }
            posted = PostAsyncFrame(chain_irq_tx_buf_, 2, chain_rx_scratch_);
            next = DrainState::kChainIrqCmd;
            break;
        case DrainState::kChainIrqRspWait:
            OnIrqsCleared();
            posted = PostAsyncFrame(nullptr, 6, chain_rx_scratch_);  // 2 (stat) + 4 (irq_flags).
            next = DrainState::kChainIrqRsp;
            break;
        default:
            return false;  // Not a chain wait state; nothing to post.
    }
    if (!posted) {
        irq_chain_errors = irq_chain_errors + 1;
        AbortChainFromIsr();
        return false;
    }
    drain_state_ = next;
    return true;
}

void LR2021::StartChainSegment() {
    // Caller has claimed drain_state_ (any value is about to be overwritten) and stamped the slot
    // timestamp. Runs in GPIO HWI or SPI SWI.
    chain_start_ms_ = get_time_since_boot_ms();
    slow_request_held_ = false;
    slow_request_holds_ = 0;
    drain_state_ = DrainState::kChainFifoWait;
    if (!IsBusy()) {
        PostChainFrame();
    } else {
        // Chip mid-BUSY pulse (e.g. tail of a stolen command): the falling edge posts the frame.
        ArmBusyInterrupt();
    }
}

void LR2021::HandleIrqLine() {
    // GPIO HWI (0xC0): budget a few microseconds. Thread-side drain transitions are HwiP-guarded and
    // the SPI SWI cannot preempt an HWI, so drain_state_ reads here are stable snapshots -- with one
    // benign exception: this HWI can land mid-way through a loop-drain SWI completion, but the steal
    // precondition (!AsyncInFlight()) is only true after that SWI has already raised NSS.
    if (abort_requested_ || spi_handle_ == nullptr) {
        return;
    }
    if (!IrqLineHigh()) {
        // Stale latched edge: the GPIO module's EVFLAGS latch outlives the chip-side line. GPIO HWIs
        // sit at the LOWEST NVIC priority (ti_drivers_config.c GPIO intPriority = ~0), so RF-core /
        // SPI HWIs (0xa0) can delay this dispatch long enough for the loop drain to run its clear
        // tail (dropping the line) and drain the FIFO below the threshold. Starting a chain here
        // would blind-read 154 bytes from a FIFO that may hold fewer, popping the read pointer past
        // the write pointer and tearing the stream.
        irq_stale_edges = irq_stale_edges + 1;
        return;
    }
    if (sync_bus_.owned()) {
        // A synchronous command holds the bus from its request frame to its response frame: a chain frame between
        // them would take the response. ReleaseBus() retries this edge (the line stays latched).
        irq_drain_defer_sync = irq_drain_defer_sync + 1;
        skipped_edge_pending_ = true;
        return;
    }
    IrqDrainSlot& slot = irq_slots_[irq_slot_fill_idx_];
    if (slot.filled) {
        irq_drain_skip_slots = irq_drain_skip_slots + 1;
        return;
    }
    DrainState s = drain_state_;
    if (IsChainState(s)) {
        return;  // Chain already running; it re-checks the line at completion.
    }
    if (s != DrainState::kIdle) {
        // Loop drain active: steal it only when parked. A slow main loop would otherwise hold the bus while the
        // FIFO overflows.
        LR2021DrainSteal steal = LR2021ChainStealCheck(s, AsyncInFlight(), drain_fifo_level_);
        // A ReadRxFifo frame the main loop has not checked yet is checked here; a failed one is left to the loop.
        if (steal == LR2021DrainSteal::kBusy ||
            (s == DrainState::kFifoRead && !(async_ok_ && ChainStatOk(async_rx_buf_)))) {
            irq_drain_skip_busy = irq_drain_skip_busy + 1;
            // The line stays latched, so no second edge comes: retry instead of waiting for the main loop.
            skipped_edge_pending_ = LR2021ChainRetriesSkippedEdge(s);
            return;
        }
        if (s == DrainState::kClearFifoRsp && async_ok_ && (tail_rx_buf_[2] & kFifoIrqFlagsResyncMask)) {
            // The unparsed GetAndClearFifoIrqFlags readback holds the only copy of the FIFO sub-flags.
            fifo_overflow_count = fifo_overflow_count + 1;
            fifo_overflow_pending = true;
        }
        if (steal == LR2021DrainSteal::kKeepRead) {
            kept_read_pending_ = true;
            irq_drain_kept_reads = irq_drain_kept_reads + 1;
        }
        // Stolen: the next UpdateLR2021 pass parses a kept read and starts a fresh drain. If the steal
        // dropped a pending read-response, the chip discards it when the next command frame arrives
        // (pipelined protocol).
    }
    mlat_clear_dma::Disarm();  // Waits a few microseconds at most; StartChainSegment checks BUSY after it.
    irq_drain_count = irq_drain_count + 1;
    slot.timestamp_us = get_time_since_boot_us();
    StartChainSegment();
}

bool LR2021::HandLoopTailToChain() {
    // SPI completion SWI of a loop-drain frame; async_ok_ is set. With LR_IRQ latched no new edge can start a chain,
    // and a clear tail paced by a busy main loop lets the FIFO overflow: the chain runs the tail from here, then
    // restarts into a FIFO read if the line is high again.
    uintptr_t key = HwiP_disable();
    bool hand_over = !abort_requested_ &&
                     LR2021ChainTakesLoopTail(drain_state_, async_ok_ && ChainStatOk(async_rx_buf_), IrqLineHigh());
    if (hand_over) {
        kept_read_pending_ = true;
        irq_drain_kept_reads = irq_drain_kept_reads + 1;
        async_frames_ended_ = async_frames_posted_;
        chain_start_ms_ = get_time_since_boot_ms();
        busy_wait_start_ms_ = chain_start_ms_;
        slow_request_held_ = false;
        slow_request_holds_ = 0;
        drain_state_ = DrainState::kChainClearFifoWait;
        ArmBusyInterrupt();  // Before NSS rises, as in HandleChainFrameComplete().
        SetNSS(true);
    }
    HwiP_restore(key);
    return hand_over;
}

void LR2021::RetrySkippedEdge() {
    uintptr_t key = HwiP_disable();
    if (skipped_edge_pending_) {
        skipped_edge_pending_ = false;
        HandleIrqLine();
    }
    HwiP_restore(key);
}

void LR2021::HandleBusyFall() {
    // GPIO HWI (0xC0): fires only while armed: a chain frame is pending (post it), the MLAT sweep waits to post its
    // level request, its request was processed (post the answer) or its answer ended (post the FIFO read), or the
    // loop drain's FIFO read ended with MLAT on (arm the uDMA clear).
    DisarmBusyInterrupt();
    if (abort_requested_) {
        AbortChainFromIsr();
        return;
    }
    switch (drain_state_) {
        case DrainState::kChainFifoWait:
        case DrainState::kChainClearFifoWait:
        case DrainState::kChainClearFifoRspWait:
        case DrainState::kChainIrqCmdWait:
        case DrainState::kChainIrqRspWait:
            PostChainFrame();
            break;
        default:
            if (level_request_on_busy_fall_) {
                level_request_on_busy_fall_ = false;
                TryLevelRequest();
                break;
            }
            if (level_answer_on_busy_fall_) {
                // The MLAT sweep's GetRxFifoLevel request was processed: post its answer frame.
                level_answer_on_busy_fall_ = false;
                if (drain_state_ == DrainState::kLevelRspWait && spi_handle_ != nullptr && !sync_bus_.owned()) {
                    PostLevelAnswer();
                }
                break;
            }
            if (level_answer_done_on_busy_fall_) {
                // The MLAT sweep's level answer ended: post the FIFO read, or hand the answer to the loop with the
                // bus left to the uDMA clear.
                level_answer_done_on_busy_fall_ = false;
                if (drain_state_ != DrainState::kLevelRsp) {
                    break;
                }
                mlat_clear_dma::Disarm();  // After a clear started below: it has ended (BUSY fell).
                if (mlat_capture::PinHigh() && level_clears_ < kMaxLevelClears && !abort_requested_ &&
                    !sync_bus_.owned()) {
                    // An edge came while the uDMA clear was off: its clear goes first (the uDMA starts it at once),
                    // then the FIFO read from the BUSY fall that ends the clear.
                    level_clears_++;
                    level_answer_done_on_busy_fall_ = true;
                    ArmBusyInterrupt();
                    ArmMlatClear();
                    break;
                }
                if (!FifoReadFromLevelAnswer()) {
                    async_done_ = true;
                    if (!abort_requested_ && !sync_bus_.owned()) {
                        ArmMlatClear();
                    }
                }
                break;
            }
            if (mlat_arm_on_busy_fall_) {
                // The loop drain's FIFO read ended and BUSY fell: the bus is free until the next frame.
                mlat_arm_on_busy_fall_ = false;
                if (drain_state_ == DrainState::kFifoRead || drain_state_ == DrainState::kDataReady) {
                    ArmMlatClear();
                }
            }
            break;  // Disarmed late / state already advanced (thread assist): nothing to do.
    }
}

void LR2021::HandleChainFrameComplete() {
    // SPI completion SWI, chain in-flight states only. async_ok_ was set by the caller (SPICallback).
    // Budget: a few microseconds -- shares the non-preemptive SWI band with the UAT RF deadline.
    if (abort_requested_) {
        AbortChainFromIsr();
        return;
    }
    DrainState next_wait;
    switch (drain_state_) {
        case DrainState::kChainFifoRead: {
            IrqDrainSlot& slot = irq_slots_[irq_slot_fill_idx_];
            if (!async_ok_ || !ChainStatOk(slot.buf)) {
                irq_chain_errors = irq_chain_errors + 1;
                AbortChainFromIsr();
                return;
            }
            slot.len = kIrqDrainThresholdBytes;
            slot.rssi_valid = false;
            if (chain_rssi_ok()) {
                // The next frame pair brings this read's levels: the thread waits for them.
                slot.rssi_pending = true;
                chain_rssi_slot_ = irq_slot_fill_idx_;
            }
            slot.filled = true;  // Written last; the thread reads filled before len/buf.
            irq_slot_fill_idx_ = (irq_slot_fill_idx_ + 1) % kNumIrqDrainSlots;
            next_wait = DrainState::kChainClearFifoWait;
            break;
        }
        case DrainState::kChainClearFifo:
            // Stat in an opcode frame reflects the previous command (the FIFO read): already validated.
            next_wait = DrainState::kChainClearFifoRspWait;
            break;
        case DrainState::kChainClearFifoRsp: {
            // GetAndClearFifoIrqFlags readback: the only place the FIFO overflow sub-flag is
            // observable on the chain path. Single-byte inspection, within the SWI budget.
            const uint8_t rssi_slot = chain_rssi_slot_;
            const uint8_t* rsp = rssi_slot < kNumIrqDrainSlots ? irq_slots_[rssi_slot].rssi_rsp : chain_rx_scratch_;
            if (!async_ok_ || !ChainStatOk(rsp)) {
                irq_chain_errors = irq_chain_errors + 1;
                AbortChainFromIsr();
                return;
            }
            if (rssi_slot < kNumIrqDrainSlots) {
                irq_slots_[rssi_slot].rssi_valid = true;
                EndChainRssiWait();
            }
            if (rsp[2] & kFifoIrqFlagsResyncMask) {
                // Full/Overflow/Underflow may have torn the stream. The chain never reads the FIFO
                // level, so the Full sub-flag is its only fullness signal (256 B is not a whole number of
                // packets: chain reads alone strand the last partial packet of a full FIFO). Flag for the
                // thread-level flush/realign in ADSBee::UpdateLR2021.
                fifo_overflow_count = fifo_overflow_count + 1;
                fifo_overflow_pending = true;
            }
            next_wait = DrainState::kChainIrqCmdWait;
            break;
        }
        case DrainState::kChainIrqCmd:
            next_wait = DrainState::kChainIrqRspWait;
            break;
        case DrainState::kChainIrqRsp: {
            // Final frame: the latched IRQ register (incl. kIrqRxFifo) is now clear, so the line
            // drops unless the FIFO has already re-crossed the threshold.
            if (!async_ok_ || !ChainStatOk(chain_rx_scratch_)) {
                irq_chain_errors = irq_chain_errors + 1;
                AbortChainFromIsr();
                return;
            }
            SetNSS(true);
            IrqDrainSlot& next_slot = irq_slots_[irq_slot_fill_idx_];
            if (IrqLineHigh() && !next_slot.filled && !abort_requested_) {
                // FIFO re-crossed the threshold during this chain (line re-latched after our clear):
                // go straight into another read. Same >= threshold guarantee as a fresh edge.
                irq_drain_restarts = irq_drain_restarts + 1;
                next_slot.timestamp_us = get_time_since_boot_us();
                StartChainSegment();
            } else {
                drain_state_ = DrainState::kIdle;
            }
            return;
        }
        default:
            return;  // Cancelled/raced: nothing to do.
    }
    if (!async_ok_) {
        irq_chain_errors = irq_chain_errors + 1;
        AbortChainFromIsr();
        return;
    }
    // Advance to the next frame: arm the BUSY falling-edge interrupt BEFORE raising NSS (BUSY cannot
    // rise until NSS does, so the edge is always catchable), then end the frame.
    drain_state_ = next_wait;
    ArmBusyInterrupt();
    SetNSS(true);
    busy_wait_start_ms_ = get_time_since_boot_ms();  // After NSS: it takes microseconds (lr2021_packet_end.hh).
}

LR2021::IrqDrainSlot* LR2021::NextFilledSlot() {
    IrqDrainSlot& slot = irq_slots_[irq_slot_parse_idx_];
    return slot.filled && !slot.rssi_pending ? &slot : nullptr;
}

void LR2021::ReleaseSlot() {
    ParseStat(UnpackU16(irq_slots_[irq_slot_parse_idx_].buf));
    irq_slots_[irq_slot_parse_idx_].rssi_valid = false;
    irq_slots_[irq_slot_parse_idx_].filled = false;
    irq_slot_parse_idx_ = (irq_slot_parse_idx_ + 1) % kNumIrqDrainSlots;
}
