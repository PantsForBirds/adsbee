#include "adsbee.hh"

#include <cstring>

#include <ti/devices/cc13x4_cc26x4/driverlib/aon_batmon.h>
#include <ti/devices/cc13x4_cc26x4/driverlib/ccfgread.h>
#include <ti/devices/cc13x4_cc26x4/driverlib/osc.h>
#include <ti/devices/cc13x4_cc26x4/driverlib/sys_ctrl.h>
#include <ti/devices/cc13x4_cc26x4/driverlib/watchdog.h>
#include <ti/drivers/GPIO.h>
#include <ti/drivers/Power.h>
#include <ti/drivers/dpl/ClockP.h>
#include <ti/drivers/dpl/HwiP.h>
#include <ti/drivers/power/PowerCC26XX.h>

#include "buffer_utils.hh"
#include "comms.hh"
#include "cycle_counter.hh"
#include "gnss/gnss_rx_position.hh"
#include "gnss_receiver.hh"
#include "led.hh"
#include "object_dictionary.hh"
#include "sync_policy.hh"
#include "mlat/mlat_capture.hh"
#include "mlat/mlat_clear_dma.hh"
#include "packet_decoder.hh"
#include "sub_ghz_radio.hh"
#include "mlat_time_sync.hh"
#include "sub_ghz_packet_decoder.hh"
#include "utils/watchdog_timeout.hh"

ADSBee::ADSBee(ADSBeeConfig config) : lr2021(config.lr2021_config), config_(config) {
    aircraft_dictionary.SetAddressParityCorrection(true);
}

// Set from the SYNC rising-edge ISR; cleared in EnterSyncSleep() once SYNC has dropped. The level
// fallback in SyncSleepRequested() covers the cases where no edge ever fires (SYNC already high at
// boot) or the interrupt is momentarily disarmed.
static volatile bool sync_sleep_requested_ = false;

// SYNC line ISR, armed for a RISING edge while awake and a FALLING edge while asleep (CC26XX/CC13x4
// GPIO interrupts are edge-only). Reads the live pin level rather than trusting the armed edge, so
// stale latched EVFLAGS events and bounces are benign, and re-running the handoff is idempotent.
//
// SYNC high: performs the time-critical half of sync sleep -- the electrical handoff of the shared
// LR2021 bus to the external host -- within microseconds of the edge, even if an SPI transfer is in
// flight (the DMA completes internally against the un-muxed pins). Everything here is GPIO register
// work and volatile stores, all HWI-safe. The graceful half (draining output, suspending peripherals,
// STANDBY) runs from the main loop via SyncSleepRequested().
//
// SYNC low: nothing to do -- its only job is waking the MCU from STANDBY; execution resumes right
// after the PowerCC26XX_standbyPolicy() call in EnterSyncSleep().
static void SyncLineCallback(uint_least8_t /*index*/) {
    if (GPIO_read(bsp.kSyncPin) == 1) {
        sync_sleep_requested_ = true;
        adsbee.lr2021.RequestAbort();       // Unwind any in-progress command sequence at the next boundary.
        adsbee.lr2021.TristateInterface();  // Release NSS/ENABLE/SCLK/PICO to the host immediately.
        mlat_clear_dma::Disarm();           // No uDMA clear after the handoff (waits for one in progress).
    }
}

// Periodic wake so EnterSyncSleep() can feed the watchdog and look at SYNC. The wake alone is enough, so the callback
// is empty.
static ClockP_Struct sync_sleep_wake_clock_struct;
static void SyncSleepWakeCallback(uintptr_t /*arg*/) {}

// LR2021 IRQ line (LR2021 DIO6 -> LR_IRQ pin) rising edge: the RX FIFO crossed its high threshold.
// Kicks the ISR-paced drain chain (lr2021_irq_drain.cpp). GPIO HWI context; all GPIO callbacks share
// one HWI vector, so this never races SyncLineCallback or LRBusyLineCallback.
static void LRIrqLineCallback(uint_least8_t /*index*/) { adsbee.lr2021.HandleIrqLine(); }

// LR_BUSY falling edge ("chip ready"): armed only while the drain chain has a frame pending; posts it.
static void LRBusyLineCallback(uint_least8_t /*index*/) { adsbee.lr2021.HandleBusyFall(); }

uint32_t ADSBee::SyncPinConfig(bool asleep) const {
    return GPIO_CFG_INPUT_INTERNAL | (asleep ? GPIO_CFG_IN_INT_FALLING : GPIO_CFG_IN_INT_RISING) |
           (board_has_sync_pull_down_ ? GPIO_CFG_PULL_NONE_INTERNAL : GPIO_CFG_PULL_DOWN_INTERNAL);
}

void ADSBee::DetectBoardSyncPullDown() {
    SettingsManager::DeviceInfo device_info;
    settings_manager.GetDeviceInfo(device_info);
    board_has_sync_pull_down_ = ::BoardHasSyncPullDown(device_info);

    // Part number + revision letter, printable characters only (erased flash reads 0xFF).
    char part[SettingsManager::DeviceInfo::kPartCodePartNumberLen + 2] = {0};
    for (uint16_t i = 0; i < sizeof(part) - 1; i++) {
        char c = device_info.part_code[i];
        part[i] = (c >= 0x20 && c < 0x7F) ? c : '?';
    }
    CONSOLE_INFO("ADSBee::Init", "Part %s: %s.", part,
                 board_has_sync_pull_down_ ? "m1421 rev D or later, SYNC internal pull-down off (board pull-down R5)"
                                           : "not an m1421 rev D or later, SYNC internal pull-down on");
}

bool ADSBee::Init() {
    // Pick the SYNC pull from the board revision, overriding the SysConfig default set by Board_init().
    DetectBoardSyncPullDown();
    GPIO_setConfig(bsp.kSyncPin, SyncPinConfig(false));
    // Arm SYNC before touching the LR2021 so a host asserting SYNC mid-init gets the bus promptly. Clear any
    // stale edge first: neither GPIO_setConfig nor GPIO_enableInt clears EVFLAGS.
    GPIO_setCallback(bsp.kSyncPin, SyncLineCallback);
    GPIO_clearInt(bsp.kSyncPin);
    GPIO_enableInt(bsp.kSyncPin);
    // Seed the LR2021 interface enable from the persisted setting (loaded before adsbee.Init() in
    // main()) so a device saved with AT+LR_ENABLE=0 parks the bus on the first receiver config instead
    // of briefly initializing the chip and driving the bus before SettingsManager::Apply() runs.
    lr2021_enabled_ = settings_manager.settings.lr2021_enabled;
    if (SyncSleepRequested()) {
        CONSOLE_INFO("ADSBee::Init", "SYNC high at boot: LR2021 bus left released, sleeping.");
    }
    return ApplyReceiverConfig();  // Leaves the bus released while SYNC is high.
}

bool ADSBee::SyncSleepRequested() { return sync_sleep_requested_ || GPIO_read(bsp.kSyncPin) == 1; }

bool ADSBee::SetRx1090Enabled(bool enabled) {
    if (enabled == rx_1090_enabled_) {
        return true;  // No change (also keeps SettingsManager::Apply() from re-initing a live radio).
    }
    rx_1090_enabled_ = enabled;
    bool success = ApplyReceiverConfig();  // Honors the flag: powers the LR2021 down or brings it up.
    if (!enabled) {
        // Discard any packets the IRQ-paced drain chain staged before the teardown, so stale traffic
        // doesn't surface when reception is re-enabled later.
        while (lr2021.NextFilledSlot() != nullptr) {
            lr2021.ReleaseSlot();
        }
    }
    return success;
}

bool ADSBee::SetLR2021Enabled(bool enabled) {
    if (enabled == lr2021_enabled_) {
        return true;  // No change (also keeps SettingsManager::Apply() from re-initing a live radio).
    }
    lr2021_enabled_ = enabled;
    bool success = ApplyReceiverConfig();  // Honors the flag: parks the bus or re-drives + re-inits.
    if (!enabled) {
        // Discard any packets the IRQ-paced drain chain staged before the teardown, so stale traffic
        // doesn't surface when the interface is re-enabled later.
        while (lr2021.NextFilledSlot() != nullptr) {
            lr2021.ReleaseSlot();
        }
    }
    return success;
}

void ADSBee::StartMlat() {
    if (LR2021::IsOokDF17PreambleMode(r1090_preamble_mode_)) {
        return;
    }
    if (!lr2021.ConfigMlatSources(true)) {
        CONSOLE_ERROR("ADSBee::StartMlat", "LR2021 refused the MLAT sync event setup; packets stay unstamped.");
        return;
    }
    mlat_capture::Start();
    RestartMlatTimebase();
    mlat_clear_dma::Start(lr2021.mlat_clear_frame());
    mlat_sweep_timer::Start([]() { adsbee.lr2021.TimedLevelRequestDue(); });
    lr2021.SetMlatSweepEnabled(true);
    mlat_active_ = true;
}

void ADSBee::StopMlat() {
    mlat_clear_dma::Stop();
    mlat_sweep_timer::Stop();
    lr2021.SetMlatSweepEnabled(false);  // Before the timer stops: the sweep reads it.
    mlat_capture::Stop();
    mlat_active_ = false;
}

void ADSBee::RestartMlatTimebase() {
    // Count from the system time, and never backwards: the capture timer stops in sync sleep.
    const uint64_t now_us = get_time_since_boot_us();
    const uint64_t system_ticks = now_us * MlatTimebase::kTicksPerUs;
    const uint64_t ticks = system_ticks > mlat_timebase_.ticks() ? system_ticks : mlat_timebase_.ticks() + 1;
    mlat_timebase_.Start(mlat_capture::Counter(), static_cast<uint32_t>(now_us), ticks);
    mlat_pairer_.Break(ticks);
    mlat_clock_was_crystal_ = false;
    rat_offset_seeded_ = false;
}

void ADSBee::PollMlat() {
    // Ring first, then the counter: every capture is then older than the counter value it is extended against.
    static uint32_t captures[mlat_capture::kRingLen];  // Static: too large for the stack on every pass.
    bool overrun = false;
    const uint16_t num_captures = mlat_capture::Read(captures, &overrun);
    if (!mlat_timebase_.Update(mlat_capture::Counter(), static_cast<uint32_t>(get_time_since_boot_us()))) {
        mlat_timebase_restarts++;
        RestartMlatTimebase();
    }
    const bool clock_is_crystal = mlat_capture::ClockIsCrystal();
    if (overrun) {
        mlat_capture_overruns++;
    }
    // A capture is extended to 64 bits correctly only when it is younger than one counter period, and it is a
    // timestamp only while the 48 MHz crystal clocks the timer.
    if (overrun || !clock_is_crystal || !mlat_clock_was_crystal_ ||
        mlat_timebase_.gap_ticks() > MlatPairer::kStaleTicks) {
        mlat_pairer_.Break(mlat_timebase_.ticks());
    } else {
        for (uint16_t i = 0; i < num_captures; i++) {
            mlat_pairer_.AddEdge(mlat_timebase_.Extend(captures[i]));
        }
    }
    mlat_clock_was_crystal_ = clock_is_crystal;
}

uint16_t ADSBee::PairMlatSweep(uint16_t num_packets, uint64_t* stamps, bool* stamped) {
    PollMlat();
    const LR2021::MlatSweep& lr_sweep = lr2021.mlat_sweep();
    if (num_packets > 0 && (lr_sweep.clear_tail_ran || lr2021.drain_fifo_was_full() || lr2021.fifo_overflow_pending)) {
        // The FIFO ran deep or lost bytes: sync events and packets may not match up.
        mlat_pairer_.Break(mlat_timebase_.ticks());
        mlat_pairer_.CountUnpaired(num_packets);
        return 0;
    }
    MlatPairer::Sweep sweep;
    sweep.level_request_ticks = mlat_timebase_.Extend(lr_sweep.level_request_counter);
    sweep.level_answer_ticks = mlat_timebase_.Extend(lr_sweep.level_answer_counter);
    return mlat_pairer_.Pair(sweep, num_packets, mlat_timebase_.ticks(), stamps, stamped);
}

void ADSBee::StartLR2021Sweep(uint32_t now_us) {
    // Kick a drain sweep off when idle and the sweep interval has passed. With MLAT timestamps the sweep is paced
    // faster, and its level request waits for a fresh sync event's packet to be surely in the FIFO.
    const uint32_t sweep_interval_us = mlat_active_ ? kMlatSweepIntervalUs : kLR2021SweepIntervalUs;
    if (!lr2021.DrainIdle() || now_us - lr2021_drain_start_us_ < sweep_interval_us) {
        return;
    }
    if (mlat_active_ && mlat_pairer_.HasYoungEdge(mlat_timebase_.ticks())) {
        // Held by a young edge: start the sweep now with its level request timed for when the edge has aged (at most
        // kHereTicks from now). A timer interrupt sends it; the loop does not wait.
        const uint32_t now_counter = mlat_capture::Counter();
        const uint64_t left = mlat_pairer_.YoungEdgeTicksLeft(mlat_timebase_.ExtendForward(now_counter));
        if (left > 0) {
            if (left <= mlat_sweep_timer::kMaxTicks && lr2021.StartRxDrainAt(now_counter + left)) {
                mlat_sweep_timer::Fire(static_cast<uint32_t>(left));
                lr2021_drain_start_us_ = now_us;
                mlat_timed_sweeps++;
            }
            return;
        }
    }
    if (lr2021.StartRxDrain()) {
        lr2021_drain_start_us_ = now_us;
    }
}

void ADSBee::BreakMlat(uint16_t num_packets) {
    if (!mlat_active_) {
        return;
    }
    PollMlat();
    mlat_pairer_.Break(mlat_timebase_.ticks());
    mlat_pairer_.CountUnpaired(num_packets);
}

void ADSBee::BeginDirectLR2021Access() {
    GPIO_disableInt(bsp.kLR2021IrqPin);
    GPIO_disableInt(bsp.kLR2021BusyPin);
    StopMlat();  // No uDMA clear on the bus; EndDirectLR2021Access() restarts it.
}

bool ADSBee::EndDirectLR2021Access() {
    // The caller may have left the chip in any state, so run the full bring-up. A bare RX re-arm could leave an
    // unconfigured chip reporting healthy while receiving nothing.
    return ApplyReceiverConfig();
}

bool ADSBee::ApplyReceiverConfig() {
    StopMlat();  // The LR2021 is reset below; ApplyReceiverConfigInner() restarts MLAT on a configured chip.
    bool success = ApplyReceiverConfigInner();
    receiver_config_ok_ = success;
    if (!success) {
        lr2021_config_fail_count++;
    } else {
        receiver_start_temperature_c_ = static_cast<int16_t>(AONBatMonTemperatureGetDegC());
    }
    // Restart the RX-health clocks on BOTH outcomes so retries are paced by the recovery backoff (a
    // failed bring-up self-heals via the health ladder in UpdateLR2021 instead of dying silently).
    uint32_t now_ms = get_time_since_boot_ms();
    lr2021_last_rx_ok_ms_ = now_ms;
    lr2021_last_recovery_ms_ = now_ms;
    lr2021_rearm_attempts_ = 0;
    return success;
}

bool ADSBee::ApplyReceiverConfigInner() {
    // Quiesce the LR2021 interrupt lines while the chip is reset/reconfigured: the IRQ line's meaning
    // is undefined until SetOokADSB re-routes it, and the BUSY interrupt must only ever be armed by an
    // active drain chain. (DeInit -> CancelAsync also disarms BUSY; this covers every path.)
    GPIO_disableInt(bsp.kLR2021IrqPin);
    GPIO_disableInt(bsp.kLR2021BusyPin);
    // The host owns the bus (SYNC high, including at boot) or AT+LR_ENABLE=0: leave every bus pin an input.
    // DeInit only writes the input pins' output latches and closes SPI. Nothing is driven before SYNC is low.
    const bool sync_high = SyncSleepRequested();
    switch (LR2021BusActionFor(sync_high, lr2021_enabled_, rx_1090_enabled_)) {
        case LR2021BusAction::kRelease:
            receiver_config_rejected_ = false;  // Down by choice; nothing is being retried.
            receiver_released_for_sync_ = sync_high;
            lr2021.DeInit();
            lr2021.TristateInterface();
            return true;
        case LR2021BusAction::kHoldReset:
            // 1090 RX disabled: drive NSS high and hold the chip in reset.
            receiver_config_rejected_ = false;
            receiver_released_for_sync_ = false;
            lr2021.RestoreInterface();
            lr2021.DeInit();
            return true;
        case LR2021BusAction::kConfigure:
            break;
    }
    receiver_released_for_sync_ = false;
    lr2021.RestoreInterface();  // NSS high, NRESET low; SPI_open in Init() muxes SCLK/PICO.
    // Reconfigure from a clean hardware reset every time. The LR2021's RF/AGC/detector calibration
    // must be set up from standby (kStdbyRC); reconfiguring while the radio is in continuous RX
    // leaves it demodulating but never validating. DeInit()+Init() reproduces the exact known-good
    // boot sequence (reset -> kStdbyRC) before configuring, for both boot and live AT changes.
    //
    // On CMD_PERR (the chip rejected a config parameter), hard-reset and retry the same config kConfigPErrRetries
    // more times, since a chip in a bad state can also cause it. If every try fails, the receiver stays in reset
    // and the health ladder retries the same config with a doubling backoff (OnReceiverConfigRejected). Other
    // failures (no SPI answer, BUSY stuck) use the ordinary backoff.
    const uint8_t perr_retries = RejectedConfigIsCurrent() ? 0 : kConfigPErrRetries;
    for (uint8_t attempt = 0;; attempt++) {
        lr2021.DeInit();  // Safe even if never inited (SPI_close is guarded).
        if (!lr2021.Init()) {
            return false;
        }
        lr2021_rssi_levels_.Reanchor();  // The reset zeroed the chip's packet count.
        lr2021_fifo_align_.Reset();
        if (lr2021.SetOokADSB(r1090_preamble_mode_, r1090_gain_, r1090_rx_boost_)) {
            break;
        }
        if (lr2021.last_stat().command_status != LR2021::CommandStatus::kPErr) {
            return false;
        }
        lr2021_config_perr_count++;
        if (attempt >= perr_retries) {
            OnReceiverConfigRejected();
            return false;
        }
    }
    receiver_config_rejected_ = false;
    config_rejected_backoff_ms_ = 0;
    // Arm the LR2021 IRQ rising-edge interrupt now that the chip side is routing kIrqRxFifo to it.
    // Clear any stale latched edge first: neither GPIO_setConfig nor GPIO_enableInt clears EVFLAGS.
    // The BUSY callback is registered here too, but its interrupt stays disarmed until a chain frame
    // is pending.
    GPIO_setCallback(bsp.kLR2021IrqPin, LRIrqLineCallback);
    GPIO_setCallback(bsp.kLR2021BusyPin, LRBusyLineCallback);
    StartMlat();
    GPIO_clearInt(bsp.kLR2021IrqPin);
    GPIO_enableInt(bsp.kLR2021IrqPin);
    return true;
}

void ADSBee::OnReceiverConfigRejected() {
    if (RejectedConfigIsCurrent()) {
        // Retried by the health ladder and rejected again: back off further.
        config_rejected_backoff_ms_ = config_rejected_backoff_ms_ * 2 > kConfigRejectedBackoffMaxMs
                                          ? kConfigRejectedBackoffMaxMs
                                          : config_rejected_backoff_ms_ * 2;
    } else {
        // New rejection or changed config: log once and start at the shortest backoff.
        CONSOLE_ERROR("ADSBee::ApplyReceiverConfig",
                      "LR2021 rejected the receiver config (mode %s, gain %u, boost %u) with CMD_PERR on command "
                      "0x%04x, %u times with a hard reset before each retry. 1090 MHz receiver down; retrying the "
                      "same config with a backoff from %lu s up to %lu s.",
                      SettingsManager::kR1090PreambleModeStrs[r1090_preamble_mode_], r1090_gain_, r1090_rx_boost_,
                      lr2021.status_command_opcode(), static_cast<unsigned>(kConfigPErrRetries + 1),
                      (unsigned long)(kConfigRejectedBackoffMinMs / 1000),
                      (unsigned long)(kConfigRejectedBackoffMaxMs / 1000));
        rejected_mode_ = r1090_preamble_mode_;
        rejected_gain_ = r1090_gain_;
        rejected_rx_boost_ = r1090_rx_boost_;
        config_rejected_backoff_ms_ = kConfigRejectedBackoffMinMs;
    }
    receiver_config_rejected_ = true;
    lr2021.DeInit();  // Hold the chip in reset: no half-configured receiver, no interrupts.
}

bool ADSBee::SetRxSubGHzEnabled(bool enabled) { return subg_radio.SetRxEnabled(enabled); }

bool ADSBee::RxSubGHzIsEnabled() const { return subg_radio.RxIsEnabled(); }

void ADSBee::SetR1090PreambleMode(SettingsManager::R1090PreambleMode mode) {
    if (mode >= SettingsManager::kNumR1090PreambleModes) {
        // Guard against a corrupted value indexing kR1090PreambleModeStrs (mirrors SubGHzRadio::SetMode).
        mode = SettingsManager::kR1090PreambleModeModeS;
    }
    r1090_preamble_mode_ = mode;
    ApplyReceiverConfig();
}

void ADSBee::SetR1090Gain(uint8_t gain_step) {
    r1090_gain_ = gain_step;
    ApplyReceiverConfig();
}

void ADSBee::SetR1090RxBoost(uint8_t rx_boost) {
    r1090_rx_boost_ = rx_boost;
    ApplyReceiverConfig();
}

void ADSBee::EnterSyncSleep() {
    // Disarm the rising-edge interrupt while we reconfigure the pin for wake. The time-critical bus
    // handoff has already run in SyncLineCallback (or is redone idempotently below, for the level-poll
    // entry path where no edge ever fired, e.g. SYNC already high at boot).
    GPIO_disableInt(bsp.kSyncPin);

    CONSOLE_INFO("ADSBee::EnterSyncSleep", "SYNC asserted; powering down LR2021 and entering STANDBY.");

    // Disarm the LR2021 interrupt lines for the handoff: an enabled DIO interrupt is automatically a
    // STANDBY wake source on CC13x4, so host bus traffic wiggling LR_IRQ/BUSY during sync sleep would
    // wake the MCU continuously. Re-armed by ApplyReceiverConfig() on wake. Any filled drain slots
    // survive and are parsed after wake.
    GPIO_disableInt(bsp.kLR2021IrqPin);
    GPIO_disableInt(bsp.kLR2021BusyPin);

    StopMlat();  // The capture timer blocks STANDBY.

    // Finish powering the external radio down. The ISR already tri-stated the bus; DeInit()'s enable-low
    // write is then a harmless DOUT update on an input pin, and SPI_close leaves SCLK/PICO hi-Z (their
    // SysConfig not-in-use configs are inputs). ApplyReceiverConfig() below re-runs the exact boot
    // sequence on wake.
    lr2021.DeInit();

    // Re-assert the tri-state (idempotent): covers the poll-path entry where SyncLineCallback never ran.
    // On wake, ApplyReceiverConfigInner() re-drives NSS/ENABLE via RestoreInterface() — but only when
    // the LR2021 interface is enabled, so a device with AT+LR_ENABLE=0 keeps the bus parked.
    lr2021.TristateInterface();

    // Re-arm SYNC (DIO_5) as the STANDBY wake source on a FALLING edge (SYNC going low). CC26XX/CC13x4
    // hardware does not support level-triggered GPIO interrupts, so an edge is the only option. The
    // lost-edge race (host drops SYNC between the GPIO_read below and entering STANDBY) is closed by
    // reading SYNC with interrupts masked right before the policy: the edge then stays a pending NVIC
    // interrupt, the policy's WFI returns immediately, and the loop re-reads LOW and exits. Clear any stale
    // edge first (setConfig/enableInt don't clear EVFLAGS). SyncPinConfig() picks the pull for the board
    // revision.
    GPIO_setConfig(bsp.kSyncPin, SyncPinConfig(true));
    GPIO_setCallback(bsp.kSyncPin, SyncLineCallback);
    GPIO_clearInt(bsp.kSyncPin);
    GPIO_enableInt(bsp.kSyncPin);
    LogBusPins("sleep");

    // Let the console line go fully idle before sampling constraints below. UART2 holds
    // PowerCC26XX_DISALLOW_STANDBY from the start of a TX until its EOT interrupt, which lands after the
    // last stop bit -- and console output is queued asynchronously in a TX ring. Without this the
    // CONSOLE_INFO above guarantees a spurious "STANDBY blocked" report on every sleep cycle.
    comms_manager.DrainConsoleTx();

    // On CC13x4 an enabled DIO interrupt is automatically a STANDBY wake source (the GPIO driver routes
    // PAD events to MCU WU1 at init), so no explicit AON/IOC wakeup config is needed.
    //
    // PowerCC26XX_standbyPolicy() is what performs the constraint-checked WFI/IDLE/STANDBY transition,
    // but it short-circuits and returns immediately unless the GLOBAL power policy is enabled
    // (PowerCC26X2_nortos.c: `if (!PowerCC26X2_module.enablePolicy) return;` is its first statement),
    // and main.cpp deliberately disables the policy at boot for debugger stability. Without the enable
    // below the loop is a pure busy-spin that never sleeps at all. Scope the enable to the sleep loop
    // and restore the caller's setting on wake, so the rest of the firmware keeps running with the
    // policy off. Power_disablePolicy() returns the previous state, so it doubles as the read.
    bool policy_was_enabled = Power_disablePolicy();
    Power_enablePolicy();

    // The watchdog stops in STANDBY, but runs in IDLE, where the policy can stay while something holds a power
    // constraint. A watchdog reset with SYNC high starts the ROM bootloader, so wake at half the timeout to feed it.
    // With the watchdog off it still wakes every 500 ms, in case a SYNC edge was missed.
    ClockP_Params wake_clock_params;
    ClockP_Params_init(&wake_clock_params);
    wake_clock_params.period = SyncSleepWakePeriodMs(watchdog_timeout_sec_) * 1000 / ClockP_getSystemTickPeriod();
    wake_clock_params.startFlag = true;
    ClockP_Handle wake_clock_handle = ClockP_construct(&sync_sleep_wake_clock_struct, SyncSleepWakeCallback,
                                                       wake_clock_params.period, &wake_clock_params);

    // Re-check SYNC in a loop because the policy can return from a plain WFI/IDLE (e.g. a pending ClockP
    // tick) without having reached STANDBY, or while a power constraint is still momentarily held (e.g. a
    // UART/SPI transfer draining). The caller must have quiesced the persistent constraint holders (the
    // SubGHz RF core and the console UART RX) first, or the policy will never descend to STANDBY. It must
    // also have stopped any ClockP firing every ~1 ms or faster (the LED clock), or the policy stays in IDLE
    // without holding a constraint, which the warning below can't see.
    //
    // Constraint diagnostics: a briefly-held constraint (the CONSOLE_INFO above draining, an SPI transfer
    // finishing) clears on its own and is not worth reporting, so only start complaining once STANDBY has
    // been blocked continuously for kConstraintGraceMs, then repeat at kConstraintRepeatMs so a genuinely
    // stuck holder keeps reporting without flooding the console.
    static constexpr uint32_t kConstraintGraceMs = 250;
    static constexpr uint32_t kConstraintRepeatMs = 1000;
    uint32_t unblocked_timestamp_ms = get_time_since_boot_ms();
    uint32_t next_warning_timestamp_ms = unblocked_timestamp_ms + kConstraintGraceMs;
    // Sleep length and policy returns, reported on wake. Thousands of returns per second mean something keeps
    // the policy in IDLE.
    uint32_t sleep_start_timestamp_ms = unblocked_timestamp_ms;
    uint32_t policy_returns = 0;
    while (GPIO_read(bsp.kSyncPin) == 1) {
        uint32_t constraint_mask = Power_getConstraintMask();
        uint32_t timestamp_ms = get_time_since_boot_ms();
        if (!(constraint_mask & (1u << PowerCC26XX_DISALLOW_STANDBY))) {
            unblocked_timestamp_ms = timestamp_ms;
            next_warning_timestamp_ms = timestamp_ms + kConstraintGraceMs;
        } else if (static_cast<int32_t>(timestamp_ms - next_warning_timestamp_ms) >= 0) {
            // Report the LF clock state alongside the mask. Power_init() takes DISALLOW_STANDBY pending
            // the SCLK_LF switch and only releases it once the LF clock actually reaches RCOSC_LF or
            // XOSC_LF, so a CCFG that asks for LF XOSC (option 2) on a board whose 32.768 kHz crystal
            // is absent or not oscillating pins this constraint from boot forever. lf_src is the live
            // OSC_{RCOSC,XOSC}_{HF,LF} value; ccfg_lf is the configured CCFG SCLK_LF_OPTION.
            CONSOLE_WARNING("ADSBee::EnterSyncSleep",
                            "STANDBY blocked for %lums; constraint mask = 0x%lx, lf_src = %lu, ccfg_lf = %lu.",
                            (unsigned long)(timestamp_ms - unblocked_timestamp_ms), (unsigned long)constraint_mask,
                            (unsigned long)OSCClockSourceGet(OSC_SRC_CLK_LF),
                            (unsigned long)CCFGRead_SCLK_LF_OPTION());
            next_warning_timestamp_ms = timestamp_ms + kConstraintRepeatMs;
            // The warning itself is a TX, which re-takes the very constraint we are reporting on. Drain
            // it so the next pass measures the real holder instead of confirming its own echo.
            comms_manager.DrainConsoleTx();
        }
        // Unmasked, the interrupt of an edge after this read would run at once and leave nothing to end STANDBY.
        const uintptr_t key = HwiP_disable();
        if (GPIO_read(bsp.kSyncPin) == 1) {
            PowerCC26XX_standbyPolicy();
        }
        HwiP_restore(key);
        policy_returns++;
        FeedWatchdog();
    }

    ClockP_stop(wake_clock_handle);
    ClockP_destruct(&sync_sleep_wake_clock_struct);
    if (!policy_was_enabled) {
        Power_disablePolicy();
    }

    LogBusPins("wake");
    // SYNC is low: restore the sleep-request interrupt, clear the request, and re-init the receiver. If SYNC goes
    // high during re-init, the ISR sets the flag again and the main loop re-enters sync sleep.
    GPIO_disableInt(bsp.kSyncPin);
    sync_sleep_requested_ = false;
    GPIO_setConfig(bsp.kSyncPin, SyncPinConfig(false));
    GPIO_clearInt(bsp.kSyncPin);
    GPIO_enableInt(bsp.kSyncPin);
    FeedWatchdog();

    CONSOLE_INFO("ADSBee::EnterSyncSleep", "SYNC released after %lums and %lu policy returns; re-initializing LR2021.",
                 (unsigned long)(get_time_since_boot_ms() - sleep_start_timestamp_ms), (unsigned long)policy_returns);
    // ApplyReceiverConfigInner() re-drives NSS/ENABLE via RestoreInterface() before Init()'s GPIO
    // writes — unless AT+LR_ENABLE=0, in which case it re-parks the bus without ever driving it
    // (calling RestoreInterface() here unconditionally would glitch RESET/NSS high on wake).
    ApplyReceiverConfig();
}

void ADSBee::LogBusPins(const char* when) {
    CONSOLE_INFO("ADSBee::EnterSyncSleep", "Bus pins at %s: NSS=%d NRESET=%d SCLK=%d PICO=%d POCI=%d BUSY=%d.", when,
                 GPIO_read(bsp.kLR2021CSPin), GPIO_read(bsp.kLR2021ResetPin), GPIO_read(bsp.kCoProSPICLKPin),
                 GPIO_read(bsp.kCoProSPIMOSIPin), GPIO_read(bsp.kCoProSPIMISOPin), GPIO_read(bsp.kLR2021BusyPin));
}

void ADSBee::FeedWatchdog() {
    if (WatchdogRunning()) {
        WatchdogIntClear();
    }
}

void ADSBee::FeedWatchdogInLongPass() {
    if (get_time_since_boot_ms() - last_update_timestamp_ms_ < kLongPassMaxMs) {
        FeedWatchdog();
    }
}

bool ADSBee::Update() {
    FeedWatchdog();
    last_update_timestamp_ms_ = get_time_since_boot_ms();
    UpdateLR2021();
    PruneAircraftDictionary();
    UpdateRxPosition();
    IngestAndForwardPackets();
    return true;
}

void ADSBee::UpdateRxPosition() {
    // Rate limiting.
    uint32_t timestamp_ms = get_time_since_boot_ms();
    if (timestamp_ms - last_rx_position_update_timestamp_ms_ < config_.rx_position_update_interval_ms) {
        return;
    }
    last_rx_position_update_timestamp_ms_ = timestamp_ms;

    // Update rx position based on selected position source. Note this only handles periodic automatic updates.
    // One-time changes are handled in AT comms.
    switch (rx_position.source) {
        case SettingsManager::RxPosition::PositionSource::kPositionSourceNone:
            // No position available.
            rx_position_available = false;
            break;
        case SettingsManager::RxPosition::PositionSource::kPositionSourceLowestAircraft: {
            // Use position of lowest aircraft in dictionary.
            // Make variables to write into since we can't bind directly to the packed struct members.
            uint32_t latitude_awb, longitude_awb;
            float heading_deg;
            int32_t gnss_altitude_ft, baro_altitude_ft, speed_kts;
            if (aircraft_dictionary.GetLowestAircraftPosition(latitude_awb, longitude_awb, gnss_altitude_ft,
                                                              baro_altitude_ft, heading_deg, speed_kts)) {
                rx_position.latitude_awb = latitude_awb;
                rx_position.longitude_awb = longitude_awb;
                rx_position.gnss_altitude_ft = gnss_altitude_ft;
                rx_position.baro_altitude_ft = baro_altitude_ft;
                rx_position.heading_deg = heading_deg;
                rx_position.speed_kts = speed_kts;
                rx_position_available = true;
            } else {
                // No valid aircraft position available. Don't update receiver position.
                rx_position_available = false;
            }
            break;
        }
        case SettingsManager::RxPosition::PositionSource::kPositionSourceGNSS:
            // Unavailable without a fresh fix (incl. receiver off or absent).
            rx_position_available = RxPositionFromGNSSFix(gnss_receiver.Snapshot(get_time_since_boot_ms()), rx_position);
            break;
        case SettingsManager::RxPosition::PositionSource::kPositionSourceFixed:
            // Fixed position is always available.
            rx_position_available = true;
            break;
        case SettingsManager::RxPosition::PositionSource::kPositionSourceAircraftMatchingICAO: {
            // Try to find the aircraft with the matching ICAO address in the dictionary.
            // Check both Mode S and UAT, and use the most recently seen aircraft if both exist.
            uint32_t mode_s_uid = Aircraft::ICAOToUID(rx_position.icao_address, Aircraft::kAircraftTypeModeS);
            ModeSAircraft* mode_s_aircraft = aircraft_dictionary.GetAircraftPtr<ModeSAircraft>(mode_s_uid, false);
            bool mode_s_valid = mode_s_aircraft && mode_s_aircraft->HasBitFlag(ModeSAircraft::kBitFlagPositionValid);

            uint32_t uat_uid = Aircraft::ICAOToUID(rx_position.icao_address, Aircraft::kAircraftTypeUAT);
            UATAircraft* uat_aircraft = aircraft_dictionary.GetAircraftPtr<UATAircraft>(uat_uid, false);
            bool uat_valid = uat_aircraft && uat_aircraft->HasBitFlag(UATAircraft::kBitFlagPositionValid);

            // Determine which aircraft to use based on validity and recency.
            Aircraft* selected_aircraft = nullptr;
            if (mode_s_valid && uat_valid) {
                // Both exist and have valid positions; use the most recently seen.
                if (mode_s_aircraft->last_message_timestamp_ms >= uat_aircraft->last_message_timestamp_ms) {
                    selected_aircraft = mode_s_aircraft;
                } else {
                    selected_aircraft = uat_aircraft;
                }
            } else if (mode_s_valid) {
                selected_aircraft = mode_s_aircraft;
            } else if (uat_valid) {
                selected_aircraft = uat_aircraft;
            }

            if (selected_aircraft) {
                rx_position.latitude_awb = selected_aircraft->latitude_awb;
                rx_position.longitude_awb = selected_aircraft->longitude_awb;
                rx_position.gnss_altitude_ft = selected_aircraft->gnss_altitude_ft;
                rx_position.baro_altitude_ft = selected_aircraft->baro_altitude_ft;
                rx_position.heading_deg = selected_aircraft->direction_deg;
                rx_position.speed_kts = selected_aircraft->speed_kts;
                rx_position_available = true;
            } else {
                // No aircraft found with the matching ICAO address or no valid position.
                rx_position_available = false;
            }
            break;
        }
        default:
            CONSOLE_ERROR("ADSBee::UpdateRxPosition", "Unknown Rx position source %d.",
                          static_cast<int>(rx_position.source));
    }

    // Update the aircraft dictionary's reference location. Clearing it when unavailable pauses Mode S
    // surface position decoding, which would otherwise resolve CPR against a stale or bogus reference.
    if (rx_position_available) {
        aircraft_dictionary.SetReferencePosition(rx_position.latitude_awb, rx_position.longitude_awb);
        aircraft_dictionary.SetReferenceAltitudeFt(rx_position.FilterAltitudeFt());
    } else {
        aircraft_dictionary.ClearReferencePosition();
    }
}

void ADSBee::SetWatchdogTimeoutSec(uint32_t timeout_sec) {
    // Clamp instead of failing, so that a corrupt or too short stored timeout never leaves the watchdog off.
    watchdog_timeout_sec_ = WatchdogTimeout::Clamp(timeout_sec);
    if (watchdog_timeout_sec_ != timeout_sec) {
        CONSOLE_WARNING("ADSBee::SetWatchdogTimeoutSec", "Timeout %lu s out of range; using %lu s.",
                        (unsigned long)timeout_sec, (unsigned long)watchdog_timeout_sec_);
    }

    WatchdogUnlock();
    if (watchdog_timeout_sec_ == 0) {
        WatchdogResetDisable();  // A started watchdog counts until the next reset, but no longer causes one.
    } else {
        WatchdogReloadSet(WatchdogTimeout::LoadValue(watchdog_timeout_sec_));
        WatchdogIntClear();     // Forget a first timeout under the old setting.
        WatchdogStallEnable();  // Stop while a debugger halts the CPU.
        WatchdogResetEnable();
        if (!WatchdogRunning()) {
            WatchdogEnable();
        }
    }
    WatchdogLock();
}

bool ADSBee::RestartedByWatchdog() { return SysCtrlResetSourceGet() == RSTSRC_WARMRESET; }

void ADSBee::Reboot() {
    CONSOLE_INFO("ADSBee::Reboot", "Rebooting.");
    // Console output is queued asynchronously; get it (and any pending AT response) onto the wire before the reset.
    comms_manager.DrainConsoleTx();
    lr2021.DeInit();
    SysCtrlSystemReset();
}

/**
 * Private Functions
 */

void ADSBee::IngestAndForwardPackets() {
    // Ingest new Mode S packets into dictionary and report them.
    DecodedModeSPacket decoded_packet;
    // Explicitly count the number of packets to process so that we don't get stuck in this loop if the decoder
    // keeps outputting packets.
    uint16_t num_decoded_mode_s_packets = packet_decoder.decoded_mode_s_packet_out_queue.Length();
    aircraft_dictionary.LimitAddressParityCorrection(
        packet_decoder.receiver_busy || num_decoded_mode_s_packets + packet_decoder.raw_mode_s_packet_queue.Length() >=
                                            kMaxBacklogForAddressParityCorrection
            ? 0
            : kMaxAddressParityCorrectionsPerPass);
    aircraft_dictionary.RecordSkippedCorrections(packet_decoder.two_bit_corrections_skipped);
    packet_decoder.two_bit_corrections_skipped = 0;
    for (uint16_t i = 0;
         i < num_decoded_mode_s_packets && packet_decoder.decoded_mode_s_packet_out_queue.Dequeue(decoded_packet);
         i++) {
        // CONSOLE_INFO("ADSBee::IngestAndForwardPackets", "\tdf=%d icao_address=0x%06x",
        // decoded_packet.downlink_format,
        //              decoded_packet.icao_address);

        if (aircraft_dictionary.IngestDecodedModeSPacket(decoded_packet)) {
            // Packet was used to update the dictionary or was silently ignored (but presumed to be valid).
            leds.FlashLED(bsp.k1090LEDPin, 10);
            // CONSOLE_INFO("ADSBee::IngestAndForwardPackets", "\taircraft_dictionary: %d aircraft",
            //              aircraft_dictionary.GetNumAircraft());
        }
        // Check for any new valid packets and push all decoded packets to the reporting queue, even if the aircraft
        // dictionary didn't know what to do with them.
        if (decoded_packet.is_valid) {
            lr2021_frames_since_valid_ = 0;  // Healthy stream: reset the validity watchdog.
            health.AddValidPacket(decoded_packet.downlink_format, decoded_packet.raw.sigs_dbm);
            // Counted, not logged: at high packet rates a per-packet CONSOLE_ERROR here floods the UART
            // TX ring and stalls the main loop -- the very thing that makes the queue overflow.
            if (comms_manager.mode_s_packet_reporting_queue.IsFull()) {
                comms_manager.mode_s_report_queue_ovf_count++;
            }
            comms_manager.mode_s_packet_reporting_queue.Enqueue(decoded_packet.raw);  // Overwrites oldest when full.
        }
    }

    // Sub-GHz packets carry radio timer ticks; move them to the Mode S time base. The radio timer and the MLAT timer
    // both run from the 48 MHz crystal, so their offset is fixed until either restarts. With MLAT active, a pair is
    // read every pass and the offset is the one read soonest after a radio timer tick edge (UpdateRatOffset()).
    uint16_t num_decoded_uat_adsb = sub_ghz_packet_decoder.decoded_uat_adsb_packet_out_queue.Length();
    uint16_t num_decoded_uat_uplink = sub_ghz_packet_decoder.decoded_uat_uplink_packet_out_queue.Length();
    uint16_t num_decoded_adsl = sub_ghz_packet_decoder.decoded_adsl_packet_out_queue.Length();
    MLATTimeSync sub_ghz_time_sync(MLATTimeSync::kMLATTicksPerRATTick);
    if (mlat_active_ || num_decoded_uat_adsb > 0 || num_decoded_uat_uplink > 0 || num_decoded_adsl > 0) {
        uintptr_t key = HwiP_disable();
        uint32_t rat_now = RF_getCurrentTime();
        uint32_t mlat_counter_now = mlat_active_ ? mlat_capture::Counter() : 0;
        uint64_t timestamp_us = get_time_since_boot_us();
        HwiP_restore(key);
        if (mlat_active_) {
            if (!mlat_clock_was_crystal_ || subg_radio.rf_open_count != rat_offset_rf_opens_) {
                rat_offset_seeded_ = false;
                rat_offset_rf_opens_ = subg_radio.rf_open_count;
            }
            uint32_t past_edge = UpdateRatOffset(rat_now, mlat_counter_now, &rat_offset_, &rat_offset_seeded_);
            // PollMlat() runs every main loop pass, well within one counter period.
            sub_ghz_time_sync.AddSyncPoint(rat_now, mlat_timebase_.ExtendForward(mlat_counter_now) - past_edge);
        } else {
            sub_ghz_time_sync.AddSyncPoint(rat_now, timestamp_us * MlatTimebase::kTicksPerUs);
        }
    }

    // Ingest decoded UAT ADS-B packets.
    DecodedUATADSBPacket decoded_uat_adsb_packet;
    for (uint16_t i = 0; i < num_decoded_uat_adsb &&
                         sub_ghz_packet_decoder.decoded_uat_adsb_packet_out_queue.Dequeue(decoded_uat_adsb_packet);
         i++) {
        decoded_uat_adsb_packet.raw.mlat_48mhz_64bit_counts = sub_ghz_time_sync.ToMLAT48MHzCounts(
            static_cast<uint32_t>(decoded_uat_adsb_packet.raw.mlat_48mhz_64bit_counts));
        aircraft_dictionary.IngestDecodedUATADSBPacket(decoded_uat_adsb_packet);
        aircraft_dictionary.RecordSubGHzMetrics(0, 1, 0, 0);
        if (!comms_manager.sub_ghz_packet_reporting_queue.Enqueue(decoded_uat_adsb_packet.raw)) {
            comms_manager.uat_report_queue_ovf_count++;  // Counted, not logged (see the Mode S queue above).
        }
    }

    // Ingest decoded ADS-L packets. They are reported in the same sub-GHz reporting queue, tagged by protocol.
    RawADSLPacket decoded_adsl_packet;
    for (uint16_t i = 0;
         i < num_decoded_adsl && sub_ghz_packet_decoder.decoded_adsl_packet_out_queue.Dequeue(decoded_adsl_packet);
         i++) {
        decoded_adsl_packet.mlat_48mhz_64bit_counts =
            sub_ghz_time_sync.ToMLAT48MHzCounts(static_cast<uint32_t>(decoded_adsl_packet.mlat_48mhz_64bit_counts));
        aircraft_dictionary.IngestADSLPacket(decoded_adsl_packet);
        aircraft_dictionary.RecordADSLMetrics(0, 1);
        if (!comms_manager.sub_ghz_packet_reporting_queue.Enqueue(decoded_adsl_packet)) {
            comms_manager.uat_report_queue_ovf_count++;  // Counted, not logged (see the Mode S queue above).
        }
    }

    // Ingest decoded UAT uplink packets. The raw packet has already been FEC-corrected in place by the
    // decoder, so downstream reporters (e.g. GDL90) can re-decode it without another correction pass.
    DecodedUATUplinkPacket decoded_uat_uplink_packet;
    for (uint16_t i = 0; i < num_decoded_uat_uplink &&
                         sub_ghz_packet_decoder.decoded_uat_uplink_packet_out_queue.Dequeue(decoded_uat_uplink_packet);
         i++) {
        decoded_uat_uplink_packet.raw.mlat_48mhz_64bit_counts = sub_ghz_time_sync.ToMLAT48MHzCounts(
            static_cast<uint32_t>(decoded_uat_uplink_packet.raw.mlat_48mhz_64bit_counts));
        aircraft_dictionary.RecordSubGHzMetrics(0, 0, 0, 1);
        if (!comms_manager.uat_uplink_packet_reporting_queue.Enqueue(decoded_uat_uplink_packet.raw)) {
            comms_manager.uat_report_queue_ovf_count++;  // Counted, not logged (see the Mode S queue above).
        }
    }
}

void ADSBee::PruneAircraftDictionary() {
    // Prune aircraft dictionary. Need to do this up front so that we don't end up with a negative timestamp delta
    // caused by packets being ingested more recently than the timestamp we take at the beginning of this function.
    uint32_t timestamp_ms = get_time_since_boot_ms();
    if (timestamp_ms - last_aircraft_dictionary_update_timestamp_ms_ > config_.aircraft_dictionary_update_interval_ms) {
        aircraft_dictionary.Update(timestamp_ms);
        for (uint16_t i = 0; i < AircraftDictionary::kNumCorrectionKinds; i++) {
            corrected_frames[i] += aircraft_dictionary.metrics.corrected_frames[i];
        }

        last_aircraft_dictionary_update_timestamp_ms_ = timestamp_ms;
        UpdateHealth(timestamp_ms);
    }
}

void ADSBee::UpdateHealth(uint32_t timestamp_ms) {
    const uint32_t totals[HealthMonitor::kNumCounters] = {
        lr2021.fifo_overflow_count + lr2021_fifo_full_count + packet_decoder.raw_queue_overflow_count,
        lr2021_rx_rearm_count + lr2021_rx_reconfig_count + lr2021_validity_reconfig_count + lr2021_config_fail_count,
        comms_manager.uart_tx_drop_count + comms_manager.mode_s_report_queue_ovf_count,
        subg_radio.rx_error_restart_count,
    };
    const uint32_t receiver_config = lr2021_enabled_ << 16 | rx_1090_enabled_ << 15 | r1090_preamble_mode_ << 8 |
                                     r1090_gain_ << 4 | r1090_rx_boost_;
    const AircraftDictionary::Metrics& metrics = aircraft_dictionary.metrics;
    health.Update(timestamp_ms, receiver_config, totals, metrics.raw_extended_squitter_frames,
                  metrics.valid_squitter_frames + metrics.valid_extended_squitter_frames,
                  metrics.valid_uat_adsb_frames + metrics.valid_uat_uplink_frames + metrics.valid_adsl_frames,
                  aircraft_dictionary.GetNumAircraft() >= AircraftDictionary::kMaxNumAircraft,
                  static_cast<uint16_t>(AONBatMonBatteryVoltageGet() * 1000 >> 8));  // 1/256 V.
}

HealthReport ADSBee::GetHealthReport() {
    HealthReport report;
    health.Fill(report);
    report.version_major = object_dictionary.kFirmwareVersionMajor;
    report.version_minor = object_dictionary.kFirmwareVersionMinor;
    report.version_patch = object_dictionary.kFirmwareVersionPatch;
    report.version_rc = object_dictionary.kFirmwareVersionReleaseCandidate;
    const uint32_t now_ms = get_time_since_boot_ms();
    if (!lr2021_enabled_ || receiver_released_for_sync_) {
        report.receiver = HealthReport::kReleased;
    } else if (!rx_1090_enabled_) {
        report.receiver = HealthReport::kOff;
    } else if (!receiver_config_ok_ || now_ms - lr2021_last_rx_ok_ms_ > kRxHealthTimeoutMs) {
        report.receiver = HealthReport::kFault;
    } else {
        report.receiver = r1090_preamble_mode_ == SettingsManager::kR1090PreambleModeDF17 ? HealthReport::kDF17
                                                                                         : HealthReport::kModeS;
        // Lowest of a few readings: the level between packets.
        for (uint8_t i = 0; i < kNoiseReadings; i++) {
            LR2021::RssiInstRsp rsp;
            if (!lr2021.GetRssiInst(&rsp)) break;
            const int16_t dbm = static_cast<int16_t>(-static_cast<int16_t>(rsp.rssi / 2));
            if (report.noise_dbm == HealthReport::kNoLevel || dbm < report.noise_dbm) report.noise_dbm = dbm;
        }
    }
    report.rx_boost = r1090_rx_boost_;
    report.gain = r1090_gain_;
    if (gnss_receiver.IsActive()) {
        report.gnss = gnss_receiver.HasValidFix()              ? HealthReport::kGNSSFix
                      : gnss_receiver.fix().utc_timestamp_ms != 0 ? HealthReport::kGNSSNoFix
                                                                  : HealthReport::kGNSSNoData;
    }
    report.reset_cause = static_cast<uint8_t>(SysCtrlResetSourceGet());
    if (subg_radio.RxIsEnabled()) report.subg_mode = 1 + subg_radio.GetMode();
    report.uptime_s = now_ms / 1000;
    report.aircraft = aircraft_dictionary.GetNumAircraft();
    for (const auto& [uid, aircraft] : aircraft_dictionary.dict) {
        report.aircraft_with_position += std::visit(
            [](const auto& a) { return a.HasBitFlag(std::decay_t<decltype(a)>::kBitFlagPositionValid); }, aircraft);
    }
    report.temperature_c = static_cast<int16_t>(AONBatMonTemperatureGetDegC());
    report.receiver_start_temperature_c = receiver_start_temperature_c_;
    return report;
}

bool ADSBee::UpdateLR2021() {
    // Once the SYNC ISR has handed the bus to the host, issue no further transactions and stay quiet:
    // an in-progress drain unwinds via the abort flag inside ServiceRxDrain(), which is expected, not
    // an error. The main loop enters sync sleep at the top of its next iteration.
    if (SyncSleepRequested()) {
        return true;
    }
    if (receiver_released_for_sync_) {
        // SYNC dropped before the main loop slept (e.g. a short pulse at boot): bring the receiver up now.
        ApplyReceiverConfig();
        return true;
    }
    if (!lr2021_enabled_) {
        return true;  // Bus released to an external host (AT+LR_ENABLE=0): issue no transactions.
    }
    if (!rx_1090_enabled_) {
        return true;  // 1090 RX user-disabled: the LR2021 is held in reset; nothing to drain.
    }
    uint32_t start_us = get_time_since_boot_us();

    if (mlat_active_) {
        PollMlat();
    }

    // A read the chain took over from the loop drain predates the chain's own slots.
    bool chain_read_parsed = false;
    if (lr2021.kept_read_pending()) {
        if (lr2021.drain_fifo_was_full()) {
            lr2021_fifo_full_count++;
        }
        BreakMlat(lr2021.drain_level() / LR2021::kOokFifoPacketLenBytes);
        ParseLR2021RxFifo(lr2021.drain_payload(), lr2021.drain_level(), CoarseCounts(start_us), true, nullptr,
                          nullptr, lr2021.drain_rssi_levels(), lr2021.drain_rssi_num_levels(),
                          lr2021.drain_rssi_count());
        lr2021.ReleaseKeptRead();
        chain_read_parsed = true;
    }

    // Consume staging slots filled by the IRQ-paced drain chain (lr2021_irq_drain.cpp) first: they
    // predate anything the loop drain is currently reading, and their timestamps were captured at the
    // IRQ edge.
    LR2021::IrqDrainSlot* slot;
    while ((slot = lr2021.NextFilledSlot()) != nullptr) {
        BreakMlat(slot->len / LR2021::kOokFifoPacketLenBytes);
        ParseLR2021RxFifo(slot->buf + 2, slot->len, CoarseCounts(slot->timestamp_us), true, nullptr, nullptr,
                          slot->rssi_levels(), LR2021::kRssiRingLen, slot->rssi_count(), true);
        lr2021.ReleaseSlot();
        chain_read_parsed = true;
    }

    // FIFO tear hazard observed (level read back full, a Full/Overflow/Underflow sub-flag seen by
    // either drain tail, or packets found shifted by ParseLR2021RxFifo()): the FIFO byte stream may
    // be torn mid-packet, and because every read pops whole 14-byte packets, the misalignment would
    // persist forever (every slice failing CRC -- reception looks dead while the chip-side counters
    // keep climbing). Flush the FIFO to realign, then clear the (possibly re-latched) FIFO sub-flags
    // and the global IRQ latch so edge generation recovers. LR_IRQ is disarmed around the sequence so
    // a fresh edge can't start a chain between the commands; each command's bus lock waits for any
    // in-flight drain/chain to finish first. Already-staged data is still parsed: slices from before
    // the tear are good, the rest fail CRC harmlessly.
    if (lr2021.fifo_overflow_pending) {
        GPIO_disableInt(bsp.kLR2021IrqPin);
        LR2021::GetAndClearIrqRsp irq_rsp;
        // Standby first: it halts the packet engine, so a packet mid-demodulation can't keep
        // streaming its tail into the freshly flushed FIFO (a flush landing mid-write would re-tear
        // the stream from byte 0). RX re-arms from standby exactly as SetOokADSB does; the config
        // registers persist through standby (only sleep loses them).
        bool resync_ok = lr2021.SetStandby(LR2021::kSysStandbyRc) && lr2021.ClearRxFifo() &&
                         lr2021.ClearFifoIrqFlags(0x3F, 0) && lr2021.GetAndClearIrq(&irq_rsp) &&
                         lr2021.SetRxAdv(0xFFFFFF);
        if (resync_ok) {
            lr2021.fifo_overflow_pending = false;
            lr2021_fifo_resync_count++;
            lr2021_rssi_levels_.Reanchor();  // Packets were dropped unread.
            lr2021_frames_since_valid_ = 0;
            lr2021_fifo_align_.Reset();
        }  // On failure the flag stays set and the resync is retried next pass.
        BreakMlat(0);
        GPIO_clearInt(bsp.kLR2021IrqPin);
        GPIO_enableInt(bsp.kLR2021IrqPin);
    }

    // Async RX drain: kick one off when idle and the sweep interval has passed, then advance it as far as the
    // DMA/BUSY state allows. Each call does at most one phase's worth of parsing plus posting the next DMA
    // frame -- the long SPI clocking (up to 258 B) happens in the background while the rest of the loop runs.
    // With MLAT timestamps the sweep runs from interrupts up to its parsed FIFO read (LR2021::SetMlatSweepEnabled).
    StartLR2021Sweep(start_us);

    bool success = true;
    LR2021::DrainResult drain_result = lr2021.ServiceRxDrain();
    switch (drain_result) {
        case LR2021::DrainResult::kDataReady: {
            uint32_t drain_us = get_time_since_boot_us() - lr2021_drain_start_us_;
            if (drain_us > lr2021_drain_max_us) {
                lr2021_drain_max_us = drain_us;
            }
            if (lr2021.drain_fifo_was_full()) {
                // FIFO read back completely full: the poll loop fell behind and the radio almost
                // certainly dropped frames on top of this. Counted (not just logged) so benches can
                // see it via AT+RX_STATS even with logging off.
                lr2021_fifo_full_count++;
            }
            uint64_t stamps[MlatPairer::kMaxReadPackets];
            bool stamped[MlatPairer::kMaxReadPackets];
            const uint16_t num_stamped =
                mlat_active_ ? PairMlatSweep(lr2021.drain_level() / LR2021::kOokFifoPacketLenBytes, stamps, stamped)
                             : 0;
            ParseLR2021RxFifo(lr2021.drain_payload(), lr2021.drain_level(), CoarseCounts(get_time_since_boot_us()),
                              true, num_stamped > 0 ? stamps : nullptr, num_stamped > 0 ? stamped : nullptr,
                              lr2021.drain_rssi_levels(), lr2021.drain_rssi_num_levels(), lr2021.drain_rssi_count());
            lr2021.FinishRxDrain();
            break;
        }
        case LR2021::DrainResult::kNoData:
            if (mlat_active_) {
                PairMlatSweep(0, nullptr, nullptr);  // An empty read places pending sync events too.
            }
            break;
        case LR2021::DrainResult::kError:
            // Rate-limited: a persistently failing drain would otherwise log every loop iteration,
            // and sustained console errors are themselves a main-loop stall vector (TX ring spin).
            if (!SyncSleepRequested() &&
                get_time_since_boot_ms() - last_drain_error_log_ms_ > 1000) {
                last_drain_error_log_ms_ = get_time_since_boot_ms();
                CONSOLE_ERROR("ADSBee::Update", "LR2021 RX drain failed: %s.", lr2021.drain_error_str());
            }
            lr2021.FinishRxDrain();
            success = false;
            break;
        default:
            // kIdle / kInProgress: nothing to consume this iteration.
            break;
    }

    if (mlat_active_ && !mlat_clear_dma::Armed() && lr2021.MlatClearMayArm(kMlatArmBusyWaitUs)) {
        mlat_clear_dma::Arm();  // The bus is free until the next SPI user, which disarms first.
    }

    // RX health ladder. Continuous RX is armed only when the receiver config is applied; if the chip
    // ever leaves RX (or a config attempt failed and left the SPI closed), the drain just polls an
    // empty FIFO with no error. Every COMPLETED drain sweep refreshes last_stat() from a live Stat
    // readback, so gate the "healthy" stamp on completion -- a dead SPI never completes a sweep, so a
    // stale-but-kRx last_stat() can't mask a dead receiver. A read the chain made or kept is a live readback
    // too: under a sustained load the chain takes over nearly every loop drain.
    uint32_t now_ms = get_time_since_boot_ms();
    if ((chain_read_parsed || drain_result == LR2021::DrainResult::kDataReady ||
         drain_result == LR2021::DrainResult::kNoData) &&
        lr2021.last_stat().chip_mode == LR2021::ChipMode::kRx) {
        lr2021_last_rx_ok_ms_ = now_ms;
        lr2021_rearm_attempts_ = 0;
    } else if (now_ms - lr2021_last_rx_ok_ms_ > kRxHealthTimeoutMs &&
               now_ms - lr2021_last_recovery_ms_ > RecoveryBackoffMs()) {
        lr2021_last_recovery_ms_ = now_ms;
        if (receiver_config_ok_ && lr2021_rearm_attempts_ < kMaxRearmAttempts) {
            // Config intact but the chip left RX: re-arm continuous RX in place. LR_IRQ is disarmed
            // around the command -- an LR_IRQ HWI would otherwise post a chain frame onto the SPI
            // driver's queue mid-command (the TI driver queues a second SPI_transfer and clocks it
            // back-to-back under the same NSS frame, merging the two into one corrupted command).
            lr2021_rearm_attempts_++;
            lr2021_rx_rearm_count++;
            CONSOLE_WARNING("ADSBee::UpdateLR2021", "No confirmed RX for %lu ms; re-arming LR2021 RX.",
                            (unsigned long)(now_ms - lr2021_last_rx_ok_ms_));
            GPIO_disableInt(bsp.kLR2021IrqPin);
            lr2021.SetRxAdv(0xFFFFFF);  // Continuous RX (no timeout), as armed by SetOokADSB.
            GPIO_clearInt(bsp.kLR2021IrqPin);
            GPIO_enableInt(bsp.kLR2021IrqPin);
        } else {
            // Re-arm didn't stick, or the config never applied: full receiver bring-up (resets the
            // health clocks on both outcomes, so a hard failure retries forever on the backoff).
            lr2021_rx_reconfig_count++;
            if (!receiver_config_rejected_) {  // Already logged when rejected.
                CONSOLE_WARNING("ADSBee::UpdateLR2021", "No confirmed RX for %lu ms; reconfiguring receiver.",
                                (unsigned long)(now_ms - lr2021_last_rx_ok_ms_));
            }
            ApplyReceiverConfig();
        }
    }

    // Validity watchdog: a mis-framed FIFO stream produces endless frames that all fail CRC while
    // the chip reports kRx and sweeps complete -- invisible to the chip-mode ladder above. Real
    // traffic statistically cannot produce this many consecutive frames with zero CRC passes, so
    // treat it as a wedged receiver and re-run the full bring-up (the AT+RX_ENABLE-toggle
    // equivalent, which provably recovers). In dead-quiet airspace, noise frames accumulate slowly,
    // so a spurious reconfig is rare and costs nothing (there is no traffic to lose).
    if (lr2021_frames_since_valid_ >= kMaxFramesWithoutValid &&
        now_ms - lr2021_last_recovery_ms_ > RecoveryBackoffMs()) {
        lr2021_frames_since_valid_ = 0;
        lr2021_validity_reconfig_count++;
        CONSOLE_WARNING("ADSBee::UpdateLR2021", "%lu frames without a valid packet; reconfiguring receiver.",
                        (unsigned long)kMaxFramesWithoutValid);
        ApplyReceiverConfig();  // Stamps lr2021_last_recovery_ms_ for the backoff.
    }

    uint32_t elapsed_us = get_time_since_boot_us() - start_us;
    if (elapsed_us > max_lr2021_us) {
        max_lr2021_us = elapsed_us;
    }
    return success;
}

void ADSBee::ParseLR2021RxFifo(const uint8_t* rx_buf, uint16_t rx_len_bytes, uint64_t mlat_48mhz_64bit_counts,
                               bool no_mlat_timestamp, const uint64_t* stamps, const bool* stamped,
                               const uint8_t* rssi_levels, uint8_t rssi_num_levels, uint8_t rssi_count,
                               bool rssi_count_after_read) {
    // The FIFO packet length depends on the preamble mode: DF17 mode captures a shorter
    // remainder because the detector consumed the preamble + DF17 header bits.
    const bool df17_mode = LR2021::IsOokDF17PreambleMode(r1090_preamble_mode_);
    const uint16_t packet_len_bytes = LR2021::GetOokRxPacketLenBytes(r1090_preamble_mode_);
    uint16_t num_packets = packet_len_bytes ? (rx_len_bytes / packet_len_bytes) : 0;
    // A read that finds frames queued in the FIFO means the main loop is behind: pause bit error searches.
    if (num_packets >= kMinQueuedPacketsForBusy) {
        busy_reads_left_ = kBusyReads;
    } else if (num_packets > 0 && busy_reads_left_ > 0) {
        busy_reads_left_--;
    }
    packet_decoder.receiver_busy = busy_reads_left_ > 0;
    // Frames that all fail their CRC: have extra bytes in the FIFO shifted the packets? The flush realigns it. Without
    // this the validity watchdog (UpdateLR2021) would only act after kMaxFramesWithoutValid frames.
    if (lr2021_frames_since_valid_ < LR2021FifoAlign::kMinFramesWithoutValid || lr2021.fifo_overflow_pending) {
        lr2021_fifo_align_.Reset();
    } else if (lr2021_fifo_align_.FindFrameOffset(rx_buf, num_packets * packet_len_bytes, df17_mode) > 0) {
        lr2021_fifo_shift_count++;
        lr2021.fifo_overflow_pending = true;
    }
    if (rssi_levels == nullptr && lr2021.rssi_patch_loaded()) {
        lr2021_rssi_missing_count += num_packets;  // The read's levels did not come (chain aborted, check failed).
    }
    lr2021_rssi_levels_.BeginRead(rssi_levels, rssi_num_levels, rssi_count, num_packets, rssi_count_after_read);
    for (uint16_t i = 0; i < num_packets; i++) {
        const uint32_t capture_start_cycles = CycleCounter::Now();
        const uint8_t* packet_start = rx_buf + i * packet_len_bytes;

        uint32_t rx_word_buf[RawModeSPacket::kMaxPacketLenWords32] = {0};
        if (df17_mode) {
            // Reconstruct the full 112-bit frame by prepending the known DF=17 header bits
            // (which the detector consumed) in front of the captured remainder, so the decoder +
            // software CRC validate the whole frame.
            LR2021OokAdsb::ReconstructDF17Frame(packet_start, packet_len_bytes, rx_word_buf,
                                                RawModeSPacket::kMaxPacketLenWords32);
        } else {
            ByteBufferToWordBuffer(packet_start, rx_word_buf, packet_len_bytes);
        }
        RawModeSPacket raw_packet(rx_word_buf, RawModeSPacket::kExtendedSquitterPacketNumWords32);
        raw_packet.mlat_48mhz_64bit_counts = mlat_48mhz_64bit_counts;
        raw_packet.flags = no_mlat_timestamp ? RawModeSPacket::kFlagNoMlatTimestamp : 0;
        if (stamps != nullptr && i < MlatPairer::kMaxReadPackets && stamped[i]) {
            raw_packet.mlat_48mhz_64bit_counts = stamps[i];
            raw_packet.flags &= ~RawModeSPacket::kFlagNoMlatTimestamp;
        }
        if (rssi_levels != nullptr) {
            uint8_t level_byte;
            if (lr2021_rssi_levels_.Level(i, &level_byte)) {
                LR2021RssiLevels::SetSignalLevel(raw_packet, level_byte, df17_mode);
                if (rssi_count_after_read) lr2021_rssi_chain_count++;
            } else {
                lr2021_rssi_missing_count++;
            }
        }
        lr2021_frames_since_valid_++;  // Zeroed on any valid decode; feeds the validity watchdog.
        // Record demod + raw frame metrics (valid frames are recorded during dictionary
        // ingestion). All LR2021 captures are 112-bit extended-squitter-length frames.
        aircraft_dictionary.Record1090Demod();
        aircraft_dictionary.Record1090RawExtendedSquitterFrame();
        if (packet_decoder.raw_mode_s_packet_queue.IsFull()) {
            packet_decoder.raw_queue_overflow_count++;
        }
        packet_decoder.raw_mode_s_packet_queue.Enqueue(raw_packet);
        const uint32_t capture_cycles = CycleCounter::Since(capture_start_cycles);
        if (capture_cycles > parse_capture_max_cycles) parse_capture_max_cycles = capture_cycles;
    }
    lr2021_rssi_levels_.EndRead(num_packets);
}