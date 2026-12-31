#pragma once

#include "aircraft_dictionary.hh"
#include "bsp.hh"
#include "health_string.hh"
#include "lr2021.hh"
#include "lr2021_fifo_align.hh"
#include "lr2021_rssi_levels.hh"
#include "mlat/mlat_clear_dma.hh"
#include "mlat/mlat_pairing.hh"
#include "mlat/mlat_sweep_timer.hh"
#include "settings.hh"

class ADSBee {
   public:
    static constexpr uint32_t kDefaultWatchdogTimeoutSec = 10;

    struct ADSBeeConfig {
        LR2021::LR2021Config lr2021_config = {
            .spi_index = bsp.kCoProSPIIndex,
            .gpio_nss = bsp.kLR2021CSPin,
            .gpio_busy = bsp.kLR2021BusyPin,
            .gpio_enable = bsp.kLR2021ResetPin,
            .gpio_sclk = bsp.kCoProSPICLKPin,
            .gpio_pico = bsp.kCoProSPIMOSIPin,
            .gpio_irq = bsp.kLR2021IrqPin,
        };
        uint32_t aircraft_dictionary_update_interval_ms = 1000;
        uint32_t rx_position_update_interval_ms = 1000;
    };

    ADSBee(ADSBeeConfig config);

    bool Init();
    bool Update();

    // Enables/disables 1090 MHz reception. Disable genuinely powers the LR2021 down (DeInit: async
    // cancelled, SPI closed, chip held in reset, IRQ line disarmed) and discards any staged IRQ-drain
    // slots; enable re-runs the full receiver bring-up. Returns false if the bring-up failed.
    bool SetRx1090Enabled(bool enabled);
    bool Rx1090IsEnabled() const { return rx_1090_enabled_; }
    // Enables/disables the LR2021 interface itself (AT+LR_ENABLE). Disable holds the chip in reset and
    // parks every CC1314-side bus pin hi-Z (NSS pulled up; RESET/SCLK/PICO pulled down) so an external
    // host can drive the shared bus without the MCU entering sync sleep. 1090 MHz reception stops;
    // RX_ENABLE/R1090_* settings are remembered and re-applied on enable.
    bool SetLR2021Enabled(bool enabled);
    bool LR2021IsEnabled() const { return lr2021_enabled_; }

    // MLAT timestamps, always on: a 1090 packet whose sync event is known for certain carries the 48 MHz time of
    // that event; every other packet is marked RawModeSPacket::kFlagNoMlatTimestamp and carries a coarse receive time.
    // Reported and reset via AT+RX_STATS.
    const MlatPairer::Counters& mlat_counters() const { return mlat_pairer_.counters(); }
    uint32_t mlat_capture_overruns = 0;  // Capture ring overflows: edges lost, nothing stamped across them.
    uint32_t mlat_timebase_restarts = 0;  // Main loop stalled too long to keep the 64-bit count: new epoch.
    uint32_t mlat_timed_sweeps = 0;  // Sweeps started under a young edge, their level request timed by GPT1B.
    void ResetMlatCounters() {
        mlat_pairer_.ResetCounters();
        mlat_timed_sweeps = 0;
        lr2021.mlat_timed_requests = 0;
        lr2021.mlat_timed_late = 0;
        lr2021.mlat_held_requests = 0;
        mlat_capture_overruns = 0;
        mlat_timebase_restarts = 0;
        mlat_clear_dma::ResetCounters();
    }
    // Bracket code that drives the LR2021 directly (e.g. the AT+TEST hardware unit tests). Begin disarms the LR2021
    // interrupts. End re-applies the receiver config (honoring AT+LR_ENABLE and AT+RX_ENABLE) and returns false if
    // that failed; the RX health ladder keeps retrying.
    void BeginDirectLR2021Access();
    bool EndDirectLR2021Access();
    // True while the LR2021 rejects the selected receiver config (CMD_PERR) and the receiver is down. AT+RX_STATS
    // reports it as rx_cfg_error.
    bool ReceiverConfigRejected() const { return receiver_config_rejected_; }
    // Sub-GHz receiver enable is owned by SubGHzRadio (it must open/close the RF core); these forward to it.
    // SetRxSubGHzEnabled() returns false if the RF client failed to open/close.
    bool SetRxSubGHzEnabled(bool enabled);
    bool RxSubGHzIsEnabled() const;

    // 0 turns the watchdog off. Other values are clamped to the range in watchdog_timeout.hh.
    void SetWatchdogTimeoutSec(uint32_t timeout_sec);
    inline uint32_t GetWatchdogTimeoutSec() const { return watchdog_timeout_sec_; }
    // Restarts the watchdog's countdown. Call it from the main loop, or between the steps of an operation that blocks
    // the main loop but surely ends. Never from an interrupt: those still run while the main loop hangs.
    void FeedWatchdog();
    // FeedWatchdog() for waits inside a main loop pass that can add up (console output at a low baud rate). Stops
    // feeding kLongPassMaxMs after the pass began, so a pass that never ends still resets the chip.
    void FeedWatchdogInLongPass();
    // True if the watchdog caused the last reset.
    static bool RestartedByWatchdog();

    // Mode S receiver sync mode (how the LR2021 triggers reception). Re-applies the receiver config.
    void SetR1090PreambleMode(SettingsManager::R1090PreambleMode mode);
    SettingsManager::R1090PreambleMode GetR1090PreambleMode() const { return r1090_preamble_mode_; }
    // LF-frontend gain step (0 = default, step 13; 1..15 manual; 13 = max). Re-applies the receiver config.
    void SetR1090Gain(uint8_t gain_step);
    uint8_t GetR1090Gain() const { return r1090_gain_; }
    // LF RX path boost (0 = off .. 7 = max). Re-applies the receiver config.
    void SetR1090RxBoost(uint8_t rx_boost);
    uint8_t GetR1090RxBoost() const { return r1090_rx_boost_; }

    void Reboot();

    // True when an external host has asserted SYNC to request the LR2021 bus + MCU sleep. Latched by the
    // SYNC rising-edge ISR (which also hands the bus off immediately: tri-state + command abort) with a
    // live pin-level fallback for the no-edge cases (SYNC already high at boot, interrupt disarmed).
    // The main loop polls this and calls EnterSyncSleep() for the graceful half.
    bool SyncSleepRequested();

    // Enters MCU STANDBY (deep sleep, SRAM retained) while an external host holds the SYNC line HIGH,
    // and blocks until the host drives SYNC LOW. The SYNC ISR has usually already tri-stated the shared
    // LR2021 bus within microseconds of the edge; this finishes the job (SPI teardown, wake-interrupt
    // swap, STANDBY loop) and re-runs the full receiver re-init on wake. The caller must quiesce the
    // SubGHz RF core (SubGHzRadio::Suspend()), the console UART RX (CommsManager::Suspend()) and the LED clock
    // (LEDs::Suspend()) first, or the MCU can't reach STANDBY.
    void EnterSyncSleep();

    // True when the device info flash part code names an ADSBee m1421 rev D or later, which has an external SYNC
    // pull-down (R5, 120k), so the internal one stays off. Otherwise the internal pull-down is used. Set in Init().
    bool BoardHasSyncPullDown() const { return board_has_sync_pull_down_; }

    LR2021 lr2021;
    AircraftDictionary aircraft_dictionary;
    // Packets waiting (decoded and raw) at which address parity searches are skipped, as on the ADSBee 1090.
    static constexpr uint16_t kMaxBacklogForAddressParityCorrection = 64;
    // A search checks every tracked aircraft, so one main loop pass makes at most this many and the LR2021 FIFO keeps
    // being drained.
    static constexpr uint16_t kMaxAddressParityCorrectionsPerPass = 1;
    // Bit error searches pause for kBusyReads FIFO reads with frames after a read that found this many queued (an
    // IRQ-paced drain reads 9): their CPU time would otherwise leave the FIFO to the IRQ-paced drain.
    static constexpr uint16_t kMinQueuedPacketsForBusy = 6;
    static constexpr uint16_t kBusyReads = 64;
    // Bit error corrections by AircraftDictionary::CorrectionKind, added at each dictionary update. Read and reset
    // with CorrectedFrames() / ResetCorrectedFrames(), which include the corrections since the last update.
    uint32_t corrected_frames[AircraftDictionary::kNumCorrectionKinds] = {0};
    inline uint32_t CorrectedFrames(AircraftDictionary::CorrectionKind kind) const {
        return corrected_frames[kind] + aircraft_dictionary.PendingCorrectedFrames(kind);
    }
    inline void ResetCorrectedFrames() {
        for (uint16_t i = 0; i < AircraftDictionary::kNumCorrectionKinds; i++) {
            // Unsigned wrap: the next update adds the pending count back to 0.
            corrected_frames[i] =
                0u - aircraft_dictionary.PendingCorrectedFrames(static_cast<AircraftDictionary::CorrectionKind>(i));
        }
    }

    // Health / diagnostics counter, reported and reset via AT+RX_STATS. Incremented when the LR2021
    // RX FIFO reads back completely full (the poll loop fell behind; frames were likely dropped).
    uint32_t lr2021_fifo_full_count = 0;

    // Recovery counters, reported and reset via AT+RX_STATS. In a healthy install fifo_resync tracks
    // lr2021.fifo_overflow_count (every observed overflow gets a flush/realign) and the rest stay 0.
    LR2021RssiLevels& lr2021_rssi_levels() { return lr2021_rssi_levels_; }
    uint32_t lr2021_rssi_missing_count = 0;  // Packets read without a signal level while the patch is loaded.
    uint32_t lr2021_rssi_chain_count = 0;    // Packets of IRQ-paced chain reads that got a signal level.
    uint32_t lr2021_fifo_resync_count = 0;   // Thread-level FIFO flush/realign after an overflow or a shift.
    uint32_t lr2021_fifo_shift_count = 0;    // Packets found shifted in the FIFO (lr2021_fifo_align.hh).
    uint32_t lr2021_rx_rearm_count = 0;      // Health ladder: minimal SetRxAdv re-arm (chip left RX).
    uint32_t lr2021_rx_reconfig_count = 0;   // Health ladder: full ApplyReceiverConfig escalation.
    uint32_t lr2021_config_fail_count = 0;   // ApplyReceiverConfig attempts that failed (retried on backoff).
    // Receiver configs rejected with CMD_PERR (each is followed by a hard reset and retry).
    uint32_t lr2021_config_perr_count = 0;
    uint32_t lr2021_validity_reconfig_count = 0;  // Validity watchdog: reconfigs after N frames with 0 CRC passes.

    // CPU cost, in CPU cycles (48 per microsecond; utils/cycle_counter.hh). Reported and reset via AT+RX_STATS.
    uint32_t parse_capture_max_cycles = 0;    // Longest per-capture pass of ParseLR2021RxFifo.
    uint32_t max_loop_cycles = 0;             // Longest main loop iteration (max_loop_us, at cycle resolution).
    uint64_t loop_total_cycles = 0;           // Sum and count of main loop iterations, for the average.
    uint32_t loop_count = 0;
    // Main loop cycles spent in the 1090 path (adsbee.Update() and packet_decoder.Update()).
    uint64_t rx1090_total_cycles = 0;

    // Longest single super-loop iteration observed, in microseconds. Reported and reset via AT+RX_STATS. Every
    // millisecond spent in one iteration is a millisecond the LR2021 FIFO isn't drained and AT commands aren't
    // serviced, so this is the primary "is the receiver bogging down" gauge. Updated by main().
    uint32_t max_loop_us = 0;

    // Longest single UpdateLR2021() call, in microseconds (100 us clock granularity). With the async RX
    // drain this should stay at one phase-advance worth of work; a regression toward the old blocking
    // drain cost (hundreds of us) means the LR2021 path is stalling the loop again. Reported and reset
    // via AT+RX_STATS.
    uint32_t max_lr2021_us = 0;
    // Longest wall time of one complete async RX drain (StartRxDrain -> data ready), in microseconds.
    // Must stay well under the ~2.2 ms the 256-byte LR2021 FIFO buys at worst-case 1090 traffic.
    // Reported and reset via AT+RX_STATS.
    uint32_t lr2021_drain_max_us = 0;

    HealthMonitor health;
    HealthReport GetHealthReport();  // AT+HS?

    SettingsManager::RxPosition rx_position;
    bool rx_position_available = false;

   private:
#ifdef HARDWARE_UNIT_TESTS
    friend class ADSBeeTestAccessor;  // target_test/test_rx_cpu.cpp: feeds synthetic captures to the parser.
#endif
    void IngestAndForwardPackets();
    void PruneAircraftDictionary();
    static constexpr uint8_t kNoiseReadings = 8;
    void UpdateHealth(uint32_t timestamp_ms);  // After each dictionary update.
    // Periodically refreshes rx_position / rx_position_available from the configured source (e.g. the
    // lowest airborne aircraft) and pushes the result into the aircraft dictionary's reference position,
    // which gates Mode S surface position decoding. Ported from the ADSBee 1090.
    void UpdateRxPosition();
    bool UpdateLR2021();
    // Splits a drained LR2021 RX FIFO payload into per-packet Mode S frames and enqueues them for
    // decoding. rx_buf points at the drain payload (valid until FinishRxDrain() / ReleaseSlot()).
    // Every packet in the batch gets mlat_48mhz_64bit_counts and kFlagNoMlatTimestamp, except packet i with
    // stamped[i], which gets stamps[i] as its MLAT timestamp. With MLAT timestamps off the counts are the IRQ-edge
    // time for chain slots and the parse time for loop-drain payloads. rssi_levels (newest first) and rssi_count come
    // with the read: sampled before it (loop drain, GetRxFifoLevel) or after it (chain, rssi_count_after_read).
    void ParseLR2021RxFifo(const uint8_t* rx_buf, uint16_t rx_len_bytes, uint64_t mlat_48mhz_64bit_counts,
                           bool no_mlat_timestamp, const uint64_t* stamps = nullptr, const bool* stamped = nullptr,
                           const uint8_t* rssi_levels = nullptr, uint8_t rssi_num_levels = 0, uint8_t rssi_count = 0,
                           bool rssi_count_after_read = false);
    // (Re)applies the current receiver configuration (sync mode, gain, CRC filter) to the LR2021.
    bool ApplyReceiverConfig();

    // SYNC pin GPIO config: falling-edge wake while asleep, rising-edge sleep request while awake, with the pull
    // from BoardHasSyncPullDown(). All SYNC GPIO_setConfig calls go through here.
    uint32_t SyncPinConfig(bool asleep) const;
    // Logs the levels of the shared LR2021 bus pins (all inputs while asleep).
    void LogBusPins(const char* when);
    // Reads the part code from the device info flash and sets board_has_sync_pull_down_.
    void DetectBoardSyncPullDown();

    ADSBeeConfig config_;

    bool board_has_sync_pull_down_ = false;  // Fail-safe default: keep the internal pull-down.

    // Matches the settings default (r1090_rx_enabled = true) and the actual boot behavior: Init() ->
    // ApplyReceiverConfig() arms RX before SettingsManager::Apply() runs, which then disables if the
    // persisted setting says so (same brief boot-RX window the SubGHz receiver has).
    bool rx_1090_enabled_ = true;

    // AT+LR_ENABLE: false = LR2021 held in reset with the CC1314-side bus pins parked hi-Z for an
    // external host. Unlike rx_1090_enabled_, this is seeded from the persisted setting inside Init()
    // (settings are loaded before adsbee.Init() in main()) so a device saved with the bus released
    // never drives it at boot.
    bool lr2021_enabled_ = true;
    // The last receiver config left the bus released because SYNC was high. Cleared by the next config.
    bool receiver_released_for_sync_ = false;

    // MLAT timestamps. mlat_active_: the capture timer and the uDMA clear run, and the loop drain sweep is paired.
    // Not active: receiver down; every packet is then marked kFlagNoMlatTimestamp.
    bool mlat_active_ = false;
    // Shortest time between sweep starts while MLAT is active. Edges that arrive while a sweep holds the bus wait
    // for their clear, and a sync event in that wait makes a packet without an edge, which leaves its read
    // unstamped. A shorter interval stamps more often per read and costs reception: the LR2021 can miss a preamble
    // while it serves a command.
    static constexpr uint32_t kMlatSweepIntervalUs = 500;
    // After a sweep, how long to wait for the BUSY pulse of its last frame to end before arming the uDMA clear,
    // instead of a whole main-loop pass.
    static constexpr uint32_t kMlatArmBusyWaitUs = 30;
    bool mlat_clock_was_crystal_ = false;
    MlatTimebase mlat_timebase_;
    // Radio timer to capture counter offset (UpdateRatOffset()), refined every pass while MLAT is active. Starts over
    // when either timer restarts.
    uint32_t rat_offset_ = 0;
    bool rat_offset_seeded_ = false;
    uint32_t rat_offset_rf_opens_ = 0;
    MlatPairer mlat_pairer_;
    // Called with the LR2021 configured and its interrupt lines disarmed.
    void StartMlat();
    void StopMlat();
    void RestartMlatTimebase();
    // Advances the 64-bit count and moves captured edges to the pairer. Call before every use of either.
    void PollMlat();
    // Pairs the loop drain sweep that just completed with its num_packets packets. Returns how many got stamps
    // (stamped[i], stamps[i]; MlatPairer::kMaxReadPackets entries each).
    uint16_t PairMlatSweep(uint16_t num_packets, uint64_t* stamps, bool* stamped);
    // Starts a loop drain sweep when idle and due. With MLAT, under a young sync edge its level request is timed for
    // when the edge has aged (LR2021::StartRxDrainAt): the loop never waits for it.
    void StartLR2021Sweep(uint32_t now_us);
    // A FIFO read that is never paired: marks its packets and keeps earlier sync events from later packets.
    void BreakMlat(uint16_t num_packets);
    // Receive time for a packet without an MLAT timestamp, on the time base the stamped packets use.
    uint64_t CoarseCounts(uint64_t timestamp_us) const {
        return mlat_active_ ? mlat_timebase_.ticks() : timestamp_us * MlatTimebase::kTicksPerUs;
    }

    SettingsManager::R1090PreambleMode r1090_preamble_mode_ = SettingsManager::kR1090PreambleModeModeS;
    uint8_t r1090_gain_ = 10;      // 0 = auto, 1..15 manual (13 = max). Default: manual step 10.
    uint8_t r1090_rx_boost_ = 0;  // LF RX path boost, 0 (off) .. 7 (max).

    uint32_t last_aircraft_dictionary_update_timestamp_ms_ = 0;
    uint32_t last_rx_position_update_timestamp_ms_ = 0;

    uint32_t watchdog_timeout_sec_ = kDefaultWatchdogTimeoutSec;
    static constexpr uint32_t kLongPassMaxMs = 60'000;
    uint32_t last_update_timestamp_ms_ = 0;  // Start of the current main loop pass.

    // Shortest time between the starts of two loop drain sweeps. The LR2021 can miss a preamble while it serves a
    // command, so polling the FIFO less often receives more packets. A packet waits up to this long in the FIFO;
    // the IRQ-paced chain empties a FIFO that reaches kIrqDrainThresholdBytes sooner.
    static constexpr uint32_t kLR2021SweepIntervalUs = 4000;
    // Per-packet signal level (LR2021::LoadRssiPatch). The chip counts the packets it receives and the level read
    // of a loop drain returns that count with the levels of the last packets. This is the count of packets read
    // from the FIFO, which places each packet of a read in that list.
    LR2021RssiLevels lr2021_rssi_levels_;  // Per-packet signal levels of the LR2021 patch.
    LR2021FifoAlign lr2021_fifo_align_;    // Looks for shifted packets while no frame is valid.

    // Timestamp of the last async RX drain's StartRxDrain() call, for lr2021_drain_max_us and the sweep interval.
    uint32_t lr2021_drain_start_us_ = 0;

    // RX health ladder (see UpdateLR2021): the LR2021 is armed for continuous RX only when the config
    // is applied, so if it ever leaves RX (or a config attempt failed) nothing else would notice -- the
    // drain would just poll an empty FIFO forever. Every completed drain sweep refreshes last_stat();
    // going kRxHealthTimeoutMs without a confirmed-kRx observation triggers recovery, paced by
    // kRxRecoveryBackoffMs: a minimal in-place SetRxAdv re-arm first, escalating to a full
    // ApplyReceiverConfig after kMaxRearmAttempts (or immediately if the last config attempt failed).
    static constexpr uint32_t kRxHealthTimeoutMs = 1000;
    static constexpr uint32_t kRxRecoveryBackoffMs = 2000;
    // Immediate hard-reset retries of a config rejected with CMD_PERR. If all fail, the receiver stays down and
    // the health ladder retries the same config, doubling the backoff from kConfigRejectedBackoffMinMs to
    // kConfigRejectedBackoffMaxMs. Each try costs about 24 ms of main loop, or about
    // 44 ms when a strong signal spoils every try of the front end calibration.
    static constexpr uint8_t kConfigPErrRetries = 2;
    static constexpr uint32_t kConfigRejectedBackoffMinMs = 2000;
    static constexpr uint32_t kConfigRejectedBackoffMaxMs = 60000;
    static constexpr uint8_t kMaxRearmAttempts = 2;
    // Validity watchdog threshold: this many parsed frames with zero CRC-valid decodes means the
    // FIFO byte stream is mis-framed (statistically impossible with real traffic), and the full
    // receiver bring-up is the recovery. Rate-independent: fires within ~2 s at 500 pkt/s.
    static constexpr uint32_t kMaxFramesWithoutValid = 1000;
    // Full ApplyReceiverConfig body; the public-path wrapper adds failure counting and health-ladder
    // clock resets around it.
    bool ApplyReceiverConfigInner();
    uint32_t lr2021_last_rx_ok_ms_ = 0;     // Last drain sweep that confirmed chip_mode == kRx.
    uint32_t lr2021_last_recovery_ms_ = 0;  // Last recovery attempt (re-arm or reconfig), for backoff.
    uint8_t lr2021_rearm_attempts_ = 0;     // Consecutive minimal re-arms without a confirmed kRx.
    bool receiver_config_ok_ = false;       // Last ApplyReceiverConfig attempt succeeded end-to-end.
    int16_t receiver_start_temperature_c_ = 0;  // The LR2021 calibrates only in ApplyReceiverConfig().
    // Every retry of the current config got CMD_PERR; the receiver is held in reset. Cleared when a config applies.
    bool receiver_config_rejected_ = false;
    uint32_t config_rejected_backoff_ms_ = 0;  // Health-ladder backoff while rejected (doubles per failed try).
    // Config of the current rejection, so a repeat isn't logged again and a new config restarts the backoff.
    SettingsManager::R1090PreambleMode rejected_mode_ = SettingsManager::kR1090PreambleModeDF17;
    uint8_t rejected_gain_ = 0;
    uint8_t rejected_rx_boost_ = 0;
    // Recovery backoff of the health ladder: kRxRecoveryBackoffMs, or the rejected-config backoff.
    uint32_t RecoveryBackoffMs() const {
        return receiver_config_rejected_ ? config_rejected_backoff_ms_ : kRxRecoveryBackoffMs;
    }
    void OnReceiverConfigRejected();
    // True if the config being applied was already rejected (a health-ladder retry).
    bool RejectedConfigIsCurrent() const {
        return receiver_config_rejected_ && rejected_mode_ == r1090_preamble_mode_ && rejected_gain_ == r1090_gain_ &&
               rejected_rx_boost_ == r1090_rx_boost_;
    }
    uint32_t last_drain_error_log_ms_ = 0;  // Rate-limits the drain-failure CONSOLE_ERROR (1/s).
    // Parsed frames since the last CRC-valid decode: input of the validity watchdog and of the FIFO shift check.
    uint32_t lr2021_frames_since_valid_ = 0;
    uint16_t busy_reads_left_ = 0;  // FIFO reads with frames until bit error searches resume.
};

extern ADSBee adsbee;