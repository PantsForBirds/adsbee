#pragma once

extern "C" {
#include <ti/drivers/UART2.h>
#include <ti/drivers/dpl/ClockP.h>

#include "ti_drivers_config.h"
}

#include <cstdarg>  // For debug printf.
#include <cstdio>   // Regular pico/stdio.h doesn't support vprint functions.

#include "aircraft_dictionary_config.hh"
#include "bsp.hh"
#include "composite_array.hh"
#include "console_autobaud.hh"
#include "console_baud.hh"
#include "cpp_at.hh"
#include "settings.hh"

class CommsManager {
   public:
    static constexpr uint16_t kModeSPacketReportingQueueDepth = 100;
    static constexpr uint16_t kUATADSBPacketReportingQueueDepth = 50;
    // 16 ground stations deliver up to 16 uplinks/sec bunched into the ~176ms UAT ground segment;
    // depth 8 covers a full 50ms reporting check interval of back-to-back slots (~580B per entry).
    static constexpr uint16_t kUATUplinkPacketReportingQueueDepth = 8;

    // Max raw packet reports (RAW, Beast, GDL90 uplink) formatted per main loop iteration, so a burst is spread over
    // several iterations. A chunk adds ~0.5 ms and still outpaces the 1 Mbaud UART.
    static constexpr uint16_t kRawReportMaxModeSPacketsPerUpdate = 3;
    static constexpr uint16_t kRawReportMaxUATADSBPacketsPerUpdate = 2;
    static constexpr uint16_t kRawReportMaxUATUplinkPacketsPerUpdate = 1;
    // A backlog gets more chunks in one main loop iteration, for up to this long: at a few thousand Mode S frames per
    // second plus UAT, one chunk per iteration falls behind and the reporting queues overflow.
    static constexpr uint32_t kRawReportBudgetUs = 1000;

    static constexpr uint16_t kATCommandBufMaxLen = 1000;
    static constexpr uint16_t kPrintfBufferMaxSize = 1000;
    // Software TX ring behind the console UART, so bursts of output don't block the main loop. A full ring drains in
    // ~80 ms at 1 Mbaud. Must be a power of two.
    static constexpr uint16_t kUartTxRingBytes = 8192;
    static_assert((kUartTxRingBytes & (kUartTxRingBytes - 1)) == 0, "kUartTxRingBytes must be a power of two.");
    // Largest piece of the ring handed to one UART2_write. Ring space is freed only when a write completes, so small
    // pieces free it steadily and keep the bounded wait for space accurate (256 B = 2.6 ms at 1 Mbaud).
    static constexpr uint16_t kUartTxSegmentMaxBytes = 256;
    // Aircraft reports are added while no more than this is queued. The line stays busy between main loop passes, and most
    // of the ring stays free, so that console answers find room and come soon.
    static constexpr uint16_t kReportMaxQueuedTxBytes = kUartTxRingBytes / 4;
    // The console is the only sink: what a report leaves in the shared scratch buffer is still there in its next pass.
    static constexpr bool kReportsOnOneSink = true;

    struct CommsManagerConfig {
        uint8_t uart_index = bsp.kSubGUARTIndex;
        uint32_t uart_baud_rate = SettingsManager::Settings::kDefaultUARTBaudRate;
        uint32_t uart_timeout_us = 0;  // Timeout for blocking reads, in microseconds.
    };

    // Console baud rates selectable via AT+BAUD_RATE (console_baud.hh). Applied at boot by SettingsManager::Apply();
    // default SettingsManager::Settings::kDefaultUARTBaudRate (1,000,000).
    static constexpr bool IsAllowedBaudRate(uint32_t baud) { return ConsoleBaud::IsSupported(baud); }

    CommsManager(CommsManagerConfig config);

    bool Init();
    bool Update();

    /**
     * Quiesces the console UART so the MCU can enter STANDBY. UART2_rxEnable() holds a
     * PowerCC26XX_DISALLOW_STANDBY power constraint the entire time RX is enabled; Suspend() disables
     * RX to release it. TX is unaffected, so console logging still works. Pair with Resume() on wake.
     * @retval True if the UART RX was disabled successfully, false otherwise.
     */
    bool Suspend();

    /**
     * Re-arms console UART reception after a Suspend()/STANDBY cycle. The UART peripheral itself is
     * saved/restored across STANDBY by the driver's Power notify hooks; only RX-enable is re-asserted.
     * @retval True if the UART RX was re-enabled successfully, false otherwise.
     */
    bool Resume();

    // Sends "UU" at the console's current rate (console_autobaud.hh).
    void AnnounceConsoleRate();
    // Call after SettingsManager::Apply(): announces the rate unless Apply() already did.
    void AnnounceBootRate() {
        if (!rate_announced_) AnnounceConsoleRate();
    }

    /**
     * Blocks until all queued console TX bytes have physically left the wire. Two stages are needed:
     * first the software TX ring must empty and the last DMA write callback fire, but up to a FIFO's
     * worth of bytes can still be shifting out afterwards. Callers that need the line truly idle -- a
     * baud change, entering STANDBY (UART2 holds a PowerCC26XX_DISALLOW_STANDBY constraint until its
     * EOT interrupt, which lands after the last stop bit), or a reboot -- must wait for both.
     * @param[in] timeout_margin_ms Extra budget added to each stage on top of the time the bytes
     *                              currently queued need to drain at the configured baud rate, so a
     *                              wedged UART cannot hang the caller. Worst case for the call as a
     *                              whole is roughly 2 * (ring drain time + timeout_margin_ms); a full
     *                              8 kB ring is ~80 ms at 1 Mbaud, ~710 ms at 115200.
     * @retval True if the line went idle, false if the timeout expired first.
     */
    bool DrainConsoleTx(uint32_t timeout_margin_ms = 200);

    /**
     * Number of bytes currently occupying the software TX ring. This INCLUDES the segment already handed
     * to UART2_write() but not yet retired: uart_tx_head_ only advances in the write callback, so bytes
     * stay accounted for until the driver reports them consumed. That makes this the right figure for
     * drain-time estimates and the high-water stat (it is everything not yet confirmed out of the ring),
     * not a count of bytes still awaiting a UART2_write.
     */
    inline uint16_t TxRingUsedBytes() const {
        return static_cast<uint16_t>((uart_tx_tail_ - uart_tx_head_) & (kUartTxRingBytes - 1));
    }
    inline uint16_t TxRingFreeBytes() const { return kUartTxRingBytes - 1 - TxRingUsedBytes(); }
    inline bool HasRoomForReports() const { return TxRingUsedBytes() <= kReportMaxQueuedTxBytes; }

    // TX ring statistics, surfaced via AT+RX_STATS. Cleared by AT+RX_STATS=RESET.
    uint32_t uart_tx_stall_count = 0;      // Writes that had to wait for ring space (link oversubscribed).
    uint32_t uart_tx_drop_count = 0;       // Writes dropped whole after the bounded wait expired.
    uint16_t uart_tx_high_water_bytes = 0;  // Peak ring occupancy observed.
    // Mode S packets overwritten in the (overwrite-oldest) reporting queue because the reporting path
    // fell behind. Surfaced via AT+RX_STATS.
    uint32_t mode_s_report_queue_ovf_count = 0;
    // UAT ADS-B and uplink packets refused by their (drop-newest) reporting queues because the reporting path fell
    // behind. Surfaced via AT+RX_STATS.
    uint32_t uat_report_queue_ovf_count = 0;

    /**
     * Change the console UART baud rate at runtime. TI's UART2 driver has no live baud-change API, so
     * the UART is closed and reopened. Blocks until all pending TX bytes (including any response
     * already queued at the old baud) have left the wire before switching, so the host reads them
     * intact. RAM-only until persisted with AT+SETTINGS=SAVE; SettingsManager::Apply() re-applies the
     * stored rate at boot.
     * @param[in] baud New baud rate; must pass IsAllowedBaudRate().
     * @retval True if the baud rate was changed, false if baud was invalid.
     */
    bool SetBaudRate(uint32_t baud);

    inline uint32_t GetBaudRate() const { return config_.uart_baud_rate; }

    CPP_AT_CALLBACK(ATBaudRateCallback);
    CPP_AT_CALLBACK(ATBootloaderPinCallback);
    CPP_AT_CALLBACK(ATConfigHashCallback);
    CPP_AT_CALLBACK(ATDeviceInfoCallback);
    CPP_AT_HELP_CALLBACK(ATOTAHelpCallback);
    CPP_AT_CALLBACK(ATR1090GainCallback);
    CPP_AT_CALLBACK(ATLEDBlinkCallback);
    CPP_AT_CALLBACK(ATGNSSCallback);
    CPP_AT_CALLBACK(ATGNSSFixCallback);
    CPP_AT_CALLBACK(ATLEDEnableCallback);
    CPP_AT_CALLBACK(ATLogLevelCallback);
    CPP_AT_CALLBACK(ATLREnableCallback);
    CPP_AT_CALLBACK(ATASTERIXSACSICCallback);
    CPP_AT_CALLBACK(ATMAVLINKIDCallback);
    CPP_AT_CALLBACK(ATFilterAltitudeFtCallback);
    CPP_AT_CALLBACK(ATFilterDistanceNMCallback);
    CPP_AT_CALLBACK(ATR1090PreambleCallback);
    CPP_AT_CALLBACK(ATR1090RxBoostCallback);
    CPP_AT_CALLBACK(ATProtocolOutCallback);
    CPP_AT_HELP_CALLBACK(ATProtocolOutHelpCallback);
    CPP_AT_CALLBACK(ATRebootCallback);
    CPP_AT_CALLBACK(ATRxEnableCallback);
    CPP_AT_HELP_CALLBACK(ATRxEnableHelpCallback);
    CPP_AT_CALLBACK(ATRxPositionCallback);
    CPP_AT_CALLBACK(ATRxStatsCallback);
    CPP_AT_CALLBACK(ATSettingsCallback);
    CPP_AT_CALLBACK(ATSubGRxModeCallback);
    CPP_AT_CALLBACK(ATHealthStringCallback);
    CPP_AT_CALLBACK(ATUptimeCallback);
    CPP_AT_CALLBACK(ATWatchdogCallback);
#ifdef HARDWARE_UNIT_TESTS
    CPP_AT_CALLBACK(ATTxCWCallback);  // Transmits RF: all bands in Debug builds, LRHF only in Release.
    CPP_AT_CALLBACK(ATRxCWCallback);
#endif

    int console_printf(const char* format, ...);
    int console_level_printf(SettingsManager::LogLevel level, const char* format, ...);
    int console_vprintf(const char* format, va_list args);

    int iface_printf(SettingsManager::SerialInterface iface, const char* format, ...);
    int iface_vprintf(SettingsManager::SerialInterface iface, const char* format, va_list args);
    /**
     * Queue bytes for transmission on a serial interface. Copies buf into the software TX ring and returns as soon
     * as the bytes are queued; the UART DMA drains the ring in the background (write callback chains segments), so
     * the main loop never waits on the wire in steady state. If the ring lacks room for the whole write, waits a
     * bounded time (what the shortfall needs to drain at the current baud, doubled) for room and, failing that,
     * drops the whole write (never a partial frame) and counts it in uart_tx_drop_count.
     * @param[in] iface Interface to write to.
     * @param[in] buf Bytes to write. Copied; need not outlive the call.
     * @param[in] len Number of bytes.
     * @param[in] blocking Retained for API compatibility; the data is copied so completion is never awaited here.
     *                     Callers that need the wire idle (baud change, sleep, reboot) use DrainConsoleTx().
     * @retval True if all bytes were queued, false if the write was dropped or the interface is unavailable.
     */
    bool iface_write(SettingsManager::SerialInterface iface, const void* buf, size_t len, bool blocking = false);
    bool iface_putc(SettingsManager::SerialInterface iface, char c, bool blocking = false);
    bool iface_getc(SettingsManager::SerialInterface iface, char& c);
    bool iface_puts(SettingsManager::SerialInterface iface, const char* buf, bool blocking = false);

#include "comms_reporting.hh"

    // num_packets is the number of report frames batched into buf; it is only meaningful for
    // network-feed platforms (which override SendBuf to do feed framing). On this serial platform
    // the bytes are written verbatim, so the count is ignored.
    inline bool SendBuf(ReportSink sink, const char* buf, uint16_t buf_len, uint16_t num_packets = 1) {
        (void)num_packets;
        return iface_write(static_cast<SettingsManager::SerialInterface>(sink), buf, buf_len);
    }

    /**
     * Specify the reporting protocol for a given serial interface.
     * @param[in] iface SerialInterface to set reporting protocol on.
     * @param[in] protocol Reporting protocol to set on iface.
     * @retval True if succeeded, false otherwise.
     */
    inline bool SetReportingProtocol(SettingsManager::SerialInterface iface,
                                     SettingsManager::ReportingProtocol protocol) {
        settings_manager.settings.reporting_protocols[iface] = protocol;
        return true;
    }

    /**
     * Get the reporting protocol for a given serial interface.
     * @param[in] iface SerialInterface to get the reporting protocol from.
     * @param[out] protocol reference to ReportingProtocol to fill with result.
     * @retval True if reportig protocol could be retrieved, false otherwise.
     */
    inline bool GetReportingProtocol(SettingsManager::SerialInterface iface,
                                     SettingsManager::ReportingProtocol& protocol) {
        protocol = settings_manager.settings.reporting_protocols[iface];
        return true;
    }

    // Overwrite-oldest on overflow: freshest packets are the right ones to keep for live feeds, and a
    // failed Enqueue at high packet rates would otherwise turn into per-packet error logging (see
    // ADSBee::IngestAndForwardPackets). Drops are counted in mode_s_report_queue_ovf_count.
    PFBQueue<RawModeSPacket> mode_s_packet_reporting_queue =
        PFBQueue<RawModeSPacket>({.buf_len_num_elements = kModeSPacketReportingQueueDepth,
                                  .buffer = mode_s_packet_reporting_queue_buffer_,
                                  .overwrite_when_full = true});
    PFBQueue<RawSubGHzPacket> sub_ghz_packet_reporting_queue = PFBQueue<RawSubGHzPacket>(
        {.buf_len_num_elements = kUATADSBPacketReportingQueueDepth, .buffer = uat_adsb_packet_reporting_queue_buffer_});
    PFBQueue<RawUATUplinkPacket> uat_uplink_packet_reporting_queue =
        PFBQueue<RawUATUplinkPacket>({.buf_len_num_elements = kUATUplinkPacketReportingQueueDepth,
                                      .buffer = uat_uplink_packet_reporting_queue_buffer_});

   private:
    // AT Functions
    bool UpdateAT();

    // Size of a CompositeArray that holds one full raw report chunk.
    static constexpr uint16_t kRawReportChunkBufBytes =
        sizeof(CompositeArray::RawPackets::Header) + kRawReportMaxModeSPacketsPerUpdate * sizeof(RawModeSPacket) +
        kRawReportMaxUATADSBPacketsPerUpdate * sizeof(RawSubGHzPacket) +
        kRawReportMaxUATUplinkPacketsPerUpdate * sizeof(RawUATUplinkPacket);

    /**
     * Formats and queues chunks of raw packet reports (at most kRawReportMax*PacketsPerUpdate of each type per chunk)
     * for the console, taken from the reporting queues, until they are empty or kRawReportBudgetUs has passed. Called
     * once per main loop iteration. If the console reports raw packets and the TX ring can't take a worst-case chunk,
     * it leaves the packets queued and returns without waiting.
     */
    void ReportQueuedRawPackets();

    /**
     * Formats and queues one chunk. Returns false when there was nothing to report or no room for it.
     */
    bool ReportQueuedRawPacketsChunk();

    // True if a reporting sink uses a protocol that sends raw packets.
    bool ReportsRawPackets() const;

    // True while a round of aircraft reports isn't finished.
    bool ReportRoundActive() const {
        return csbee_round_active_ || mavlink1_round_active_ || mavlink2_round_active_ || gdl90_round_active_ ||
               aircraftjson_round_active_ || asterix_round_active_;
    }

    // Opens the console UART at the given baud rate and enables RX. Used by Init() and SetBaudRate().
    bool OpenUART(uint32_t baud);

    // Drops the console output queued in the TX ring (what the UART is shifting out still goes).
    void DropQueuedConsoleTx();
    // Answers a break on console RX: drops queued output and sends "UU".
    void AnswerConsoleBreak();

    /**
     * Starts a UART2 write for the contiguous segment at the head of the TX ring, if the ring is non-empty. Sets
     * uart_tx_in_progress_ accordingly. Must be called either with HWIs disabled (main loop) or from the UART write
     * callback (HWI context, which the main loop cannot preempt) so that head/tail/in_progress are read consistently.
     */
    void KickTx();

    /**
     * Waits (bounded) for at least num_bytes of free space in the TX ring. Bound = time for the shortfall to drain at
     * the current baud rate, doubled, plus a small margin. Also re-kicks the UART if a write callback was lost.
     * @retval True if the space is available, false if the wait timed out.
     */
    bool WaitForTxRingSpace(uint16_t num_bytes);

    /**
     * Milliseconds needed to clock num_bytes out at the current baud rate (10 bits per byte), rounded up.
     */
    inline uint32_t TxBytesToMs(uint32_t num_bytes) const {
        return (num_bytes * 10u * 1000u + config_.uart_baud_rate - 1) / config_.uart_baud_rate;
    }

    CommsManagerConfig config_;

    // Console Settings
    CppAT at_parser_;

    UART2_Handle uart_handle_ = nullptr;
    bool rate_announced_ = false;  // AnnounceConsoleRate() ran since boot.
    bool wake_trigger_ = false;    // Suspend() saw RX held low; Resume() answers it.

    // Software TX ring. Producer: iface_write (main loop) advances uart_tx_tail_. Consumer: KickTx() hands the
    // contiguous segment at uart_tx_head_ to UART2_write; uart_write_callback (HWI context) advances uart_tx_head_ by
    // the bytes the driver consumed and chains the next segment. One slot is kept free to distinguish full from
    // empty. All cross-context updates happen with HWIs disabled or inside the callback.
    uint8_t uart_tx_ring_[kUartTxRingBytes];
    volatile uint16_t uart_tx_head_ = 0;
    volatile uint16_t uart_tx_tail_ = 0;
    volatile bool uart_tx_in_progress_ = false;  // A UART2_write is outstanding (its callback has not fired yet).
    static void uart_write_callback(UART2_Handle handle, void* buf, size_t count, void* userArg, int_fast16_t status);

    // Queue for holding new transponder packets before they get reported.
    RawModeSPacket mode_s_packet_reporting_queue_buffer_[kModeSPacketReportingQueueDepth];
    RawSubGHzPacket uat_adsb_packet_reporting_queue_buffer_[kUATADSBPacketReportingQueueDepth];
    RawUATUplinkPacket uat_uplink_packet_reporting_queue_buffer_[kUATUplinkPacketReportingQueueDepth];

    // Reporting protocol timestamps
    // Timestamp of the last tick that drove the aircraft dictionary protocols (CSBee, MAVLINK, GDL90, Aircraft JSON).
    uint32_t last_raw_report_check_timestamp_ms_ = 0;
    // Single shared timer for all locally-decoded dictionary report protocols (CSBee, MAVLINK, GDL90).
    // All protocols share a UID snapshot and therefore share a reporting interval.
    uint32_t last_locally_decoded_report_timestamp_ms_ = 0;

    // Shared UID snapshot for all periodic dictionary reporting protocols.
    // One array avoids duplicating 800 bytes per protocol. UpdateReporting populates it once
    // per round; each protocol walks it independently via its own index below.
    uint32_t report_uids_[kMaxReportUIDs];
    uint16_t report_uids_count_ = 0;

    // Per-protocol progress indices into report_uids_[].
    uint16_t csbee_report_uid_index_ = 0;
    uint16_t mavlink1_report_uid_index_ = 0;
    uint16_t mavlink2_report_uid_index_ = 0;
    uint16_t gdl90_report_uid_index_ = 0;
    // Ownship of the round (AircraftDictionary::OwnshipICAOAddress()), set with its ownship report.
    uint32_t gdl90_ownship_icao_ = UINT32_MAX;
    uint16_t aircraftjson_report_uid_index_ = 0;
    uint16_t asterix_report_uid_index_ = 0;

    // Per-protocol "round active" flags. Set by UpdateReporting when a new round starts;
    // cleared by each Report* function when it finishes sending its footer/delimiter.
    bool csbee_round_active_ = false;
    bool mavlink1_round_active_ = false;
    bool mavlink2_round_active_ = false;
    bool gdl90_round_active_ = false;
    bool aircraftjson_round_active_ = false;
    bool asterix_round_active_ = false;

    // Overrun error gates — each fires once per overrunning round to prevent log spam.
    bool csbee_overrun_reported_ = false;
    bool mavlink1_overrun_reported_ = false;
    bool mavlink2_overrun_reported_ = false;
    bool gdl90_overrun_reported_ = false;
    bool aircraftjson_overrun_reported_ = false;
    bool asterix_overrun_reported_ = false;
};

extern CommsManager comms_manager;
extern const CppAT::ATCommandDef_t at_command_list[];  // Initialized in comms_at.cc
extern const uint16_t at_command_list_num_commands;

#define TEXT_COLOR_RED              "\033[31m"
#define TEXT_COLOR_GREEN            "\033[32m"
#define TEXT_COLOR_YELLOW           "\033[33m" /* orange on some systems */
#define TEXT_COLOR_BLUE             "\033[34m"
#define TEXT_COLOR_MAGENTA          "\033[35m"
#define TEXT_COLOR_CYAN             "\033[36m"
#define TEXT_COLOR_LIGHT_GRAY       "\033[37m"
#define TEXT_COLOR_DARK_GRAY        "\033[90m"
#define TEXT_COLOR_BRIGHT_RED       "\033[91m"
#define TEXT_COLOR_BRIGHT_GREEN     "\033[92m"
#define TEXT_COLOR_BRIGHT_YELLOW    "\033[93m"
#define TEXT_COLOR_BRIGHT_BLUE      "\033[94m"
#define TEXT_COLOR_BRIGHT_MAGENTA   "\033[95m"
#define TEXT_COLOR_BRIGHT_CYAN      "\033[96m"
#define TEXT_COLOR_WHITE            "\033[97m"

#define TEXT_COLOR_RESET            "\033[0m"

#define CONSOLE_PRINTF(format, ...) comms_manager.console_printf(format __VA_OPT__(, ) __VA_ARGS__);
#define CONSOLE_INFO(tag, format, ...)                                                                         \
    comms_manager.console_level_printf(SettingsManager::LogLevel::kInfo,                                       \
                                       tag ": " TEXT_COLOR_GREEN format TEXT_COLOR_RESET "\r\n" __VA_OPT__(, ) \
                                           __VA_ARGS__);
#define CONSOLE_WARNING(tag, format, ...)                                                                       \
    comms_manager.console_level_printf(SettingsManager::LogLevel::kWarnings,                                    \
                                       tag ": " TEXT_COLOR_YELLOW format TEXT_COLOR_RESET "\r\n" __VA_OPT__(, ) \
                                           __VA_ARGS__);
#define CONSOLE_ERROR(tag, format, ...)                                        \
    comms_manager.console_level_printf(SettingsManager::LogLevel::kErrors, tag \
                                       ": " TEXT_COLOR_RED format TEXT_COLOR_RESET "\r\n" __VA_OPT__(, ) __VA_ARGS__);
