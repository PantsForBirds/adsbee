#pragma once

#include <ti/drivers/UART2.h>

#include "gnss/gnss_fix.hh"
#include "gnss/m10_receiver.hh"
#include "gnss/nmea_parser.hh"
#include "settings.hh"

/**
 * GNSS receiver on module pads 12 (UART TX, DIO_23), 13 (UART RX, DIO_24) and 14 (PPS in, DIO_25).
 *
 * UART1 receives by uDMA into a ring that Update() drains from the main loop, so there is no per-byte interrupt next
 * to the radios' (all share the lowest interrupt priority with the RF core's software interrupt). A u-blox MAX-M10S
 * is found and configured by M10Receiver, which only transmits while searching or configuring.
 */
class GNSSReceiver : private M10Port {
   public:
    // Probed for a MAX-M10S after the current and wanted rates: its power-up default and the interface default.
    static constexpr uint32_t kM10ProbeRates[] = {9600, 38400, 115200};
    static constexpr uint32_t kFixNotifyMinIntervalMs = 1000;

    GNSSReceiver() : m10_(*this, kM10ProbeRates, sizeof(kM10ProbeRates) / sizeof(kM10ProbeRates[0])) {}

    /**
     * Opens or closes the UART for the settings and restarts the receiver search. Keeps the fix and PPS count when
     * only the baud rate changes.
     * @retval False if the UART can't be opened, or a UBX frame is still being sent (try again).
     */
    bool Configure(bool enabled, SettingsManager::GNSSReceiverType type, uint32_t baud);
    // Configure() with the stored settings.
    bool ApplySettings();
    void Update();
    /**
     * Closes the UART and leaves the pads unpowered inputs, e.g. before SYNC sleep (a held UART blocks STANDBY).
     * @retval False while a UBX frame is still being sent.
     */
    bool Stop();

    // The fix with main's freshness rules (NMEAParser::Snapshot). Nothing is valid while the receiver is off.
    GNSSFix Snapshot(uint32_t now_ms) const;
    bool HasValidFix() const;
    // The last fix parsed, without freshness checks.
    const NMEAParser::GNSSFix& fix() const { return parser_.fix(); }
    uint32_t pps_count() const;
    bool IsActive() const { return uart_ != nullptr; }
    const M10Receiver& m10() const { return m10_; }
    uint32_t rx_overruns() const { return rx_overruns_; }

   private:
    // Fits one nonblocking UBX write in the 144 B UART TX ring.
    static constexpr uint16_t kMaxTxFrameSize = 144;
    static constexpr uint16_t kReadChunk = 64;

    bool Open(uint32_t baud);
    bool OpenUART(uint32_t baud);
    void CloseUART();
    void Read(uint32_t now_ms);
    void NotifyFix(uint32_t now_ms);

    // M10Port.
    bool SendUbx(uint8_t cls, uint8_t id, const uint8_t* payload, uint16_t length) override;
    bool Transmitting() const override;
    bool SetBaudrate(uint32_t baud) override;
    uint32_t baudrate() const override { return baud_; }

    UART2_Handle uart_ = nullptr;
    uint32_t baud_ = 0;
    SettingsManager::GNSSReceiverType type_ = SettingsManager::kGNSSReceiverNone;
    uint32_t poll_interval_us_ = 5000;
    uint64_t last_poll_us_ = 0;
    uint32_t rx_overruns_ = 0;
    NMEAParser parser_;
    M10Receiver m10_;

    bool notify_has_emitted_ = false;
    bool notify_last_valid_ = false;
    uint32_t notify_last_ms_ = 0;
};

extern GNSSReceiver gnss_receiver;
