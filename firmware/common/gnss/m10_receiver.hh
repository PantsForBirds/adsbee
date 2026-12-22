#pragma once

#include <cstdint>

#include "gnss/ubx.hh"

// The UART a u-blox MAX-M10S is connected to, as the product drives it.
class M10Port {
   public:
    virtual ~M10Port() = default;
    // Sends one UBX frame. @retval False while the port can't take it; M10Receiver tries again on a later Update().
    virtual bool SendUbx(uint8_t cls, uint8_t id, const uint8_t* payload, uint16_t length) = 0;
    // True until everything sent has left the UART.
    virtual bool Transmitting() const = 0;
    // Moves the host UART to baud. @retval False if it can't now; M10Receiver tries again on a later Update().
    virtual bool SetBaudrate(uint32_t baud) = 0;
    virtual uint32_t baudrate() const = 0;
};

/**
 * Finds a MAX-M10S on its UART, commands it to the wanted baud rate and keeps the NMEA output we parse (GGA, RMC, GST)
 * configured. Never blocks: call Update() from the main loop and feed every received byte to Ingest().
 *
 * It sends only while searching and configuring. The profile is read back first and written only if it differs, so a
 * receiver that already holds it keeps its fix. Once configured, NMEA sentences are the liveness signal; when they
 * stop, it searches again. While no receiver answers, rounds of probes back off up to kMaxBackoffMs apart.
 */
class M10Receiver {
   public:
    static constexpr uint32_t kProbeTimeoutMs = 500;     // UBX-MON-VER reply, per baud rate tried.
    static constexpr uint32_t kReplyTimeoutMs = 1000;    // UBX-CFG-VALGET reply or UBX-ACK.
    static constexpr uint32_t kBaudSwitchSettleMs = 100;  // Integration manual: ~100 ms before input at a new rate.
    static constexpr uint32_t kMinBackoffMs = 2000;
    static constexpr uint32_t kMaxBackoffMs = 64000;
    static constexpr uint32_t kSilenceTimeoutMs = 5000;  // No NMEA sentence this long: search again.
    static constexpr uint8_t kMaxProbeRates = 6;

    // CFG-UART1-BAUDRATE and the profile items, from the u-blox M10 SPG 5.10 interface description.
    static constexpr uint32_t kCfgUart1Baudrate = 0x40520001;  // U4
    struct ConfigItem {
        uint32_t key;  // Value size is encoded in bits 30..28.
        uint8_t value;
    };
    static constexpr ConfigItem kProfile[] = {
        {0x209100bb, 1},  // CFG-MSGOUT-NMEA_ID_GGA_UART1
        {0x209100ac, 1},  // CFG-MSGOUT-NMEA_ID_RMC_UART1
        {0x209100d4, 1},  // CFG-MSGOUT-NMEA_ID_GST_UART1: altitude error estimate.
        {0x209100c0, 0},  // CFG-MSGOUT-NMEA_ID_GSA_UART1
        {0x209100c5, 0},  // CFG-MSGOUT-NMEA_ID_GSV_UART1
        {0x209100ca, 0},  // CFG-MSGOUT-NMEA_ID_GLL_UART1
        {0x209100b1, 0},  // CFG-MSGOUT-NMEA_ID_VTG_UART1
    };
    static constexpr uint16_t kNumProfileItems = sizeof(kProfile) / sizeof(kProfile[0]);

    enum class State : uint8_t {
        kIdle,
        kProbe,          // Send UBX-MON-VER at the next rate.
        kAwaitProbe,
        kBackoff,        // Nobody answered at any rate.
        kSetBaud,        // Found at another rate: send CFG-UART1-BAUDRATE.
        kDrainBaud,      // CFG-UART1-BAUDRATE sent; wait for it to leave, then settle.
        kSwitchBaud,
        kGetConfig,
        kAwaitConfig,
        kSetConfig,
        kAwaitAck,
        kReady
    };

    /**
     * @param[in] probe_rates Rates a receiver may be at, most likely first after the current and wanted rates. At most
     * kMaxProbeRates.
     */
    M10Receiver(M10Port& port, const uint32_t* probe_rates, uint8_t num_probe_rates);

    // Searches for the receiver and moves it to baud.
    void Start(uint32_t baud, uint32_t now_ms);
    void Stop() { state_ = State::kIdle; }
    void Update(uint32_t now_ms);

    /**
     * @retval True if the byte is not part of a UBX frame (pass it on to the NMEA parser).
     */
    bool Ingest(uint8_t byte, uint32_t now_ms);

    // Call for every NMEA sentence parsed: the liveness signal once configured.
    void OnNMEASentence(uint32_t now_ms) { last_nmea_ms_ = now_ms; }

    bool IsConfigured() const { return state_ == State::kReady; }
    State state() const { return state_; }
    uint32_t target_baud() const { return target_baud_; }
    uint32_t backoff_ms() const { return backoff_ms_; }

   private:
    // Starts a round of probes: the current rate, the wanted rate, then probe_rates.
    void StartRound();
    void OnMessage(const UBX::Message& message, uint32_t now_ms);
    // @retval True if a UBX-CFG-VALGET RAM reply holds exactly the profile's values.
    static bool ProfileMatches(const UBX::Message& message);
    bool SendConfig(bool set);

    M10Port& port_;
    uint32_t probe_rates_[kMaxProbeRates] = {};
    uint8_t num_probe_rates_ = 0;
    uint32_t round_[kMaxProbeRates + 2] = {};
    uint8_t round_size_ = 0;
    uint8_t probe_index_ = 0;

    UBX::Parser parser_;
    State state_ = State::kIdle;
    uint32_t state_start_ms_ = 0;
    uint32_t target_baud_ = 0;
    uint32_t backoff_ms_ = kMinBackoffMs;
    uint32_t last_nmea_ms_ = 0;
    bool profile_written_ = false;
};
