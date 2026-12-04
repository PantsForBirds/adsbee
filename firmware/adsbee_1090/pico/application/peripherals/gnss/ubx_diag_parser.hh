#pragma once

#include <cstdint>

#include "gnss_diag.hh"

/**
 * Streaming parser for the u-blox UBX diagnostics output (u-blox M10 SPG 5.10, UBX-21035062) into a GnssDiag block.
 *
 * Fed one byte at a time from the GNSS UART stream (which also carries NMEA). A frame is parsed only once its
 * Fletcher checksum verifies, so a corrupted frame never changes the block. No hardware dependencies (host tested).
 */
class UbxDiagParser {
   public:
    // Longest payload kept: NAV-SAT with 127 satellites, NAV-SIG with 95 signals. Longer frames are skipped.
    static constexpr uint16_t kMaxPayloadLen = 1536;

    static constexpr uint8_t kClassNav = 0x01;
    static constexpr uint8_t kClassMon = 0x0A;
    static constexpr uint8_t kClassSec = 0x27;
    static constexpr uint8_t kIdNavStatus = 0x03, kIdNavDop = 0x04, kIdNavPvt = 0x07, kIdNavTimeUtc = 0x21,
                             kIdNavClock = 0x22, kIdNavSat = 0x35, kIdNavSig = 0x43, kIdNavAopStatus = 0x60,
                             kIdNavPl = 0x62;
    static constexpr uint8_t kIdMonVer = 0x04, kIdMonComms = 0x36, kIdMonHw3 = 0x37, kIdMonRf = 0x38;
    static constexpr uint8_t kIdSecUniqId = 0x03;
    static constexpr uint16_t kUart1PortId = 0x0100;  // MON-COMMS port id of UART1 (integration manual).

    /**
     * Feed one received byte.
     * @param[in] now_ms Time of arrival, for the message ages.
     * @retval True if this byte completed a frame that was parsed into the block.
     */
    bool Ingest(uint8_t b, uint32_t now_ms);

    /**
     * Parse one complete, checksum-verified UBX payload into the block.
     * @retval True if the class/id is a diagnostics message and the payload was long enough.
     */
    bool ParsePayload(uint8_t msg_class, uint8_t msg_id, const uint8_t* payload, uint16_t len, uint32_t now_ms);

    /** Copy the block out with timestamp_ms = now_ms and the message ages filled in. */
    void Snapshot(GnssDiag& out, uint32_t now_ms) const;

    /** Forget every message (module reconfigured or replaced). Keeps MON-VER / SEC-UNIQID unless all is true. */
    void Clear(bool all);

    const GnssDiag& diag() const { return diag_; }
    GnssDiag& diag() { return diag_; }

    // Per-message decoders (payload = the UBX payload, no header or checksum). False if the payload is too short.
    static bool ParseNavPvt(const uint8_t* p, uint16_t len, GnssDiag::NavPvt& out);
    static bool ParseNavDop(const uint8_t* p, uint16_t len, GnssDiag::NavDop& out);
    static bool ParseNavStatus(const uint8_t* p, uint16_t len, GnssDiag::NavStatus& out);
    static bool ParseNavTimeUtc(const uint8_t* p, uint16_t len, GnssDiag::NavTimeUtc& out);
    static bool ParseNavClock(const uint8_t* p, uint16_t len, GnssDiag::NavClock& out);
    static bool ParseNavPl(const uint8_t* p, uint16_t len, GnssDiag::NavPl& out);
    static bool ParseNavAopStatus(const uint8_t* p, uint16_t len, GnssDiag::NavAopStatus& out);
    static bool ParseNavSig(const uint8_t* p, uint16_t len, GnssDiag::NavSigSummary& out);
    // Keeps up to GnssDiag::kMaxSats: satellites used in the solution first, then the strongest; sorted by GNSS, SV.
    static bool ParseNavSat(const uint8_t* p, uint16_t len, GnssDiag& out);
    static bool ParseMonRf(const uint8_t* p, uint16_t len, GnssDiag::MonRf& out);
    static bool ParseMonHw3(const uint8_t* p, uint16_t len, GnssDiag::MonHw3& out);
    static bool ParseMonComms(const uint8_t* p, uint16_t len, GnssDiag::MonComms& out);
    static bool ParseMonVer(const uint8_t* p, uint16_t len, GnssDiag::MonVer& out);
    static bool ParseSecUniqId(const uint8_t* p, uint16_t len, uint8_t (&out)[6]);

    // ---- UBX-CFG-RST (0x06 0x04): clear the assistance data (t-0533, AT+GNSS_CLEAR_ASSIST, Winglet GNSS options) ----
    // navBbrMask bits (M10 SPG 5.10 3.10.2): eph 0, alm 1, health 2, klob 3, pos 4, clkd 5, osc 6, utc 7, rtc 8, aop 15.
    // Cleared: ephemeris, almanac, health, Klobuchar, last position, clock drift, AssistNow Autonomous orbits. Kept: the
    // oscillator and RTC calibration and the UTC / leap-second parameters (hardware state, not assistance data), and
    // all configuration (CFG-RST never touches the configuration layers).
    static constexpr uint16_t kNavBbrAssistData = 0x803F;
    // resetMode 0x02 = controlled software reset, GNSS only: the processor does not reset, so the RAM configuration
    // (UART rate, message output, the RAM-only diagnostics output) stays; only the navigation engine restarts.
    static constexpr uint8_t kResetModeGnssOnly = 0x02;
    static constexpr uint8_t kClassCfg = 0x06, kIdCfgRst = 0x04;
    static constexpr uint16_t kCfgRstFrameLen = 6 + 4 + 2;

    // A UBX frame: sync, class, id, length, payload, Fletcher checksum. @retval Bytes written (0 if cap is too small).
    static uint16_t BuildFrame(uint8_t msg_class, uint8_t msg_id, const uint8_t* payload, uint16_t len, uint8_t* out,
                               uint16_t cap);
    // UBX-CFG-RST with this navBbrMask and resetMode. @retval kCfgRstFrameLen.
    static uint16_t BuildCfgRst(uint16_t nav_bbr_mask, uint8_t reset_mode, uint8_t (&out)[kCfgRstFrameLen]);

   private:
    enum class State : uint8_t { kSync1, kSync2, kClass, kId, kLen1, kLen2, kPayload, kCkA, kCkB };
    void Mark(GnssDiag::Msg m, uint32_t now_ms);
    void CountError();

    State state_ = State::kSync1;
    uint8_t class_ = 0, id_ = 0, ck_a_ = 0, ck_b_ = 0, rx_ck_a_ = 0;
    uint16_t len_ = 0, idx_ = 0;
    uint8_t buf_[kMaxPayloadLen];
    uint32_t last_ms_[GnssDiag::kNumMsgs] = {0};
    GnssDiag diag_;
};
