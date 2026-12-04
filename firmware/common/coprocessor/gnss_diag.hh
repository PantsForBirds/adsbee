#pragma once

#include <cstdint>
#include <cstring>

/**
 * GNSS receiver diagnostics, RP2040 -> ESP32 (ObjectDictionary::kAddrGnssDiag).
 *
 * Filled by the RP2040's u-blox MAX-M10 driver from the module's UBX output (UbxDiagParser) and written to the ESP32
 * when the ESP32 asks for it (SCCommand kCmdWriteToSlaveRequireAck on kAddrGnssDiag). Only the ADSBee Winglet asks,
 * so other boards send nothing. Fields keep the UBX units and bit layouts (u-blox M10 SPG 5.10 interface
 * description UBX-21035062) so they can be checked against the document; the consumer converts.
 *
 * Layout rules: packed, little-endian on both chips, version + size first. A change to the layout bumps kVersion; a
 * receiver rejects a block whose version or size differs from its own.
 */
struct __attribute__((packed)) GnssDiag {
    static constexpr uint8_t kVersion = 2;  // 2: assist_clear_id / assist_clear_result (t-0533)
    static constexpr uint8_t kMaxSats = 40;  // NAV-SAT entries kept: used first, then strongest C/N0.

    // Bits of `present` and indices of `age_s`: which UBX messages have arrived since the module was (re)configured.
    enum Msg : uint8_t {
        kMsgNavPvt = 0,
        kMsgNavDop,
        kMsgNavStatus,
        kMsgNavTimeUtc,
        kMsgNavClock,
        kMsgNavPl,
        kMsgNavSat,
        kMsgNavSig,
        kMsgMonRf,
        kMsgMonHw3,
        kMsgMonComms,
        kMsgNavAopStatus,
        kMsgMonVer,
        kMsgSecUniqId,
        kNumMsgs
    };
    static constexpr uint8_t kAgeNever = 0xFF;  // age_s value: never received (or more than 254 s ago).

    uint8_t version;
    uint16_t size;
    uint8_t module_present;  // 1 = a u-blox receiver is configured and answered (the rest is meaningful).
    uint32_t seq;            // + 1 per UBX message parsed into this block.
    uint32_t timestamp_ms;   // RP2040 time the block was copied out (ages below are relative to it).
    uint16_t present;        // 1 << Msg for each message seen.
    uint8_t age_s[kNumMsgs];  // Seconds since each message was parsed, kAgeNever if never.
    uint32_t link_baudrate;  // GNSS UART rate the RP2040 talks to the module at.
    uint8_t full_output;     // 1 = the full diagnostics output is enabled on the module (else MON-RF + NAV-SAT).
    uint8_t parse_errors;    // UBX frames dropped: bad checksum or longer than the parser buffer (saturates).

    struct __attribute__((packed)) NavPvt {  // UBX-NAV-PVT (0x01 0x07)
        uint32_t itow_ms;
        uint16_t year;
        uint8_t month, day, hour, min, sec;
        uint8_t valid;  // b0 validDate, b1 validTime, b2 fullyResolved, b3 validMag
        uint32_t t_acc_ns;
        int32_t nano_ns;
        uint8_t fix_type;  // 0 none, 1 DR, 2 2D, 3 3D, 4 GNSS+DR, 5 time only
        uint8_t flags;     // b0 gnssFixOK, b1 diffSoln, b4..2 psmState, b5 headVehValid, b7..6 carrSoln
        uint8_t flags2;    // b5 confirmedAvai, b6 confirmedDate, b7 confirmedTime
        uint8_t num_sv;    // satellites used in the solution
        int32_t lon_1e7, lat_1e7;
        int32_t height_mm, hmsl_mm;
        uint32_t h_acc_mm, v_acc_mm;
        int32_t vel_n_mmps, vel_e_mmps, vel_d_mmps;
        int32_t g_speed_mmps;
        int32_t head_mot_1e5;
        uint32_t s_acc_mmps;
        uint32_t head_acc_1e5;
        uint16_t p_dop_cent;
        uint16_t flags3;  // b0 invalidLlh, b4..1 lastCorrectionAge, b13 authTime
    } pvt;

    struct __attribute__((packed)) NavDop {  // UBX-NAV-DOP (0x01 0x04), all x0.01
        uint16_t g, p, t, v, h, n, e;
    } dop;

    struct __attribute__((packed)) NavStatus {  // UBX-NAV-STATUS (0x01 0x03)
        uint8_t gps_fix;
        uint8_t flags;     // b0 gpsFixOk, b1 diffSoln, b2 wknSet, b3 towSet
        uint8_t fix_stat;  // b0 diffCorr, b1 carrSolnValid, b7..6 mapMatching
        uint8_t flags2;    // b1..0 psmState, b4..3 spoofDetState (0 unknown, 1 none, 2 spoofing, 3 multiple)
        uint32_t ttff_ms;  // time to first fix (0 = no fix yet since start)
        uint32_t msss_ms;  // ms since module startup / reset
    } status;

    struct __attribute__((packed)) NavTimeUtc {  // UBX-NAV-TIMEUTC (0x01 0x21)
        uint32_t t_acc_ns;
        int32_t nano_ns;
        uint16_t year;
        uint8_t month, day, hour, min, sec;
        uint8_t valid;  // b0 validTOW, b1 validWKN, b2 validUTC, b3 authStatus, b7..4 utcStandard
    } time_utc;

    struct __attribute__((packed)) NavClock {  // UBX-NAV-CLOCK (0x01 0x22)
        int32_t bias_ns;
        int32_t drift_nsps;
        uint32_t t_acc_ns;
        uint32_t f_acc_psps;
    } clock;

    struct __attribute__((packed)) NavPl {  // UBX-NAV-PL (0x01 0x62): protection levels
        uint8_t tmir_coeff;
        int8_t tmir_exp;
        uint8_t pos_valid, pos_frame, vel_valid, vel_frame, time_valid;
        uint8_t pos_invalidity, vel_invalidity, time_invalidity;
        uint32_t pos_mm[3];
        uint32_t vel_mmps[3];
        uint16_t pos_horiz_orient_cdeg;
        uint32_t time_ns;
    } pl;

    struct __attribute__((packed)) MonRf {  // UBX-MON-RF (0x0a 0x38), block 0 (L1, the only one on the M10)
        uint8_t num_blocks;
        uint8_t block_id;
        uint8_t jamming_state;  // 0 unknown/disabled, 1 ok, 2 warning, 3 critical
        uint8_t ant_status;     // 0 INIT, 1 DONTKNOW, 2 OK, 3 SHORT, 4 OPEN
        uint8_t ant_power;      // 0 OFF, 1 ON, 2 DONTKNOW
        uint32_t post_status;
        uint16_t noise_per_ms;
        uint16_t agc_cnt;  // 0..8191 = 0..100 % of maximum gain
        uint8_t cw_suppression;  // 0 none .. 255 strong CW jamming
        int8_t ofs_i;
        uint8_t mag_i;
        int8_t ofs_q;
        uint8_t mag_q;
    } rf;

    struct __attribute__((packed)) MonHw3 {  // UBX-MON-HW3 (0x0a 0x37), header only
        uint8_t flags;  // b0 rtcCalib, b1 safeBoot, b2 xtalAbsent
        uint8_t num_pins;
    } hw3;

    struct __attribute__((packed)) MonComms {  // UBX-MON-COMMS (0x0a 0x36), the UART1 port (or the first one)
        uint8_t tx_errors;  // b0 mem, b1 alloc (TX buffer full)
        uint8_t num_ports;
        uint16_t port_id;
        uint16_t tx_pending;
        uint32_t tx_bytes;
        uint8_t tx_usage_pct, tx_peak_usage_pct;
        uint16_t rx_pending;
        uint32_t rx_bytes;
        uint8_t rx_usage_pct, rx_peak_usage_pct;
        uint16_t overrun_errs;  // 100 ms slots with overruns
        uint8_t prot_ids[4];  // 0 UBX, 1 NMEA, 2 RTCM2, 5 RTCM3, 6 SPARTN, 0xFF none
        uint16_t msgs[4];                 // messages parsed per protocol (prot_ids)
        uint32_t skipped;                            // bytes skipped
    } comms;

    struct __attribute__((packed)) NavAopStatus {  // UBX-NAV-AOPSTATUS (0x01 0x60)
        uint8_t aop_cfg;  // b0 useAOP
        uint8_t status;   // 0 idle, else running
    } aop;

    struct __attribute__((packed)) NavSigSummary {  // UBX-NAV-SIG (0x01 0x43), counted over all signals
        uint8_t num_sigs;      // signals listed
        uint8_t num_tracked;   // C/N0 > 0
        uint8_t num_pr_used;   // pseudorange used
        uint8_t num_cr_used;   // carrier range used
        uint8_t num_do_used;   // Doppler used
        uint8_t num_corr_used; // pseudorange corrections used
        uint8_t num_unhealthy; // health == 2
        uint8_t corr_source;   // of the first signal with corrections (0 none, 1 SBAS, ...)
        uint8_t iono_model;    // of the first used signal (0 none, 1 Klobuchar GPS, 2 SBAS, 3 Klobuchar BDS, 8 dual)
        uint8_t max_cno;       // dBHz
    } sig;

    struct __attribute__((packed)) Sat {  // UBX-NAV-SAT (0x01 0x35) record, as sent by the module
        uint8_t gnss_id;  // 0 GPS, 1 SBAS, 2 Galileo, 3 BeiDou, 5 QZSS, 6 GLONASS
        uint8_t sv_id;
        uint8_t cno;      // dBHz
        int8_t elev_deg;  // out of +/-90: unknown
        int16_t azim_deg;
        int16_t pr_res_dm;
        uint32_t flags;  // b2..0 qualityInd, b3 svUsed, b5..4 health, b6 diffCorr, b10..8 orbitSource,
                             // b11 ephAvail, b12 almAvail, b13 anoAvail, b14 aopAvail, b16 sbasCorrUsed, ...
    };
    uint8_t num_svs;   // NAV-SAT numSvs (may exceed num_sats)
    uint8_t num_sats;  // entries in sats[]
    Sat sats[kMaxSats];

    struct __attribute__((packed)) MonVer {  // UBX-MON-VER (0x0a 0x04), polled once; strings NUL-terminated
        char sw[30];       // e.g. "ROM SPG 5.10 (7b202e)"
        char hw[10];       // e.g. "000A0000"
        char fw[16];       // extension FWVER=
        char prot[8];      // extension PROTVER=
        char mod[16];      // extension MOD=
        char gnss[24];     // the major-GNSS extension, e.g. "GPS;GLO;GAL;BDS"
        char augment[16];  // the augmentation extension, e.g. "SBAS;QZSS"
    } ver;

    uint8_t unique_id[6];  // UBX-SEC-UNIQID (0x27 0x03), polled once

    // The last "clear assistance data" request (AT+GNSS_CLEAR_ASSIST=<id>, the Winglet's GNSS options; t-0533): its id
    // (the ESP32's, 0 = from the console or none yet) and how it ended. Kept while GNSS is off, so a request always gets
    // an answer.
    enum AssistClearResult : uint8_t { kAssistClearNone = 0, kAssistCleared = 1, kAssistClearNoAnswer = 2 };
    uint8_t assist_clear_id;
    uint8_t assist_clear_result;

    // All zero (plain data, so one memset instead of a per-field constructor), then the header, ages and protocol ids.
    GnssDiag() {
        memset(static_cast<void*>(this), 0, sizeof(*this));
        version = kVersion;
        size = sizeof(GnssDiag);
        memset(age_s, kAgeNever, sizeof(age_s));
        memset(comms.prot_ids, 0xFF, sizeof(comms.prot_ids));
    }
    bool Has(Msg m) const { return (present >> m) & 1; }

    // A UART rate as the standard rate it stands for (u-blox CFG-UART1-BAUDRATE values), or itself if none is within 2 %.
    // Firmware before #222 (7db4a960) stored the RP2040's hardware-rounded rate (38400 -> 38399, 115200 -> 115207), and
    // those settings survive updates; the UART can't tell them apart, so rate thresholds compare nominal rates.
    static constexpr uint32_t NominalBaud(uint32_t rate) {
        constexpr uint32_t kStd[] = {4800, 9600, 19200, 38400, 57600, 115200, 230400, 460800, 921600};
        for (uint32_t s : kStd) {
            const uint32_t diff = rate > s ? rate - s : s - rate;
            if (static_cast<uint64_t>(diff) * 50 <= s) return s;
        }
        return rate;
    }
    // The full diagnostics output (UbloxMAXM10::kDiagOutputs, ~410 B/s) is only turned on at this link rate or faster:
    // 9600 baud (960 B/s) has no room for it next to the NMEA. The ESP32 says so on the page when full_output is 0.
    static constexpr uint32_t kFullOutputMinBaud = 38400;
    static constexpr bool FullOutputFits(uint32_t link_baudrate) {
        return NominalBaud(link_baudrate) >= kFullOutputMinBaud;
    }
};

static_assert(GnssDiag::kNumMsgs <= 16, "GnssDiag::present is 16 bits.");
static_assert(sizeof(GnssDiag::Sat) == 12, "GnssDiag::Sat is the UBX-NAV-SAT record.");
// Both chips must agree on this size; a change bumps GnssDiag::kVersion.
static_assert(sizeof(GnssDiag) == 892, "GnssDiag layout changed: bump kVersion and update this size.");

#ifdef ON_PICO
// RP2040: the current block (module_present = 0 without a u-blox receiver), in static storage (too big for the 2 KB
// core stack). Defined with the GNSS receivers. Also asks the receiver to turn its full diagnostics output on (it stays
// on until the module is reconfigured).
GnssDiag& GetGnssDiagForCoprocessor();
// Clears the enabled receiver's assistance data (GNSSReceiver::ClearAssistData) and records id + the result for the
// block (assist_clear_id / assist_clear_result), also when GNSS is off. @retval True if cleared and answering.
bool ClearGnssAssistData(uint8_t id);
#endif
