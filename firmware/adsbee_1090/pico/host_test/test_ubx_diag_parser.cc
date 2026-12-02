#include <cstring>
#include <string>
#include <vector>

#include "gtest/gtest.h"
#include "ubx_diag_parser.hh"
#include "ubx_diag_vectors.hh"

// Expected values: decoded independently by the t-0282 analysis tool (nuc/gnss_ubx.py) and the t-0279 snapshot
// summaries (b1_snap2.txt) from the same captures.

using namespace ubx_vectors;

namespace {

// A UBX frame (sync, class, id, length, payload, Fletcher checksum) around a payload.
std::vector<uint8_t> Frame(uint8_t c, uint8_t id, const uint8_t* p, uint16_t len) {
    std::vector<uint8_t> f = {0xB5, 0x62, c, id, static_cast<uint8_t>(len & 0xFF), static_cast<uint8_t>(len >> 8)};
    f.insert(f.end(), p, p + len);
    uint8_t a = 0, b = 0;
    for (size_t i = 2; i < f.size(); i++) {
        a = static_cast<uint8_t>(a + f[i]);
        b = static_cast<uint8_t>(b + a);
    }
    f.push_back(a);
    f.push_back(b);
    return f;
}

void Feed(UbxDiagParser& parser, const std::vector<uint8_t>& bytes, uint32_t now_ms) {
    for (uint8_t b : bytes) parser.Ingest(b, now_ms);
}

}  // namespace

TEST(UbxDiagParser, NavPvt3DFix) {
    GnssDiag::NavPvt pvt;
    ASSERT_TRUE(UbxDiagParser::ParseNavPvt(kB1Loc0NavPvt, sizeof(kB1Loc0NavPvt), pvt));
    EXPECT_EQ(pvt.itow_ms, 530216000u);
    EXPECT_EQ(pvt.year, 2026);
    EXPECT_EQ(pvt.month, 11);
    EXPECT_EQ(pvt.day, 14);
    EXPECT_EQ(pvt.hour, 3);
    EXPECT_EQ(pvt.min, 16);
    EXPECT_EQ(pvt.sec, 38);
    EXPECT_EQ(pvt.valid, 0x37);
    EXPECT_EQ(pvt.t_acc_ns, 29u);
    EXPECT_EQ(pvt.fix_type, 3);
    EXPECT_EQ(pvt.flags & 1, 1);  // gnssFixOK
    EXPECT_EQ(pvt.num_sv, 7);
    EXPECT_EQ(pvt.lat_1e7, 374611000);  // KPAO (vectors: position replaced)
    EXPECT_EQ(pvt.lon_1e7, -1221150000);
    EXPECT_EQ(pvt.height_mm, 31427);
    EXPECT_EQ(pvt.hmsl_mm, 61461);
    EXPECT_EQ(pvt.h_acc_mm, 2254u);
    EXPECT_EQ(pvt.v_acc_mm, 4038u);
    EXPECT_EQ(pvt.g_speed_mmps, 33);
    EXPECT_EQ(pvt.s_acc_mmps, 269u);
    EXPECT_EQ(pvt.p_dop_cent, 300);
}

TEST(UbxDiagParser, NavPvtNoFix) {
    GnssDiag::NavPvt pvt;
    ASSERT_TRUE(UbxDiagParser::ParseNavPvt(kR0dB1NavPvt, sizeof(kR0dB1NavPvt), pvt));
    EXPECT_EQ(pvt.fix_type, 0);
    EXPECT_EQ(pvt.flags & 1, 0);
    EXPECT_EQ(pvt.num_sv, 0);
    EXPECT_EQ(pvt.h_acc_mm, 4294967295u);  // the module's "unknown"
    EXPECT_EQ(pvt.t_acc_ns, 20041210u);
    EXPECT_EQ(pvt.p_dop_cent, 9999);
    EXPECT_FALSE(UbxDiagParser::ParseNavPvt(kR0dB1NavPvt, 91, pvt));  // short payload
}

TEST(UbxDiagParser, NavDopNoFix) {
    GnssDiag::NavDop dop;
    ASSERT_TRUE(UbxDiagParser::ParseNavDop(kR0dB1NavDop, sizeof(kR0dB1NavDop), dop));
    EXPECT_EQ(dop.g, 9999);
    EXPECT_EQ(dop.p, 9999);
    EXPECT_EQ(dop.t, 9999);
    EXPECT_EQ(dop.v, 9999);
    EXPECT_EQ(dop.h, 9999);
    EXPECT_FALSE(UbxDiagParser::ParseNavDop(kR0dB1NavDop, 17, dop));
}

TEST(UbxDiagParser, NavStatus) {
    GnssDiag::NavStatus st;
    ASSERT_TRUE(UbxDiagParser::ParseNavStatus(kB1Snap2NavStatus, sizeof(kB1Snap2NavStatus), st));
    EXPECT_EQ(st.gps_fix, 3);
    EXPECT_EQ(st.flags, 0xdd);
    EXPECT_EQ((st.flags2 >> 3) & 3, 1);  // spoofDetState: no spoofing indicated
    EXPECT_EQ(st.ttff_ms, 6387u);
    EXPECT_EQ(st.msss_ms, 2353386u);
    ASSERT_TRUE(UbxDiagParser::ParseNavStatus(kR0dB1NavStatus, sizeof(kR0dB1NavStatus), st));
    EXPECT_EQ(st.gps_fix, 0);
    EXPECT_EQ(st.ttff_ms, 0u);
    EXPECT_EQ(st.msss_ms, 3135056u);
}

TEST(UbxDiagParser, NavClock) {
    GnssDiag::NavClock clk;
    ASSERT_TRUE(UbxDiagParser::ParseNavClock(kB1Snap2NavClock, sizeof(kB1Snap2NavClock), clk));
    EXPECT_EQ(clk.bias_ns, -592339);
    EXPECT_EQ(clk.drift_nsps, -329);
    EXPECT_EQ(clk.t_acc_ns, 63u);
    EXPECT_EQ(clk.f_acc_psps, 4421u);
}

TEST(UbxDiagParser, MonRfBothBoards) {
    GnssDiag::MonRf rf;
    ASSERT_TRUE(UbxDiagParser::ParseMonRf(kB1Snap2MonRf, sizeof(kB1Snap2MonRf), rf));
    EXPECT_EQ(rf.num_blocks, 1);
    EXPECT_EQ(rf.jamming_state, 0);
    EXPECT_EQ(rf.ant_status, 1);  // DONTKNOW (board 1: generic profile)
    EXPECT_EQ(rf.ant_power, 2);
    EXPECT_EQ(rf.noise_per_ms, 82);
    EXPECT_EQ(rf.agc_cnt, 3534);
    EXPECT_EQ(rf.cw_suppression, 27);
    EXPECT_EQ(rf.ofs_i, 8);
    EXPECT_EQ(rf.mag_i, 143);
    EXPECT_EQ(rf.ofs_q, 7);
    EXPECT_EQ(rf.mag_q, 146);
    ASSERT_TRUE(UbxDiagParser::ParseMonRf(kB1Loc0MonRf, sizeof(kB1Loc0MonRf), rf));
    EXPECT_EQ(rf.cw_suppression, 79);  // the highest in every capture
    EXPECT_EQ(rf.agc_cnt, 4092);
    ASSERT_TRUE(UbxDiagParser::ParseMonRf(kB2Loc0MonRf, sizeof(kB2Loc0MonRf), rf));
    EXPECT_EQ(rf.ant_status, 2);  // OK (board 2: MAX-M10S profile)
    EXPECT_EQ(rf.ant_power, 1);
    EXPECT_EQ(rf.noise_per_ms, 101);
    EXPECT_FALSE(UbxDiagParser::ParseMonRf(kB2Loc0MonRf, 27, rf));
}

TEST(UbxDiagParser, MonHw3) {
    GnssDiag::MonHw3 hw3;
    ASSERT_TRUE(UbxDiagParser::ParseMonHw3(kB1Snap2MonHw3, sizeof(kB1Snap2MonHw3), hw3));
    EXPECT_EQ(hw3.num_pins, 8);
    EXPECT_EQ(hw3.flags, 0x01);  // rtcCalib
}

TEST(UbxDiagParser, MonComms) {
    GnssDiag::MonComms c;
    ASSERT_TRUE(UbxDiagParser::ParseMonComms(kB1Snap2MonComms, sizeof(kB1Snap2MonComms), c));
    EXPECT_EQ(c.num_ports, 1);
    EXPECT_EQ(c.port_id, UbxDiagParser::kUart1PortId);
    EXPECT_EQ(c.tx_errors, 0);
    EXPECT_EQ(c.tx_bytes, 1159150u);
    EXPECT_EQ(c.rx_bytes, 12318u);
    EXPECT_EQ(c.overrun_errs, 0);
    EXPECT_EQ(c.skipped, 0u);
    EXPECT_EQ(c.prot_ids[0], 0);  // UBX
    EXPECT_EQ(c.prot_ids[1], 1);  // NMEA
    EXPECT_EQ(c.prot_ids[2], 0xFF);
}

TEST(UbxDiagParser, MonVerGenericAndMaxM10sProfiles) {
    GnssDiag::MonVer v;
    ASSERT_TRUE(UbxDiagParser::ParseMonVer(kB2Snap3MonVer, sizeof(kB2Snap3MonVer), v));
    EXPECT_STREQ(v.sw, "ROM SPG 5.10 (7b202e)");
    EXPECT_STREQ(v.hw, "000A0000");
    EXPECT_STREQ(v.fw, "SPG 5.10");
    EXPECT_STREQ(v.prot, "34.10");
    EXPECT_STREQ(v.mod, "MAX-M10S");
    EXPECT_STREQ(v.gnss, "GPS;GLO;GAL;BDS");
    EXPECT_STREQ(v.augment, "SBAS;QZSS");
    // Board 1 at the time had the generic profile: no MOD= extension.
    ASSERT_TRUE(UbxDiagParser::ParseMonVer(kB1Snap2MonVer, sizeof(kB1Snap2MonVer), v));
    EXPECT_STREQ(v.mod, "");
    EXPECT_STREQ(v.gnss, "GPS;GLO;GAL;BDS");
}

TEST(UbxDiagParser, SecUniqId) {
    uint8_t id[6];
    ASSERT_TRUE(UbxDiagParser::ParseSecUniqId(kB1Snap2SecUniqId, sizeof(kB1Snap2SecUniqId), id));
    const uint8_t expect[6] = {0xdb, 0x97, 0x28, 0x0f, 0x2a, 0x54};
    EXPECT_EQ(memcmp(id, expect, 6), 0);
}

TEST(UbxDiagParser, NavSat) {
    GnssDiag d;
    ASSERT_TRUE(UbxDiagParser::ParseNavSat(kB1Snap2NavSat, sizeof(kB1Snap2NavSat), d));
    EXPECT_EQ(d.num_svs, 21);
    EXPECT_EQ(d.num_sats, 21);
    int used = 0, tracked = 0, max_cno = 0;
    for (int i = 0; i < d.num_sats; i++) {
        used += (d.sats[i].flags >> 3) & 1;
        tracked += d.sats[i].cno > 0;
        max_cno = std::max<int>(max_cno, d.sats[i].cno);
    }
    EXPECT_EQ(used, 5);
    EXPECT_EQ(tracked, 9);
    EXPECT_EQ(max_cno, 23);
    // First record: G5 C/N0 9, el 16, az 160, quality 3, healthy, almanac orbit.
    EXPECT_EQ(d.sats[0].gnss_id, 0);
    EXPECT_EQ(d.sats[0].sv_id, 5);
    EXPECT_EQ(d.sats[0].cno, 9);
    EXPECT_EQ(d.sats[0].elev_deg, 16);
    EXPECT_EQ(d.sats[0].azim_deg, 160);
    EXPECT_EQ(d.sats[0].flags & 7, 3u);
    EXPECT_EQ((d.sats[0].flags >> 4) & 3, 1u);
    EXPECT_EQ((d.sats[0].flags >> 8) & 7, 2u);
    // Elevation out of range = unknown (R0d, board 1, indoors at a window).
    ASSERT_TRUE(UbxDiagParser::ParseNavSat(kR0dB1NavSat, sizeof(kR0dB1NavSat), d));
    EXPECT_EQ(d.num_sats, 3);
    EXPECT_EQ(d.sats[0].sv_id, 11);
    EXPECT_EQ(d.sats[0].elev_deg, -91);
}

TEST(UbxDiagParser, NavSatKeepsUsedThenStrongest) {
    // 60 satellites built from the 21 real records (svId offset per copy): only kMaxSats are kept, every used one
    // and then the strongest, sorted by (GNSS, SV).
    const uint8_t n_real = kB1Snap2NavSat[5];
    const uint8_t n = 60;
    std::vector<uint8_t> p(8 + 12 * n);
    memcpy(p.data(), kB1Snap2NavSat, 8);
    p[5] = n;
    for (int k = 0; k < n; k++) {
        memcpy(&p[8 + 12 * k], &kB1Snap2NavSat[8 + 12 * (k % n_real)], 12);
        p[8 + 12 * k + 1] = static_cast<uint8_t>(p[8 + 12 * k + 1] + 100 * (k / n_real));
    }
    GnssDiag d;
    ASSERT_TRUE(UbxDiagParser::ParseNavSat(p.data(), p.size(), d));
    EXPECT_EQ(d.num_svs, 60);
    EXPECT_EQ(d.num_sats, GnssDiag::kMaxSats);
    int used = 0, min_kept_cno = 255;
    for (int i = 0; i < d.num_sats; i++) {
        used += (d.sats[i].flags >> 3) & 1;
        if (!((d.sats[i].flags >> 3) & 1)) min_kept_cno = std::min<int>(min_kept_cno, d.sats[i].cno);
        if (i > 0) {
            const auto& a = d.sats[i - 1];
            const auto& b = d.sats[i];
            EXPECT_TRUE(a.gnss_id < b.gnss_id || (a.gnss_id == b.gnss_id && a.sv_id < b.sv_id));
        }
    }
    // Every used satellite is kept (there are fewer than kMaxSats of them).
    int used_in = 0, dropped_max_cno = 0;
    for (int k = 0; k < n; k++) used_in += (p[8 + 12 * k + 8] >> 3) & 1;
    EXPECT_EQ(used, used_in);
    // Nothing dropped is stronger than the weakest unused satellite kept.
    for (int k = 0; k < n; k++) {
        const uint8_t sv = p[8 + 12 * k + 1], g = p[8 + 12 * k];
        bool kept = false;
        for (int i = 0; i < d.num_sats; i++) kept |= d.sats[i].sv_id == sv && d.sats[i].gnss_id == g;
        if (!kept) dropped_max_cno = std::max<int>(dropped_max_cno, p[8 + 12 * k + 2]);
    }
    EXPECT_LE(dropped_max_cno, min_kept_cno);
}

TEST(UbxDiagParser, NavSigSummary) {
    GnssDiag::NavSigSummary s;
    ASSERT_TRUE(UbxDiagParser::ParseNavSig(kB1Snap2NavSig, sizeof(kB1Snap2NavSig), s));
    EXPECT_EQ(s.num_sigs, 20);
    EXPECT_EQ(s.num_tracked, 9);
    EXPECT_EQ(s.num_pr_used, 5);
    EXPECT_EQ(s.num_cr_used, 0);
    EXPECT_EQ(s.num_do_used, 5);
    EXPECT_EQ(s.num_unhealthy, 0);
    EXPECT_EQ(s.num_corr_used, 0);
    EXPECT_EQ(s.iono_model, 1);  // Klobuchar (GPS)
    EXPECT_EQ(s.max_cno, 23);
    EXPECT_FALSE(UbxDiagParser::ParseNavSig(kB1Snap2NavSig, sizeof(kB1Snap2NavSig) - 1, s));
}

// Messages the captures don't hold (the loggers never polled them): payloads built from the interface description's
// byte layout (u-blox M10 SPG 5.10 UBX-21035062 sections 3.15.24, 3.15.8, 3.15.1).
TEST(UbxDiagParser, NavTimeUtcFromLayout) {
    uint8_t p[20] = {0};
    p[4] = 25;                         // tAcc 25 ns
    p[8] = 0x18, p[9] = 0xfc, p[10] = 0xff, p[11] = 0xff;  // nano -1000
    p[12] = 0xea, p[13] = 0x07;        // 2026
    p[14] = 11, p[15] = 14, p[16] = 3, p[17] = 16, p[18] = 38;
    p[19] = 0x07;                      // validTOW, validWKN, validUTC
    GnssDiag::NavTimeUtc t;
    ASSERT_TRUE(UbxDiagParser::ParseNavTimeUtc(p, sizeof(p), t));
    EXPECT_EQ(t.t_acc_ns, 25u);
    EXPECT_EQ(t.nano_ns, -1000);
    EXPECT_EQ(t.year, 2026);
    EXPECT_EQ(t.sec, 38);
    EXPECT_EQ(t.valid, 0x07);
}

TEST(UbxDiagParser, NavPlFromLayout) {
    uint8_t p[52] = {0};
    p[0] = 1, p[1] = 1, p[2] = static_cast<uint8_t>(-5), p[3] = 1, p[4] = 3, p[8] = 0;
    p[16] = 0x10, p[17] = 0x27;  // plPos1 10000 mm
    p[40] = 0x28, p[41] = 0x23;  // orientation 90.00 deg
    p[44] = 50;                  // plTime 50 ns
    GnssDiag::NavPl pl;
    ASSERT_TRUE(UbxDiagParser::ParseNavPl(p, sizeof(p), pl));
    EXPECT_EQ(pl.tmir_exp, -5);
    EXPECT_EQ(pl.pos_valid, 1);
    EXPECT_EQ(pl.pos_frame, 3);
    EXPECT_EQ(pl.pos_mm[0], 10000u);
    EXPECT_EQ(pl.pos_horiz_orient_cdeg, 9000);
    EXPECT_EQ(pl.time_ns, 50u);
}

TEST(UbxDiagParser, NavAopStatusFromLayout) {
    uint8_t p[16] = {0};
    p[4] = 1, p[5] = 1;
    GnssDiag::NavAopStatus a;
    ASSERT_TRUE(UbxDiagParser::ParseNavAopStatus(p, sizeof(p), a));
    EXPECT_EQ(a.aop_cfg, 1);
    EXPECT_EQ(a.status, 1);
}

TEST(UbxDiagParser, StreamWithNmeaAndBadFrames) {
    UbxDiagParser parser;
    std::vector<uint8_t> s;
    const char* gga = "$GNGGA,034721.00,3727.66600,N,12206.90000,W,1,04,6.77,62.0,M,-30.0,M,,*42\r\n";  // position: KPAO (the capture site is private)
    s.insert(s.end(), gga, gga + strlen(gga));
    auto pvt = Frame(0x01, 0x07, kB1Loc0NavPvt, sizeof(kB1Loc0NavPvt));
    auto sat = Frame(0x01, 0x35, kB1Snap2NavSat, sizeof(kB1Snap2NavSat));
    auto rf = Frame(0x0A, 0x38, kB1Loc0MonRf, sizeof(kB1Loc0MonRf));
    auto ver = Frame(0x0A, 0x04, kB2Snap3MonVer, sizeof(kB2Snap3MonVer));
    auto bad = Frame(0x0A, 0x38, kB2Loc0MonRf, sizeof(kB2Loc0MonRf));
    bad[10] ^= 0x01;  // corrupt a payload byte: checksum fails, the board-1 RF block must stay
    s.insert(s.end(), pvt.begin(), pvt.end());
    s.insert(s.end(), gga, gga + strlen(gga));
    s.insert(s.end(), sat.begin(), sat.end());
    s.insert(s.end(), rf.begin(), rf.end());
    s.insert(s.end(), bad.begin(), bad.end());
    s.insert(s.end(), ver.begin(), ver.end());
    Feed(parser, s, 1000);
    const GnssDiag& d = parser.diag();
    EXPECT_TRUE(d.Has(GnssDiag::kMsgNavPvt));
    EXPECT_TRUE(d.Has(GnssDiag::kMsgNavSat));
    EXPECT_TRUE(d.Has(GnssDiag::kMsgMonRf));
    EXPECT_TRUE(d.Has(GnssDiag::kMsgMonVer));
    EXPECT_FALSE(d.Has(GnssDiag::kMsgNavDop));
    EXPECT_EQ(d.seq, 4u);
    EXPECT_EQ(d.parse_errors, 1);
    EXPECT_EQ(d.pvt.num_sv, 7);
    EXPECT_EQ(d.num_sats, 21);
    EXPECT_EQ(d.rf.cw_suppression, 79);
    EXPECT_STREQ(d.ver.mod, "MAX-M10S");

    // Ages: 3.5 s later everything seen is 3 s old, the rest never.
    GnssDiag out;
    parser.Snapshot(out, 4500);
    EXPECT_EQ(out.timestamp_ms, 4500u);
    EXPECT_EQ(out.age_s[GnssDiag::kMsgNavPvt], 3);
    EXPECT_EQ(out.age_s[GnssDiag::kMsgNavDop], GnssDiag::kAgeNever);
    parser.Snapshot(out, 1000 + 300000);
    EXPECT_EQ(out.age_s[GnssDiag::kMsgNavPvt], GnssDiag::kAgeNever);  // > 254 s

    // Clear(false) keeps the module identity, forgets the rest.
    parser.Clear(false);
    EXPECT_TRUE(parser.diag().Has(GnssDiag::kMsgMonVer));
    EXPECT_FALSE(parser.diag().Has(GnssDiag::kMsgNavPvt));
    EXPECT_STREQ(parser.diag().ver.mod, "MAX-M10S");
    EXPECT_EQ(parser.diag().num_sats, 0);
    parser.Clear(true);
    EXPECT_EQ(parser.diag().present, 0);
}

TEST(UbxDiagParser, OversizedFrameIsSkippedAndStreamResyncs) {
    UbxDiagParser parser;
    std::vector<uint8_t> big(UbxDiagParser::kMaxPayloadLen + 8, 0);
    big[5] = 0;  // numSvs 0 but the frame is longer than the buffer
    auto f = Frame(0x01, 0x35, big.data(), big.size());
    auto rf = Frame(0x0A, 0x38, kB2Loc0MonRf, sizeof(kB2Loc0MonRf));
    Feed(parser, f, 0);
    Feed(parser, rf, 0);
    EXPECT_FALSE(parser.diag().Has(GnssDiag::kMsgNavSat));
    EXPECT_TRUE(parser.diag().Has(GnssDiag::kMsgMonRf));
    EXPECT_EQ(parser.diag().parse_errors, 1);
}

TEST(GnssDiag, LayoutIsVersioned) {
    GnssDiag d;
    EXPECT_EQ(d.version, GnssDiag::kVersion);
    EXPECT_EQ(d.size, sizeof(GnssDiag));
    for (int m = 0; m < GnssDiag::kNumMsgs; m++) EXPECT_EQ(d.age_s[m], GnssDiag::kAgeNever);
}

// t-0533: Winglet board 1 stores the GNSS baud setting as 38399 (AT+BAUD_RATE? "38399(GNSS_UART)", saved before #222
// persisted the requested rate) and its COMMS_UART as 115207. The full diagnostics output was gated on `rate < 38400`, so
// it never turned on there and the page showed only MON-RF + NAV-SAT values.
TEST(GnssDiag, NominalBaudTakesTheHardwareRoundedRates) {
    EXPECT_EQ(GnssDiag::NominalBaud(38399), 38400u);
    EXPECT_EQ(GnssDiag::NominalBaud(115207), 115200u);
    EXPECT_EQ(GnssDiag::NominalBaud(9599), 9600u);
    EXPECT_EQ(GnssDiag::NominalBaud(921600), 921600u);
    EXPECT_EQ(GnssDiag::NominalBaud(926000), 921600u);  // 0.5 % off
    EXPECT_EQ(GnssDiag::NominalBaud(30000), 30000u);    // no standard rate within 2 %: itself
    EXPECT_EQ(GnssDiag::NominalBaud(0), 0u);
}

TEST(GnssDiag, FullOutputFitsAtTheStoredRateOfBoard1) {
    EXPECT_TRUE(GnssDiag::FullOutputFits(38399));  // board 1's stored setting (was false: the bug)
    EXPECT_TRUE(GnssDiag::FullOutputFits(38400));
    EXPECT_TRUE(GnssDiag::FullOutputFits(115207));
    EXPECT_TRUE(GnssDiag::FullOutputFits(921600));
    EXPECT_FALSE(GnssDiag::FullOutputFits(9600));
    EXPECT_FALSE(GnssDiag::FullOutputFits(9599));
    EXPECT_FALSE(GnssDiag::FullOutputFits(19200));
    EXPECT_FALSE(GnssDiag::FullOutputFits(37000));  // 3.6 % below: a different rate, not a rounding
}

// What board 1 sent the ESP32 while the full output was off: the always-on MON-RF + NAV-SAT from the real captures, and
// nothing else (the owner's page: Antenna, CW jam, AGC, Noise and the bars; every PVT/DOP/STATUS/CLOCK value "--").
TEST(GnssDiag, WithoutTheFullOutputOnlyMonRfAndNavSatArrive) {
    UbxDiagParser parser;
    Feed(parser, Frame(0x0A, 0x38, kB1Snap2MonRf, sizeof(kB1Snap2MonRf)), 1000);
    Feed(parser, Frame(0x01, 0x35, kB1Snap2NavSat, sizeof(kB1Snap2NavSat)), 1000);
    const GnssDiag& d = parser.diag();
    EXPECT_TRUE(d.Has(GnssDiag::kMsgMonRf));
    EXPECT_TRUE(d.Has(GnssDiag::kMsgNavSat));
    EXPECT_GT(d.num_sats, 0);
    for (GnssDiag::Msg m : {GnssDiag::kMsgNavPvt, GnssDiag::kMsgNavDop, GnssDiag::kMsgNavStatus, GnssDiag::kMsgNavTimeUtc,
                            GnssDiag::kMsgNavClock, GnssDiag::kMsgMonVer}) {
        EXPECT_FALSE(d.Has(m)) << "msg " << static_cast<int>(m);
    }
}

// t-0533: UBX-CFG-RST for "Clear assist data" (M10 SPG 5.10 3.10.2): payload navBbrMask (X2, LE), resetMode, reserved.
TEST(UbxCfgRst, ClearAssistDataFrameBytes) {
    uint8_t f[UbxDiagParser::kCfgRstFrameLen];
    ASSERT_EQ(UbxDiagParser::BuildCfgRst(UbxDiagParser::kNavBbrAssistData, UbxDiagParser::kResetModeGnssOnly, f), 12);
    const uint8_t want[12] = {0xB5, 0x62, 0x06, 0x04, 0x04, 0x00, 0x3F, 0x80, 0x02, 0x00, 0xCF, 0xE4};
    EXPECT_EQ(0, memcmp(f, want, sizeof want));
}

TEST(UbxCfgRst, MaskClearsAssistanceDataAndKeepsCalibration) {
    const uint16_t m = UbxDiagParser::kNavBbrAssistData;
    for (int bit : {0, 1, 2, 3, 4, 5, 15}) EXPECT_TRUE((m >> bit) & 1) << "eph alm health klob pos clkd aop: bit " << bit;
    for (int bit : {6, 7, 8}) EXPECT_FALSE((m >> bit) & 1) << "osc utc rtc kept: bit " << bit;
    EXPECT_NE(m, 0xFFFF);  // not the full cold-start set
    EXPECT_EQ(UbxDiagParser::kResetModeGnssOnly, 0x02);  // controlled software reset, GNSS only: RAM config kept
}

// The builder against a frame from the interface description family: the cold start every u-blox tool sends.
TEST(UbxCfgRst, ColdStartFrameMatchesTheKnownBytes) {
    uint8_t f[UbxDiagParser::kCfgRstFrameLen];
    UbxDiagParser::BuildCfgRst(0xFFFF, 0x02, f);
    const uint8_t want[12] = {0xB5, 0x62, 0x06, 0x04, 0x04, 0x00, 0xFF, 0xFF, 0x02, 0x00, 0x0E, 0x61};
    EXPECT_EQ(0, memcmp(f, want, sizeof want));
}

TEST(UbxCfgRst, FrameIsParsedBackWithAValidChecksum) {
    // A frame we build is one our own scanner accepts (checksum and length agree); class 0x06 is not a diagnostics
    // message, so the parser rejects it as content but not as a broken frame.
    uint8_t f[UbxDiagParser::kCfgRstFrameLen];
    UbxDiagParser::BuildCfgRst(UbxDiagParser::kNavBbrAssistData, UbxDiagParser::kResetModeGnssOnly, f);
    UbxDiagParser parser;
    for (uint8_t b : f) parser.Ingest(b, 0);
    EXPECT_EQ(parser.diag().parse_errors, 0);
    uint8_t small[4];
    EXPECT_EQ(UbxDiagParser::BuildFrame(0x06, 0x04, f, 4, small, sizeof small), 0);  // too small: nothing written
}

TEST(GnssDiag, AssistClearFieldsDefaultToNone) {
    GnssDiag d;
    EXPECT_EQ(d.assist_clear_id, 0);
    EXPECT_EQ(d.assist_clear_result, GnssDiag::kAssistClearNone);
    EXPECT_EQ(sizeof(GnssDiag), 892u);
}
