#include "ubx_diag_parser.hh"

#include <cstring>

namespace {

// Little-endian field readers (the UBX byte order).
uint16_t U2(const uint8_t* p) { return static_cast<uint16_t>(p[0] | (p[1] << 8)); }
int16_t I2(const uint8_t* p) { return static_cast<int16_t>(U2(p)); }
uint32_t U4(const uint8_t* p) {
    return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) | (static_cast<uint32_t>(p[2]) << 16) |
           (static_cast<uint32_t>(p[3]) << 24);
}
int32_t I4(const uint8_t* p) { return static_cast<int32_t>(U4(p)); }

// Copies a fixed-width, NUL-padded UBX string field into a NUL-terminated buffer.
template <size_t N>
void CopyField(char (&dst)[N], const uint8_t* src, size_t src_len) {
    size_t n = 0;
    while (n < src_len && n < N - 1 && src[n] != '\0') {
        dst[n] = static_cast<char>(src[n]);
        n++;
    }
    dst[n] = '\0';
}

// Rank for keeping satellites when the module lists more than GnssDiag::kMaxSats: used first, then by C/N0.
uint16_t SatRank(const GnssDiag::Sat& s) { return static_cast<uint16_t>(((s.flags >> 3) & 1) << 8 | s.cno); }

GnssDiag::Sat ReadSat(const uint8_t* r) {
    GnssDiag::Sat s{};
    s.gnss_id = r[0];
    s.sv_id = r[1];
    s.cno = r[2];
    s.elev_deg = static_cast<int8_t>(r[3]);
    s.azim_deg = I2(r + 4);
    s.pr_res_dm = I2(r + 6);
    s.flags = U4(r + 8);
    return s;
}

}  // namespace

bool UbxDiagParser::ParseNavPvt(const uint8_t* p, uint16_t len, GnssDiag::NavPvt& o) {
    if (len < 92) return false;
    o.itow_ms = U4(p);
    o.year = U2(p + 4);
    o.month = p[6];
    o.day = p[7];
    o.hour = p[8];
    o.min = p[9];
    o.sec = p[10];
    o.valid = p[11];
    o.t_acc_ns = U4(p + 12);
    o.nano_ns = I4(p + 16);
    o.fix_type = p[20];
    o.flags = p[21];
    o.flags2 = p[22];
    o.num_sv = p[23];
    o.lon_1e7 = I4(p + 24);
    o.lat_1e7 = I4(p + 28);
    o.height_mm = I4(p + 32);
    o.hmsl_mm = I4(p + 36);
    o.h_acc_mm = U4(p + 40);
    o.v_acc_mm = U4(p + 44);
    o.vel_n_mmps = I4(p + 48);
    o.vel_e_mmps = I4(p + 52);
    o.vel_d_mmps = I4(p + 56);
    o.g_speed_mmps = I4(p + 60);
    o.head_mot_1e5 = I4(p + 64);
    o.s_acc_mmps = U4(p + 68);
    o.head_acc_1e5 = U4(p + 72);
    o.p_dop_cent = U2(p + 76);
    o.flags3 = U2(p + 78);
    return true;
}

bool UbxDiagParser::ParseNavDop(const uint8_t* p, uint16_t len, GnssDiag::NavDop& o) {
    if (len < 18) return false;
    o.g = U2(p + 4);
    o.p = U2(p + 6);
    o.t = U2(p + 8);
    o.v = U2(p + 10);
    o.h = U2(p + 12);
    o.n = U2(p + 14);
    o.e = U2(p + 16);
    return true;
}

bool UbxDiagParser::ParseNavStatus(const uint8_t* p, uint16_t len, GnssDiag::NavStatus& o) {
    if (len < 16) return false;
    o.gps_fix = p[4];
    o.flags = p[5];
    o.fix_stat = p[6];
    o.flags2 = p[7];
    o.ttff_ms = U4(p + 8);
    o.msss_ms = U4(p + 12);
    return true;
}

bool UbxDiagParser::ParseNavTimeUtc(const uint8_t* p, uint16_t len, GnssDiag::NavTimeUtc& o) {
    if (len < 20) return false;
    o.t_acc_ns = U4(p + 4);
    o.nano_ns = I4(p + 8);
    o.year = U2(p + 12);
    o.month = p[14];
    o.day = p[15];
    o.hour = p[16];
    o.min = p[17];
    o.sec = p[18];
    o.valid = p[19];
    return true;
}

bool UbxDiagParser::ParseNavClock(const uint8_t* p, uint16_t len, GnssDiag::NavClock& o) {
    if (len < 20) return false;
    o.bias_ns = I4(p + 4);
    o.drift_nsps = I4(p + 8);
    o.t_acc_ns = U4(p + 12);
    o.f_acc_psps = U4(p + 16);
    return true;
}

bool UbxDiagParser::ParseNavPl(const uint8_t* p, uint16_t len, GnssDiag::NavPl& o) {
    if (len < 52) return false;
    o.tmir_coeff = p[1];
    o.tmir_exp = static_cast<int8_t>(p[2]);
    o.pos_valid = p[3];
    o.pos_frame = p[4];
    o.vel_valid = p[5];
    o.vel_frame = p[6];
    o.time_valid = p[7];
    o.pos_invalidity = p[8];
    o.vel_invalidity = p[9];
    o.time_invalidity = p[10];
    for (int i = 0; i < 3; i++) {
        o.pos_mm[i] = U4(p + 16 + 4 * i);
        o.vel_mmps[i] = U4(p + 28 + 4 * i);
    }
    o.pos_horiz_orient_cdeg = U2(p + 40);
    o.time_ns = U4(p + 44);
    return true;
}

bool UbxDiagParser::ParseNavAopStatus(const uint8_t* p, uint16_t len, GnssDiag::NavAopStatus& o) {
    if (len < 16) return false;
    o.aop_cfg = p[4];
    o.status = p[5];
    return true;
}

bool UbxDiagParser::ParseNavSig(const uint8_t* p, uint16_t len, GnssDiag::NavSigSummary& o) {
    if (len < 8) return false;
    const uint8_t n = p[5];
    if (len < 8 + 16 * n) return false;
    GnssDiag::NavSigSummary s{};
    s.num_sigs = n;
    bool have_corr = false, have_iono = false;
    for (uint16_t k = 0; k < n; k++) {
        const uint8_t* r = p + 8 + 16 * k;
        const uint8_t cno = r[6];
        const uint16_t flags = U2(r + 10);
        if (cno > 0) s.num_tracked++;
        if (cno > s.max_cno) s.max_cno = cno;
        if ((flags & 0x3) == 2) s.num_unhealthy++;
        if (flags & (1 << 3)) {
            s.num_pr_used++;
            if (!have_iono) {
                s.iono_model = r[9];
                have_iono = true;
            }
        }
        if (flags & (1 << 4)) s.num_cr_used++;
        if (flags & (1 << 5)) s.num_do_used++;
        if (flags & (1 << 6)) {
            s.num_corr_used++;
            if (!have_corr) {
                s.corr_source = r[8];
                have_corr = true;
            }
        }
    }
    o = s;
    return true;
}

bool UbxDiagParser::ParseNavSat(const uint8_t* p, uint16_t len, GnssDiag& o) {
    if (len < 8) return false;
    const uint8_t n = p[5];
    if (len < 8 + 12 * n) return false;
    uint8_t kept = 0;
    for (uint16_t k = 0; k < n; k++) {
        GnssDiag::Sat s = ReadSat(p + 8 + 12 * k);
        if (kept < GnssDiag::kMaxSats) {
            o.sats[kept++] = s;
            continue;
        }
        uint8_t weakest = 0;
        for (uint8_t i = 1; i < kept; i++) {
            if (SatRank(o.sats[i]) < SatRank(o.sats[weakest])) weakest = i;
        }
        if (SatRank(s) > SatRank(o.sats[weakest])) o.sats[weakest] = s;
    }
    // Insertion sort by (GNSS, SV): the module's own order, restored after any replacement.
    for (uint8_t i = 1; i < kept; i++) {
        GnssDiag::Sat s = o.sats[i];
        uint8_t j = i;
        while (j > 0 && (o.sats[j - 1].gnss_id > s.gnss_id ||
                         (o.sats[j - 1].gnss_id == s.gnss_id && o.sats[j - 1].sv_id > s.sv_id))) {
            o.sats[j] = o.sats[j - 1];
            j--;
        }
        o.sats[j] = s;
    }
    o.num_svs = n;
    o.num_sats = kept;
    return true;
}

bool UbxDiagParser::ParseMonRf(const uint8_t* p, uint16_t len, GnssDiag::MonRf& o) {
    if (len < 4 || p[1] == 0 || len < 4 + 24) return false;
    const uint8_t* b = p + 4;
    o.num_blocks = p[1];
    o.block_id = b[0];
    o.jamming_state = b[1] & 0x3;
    o.ant_status = b[2];
    o.ant_power = b[3];
    o.post_status = U4(b + 4);
    o.noise_per_ms = U2(b + 12);
    o.agc_cnt = U2(b + 14);
    o.cw_suppression = b[16];
    o.ofs_i = static_cast<int8_t>(b[17]);
    o.mag_i = b[18];
    o.ofs_q = static_cast<int8_t>(b[19]);
    o.mag_q = b[20];
    return true;
}

bool UbxDiagParser::ParseMonHw3(const uint8_t* p, uint16_t len, GnssDiag::MonHw3& o) {
    if (len < 22) return false;
    o.num_pins = p[1];
    o.flags = p[2];
    return true;
}

bool UbxDiagParser::ParseMonComms(const uint8_t* p, uint16_t len, GnssDiag::MonComms& o) {
    if (len < 8) return false;
    const uint8_t n = p[1];
    if (n == 0 || len < 8 + 40 * n) return false;
    // The UART1 port if listed, else the first one.
    const uint8_t* r = p + 8;
    for (uint8_t k = 0; k < n; k++) {
        if (U2(p + 8 + 40 * k) == kUart1PortId) {
            r = p + 8 + 40 * k;
            break;
        }
    }
    o.tx_errors = p[2];
    o.num_ports = n;
    for (int i = 0; i < 4; i++) o.prot_ids[i] = p[4 + i];
    o.port_id = U2(r);
    o.tx_pending = U2(r + 2);
    o.tx_bytes = U4(r + 4);
    o.tx_usage_pct = r[8];
    o.tx_peak_usage_pct = r[9];
    o.rx_pending = U2(r + 10);
    o.rx_bytes = U4(r + 12);
    o.rx_usage_pct = r[16];
    o.rx_peak_usage_pct = r[17];
    o.overrun_errs = U2(r + 18);
    for (int i = 0; i < 4; i++) o.msgs[i] = U2(r + 20 + 2 * i);
    o.skipped = U4(r + 36);
    return true;
}

bool UbxDiagParser::ParseMonVer(const uint8_t* p, uint16_t len, GnssDiag::MonVer& o) {
    if (len < 40) return false;
    GnssDiag::MonVer v{};
    CopyField(v.sw, p, 30);
    CopyField(v.hw, p + 30, 10);
    bool have_gnss = false;
    for (uint16_t off = 40; off + 30 <= len; off += 30) {
        const uint8_t* e = p + off;
        if (!std::strncmp(reinterpret_cast<const char*>(e), "FWVER=", 6)) {
            CopyField(v.fw, e + 6, 24);
        } else if (!std::strncmp(reinterpret_cast<const char*>(e), "PROTVER=", 8)) {
            CopyField(v.prot, e + 8, 22);
        } else if (!std::strncmp(reinterpret_cast<const char*>(e), "MOD=", 4)) {
            CopyField(v.mod, e + 4, 26);
        } else if (std::memchr(e, '=', 30) == nullptr) {
            // The two extensions without a key: supported major GNSS, then augmentation systems.
            if (!have_gnss) {
                CopyField(v.gnss, e, 30);
                have_gnss = true;
            } else {
                CopyField(v.augment, e, 30);
            }
        }
    }
    o = v;
    return true;
}

bool UbxDiagParser::ParseSecUniqId(const uint8_t* p, uint16_t len, uint8_t (&out)[6]) {
    if (len < 10) return false;
    for (int i = 0; i < 6; i++) out[i] = p[4 + i];
    return true;
}

void UbxDiagParser::Mark(GnssDiag::Msg m, uint32_t now_ms) {
    diag_.present |= static_cast<uint16_t>(1u << m);
    last_ms_[m] = now_ms;
    diag_.seq++;
}

void UbxDiagParser::CountError() {
    if (diag_.parse_errors < 0xFF) diag_.parse_errors++;
}

bool UbxDiagParser::ParsePayload(uint8_t c, uint8_t id, const uint8_t* p, uint16_t len, uint32_t now_ms) {
    bool ok = false;
    GnssDiag::Msg m = GnssDiag::kNumMsgs;
    if (c == kClassNav) {
        switch (id) {
            case kIdNavPvt: m = GnssDiag::kMsgNavPvt;
                ok = ParseNavPvt(p, len, diag_.pvt); break;
            case kIdNavDop: m = GnssDiag::kMsgNavDop;
                ok = ParseNavDop(p, len, diag_.dop); break;
            case kIdNavStatus: m = GnssDiag::kMsgNavStatus;
                ok = ParseNavStatus(p, len, diag_.status); break;
            case kIdNavTimeUtc: m = GnssDiag::kMsgNavTimeUtc;
                ok = ParseNavTimeUtc(p, len, diag_.time_utc); break;
            case kIdNavClock: m = GnssDiag::kMsgNavClock;
                ok = ParseNavClock(p, len, diag_.clock); break;
            case kIdNavPl: m = GnssDiag::kMsgNavPl;
                ok = ParseNavPl(p, len, diag_.pl); break;
            case kIdNavSat: m = GnssDiag::kMsgNavSat;
                ok = ParseNavSat(p, len, diag_); break;
            case kIdNavSig: m = GnssDiag::kMsgNavSig;
                ok = ParseNavSig(p, len, diag_.sig); break;
            case kIdNavAopStatus: m = GnssDiag::kMsgNavAopStatus;
                ok = ParseNavAopStatus(p, len, diag_.aop); break;
            default: return false;
        }
    } else if (c == kClassMon) {
        switch (id) {
            case kIdMonRf: m = GnssDiag::kMsgMonRf;
                ok = ParseMonRf(p, len, diag_.rf); break;
            case kIdMonHw3: m = GnssDiag::kMsgMonHw3;
                ok = ParseMonHw3(p, len, diag_.hw3); break;
            case kIdMonComms: m = GnssDiag::kMsgMonComms;
                ok = ParseMonComms(p, len, diag_.comms); break;
            case kIdMonVer: m = GnssDiag::kMsgMonVer;
                ok = ParseMonVer(p, len, diag_.ver); break;
            default: return false;
        }
    } else if (c == kClassSec && id == kIdSecUniqId) {
        m = GnssDiag::kMsgSecUniqId;
                ok = ParseSecUniqId(p, len, diag_.unique_id);
    } else {
        return false;
    }
    if (!ok) {
        CountError();
        return false;
    }
    Mark(m, now_ms);
    return true;
}

bool UbxDiagParser::Ingest(uint8_t b, uint32_t now_ms) {
    switch (state_) {
        case State::kSync1:
            if (b == 0xB5) state_ = State::kSync2;
            return false;
        case State::kSync2:
            state_ = (b == 0x62) ? State::kClass : (b == 0xB5 ? State::kSync2 : State::kSync1);
            ck_a_ = ck_b_ = 0;
            return false;
        case State::kClass:
        case State::kId:
        case State::kLen1:
        case State::kLen2:
            ck_a_ = static_cast<uint8_t>(ck_a_ + b);
            ck_b_ = static_cast<uint8_t>(ck_b_ + ck_a_);
            if (state_ == State::kClass) {
                class_ = b;
                state_ = State::kId;
            } else if (state_ == State::kId) {
                id_ = b;
                state_ = State::kLen1;
            } else if (state_ == State::kLen1) {
                len_ = b;
                state_ = State::kLen2;
            } else {
                len_ |= static_cast<uint16_t>(b) << 8;
                idx_ = 0;
                state_ = len_ == 0 ? State::kCkA : State::kPayload;
            }
            return false;
        case State::kPayload:
            // A frame longer than the buffer is still followed to its end (so the stream stays in sync) and dropped.
            if (idx_ < kMaxPayloadLen) buf_[idx_] = b;
            ck_a_ = static_cast<uint8_t>(ck_a_ + b);
            ck_b_ = static_cast<uint8_t>(ck_b_ + ck_a_);
            if (++idx_ >= len_) state_ = State::kCkA;
            return false;
        case State::kCkA:
            rx_ck_a_ = b;
            state_ = State::kCkB;
            return false;
        case State::kCkB:
            state_ = State::kSync1;
            if (rx_ck_a_ != ck_a_ || b != ck_b_) {
                CountError();
                return false;
            }
            if (len_ > kMaxPayloadLen) {
                CountError();
                return false;
            }
            return ParsePayload(class_, id_, buf_, len_, now_ms);
    }
    return false;
}

void UbxDiagParser::Snapshot(GnssDiag& out, uint32_t now_ms) const {
    out = diag_;
    out.timestamp_ms = now_ms;
    for (uint8_t m = 0; m < GnssDiag::kNumMsgs; m++) {
        if (!diag_.Has(static_cast<GnssDiag::Msg>(m))) {
            out.age_s[m] = GnssDiag::kAgeNever;
            continue;
        }
        const uint32_t age_s = (now_ms - last_ms_[m]) / 1000;
        out.age_s[m] = age_s >= GnssDiag::kAgeNever ? GnssDiag::kAgeNever : static_cast<uint8_t>(age_s);
    }
}

void UbxDiagParser::Clear(bool all) {
    GnssDiag fresh;
    if (!all) {
        const uint16_t keep = (1u << GnssDiag::kMsgMonVer) | (1u << GnssDiag::kMsgSecUniqId);
        fresh.ver = diag_.ver;
        std::memcpy(fresh.unique_id, diag_.unique_id, sizeof(fresh.unique_id));
        fresh.present = diag_.present & keep;
    }
    fresh.seq = diag_.seq;
    diag_ = fresh;
    state_ = State::kSync1;
}

uint16_t UbxDiagParser::BuildFrame(uint8_t msg_class, uint8_t msg_id, const uint8_t* payload, uint16_t len, uint8_t* out,
                                   uint16_t cap) {
    if (cap < 8u + len) return 0;
    uint16_t n = 0;
    out[n++] = 0xB5;
    out[n++] = 0x62;
    out[n++] = msg_class;
    out[n++] = msg_id;
    out[n++] = static_cast<uint8_t>(len & 0xFF);
    out[n++] = static_cast<uint8_t>(len >> 8);
    for (uint16_t i = 0; i < len; i++) out[n++] = payload[i];
    uint8_t a = 0, b = 0;
    for (uint16_t i = 2; i < n; i++) {
        a = static_cast<uint8_t>(a + out[i]);
        b = static_cast<uint8_t>(b + a);
    }
    out[n++] = a;
    out[n++] = b;
    return n;
}

uint16_t UbxDiagParser::BuildCfgRst(uint16_t nav_bbr_mask, uint8_t reset_mode, uint8_t (&out)[kCfgRstFrameLen]) {
    const uint8_t payload[4] = {static_cast<uint8_t>(nav_bbr_mask & 0xFF), static_cast<uint8_t>(nav_bbr_mask >> 8),
                                reset_mode, 0x00};
    return BuildFrame(kClassCfg, kIdCfgRst, payload, sizeof(payload), out, sizeof(out));
}
