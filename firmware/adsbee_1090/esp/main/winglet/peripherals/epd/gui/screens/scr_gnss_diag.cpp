// The GNSS page of Diagnostics: port of the simulator's src/concepts/wl/gnss_diag.js (gnssFacts, row, noData, cnoBars,
// drawA, drawC, drawGnssDiag), concept #5, t-0512. Same coordinates, same draw order, JavaScript-exact formatting.
#include "scr_gnss_diag.hh"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <new>

#include "ui_draw.hh"
#include "ui_model.hh"
#include "ui_primitives.hh"
#include "ui_text.hh"

namespace winglet_ui {

namespace {

using Sat = GnssDiag::Sat;

const char* GnssLetter(uint8_t id) {
    switch (id) {
        case 0: return "G";
        case 1: return "S";
        case 2: return "E";
        case 3: return "B";
        case 5: return "Q";
        case 6: return "R";
        default: return "?";
    }
}
const char* GnssName(uint8_t id) {
    switch (id) {
        case 0: return "GPS";
        case 1: return "SBAS";
        case 2: return "GAL";
        case 3: return "BDS";
        case 5: return "QZSS";
        case 6: return "GLO";
        default: return "?";
    }
}
constexpr const char* kFixWord[] = {"No fix", "DR", "2D", "3D", "3D+DR", "Time"};
constexpr const char* kAntWord[] = {"init", "unknown", "OK", "SHORT", "OPEN"};
constexpr const char* kPowWord[] = {"off", "on", "?"};
constexpr const char* kJamWord[] = {nullptr, "OK", "WARN", "CRIT"};  // 0 = monitor off or unknown
constexpr const char* kSpoofWord[] = {nullptr, "none", "SPOOF", "SPOOF+"};

bool Has(const GnssDiag& g, GnssDiag::Msg m) { return (g.present >> m) & 1; }
bool Used(const Sat& s) { return (s.flags >> 3) & 1; }

// A value string; empty = the simulator's null (drawn "--").
struct Val {
    char s[24] = "";
    bool null = true;
    void Set(const char* v) {
        if (!v) return;
        snprintf(s, sizeof s, "%s", v);
        null = false;
    }
    const char* Or() const { return null ? "--" : s; }
};

// fmtLen: mm -> "8.1 m" / "23 m" / "1.2 km"; >= 1e7 (the module's "unknown") = null
void FmtLen(Val& out, double mm) {
    if (mm >= 1e7) return;
    const double m = mm / 1000;
    char n[24];
    if (m < 10) snprintf(out.s, sizeof out.s, "%s m", JsToFixed(n, sizeof n, m, 1));
    else if (m < 1000) snprintf(out.s, sizeof out.s, "%.0f m", JsRound(m));
    else snprintf(out.s, sizeof out.s, "%s km", JsToFixed(n, sizeof n, m / 1000, 1));
    out.null = false;
}
// fmtDop: hundredths -> "5.09" / "12.3"; >= 9999 = null
void FmtDop(Val& out, double cent) {
    if (cent >= 9999) return;
    JsToFixed(out.s, sizeof out.s, cent / 100, cent < 1000 ? 2 : 1);
    out.null = false;
}
void FmtNs(Val& out, double ns) {
    if (ns >= 1e9) return;
    if (ns < 1000) snprintf(out.s, sizeof out.s, "%.0f ns", ns);
    else if (ns < 1e6) snprintf(out.s, sizeof out.s, "%.0f us", JsRound(ns / 1000));
    else snprintf(out.s, sizeof out.s, "%.0f ms", JsRound(ns / 1e6));
    out.null = false;
}

struct PerGnss { int u = 0, t = 0; bool any = false; };

// gnssFacts: the values the two pages show.
struct Facts {
    int fix_type = -1;  // -1 = null
    bool fix_ok = false;
    int num_used = 0, num_tracked = 0, num_listed = 0;
    Val fix_short, h_acc, v_acc, s_acc, p_dop, h_dop, v_dop, utc, t_acc, ttff, uptime, spoof, ant, ant_pow, jam, cw, agc,
        noise, iq, drift, max_cno_s;
    char module[40] = "";  // MON-VER mod + fw, e.g. "MAX-M10S SPG 5.10" ("" = null)
    char mod[17] = "", fw[17] = "";  // MON-VER mod, fw alone ("" = null)
    int max_cno = -1;  // -1 = null
    PerGnss per[7];    // by gnss_id (0..6)
    char per_line[64] = "";
    const Sat* tracked[GnssDiag::kMaxSats];
};

// The page's working set, in UiWork::gnss_diag (PSRAM on the device) instead of on the main task's stack.
struct Scratch {
    Facts f;
    const Sat* sorted[GnssDiag::kMaxSats];  // CnoBars: tracked satellites by (constellation, SV)
    char fix[64], ant[96], sats[24], hv[96], t[64];  // DrawA / DrawC value strings
};

// gs = fr.gnss (the status path, NMEA): the Fix row falls back to it without NAV-PVT and NAV-STATUS (t-0533).
void FactsOf(const GnssDiag& g, const UiFrame::Gnss& gs, Facts& f) {
    const bool p = Has(g, GnssDiag::kMsgNavPvt), d = Has(g, GnssDiag::kMsgNavDop), s = Has(g, GnssDiag::kMsgNavStatus),
               rf = Has(g, GnssDiag::kMsgMonRf), clk = Has(g, GnssDiag::kMsgNavClock), ver = Has(g, GnssDiag::kMsgMonVer);
    const int n = std::min<int>(g.num_sats, GnssDiag::kMaxSats);
    int used = 0;
    for (int i = 0; i < n; i++) {
        const Sat& x = g.sats[i];
        if (x.cno > 0) f.tracked[f.num_tracked++] = &x;
        if (Used(x)) used++;
        if (x.gnss_id <= 6) {
            PerGnss& pg = f.per[x.gnss_id];
            pg.any = true;
            if (Used(x)) pg.u++;
            if (x.cno > 0) pg.t++;
        }
    }
    f.fix_type = p ? g.pvt.fix_type : s ? g.status.gps_fix : -1;
    f.fix_ok = p ? (g.pvt.flags & 1) : s ? (g.status.flags & 1) : false;
    if (f.fix_type >= 0) f.fix_short.Set(f.fix_type == 0 ? "None" : f.fix_type < 6 ? kFixWord[f.fix_type] : "?");
    else f.fix_short.Set(gs.fix ? "Fix" : "None");
    f.num_used = p ? g.pvt.num_sv : used;
    f.num_listed = g.num_svs;
    if (p && f.fix_type >= 2) FmtLen(f.h_acc, g.pvt.h_acc_mm);
    if (p && f.fix_type >= 3) FmtLen(f.v_acc, g.pvt.v_acc_mm);
    if (p && f.fix_type >= 2 && g.pvt.s_acc_mmps < 1e6) {
        char t[16];
        snprintf(f.s_acc.s, sizeof f.s_acc.s, "%s m/s", JsToFixed(t, sizeof t, g.pvt.s_acc_mmps / 1000.0, 2));
        f.s_acc.null = false;
    }
    if (d) FmtDop(f.p_dop, g.dop.p);
    else if (p) FmtDop(f.p_dop, g.pvt.p_dop_cent);
    if (d) { FmtDop(f.h_dop, g.dop.h); FmtDop(f.v_dop, g.dop.v); }
    if (p && (g.pvt.valid & 2)) {  // hh:mm: no per-second refresh
        snprintf(f.utc.s, sizeof f.utc.s, "%02d:%02d", g.pvt.hour % 100, g.pvt.min % 100);
        f.utc.null = false;
    }
    if (p) FmtNs(f.t_acc, g.pvt.t_acc_ns);
    if (s && g.status.ttff_ms > 0) {
        char t[16];
        snprintf(f.ttff.s, sizeof f.ttff.s, "%s s", JsToFixed(t, sizeof t, g.status.ttff_ms / 1000.0, 1));
        f.ttff.null = false;
    }
    if (s) {
        FmtUptime(f.uptime.s, sizeof f.uptime.s, std::floor(g.status.msss_ms / 1000.0));
        f.uptime.null = false;
        f.spoof.Set(kSpoofWord[(g.status.flags2 >> 3) & 3]);
    }
    if (rf) {
        f.ant.Set(g.rf.ant_status < 5 ? kAntWord[g.rf.ant_status] : "?");
        f.ant_pow.Set(g.rf.ant_power < 3 ? kPowWord[g.rf.ant_power] : "?");
        f.jam.Set(g.rf.jamming_state < 4 ? kJamWord[g.rf.jamming_state] : nullptr);
        snprintf(f.cw.s, sizeof f.cw.s, "%u", (unsigned)g.rf.cw_suppression);
        snprintf(f.agc.s, sizeof f.agc.s, "%.0f %%", JsRound((g.rf.agc_cnt / 8191.0) * 100));
        snprintf(f.noise.s, sizeof f.noise.s, "%u", (unsigned)g.rf.noise_per_ms);
        snprintf(f.iq.s, sizeof f.iq.s, "%u/%u", (unsigned)g.rf.mag_i, (unsigned)g.rf.mag_q);
        f.cw.null = f.agc.null = f.noise.null = f.iq.null = false;
    }
    if (clk) {
        char t[16];
        snprintf(f.drift.s, sizeof f.drift.s, "%s ppm", JsToFixed(t, sizeof t, g.clock.drift_nsps / 1000.0, 2));
        f.drift.null = false;
    }
    for (int i = 0; i < f.num_tracked; i++) f.max_cno = std::max<int>(f.max_cno, f.tracked[i]->cno);
    if (f.max_cno >= 0) {
        snprintf(f.max_cno_s.s, sizeof f.max_cno_s.s, "%d dBHz", f.max_cno);
        f.max_cno_s.null = false;
    }
    if (ver && (g.ver.mod[0] || g.ver.fw[0])) {
        static_assert(sizeof f.mod > sizeof g.ver.mod && sizeof f.fw > sizeof g.ver.fw, "NUL room");
        memcpy(f.mod, g.ver.mod, sizeof g.ver.mod);
        memcpy(f.fw, g.ver.fw, sizeof g.ver.fw);
        snprintf(f.module, sizeof f.module, "%s %s", f.mod[0] ? f.mod : "u-blox", f.fw);
        size_t L = strlen(f.module);  // .trim()
        while (L && f.module[L - 1] == ' ') f.module[--L] = 0;
    }
    // "G6/12 E0/2 ..." in the order G E B Q S R
    const uint8_t order[] = {0, 2, 3, 5, 1, 6};
    size_t o = 0;
    for (uint8_t id : order) {
        if (!f.per[id].any) continue;
        o += snprintf(f.per_line + o, o < sizeof f.per_line ? sizeof f.per_line - o : 0, "%s%s%d/%d", o ? " " : "", GnssLetter(id),
                      f.per[id].u, f.per[id].t);
        if (o >= sizeof f.per_line) break;
    }
}

// "label        value" in XS, value right-aligned at x1; a value that does not fit is cut (marked), never silently.
void Row(Canvas& c, int x0, int x1, int y, const char* label, const char* value) {
    Text(c, x0, y, label, Role::kXs, kBlack);
    const int room = x1 - x0 - TextW(label, Role::kXs) - 4;
    char s[48];
    const Role roles[] = {Role::kXs};
    FitRole(s, sizeof s, value ? value : "--", roles, 1, room);
    Text(c, x1, y, s, Role::kXs, kBlack, Align::kRight);
}

// No block to show: why, in one line (t-0533; the simulator's noDataReason).
const char* NoDataReason(const UiFrame::GnssDiagFrame& gd) {
    using S = UiFrame::GnssDiagFrame::Setting;
    return gd.setting == S::kOff     ? "GNSS off in settings"
           : gd.setting == S::kOther ? "Receiver type is not u-blox"
           : !gd.valid               ? "Waiting for the receiver"
                                     : "Receiver not answering";
}

void NoData(Canvas& c, int y, const UiFrame::GnssDiagFrame& gd) {
    const int cx = (kMainX0 + kMainX1) >> 1;
    Text(c, cx, y + 40, "No receiver diagnostics", Role::kS, kBlack, Align::kCenter);
    Text(c, cx, y + 56, NoDataReason(gd), Role::kS, kBlack, Align::kCenter);
}

// With a block: why values are missing (the simulator's gnssFootForms), the first wording that fits, "" = none. Stale
// first, then the full output off (the RP2040 turns NAV-PVT/DOP/STATUS/CLOCK/... on only at >= 38400 baud), then no fix.
void FootReason(char* foot, size_t foot_len, const UiFrame::GnssDiagFrame& gd, const Facts& f) {
    const GnssDiag& g = gd.d;
    char a[3][48];
    int n = 0;
    if (gd.age_s >= kGnssStaleS) {
        char t[16];
        snprintf(a[n++], sizeof a[0], "No update for %s", FmtAge(t, sizeof t, gd.age_s));
    } else if (!g.full_output) {
        const uint32_t b = GnssDiag::NominalBaud(g.link_baudrate);
        if (b && b < GnssDiag::kFullOutputMinBaud) {
            snprintf(a[n++], sizeof a[0], "Diagnostics off: receiver at %lu baud", (unsigned long)b);
            snprintf(a[n++], sizeof a[0], "Diagnostics off: %lu baud", (unsigned long)b);
            snprintf(a[n++], sizeof a[0], "Off: %lu baud", (unsigned long)b);
        } else {
            snprintf(a[n++], sizeof a[0], "Diagnostics output not on yet");
            snprintf(a[n++], sizeof a[0], "Diagnostics not on yet");
            snprintf(a[n++], sizeof a[0], "Not on yet");
        }
    } else if (f.fix_type <= 0) {
        snprintf(a[n++], sizeof a[0], "No fix: accuracy not available");
        snprintf(a[n++], sizeof a[0], "No fix: no accuracy");
        snprintf(a[n++], sizeof a[0], "No fix");
    }
    if (!n) {
        if (foot_len) foot[0] = 0;
        return;
    }
    const char* cands[3] = {a[0], a[1], a[2]};
    FitFirst(foot, foot_len, cands, n, Role::kS, kMainX1 - kMainX0);
}

// Per-satellite C/N0 bars: tracked satellites by constellation; used = solid, tracked = hatched. 0..50 dBHz.
void CnoBars(Canvas& c, int x0, int x1, int y0, int y1, const Facts& f, bool labels, const Sat** sats) {
    const int n = f.num_tracked;
    // by (constellation, SV): unique keys, so any sort gives the simulator's order; insertion sort, n <= 40
    for (int i = 0; i < n; i++) {
        const Sat* x = f.tracked[i];
        int j = i;
        for (; j > 0 && (sats[j - 1]->gnss_id > x->gnss_id || (sats[j - 1]->gnss_id == x->gnss_id && sats[j - 1]->sv_id > x->sv_id)); j--)
            sats[j] = sats[j - 1];
        sats[j] = x;
    }
    const int top = 50, gy1 = y1 - (labels ? 10 : 0), gh = gy1 - y0;
    HLine(c, x0, x1, gy1);
    for (int db : {20, 30, 40}) DottedH(c, x0, x1, gy1 - (int)JsRound((double)db / top * gh), 4);
    if (!n) {
        Text(c, (x0 + x1) >> 1, y0 + (gh >> 1) - 5, "No satellite tracked", Role::kXs, kBlack, Align::kCenter);
        return;
    }
    const int slot = std::min(12, (int)std::floor((double)(x1 - x0 - 16) / n)), bw = std::max(2, slot - 2);
    int x = x0 + 16;
    Text(c, x0, y0, "50", Role::kXs, kBlack);
    Text(c, x0, gy1 - (int)JsRound(30.0 / top * gh) - 4, "30", Role::kXs, kBlack);
    struct Group { uint8_t g; int a, b; } groups[8];
    int ng = 0, last_g = -1, group_x = x;
    for (int i = 0; i < n; i++) {
        const Sat& sv = *sats[i];
        if (sv.gnss_id != last_g) {
            if (last_g >= 0 && ng < 8) groups[ng++] = {(uint8_t)last_g, group_x, x - 1};
            last_g = sv.gnss_id;
            group_x = x;
        }
        const int h = std::max(1, (int)JsRound((double)std::min<int>(sv.cno, top) / top * gh));
        if (Used(sv)) {
            FillRectSafe(c, x, gy1 - h, bw, h, kBlack);
        } else {
            Box(c, x, gy1 - h, bw, h + 1);
            for (int yy = gy1 - h + 2; yy < gy1; yy += 2)
                for (int xx = x + 1; xx < x + bw - 1; xx += 2) SetPixelSafe(c, xx, yy, kBlack);
        }
        x += slot;
        if (i == n - 1 && ng < 8) groups[ng++] = {(uint8_t)last_g, group_x, x - 1};
    }
    if (labels) {
        for (int i = 0; i < ng; i++) {
            const Group& gr = groups[i];
            const char* name = (gr.b - gr.a) >= TextW(GnssName(gr.g), Role::kXs) ? GnssName(gr.g) : GnssLetter(gr.g);
            if (gr.b - gr.a >= TextW(name, Role::kXs) - 1) Text(c, (gr.a + gr.b) >> 1, gy1 + 1, name, Role::kXs, kBlack, Align::kCenter);
            VLine(c, gr.a, gy1, gy1 + 2);
        }
    }
}

// Two columns of rows (labels[j], values[j]); even j left, odd j right.
void Rows(Canvas& c, int y, int dy, const char* const* k, const char* const* v, int n) {
    const int xa = kMainX0 + 1, xm = kMainX0 + 92, xb = kMainX0 + 96, x1 = kMainX1 - 1;
    for (int j = 0; j < n; j++) {
        const int yy = y + (j / 2) * dy;
        if (j % 2 == 0) Row(c, xa, xm - 2, yy, k[j], v[j]);
        else Row(c, xb, x1, yy, k[j], v[j]);
    }
}

// A: every number on one dense page
void DrawA(Canvas& c, int y, Scratch& s) {
    const Facts& f = s.f;
    char *fix = s.fix, *ant = s.ant, *sats = s.sats, *hv = s.hv;
    fix[0] = ant[0] = hv[0] = 0;
    if (!f.fix_short.null) snprintf(fix, sizeof s.fix, "%s%s", f.fix_short.s, f.fix_type > 0 ? (f.fix_ok ? " ok" : " ?") : "");
    if (!f.ant.null) snprintf(ant, sizeof s.ant, "%s %s", f.ant.s, f.ant_pow.s);
    snprintf(sats, sizeof s.sats, "%d/%d/%d", f.num_used, f.num_tracked, f.num_listed);
    if (!f.h_dop.null) snprintf(hv, sizeof s.hv, "%s/%s", f.h_dop.s, f.v_dop.null ? "null" : f.v_dop.s);  // JS template of null
    auto V = [](const Val& x) { return x.null ? nullptr : x.s; };
    static const char* const k[] = {"Fix", "Antenna", "Sats", "Jamming", "hAcc", "CW jam", "vAcc", "AGC", "pDOP", "Noise",
                       "h/vDOP", "I/Q", "UTC", "Drift", "tAcc", "Spoof", "TTFF", "Up", "sAcc", "Max"};
    const char* v[] = {f.fix_short.null ? nullptr : fix, f.ant.null ? nullptr : ant, sats, V(f.jam), V(f.h_acc), V(f.cw),
                       V(f.v_acc), V(f.agc), V(f.p_dop), V(f.noise), f.h_dop.null ? nullptr : hv, V(f.iq), V(f.utc),
                       V(f.drift), V(f.t_acc), V(f.spoof), V(f.ttff), V(f.uptime), V(f.s_acc), V(f.max_cno_s)};
    Rows(c, y, 10, k, v, 20);
    const int xa = kMainX0 + 1, xm = kMainX0 + 92, x1 = kMainX1 - 1;
    VLine(c, xm + 1, y, y + 98);
    const int yy = y + 101;
    // used/tracked per constellation takes the room it needs (up to six systems, numbers never cut); the module gets the
    // rest, by wording: "MAX-M10S SPG 5.10", "MAX-M10S", nothing
    char* t = s.t;
    const int pw = Text(c, xa, yy, Fit(t, sizeof s.t, f.per_line[0] ? f.per_line : "No satellites", Role::kXs, x1 - xa), Role::kXs, kBlack);
    const char* const mod[] = {f.module[0] ? f.module : "--", f.mod[0] ? f.mod : f.fw[0] ? f.fw : "--", ""};
    Text(c, x1, yy, FitFirst(t, sizeof s.t, mod, 3, Role::kXs, x1 - xa - pw - 6), Role::kXs, kBlack, Align::kRight);
    HLine(c, kMainX0, kMainX1, yy + 10);
    // the bars stop left of the "C/N0" label: a strong satellite never runs under it
    CnoBars(c, kMainX0 + 1, x1 - TextW("C/N0", Role::kXs) - 3, yy + 13, kFootY - 2, f, false, s.sorted);
    Text(c, x1, yy + 13, "C/N0", Role::kXs, kBlack, Align::kRight);
}

// C: C/N0 bars + 14 values
void DrawC(Canvas& c, int y, Scratch& s) {
    const Facts& f = s.f;
    const int x1 = kMainX1 - 1, xm = kMainX0 + 92;
    // the label has its own row above the plot: a strong satellite (45-50 dBHz in open sky) never runs under it
    char* t = s.t;
    if (f.max_cno >= 0) snprintf(t, sizeof s.t, "C/N0 max %d", f.max_cno);
    else snprintf(t, sizeof s.t, "C/N0");
    Text(c, x1, y + 1, t, Role::kXs, kBlack, Align::kRight);
    CnoBars(c, kMainX0 + 1, x1, y + 11, y + 66, f, true, s.sorted);
    HLine(c, kMainX0, kMainX1, y + 68);
    char *fix = s.fix, *ant = s.ant;
    fix[0] = ant[0] = 0;
    if (!f.fix_short.null) snprintf(fix, sizeof s.fix, "%s, %d used", f.fix_short.s, f.num_used);
    if (!f.ant.null) snprintf(ant, sizeof s.ant, "%s %s", f.ant.s, f.ant_pow.s);
    auto V = [](const Val& x) { return x.null ? nullptr : x.s; };
    static const char* const k[] = {"Fix", "Antenna", "hAcc", "Jamming", "vAcc", "CW jam", "pDOP", "AGC", "UTC", "Noise", "tAcc", "Drift",
                       "TTFF", "Spoof"};
    const char* v[] = {f.fix_short.null ? nullptr : fix, f.ant.null ? nullptr : ant, V(f.h_acc), V(f.jam), V(f.v_acc), V(f.cw),
                       V(f.p_dop), V(f.agc), V(f.utc), V(f.noise), V(f.t_acc), V(f.drift), V(f.ttff), V(f.spoof)};
    Rows(c, y + 71, 11, k, v, 14);
    VLine(c, xm + 1, y + 70, y + 147);
}

}  // namespace

bool GnssDiagHasData(const UiFrame& fr) { return fr.gnss_diag.valid && fr.gnss_diag.d.module_present; }

void DrawGnssDiag(Canvas& c, int y, const UiFrame& fr, bool detail, char* foot, size_t foot_len, UiWork& work) {
    if (foot_len) foot[0] = 0;
    if (!GnssDiagHasData(fr)) {
        NoData(c, y, fr.gnss_diag);
        return;
    }
    // ~1.2 KB of facts, sorted satellites and strings: in UiWork (PSRAM), neither on the main task's stack nor in static
    // internal RAM (every ADSBee 1090 board links this). A fresh object per frame, as the stack copy was.
    static_assert(sizeof(Scratch) <= sizeof(work.gnss_diag), "UiWork::gnss_diag too small for the GNSS page");
    static_assert(alignof(Scratch) <= 8, "UiWork::gnss_diag alignment");
    Scratch& s = *new (work.gnss_diag) Scratch();
    FactsOf(fr.gnss_diag.d, fr.gnss, s.f);
    if (detail) DrawA(c, y, s);
    else DrawC(c, y, s);
    FootReason(foot, foot_len, fr.gnss_diag, s.f);
}

}  // namespace winglet_ui
