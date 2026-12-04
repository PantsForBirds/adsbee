// Ground summary (ground home), aircraft list, aircraft card.
// Port of SHARED_SCREENS.gsum / .glist / .gcard, drawGroundSummary, drawCard, aircraftRows, LIST_COLS
// (simulator src/concepts/wl/product.js, concept #5). Task (b), t-0475.
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstring>

#include "esp_heap_caps.h"
#include "ui_shell.hh"

namespace winglet_ui {

namespace {

// ---- shared ----------------------------------------------------------------------------------------------
// String(Math.round(v)) (no "-0")
const char* RoundStr(char* buf, size_t len, double v) {
    snprintf(buf, len, "%.0f", JsRound(v) + 0.0);
    return buf;
}
double AltOf(const UiTraffic& t) { return IsNull(t.baro_alt_ft) ? t.gnss_alt_ft : t.baro_alt_ft; }
// ---- ground summary -----------------------------------------------------------------------------------
void DrawGsum(Ctx& ctx) {
    Canvas& c = *ctx.c;
    const Derived& D = ctx.D;
    const UiFrame& fr = *D.fr;
    char ac[16], pos[16], far[16], s[64];
    snprintf(ac, sizeof ac, "%d", fr.num_traffic);
    if (IsNull(D.pos_reports)) snprintf(pos, sizeof pos, "--");
    else RoundStr(pos, sizeof pos, D.pos_reports);
    double fmax = 0;
    for (int k = 0; k < D.T.num_positioned; k++) fmax = std::max(fmax, D.T.all[D.T.positioned[k]].dist);
    if (D.T.num_positioned) FmtNm(far, sizeof far, fmax);
    else snprintf(far, sizeof far, "--");

    const int top = DrawBanner(c, D);
    int y = top ? top + 2 : 1;
    const int x0 = kMainX0 + 2;
    Text(c, x0, y, ac, Role::kXl, kBlack);
    const int w1 = TextW(ac, Role::kXl);
    Text(c, x0 + w1 + 4, y + 1, "aircraft", Role::kS, kBlack);
    snprintf(s, sizeof s, "1090 %d, UAT %d", fr.traffic_metrics.num_mode_s_aircraft, fr.traffic_metrics.num_uat_aircraft);
    Text(c, x0 + w1 + 4, y + 12, s, Role::kS, kBlack);
    Text(c, kMainX1 - 2, y, pos, Role::kXl, kBlack, Align::kRight);
    Text(c, kMainX1 - 2 - TextW(pos, Role::kXl) - 3, y + 1, "pos/s", Role::kS, kBlack, Align::kRight);
    y += 28;
    HLine(c, kMainX0, kMainX1, y);
    const History& h = ctx.st.mem.hist;
    char span[16];
    snprintf(span, sizeof span, "%d min", h.SpanMin());
    const int gw = ((kMainX1 - kMainX0) >> 1) - 4;
    double series[History::kMaxKeep];
    SparkOpts o;
    o.span_text = span;
    o.label = "Aircraft";
    Spark(c, kMainX0 + 1, y + 3, gw, 74, series, h.Series(kHAc, false, series), o);
    o.label = "Positions/s";
    Spark(c, kMainX0 + gw + 8, y + 3, gw, 74, series, h.Series(kHPos, false, series), o);
    y += 80;
    HLine(c, kMainX0, kMainX1, y);
    DrawNearestLine(c, D, kMainX0 + 1, kMainX1, y + 6);
    snprintf(s, sizeof s, "Farthest %s NM.  OK: list of %s", far, ac);
    FootInfo(c, s);
}
void HintsGsum(Ctx& ctx, Hints& h) {
    SetHint(h.ok, "List", nullptr, ctx.st.is_home ? "Options" : nullptr);
    SetHint(h.back, ctx.st.is_home ? "Menu" : "Back");
}
void KeyGsum(Ctx& ctx, Key k) {
    if (k == Key::kOk) { ctx.st.list_sel = 0; ctx.st.list_top = 0; ctx.nav.Go(ScreenId::kGlist); }
    else if (k == Key::kBack) ctx.nav.Back();
}

// ---- aircraft list ------------------------------------------------------------------------------------
// One ListRow per aircraft (up to kUiMaxTraffic, ~16 KB) plus the text of the rows on screen: PSRAM, allocated on
// first use. Only the rows on screen get their text (List draws nothing else).
constexpr int kListRowH = 12;
constexpr int kMaxVisible = 16;
struct ListStore {
    ListRow rows[kUiMaxTraffic];
    char cell[kMaxVisible][4][16];
};
ListStore* Store() {
    static ListStore* st = nullptr;
    if (!st) st = static_cast<ListStore*>(heap_caps_malloc(sizeof(ListStore), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    return st;
}

void DrawGlist(Ctx& ctx) {
    Canvas& c = *ctx.c;
    const Derived& D = ctx.D;
    UiState& st = ctx.st;
    int* idx = ctx.nav.work().order;
    const int n = SortedAircraft(D, idx);
    char s[48];
    DrawBanner(c, D);
    snprintf(s, sizeof s, "Aircraft: %d", n);
    const int y = DrawTitle(c, s, "Nearest first", D.warning >= 0 ? 16 : 0);
    // LIST_COLS
    ListCol cols[4];
    cols[0].x = kMainX0 + 2; cols[0].w = 56;
    cols[1].x = kMainX0 + 62; cols[1].w = 34;
    cols[2].x = kMainX0 + 142; cols[2].align = Align::kRight;
    cols[3].x = kMainX1 - 7; cols[3].align = Align::kRight;
    Text(c, cols[0].x, y, "Callsign", Role::kS, kBlack);
    Text(c, cols[1].x, y, "Type", Role::kS, kBlack);
    Text(c, cols[2].x, y, "Alt ft", Role::kS, kBlack, Align::kRight);
    Text(c, cols[3].x, y, "NM", Role::kS, kBlack, Align::kRight);
    st.list_sel = std::max(0, std::min(st.list_sel, n - 1));
    if (!n) Text(c, (kMainX0 + kMainX1) >> 1, y + 40, D.stale ? "No data: receivers silent" : "No aircraft heard", Role::kS, kBlack, Align::kCenter);
    ListStore* store = Store();
    ListRow* rows = store ? store->rows : nullptr;
    const int y0 = y + 11, y1 = kFootY - 3;
    if (rows && n) {
        // the rows List() will show: same window arithmetic as List()
        const int vis = std::max(1, (y1 - y0 + 1) / kListRowH);
        int top = st.list_top;
        if (st.list_sel < top) top = st.list_sel;
        if (st.list_sel >= top + vis) top = st.list_sel - vis + 1;
        top = std::max(0, std::min(top, std::max(0, n - vis)));
        auto& cell = store->cell;
        for (int i = 0; i < n; i++) rows[i] = ListRow();
        for (int v = 0; v < vis && v < kMaxVisible && top + v < n; v++) {
            const TrafficItem& x = D.T.all[idx[top + v]];
            const UiTraffic& t = *x.t;
            CallsignOf(cell[v][0], sizeof cell[v][0], t);
            snprintf(cell[v][1], sizeof cell[v][1], "%s", t.type[0] ? t.type : "--");
            if (t.airborne) FmtFt(cell[v][2], sizeof cell[v][2], AltOf(t));
            else snprintf(cell[v][2], sizeof cell[v][2], "GND");
            FmtNm(cell[v][3], sizeof cell[v][3], x.dist);  // "--" without a position
            for (int k = 0; k < 4; k++) rows[top + v].cells[k] = cell[v][k];
        }
        st.list_top = List(c, kMainX0, kMainX1 - 2, y0, y1, rows, n, cols, 4, st.list_sel, st.list_top, kListRowH);
    } else {
        st.list_top = List(c, kMainX0, kMainX1 - 2, y0, y1, nullptr, 0, cols, 4, -1, st.list_top, kListRowH);
    }
    if (n) snprintf(s, sizeof s, "%d of %d.  OK: card", st.list_sel + 1, n);
    else s[0] = 0;
    FootInfo(c, s);
}
void HintsGlist(Ctx&, Hints& h) {
    SetHint(h.up, "Prev");
    SetHint(h.ok, "Open");
    SetHint(h.down, "Next");
    SetHint(h.back, "Back");
}
void KeyGlist(Ctx& ctx, Key k) {
    UiState& st = ctx.st;
    const int n = ctx.D.T.num_all;
    if (k == Key::kUp) st.list_sel = std::max(0, st.list_sel - 1);
    else if (k == Key::kDown) st.list_sel = std::min(n - 1, st.list_sel + 1);
    else if (k == Key::kOk && n) {
        int* idx = ctx.nav.work().order;
        SortedAircraft(ctx.D, idx);
        snprintf(st.card_hex, sizeof st.card_hex, "%s", ctx.D.T.all[idx[st.list_sel]].t->hex);
        ctx.nav.Go(ScreenId::kGcard);
    } else if (k == Key::kBack) ctx.nav.Back();
}

// ---- aircraft card ------------------------------------------------------------------------------------
void DrawGcard(Ctx& ctx) {
    Canvas& c = *ctx.c;
    const Derived& D = ctx.D;
    int* idx = ctx.nav.work().order;
    int n = 0;
    const int i = SelectedAircraft(ctx.st, D, idx, &n);
    const int top = DrawBanner(c, D);
    int y = top ? top + 2 : 0;
    if (i < 0) {
        DrawTitle(c, "Aircraft", "", y);
        Text(c, 129, 80, "Aircraft no longer heard", Role::kS, kBlack, Align::kCenter);
        return;
    }
    const TrafficItem& x = D.T.all[idx[i]];
    const UiTraffic& t = *x.t;
    char s[96], f[96];
    Text(c, kMainX0 + 1, y, CallsignOf(s, sizeof s, t), Role::kL, kBlack);
    // [t.type, t.reg].filter(Boolean).join(" ") || "TYPE --"
    if (t.type[0] && t.reg[0]) snprintf(s, sizeof s, "%s %s", t.type, t.reg);
    else if (t.type[0] || t.reg[0]) snprintf(s, sizeof s, "%s", t.type[0] ? t.type : t.reg);
    else snprintf(s, sizeof s, "TYPE --");
    Text(c, kMainX1, y + 2, Fit(f, sizeof f, s, Role::kS, 90), Role::kS, kBlack, Align::kRight);
    snprintf(s, sizeof s, "%d of %d", i + 1, n);
    Text(c, kMainX1, y + 13, s, Role::kS, kBlack, Align::kRight);
    y += 24;
    HLine(c, kMainX0, kMainX1, y);
    y += 4;
    const int cw = (kMainX1 - kMainX0) / 3;
    struct Cell { const char* k; char v[24]; bool null; const char* unit; } cells[9];
    auto set = [](Cell& cl, const char* k, const char* unit) { cl.k = k; cl.v[0] = 0; cl.null = true; cl.unit = unit; };
    auto val = [](Cell& cl, const char* v) { snprintf(cl.v, sizeof cl.v, "%s", v); cl.null = false; };
    char b[24];
    set(cells[0], "Altitude", t.airborne ? "ft" : nullptr);
    if (t.airborne) val(cells[0], FmtFt(b, sizeof b, AltOf(t)));
    else val(cells[0], "GND");
    set(cells[1], "Climb", "fpm");
    if (!IsNull(t.vrate_fpm)) {
        char r[16];
        snprintf(b, sizeof b, "%s%s", t.vrate_fpm > 0 ? "+" : "", RoundStr(r, sizeof r, t.vrate_fpm));
        val(cells[1], b);
    }
    set(cells[2], "Speed", "kt");
    if (!IsNull(t.speed_kts)) val(cells[2], RoundStr(b, sizeof b, t.speed_kts));
    set(cells[3], "Distance", "NM");
    if (!IsNull(x.dist)) val(cells[3], FmtNm(b, sizeof b, x.dist));
    set(cells[4], "Bearing", "deg");
    if (!IsNull(x.brg)) { snprintf(b, sizeof b, "%03.0f", JsRound(x.brg) + 0.0); val(cells[4], b); }
    set(cells[5], "Track", "deg");
    if (!IsNull(t.direction_deg)) { snprintf(b, sizeof b, "%03.0f", JsRound(t.direction_deg) + 0.0); val(cells[5], b); }
    if (D.fixed) {
        set(cells[6], "Squawk", nullptr);
        if (t.squawk[0]) val(cells[6], t.squawk);
        set(cells[7], "Registration", nullptr);
        if (t.reg[0]) val(cells[7], t.reg);
    } else {
        set(cells[6], "Rel. altitude", nullptr);
        if (!IsNull(x.rel)) val(cells[6], RelAltTag(b, sizeof b, x.rel));
        set(cells[7], "Squawk", nullptr);
        if (t.squawk[0]) val(cells[7], t.squawk);
    }
    set(cells[8], "Heard on", nullptr);
    val(cells[8], t.src == TrafficSrc::kUat ? "UAT" : "1090");
    // a value that does not fit its column in M is drawn in S (same cell, unit beside it); never cut (t-0479)
    static const Role kValueRoles[2] = {Role::kM, Role::kS};
    for (int j = 0; j < 9; j++) {
        const Cell& cl = cells[j];
        const Role role = FitRole(f, sizeof f, cl.null ? "--" : cl.v, kValueRoles, 2,
                                  cw - 4 - (cl.unit ? TextW(cl.unit, Role::kS) + 2 : 0));
        Field(c, kMainX0 + 2 + (j % 3) * cw, y + (j / 3) * 34, cl.k, f, role, cl.null ? nullptr : cl.unit);
    }
    y += 100;
    char hex[12];
    size_t o = 0;
    bool removed = false;
    for (const char* p = t.hex; *p && o + 1 < sizeof hex; p++) {
        if (*p == '~' && !removed) { removed = true; continue; }
        hex[o++] = (char)toupper((unsigned char)*p);
    }
    hex[o] = 0;
    // one line, the fullest wording that fits (simulator fitFirst, t-0479: the age is never cut)
    char age[16], forms[4][96];
    FmtAge(age, sizeof age, IsNull(t.age_s) ? 0 : t.age_s);
    const char* np = x.has_pos ? "" : ", NO POSITION";
    snprintf(forms[0], sizeof forms[0], "Hex %s, last heard %s ago%s", hex, age, np);
    snprintf(forms[1], sizeof forms[1], "Hex %s, heard %s ago%s", hex, age, np);
    snprintf(forms[2], sizeof forms[2], "Hex %s, %s ago%s", hex, age, np);
    snprintf(forms[3], sizeof forms[3], "%s, %s ago%s", hex, age, np);
    const char* const cands[4] = {forms[0], forms[1], forms[2], forms[3]};
    Text(c, kMainX0 + 2, y + 1, FitFirst(f, sizeof f, cands, 4, Role::kS, kMainX1 - kMainX0 - 4), Role::kS, kBlack);
    FootInfo(c, "Up/Down: other aircraft");
}
void HintsGcard(Ctx&, Hints& h) {
    SetHint(h.up, "Prev");
    SetHint(h.down, "Next");
    SetHint(h.back, "List");
}
void KeyGcard(Ctx& ctx, Key k) {
    UiState& st = ctx.st;
    int* idx = ctx.nav.work().order;
    int n = 0;
    const int sel = SelectedAircraft(st, ctx.D, idx, &n);
    if (sel < 0) { if (k == Key::kBack) ctx.nav.Back(); return; }
    if (k == Key::kUp || k == Key::kDown) {
        const int i = std::max(0, std::min(n - 1, sel + (k == Key::kUp ? -1 : 1)));
        snprintf(st.card_hex, sizeof st.card_hex, "%s", ctx.D.T.all[idx[i]].t->hex);
        st.list_sel = i;
    } else if (k == Key::kBack) {
        st.list_sel = sel;
        st.card_hex[0] = 0;
        ctx.nav.Back();
    }
}
}  // namespace

const ScreenDef kGsumScreen = {DrawGsum, HintsGsum, KeyGsum};
const ScreenDef kGlistScreen = {DrawGlist, HintsGlist, KeyGlist};
const ScreenDef kGcardScreen = {DrawGcard, HintsGcard, KeyGcard};

}  // namespace winglet_ui
