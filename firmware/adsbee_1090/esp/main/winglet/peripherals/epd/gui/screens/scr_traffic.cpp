// Traffic (cockpit home; "Traffic map" in the ground menu) and the Status page (OK from traffic).
// Port of SHARED_SCREENS.traffic / .status (simulator src/concepts/wl/product.js, prod rules).
// Keys and hints: t-0473 foundation. Drawing: task (a), t-0474 (the scope itself is in ui_scope.cpp).
#include <cmath>
#include <cstdio>
#include <cstring>

#include "ui_primitives.hh"
#include "ui_scope.hh"
#include "ui_shell.hh"

namespace winglet_ui {

namespace {
void DrawTraffic(Ctx& ctx) {
    Canvas& c = *ctx.c;
    const int top = DrawBanner(c, ctx.D);
    ScopeOpts o;
    o.r = 66;
    o.cx = (kMainX0 + kMainX1) >> 1;
    o.cy = 82;
    o.range_nm = kRangesNm[ctx.st.range_i];
    o.ax0 = kMainX0; o.ay0 = top + 1; o.ax1 = kMainX1; o.ay1 = 150;
    o.terrain = true;
    ScopeResult res;
    DrawScope(c, ctx.D, o, res);
    FillRectSafe(c, kMainX0, 151, kMainX1 - kMainX0 + 1, kH - 151, kWhite);
    if (top) DrawBanner(c, ctx.D);
    DrawNearestLine(c, ctx.D, kMainX0 + 1, kMainX1, 152);
    char forms[4][96], info[96];
    const int nf = ScopeInfoForms(forms, ctx.D, ctx.st.settings, res);
    const char* cands[4] = {forms[0], forms[1], forms[2], forms[3]};
    FootInfo(c, FitFirst(info, sizeof info, cands, nf, Role::kS, kMainX1 - kMainX0));
}
void HintsTraffic(Ctx& ctx, Hints& h) {
    RangeHint(ctx.st, -1, h.up);
    SetHint(h.ok, "Status", nullptr, ctx.st.is_home ? "Options" : nullptr);
    RangeHint(ctx.st, 1, h.down);
    SetHint(h.back, ctx.st.is_home ? "Menu" : "Back");
}
void KeyTraffic(Ctx& ctx, Key k) {
    UiState& st = ctx.st;
    if (k == Key::kUp && st.range_i > 0) st.range_i--;
    else if (k == Key::kDown && st.range_i < kNumRanges - 1) st.range_i++;
    else if (k == Key::kOk) ctx.nav.Go(ScreenId::kStatus);
    else if (k == Key::kBack) ctx.nav.Back();
}

// The six label / value rows of the status page (the simulator's statusLines()).
struct StatusLine {
    const char* k;
    char v[48];
    Level lv;
};
void StatusLines(const Derived& D, StatusLine* L) {
    const UiFrame& fr = *D.fr;
    const auto& g = fr.gnss;
    const auto& b = fr.battery;
    char t[24];
    L[0].k = "Position"; L[0].lv = D.rows[1].level;
    if (D.fixed) snprintf(L[0].v, sizeof L[0].v, "Fixed position");
    else if (g.fix) snprintf(L[0].v, sizeof L[0].v, "3D fix, %d satellites", g.num_sats);
    else if (!strcmp(D.rows[1].word, "LOST")) snprintf(L[0].v, sizeof L[0].v, "NO POSITION (lost)");
    else snprintf(L[0].v, sizeof L[0].v, "No position yet, %d satellites", g.num_sats);
    L[1].k = "EFB"; L[1].lv = D.rows[3].level;
    if (fr.efb_gdl90_clients > 0) snprintf(L[1].v, sizeof L[1].v, "%d connected", fr.efb_gdl90_clients);
    else if (!strcmp(D.rows[3].word, "LOST")) snprintf(L[1].v, sizeof L[1].v, "Disconnected");
    else if (!strcmp(D.rows[3].word, "OFF")) snprintf(L[1].v, sizeof L[1].v, "Wi-Fi off");
    else snprintf(L[1].v, sizeof L[1].v, "None yet");
    L[2].k = "Battery"; L[2].lv = D.power.level;
    if (fr.power_source == PowerSource::kPoe) snprintf(L[2].v, sizeof L[2].v, "PoE power");
    else if (fr.power_source != PowerSource::kBattery) snprintf(L[2].v, sizeof L[2].v, "%d%%, %s", b.soc_pct, b.soc_pct >= 100 ? "full" : "charging");
    else snprintf(L[2].v, sizeof L[2].v, "%d%%, %s left", b.soc_pct, FmtDur(t, sizeof t, b.time_to_empty_min));
    L[3].k = "1090 / UAT"; L[3].lv = D.stale ? Level::kCaution : Level::kOk;
    if (D.stale) snprintf(L[3].v, sizeof L[3].v, "No data for %s", FmtAge(t, sizeof t, D.rx_age));
    else snprintf(L[3].v, sizeof L[3].v, "%d / %d aircraft", fr.traffic_metrics.num_mode_s_aircraft, fr.traffic_metrics.num_uat_aircraft);
    const auto& o = fr.ownship;
    const bool ok_pos = o.valid && !D.fixed;
    L[4].k = "Altitude"; L[4].lv = Level::kOk;
    if (ok_pos && !IsNull(o.baro_alt_ft)) snprintf(L[4].v, sizeof L[4].v, "%s ft", FmtFt(t, sizeof t, o.baro_alt_ft));
    else snprintf(L[4].v, sizeof L[4].v, "--");
    L[5].k = "Speed, track"; L[5].lv = Level::kOk;
    if (ok_pos)
        snprintf(L[5].v, sizeof L[5].v, "%.0f kt, %03.0f deg", JsRound(IsNull(o.gs_kts) ? 0 : o.gs_kts),
                 JsRound(IsNull(o.track_deg) ? 0 : o.track_deg));
    else snprintf(L[5].v, sizeof L[5].v, "--");
}

void DrawStatus(Ctx& ctx) {
    Canvas& c = *ctx.c;
    const Derived& D = ctx.D;
    const int top = DrawBanner(c, D);
    int y = top ? top + 2 : 0;
    char mode[16], right[32];
    ShowValue(mode, sizeof mode, kSettings[kSetMode].values[(int)D.mode]);
    snprintf(right, sizeof right, "%s, %sZ", mode, D.clock);
    y = DrawTitle(c, "Status", right, y);
    StatusLine L[6];
    StatusLines(D, L);
    for (const auto& l : L) {
        Kv(c, kMainX0 + 2, kMainX1 - 2, y + 1, l.k, l.v);
        if (l.lv == Level::kCaution || l.lv == Level::kWarning) {
            char f[48];
            const int w = TextW(Fit(f, sizeof f, l.v, Role::kS, 130), Role::kS);
            Box(c, kMainX1 - 4 - w, y - 1, w + 4, CellH(Role::kS) + 3);
        }
        y += 14;
    }
    HLine(c, kMainX0, kMainX1, y + 1);
    DrawNearestLine(c, D, kMainX0 + 1, kMainX1, y + 7);
    y += 18;
    // the Cautions and Info joined in one line
    char notes[192] = "";
    for (int i = 0; i < D.num_alerts; i++) {
        const Alert& a = D.alerts[i];
        if (a.sev != Sev::kCaution && a.sev != Sev::kInfo) continue;
        const size_t l = strlen(notes);
        snprintf(notes + l, sizeof notes - l, "%s%s", l ? ". " : "", a.text);
    }
    if (notes[0] && y < 150) {
        char f[192];
        Text(c, kMainX0 + 2, y + 2, Fit(f, sizeof f, notes, Role::kS, kMainX1 - kMainX0 - 4), Role::kS, kBlack);
    }
    FootInfo(c, ctx.st.is_home ? "OK: traffic map" : "");
}
void HintsStatus(Ctx& ctx, Hints& h) {
    SetHint(h.ok, "Map", nullptr, ctx.st.is_home ? "Options" : nullptr);
    SetHint(h.back, ctx.st.is_home ? "Menu" : "Back");
}
void KeyStatus(Ctx& ctx, Key k) {
    if (k == Key::kOk) ctx.nav.Go(ScreenId::kTraffic);
    else if (k == Key::kBack) ctx.nav.Back();
}
}  // namespace

const ScreenDef kTrafficScreen = {DrawTraffic, HintsTraffic, KeyTraffic};
const ScreenDef kStatusScreen = {DrawStatus, HintsStatus, KeyStatus};

}  // namespace winglet_ui
