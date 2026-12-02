// Diagnostics: five pages (Radios, GNSS, Power, Network, Sensors), graphs first (C3-7 A); the GNSS page is the u-blox
// diagnostics page (scr_gnss_diag.cpp, t-0512).
// Port of SHARED_SCREENS.diag + drawDiag (simulator src/concepts/wl/product.js).
// t-0473 foundation: keys and hints are complete; the drawing is TASK (c).
#include <cmath>
#include <cstdio>
#include <cstring>

#include "scr_gnss_diag.hh"
#include "ui_primitives.hh"
#include "ui_shell.hh"

namespace winglet_ui {


namespace {
constexpr int kDiagFields = 8;
struct DiagField {
    const char* k = "";
    char kb[32] = "";       // label storage when built (feeds)
    char v[64] = "";
    bool null = true;       // the simulator's null value: drawn "--"
    const char* Label() const { return kb[0] ? kb : k; }
};
struct DiagFields {
    DiagField f[kDiagFields];
    int n = 0;
    DiagField& Add(const char* k) { DiagField& d = f[n < kDiagFields ? n++ : kDiagFields - 1]; d = DiagField(); d.k = k; return d; }
    // value (nullptr = null)
    void Set(const char* k, const char* v) { DiagField& d = Add(k); if (v) { snprintf(d.v, sizeof d.v, "%s", v); d.null = false; } }
    // number with d decimals and an optional unit; null (NaN) stays null
    void Num(const char* k, double v, int digits, const char* unit = nullptr, const char* suffix = "") {
        DiagField& d = Add(k);
        if (IsNull(v)) return;
        char n[24];
        JsToFixed(n, sizeof n, v, digits);
        if (unit) snprintf(d.v, sizeof d.v, "%s %s", n, unit);
        else snprintf(d.v, sizeof d.v, "%s%s", n, suffix);
        d.null = false;
    }
};

// String(n) of a JavaScript number for the integers these pages show (NACp, NIC, mA).
const char* JsNum(char* buf, size_t len, double v) {
    if (IsNull(v)) { snprintf(buf, len, "--"); return buf; }
    if (v == std::trunc(v) && std::fabs(v) < 1e15) { snprintf(buf, len, "%.0f", v); return buf; }
    for (int p = 1; p <= 17; p++) {
        snprintf(buf, len, "%.*g", p, v);
        if (std::strtod(buf, nullptr) == v) break;
    }
    return buf;
}

void FieldsOf(const Derived& D, int page, DiagFields& F) {
    const UiFrame& fr = *D.fr;
    const auto& b = fr.battery;
    const auto& a = fr.ahrs;
    const auto& tm = fr.traffic_metrics;
    char t[40], t2[24];
    switch (page) {
        case 0: {  // Radios
            snprintf(t, sizeof t, "%d", tm.num_mode_s_aircraft);
            F.Set("1090 aircraft", t);
            snprintf(t, sizeof t, "%d", tm.num_uat_aircraft);
            F.Set("UAT aircraft", t);
            F.Num("Positions", D.pos_reports, 0, nullptr, "/s");
            if (D.T.num_positioned) {
                double m = -INFINITY;
                for (int i = 0; i < D.T.num_positioned; i++) m = std::fmax(m, D.T.all[D.T.positioned[i]].dist);
                snprintf(t, sizeof t, "%s NM", FmtNm(t2, sizeof t2, m));
                F.Set("Farthest", t);
            } else {
                F.Set("Farthest", nullptr);
            }
            F.Num("1090 messages/s", tm.valid_extended_squitter_frames, 0);
            F.Num("UAT messages/s", tm.valid_uat_adsb_frames, 0);
            F.Num("UAT uplinks/s", tm.valid_uat_uplink_frames, 0);
            if (IsNull(D.rx_age)) F.Set("Last message", nullptr);
            else { char age[16]; snprintf(t, sizeof t, "%s ago", FmtAge(age, sizeof age, D.rx_age)); F.Set("Last message", t); }
            break;
        }
        case 1:  // GNSS: the u-blox diagnostics page, scr_gnss_diag.cpp (t-0512)
            break;
        case 2: {  // Power
            F.Set("Source", fr.power_source == PowerSource::kPoe ? "PoE" : fr.power_source == PowerSource::kUsb ? "USB" : "Battery");
            snprintf(t, sizeof t, "%d %%", b.soc_pct);
            F.Set("Battery", t);
            F.Set("Time left", b.time_to_empty_min > 0 ? FmtDur(t, sizeof t, b.time_to_empty_min) : nullptr);
            F.Num("Remaining", b.remaining_mah, 0, "mAh");
            F.Num("Current", b.avg_current_ma, 0, "mA");
            F.Num("Power", IsNull(b.avg_power_mw) ? kNull : b.avg_power_mw / 1000, 2, "W");
            F.Set("Charger", fr.charger.charge_status == ChargeStatus::kFast   ? "Charging"
                             : fr.charger.charge_status == ChargeStatus::kDone ? "Full"
                                                                               : "Off");
            F.Set("External power", fr.charger.power_good ? "Yes" : "No");
            break;
        }
        case 3: {  // Network
            F.Set("Access point", fr.wifi.up || fr.efb_gdl90_clients ? "On" : "Off");
            snprintf(t, sizeof t, "%d", fr.efb_gdl90_clients);
            F.Set("EFB apps", t);
            F.Set("Wi-Fi joined", fr.wifi.sta_has_ip ? "Yes" : "No");
            const char* ip = FeederIp(fr);
            F.Set("IP address", ip ? ip : fr.wifi.up ? fr.wifi.ip : nullptr);
            F.Set("Ethernet", fr.ethernet.has_ip ? "OK" : fr.power_source == PowerSource::kPoe ? "DOWN" : nullptr);
            for (int i = 0; i < fr.num_feeds && i < 2; i++) {
                DiagField& d = F.Add("");
                snprintf(d.kb, sizeof d.kb, "Feed %s", fr.feeds[i].name);
                snprintf(d.v, sizeof d.v, "%s", fr.feeds[i].connected ? "OK" : "DOWN");
                d.null = false;
            }
            F.Set("Uptime", FmtUptime(t, sizeof t, fr.system.uptime_s));
            break;
        }
        default: {  // Sensors
            F.Set("AHRS", a.valid ? "Valid" : "NOT VALID");
            if (a.valid) {
                F.Num("Pitch", a.pitch_deg, 1, "deg");
                F.Num("Roll", a.roll_deg, 1, "deg");
                F.Num("Turn rate", a.turn_rate_dps, 1, "deg/s");
                F.Num("Load", a.g_load, 2, "g");
            } else {
                F.Set("Pitch", nullptr);
                F.Set("Roll", nullptr);
                F.Set("Turn rate", nullptr);
                F.Set("Load", nullptr);
            }
            F.Num("Pressure", fr.baro.pressure_hpa, 1, "hPa");
            F.Num("Baro temperature", fr.baro.temp_c, 1, "C");
            F.Num("Ambient light", fr.ambient_lux, 0, "lux");
            break;
        }
    }
}

void BattGauge(Canvas& c, int x, int y, int w, const UiFrame& fr) {
    Text(c, x, y, "Battery", Role::kS, kBlack);
    Box(c, x, y + 13, w - 6, 24);
    FillRectSafe(c, x + w - 6, y + 19, 4, 12, kBlack);
    FillRectSafe(c, x + 2, y + 15, (int)JsRound((w - 10) * fr.battery.soc_pct / 100.0), 20, kBlack);
    char t[32], n[24];
    if (fr.power_source == PowerSource::kBattery) snprintf(t, sizeof t, "%s mA", JsNum(n, sizeof n, fr.battery.avg_current_ma));
    else snprintf(t, sizeof t, "External power");
    Text(c, x, y + 41, t, Role::kS, kBlack);
}

void LinkDiagram(Canvas& c, int x, int y, int w, const Derived& D) {
    const UiFrame& fr = *D.fr;
    // a link not in use (no network joined in the cockpit) is "--", not DOWN
    const bool net_used = D.mode == Mode::kFeeder || fr.wifi.sta_has_ip || fr.ethernet.has_ip || fr.power_source == PowerSource::kPoe;
    bool feeds_ok = D.net_up;
    for (int i = 0; i < fr.num_feeds; i++) feeds_ok = feeds_ok && fr.feeds[i].connected;
    char efb[16];
    if (fr.efb_gdl90_clients > 0) snprintf(efb, sizeof efb, "%d app", fr.efb_gdl90_clients);
    else snprintf(efb, sizeof efb, "NONE");
    const char* const keys[4] = {"Wi-Fi", "EFB", "Network", "Feeds"};
    const char* const vals[4] = {fr.wifi.up || fr.efb_gdl90_clients > 0 ? "OK" : "OFF", efb,
                                 net_used ? (D.net_up ? "OK" : "DOWN") : "--", net_used ? (feeds_ok ? "OK" : "DOWN") : "--"};
    const int bw = (w - 2) / 4;
    for (int i = 0; i < 4; i++) {
        const int bx = x + i * bw, by = y + 13;
        const bool down = !std::strcmp(vals[i], "DOWN");
        if (down) FillRectSafe(c, bx, by, bw - 3, 26, kBlack);
        else Box(c, bx, by, bw - 3, 26);
        Text(c, bx + ((bw - 3) >> 1), by + 2, keys[i], Role::kS, down ? kWhite : kBlack, Align::kCenter);
        Text(c, bx + ((bw - 3) >> 1), by + 13, vals[i], Role::kS, down ? kWhite : kBlack, Align::kCenter);
    }
    Text(c, x, y, "Links (filled = down)", Role::kS, kBlack);
    const char* ip = FeederIp(fr);
    char t[64];
    snprintf(t, sizeof t, "IP %s", ip ? ip : fr.wifi.up ? fr.wifi.ip : "--");
    Text(c, x, y + 42, t, Role::kS, kBlack);
}

void RollGauge(Canvas& c, int x, int y, const UiFrame& fr) {
    const auto& a = fr.ahrs;
    Text(c, x, y, "Roll and pitch", Role::kS, kBlack);
    const int cx = x + 40, cy = y + 34, r = 21;
    DrawRing(c, cx, cy, r, 0, kBlack);
    if (a.valid) {
        const double ang = (-a.roll_deg * M_PI) / 180;
        const double off = std::fmax(-r + 4, std::fmin(r - 4, a.pitch_deg * 1.5));
        const double dx = std::cos(ang) * (r - 2), dy = std::sin(ang) * (r - 2);
        DrawLineClipped(c, (int)JsRound(cx - dx), (int)JsRound(cy + off - dy), (int)JsRound(cx + dx), (int)JsRound(cy + off + dy), kBlack);
        HLine(c, cx - 8, cx - 3, cy);
        HLine(c, cx + 3, cx + 8, cy);
        SetPixelSafe(c, cx, cy, kBlack);
    } else {
        Text(c, cx, cy - 5, "--", Role::kS, kBlack, Align::kCenter);
    }
    char t[40], n[24];
    snprintf(t, sizeof t, "Turn %s deg/s", a.valid && !IsNull(a.turn_rate_dps) ? JsToFixed(n, sizeof n, a.turn_rate_dps, 1) : "--");
    Text(c, x + 76, y + 13, t, Role::kS, kBlack);
    if (a.valid) snprintf(t, sizeof t, "Heading %03.0f deg", JsRound(a.heading_deg));
    else snprintf(t, sizeof t, "Heading -- deg");
    Text(c, x + 76, y + 26, t, Role::kS, kBlack);
    // the device's angles are measured; the simulator's "Estimated (sim)" variant is not ported (BUILD_SPEC 4.10)
    Text(c, x + 76, y + 39, "Measured", Role::kS, kBlack);
}

void DrawDiag(Ctx& ctx) {
    Canvas& c = *ctx.c;
    const Derived& D = ctx.D;
    const int page = ctx.st.diag_page;
    const bool detail = page == 1 && ctx.st.gnss_detail;
    char title[40], right[24];
    snprintf(title, sizeof title, "Diagnostics: %s", detail ? "GNSS, all" : page == 1 ? "GNSS" : page == 0 ? "radios" : page == 2 ? "power" : page == 3 ? "network" : "sensors");
    snprintf(right, sizeof right, "%d of %d", page + 1, kDiagPages);
    int y = DrawTitle(c, title, right);
    if (page == 1) {
        // t-0512: the u-blox diagnostics page (C/N0 bars + 14 values; OK: every number). Footer: how old a stale block is.
        char foot[48];
        DrawGnssDiag(c, y, *D.fr, detail, foot, sizeof foot, ctx.nav.work());
        if (foot[0]) FootInfo(c, foot);
        return;
    }
    DiagFields F;
    FieldsOf(D, page, F);
    const History& hf = ctx.st.mem.hist_fast;
    char span[16];
    snprintf(span, sizeof span, "%.0f min", JsRound((hf.Rows() * 5) / 60.0));
    const int gx = kMainX0 + 1, gw = kMainX1 - kMainX0 - 1;
    const int GH = 56, hw = (gw >> 1) - 3;
    double series[History::kMaxKeep];
    SparkOpts so;
    so.span_text = span;
    if (page == 0) {
        so.label = "1090 aircraft";
        Spark(c, gx, y + 1, hw, GH, series, hf.Series(kHA1090, false, series), so);
        so.label = "Positions/s";
        Spark(c, gx + hw + 6, y + 1, hw, GH, series, hf.Series(kHPos, false, series), so);
    } else if (page == 1) {
    } else if (page == 2) {
        so.label = "Battery %";
        so.max = 100;
        Spark(c, gx, y + 1, hw, GH, series, hf.Series(kHBatt, false, series), so);
        BattGauge(c, gx + hw + 6, y + 1, hw, *D.fr);
    } else if (page == 3) {
        LinkDiagram(c, gx, y + 1, gw, D);
    } else {
        RollGauge(c, gx, y + 1, *D.fr);
    }
    y += GH + 2;
    HLine(c, kMainX0, kMainX1, y);
    // label above value: 4 rows x 2 columns
    for (int j = 0; j < F.n; j++) {
        const int xx = kMainX0 + 2 + (j % 2) * 94, yy = y + 2 + (j / 2) * 22;
        char k[40], v[48];
        Fit(k, sizeof k, F.f[j].Label(), Role::kS, 90);
        Fit(v, sizeof v, F.f[j].null ? "--" : F.f[j].v, Role::kS, 90);
        Field(c, xx, yy, k, v, Role::kS);
    }
    // no footer: the simulator's "Message counts: not in the recording" / "Angles estimated from the flight" are
    // simulator-only (BUILD_SPEC 4.10)
}
void HintsDiag(Ctx& ctx, Hints& h) {
    const int p = ctx.st.diag_page;
    SetHint(h.up, "Prev", kDiagPageNames[(p + kDiagPages - 1) % kDiagPages]);
    // t-0512: OK on the GNSS page opens every number ("All"); OK ("Less") or Back returns
    // t-0533: hold OK = GNSS options (Clear assist data)
    if (GnssDetailOk(ctx)) SetHint(h.ok, ctx.st.gnss_detail ? "Less" : "All", nullptr, "Options");
    SetHint(h.down, "Next", kDiagPageNames[(p + 1) % kDiagPages]);
    SetHint(h.back, "Back");
}
void KeyDiag(Ctx& ctx, Key k) {
    UiState& st = ctx.st;
    const bool gnss_ok = GnssDetailOk(ctx);
    if (k == Key::kUp) { st.diag_page = (st.diag_page + kDiagPages - 1) % kDiagPages; st.gnss_detail = false; }
    else if (k == Key::kDown) { st.diag_page = (st.diag_page + 1) % kDiagPages; st.gnss_detail = false; }
    else if (k == Key::kOk && gnss_ok) { st.gnss_detail = !st.gnss_detail; st.dirty = true; }
    else if (k == Key::kBack && st.gnss_detail) { st.gnss_detail = false; st.dirty = true; }
    else if (k == Key::kBack) ctx.nav.Back();
}
}  // namespace

bool GnssDetailOk(const Ctx& ctx) { return ctx.st.diag_page == 1 && GnssDiagHasData(*ctx.D.fr); }

const ScreenDef kDiagScreen = {DrawDiag, HintsDiag, KeyDiag};

}  // namespace winglet_ui
