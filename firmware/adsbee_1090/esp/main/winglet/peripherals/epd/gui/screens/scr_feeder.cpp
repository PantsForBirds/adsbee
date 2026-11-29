// Feeder home (verdict + 24 h graph) and Feeder details.
// Port of SHARED_SCREENS.feeder / .finfo (simulator src/concepts/wl/product.js).
// t-0473 foundation: keys and hints are complete; the drawing is TASK (c).
#include <cstdio>

#include "ui_primitives.hh"
#include "ui_shell.hh"

namespace winglet_ui {

// Feeder IP: Ethernet first, else the joined Wi-Fi network's (feederIp); nullptr none. Also used by the diagnostics.
const char* FeederIp(const UiFrame& fr) {
    if (fr.ethernet.ip[0]) return fr.ethernet.ip;
    return fr.wifi.sta_has_ip && fr.wifi.ip[0] ? fr.wifi.ip : nullptr;
}

namespace {
struct Part {
    char k[32];
    char v[32];
    bool ok;
};
// feederParts(): Network, Receivers, then one per feed.
int FeederParts(const Derived& D, Part* p, int max) {
    const UiFrame& fr = *D.fr;
    int n = 0;
    auto add = [&](bool ok, const char* k, const char* v) {
        if (n >= max) return;
        snprintf(p[n].k, sizeof p[n].k, "%s", k);
        snprintf(p[n].v, sizeof p[n].v, "%s", v);
        p[n].ok = ok;
        n++;
    };
    if (fr.ethernet.has_ip) add(true, "Network", "Ethernet OK");
    else if (fr.wifi.sta_has_ip) add(true, "Network", "Wi-Fi OK");
    else add(false, "Network", "DOWN");
    char v[32];
    if (D.stale) {
        char age[16];
        snprintf(v, sizeof v, "No data for %s", FmtAge(age, sizeof age, D.rx_age));
        add(false, "Receivers", v);
    } else {
        snprintf(v, sizeof v, "%d aircraft", fr.num_traffic);
        add(fr.num_traffic > 0, "Receivers", v);
    }
    for (int i = 0; i < fr.num_feeds && n < max; i++) {
        char k[32];
        snprintf(k, sizeof k, "Feed %s", fr.feeds[i].name);
        add(fr.feeds[i].connected, k, fr.feeds[i].connected ? "OK" : "DOWN");
    }
    return n;
}

void DrawFeeder(Ctx& ctx) {
    Canvas& c = *ctx.c;
    const Derived& D = ctx.D;
    const Verdict& V = D.verdict;
    const UiFrame& fr = *D.fr;
    const uint16_t ink = V.ok ? kBlack : kWhite;
    char b[96], t[32];
    if (!V.ok) FillRectSafe(c, kMainX0 - 1, 0, kMainX1 - kMainX0 + 3, 41, kBlack);
    Text(c, kMainX0 + 2, 1, V.word, Role::kXl, ink);
    snprintf(b, sizeof b, "Up %s", FmtUptime(t, sizeof t, fr.system.uptime_s));
    Text(c, kMainX1 - 2, 4, b, Role::kS, ink, Align::kRight);
    char upd[32];
    snprintf(upd, sizeof upd, "Updated %sZ", D.clock);
    Text(c, kMainX1 - 2, 27, upd, Role::kS, ink, Align::kRight);
    Text(c, kMainX0 + 2, 27, Fit(b, sizeof b, V.what, Role::kS, kMainX1 - kMainX0 - 8 - TextW(upd, Role::kS)), Role::kS, ink);
    int y = 43;
    const History& h = ctx.st.mem.hist24;
    double series[History::kMaxKeep];
    const int ns = h.Series(kHAc, true, series);
    char span[16];
    snprintf(span, sizeof span, "%.0f h", JsRound((h.Rows() * 30) / 60.0));
    SparkOpts so;
    so.label = "Aircraft, peak per 30 min";
    so.span_text = span;
    Spark(c, kMainX0 + 1, y, kMainX1 - kMainX0 - 1, 60, series, ns, so);
    y += 61;
    HLine(c, kMainX0, kMainX1, y);
    Part parts[2 + kUiMaxFeeds];
    const int np = FeederParts(D, parts, 4);
    for (int j = 0; j < np; j++) {
        const int xx = kMainX0 + 2 + (j % 2) * 94, yy = y + 3 + (j / 2) * 24;
        Text(c, xx, yy, Fit(b, sizeof b, parts[j].k, Role::kS, 92), Role::kS, kBlack);
        Fit(b, sizeof b, parts[j].v, Role::kS, 92);
        if (!parts[j].ok) {
            FillRectSafe(c, xx - 1, yy + 10, TextW(b, Role::kS) + 3, CellH(Role::kS), kBlack);
            Text(c, xx, yy + 10, b, Role::kS, kWhite);
        } else {
            Text(c, xx, yy + 10, b, Role::kS, kBlack);
        }
    }
    const char* ip = FeederIp(fr);
    snprintf(b, sizeof b, "IP %s.  OK: details", ip ? ip : "--");
    FootInfo(c, b);
}
void HintsFeeder(Ctx& ctx, Hints& h) {
    SetHint(h.ok, "Info", nullptr, ctx.st.is_home ? "Options" : nullptr);
    SetHint(h.back, ctx.st.is_home ? "Menu" : "Back");
}
void KeyFeeder(Ctx& ctx, Key k) {
    if (k == Key::kOk) ctx.nav.Go(ScreenId::kFinfo);
    else if (k == Key::kBack) ctx.nav.Back();
}

void DrawFinfo(Ctx& ctx) {
    Canvas& c = *ctx.c;
    const Derived& D = ctx.D;
    const UiFrame& fr = *D.fr;
    char b[80];
    snprintf(b, sizeof b, "%sZ", D.clock);
    int y = DrawTitle(c, "Feeder details", b);
    const char* ip = FeederIp(fr);
    Text(c, kMainX0 + 2, y + 1, "Web page (IP address)", Role::kS, kBlack);
    Text(c, kMainX0 + 2, y + 11, ip ? ip : "No address", Role::kM, kBlack);
    y += 30;
    auto row = [&](const char* k, const char* v) {
        if (y > kFootY - 12) return;  // the simulator stops after the row that passes this line
        Kv(c, kMainX0 + 2, kMainX1 - 2, y, k, v);
        y += 14;
    };
    row("Ethernet", fr.ethernet.has_ip ? "Connected" : fr.power_source == PowerSource::kPoe ? "NOT CONNECTED" : "--");
    if (fr.wifi.sta_has_ip) snprintf(b, sizeof b, "Joined, %s", fr.wifi.ip);
    row("Wi-Fi", fr.wifi.sta_has_ip ? b : "Not joined");
    for (int i = 0; i < fr.num_feeds; i++) {
        char k[32];
        snprintf(k, sizeof k, "Feed %s", fr.feeds[i].name);
        row(k, fr.feeds[i].connected ? "Connected" : "DISCONNECTED");
    }
    row("Uptime", FmtUptime(b, sizeof b, fr.system.uptime_s));
    row("Firmware", fr.system.fw_version);
    snprintf(b, sizeof b, "Rev %s", fr.system.board_rev);
    row("Board", b);
}
void HintsFinfo(Ctx&, Hints& h) { SetHint(h.back, "Back"); }
void KeyFinfo(Ctx& ctx, Key k) {
    if (k == Key::kBack) ctx.nav.Back();
}
}  // namespace

const ScreenDef kFeederScreen = {DrawFeeder, HintsFeeder, KeyFeeder};
const ScreenDef kFinfoScreen = {DrawFinfo, HintsFinfo, KeyFinfo};

}  // namespace winglet_ui
