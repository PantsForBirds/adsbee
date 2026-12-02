// Host test (t-0553): the AUX port LED is dark whenever the AUX setting is Off, in every model state.
// 1) LedStateOf over every combination of row levels, warning / caution counts and both flash phases: port i follows
//    row i only (no row leaks into another port), and AUX is off whenever its row is off.
// 2) Derive() + LedStateOf over random frames (traffic incl. near traffic and traffic alerts, battery, charger, GNSS,
//    stale data, Wi-Fi, feeds) in every mode, setting combination and both phases, frame after frame with memory kept:
//    with AUX = Off the AUX row and LED are off every time; AUX = TRAFFIC / POWER do reach orange (the sweep is live).
// From gui/:
//   g++ -std=c++17 -Wall -I. -I../../../../../../../common/coprocessor tools/test_led_state.cpp
//       ui_model.cpp -o test_led_state && ./test_led_state
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <memory>

#include "ui_model.hh"

using namespace winglet_ui;

static int g_fail = 0;
static long g_checks = 0;
#define CHECK(cond)                                                    \
    do {                                                               \
        g_checks++;                                                    \
        if (!(cond)) {                                                 \
            if (g_fail < 20) printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
            g_fail++;                                                  \
        }                                                              \
    } while (0)

static uint32_t g_rng = 12345;
static uint32_t Rnd() {
    g_rng = g_rng * 1664525u + 1013904223u;
    return g_rng >> 8;
}
static double Uni(double a, double b) { return a + (b - a) * (Rnd() % 100000) / 100000.0; }
static bool Coin(int pct) { return (int)(Rnd() % 100) < pct; }

static LedColor Expected(Level lv) {
    return lv == Level::kOk ? LedColor::kGreen
                            : (lv == Level::kCaution || lv == Level::kWarning) ? LedColor::kOrange : LedColor::kOff;
}

static void SweepLedStateOf() {
    static Derived D;  // large (alerts): static
    for (int combo = 0; combo < 4 * 4 * 4 * 4 * 4; combo++) {
        int c = combo;
        for (int i = 0; i < 5; i++, c /= 4) D.rows[i].level = (Level)(c % 4);
        for (int warning = -1; warning <= 0; warning++)
            for (int cautions = 0; cautions <= 2; cautions++)
                for (int phase = 0; phase <= 1; phase++) {
                    D.warning = warning;
                    D.num_cautions = cautions;
                    const LedState L = LedStateOf(D, phase == 1);
                    for (int i = 1; i < 5; i++) CHECK(L.ports[i] == Expected(D.rows[i].level));
                    if (D.rows[0].level == Level::kOff) CHECK(L.ports[0] == LedColor::kOff);
                    if (D.rows[0].level == Level::kWarning)
                        CHECK(L.ports[0] == (phase ? LedColor::kOrange : LedColor::kOff));
                    else
                        CHECK(L.ports[0] == Expected(D.rows[0].level));
                }
    }
}

static void RandomFrame(UiFrame& fr, UiTraffic* traffic, double t) {
    fr = UiFrame{};
    fr.seq = (uint32_t)(t * 5);
    fr.t_unix = 1.7e9 + t;
    fr.time_valid = Coin(80);
    fr.fixed = Coin(20);
    fr.ownship.valid = Coin(80);
    if (fr.ownship.valid) {
        fr.ownship.lat_deg = 37.46 + Uni(-0.01, 0.01);
        fr.ownship.lon_deg = -122.11 + Uni(-0.01, 0.01);
        fr.ownship.baro_alt_ft = Coin(50) ? Uni(0, 8000) : kNull;
        fr.ownship.gnss_alt_ft = Coin(50) ? Uni(0, 8000) : kNull;
        fr.ownship.track_deg = Uni(0, 360);
        fr.ownship.gs_kts = Uni(0, 150);
        fr.ownship.on_ground = Coin(40);
    }
    fr.gnss.fix = Coin(60);
    fr.gnss.num_sats = Rnd() % 30;
    fr.gnss.hdop = Uni(0.5, 99);
    fr.num_traffic = Rnd() % 12;
    fr.traffic = traffic;
    for (int i = 0; i < fr.num_traffic; i++) {
        UiTraffic& a = traffic[i];
        a = UiTraffic{};
        a.uid = 0x100000 + i;
        snprintf(a.hex, sizeof a.hex, "a%05x", i & 0xffff);
        a.src = Coin(30) ? TrafficSrc::kUat : TrafficSrc::kModeS;
        if (fr.ownship.valid && Coin(80)) {
            const double r = Coin(40) ? 0.03 : 0.3;  // some within a few NM (near / alert)
            a.lat_deg = fr.ownship.lat_deg + Uni(-r, r);
            a.lon_deg = fr.ownship.lon_deg + Uni(-r, r);
        }
        a.direction_deg = Uni(0, 360);
        a.baro_alt_ft = Coin(90) ? (IsNull(fr.ownship.baro_alt_ft) ? 3000 : fr.ownship.baro_alt_ft) + Uni(-3000, 3000) : kNull;
        a.speed_kts = Uni(0, 300);
        a.vrate_fpm = Uni(-2000, 2000);
        a.airborne = Coin(85);
        a.age_s = Uni(0, 90);
        a.last_update_ms = t * 1000 - Uni(0, 5000);
    }
    fr.traffic_metrics.num_mode_s_aircraft = fr.num_traffic;
    fr.traffic_metrics.valid_extended_squitter_frames = Coin(80) ? Uni(0, 200) : kNull;
    fr.traffic_metrics.valid_uat_adsb_frames = Coin(50) ? Uni(0, 10) : kNull;
    fr.ahrs.valid = Coin(70);
    fr.battery.soc_pct = Rnd() % 101;
    fr.battery.time_to_empty_min = Coin(60) ? Uni(-1, 900) : -1;
    fr.charger.power_good = Coin(50);
    fr.charger.charge_status = (ChargeStatus)(Rnd() % 3);
    fr.power_source = (PowerSource)(Rnd() % 3);
    fr.ambient_lux = Coin(80) ? Uni(0, 20000) : kNull;
    fr.wifi.up = Coin(70);
    fr.ethernet.has_ip = Coin(20);
    fr.num_feeds = Rnd() % (kUiMaxFeeds + 1);
    for (int i = 0; i < fr.num_feeds; i++) {
        snprintf(fr.feeds[i].name, sizeof fr.feeds[i].name, "feed%d", i);
        fr.feeds[i].connected = Coin(70);
    }
    fr.efb_gdl90_clients = Rnd() % 3;
    fr.system.sd_mounted = Coin(70);
    fr.system.uptime_s = t;
    fr.system.rx_last_msg_age_s = Coin(20) ? Uni(0, 900) : kNull;
}

static void SweepDerive() {
    static UiWork work;
    static UiTraffic traffic[16];
    static Derived D;
    auto mem = std::make_unique<Memory>();
    mem->last_upd = work.last_upd;
    UiFrame fr;
    long aux_lit[3] = {0, 0, 0};
    double t = 0;
    for (int iter = 0; iter < 60000; iter++) {
        Settings s;
        for (int k = 0; k < kNumSettings; k++) s.v[k] = Rnd() % kSettings[k].num_values;
        const int aux = iter % 3;  // OFF, TRAFFIC, POWER
        s.v[kSetAux] = (uint8_t)aux;
        t += Uni(0.05, 3);
        RandomFrame(fr, traffic, t);
        D = Derived{};
        Derive(fr, *mem, s, work, D);
        for (int phase = 0; phase <= 1; phase++) {
            const LedState L = LedStateOf(D, phase == 1);
            if (aux == 0) {
                CHECK(D.rows[0].level == Level::kOff);
                CHECK(L.ports[0] == LedColor::kOff);
            } else if (L.ports[0] == LedColor::kOrange) {
                aux_lit[aux]++;
            }
        }
    }
    printf("derive sweep: AUX orange frames with TRAFFIC %ld, POWER %ld (must be > 0: the sweep reaches them)\n",
           aux_lit[1], aux_lit[2]);
    CHECK(aux_lit[1] > 0);
    CHECK(aux_lit[2] > 0);
    // Settings' stored index for AUX is the default (Off) on a fresh store.
    CHECK(!std::strcmp(Settings().Value(kSetAux), "OFF"));
}

int main() {
    SweepLedStateOf();
    SweepDerive();
    printf("test_led_state: %ld checks, %d failures\n", g_checks, g_fail);
    return g_fail ? 1 : 0;
}
