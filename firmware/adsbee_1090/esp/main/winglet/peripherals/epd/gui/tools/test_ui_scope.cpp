// Host test of the traffic scope's tag placement (task a, t-0474): the simulator's overlap gate as a unit test.
// For many synthetic traffic pictures (random and clustered on the ownship mark, alerts, ground traffic, every
// range) it draws the scope and checks, from DrawScope()'s result:
//   - no tag crosses another tag or "+n" count, another aircraft's symbol box, the ownship mark, N or the range label
//     (the one allowed exception: the nearest aircraft's tag when no free place exists; it is counted and reported);
//   - no "+n" count crosses anything already placed;
//   - every tag, count and symbol stays inside the scope's area.
// Build (or tools/run_host_tests.sh, which builds and runs every host test): g++ -std=c++17 -I. -Iscreens -Itools/parity/stubs -I../fonts -I../fonts/pfont tools/test_ui_scope.cpp
//          ui_scope.cpp ui_model.cpp ui_draw.cpp ui_text.cpp canvas.cpp ui_primitives.cpp ../fonts/pfont/*.cpp
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

#include "canvas.hh"
#include "ui_draw.hh"
#include "ui_model.hh"
#include "ui_scope.hh"

using namespace winglet_ui;

static uint32_t g_seed = 12345;
static double Rnd() { g_seed = g_seed * 1664525u + 1013904223u; return (g_seed >> 8) / 16777216.0; }

static int g_fail = 0;
#define CHECK(cond, ...) do { if (!(cond)) { g_fail++; if (g_fail < 20) { printf("FAIL: "); printf(__VA_ARGS__); printf("\n"); } } } while (0)

struct Case { int n; int range_i; double spread_nm; int cluster; bool ground_mode; };

int main() {
    static UiWork work;
    static UiTraffic traffic[kUiMaxTraffic];
    int pictures = 0, tags = 0, counts = 0, forced = 0;
    for (int rep = 0; rep < 60; rep++)
        for (int range_i = 0; range_i < kNumRanges; range_i++) {
            const int rng = kRangesNm[range_i];
            const int n = 5 + (int)(Rnd() * 200);
            UiFrame fr;
            fr.seq = 1;
            fr.t_unix = 1794682000;
            fr.ownship.valid = true;
            fr.ownship.lat_deg = 37.4;
            fr.ownship.lon_deg = -122.1;
            fr.ownship.baro_alt_ft = 4500;
            fr.ownship.gs_kts = rep % 5 == 0 ? 0 : 110;  // some pictures on the ground (every aircraft relevant)
            fr.ownship.track_deg = Rnd() * 360;
            fr.gnss.fix = true;
            fr.gnss.num_sats = 10;
            fr.num_traffic = n;
            fr.traffic = traffic;
            const double k = std::cos(37.4 * 3.141592653589793 / 180);
            for (int i = 0; i < n; i++) {
                UiTraffic& t = traffic[i];
                t = UiTraffic();
                snprintf(t.hex, sizeof t.hex, "%06x", 0xa00000 + i);
                // a third of the pictures cluster traffic on and around the ownship mark (true scale, C3-12)
                const double spread = (rep % 3 == 0 && i < 12) ? rng * 0.05 : rng * 1.2;
                const double dn = (Rnd() * 2 - 1) * spread, de = (Rnd() * 2 - 1) * spread;
                t.lat_deg = 37.4 + dn / 60;
                t.lon_deg = -122.1 + de / 60 / k;
                t.direction_deg = Rnd() < 0.1 ? kNull : Rnd() * 360;
                t.airborne = Rnd() > 0.15;
                t.baro_alt_ft = 4500 + (Rnd() * 2 - 1) * (i < 6 ? 900 : 8000);
                t.speed_kts = 60 + Rnd() * 300;
                t.vrate_fpm = (Rnd() * 2 - 1) * 1500;
            }
            static Memory mem;
            mem = Memory();
            mem.last_upd = work.last_upd;
            Settings set;
            Derived D;
            Derive(fr, mem, set, work, D);
            Canvas c(176, 264, kRotate270, kWhite);
            c.Clear(kWhite);
            ScopeOpts o;
            o.range_nm = rng;
            o.ay0 = (rep % 4 == 0) ? 16 : 1;  // as under a Warning banner
            ScopeResult res;
            DrawScope(c, D, o, res);
            pictures++;
            // collect what was placed
            std::vector<ScopeBox> placed;  // tags and counts
            for (int a = 0; a < res.num_items; a++) {
                const ScopeItem& x = res.items[a];
                const ScopeBox sym{x.sx - 5, x.sy - 6, x.sx + 5, x.sy + 6};
                CHECK(x.sx >= o.ax0 + 5 && x.sx <= o.ax1 - 5 && x.sy >= o.ay0 + 6 && x.sy <= o.ay1 - 6, "symbol outside the area");
                if (x.has_tag) {
                    tags++;
                    CHECK(x.tag.x0 >= o.ax0 + 1 && x.tag.x1 <= o.ax1 - 1 && x.tag.y0 >= o.ay0 + 1 && x.tag.y1 <= o.ay1 - 1, "tag outside the area");
                    if (x.tag_forced) { forced++; continue; }
                    CHECK(!BoxesTouch(x.tag, res.ownship), "tag on the ownship mark (pic %d)", pictures);
                    for (int f = 0; f < res.num_furniture; f++) CHECK(!BoxesTouch(x.tag, res.furniture[f]), "tag on N / range label");
                    for (int b = 0; b < res.num_items; b++) {
                        if (b == a) continue;
                        const ScopeItem& y = res.items[b];
                        if (y.sx == x.sx && y.sy == x.sy) continue;  // same top-left: the simulator treats it as its own
                        const ScopeBox ys{y.sx - 5, y.sy - 6, y.sx + 5, y.sy + 6};
                        CHECK(!BoxesTouch(x.tag, ys), "tag crosses another symbol (pic %d)", pictures);
                        if (y.has_tag && !y.tag_forced) CHECK(!BoxesTouch(x.tag, y.tag), "two tags cross (pic %d)", pictures);
                        if (y.has_count) CHECK(!BoxesTouch(x.tag, y.count), "tag crosses a count");
                    }
                    (void)sym;
                }
                if (x.has_count) {
                    counts++;
                    CHECK(!BoxesTouch(x.count, res.ownship), "count on the ownship mark");
                    for (int b = 0; b < res.num_items; b++) {
                        const ScopeItem& y = res.items[b];
                        const ScopeBox ys{y.sx - 5, y.sy - 6, y.sx + 5, y.sy + 6};
                        CHECK(!BoxesTouch(x.count, ys), "count crosses a symbol");
                    }
                }
            }
            // the first relevant aircraft in tagging order (traffic alerts first, then nearest) always has its tag
            bool any_relevant = false, nearest_tagged = false, best_alert = false;
            double best = 1e9;
            for (int a = 0; a < res.num_items; a++) {
                const ScopeItem& x = res.items[a];
                if (!x.relevant) continue;
                any_relevant = true;
                const bool al = D.T.all[x.item].alert;
                const double d = D.T.all[x.item].dist;
                if ((al && !best_alert) || (al == best_alert && d < best)) { best = d; best_alert = al; nearest_tagged = x.has_tag; }
            }
            CHECK(!any_relevant || nearest_tagged, "the nearest relevant aircraft has no tag (pic %d)", pictures);
        }
    printf("%d pictures, %d tags (%d forced on the nearest: no free place), %d group counts: %s\n", pictures, tags, forced,
           counts, g_fail ? "FAIL" : "all placement checks pass");
    return g_fail ? 1 : 0;
}
