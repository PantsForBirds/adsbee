// Host unit test for the History buffers the ground summary graphs use (ui_model.hh; port of the simulator's
// History in src/concepts/wl/model.js). Not part of the ESP-IDF build (tools/ is not a source dir).
//   g++ -std=c++17 -I.. test_ui_history.cpp ../ui_model.cpp -o /tmp/test_ui_history && /tmp/test_ui_history
#include <cmath>
#include <cstdio>

#include "ui_model.hh"

using namespace winglet_ui;

static int g_fail = 0;
#define CHECK(cond)                                                \
    do {                                                           \
        if (!(cond)) {                                             \
            printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
            g_fail++;                                              \
        }                                                          \
    } while (0)

static const uint8_t kAcPos = (1 << kHAc) | (1 << kHPos);
static void Add(History& h, double t, double ac, double pos) {
    double s[kNumHistKeys] = {ac, pos, 0, 0, 0, 0};
    h.Add(t, s, kAcPos);
}

int main() {
    double out[History::kMaxKeep];
    {  // samples in one bucket: mean and max; a new bucket starts a new row
        History h(60, 60);
        Add(h, 600, 10, 1);
        Add(h, 630, 20, 3);
        Add(h, 659, 30, 2);   // still bucket 10
        Add(h, 660, 5, 0);    // bucket 11
        CHECK(h.Rows() == 2);
        CHECK(h.Series(kHAc, false, out) == 2 && out[0] == 20 && out[1] == 5);
        CHECK(h.Series(kHAc, true, out) == 2 && out[0] == 30);
        CHECK(h.Series(kHPos, true, out) == 2 && out[0] == 3);
        CHECK(h.SpanMin() == 1);
    }
    {  // keeps the last `keep` buckets (oldest dropped first); span in minutes
        History h(60, 60);
        for (int i = 0; i < 75; i++) Add(h, 1000.0 * 60 + i * 60, i, 0);
        CHECK(h.Rows() == 60);
        h.Series(kHAc, false, out);
        CHECK(out[0] == 15 && out[59] == 74);
        CHECK(h.SpanMin() == 59);
    }
    {  // 5 s buckets over 5 min (diagnostics), 30 min buckets over 24 h (feeder): spans
        History f(5, 60), d(1800, 48);
        for (int i = 0; i < 61; i++) Add(f, 5 * i, 1, 1);
        CHECK(f.Rows() == 60 && f.SpanMin() == 5);  // round(59 * 5 / 60)
        for (int i = 0; i < 10; i++) Add(d, 1800.0 * i, 1, 1);
        CHECK(d.Rows() == 10 && d.SpanMin() == 270);
    }
    {  // a jump back in time (scrub) or forward by more than the whole window restarts the buffer
        History h(60, 60);
        Add(h, 6000, 1, 0);
        Add(h, 6060, 2, 0);
        Add(h, 5000, 3, 0);  // back in time
        CHECK(h.Rows() == 1);
        Add(h, 5000 + 60 * 60 + 61, 4, 0);  // more than bucket * keep ahead
        CHECK(h.Rows() == 1);
        Add(h, 5000 + 60 * 60 + 61 + 0.5, 6, 0);  // half a second later: same bucket, no restart
        h.Series(kHAc, false, out);
        CHECK(h.Rows() == 1 && out[0] == 5);
    }
    {  // empty history: span 0, no rows (the graph shows "Collecting")
        History h(60, 60);
        CHECK(h.Rows() == 0 && h.SpanMin() == 0);
    }
    printf(g_fail ? "%d check(s) failed\n" : "all History tests passed\n", g_fail);
    return g_fail ? 1 : 0;
}
