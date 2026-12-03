// t-0589: phantom key presses on board 2 = a KEYS,200 run that kept going after the board left the bench.
// Runs the app's key front end in its order (WingletApp::Update: read -> KeyInjector::Apply -> ButtonDebouncer::Update
// -> KeyLatency::OnKeySource) at the loop's 4 ms pass, with real, bouncy, glitchy and failed-read key input.
#include <cstdint>
#include <cstdio>
#include <functional>

#include "key_injector.hh"
#include "key_latency.hh"
#include "ui_input.hh"

using namespace winglet_ui;

static int g_fail = 0;
#define CHECK(cond)                                                \
    do {                                                           \
        if (!(cond)) {                                             \
            printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
            g_fail++;                                              \
        }                                                          \
    } while (0)

struct Front {
    KeyInjector inj;
    ButtonDebouncer deb;
    KeyLatency kl;
    int presses_injected = 0, presses_real = 0, stops_real = 0, stops_done = 0, stops_forbidden = 0;
    int presses_after_real = 0;  // injected press edges after the first real contact
    bool real_seen = false;
    // real(t): real active-low bits at t; ok(t): read succeeded; forbidden(t): on a settings screen.
    void Run(uint32_t t0, uint32_t t1, const std::function<uint8_t(uint32_t)>& real,
             const std::function<bool(uint32_t)>& ok = nullptr, const std::function<bool(uint32_t)>& forbidden = nullptr) {
        for (uint32_t t = t0; t < t1; t += 4) {
            const bool read_ok = ok ? ok(t) : true;
            const uint8_t bits = read_ok ? real(t) : 0xFF;  // a failed read leaves the no-key default
            if (read_ok && (~bits & 0x0F)) real_seen = true;
            KeyInjector::Stop stop;
            const uint8_t raw = inj.Apply(bits, read_ok, t, forbidden ? forbidden(t) : false, &stop);
            const uint8_t held = inj.mask;
            if (stop == KeyInjector::Stop::kRealKey) {
                stops_real++;
                kl.OnInjectorStoppedByKey();
            }
            if (stop == KeyInjector::Stop::kDone) stops_done++;
            if (stop == KeyInjector::Stop::kForbiddenScreen) stops_forbidden++;
            deb.Update(raw, t);
            kl.OnKeySource(deb.press_events(), held, deb.glitch_events(), !read_ok);
            for (int k = 0; k < 4; k++) {
                if (!(deb.press_events() & (1u << k))) continue;
                if (held & (1u << k)) {
                    presses_injected++;
                    if (real_seen) presses_after_real++;
                } else {
                    presses_real++;
                }
            }
        }
    }
};

static uint8_t None(uint32_t) { return 0xFF; }
// A real press of key bit kb from t_on for dur ms, bouncing for the first bounce_ms (alternating every 4 ms).
static uint8_t Press(uint32_t t, uint8_t kb, uint32_t t_on, uint32_t dur, uint32_t bounce_ms = 0) {
    if (t < t_on || t >= t_on + dur) return 0xFF;
    if (t < t_on + bounce_ms && ((t - t_on) / 4) % 2) return 0xFF;
    return (uint8_t)(0xFF & ~kb);
}

static void TestRunCompletes() {
    Front f;
    f.inj.Start(50, 1, 400, 3000, 0);
    f.Run(0, 200000, None);
    CHECK(f.presses_injected == 50);
    CHECK(f.presses_real == 0);
    CHECK(f.stops_done == 1);
    CHECK(!f.inj.armed());
    CHECK(f.kl.source().injected == 50);
    CHECK(f.kl.source().real == 0);
    CHECK(f.kl.source().glitches == 0);
}

// The board leaves the bench in the middle of KEYS,200 and the owner presses BACK at 20 s: the injector must stop.
static void TestRealKeyStopsInjector() {
    Front f;
    f.inj.Start(200, 1, 400, 3000, 0);
    f.Run(0, 400000, [](uint32_t t) { return Press(t, 0x01, 20000, 150) & Press(t, 0x04, 60000, 120, 12); });
    CHECK(f.presses_injected > 0);     // it ran until the owner touched a key
    CHECK(f.presses_after_real == 0);  // and not one press after
    CHECK(f.presses_real == 2);        // BACK and the bouncy OK, once each
    CHECK(f.stops_real == 1);
    CHECK(f.stops_done == 0);
    CHECK(!f.inj.armed());
    CHECK(f.inj.mask == 0);
    CHECK(f.kl.source().stopped_by_key == 1);
    CHECK(f.kl.source().real == 2);
    CHECK(f.kl.source().injected == (uint32_t)f.presses_injected);
}

// A real key held while a synthetic key is down releases the synthetic key at once.
static void TestRealKeyReleasesHeld() {
    Front f;
    CHECK(f.inj.Hold(0x08, 3000, 0));
    f.Run(0, 400, [](uint32_t t) { return Press(t, 0x01, 200, 100); });
    CHECK(f.inj.mask == 0);
    CHECK(!f.inj.armed());
    CHECK(f.presses_injected == 1);  // the UP that was down before the hand
    f.Run(400, 6000, None);
    CHECK(f.presses_injected == 1);
}

// Glitches shorter than the debounce time are no press and are counted; they don't need an injector.
static void TestGlitches() {
    Front f;
    int n = 0;
    f.Run(0, 60000, [&](uint32_t t) {
        if (t % 997 < 4) return (uint8_t)(0xFF & ~(1u << ((t / 997) % 4)));  // one-sample contact
        if (t % 1499 < 20) return (uint8_t)(0xFF & ~0x02);                     // 20 ms contact (< 25 ms)
        return (uint8_t)0xFF;
    });
    n = f.presses_real + f.presses_injected;
    CHECK(n == 0);
    CHECK(f.kl.source().glitches > 90);
    CHECK(f.kl.source().real == 0);
}

// A failed read is 'no key': no press, no stop of the injector, counted.
static void TestFailedReads() {
    Front f;
    f.inj.Start(20, 3, 400, 1000, 0);
    f.Run(0, 60000, None, [](uint32_t t) { return (t / 4) % 5 != 0; });  // every 5th read fails
    CHECK(f.presses_real == 0);
    CHECK(f.presses_injected == 20);
    CHECK(f.stops_real == 0);
    CHECK(f.kl.source().read_fails > 2000);
    Front g;  // all reads failing (I2C off until restart): never a press
    g.Run(0, 20000, [](uint32_t) { return (uint8_t)0x00; }, [](uint32_t) { return false; });
    CHECK(g.presses_real == 0);
    CHECK(g.kl.source().read_fails == 5000);
    // Whatever bits a failed read leaves behind, it is no real contact: the injector keeps running.
    KeyInjector h;
    h.Start(5, 1, 400, 400, 0);
    KeyInjector::Stop s;
    h.Apply(0x00, false, 0, false, &s);
    CHECK(s != KeyInjector::Stop::kRealKey);
    CHECK(h.armed());
}

// A normal real press is still one press, with latency = debounce (press edge at >= 25 ms, < 33 ms).
static void TestRealPressLatency() {
    Front f;
    uint32_t edge = 0;
    for (uint32_t t = 0; t < 1000; t += 4) {
        KeyInjector::Stop s;
        const uint8_t raw = f.inj.Apply(Press(t, 0x02, 100, 150, 8), true, t, false, &s);
        f.deb.Update(raw, t);
        if (f.deb.press_events() & 0x02) edge = t;
    }
    CHECK(edge >= 125 && edge < 140);
}

static void TestDisarmAndForbidden() {
    Front f;
    f.inj.Start(100, 1, 400, 600, 0);
    f.Run(0, 3000, None);
    const int before = f.presses_injected;
    CHECK(before > 0);
    f.inj.Disarm();  // KEYS,STOP / EPD,DEFAULTS
    CHECK(f.inj.mask == 0);
    f.Run(3000, 20000, None);
    CHECK(f.presses_injected == before);
    Front g;
    g.inj.Start(100, 1, 400, 600, 0);
    g.Run(0, 20000, None, nullptr, [](uint32_t t) { return t > 2000; });
    CHECK(g.stops_forbidden == 1);
    CHECK(!g.inj.armed());
}

int main() {
    TestRunCompletes();
    TestRealKeyStopsInjector();
    TestRealKeyReleasesHeld();
    TestGlitches();
    TestFailedReads();
    TestRealPressLatency();
    TestDisarmAndForbidden();
    printf(g_fail ? "%d FAILED\n" : "all key_injector tests passed\n", g_fail);
    return g_fail ? 1 : 0;
}
