// Host test (t-0560): key-to-screen latency.
//  1. ButtonDebouncer additions (contact time, raw keys, Consume) and the RefreshPolicy knobs (quiet window, settle
//     delay, cleanups only when the keys are idle, the cleanup owed after an abort).
//  2. The KeyLatency instrument (histogram, percentiles, worst list, causes).
//  3. A loop simulator: the real ButtonDebouncer + RefreshPolicy + KeyLatency driven like WingletApp::Update(), with
//     a panel model timed on board 2 (partial / settle 365 ms, inverse clean 2 x 365 ms, OTP full 1758 ms, draw 29 ms,
//     push 6 ms, loop pass ~4 ms; t-0550 logs) and a human-like key stream (bursts of presses, holds 70-200 ms).
//     It prints the computed latency (contact -> push) for the t-0550 loop ("before") and the t-0560 defaults
//     ("after"), with and without the EXPERIMENTAL abort, and checks the targets.
// From gui/:
//   g++ -std=c++17 -O1 -Wall -I. tools/test_key_latency.cpp -o test_key_latency && ./test_key_latency [-v]
#include <algorithm>
#include <cstdio>
#include <cstring>
#include <vector>

#include "key_latency.hh"
#include "ui_input.hh"

using namespace winglet_ui;

static int g_fail = 0;
static bool g_verbose = false;
#define CHECK(cond)                                                     \
    do {                                                                \
        if (!(cond)) {                                                  \
            printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);      \
            g_fail++;                                                   \
        }                                                               \
    } while (0)

// ---- t-0572: per-transition split, draw time per screen, live attitude rate -----------------------------------
static const char* Nm(int s) { static const char* n[] = {"traffic", "status", "att", "menu"}; return s < 4 ? n[s] : "x"; }
static void TestTransitionsAndLive() {
    KeyLatency k;
    k.set_screen_name(Nm);
    // traffic -> status by OK: release (t-0560: 160 ms) then press edge (t-0572: 40 ms)
    k.OnEvent(2, KeyFire::kRelease, 1000, 1130, PanelState::kIdle, 0);
    k.OnPush(1160, false, 1);
    k.OnIdle(1530);
    k.OnEvent(2, KeyFire::kPressEdge, 2000, 2030, PanelState::kIdle, 0);
    k.OnPush(2040, false, 1);
    k.OnIdle(2400);
    k.OnEvent(2, KeyFire::kPressEdge, 3000, 3030, PanelState::kIdle, 0);
    k.OnPush(3060, false, 1);
    k.OnIdle(3420);
    // status -> traffic by Back press edge
    k.OnEvent(0, KeyFire::kPressEdge, 4000, 4030, PanelState::kContent, 1);
    k.OnPush(4300, false, 0);
    k.OnIdle(4700);
    CHECK(k.num_trans() == 3);
    CHECK(k.trans(0).from == 0 && k.trans(0).to == 1 && k.trans(0).fire == KeyFire::kRelease && k.trans(0).n == 1 &&
          k.trans(0).max == 160);
    CHECK(k.trans(1).fire == KeyFire::kPressEdge && k.trans(1).n == 2 && k.trans(1).sum == 100 && k.trans(1).max == 60);
    CHECK(k.trans(2).from == 1 && k.trans(2).to == 0 && k.trans(2).key == 0 && k.trans(2).max == 300);
    bool saw = false;
    k.Print([&](const char* l) {
        if (strstr(l, "traffic->status OK press 2/50/60;") && strstr(l, "status->traffic BACK press 1/300/300;")) saw = true;
        if (g_verbose) printf("  %s\n", l);
    });
    CHECK(saw);
    // draw time per screen
    k.OnDrawTime(2, 30000);
    k.OnDrawTime(2, 34000);
    k.OnDrawTime(-1, 1);
    k.OnDrawTime(KeyLatency::kScreens, 1);
    // live attitude: pushes every 400 ms (1 steady), sample ages 10..40 ms; a 5 s gap starts a new run
    k.OnLivePush(10000, 9990, false);
    k.OnLivePush(10400, 10380, false);
    k.OnLivePush(10800, 10760, true);
    k.OnLivePush(16000, 15990, false);  // after a gap: not a period
    k.OnLivePush(16380, 16370, false);
    const KeyLatency::LiveStat& l = k.live();
    CHECK(l.n == 5 && l.steady == 1 && l.periods == 3 && l.period_min == 380 && l.period_max == 400);
    CHECK(l.age_max == 40 && l.age_sum == 10 + 20 + 40 + 10 + 10);
    CHECK(l.fps_x100() == 254);  // 3 periods in 1180 ms
    bool saw_draw = false, saw_live = false;
    k.PrintScreens([&](const char* x) {
        if (strstr(x, "att 2/32.0/34.0")) saw_draw = true;
        if (strstr(x, "frames=5 (steady 1 Hz 1) fps=2.54 period ms min/mean/max=380/393/400 sample->push ms mean/max=18/40"))
            saw_live = true;
        if (g_verbose) printf("  %s\n", x);
    });
    CHECK(saw_draw && saw_live);
    // t-0577: distinct attitudes (>= 0.05 deg apart), live / steady time (gaps over 1 s not counted), source samples
    {
        KeyLatency q;
        q.OnLivePush(1000, 990, false, 1.0, 2.0);
        q.OnLivePush(1370, 1360, false, 1.04, 2.0);  // < 0.05 apart: not distinct
        q.OnLivePush(1740, 1730, false, 1.10, 2.0);
        q.OnLivePush(2110, 2100, false, 1.10, 1.94);
        q.OnLivePush(2480, 2470, true, 1.10, 1.94);  // identical
        CHECK(q.live().distinct == 3 && q.live().n == 5);
        for (uint32_t t = 1000; t <= 3000; t += 4) q.OnLiveState(t, t < 2500);
        q.OnLiveState(5000, false);  // a 2 s gap (page left): not counted
        q.OnLiveState(5004, false);
        CHECK(q.live().moving_ms == 1496 && q.live().steady_ms == 508);  // each gap counts for the state at its end
        for (int i = 0; i < 240; i++) q.OnSourceSample();
        q.SetFifoSamples(120);
        CHECK(q.live().distinct_x100() == 149);  // 3 in 2.004 s
        bool saw = false;
        q.PrintScreens([&](const char* x) {
            if (strstr(x, "distinct=3 (1.49/s over 2.0 s shown: moving 1.4 s, steady 0.5 s); source 119 new samples/s seen by "
                          "the UI loop, AHRS FIFO 120 Hz"))
                saw = true;
            if (g_verbose) printf("  %s\n", x);
        });
        CHECK(saw);
        q.Reset();
        CHECK(q.live().distinct == 0 && q.live().moving_ms == 0 && q.live().source_samples == 0);
    }
    k.Reset();
    CHECK(k.num_trans() == 0 && k.live().n == 0);
    bool named = false;
    k.OnEvent(1, KeyFire::kLong, 0, 800, PanelState::kIdle, 3);
    k.OnPush(820, false, 0);
    k.OnIdle(1200);
    k.Print([&](const char* x) { if (strstr(x, "menu->traffic DOWN long")) named = true; });
    CHECK(named);  // Reset keeps the screen names
}

// ---- 1. debouncer + policy units ---------------------------------------------------------------------------------
static void TestDebouncerAdditions() {
    ButtonDebouncer d;
    const uint8_t kNone = 0xFF, kUp = 0xF7;  // bit 3
    d.Update(kNone, 0);
    d.Update(kUp, 10);  // first raw sample down
    CHECK(d.raw_down() == 0x08 && d.contact_ms(3) == 10);
    d.Update(kUp, 20);
    CHECK(d.press_events() == 0);
    d.Update(kUp, 35);  // 25 ms after the first sample: accepted
    CHECK(d.press_events() == 0x08);
    d.Consume(0x08);
    uint32_t t = 40;
    int shorts = 0, longs = 0;
    for (; t < 1200; t += 5) {  // hold past the long-press time
        d.Update(kUp, t);
        shorts += d.short_events() != 0;
        longs += d.long_press_events() != 0;
    }
    for (; t < 1300; t += 5) {
        d.Update(kNone, t);
        shorts += d.short_events() != 0;
    }
    CHECK(shorts == 0 && longs == 0);  // consumed: neither follows
    CHECK(d.raw_down() == 0);
    // the next press is normal again
    d.Update(kUp, 1400);
    d.Update(kUp, 1430);
    CHECK(d.press_events() == 0x08 && d.contact_ms(3) == 1400);
    d.Update(kNone, 1500);
    d.Update(kNone, 1530);
    CHECK(d.short_events() == 0x08);
}

static void TestPolicyKnobs() {
    // Built-in defaults are the t-0550 behaviour: no quiet window, settle right away.
    {
        RefreshPolicy p;
        p.Decide(1, 0, 0);
        p.NoteKeys(0x08, true, 100);
        CHECK(!p.Quiet(100));
        CHECK(p.WantsFrame(0, 1100));
    }
    RefreshPolicy p;
    p.set_quiet_ms(1500);
    p.set_settle_delay_ms(1200);
    p.set_clean_idle_ms(5000);
    p.set_partials_per_full(2);
    CHECK(p.Decide(1, 0, 0) == RefreshKind::kFull);
    // data frame at 1000: partial, then a settle only 1200 ms after it
    CHECK(p.WantsFrame(0, 1000));
    CHECK(p.Decide(2, 0, 1000) == RefreshKind::kPartial);
    CHECK(!p.TakeSettlePass(1500));
    CHECK(p.TakeSettlePass(2200));
    // a key down: no data frame, no settle, no cleanup while it is down and for 1.5 s after the last activity
    CHECK(p.Decide(3, 0, 3000) == RefreshKind::kPartial);  // 2 partials since the full: a full is owed next
    p.NoteKeys(0x02, false, 3100);
    CHECK(p.Quiet(3100) && !p.WantsFrame(0, 4500) && !p.TakeSettlePass(4500));
    p.NoteKeys(0, true, 3200);  // released, event handled
    p.NoteInput();
    CHECK(p.WantsFrame(0, 3210));  // the key frame is never held
    CHECK(p.Decide(4, 0, 3210) == RefreshKind::kPartial);
    p.NoteKeys(0, false, 3300);
    CHECK(p.Quiet(4699) && !p.Quiet(4700));
    CHECK(!p.WantsFrame(0, 4600) && p.WantsFrame(0, 4700));
    // owed full waits for 5 s of key idle (key activity at 3200): a content change at 5000 is a partial, at 8300 a full
    CHECK(p.Decide(5, 0, 5000) == RefreshKind::kPartial);
    CHECK(p.Decide(6, 0, 8300) == RefreshKind::kFull);
    // NoteAbort: one cleanup owed even without partials, once idle
    RefreshPolicy q;
    q.set_quiet_ms(1500);
    q.set_clean_idle_ms(5000);
    q.set_partials_per_full(0);  // never a periodic full
    q.Decide(1, 0, 0);
    q.NoteKeys(0, true, 100);
    q.NoteAbort();
    CHECK(q.owes_cleanup());
    CHECK(q.Decide(2, 0, 2000) == RefreshKind::kPartial);  // not yet: keys touched 1.9 s ago
    CHECK(q.Decide(3, 0, 5200) == RefreshKind::kFull && !q.owes_cleanup());
    CHECK(q.Decide(4, 0, 6300) == RefreshKind::kPartial);  // only one
    // CLEANIDLE ceiling: with keys never idle for CLEANIDLE, the owed full still runs after 4 periods, outside QUIET
    RefreshPolicy c;
    c.set_quiet_ms(1500);
    c.set_clean_idle_ms(30000);
    c.set_partials_per_full(3);
    c.Decide(1, 0, 0);
    uint32_t t = 1000;
    int partials = 0;
    for (; partials < 11; t += 1000) {  // a key every 2 s, content every 1 s
        if (t % 2000 == 0) c.NoteKeys(0, true, t - 1600);
        CHECK(c.Decide(100 + t, 0, t) == RefreshKind::kPartial);
        partials++;
    }
    c.NoteKeys(0, true, t - 100);
    CHECK(c.Decide(100 + t, 0, t) == RefreshKind::kPartial);  // 12th: ceiling reached but QUIET
    t += 2000;
    CHECK(c.Decide(100 + t, 0, t) == RefreshKind::kFull);     // out of QUIET: the full
}

// ---- 2. instrument -------------------------------------------------------------------------------------------------
static void TestInstrument() {
    KeyLatency k;
    CHECK(KeyLatency::Bucket(0) == 0 && KeyLatency::Bucket(49) == 0 && KeyLatency::Bucket(50) == 1 &&
          KeyLatency::Bucket(1999) == 8 && KeyLatency::Bucket(2000) == 9);
    // press-edge event at 1030 (contact 1000), drawn 1031, pushed 1066, done 1431
    k.OnEvent(3, KeyFire::kPressEdge, 1000, 1030, PanelState::kIdle);
    k.OnDraw(1031);
    k.OnPush(1066, false);
    CHECK(k.count() == 0);  // recorded when complete
    k.OnIdle(1431);
    CHECK(k.count() == 1 && k.max_total() == 66 && k.hist(1) == 1);
    // two events coalesced into one frame that waited for a content partial
    k.OnEvent(1, KeyFire::kPressEdge, 2000, 2030, PanelState::kContent);
    k.OnEvent(1, KeyFire::kPressEdge, 2200, 2230, PanelState::kContent);
    k.OnDraw(2031);
    k.OnDraw(2231);
    k.OnPush(2300, false);
    // a release-based event: recorded at the next push even without OnIdle
    k.OnEvent(2, KeyFire::kRelease, 3000, 3150, PanelState::kIdle);
    k.OnPush(3190, false);
    k.OnIdle(3555);
    CHECK(k.count() == 4);
    CHECK(k.max_total() == 300 && k.worst(0).total() == 300 && k.worst(0).cause == PanelState::kContent);
    CHECK(k.num_worst() == 4 && k.worst(3).total() == 66);
    CHECK(k.Pct(50) == 100 && k.Pct(100) == 300);
    int lines = 0;
    bool saw_hist = false, saw_src = false;
    k.OnKeySource(0x03, 0x02, 0x08, true);  // t-0589: BACK real, DOWN injected, a glitch on UP, a failed read
    k.OnInjectorStoppedByKey();
    k.Print([&](const char* l) {
        lines++;
        if (strstr(l, "hist") && strstr(l, " 50-100:1 100-150:1 150-200:1 200-300:0 300-400:1")) saw_hist = true;
        if (strstr(l, "key presses real 1 injected 1; glitches rejected 1; key reads failed 1; injector stopped by a "
                      "real key 1"))
            saw_src = true;
        if (g_verbose) printf("  %s\n", l);
    });
    CHECK(saw_hist && saw_src && lines == 5 + 1 + 4 + 1);  // + one "by transition" line (t-0572), the source line (t-0589)
    // more than kMaxOpen events before a push: the oldest are dropped (counted), the newest kept
    KeyLatency c;
    for (int i = 0; i < 6; i++) c.OnEvent(3, KeyFire::kPressEdge, 100 * i, 100 * i + 30, PanelState::kFull);
    c.OnPush(900, false);
    c.OnIdle(1300);
    CHECK(c.count() == 4 && c.worst(0).contact == 200 && c.worst(3).contact == 500);
    c.Reset();
    CHECK(c.count() == 0);
}

// ---- 3. loop simulator ---------------------------------------------------------------------------------------------
struct Rng {
    uint32_t s;
    explicit Rng(uint32_t seed) : s(seed) {}
    uint32_t Next() { s = s * 1664525u + 1013904223u; return s >> 8; }
    uint32_t Uni(uint32_t a, uint32_t b) { return a + Next() % (b - a + 1); }
};

struct Press { uint32_t t; int bit; uint32_t hold; bool first_of_burst; };

// Human-like key stream: bursts of 1-5 presses 250-900 ms apart, 2-8 s between bursts; Up/Down 75 %, OK / Back
// (long-press meaning on a home screen: release-based) 25 %, holds 70-200 ms.
static std::vector<Press> Human(uint32_t seed, uint32_t t_end) {
    Rng r(seed);
    std::vector<Press> v;
    uint32_t t = 3000;
    while (t < t_end) {
        const int n = (int)r.Uni(1, 5);
        for (int i = 0; i < n && t < t_end; i++) {
            const uint32_t pick = r.Uni(0, 99);
            const int bit = pick < 38 ? 3 : pick < 75 ? 1 : pick < 88 ? 2 : 0;
            v.push_back({t, bit, r.Uni(70, 200), i == 0});
            t += r.Uni(250, 900);
        }
        t += r.Uni(2000, 8000);
    }
    return v;
}

struct Config {
    const char* name;
    bool press_edge;
    uint32_t quiet, settle_delay, clean_idle;
    bool abort;
    bool abort_key = false;
};
struct SimResult {
    std::vector<uint32_t> all, first, within;
    std::vector<uint32_t> no_clean;  // presses that did not land in a clean / full
    uint32_t in_clean = 0;           // presses that did
    uint32_t aborts = 0, content_pushes = 0, settles = 0, cleans = 0, fulls = 0, presses = 0, actions = 0;
    double busy_frac = 0;
};
static uint32_t Pct(std::vector<uint32_t> v, int p) {
    if (v.empty()) return 0;
    std::sort(v.begin(), v.end());
    size_t i = (size_t)((p * v.size() + 99) / 100);
    return v[i ? i - 1 : 0];
}

// content_ms: how often the drawn content changes (1000 = a live traffic screen, every cap period).
static SimResult Simulate(const Config& c, uint32_t content_ms, uint32_t seed, uint32_t t_end = 1200000) {
    static constexpr uint32_t kPartial = 365, kOtpFull = 1758, kDraw = 29, kPush = 6, kAbortReinit = 15;
    const std::vector<Press> presses = Human(seed, t_end - 5000);
    Rng r(seed ^ 0x5bd1e995u);
    ButtonDebouncer keys;
    RefreshPolicy pol;
    pol.set_quiet_ms(c.quiet);
    pol.set_settle_delay_ms(c.settle_delay);
    pol.set_clean_idle_ms(c.clean_idle);
    KeyLatency lat;
    SimResult res;
    struct SinkCtx { const std::vector<Press>* p; SimResult* r; } sc{&presses, &res};
    lat.set_sink(
        [](void* v, const KeyLatency::Rec& x) {
            SinkCtx& s = *(SinkCtx*)v;
            bool first = false;
            for (const Press& p : *s.p)
                if (p.t <= x.contact && x.contact < p.t + p.hold) { first = p.first_of_burst; break; }
            s.r->all.push_back(x.total());
            if (x.cause == PanelState::kClean || x.cause == PanelState::kFull) s.r->in_clean++;
            else s.r->no_clean.push_back(x.total());
            (first ? s.r->first : s.r->within).push_back(x.total());
        },
        &sc);
    // panel
    uint32_t busy_until = 0, busy_total = 0;
    enum Running { kNoneR, kContentR, kSettleR, kKeyR, kCleanR, kFullR } running = kNoneR;
    bool followup = false, key_outstanding = false;
    RefreshKind ahead = RefreshKind::kNone;
    int fulls_done = 0, ui_state = 0;
    bool first_frame = true;
    size_t pi = 0;
    std::vector<uint32_t> first_flags;  // contact time -> first-of-burst
    auto start = [&](uint32_t t, uint32_t dur, Running what) {
        busy_until = t + dur;
        busy_total += dur;
        running = what;
    };
    auto push_kind = [&](uint32_t t, RefreshKind k, bool key) {
        if (k == RefreshKind::kNone) return;
        if (key) { lat.OnPush(t, false); key_outstanding = true; }
        if (k == RefreshKind::kFull) {
            if (first_frame) { start(t, kOtpFull, kFullR); first_frame = false; return; }
            // FULL,INV,4: inverse clean (two halves) three times, the OTP full every 4th
            if (++fulls_done % 4 == 0) { start(t, kOtpFull, kFullR); res.fulls++; }
            else { start(t, kPartial, kCleanR); followup = true; res.cleans++; }
        } else if (k == RefreshKind::kSettle) {
            start(t, kPartial, kSettleR);
            res.settles++;
        } else {
            start(t, kPartial, key ? kKeyR : kContentR);
            if (!key) res.content_pushes++;
        }
    };
    auto frame_hash = [&](uint32_t t) { return (uint32_t)(t / content_ms) * 7919u + (uint32_t)ui_state * 104729u; };
    uint32_t t = 0;
    while (t < t_end) {
        // raw keys from the press list
        uint8_t raw = 0xFF;
        while (pi < presses.size() && presses[pi].t + presses[pi].hold < t) pi++;
        for (size_t j = pi; j < presses.size() && presses[j].t <= t; j++)
            if (t < presses[j].t + presses[j].hold) raw &= (uint8_t)~(1u << presses[j].bit);
        keys.Update(raw, t);
        bool event = false;
        const PanelState panel = t >= busy_until ? PanelState::kIdle
                                 : running == kKeyR ? PanelState::kKey
                                 : running == kContentR ? PanelState::kContent
                                 : running == kSettleR ? PanelState::kSettle
                                 : running == kCleanR ? PanelState::kClean : PanelState::kFull;
        for (int b = 0; b < 4; b++) {
            const uint8_t m = (uint8_t)(1u << b);
            const bool has_long = b == 0 || b == 2;  // Back / OK on a home screen
            KeyFire f;
            bool fire = false;
            if ((keys.press_events() & m) && c.press_edge && !has_long) { keys.Consume(m); fire = true; f = KeyFire::kPressEdge; }
            if (keys.short_events() & m) { fire = true; f = KeyFire::kRelease; }
            if (fire) {
                event = true;
                res.actions++;
                ui_state++;
                lat.OnEvent(b, f, keys.contact_ms(b), t, panel);
            }
        }
        if (event) pol.NoteInput();
        pol.NoteKeys(keys.raw_down(), event, t);
        uint32_t pass = 3 + r.Uni(0, 2);  // loop pass without drawing (board 2 poll gap ~4.2 ms)
        // e-paper, as WingletApp::Update()
        const bool busy = t < busy_until;
        if (!busy && key_outstanding) { lat.OnIdle(t); key_outstanding = false; }
        if (!busy && followup) {
            followup = false;
            start(t + 1, kPartial, kCleanR);
        } else if (!busy) {
            if (ahead != RefreshKind::kNone) {
                push_kind(t + 1, ahead, true);
                ahead = RefreshKind::kNone;
                pass += kPush;
            } else if (!pol.WantsFrame(0, t)) {
                if (pol.TakeSettlePass(c.settle_delay || c.quiet ? t : RefreshPolicy::kNoTime))
                    push_kind(t + 1, RefreshKind::kSettle, false), pass += kPush;
            } else {
                const bool input = pol.input_pending();
                if (input) lat.OnDraw(t);
                const RefreshKind k = pol.Decide(frame_hash(t), 0, t + kDraw);
                push_kind(t + kDraw + 1, k, input);
                pass += kDraw + (k != RefreshKind::kNone ? kPush : 0);
            }
        } else {
            bool drew = false;
            if (pol.input_pending()) {
                lat.OnDraw(t);
                const RefreshKind k = pol.Decide(frame_hash(t), 0, t + kDraw);
                if (ahead != RefreshKind::kFull && (k == RefreshKind::kFull || k == RefreshKind::kPartial)) ahead = k;
                pass += kDraw;
                drew = true;
            }
            if (c.abort && ahead == RefreshKind::kPartial && (running != kKeyR || c.abort_key) && running != kFullR) {
                // stop the running update, re-init, push the key frame (FullR: not aborted, ABORTFULL OFF)
                const uint32_t tp = t + (drew ? kDraw : 0) + kAbortReinit;
                busy_total -= busy_until > tp ? busy_until - tp : 0;
                followup = false;
                res.aborts++;
                pol.NoteAbort();
                lat.OnPush(tp, true);
                key_outstanding = true;
                start(tp, kPartial, kKeyR);
                ahead = RefreshKind::kNone;
                pass += kAbortReinit + kPush;
            }
        }
        t += pass;
    }
    res.busy_frac = (double)busy_total / t_end;
    res.presses = (uint32_t)presses.size();
    if (g_verbose) {
        printf("    [%s, content %u ms] cleans %u, OTP fulls %u, settles %u, content partials %u\n", c.name, content_ms,
               res.cleans, res.fulls, res.settles, res.content_pushes);
        lat.Print([](const char* l) {
            if (strstr(l, "by cause") || strstr(l, "by fire") || strstr(l, "worst 1") || strstr(l, "worst 2"))
                printf("      %s\n", l);
        });
    }
    return res;
}

static void Report(const char* label, const SimResult& r) {
    printf("  %-26s n=%4zu all p50/p90/p99/max %4u/%4u/%4u/%4u | first-of-burst p50/p99/max %4u/%4u/%4u | "
           "within-burst p50/p99/max %4u/%4u/%4u | max w/o clean %4u, in clean/full %u | busy %2.0f%% aborts %u\n",
           label, r.all.size(), Pct(r.all, 50), Pct(r.all, 90), Pct(r.all, 99), Pct(r.all, 100), Pct(r.first, 50),
           Pct(r.first, 99), Pct(r.first, 100), Pct(r.within, 50), Pct(r.within, 99), Pct(r.within, 100),
           Pct(r.no_clean, 100), r.in_clean, 100 * r.busy_frac, r.aborts);
}

static void TestSimulation() {
    const Config before{"before (t-0550 loop)", false, 0, 0, 0, false};
    const Config edge{"press edge only", true, 0, 0, 0, false};
    const Config after{"after (t-0560 defaults)", true, 1500, 1200, 30000, false};
    const Config abort_{"after + ABORT", true, 1500, 1200, 30000, true};
    const Config abortk{"after + ABORT + ABORTKEY", true, 1500, 1200, 30000, true, true};
    for (uint32_t content : {1000u, 3000u}) {
        printf("simulated contact -> push (ms), content changes every %u ms, 20 min of human key bursts:\n", content);
        SimResult rb = Simulate(before, content, 7), re = Simulate(edge, content, 7), ra = Simulate(after, content, 7),
                  rx = Simulate(abort_, content, 7), rk = Simulate(abortk, content, 7);
        Report(before.name, rb);
        Report(edge.name, re);
        Report(after.name, ra);
        Report(abort_.name, rx);
        Report(abortk.name, rk);
        // every press acts exactly once (no double action from press edge + release)
        CHECK(rb.actions == rb.presses && ra.actions == ra.presses && rx.actions == rx.presses);
        const uint32_t idle_path = 25 + 12 + 29 + 6 + 10;  // debounce + loop phase + draw + push + margin
        // after: the median is the idle path; outside a clean / full only one partial (content or the previous key
        // frame) is ever in the way: no settle behind a key; a clean / full runs only in a key pause (<= 1 % of presses)
        CHECK(Pct(ra.all, 50) <= idle_path);
        CHECK(Pct(ra.no_clean, 100) <= 230 + idle_path + 120);
        CHECK(ra.in_clean * 100 <= ra.all.size());
        CHECK(Pct(rb.all, 50) > 2 * Pct(ra.all, 50) && Pct(rb.all, 99) > Pct(ra.all, 99));
        CHECK(Pct(rb.no_clean, 100) > Pct(ra.no_clean, 100) + 100);
        CHECK(ra.busy_frac < rb.busy_frac);
        // abort (not of a full): first presses never wait for a partial; with ABORTKEY no press does
        CHECK(Pct(rx.no_clean, 100) < Pct(ra.no_clean, 100));
        CHECK(Pct(rk.no_clean, 100) <= 230 + idle_path + 20 && rk.aborts > rx.aborts);
    }
}

int main(int argc, char** argv) {
    g_verbose = argc > 1 && !strcmp(argv[1], "-v");
    TestTransitionsAndLive();
    TestDebouncerAdditions();
    TestPolicyKnobs();
    TestInstrument();
    TestSimulation();
    printf(g_fail ? "%d FAILED\n" : "all key_latency tests passed\n", g_fail);
    return g_fail ? 1 : 0;
}
