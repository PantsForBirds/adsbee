// Host unit test for ui_input.hh (ButtonDebouncer, RefreshPolicy) and their effect on
// ScreenManager navigation. Not part of the ESP-IDF build (tools/ is not a source dir).
//   g++ -std=c++17 -I.. test_ui_input.cpp -o /tmp/test_ui_input && /tmp/test_ui_input
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>

#include "ui_input.hh"

using namespace winglet_ui;

static int g_fail = 0;
#define CHECK(cond)                                                     \
    do {                                                                \
        if (!(cond)) {                                                  \
            printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);      \
            g_fail++;                                                   \
        }                                                               \
    } while (0)

// Feed a raw key trace sampled every `dt` ms; return the debounced press edges
// (1->0 transitions on any bit) and long-press events seen, as in ScreenManager.
struct Run {
    int presses[4] = {};
    int longs[4] = {};
};
static Run Feed(ButtonDebouncer& d, const std::vector<uint8_t>& raw, uint32_t dt, uint32_t t0 = 0) {
    Run r;
    uint8_t prev = d.stable();
    uint32_t t = t0;
    for (uint8_t b : raw) {
        uint8_t s = d.Update(b, t);
        uint8_t pressed = (uint8_t)(prev & ~s);
        for (int k = 0; k < 4; k++) {
            if (pressed & (1 << k)) r.presses[k]++;
            if (d.long_press_events() & (1 << k)) r.longs[k]++;
        }
        prev = s;
        t += dt;
    }
    return r;
}
static std::vector<uint8_t> Hold(uint8_t bits, int n) { return std::vector<uint8_t>(n, bits); }
static std::vector<uint8_t> Cat(std::vector<std::vector<uint8_t>> parts) {
    std::vector<uint8_t> v;
    for (auto& p : parts) v.insert(v.end(), p.begin(), p.end());
    return v;
}

static void TestDebounce() {
    const uint8_t kNone = 0xFF, kBack = 0xFE, kOk = 0xFB;
    {  // single-sample glitch on bit 0 (Rev A flash-CS): ignored at 10 ms and 33 ms loop periods
        for (uint32_t dt : {10u, 33u}) {
            ButtonDebouncer d;
            Run r = Feed(d, Cat({Hold(kNone, 5), Hold(kBack, 1), Hold(kNone, 5)}), dt);
            CHECK(r.presses[0] == 0);
        }
    }
    {  // 20 ms glitch at 10 ms sampling (2 samples) is still below 25 ms: ignored
        ButtonDebouncer d;
        Run r = Feed(d, Cat({Hold(kNone, 5), Hold(kBack, 2), Hold(kNone, 5)}), 10);
        CHECK(r.presses[0] == 0);
    }
    {  // a real 100 ms press -> exactly one press, accepted within ~30 ms, no long press
        ButtonDebouncer d;
        Run r = Feed(d, Cat({Hold(kNone, 3), Hold(kOk, 10), Hold(kNone, 10)}), 10);
        CHECK(r.presses[2] == 1);
        CHECK(r.longs[2] == 0);
        ButtonDebouncer d2;
        Feed(d2, Hold(kNone, 3), 10);
        d2.Update(kOk, 30);
        CHECK(d2.stable() == kNone);  // first sample: not yet
        d2.Update(kOk, 40);
        CHECK(d2.stable() == kNone);  // 10 ms
        d2.Update(kOk, 55);
        CHECK(d2.stable() == kOk);    // 25 ms: accepted
    }
    {  // contact bounce on press and release -> one press
        ButtonDebouncer d;
        Run r = Feed(d, Cat({Hold(kNone, 3), {kOk, kNone, kOk, kNone}, Hold(kOk, 10), {kNone, kOk}, Hold(kNone, 10)}),
                     5);
        CHECK(r.presses[2] == 1);
    }
    {  // long press: held 1.5 s -> one press edge (unchanged short-press behaviour) + one long event
        ButtonDebouncer d;
        Run r = Feed(d, Cat({Hold(kNone, 3), Hold(kOk, 150), Hold(kNone, 10)}), 10);
        CHECK(r.presses[2] == 1);
        CHECK(r.longs[2] == 1);
    }
    {  // two separate long presses -> two events; a 700 ms hold -> none
        ButtonDebouncer d;
        Run r = Feed(d, Cat({Hold(kOk, 100), Hold(kNone, 10), Hold(kOk, 100), Hold(kNone, 10), Hold(kOk, 70),
                             Hold(kNone, 10)}),
                     10, 1000);
        CHECK(r.presses[2] == 3);
        CHECK(r.longs[2] == 2);
    }
    {  // keys are independent: Back glitch during an OK hold does not disturb OK
        ButtonDebouncer d;
        Run r = Feed(d, Cat({Hold(kNone, 2), Hold(kOk, 5), Hold(kOk & kBack, 1), Hold(kOk, 5), Hold(kNone, 5)}), 10);
        CHECK(r.presses[2] == 1);
        CHECK(r.presses[0] == 0);
    }
    {  // timer wrap (uint32 ms) does not break debounce or long press
        ButtonDebouncer d;
        Run r = Feed(d, Cat({Hold(kNone, 2), Hold(kOk, 100), Hold(kNone, 5)}), 10, 0xFFFFFFFFu - 200u);
        CHECK(r.presses[2] == 1);
        CHECK(r.longs[2] == 1);
    }
}

// Key presses: press_events() fires once per debounced press, never for glitches,
// releases or long-press holds.
static void TestPressEvents() {
    const uint8_t kNone = 0xFF, kOk = 0xFB, kUp = 0xF7;
    ButtonDebouncer d;
    int events = 0, up_events = 0;
    uint32_t t = 0;
    auto feed = [&](uint8_t b, int n) {
        for (int i = 0; i < n; i++, t += 10) {
            d.Update(b, t);
            events += d.press_events() != 0;
            up_events += (d.press_events() & (1 << 3)) != 0;
        }
    };
    feed(kNone, 3);
    feed(kOk, 1);
    feed(kNone, 3);  // glitch: no event
    CHECK(events == 0);
    feed(kOk, 150);  // long hold: exactly one press event
    feed(kNone, 5);
    CHECK(events == 1);
    feed(kUp, 5);
    feed(kNone, 5);
    CHECK(events == 2);
    CHECK(up_events == 1);
}

// Key-driven redraws bypass the 1 Hz cap and the dirty check; data-driven ones do not.
// The t-0465..t-0532 refresh policy (AT+WINGLET_TEST=EPD,STYLE,NEW): full on every screen change, 6 settle passes
// after every pushed frame including a full. The settle-pass mechanism tests below run on it; the t-0543 defaults
// have their own tests (TestFixDefaults).
static constexpr int kLegacySettle = 6;
static RefreshPolicy Legacy() {
    RefreshPolicy p;
    p.set_settle_passes(kLegacySettle);
    p.set_full_on_screen_change(true);
    p.set_settle_after_full(true);
    return p;
}

static void TestInputRefresh() {
    using K = RefreshKind;
    {  // a press right after a refresh is pushed at once (well inside the cap)
        RefreshPolicy p;
        p.Decide(1, 0, 0);
        CHECK(p.Decide(2, 0, 1000) == K::kPartial);
        CHECK(!p.WantsFrame(0, 1050));
        p.NoteInput();
        CHECK(p.WantsFrame(0, 1050));
        CHECK(p.Decide(3, 0, 1050) == K::kPartial);
        // ...and a second press 80 ms later too (menu stepping)
        p.NoteInput();
        CHECK(p.Decide(4, 0, 1130) == K::kPartial);
        // the input is consumed: a data change 50 ms later is capped again
        CHECK(!p.WantsFrame(0, 1180));
        CHECK(p.Decide(5, 0, 1180) == K::kNone);
        CHECK(p.Decide(5, 0, 2130) == K::kPartial);
    }
    {  // a press whose frame happens to be identical is still pushed (no dirty check)
        RefreshPolicy p;
        p.Decide(7, 0, 0);
        p.NoteInput();
        CHECK(p.Decide(7, 0, 100) == K::kPartial);
    }
    {  // a press that changes screen is pushed at once as a partial (t-0543; the original loop did the same)
        RefreshPolicy p;
        p.Decide(1, 0, 0);
        p.NoteInput();
        CHECK(p.WantsFrame(1, 10));
        CHECK(p.Decide(2, 1, 10) == K::kPartial);
        CHECK(p.Decide(3, 1, 20) == K::kNone);  // input consumed
    }
    {  // ...and as a full refresh with the t-0532 policy (STYLE NEW)
        RefreshPolicy p = Legacy();
        p.Decide(1, 0, 0);
        p.NoteInput();
        CHECK(p.WantsFrame(1, 10));
        CHECK(p.Decide(2, 1, 10) == K::kFull);
        CHECK(p.Decide(3, 1, 20) == K::kNone);  // input consumed by the full refresh
    }
    {  // input pending while the panel is busy: still wanted on a later loop, not lost
        RefreshPolicy p;
        p.Decide(1, 0, 0);
        p.NoteInput();
        CHECK(p.WantsFrame(0, 30));
        CHECK(p.WantsFrame(0, 300));  // caller skipped drawing (busy) until now
        CHECK(p.Decide(2, 0, 300) == K::kPartial);
    }
    {  // input partials count toward the periodic full; the full comes on the next data frame
        RefreshPolicy p;
        p.Decide(0, 0, 0);
        for (int i = 1; i <= RefreshPolicy::kPartialsPerFull; i++) {
            p.NoteInput();
            CHECK(p.Decide(i, 0, i * 50) == K::kPartial);
        }
        p.NoteInput();
        CHECK(p.Decide(99, 0, 2000) == K::kPartial);  // never a slow full on a key press
        for (int i = 0; i < RefreshPolicy::kSettlePasses; i++)  // frozen data: the owed full waits for settling
            CHECK(p.Decide(99, 0, 3000 + i) == K::kSettle);
        CHECK(p.Decide(99, 0, 4000) == K::kFull);  // then the ghost-clearing full once
        CHECK(p.Decide(99, 0, 4001) == K::kNone);  // no settle passes after a full (it ends at full contrast)
        CHECK(p.Decide(99, 0, 5000) == K::kNone);
    }
}

static void TestRefresh() {
    using K = RefreshKind;
    {  // first frame full; identical frames: nothing more (no settle after a full), frozen data stays quiet
        RefreshPolicy p;
        CHECK(p.Decide(1, 0, 0) == K::kFull);
        int n = 0;
        for (uint32_t t = 10; t < 40000; t += 33) n += p.Decide(1, 0, t) != K::kNone;
        CHECK(n == 0);
    }
    {  // a partial, then identical frames: kSettlePasses settle passes (kSettle), then never again
        RefreshPolicy p;
        CHECK(p.Decide(1, 0, 0) == K::kFull);
        CHECK(p.Decide(2, 0, 1000) == K::kPartial);
        int n = 0;
        for (uint32_t t = 1010; t < 40000; t += 33) {
            const K k = p.Decide(2, 0, t);
            CHECK(k == K::kNone || k == K::kSettle);
            n += k != K::kNone;
        }
        CHECK(n == RefreshPolicy::kSettlePasses);
    }
    {  // t-0532 policy: kLegacySettle settle passes after the first full too
        RefreshPolicy p = Legacy();
        CHECK(p.Decide(1, 0, 0) == K::kFull);
        int n = 0;
        for (uint32_t t = 10; t < 40000; t += 33) n += p.Decide(1, 0, t) != K::kNone;
        CHECK(n == kLegacySettle);
    }
    {  // changing every loop (30 Hz) -> partials at <= 1 Hz
        RefreshPolicy p;
        p.Decide(0, 1, 0);
        int partials = 0, fulls = 0;
        uint32_t h = 1;
        for (uint32_t t = 33; t <= 20000; t += 33) {
            K k = p.Decide(h++, 1, t);
            partials += k == K::kPartial;
            fulls += k == K::kFull;
        }
        CHECK(partials + fulls <= 20);
        CHECK(partials + fulls >= 19);
    }
    {  // full refresh after every kPartialsPerFull partials
        RefreshPolicy p;
        p.Decide(0, 1, 0);
        std::vector<K> seq;
        for (int i = 1; i <= 3 * (RefreshPolicy::kPartialsPerFull + 1); i++) seq.push_back(p.Decide(i, 1, i * 1000));
        int run = 0, max_run = 0, fulls = 0;
        for (K k : seq) {
            if (k == K::kPartial) { run++; if (run > max_run) max_run = run; }
            if (k == K::kFull) { CHECK(run == RefreshPolicy::kPartialsPerFull); run = 0; fulls++; }
            CHECK(k != K::kNone);
        }
        CHECK(max_run == RefreshPolicy::kPartialsPerFull);
        CHECK(fulls == 3);
    }
    {  // screen change -> pushed immediately as a partial, even inside the rate cap and with the same hash
        RefreshPolicy p;
        p.Decide(5, 0, 0);
        CHECK(p.Decide(6, 0, 1000) == K::kPartial);
        CHECK(p.WantsFrame(1, 1100));
        CHECK(p.Decide(6, 1, 1100) == K::kPartial);
        CHECK(!p.WantsFrame(1, 1200));
        CHECK(p.WantsFrame(1, 2100));
    }
    {  // t-0532 policy: screen change -> full immediately
        RefreshPolicy p = Legacy();
        p.Decide(5, 0, 0);
        CHECK(p.Decide(6, 0, 1000) == K::kPartial);
        CHECK(p.WantsFrame(1, 1100));
        CHECK(p.Decide(6, 1, 1100) == K::kFull);
        CHECK(!p.WantsFrame(1, 1200));
        CHECK(p.WantsFrame(1, 2100));
    }
    {  // a change inside the cap is deferred, not lost
        RefreshPolicy p;
        p.Decide(1, 0, 0);
        CHECK(p.Decide(2, 0, 500) == K::kNone);
        CHECK(p.Decide(2, 0, 1000) == K::kPartial);
    }
    {  // hash: identical buffers equal, a single bit flip differs
        uint8_t a[5808] = {}, b[5808] = {};
        CHECK(RefreshPolicy::HashFrame(a, sizeof a) == RefreshPolicy::HashFrame(b, sizeof b));
        b[4000] ^= 0x10;
        CHECK(RefreshPolicy::HashFrame(a, sizeof a) != RefreshPolicy::HashFrame(b, sizeof b));
    }
}

// t-0473 key grammar: short fires on release (only if the long press did not fire); long fires once
static void TestShortLong() {
    const uint8_t kNone = 0xFF, kOk = 0xFB;  // OK = bit 2
    {  // tap: one short on release, no long
        ButtonDebouncer d;
        int shorts = 0, longs = 0, presses = 0;
        uint32_t t = 0;
        for (uint8_t b : Cat({Hold(kNone, 3), Hold(kOk, 20), Hold(kNone, 10)})) {
            d.Update(b, t);
            t += 10;
            if (d.press_events() & 4) presses++;
            if (d.short_events() & 4) shorts++;
            if (d.long_press_events() & 4) longs++;
        }
        CHECK(presses == 1 && shorts == 1 && longs == 0);
    }
    {  // hold 1.2 s: one long at 800 ms, no short on release
        ButtonDebouncer d;
        int shorts = 0, longs = 0;
        uint32_t t = 0, long_at = 0;
        for (uint8_t b : Cat({Hold(kNone, 3), Hold(kOk, 120), Hold(kNone, 10)})) {
            d.Update(b, t);
            if (d.short_events() & 4) shorts++;
            if (d.long_press_events() & 4) { longs++; long_at = t; }
            t += 10;
        }
        CHECK(shorts == 0 && longs == 1);
        CHECK(long_at >= 30 + 25 + ButtonDebouncer::kLongPressMs - 10 && long_at <= 30 + 25 + ButtonDebouncer::kLongPressMs + 20);
    }
}

// t-0473 refresh: a Warning pushes at once; no periodic full refresh while it is up
static void TestWarningRefresh() {
    RefreshPolicy p;
    uint32_t t = 0;
    CHECK(p.Decide(1, 0, t) == RefreshKind::kFull);
    t += 200;
    p.NoteUrgent();
    CHECK(p.WantsFrame(0, t));
    CHECK(p.Decide(2, 0, t, true) == RefreshKind::kPartial);  // inside the 1 s cap: pushed anyway
    for (int i = 0; i < 40; i++) {  // many data partials with the Warning up: never a full one
        t += 1000;
        CHECK(p.Decide(3 + i, 0, t, true) == RefreshKind::kPartial);
    }
    t += 1000;
    CHECK(p.Decide(100, 0, t, false) == RefreshKind::kFull);  // cleared: the owed full refresh comes
    t += 300;
    CHECK(p.Decide(101, 1, t, true) == RefreshKind::kPartial);  // a screen change is a partial (t-0543)
    RefreshPolicy q = Legacy();
    q.Decide(1, 0, 0);
    CHECK(q.Decide(2, 1, 300, true) == RefreshKind::kFull);  // t-0532 policy: a screen change is still a full refresh
}

// t-0528 settle passes. Model of the WingletApp::Update() EPD block: every loop (10 ms) the panel is
// either busy (kPassMs after a push) or idle; when idle, WantsFrame() -> draw (content(t)) + Decide(),
// else TakeSettlePass() -> re-push the canvas. Records every push with the frame it carried.
struct Push {
    uint32_t t;
    RefreshKind kind;
    uint32_t frame;  // content on the panel after the push
    bool settle;     // pushed by TakeSettlePass() (no redraw)
};
template <typename Content, typename Keys>
static std::vector<Push> RunLoop(RefreshPolicy& p, uint32_t t_end, Content content, Keys key_at, int screen = 0,
                                 uint32_t pass_ms = 300) {
    std::vector<Push> out;
    uint32_t busy_until = 0, canvas = 0;
    for (uint32_t t = 0; t < t_end; t += 10) {
        if (key_at(t)) p.NoteInput();
        if (t < busy_until) continue;
        if (!p.WantsFrame(screen, t)) {
            if (p.TakeSettlePass()) {
                out.push_back({t, RefreshKind::kPartial, canvas, true});
                busy_until = t + pass_ms;
            }
        } else {
            canvas = content(t);
            RefreshKind k = p.Decide(canvas, screen, t);
            if (k != RefreshKind::kNone) {  // Decide()'s settle pass (kSettle) is recorded as a settle partial
                const bool same = k == RefreshKind::kSettle;
                if (same) k = RefreshKind::kPartial;
                out.push_back({t, k, canvas, same});
                busy_until = t + (k == RefreshKind::kFull ? 2000 : pass_ms);
            }
        }
    }
    return out;
}

static void TestSettle() {
    using K = RefreshKind;
    const int S = kLegacySettle;  // the settle-pass mechanism, on the t-0532 policy (see Legacy())
    auto no_keys = [](uint32_t) { return false; };
    {  // static screen: full, then exactly S back-to-back settle partials of the same frame, then quiet
        RefreshPolicy p = Legacy();
        auto v = RunLoop(p, 60000, [](uint32_t) { return 7u; }, no_keys);
        CHECK((int)v.size() == 1 + S);
        CHECK(v[0].kind == K::kFull);
        for (int i = 1; i < (int)v.size(); i++) {
            CHECK(v[i].kind == K::kPartial && v[i].frame == 7u);
            CHECK(v[i].t - v[i - 1].t <= (i == 1 ? 2000u : 300u) + 10u);  // back to back, as fast as the panel allows
        }
        CHECK(p.settle_passes_left() == 0);
    }
    {  // one data change after quiet: one content partial + S settle passes, then quiet again
        RefreshPolicy p = Legacy();
        auto v = RunLoop(p, 60000, [](uint32_t t) { return t < 20000 ? 1u : 2u; }, no_keys);
        int content = 0, settle = 0, after = 0;
        for (auto& e : v) {
            if (e.t < 20000) continue;
            after++;
            if (e.settle) { settle++; CHECK(e.frame == 2u); } else { content++; CHECK(e.kind == K::kPartial); }
        }
        CHECK(content == 1 && settle == S && after == 1 + S);
        CHECK(v.back().t < 20000 + 1000 + (uint32_t)S * 310);
    }
    {  // a change during settling restarts the count (S passes after the LAST change)
        RefreshPolicy p = Legacy();
        auto v = RunLoop(p, 60000, [](uint32_t t) { return t < 10000 ? 1u : (t < 11000 ? 2u : 3u); }, no_keys);
        int i3 = -1;
        for (int i = 0; i < (int)v.size(); i++) if (!v[i].settle && v[i].frame == 3u) i3 = i;
        CHECK(i3 > 0);
        CHECK(v[i3 - 1].settle && v[i3 - 1].frame == 2u);  // frame 3 arrived mid-settle of frame 2
        CHECK((int)v.size() - 1 - i3 == S);               // then S full settle passes of frame 3
        for (int i = i3 + 1; i < (int)v.size(); i++) CHECK(v[i].settle && v[i].frame == 3u);
    }
    {  // content changing every 500 ms: panel refreshes continuously, new content at the ~1 Hz cap,
       // settle passes do not count toward kPartialsPerFull (full every kPartialsPerFull content changes)
        RefreshPolicy p = Legacy();
        auto v = RunLoop(p, 120000, [](uint32_t t) { return 100u + t / 500; }, no_keys);
        int fulls = 0, content = 0, settle = 0, run = 0;
        uint32_t max_gap = 0;
        for (int i = 1; i < (int)v.size(); i++) {
            uint32_t gap = v[i].t - v[i - 1].t;
            uint32_t busy = v[i - 1].kind == K::kFull ? 2000 : 300;
            if (gap - busy > max_gap) max_gap = gap - busy;
            if (v[i].settle) { settle++; continue; }
            if (v[i].kind == K::kFull) { CHECK(run == RefreshPolicy::kPartialsPerFull); run = 0; fulls++; }
            else { content++; run++; }
        }
        CHECK(max_gap <= 10);  // never idle: the next pass starts on the first loop after the panel frees up
        CHECK(settle > content);
        CHECK(fulls >= 3 && fulls <= 5);  // ~110 content frames at <= 1 Hz / 25
        for (int i = 1; i < (int)v.size(); i++)
            if (!v[i].settle && !v[i - 1].settle && v[i].kind != K::kFull) CHECK(v[i].t - v[i - 1].t >= 1000);
    }
    {  // key press mid-settle: pushed on the first idle loop (not after the remaining passes), restarts settling
        RefreshPolicy p = Legacy();
        uint32_t frame = 1;
        auto v = RunLoop(p, 30000, [&](uint32_t t) { return t >= 5000 ? 9u : frame; },
                         [](uint32_t t) { return t == 5000; });
        int ik = -1;
        for (int i = 0; i < (int)v.size(); i++) if (!v[i].settle && v[i].frame == 9u) { ik = i; break; }
        CHECK(ik > 0 && v[ik].kind == K::kPartial && v[ik].t <= 5000 + 300);
        CHECK((int)v.size() - 1 - ik == S);
    }
    {  // t-0531 tuning hook: the settle-pass count can be changed at run time (0..12)
        for (int n : {0, 2, 12}) {
            RefreshPolicy p = Legacy();
            p.set_settle_passes(n);
            auto v = RunLoop(p, 60000, [](uint32_t) { return 7u; }, no_keys);
            CHECK((int)v.size() == 1 + n);
        }
        RefreshPolicy p = Legacy();
        p.set_settle_passes(99);
        CHECK(p.settle_passes() == 12);
        p.set_settle_passes(-3);
        CHECK(p.settle_passes() == 0);
    }
    {  // Decide() directly: within the cap an unchanged frame gives the settle passes, a changed one waits
        RefreshPolicy p = Legacy();
        CHECK(p.Decide(1, 0, 0) == K::kFull);
        CHECK(p.Decide(2, 0, 300) == K::kNone);  // new content inside the cap: deferred...
        CHECK(!p.TakeSettlePass());               // ...and the canvas no longer holds frame 1: no re-push
        CHECK(p.Decide(1, 0, 400) == K::kSettle);  // canvas back to frame 1: settle pass
        CHECK(p.TakeSettlePass());
        CHECK(p.settle_passes_left() == S - 2);
        CHECK(p.Decide(2, 0, 1000) == K::kPartial);  // the deferred change, restarting the count
        CHECK(p.settle_passes_left() == S);
    }
    {  // an owed full refresh waits until settling ends; settle passes never trigger it
        RefreshPolicy p = Legacy();
        p.Decide(0, 0, 0);
        uint32_t t = 0;
        for (int i = 1; i <= RefreshPolicy::kPartialsPerFull; i++) CHECK(p.Decide(i, 0, t += 1000) == K::kPartial);
        for (int i = 0; i < S; i++) CHECK(p.Decide(RefreshPolicy::kPartialsPerFull, 0, t += 1000) == K::kSettle);
        CHECK(p.Decide(RefreshPolicy::kPartialsPerFull, 0, t += 1000) == K::kFull);
    }
    {  // ...but new content when the full is owed gets it at once (as before t-0528); never with a Warning up
        RefreshPolicy p = Legacy();
        p.Decide(0, 0, 0);
        uint32_t t = 0;
        for (int i = 1; i <= RefreshPolicy::kPartialsPerFull; i++) p.Decide(i, 0, t += 1000);
        CHECK(p.settle_passes_left() == S);
        CHECK(p.Decide(500, 0, t += 1000, true) == K::kPartial);
        CHECK(p.Decide(501, 0, t += 1000) == K::kFull);
    }
}

// t-0531 draw-ahead. Model of the WingletApp::Update() EPD block since t-0531: as RunLoop(), but while the panel is
// busy a pending key press (input_pending()) is drawn + Decide()d at once and kept (a full one stays full), then
// pushed on the first idle loop before anything else.
template <typename Content, typename Keys, typename Screen>
static std::vector<Push> RunLoopAhead(RefreshPolicy& p, uint32_t t_end, Content content, Keys key_at, Screen screen_at,
                                      uint32_t pass_ms = 300) {
    std::vector<Push> out;
    uint32_t busy_until = 0, canvas = 0;
    RefreshKind ahead = RefreshKind::kNone;
    const auto record = [&](uint32_t t, RefreshKind k, bool settle) {
        out.push_back({t, k, canvas, settle});
        busy_until = t + (k == RefreshKind::kFull ? 2000 : pass_ms);
    };
    for (uint32_t t = 0; t < t_end; t += 10) {
        if (key_at(t)) p.NoteInput();
        const int screen = screen_at(t);
        if (t >= busy_until) {
            if (ahead != RefreshKind::kNone) {
                record(t, ahead, false);
                ahead = RefreshKind::kNone;
            } else if (!p.WantsFrame(screen, t)) {
                if (p.TakeSettlePass()) record(t, RefreshKind::kPartial, true);
            } else {
                canvas = content(t);
                RefreshKind k = p.Decide(canvas, screen, t);
                if (k != RefreshKind::kNone) {
                    const bool same = k == RefreshKind::kSettle;
                    record(t, same ? RefreshKind::kPartial : k, same);
                }
            }
        } else if (p.input_pending()) {
            canvas = content(t);
            RefreshKind k = p.Decide(canvas, screen, t);
            if (ahead != RefreshKind::kFull && (k == RefreshKind::kFull || k == RefreshKind::kPartial)) ahead = k;
        }
    }
    return out;
}

static void TestDrawAhead() {
    using K = RefreshKind;
    const int S = kLegacySettle;
    auto no_keys = [](uint32_t) { return false; };
    auto screen0 = [](uint32_t) { return 0; };
    {  // no keys: exactly the same pushes as the t-0528 loop
        RefreshPolicy a = Legacy(), b = Legacy();
        auto content = [](uint32_t t) { return t < 10000 ? 1u : (t < 11000 ? 2u : 100u + t / 700); };
        auto va = RunLoop(a, 60000, content, no_keys);
        auto vb = RunLoopAhead(b, 60000, content, no_keys, screen0);
        CHECK(va.size() == vb.size());
        for (size_t i = 0; i < va.size() && i < vb.size(); i++)
            CHECK(va[i].t == vb[i].t && va[i].kind == vb[i].kind && va[i].frame == vb[i].frame && va[i].settle == vb[i].settle);
    }
    {  // key press mid-settle (first settle pass runs 2000-2300): drawn at the key, pushed on the first idle loop, then S settle passes of it
        RefreshPolicy p = Legacy();
        auto v = RunLoopAhead(p, 30000, [](uint32_t t) { return t >= 2150 ? 9u : 1u; },
                              [](uint32_t t) { return t == 2150; }, screen0);
        int ik = -1, before = -1;
        for (int i = 0; i < (int)v.size(); i++) {
            if (v[i].t <= 2150) before = i;
            if (ik < 0 && v[i].frame == 9u) ik = i;
        }
        CHECK(ik == before + 1);                                  // the very next push carries the key's frame
        CHECK(ik > 0 && v[ik].kind == K::kPartial && !v[ik].settle);
        CHECK(v[ik].t == v[ik - 1].t + 300);                      // the moment the panel frees up
        CHECK((int)v.size() - 1 - ik == S);
        for (int i = ik + 1; i < (int)v.size(); i++) CHECK(v[i].settle && v[i].frame == 9u);
    }
    {  // two presses during one busy period: one push, with the later frame
        RefreshPolicy p = Legacy();
        auto v = RunLoopAhead(p, 30000, [](uint32_t t) { return t >= 2200 ? 12u : (t >= 2150 ? 11u : 1u); },
                              [](uint32_t t) { return t == 2150 || t == 2200; }, screen0);
        int n11 = 0, n12 = 0;
        for (auto& e : v) { n11 += e.frame == 11u; n12 += e.frame == 12u; }
        CHECK(n11 == 0 && n12 == 1 + S);
    }
    {  // a key that changes screen while busy stays a full refresh even if a second key (same screen) follows
        RefreshPolicy p = Legacy();
        auto v = RunLoopAhead(p, 30000, [](uint32_t t) { return t >= 2200 ? 22u : (t >= 2150 ? 21u : 1u); },
                              [](uint32_t t) { return t == 2150 || t == 2200; },
                              [](uint32_t t) { return t >= 2150 ? 1 : 0; });
        int i22 = -1;
        for (int i = 0; i < (int)v.size(); i++) if (i22 < 0 && v[i].frame == 22u) i22 = i;
        CHECK(i22 > 0 && v[i22].kind == K::kFull);
        for (auto& e : v) CHECK(e.frame != 21u);
    }
}

// t-0543 defaults (STYLE FIX): screen changes are partials, kSettlePasses (1) settle pass after a partial and none
// after a full, a full every kPartialsPerFull content partials (none with set_partials_per_full(0)).
static void TestFixDefaults() {
    using K = RefreshKind;
    const int S = RefreshPolicy::kSettlePasses;
    CHECK(S == 1);
    CHECK(!RefreshPolicy::kFullOnScreenChange);
    auto no_keys = [](uint32_t) { return false; };
    {  // static screen: the first full only, then quiet (no visible re-pushes of an unchanged screen)
        RefreshPolicy p;
        auto v = RunLoop(p, 60000, [](uint32_t) { return 7u; }, no_keys);
        CHECK(v.size() == 1u && v[0].kind == K::kFull);
    }
    {  // one data change: one content partial + S settle passes (re-drives), then quiet
        RefreshPolicy p;
        auto v = RunLoop(p, 60000, [](uint32_t t) { return t < 20000 ? 1u : 2u; }, no_keys);
        CHECK((int)v.size() == 1 + 1 + S);
        CHECK(v[1].kind == K::kPartial && !v[1].settle && v[1].frame == 2u);
        for (int i = 2; i < (int)v.size(); i++) CHECK(v[i].settle && v[i].frame == 2u && v[i].t <= v[i - 1].t + 310);
    }
    {  // menu step (key + screen change): a partial on the first idle loop, then S settle passes, no full
        RefreshPolicy p;
        auto v = RunLoopAhead(p, 30000, [](uint32_t t) { return t >= 5000 ? 9u : 1u; },
                              [](uint32_t t) { return t == 5000; }, [](uint32_t t) { return t >= 5000 ? 3 : 0; });
        CHECK((int)v.size() == 1 + 1 + S);
        CHECK(v[1].kind == K::kPartial && v[1].frame == 9u && v[1].t == 5000);
        for (auto& e : v) if (&e != &v[0]) CHECK(e.kind != K::kFull);
    }
    {  // periodic ghost-clearing full every kPartialsPerFull content partials; settle passes between, none after it
        RefreshPolicy p;
        auto v = RunLoop(p, 200000, [](uint32_t t) { return 100u + t / 1000; }, no_keys);
        int run = 0, fulls = 0;
        for (size_t i = 1; i < v.size(); i++) {
            if (v[i].settle) { CHECK(v[i - 1].kind != K::kFull); continue; }
            if (v[i].kind == K::kFull) { CHECK(run == RefreshPolicy::kPartialsPerFull); run = 0; fulls++; }
            else run++;
        }
        CHECK(fulls >= 6);
    }
    {  // PERFULL 0 (the original loop had no fulls): never a full after the first frame
        RefreshPolicy p;
        p.set_partials_per_full(0);
        auto v = RunLoop(p, 200000, [](uint32_t t) { return 100u + t / 1000; }, no_keys);
        for (size_t i = 1; i < v.size(); i++) CHECK(v[i].kind != K::kFull);
    }
}

// ---- t-0572 / t-0577: live attitude page -------------------------------------------------------------------------
// Policy loop model: 5 ms passes; when the panel is idle: the newest sample (att(t)), LiveAttitude::Due, WantsFrame,
// draw (30 ms), Decide, push; partial / settle BUSY 365 ms, full 1758 ms (board 2).
struct LivePush { uint32_t t; RefreshKind kind; bool settle, live; uint32_t sample_t; };
struct LiveSim {
    RefreshPolicy p;
    LiveAttitude la;
    bool live = true;
    std::vector<LivePush> v;
    uint32_t busy_until = 0;
    void Run(uint32_t t0, uint32_t t1, double (*att)(uint32_t), int screen = 11) {
        for (uint32_t t = t0; t < t1; t += 5) {
            if (t < busy_until) continue;
            p.set_live(live ? 11 : -1);
            const double a = att(t);
            p.set_live_due(la.Due(a, 0, true, t));
            if (!p.WantsFrame(screen, t)) {
                if (p.TakeSettlePass(t)) { v.push_back({t, RefreshKind::kSettle, true, false, t}); busy_until = t + 365; }
                continue;
            }
            const uint32_t hash = 1000u + (uint32_t)(a * 10);  // the page shows 0.1 deg
            const uint32_t pt = t + 30;  // draw
            const RefreshKind k = p.Decide(hash, screen, pt);
            if (k == RefreshKind::kNone) continue;
            la.Drawn(a, 0, true);
            v.push_back({pt, k, k == RefreshKind::kSettle, p.last_was_live(), t});
            la.Pushed(pt);
            busy_until = pt + (k == RefreshKind::kFull ? 1758 : 365);
            t = pt;
        }
    }
};
static double Swing(uint32_t t) { return 20.0 * ((t / 7) % 1000) / 1000.0; }  // pitch sweeping ~2.9 deg/s .. fast
static double Steady(uint32_t) { return 3.0; }
static double Creep(uint32_t t) { return t * 0.0001; }  // 0.1 deg/s: below the threshold per frame
static void TestLiveAttitude() {
    using K = RefreshKind;
    {   // moving attitude: back-to-back partials, no settle passes, ~2.5 frames/s, sample age at push = draw time
        LiveSim s;
        s.p.set_live_partials_per_full(150);
        s.Run(0, 60000, Swing);
        int live = 0, settle = 0, fulls = 0;
        uint32_t pmax = 0;
        for (size_t i = 1; i < s.v.size(); i++) {
            live += s.v[i].live;
            settle += s.v[i].settle;
            fulls += s.v[i].kind == K::kFull;
            if (s.v[i].live && s.v[i - 1].live) pmax = std::max(pmax, s.v[i].t - s.v[i - 1].t);
            CHECK(s.v[i].t - s.v[i].sample_t <= 30);
        }
        CHECK(settle == 0);
        CHECK(live >= 140 && fulls == 0);  // 60 s at ~2.5 Hz: <150 live partials -> no full yet
        CHECK(pmax <= 405);                // period = BUSY 365 + draw 30 + one pass
        // every 150 live partials a ghost-clearing full, then the count starts again
        s.Run(60000, 130000, Swing);
        fulls = 0;
        int run = 0;
        for (size_t i = 1; i < s.v.size(); i++) {
            if (s.v[i].kind == K::kFull) { CHECK(run == 150); run = 0; fulls++; }
            else if (s.v[i].live) run++;
        }
        CHECK(fulls == 2);  // ~320 live partials in 130 s
    }
    {   // a still attitude: nothing after the first frame, even with FORCE off and the 1 s fallback (t-0577: the
        // fallback needs a quarter-threshold change); FORCE pushes identical frames at 1 Hz; FORCE + no threshold as
        // fast as the panel goes
        LiveSim s;
        s.Run(0, 20000, Steady);
        CHECK(s.v.size() == 1u);
        LiveSim f;
        f.p.set_live_force(true);
        f.la.steady_ms = 1000;
        f.la.threshold_cdeg = 0;
        f.Run(0, 20000, Steady);
        CHECK(f.v.size() >= 45u);
        LiveSim c;  // a slow creep (0.1 deg/s) shows through the 1 s fallback once it passes 0.05 deg
        c.Run(0, 20000, Creep);
        int n = 0;
        for (size_t i = 1; i < c.v.size(); i++) {
            n++;
            if (i >= 2) CHECK(c.v[i].t - c.v[i - 1].t >= 1000);
        }
        CHECK(n >= 9 && n <= 20);
    }
    {   // LIVE OFF (t-0560 page): at most ~1 Hz content partials plus their settle passes
        LiveSim s;
        s.live = false;
        s.Run(0, 30000, Swing);
        int content = 0, settle = 0;
        for (size_t i = 1; i < s.v.size(); i++) { content += !s.v[i].settle; settle += s.v[i].settle; CHECK(!s.v[i].live); }
        CHECK(content <= 30 && settle >= 1);
    }
    {   // a key frame on the live page: partial at once, no settle pass; leaving after many live partials owes the
        // periodic full (counted like any partial) when the keys are idle
        LiveSim s;
        s.p.set_live_partials_per_full(150);
        s.Run(0, 30000, Swing);
        s.p.NoteInput();
        CHECK(s.p.WantsFrame(11, 30100));
        CHECK(s.p.Decide(4242, 11, 30100) == K::kPartial && !s.p.last_was_live() && s.p.settle_passes_left() == 0);
        s.p.NoteInput();  // Back: another screen
        CHECK(s.p.Decide(77, 1, 31000) == K::kPartial && s.p.settle_passes_left() == RefreshPolicy::kSettlePasses);
        s.p.set_live(-1);
        CHECK(s.p.Decide(78, 1, 33000) == K::kFull);  // > kPartialsPerFull partials since the last full
    }
    {   // LiveAttitude (t-0577): the base is the DRAWN attitude, committed at the push; 0.2 deg on pitch or roll; the
        // 1 s fallback needs 0.05 deg; Moving() for steady_ms after a moved push
        LiveAttitude a;
        CHECK(a.threshold_cdeg == 20 && a.Due(0, 0, true, 0) && !a.Moving(0));
        a.Drawn(10, -5, true);
        CHECK(a.pending && a.Pushed(1000));  // first frame counts as moved
        CHECK(!a.pending && !a.Pushed(1001));  // nothing pending: no change
        CHECK(a.Moving(1999) && !a.Moving(2000));
        CHECK(!a.Due(10.19, -5.19, true, 1500) && a.Due(10.2, -5, true, 1500) && a.Due(10, -5.2, true, 1500));
        CHECK(a.Due(9.8, -5, true, 1500) && a.Due(10, -4.8, true, 1500));
        CHECK(!a.Due(10.04, -5.04, true, 1999) && !a.Due(10.04, -5.04, true, 2000) && a.Due(10.05, -5, true, 2000));
        CHECK(a.Due(10, -5.05, true, 2000) && a.Due(9.95, -5, true, 2000) && a.Due(10, -4.95, true, 2000));
        CHECK(!a.Due(30, 30, false, 1500) && !a.Due(30, 30, false, 5000));  // invalid: never (the page says so)
        // a drawn frame that is replaced before its push (a key frame drawn over it) commits the later one
        a.Drawn(11, -5, true);
        a.Drawn(12, -6, true);
        CHECK(a.Pushed(3000) && a.pitch == 12 && a.roll == -6 && a.moved_ms == 3000);
        a.Drawn(12.1, -6, true);  // a steady frame (fallback): not moved
        CHECK(!a.Pushed(4000) && a.pitch == 12.1 && a.moved_ms == 3000 && a.pushed_ms == 4000);
        // at rest (the AHRS rest detector): only >= 0.5 deg, no 1 s fallback
        CHECK(!a.Due(12.45, -6.45, true, 9000, true) && a.Due(12.6, -6, true, 4100, true) &&
              a.Due(12.1, -5.5, true, 4100, true) && !a.Due(12.1, -5.6, true, 4100, true) && !a.Due(12.6, -6, false, 4100, true));
        CHECK(a.Due(12.35, -6, true, 4100, false));  // the same change moving: due (0.2 deg)
        a.threshold_cdeg = 0;
        CHECK(a.Due(12.1, -6, true, 4001) && a.Moved(12.1, -6, false) && a.Due(12.1, -6, true, 4001, true));
    }
    {   // t-0580: Still() = the attitude stayed within 0.3 deg for 1.5 s (the page's own test, not the AHRS's)
        LiveAttitude a;
        CHECK(!a.Still(0) && !a.Still(100000));  // nothing tracked yet
        a.Track(1, 2, true, 1000);
        CHECK(!a.Still(2499) && a.Still(2500));
        a.Track(1.29, 1.71, true, 2600);  // inside the band: still stays
        CHECK(a.Still(2600));
        a.Track(1.3, 2, true, 2700);  // 0.3 deg: moving again, the band re-centres
        CHECK(!a.Still(2700) && !a.Still(4199) && a.Still(4200) && a.anchor_pitch == 1.3);
        a.Track(1.3, 1.7, true, 4300);  // roll alone
        CHECK(!a.Still(4300) && a.Still(5800));
        a.Track(9, 9, false, 5900);  // an invalid attitude is not tracked
        CHECK(a.Still(5900) && a.anchor_pitch == 1.3);
        a.still_band_cdeg = 10;
        a.Track(1.42, 1.7, true, 6000);
        CHECK(!a.Still(6000) && a.Still(7500));
    }
}

// ---- t-0577: why the page looked ~1 Hz: the app loop with a tilting board ------------------------------------------
// The WingletApp live path, modelled: 4 ms loop passes; fusion samples at 120 Hz; the UI frame rebuilt from the
// fusion every 200 ms (BuildFrame) and refreshed right before a live draw; draw 50 ms (attitude page, board 2);
// partial BUSY 363 ms; draw-ahead from one draw time + 5 ms before the expected end of the running partial.
// t0572 = the t-0572 logic: base = the frame's attitude at PUSH time (BuildFrame may have replaced the drawn one),
// 0.5 deg vs that base, the 1 s fallback pushes any picture change, one draw-ahead check per partial.
struct TiltResult { int pushes = 0, distinct = 0; double rate = 0, age_mean = 0, err_max = 0; };
static TiltResult TiltRun(bool t0572, double (*pitch)(double), uint32_t t_end, uint32_t meas_from = 2000) {
    RefreshPolicy p;
    p.set_live(11);
    p.set_live_partials_per_full(150);
    LiveAttitude la;
    if (t0572) la.threshold_cdeg = 50;
    // t-0572 base (pushed-frame attitude) kept here
    bool ohave = false; double obase_p = 0, obase_r = 0; uint32_t opushed = 0;
    auto sample = [&](uint32_t t, double& sp, double& sr, uint32_t& st) {
        st = (uint32_t)((t * 120ull) / 1000ull * 1000ull / 120ull);  // last 120 Hz sample time
        sp = pitch(st / 1000.0);
        sr = 2 * sp;
    };
    auto pic = [](double pp, double rr) { return (uint32_t)(std::lround(pp * 2) * 1000 + std::lround(rr * 1.2) + 500000); };
    double fp = 0, fr = 0; uint32_t fst = 0, frame_t = 0;  // the UI frame
    uint32_t busy_until = 0, live_push = 0;
    bool running_live = false, ahead = false, tried = false;
    double ahead_p = 0, ahead_r = 0; uint32_t ahead_st = 0;
    std::vector<double> drawn_p; std::vector<uint32_t> push_t, ages; std::vector<double> errs;
    TiltResult res;
    // the AHRS rest detector: |pitch rate| (roll = 2 x pitch) under 2 deg/s for 1.5 s
    double rest_s = 0, last_sp = pitch(0);
    bool at_rest = false;
    auto due = [&](uint32_t t) {
        if (!t0572) return la.Due(fp, fr, true, t, at_rest);
        if (!ohave) return true;
        if (std::fabs(fp - obase_p) >= 0.5 || std::fabs(fr - obase_r) >= 0.5) return true;
        return t - opushed >= 1000;
    };
    auto do_push = [&](uint32_t t, RefreshKind k, double dp, double dr, uint32_t st) {
        if (t0572) { ohave = true; obase_p = fp; obase_r = fr; opushed = t; }  // the frame at push time
        else la.Pushed(t);
        busy_until = t + (k == RefreshKind::kFull ? 1758 : 363);
        running_live = p.last_was_live() && k == RefreshKind::kPartial;
        live_push = t;
        tried = false;
        if (t >= meas_from) {
            res.pushes++;
            if (drawn_p.empty() || std::fabs(dp - drawn_p.back()) >= 0.05) res.distinct++;
            drawn_p.push_back(dp);
            ages.push_back(t - st);
            double sp, sr; uint32_t s2; sample(t, sp, sr, s2);
            errs.push_back(std::fabs(sp - dp));
        }
    };
    auto draw_decide = [&](uint32_t& t, RefreshKind& k) {
        const double dp = fp, dr = fr; const uint32_t st = fst;
        t += 50;  // the draw
        k = p.Decide(pic(dp, dr), 11, t);
        if (k != RefreshKind::kNone && !t0572) la.Drawn(dp, dr, true);
        ahead_p = dp; ahead_r = dr; ahead_st = st;
    };
    for (uint32_t t = 0; t < t_end; t += 4) {
        {
            const double sp = pitch(t / 1000.0), rate = std::fabs(sp - last_sp) / 0.004;
            last_sp = sp;
            rest_s = std::max(rate, 2 * rate) < 2.0 ? rest_s + 0.004 : 0;
            at_rest = rest_s >= 1.5;
        }
        if (t - frame_t >= 200) { sample(t, fp, fr, fst); frame_t = t; }  // BuildFrame
        if (t >= busy_until) {
            if (ahead) { ahead = false; do_push(t, RefreshKind::kPartial, ahead_p, ahead_r, ahead_st); continue; }
            sample(t, fp, fr, fst);  // RefreshAhrs
            p.set_live_due(due(t));
            if (!p.WantsFrame(11, t)) continue;
            RefreshKind k;
            draw_decide(t, k);
            if (k != RefreshKind::kNone) do_push(t, k, ahead_p, ahead_r, ahead_st);
        } else if (running_live && !ahead && !(t0572 && tried) && t - live_push + 50 + 5 >= 363) {
            tried = true;
            sample(t, fp, fr, fst);
            p.set_live_due(due(t));
            if (p.WantsFrame(11, t)) {
                RefreshKind k;
                draw_decide(t, k);
                if (k == RefreshKind::kPartial) ahead = true;
            }
        }
    }
    const double secs = (t_end - meas_from) / 1000.0;
    res.rate = res.distinct / secs;
    double sum = 0; for (uint32_t a : ages) sum += a;
    res.age_mean = ages.empty() ? 0 : sum / ages.size();
    for (double e : errs) res.err_max = std::max(res.err_max, e);
    return res;
}
static double Tri(double t, double rate) {  // the RAMP test input: +-10 deg triangle at rate deg/s
    const double ph = std::fmod(t * rate, 40.0);
    return ph < 20 ? ph - 10 : 30 - ph;
}
static double Ramp5(double t) { return Tri(t, 5); }
static double Ramp2(double t) { return Tri(t, 2); }
static double Ramp1(double t) { return Tri(t, 1); }
static double Ramp05(double t) { return Tri(t, 0.5); }
static double HandTilt(double t) {  // tilt 15 deg in 1.5 s (smooth), hold 2 s, back, hold
    const double ph = std::fmod(t, 7.0);
    auto ease = [](double x) { return x <= 0 ? 0 : x >= 1 ? 1 : 0.5 - 0.5 * std::cos(x * 3.141592653589793); };
    return ph < 3.5 ? 15 * ease(ph / 1.5) : 15 - 15 * ease((ph - 3.5) / 1.5);
}
static double Still(double t) { return 2.0 + 0.02 * std::sin(t * 37.0); }  // AHRS noise on a still board
static double Wander(double t) { return 2.0 + 0.2 * std::sin(t * 0.9); }  // a still board's slow +-0.2 deg wander
static void TestTiltingBoard() {
    struct Case { const char* name; double (*f)(double); double min_new; };
    const Case cases[] = {{"ramp 5 deg/s", Ramp5, 2.6}, {"ramp 2 deg/s", Ramp2, 2.6}, {"ramp 1 deg/s", Ramp1, 2.6},
                          {"ramp 0.5 deg/s", Ramp05, 1.3}, {"hand tilt 15 deg", HandTilt, 0}};
    for (const Case& c : cases) {
        const TiltResult o = TiltRun(true, c.f, 62000), n = TiltRun(false, c.f, 62000);
        printf("  %-18s t-0572: %.2f distinct/s (%d pushes, age %.0f ms, max error %.2f deg) | t-0577: %.2f distinct/s (%d"
               " pushes, age %.0f ms, max error %.2f deg)\n", c.name, o.rate, o.pushes, o.age_mean, o.err_max, n.rate,
               n.pushes, n.age_mean, n.err_max);
        CHECK(n.rate >= c.min_new);
        CHECK(n.rate >= o.rate - 0.01);
        CHECK(n.age_mean <= 70);  // the sample drawn + at most a few ms to the end of the partial
    }
    // slow tilts: at 0.5 deg/s t-0572 fell back to ~1.8 frames/s (0.5 deg vs the pushed attitude), t-0577 ~2.2;
    // from ~1 deg/s both reach the panel rate (the decision logic was not the ~1 Hz the owner saw)
    CHECK(TiltRun(true, Ramp05, 62000).rate < 1.9 && TiltRun(false, Ramp05, 62000).rate >= 2.1);
    CHECK(TiltRun(true, Ramp1, 62000).rate >= 2.6);
    // hand tilting: frames/s while the board moves (1.5 s tilt + 1.5 s back per 7 s) close to the panel rate
    const TiltResult h = TiltRun(false, HandTilt, 72000, 2000);
    CHECK(h.distinct >= 0.8 * 2.6 * 3.0 * 10);
    // a still board: quiet after the first frames (no 1 Hz pushes of noise)
    const TiltResult s = TiltRun(false, Still, 62000), so = TiltRun(true, Still, 62000);
    printf("  still board        t-0572: %d pushes in 60 s | t-0577: %d pushes in 60 s\n", so.pushes, s.pushes);
    CHECK(s.pushes == 0);
    const TiltResult w = TiltRun(false, Wander, 62000), wo = TiltRun(true, Wander, 62000);
    printf("  wandering still    t-0572: %d pushes in 60 s | t-0577: %d pushes in 60 s\n", wo.pushes, w.pushes);
    CHECK(w.pushes == 0 && wo.pushes >= 10);  // t-0572: the 1 s fallback pushed every pixel of wander
}

int main() {
    TestLiveAttitude();
    TestTiltingBoard();
    TestShortLong();
    TestWarningRefresh();
    TestDebounce();
    TestRefresh();
    TestPressEvents();
    TestInputRefresh();
    TestSettle();
    TestDrawAhead();
    TestFixDefaults();
    printf(g_fail ? "%d FAILED\n" : "all ui_input tests passed\n", g_fail);
    return g_fail ? 1 : 0;
}
