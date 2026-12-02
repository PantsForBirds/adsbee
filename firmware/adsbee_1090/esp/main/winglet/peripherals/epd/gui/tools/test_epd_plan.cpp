// Host unit test for epaper_display/epd_ram_plan.hh (t-0543): which image each e-paper push writes as the new
// (0x24) and old (0x26) RAM, whether 0x37 is written, the 0x22 byte, and the exact command order (EmitStep).
// Also a small SSD1680 + panel model that shows which waveform each pixel gets per style.
//   g++ -std=c++17 -I../../epaper_display test_epd_plan.cpp -o /tmp/test_epd_plan && /tmp/test_epd_plan
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "epd_ram_plan.hh"

using namespace epd;

static int g_fail = 0;
#define CHECK(cond)                                                \
    do {                                                           \
        if (!(cond)) {                                             \
            printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
            g_fail++;                                              \
        }                                                          \
    } while (0)

static constexpr size_t kLen = 64;  // a small "frame"; the plan does not care about the size
struct Frame {
    uint8_t b[kLen];
    explicit Frame(uint8_t fill) { memset(b, fill, kLen); }
    uint8_t* data() { return b; }
};

// Records what EmitStep() sends. A RAM write is recorded as "RAM24:<first byte>" (frames are uniform fills).
struct Rec {
    std::vector<std::string> ops;
    void Cmd(uint8_t c) {
        char t[16];
        snprintf(t, sizeof t, "C%02X", c);
        ops.push_back(t);
    }
    void Data(uint8_t v) {
        char t[16];
        snprintf(t, sizeof t, "D%02X", v);
        ops.push_back(t);
    }
    void Ram(uint8_t bank, const uint8_t* img) {
        char t[24];
        snprintf(t, sizeof t, "RAM%02X:%02X", bank, img[0]);
        ops.push_back(t);
    }
    std::string str() const {
        std::string s;
        for (auto& o : ops) s += (s.empty() ? "" : " ") + o;
        return s;
    }
};
static std::string Emit(const Step& st) {
    Rec r;
    EmitStep(st, r);
    return r.str();
}

struct Plan {
    uint8_t a[kLen], b[kLen];
    RamPlan p;
    explicit Plan(Style s = Style::kFix, bool history = true) {
        p.set_style(s);
        if (history) p.Attach(a, b, kLen);
    }
};

static void TestFix() {
    Frame A(0xA0), B(0xB0), C(0xC0);
    Plan P;
    CHECK(!P.p.staged());
    CHECK(!P.p.Settle(A.data(), 0xFC, SettleKind::kRedrive).push);  // nothing staged: nothing to settle

    // First frame: full refresh, frame into both RAMs, no 0x37.
    Step s = P.p.Rebase(A.data(), 0xF4);
    CHECK(s.push && s.full && !s.write_display_option);
    CHECK(Emit(s) == "C3C D80 RAM26:A0 RAM24:A0 C22 DF4 C20");
    CHECK(P.p.staged());
    // No change to re-drive right after a full.
    CHECK(!P.p.Settle(A.data(), 0xFC, SettleKind::kRedrive).push);
    // Hold settle after a full: same frame as old and new.
    CHECK(Emit(P.p.Settle(A.data(), 0xFC, SettleKind::kHold)) == "C3C D80 RAM26:A0 RAM24:A0 C22 DFC C20");

    // A -> B: old = A (what the panel shows), new = B.
    s = P.p.Partial(B.data(), 0xFC);
    CHECK(s.push && !s.full && !s.write_display_option);
    CHECK(Emit(s) == "C3C D80 RAM26:A0 RAM24:B0 C22 DFC C20");
    // Settle, re-drive: the same transition again (A -> B); hold: B -> B.
    CHECK(Emit(P.p.Settle(B.data(), 0xFC, SettleKind::kRedrive)) == "C3C D80 RAM26:A0 RAM24:B0 C22 DFC C20");
    CHECK(Emit(P.p.Settle(B.data(), 0xCC, SettleKind::kHold)) == "C3C D80 RAM26:B0 RAM24:B0 C22 DCC C20");
    // ...and the settle passes do not move the history: the next partial is B -> C.
    CHECK(Emit(P.p.Partial(C.data(), 0xFC)) == "C3C D80 RAM26:B0 RAM24:C0 C22 DFC C20");
    CHECK(Emit(P.p.Settle(C.data(), 0xFC, SettleKind::kRedrive)) == "C3C D80 RAM26:B0 RAM24:C0 C22 DFC C20");
    // A partial of the frame already shown: old == new.
    CHECK(Emit(P.p.Partial(C.data(), 0xFC)) == "C3C D80 RAM26:C0 RAM24:C0 C22 DFC C20");

    // The plan keeps copies: the caller may redraw its canvas (draw-ahead) without changing the old image.
    Frame D(0xD0);
    P.p.Partial(D.data(), 0xFC);
    memset(D.data(), 0xEE, kLen);
    CHECK(P.p.shown()[0] == 0xD0 && P.p.before()[0] == 0xC0);
    CHECK(Emit(P.p.Settle(D.data(), 0xFC, SettleKind::kRedrive)) == "C3C D80 RAM26:C0 RAM24:D0 C22 DFC C20");

    // A rebase restarts: no re-drive afterwards, next partial from the rebased frame.
    CHECK(Emit(P.p.Rebase(A.data(), 0xF4)) == "C3C D80 RAM26:A0 RAM24:A0 C22 DF4 C20");
    CHECK(!P.p.Settle(A.data(), 0xFC, SettleKind::kRedrive).push);
    CHECK(Emit(P.p.Partial(B.data(), 0xFC)) == "C3C D80 RAM26:A0 RAM24:B0 C22 DFC C20");

    // Invalidate (Display(), Recover(), style change): not staged, no settle.
    P.p.Invalidate();
    CHECK(!P.p.staged());
    CHECK(!P.p.Settle(B.data(), 0xFC, SettleKind::kHold).push);

    // Fast full: 100 C forced right before 0x22 = 0xD4.
    CHECK(Emit(P.p.Rebase(C.data(), 0xD4, 100)) == "C3C D80 RAM26:C0 RAM24:C0 C1A D64 D00 C22 DD4 C20");
}

static void TestLegacy() {
    Frame A(0xA0), B(0xB0), C(0xC0);
    for (Style st : {Style::kNew, Style::kOld}) {
        Plan P(st);
        CHECK(P.p.legacy());
        // Full: the 0x37 write first, then the frame into both RAMs (the driver before t-0543).
        Step s = P.p.Rebase(A.data(), 0xF4);
        CHECK(s.write_display_option);
        CHECK(Emit(s) == "C37 D00 D00 D00 D00 D00 D40 D00 D00 D00 D00 C3C D80 RAM26:A0 RAM24:A0 C22 DF4 C20");
        // Partials and settle passes: 0x24 only (the controller's ping-pong supplies the old image).
        CHECK(Emit(P.p.Partial(B.data(), 0xFC)) == "RAM24:B0 C22 DFC C20");
        CHECK(Emit(P.p.Settle(B.data(), 0xFC, SettleKind::kRedrive)) == "RAM24:B0 C22 DFC C20");
        CHECK(Emit(P.p.Settle(B.data(), 0xFC, SettleKind::kHold)) == "RAM24:B0 C22 DFC C20");
        CHECK(Emit(P.p.Partial(C.data(), 0xFC)) == "RAM24:C0 C22 DFC C20");
    }
    // Back to FIX: no 0x37, explicit old image.
    Plan P(Style::kNew);
    P.p.Rebase(A.data(), 0xF4);
    P.p.set_style(Style::kFix);
    CHECK(!P.p.Rebase(A.data(), 0xF4).write_display_option);
    CHECK(Emit(P.p.Partial(B.data(), 0xFC)) == "C3C D80 RAM26:A0 RAM24:B0 C22 DFC C20");
    // Legacy fast full keeps its bytes (100 C forced, 0xD4).
    Plan L(Style::kNew);
    L.p.set_options(Options{0x05, 0x05});  // BORDER does not change the legacy bytes
    CHECK(Emit(L.p.Rebase(A.data(), FullCtrl(FullKind::kForcedTemp, true, true), 100)) ==
          "C37 D00 D00 D00 D00 D00 D40 D00 D00 D00 D00 C3C D80 RAM26:A0 RAM24:A0 C1A D64 D00 C22 DD4 C20");
}

static void TestNoHistory() {
    // Without the history buffers (PSRAM allocation failed) every style writes the caller's image to 0x24 only.
    Frame A(0xA0), B(0xB0);
    Plan P(Style::kFix, /*history=*/false);
    CHECK(!P.p.has_history());
    CHECK(Emit(P.p.Rebase(A.data(), 0xF4)) == "C3C D80 RAM26:A0 RAM24:A0 C22 DF4 C20");
    CHECK(Emit(P.p.Partial(B.data(), 0xFC)) == "C3C D80 RAM24:B0 C22 DFC C20");
    CHECK(Emit(P.p.Settle(B.data(), 0xFC, SettleKind::kRedrive)) == "C3C D80 RAM24:B0 C22 DFC C20");
    CHECK(!P.p.CleanStart(A.data(), 0xFC).push);  // the inverse clean needs the history
}

// ---------------------------------------------------------------------------------------------------------------
// SSD1680 + panel model. One pixel per byte here (0 = black, 1 = white, as the RAM bit). Display Mode 2 picks the
// waveform per pixel from (old RAM bit, new RAM bit): LUT0 = 0,0 (black hold), LUT1 = 0,1 (to white),
// LUT2 = 1,0 (to black), LUT3 = 1,1 (white hold) (SSD1680 Table 6-4/6-5). The panel state is the optical value
// v in [0, 1] (0 = full black, 1 = full white); a transition waveform moves v most of the way to its target, a hold
// waveform a little. The fractions are ASSUMPTIONS for illustration (the OTP waveform is not readable); the test
// only relies on transition > hold.
struct PanelModel {
    static constexpr double kTransition = 0.9;  // fraction of the remaining distance one transition pass covers
    // ... one hold pass. 0.15 reproduces the owner's description of STYLE NEW on a page change (under the clobbered-
    // 0x37 hypothesis): ~0.15 black after the first refresh, ~0.68 after 6 settle passes ("less than half, then
    // approaching two thirds").
    static constexpr double kHold = 0.15;
    bool ping_pong;                             // copy new -> old after a Display Mode 2 update
    std::vector<uint8_t> ram24, ram26;
    std::vector<double> v;
    std::vector<int> transitions;               // transition waveforms per pixel in the last Display Mode 2 update
    std::vector<int> dc;                        // sum over transitions: +1 to white, -1 to black (0 = balanced)
    // t-0550: 0x26 after a Display Mode 1 update is not guaranteed by the datasheet (ping-pong is Mode 2 only);
    // scramble it to show that a plan never depends on it.
    bool scramble_26_after_full = false;
    // Analog rails: 0 off, 1 = up from a Display Mode 1 activation, 2 = from a Mode 2 one. A Mode 2 activation that
    // starts on Mode 1 rails (the full left analog on) is counted: the after-full flicker hypothesis (t-0550).
    int rails = 0;
    int partials_on_full_rails = 0;
    PanelModel(size_t n, bool pp)
        : ping_pong(pp), ram24(n, 1), ram26(n, 1), v(n, 1.0), transitions(n, 0), dc(n, 0) {}
    void Cmd(uint8_t c) { last_cmd = c; if (c == 0x20) Activate(); }
    void Data(uint8_t d) { if (last_cmd == 0x22) ctrl = d; }
    void Ram(uint8_t bank, const uint8_t* img) {
        auto& r = bank == 0x24 ? ram24 : ram26;
        for (size_t i = 0; i < r.size(); i++) r[i] = img[i] ? 1 : 0;
    }
    // full_runs_partial_ws: the clobbered-0x37 hypothesis for STYLE NEW: the "full" Display Mode 1 refresh runs the
    // partial waveform, where (Table 6-5) black pixels get LUT0 (hold) and white pixels LUT1 (transition).
    bool full_runs_partial_ws = false;
    uint8_t last_cmd = 0, ctrl = 0;
    static void Drive(double& v, double target, double f) { v += (target - v) * f; }
    void Activate() {
        const bool mode2 = (ctrl & 0x08) != 0;
        if (mode2 && rails == 1) partials_on_full_rails++;
        rails = LeavesAnalogOn(ctrl) ? (mode2 ? 2 : 1) : 0;
        for (size_t i = 0; i < v.size(); i++) {
            transitions[i] = 0;
            const double target = ram24[i] ? 1.0 : 0.0;
            if (!mode2) {
                if (full_runs_partial_ws) Drive(v[i], target, ram24[i] ? kTransition : kHold);
                else v[i] = target;  // a real full refresh: exact
                continue;
            }
            const bool transition = ram26[i] != ram24[i];
            Drive(v[i], target, transition ? kTransition : kHold);
            if (transition) {
                transitions[i] = 1;
                dc[i] += ram24[i] ? 1 : -1;
            }
        }
        if (mode2 && ping_pong) ram26 = ram24;
        if (!mode2 && scramble_26_after_full)
            for (size_t i = 0; i < ram26.size(); i++) ram26[i] = (uint8_t)((i * 7 + 3) % 2);
    }
    // Contrast of the pixels that should be black: 1 - mean v over them (1 = full black).
    double BlackDepth(const uint8_t* img) const {
        double s = 0;
        int n = 0;
        for (size_t i = 0; i < v.size(); i++)
            if (!img[i]) { s += 1.0 - v[i]; n++; }
        return n ? s / n : 1.0;
    }
};

static void TestPanelModel() {
    // Page A: left half black; page B: right half black. A page change turns half the black pixels white and half the
    // white ones black.
    uint8_t pa[kLen], pb[kLen];
    for (size_t i = 0; i < kLen; i++) { pa[i] = i < kLen / 2 ? 0 : 1; pb[i] = i < kLen / 2 ? 1 : 0; }
    for (bool pp : {true, false}) {
        // FIX: page change = partial with the right old image -> the new blacks get the transition at once.
        {
            Plan P(Style::kFix);
            PanelModel m(kLen, pp);
            EmitStep(P.p.Rebase(pa, 0xF4), m);
            EmitStep(P.p.Partial(pb, 0xFC), m);
            CHECK(m.BlackDepth(pb) > 0.85);
            EmitStep(P.p.Settle(pb, 0xFC, SettleKind::kRedrive), m);
            CHECK(m.BlackDepth(pb) > 0.98);
        }
        // NEW: page change = "full" + 6 settle passes of the same image (0x24 only).
        {
            Plan P(Style::kNew);
            PanelModel m(kLen, pp);
            m.full_runs_partial_ws = true;  // the hypothesis for the owner's "less than half" first refresh
            EmitStep(P.p.Rebase(pa, 0xF4), m);
            EmitStep(P.p.Rebase(pb, 0xF4), m);
            const double first = m.BlackDepth(pb);
            CHECK(first < 0.5);
            for (int i = 0; i < 6; i++) EmitStep(P.p.Settle(pb, 0xFC, SettleKind::kHold), m);
            const double after6 = m.BlackDepth(pb);
            CHECK(after6 > first && after6 < 0.8);  // still well short of the FIX first partial
            printf("model (ping-pong %s): NEW page change black depth %.2f after the full, %.2f after 6 settles; ",
                   pp ? "on" : "off", first, after6);
        }
        // NEW content partial with ping-pong is as good as FIX; without ping-pong it diffs against the stale base.
        {
            Plan P(Style::kNew);
            PanelModel m(kLen, pp);
            EmitStep(P.p.Rebase(pa, 0xF4), m);
            EmitStep(P.p.Partial(pb, 0xFC), m);
            EmitStep(P.p.Partial(pa, 0xFC), m);  // back to A: with ping-pong old = B, without old = A (stale)
            if (pp) CHECK(m.BlackDepth(pa) > 0.85);
            else CHECK(m.BlackDepth(pa) < 0.85);
            Plan F(Style::kFix);
            PanelModel mf(kLen, pp);
            EmitStep(F.p.Rebase(pa, 0xF4), mf);
            EmitStep(F.p.Partial(pb, 0xFC), mf);
            EmitStep(F.p.Partial(pa, 0xFC), mf);
            CHECK(mf.BlackDepth(pa) > 0.85);  // FIX does not depend on the controller's ping-pong
            printf("A->B->A black depth NEW %.2f FIX %.2f\n", m.BlackDepth(pa), mf.BlackDepth(pa));
        }
    }
}

// t-0550: the 0x22 bytes per style and option, border / forced temperature bytes.
static void TestCtrlBytes() {
    CHECK(FullCtrl(FullKind::kSensed, true, false) == 0xF7);      // FIX default: power off after the full
    CHECK(FullCtrl(FullKind::kForcedTemp, true, false) == 0xD7);
    CHECK(FullCtrl(FullKind::kSensed, false, false) == 0xF4);     // AFTERFULL KEEP = t-0531..t-0547
    CHECK(FullCtrl(FullKind::kForcedTemp, false, false) == 0xD4);
    CHECK(FullCtrl(FullKind::kSensed, true, true) == 0xF4);       // legacy styles keep their bytes
    CHECK(FullCtrl(FullKind::kForcedTemp, true, true) == 0xD4);
    CHECK(PartialCtrl(0xFC, false, false) == 0xFC);
    CHECK(PartialCtrl(0xFC, true, false) == 0xFF);
    CHECK(PartialCtrl(0x0C, true, false) == 0x0F);
    CHECK(PartialCtrl(0xFC, true, true) == 0xFC);
    CHECK(LeavesAnalogOn(0xFC) && LeavesAnalogOn(0xF4) && LeavesAnalogOn(0xD4) && LeavesAnalogOn(0x0C));
    // Periodic full cadence with FULL INV: deep_every 4 -> clean, clean, clean, OTP full.
    {
        std::string seq;
        int since = 0;
        for (int i = 0; i < 8; i++) {
            if (DeepFullDue(since, 4)) { seq += 'F'; since = 0; } else { seq += 'c'; since++; }
        }
        CHECK(seq == "cccFcccF");
        CHECK(DeepFullDue(0, 1) && !DeepFullDue(50, 0) && !DeepFullDue(0, 2) && DeepFullDue(1, 2));
    }
    CHECK(!LeavesAnalogOn(0xF7) && !LeavesAnalogOn(0xD7) && !LeavesAnalogOn(0xFF) && !LeavesAnalogOn(0xC7));

    Frame A(0xA0), B(0xB0);
    Plan P;
    P.p.set_options(Options{0x05, 0x80});  // BORDER WHITE
    CHECK(Emit(P.p.Rebase(A.data(), 0xD7, 100)) == "C3C D05 RAM26:A0 RAM24:A0 C1A D64 D00 C22 DD7 C20");
    CHECK(Emit(P.p.Partial(B.data(), 0xFF)) == "C3C D80 RAM26:A0 RAM24:B0 C22 DFF C20");
    CHECK(Emit(P.p.Settle(B.data(), 0xFC, SettleKind::kRedrive)) == "C3C D80 RAM26:A0 RAM24:B0 C22 DFC C20");
    CHECK(Emit(P.p.Rebase(A.data(), 0xF7)) == "C3C D05 RAM26:A0 RAM24:A0 C22 DF7 C20");  // sensed: no 0x1A
    CHECK(Emit(P.p.Rebase(A.data(), 0xD7, 90)) == "C3C D05 RAM26:A0 RAM24:A0 C1A D5A D00 C22 DD7 C20");
    CHECK(Emit(P.p.Rebase(A.data(), 0xD7, 300)) == "C3C D05 RAM26:A0 RAM24:A0 C1A D7F D00 C22 DD7 C20");  // clamped
    P.p.set_options(Options{});
    CHECK(Emit(P.p.Rebase(A.data(), 0xF7)) == "C3C D80 RAM26:A0 RAM24:A0 C22 DF7 C20");
}

// t-0550: the controller state after our full, and what the first partials after it do.
static void TestStateAfterFull() {
    uint8_t pa[kLen], pb[kLen], pc[kLen];
    for (size_t i = 0; i < kLen; i++) {
        pa[i] = (i % 3) != 0;
        pb[i] = (i % 4) != 0;
        pc[i] = (i % 5) != 0;
    }
    for (bool pp : {true, false}) {
        for (uint8_t full : {(uint8_t)0xF7, (uint8_t)0xD7, (uint8_t)0xF4}) {
            Plan P;
            PanelModel m(kLen, pp);
            m.scramble_26_after_full = true;
            EmitStep(P.p.Rebase(pa, full, full == 0xD7 ? 100 : -1), m);
            // After the full the glass shows A (Mode 1 is exact in the model); the plan's history is A in both.
            bool glass_a = true;
            for (size_t i = 0; i < kLen; i++) glass_a &= (m.v[i] > 0.5) == (pa[i] != 0);
            CHECK(glass_a);
            CHECK(memcmp(P.p.shown(), pa, kLen) == 0 && memcmp(P.p.before(), pa, kLen) == 0);
            // Nothing to settle after a full.
            CHECK(!P.p.Settle(pa, 0xFC, SettleKind::kRedrive).push);
            // First partial: 0x26 = A = the glass, so exactly the pixels that change get a transition, whatever the
            // controller left in 0x26 after the Mode 1 update (scrambled here).
            EmitStep(P.p.Partial(pb, 0xFC), m);
            int wrong = 0;
            for (size_t i = 0; i < kLen; i++) wrong += m.transitions[i] != ((pa[i] != 0) != (pb[i] != 0));
            CHECK(wrong == 0);
            // Rails: a full that powers off (F7/D7) never hands its rails to the partial; F4 (the old way) does.
            CHECK(m.partials_on_full_rails == (full == 0xF4 ? 1 : 0));
            // Settle re-drives A->B again, the next partial is B->C.
            EmitStep(P.p.Settle(pb, 0xFC, SettleKind::kRedrive), m);
            for (size_t i = 0; i < kLen; i++) wrong += m.transitions[i] != ((pa[i] != 0) != (pb[i] != 0));
            EmitStep(P.p.Partial(pc, 0xFC), m);
            for (size_t i = 0; i < kLen; i++) wrong += m.transitions[i] != ((pb[i] != 0) != (pc[i] != 0));
            CHECK(wrong == 0);
            CHECK(m.partials_on_full_rails == (full == 0xF4 ? 1 : 0));  // only the first partial after the full
        }
    }
    // Every partial powering off (PWROFF 1): never on full rails either.
    {
        Plan P;
        PanelModel m(kLen, true);
        EmitStep(P.p.Rebase(pa, 0xF4), m);
        EmitStep(P.p.Partial(pb, PartialCtrl(0xFC, true, false)), m);
        CHECK(m.partials_on_full_rails == 1);  // F4 left them on: PWROFF alone does not fix the first one
        EmitStep(P.p.Rebase(pa, 0xF7), m);
        EmitStep(P.p.Partial(pb, 0xFF), m);
        CHECK(m.partials_on_full_rails == 1 && m.rails == 0);
    }
}

// t-0550: inverse clean (FULL INV): two Display Mode 2 pushes; every pixel is driven, DC balanced, exact end state.
static void TestInverseClean() {
    Frame A(0x0F), B(0x3C);
    Plan P;
    P.p.Rebase(A.data(), 0xF7);
    Step s1 = P.p.CleanStart(B.data(), 0xFC);
    CHECK(s1.push && !s1.full && P.p.clean_pending());
    CHECK(Emit(s1) == "C3C D80 RAM26:0F RAM24:C3 C22 DFC C20");  // old = A (glass), new = ~B
    CHECK(!P.p.Settle(B.data(), 0xFC, SettleKind::kRedrive).push);  // no settle between the two pushes
    CHECK(!P.p.Settle(B.data(), 0xFC, SettleKind::kHold).push);
    Step s2 = P.p.CleanFinish(0xFC);
    CHECK(Emit(s2) == "C3C D80 RAM26:C3 RAM24:3C C22 DFC C20");  // ~B -> B
    CHECK(!P.p.clean_pending() && !P.p.CleanFinish(0xFC).push);
    CHECK(!P.p.Settle(B.data(), 0xFC, SettleKind::kRedrive).push);  // nothing to re-drive after a clean
    CHECK(Emit(P.p.Partial(A.data(), 0xFC)) == "C3C D80 RAM26:3C RAM24:0F C22 DFC C20");  // next partial from B
    // Legacy / unstaged: no clean.
    Plan L(Style::kNew);
    L.p.Rebase(A.data(), 0xF4);
    CHECK(!L.p.CleanStart(B.data(), 0xFC).push);
    Plan U;
    CHECK(!U.p.CleanStart(B.data(), 0xFC).push);
    // Invalidate / a Rebase drop an unfinished clean.
    Plan V;
    V.p.Rebase(A.data(), 0xF7);
    V.p.CleanStart(B.data(), 0xFC);
    V.p.Invalidate();
    CHECK(!V.p.clean_pending() && !V.p.CleanFinish(0xFC).push);
    V.p.Rebase(A.data(), 0xF7);
    V.p.CleanStart(B.data(), 0xFC);
    V.p.Rebase(A.data(), 0xF7);
    CHECK(!V.p.CleanFinish(0xFC).push);

    // Panel model, per pixel (0/1 bytes): unchanged pixels make a round trip (2 transitions, DC 0), changed pixels
    // one transition, all end exactly at B.
    uint8_t pa[kLen], pb[kLen];
    // Whole bytes per model pixel (0x00 black / 0xFF white) so the plan's bitwise inverse is a pixel inverse.
    for (size_t i = 0; i < kLen; i++) { pa[i] = (i % 3) ? 0xFF : 0x00; pb[i] = (i % 4) ? 0xFF : 0x00; }
    for (bool pp : {true, false}) {
        Plan Q;
        PanelModel m(kLen, pp);
        EmitStep(Q.p.Rebase(pa, 0xF7), m);
        std::vector<int> dc0 = m.dc, tr(kLen, 0);
        EmitStep(Q.p.CleanStart(pb, 0xFC), m);
        for (size_t i = 0; i < kLen; i++) tr[i] += m.transitions[i];
        EmitStep(Q.p.CleanFinish(0xFC), m);
        int bad = 0;
        for (size_t i = 0; i < kLen; i++) {
            tr[i] += m.transitions[i];
            const bool changed = (pa[i] != 0) != (pb[i] != 0);
            bad += tr[i] != (changed ? 1 : 2);
            if (!changed) bad += m.dc[i] != dc0[i];
            bad += (m.v[i] > 0.5) != (pb[i] != 0);
        }
        CHECK(bad == 0);
        // An interrupted clean (a partial before CleanFinish) still diffs against the glass (~B).
        Plan R;
        PanelModel r(kLen, pp);
        EmitStep(R.p.Rebase(pa, 0xF7), r);
        EmitStep(R.p.CleanStart(pb, 0xFC), r);
        EmitStep(R.p.Partial(pa, 0xFC), r);
        int bad2 = 0;
        for (size_t i = 0; i < kLen; i++) bad2 += r.transitions[i] != ((pb[i] == 0) != (pa[i] != 0));
        CHECK(bad2 == 0);
    }
}

// t-0560 EXPERIMENTAL abort: which old image (0x26) the key frame's partial writes after the running update was stopped.
static void TestAfterAbort() {
    using AB = RamPlan::AbortBase;
    Frame A(0x0F), B(0x3C), K(0x55);
    // An aborted content partial A -> B: TARGET = B, PREV = A, ALL = ~K; the next ordinary partial starts from K.
    for (AB base : {AB::kTarget, AB::kPrev, AB::kAll}) {
        Plan P;
        P.p.Rebase(A.data(), 0xF7);
        P.p.Partial(B.data(), 0xFC);
        const Step s = P.p.PartialAfterAbort(K.data(), 0xFC, base);
        const char* want = base == AB::kTarget ? "C3C D80 RAM26:3C RAM24:55 C22 DFC C20"
                           : base == AB::kPrev ? "C3C D80 RAM26:0F RAM24:55 C22 DFC C20"
                                               : "C3C D80 RAM26:AA RAM24:55 C22 DFC C20";
        CHECK(Emit(s) == want);
        CHECK(Emit(P.p.Partial(A.data(), 0xFC)) == "C3C D80 RAM26:55 RAM24:0F C22 DFC C20");
        // the key frame can be re-driven by a settle pass from the old image it was pushed against
        const Step st = P.p.Settle(A.data(), 0xFC, SettleKind::kRedrive);
        CHECK(st.push);
    }
    // An aborted settle pass (re-drive A -> B): TARGET = B.
    {
        Plan P;
        P.p.Rebase(A.data(), 0xF7);
        P.p.Partial(B.data(), 0xFC);
        P.p.Settle(B.data(), 0xFC, SettleKind::kRedrive);
        CHECK(Emit(P.p.PartialAfterAbort(K.data(), 0xFC, AB::kTarget)) == "C3C D80 RAM26:3C RAM24:55 C22 DFC C20");
    }
    // An aborted inverse-clean first half (A -> ~B): TARGET = ~B, PREV = A; no follow-up owed afterwards.
    for (AB base : {AB::kTarget, AB::kPrev}) {
        Plan P;
        P.p.Rebase(A.data(), 0xF7);
        P.p.CleanStart(B.data(), 0xFC);
        const Step s = P.p.PartialAfterAbort(K.data(), 0xFC, base);
        CHECK(Emit(s) == (base == AB::kTarget ? "C3C D80 RAM26:C3 RAM24:55 C22 DFC C20"
                                              : "C3C D80 RAM26:0F RAM24:55 C22 DFC C20"));
        CHECK(!P.p.clean_pending() && !P.p.CleanFinish(0xFC).push);
    }
    // An aborted Display Mode 1 full: the glass is unknown, always ALL.
    {
        Plan P;
        P.p.Rebase(A.data(), 0xF7);
        CHECK(Emit(P.p.PartialAfterAbort(K.data(), 0xFC, AB::kTarget)) == "C3C D80 RAM26:AA RAM24:55 C22 DFC C20");
    }
    // Legacy style / unstaged: an ordinary partial (FIX-only feature).
    {
        Plan L(Style::kNew);
        L.p.Rebase(A.data(), 0xF4);
        const Step s = L.p.PartialAfterAbort(K.data(), 0xFC, AB::kAll);  // = Partial(): legacy writes 0x24 only
        CHECK(s.push && s.ram26 == nullptr && s.ram24 != nullptr && s.ram24[0] == 0x55);
    }
}

int main() {
    TestAfterAbort();
    TestCtrlBytes();
    TestStateAfterFull();
    TestInverseClean();
    TestFix();
    TestLegacy();
    TestNoHistory();
    TestPanelModel();
    printf(g_fail ? "%d FAILED\n" : "all epd_plan tests passed\n", g_fail);
    return g_fail ? 1 : 0;
}
