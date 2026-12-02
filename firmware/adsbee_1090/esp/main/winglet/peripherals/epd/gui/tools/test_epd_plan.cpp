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
    CHECK(Emit(P.p.Settle(A.data(), 0xFC, SettleKind::kHold)) == "RAM26:A0 RAM24:A0 C22 DFC C20");

    // A -> B: old = A (what the panel shows), new = B.
    s = P.p.Partial(B.data(), 0xFC);
    CHECK(s.push && !s.full && !s.write_display_option);
    CHECK(Emit(s) == "RAM26:A0 RAM24:B0 C22 DFC C20");
    // Settle, re-drive: the same transition again (A -> B); hold: B -> B.
    CHECK(Emit(P.p.Settle(B.data(), 0xFC, SettleKind::kRedrive)) == "RAM26:A0 RAM24:B0 C22 DFC C20");
    CHECK(Emit(P.p.Settle(B.data(), 0xCC, SettleKind::kHold)) == "RAM26:B0 RAM24:B0 C22 DCC C20");
    // ...and the settle passes do not move the history: the next partial is B -> C.
    CHECK(Emit(P.p.Partial(C.data(), 0xFC)) == "RAM26:B0 RAM24:C0 C22 DFC C20");
    CHECK(Emit(P.p.Settle(C.data(), 0xFC, SettleKind::kRedrive)) == "RAM26:B0 RAM24:C0 C22 DFC C20");
    // A partial of the frame already shown: old == new.
    CHECK(Emit(P.p.Partial(C.data(), 0xFC)) == "RAM26:C0 RAM24:C0 C22 DFC C20");

    // The plan keeps copies: the caller may redraw its canvas (draw-ahead) without changing the old image.
    Frame D(0xD0);
    P.p.Partial(D.data(), 0xFC);
    memset(D.data(), 0xEE, kLen);
    CHECK(P.p.shown()[0] == 0xD0 && P.p.before()[0] == 0xC0);
    CHECK(Emit(P.p.Settle(D.data(), 0xFC, SettleKind::kRedrive)) == "RAM26:C0 RAM24:D0 C22 DFC C20");

    // A rebase restarts: no re-drive afterwards, next partial from the rebased frame.
    CHECK(Emit(P.p.Rebase(A.data(), 0xF4)) == "C3C D80 RAM26:A0 RAM24:A0 C22 DF4 C20");
    CHECK(!P.p.Settle(A.data(), 0xFC, SettleKind::kRedrive).push);
    CHECK(Emit(P.p.Partial(B.data(), 0xFC)) == "RAM26:A0 RAM24:B0 C22 DFC C20");

    // Invalidate (Display(), Recover(), style change): not staged, no settle.
    P.p.Invalidate();
    CHECK(!P.p.staged());
    CHECK(!P.p.Settle(B.data(), 0xFC, SettleKind::kHold).push);

    // Fast full: 100 C forced right before 0x22 = 0xD4.
    CHECK(Emit(P.p.Rebase(C.data(), 0xD4)) == "C3C D80 RAM26:C0 RAM24:C0 C1A D64 D00 C22 DD4 C20");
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
    CHECK(Emit(P.p.Partial(B.data(), 0xFC)) == "RAM26:A0 RAM24:B0 C22 DFC C20");
}

static void TestNoHistory() {
    // Without the history buffers (PSRAM allocation failed) every style writes the caller's image to 0x24 only.
    Frame A(0xA0), B(0xB0);
    Plan P(Style::kFix, /*history=*/false);
    CHECK(!P.p.has_history());
    CHECK(Emit(P.p.Rebase(A.data(), 0xF4)) == "C3C D80 RAM26:A0 RAM24:A0 C22 DF4 C20");
    CHECK(Emit(P.p.Partial(B.data(), 0xFC)) == "RAM24:B0 C22 DFC C20");
    CHECK(Emit(P.p.Settle(B.data(), 0xFC, SettleKind::kRedrive)) == "RAM24:B0 C22 DFC C20");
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
    PanelModel(size_t n, bool pp) : ping_pong(pp), ram24(n, 1), ram26(n, 1), v(n, 1.0) {}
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
        for (size_t i = 0; i < v.size(); i++) {
            const double target = ram24[i] ? 1.0 : 0.0;
            if (!mode2) {
                if (full_runs_partial_ws) Drive(v[i], target, ram24[i] ? kTransition : kHold);
                else v[i] = target;  // a real full refresh: exact
                continue;
            }
            const bool transition = ram26[i] != ram24[i];
            Drive(v[i], target, transition ? kTransition : kHold);
        }
        if (mode2 && ping_pong) ram26 = ram24;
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

int main() {
    TestFix();
    TestLegacy();
    TestNoHistory();
    TestPanelModel();
    printf(g_fail ? "%d FAILED\n" : "all epd_plan tests passed\n", g_fail);
    return g_fail ? 1 : 0;
}
