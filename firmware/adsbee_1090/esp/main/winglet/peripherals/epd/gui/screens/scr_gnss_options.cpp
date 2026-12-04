// GNSS options (hold OK on the GNSS diagnostics page), the clear-assist-data confirm and its result (t-0533).
// Port of SHARED_SCREENS.gopts / .gclear / .gresult (simulator src/concepts/wl/product.js).
#include <algorithm>
#include <cstdio>

#include "ui_shell.hh"

namespace winglet_ui {

namespace {

struct GnssOption {
    const char* label;
    ScreenId screen;
    const char* help;
};
// One action for now; the list leaves room for more.
constexpr GnssOption kGnssOptions[] = {{"Clear assist data", ScreenId::kGclear, "Saved satellite data: next fix slower"}};
constexpr int kNumGnssOptions = sizeof kGnssOptions / sizeof kGnssOptions[0];
constexpr double kGnssClearTimeoutS = 15;  // no answer from the RP2040 (request lost): say so

void DrawGopts(Ctx& ctx) {
    Canvas& c = *ctx.c;
    const int y = DrawTitle(c, "GNSS options", "");
    ctx.st.gnss_opt_sel = std::max(0, std::min(kNumGnssOptions - 1, ctx.st.gnss_opt_sel));
    ListRow lr[kNumGnssOptions];
    for (int i = 0; i < kNumGnssOptions; i++) {
        lr[i].cells[0] = kGnssOptions[i].label;
        lr[i].cells[1] = "";
    }
    ListCol cols[2];
    cols[0].x = kMainX0 + 3;
    cols[0].w = 170;
    cols[1].x = kMainX1 - 5;
    cols[1].align = Align::kRight;
    List(c, kMainX0, kMainX1 - 2, y + 1, y + kNumGnssOptions * 16, lr, kNumGnssOptions, cols, 2, ctx.st.gnss_opt_sel, 0, 16);
    FootInfo(c, kGnssOptions[ctx.st.gnss_opt_sel].help);
}
void HintsGopts(Ctx&, Hints& h) {
    if (kNumGnssOptions > 1) SetHint(h.up, "Prev");
    SetHint(h.ok, "Open");
    if (kNumGnssOptions > 1) SetHint(h.down, "Next");
    SetHint(h.back, "Back");
}
void KeyGopts(Ctx& ctx, Key k) {
    UiState& st = ctx.st;
    if (k == Key::kUp && kNumGnssOptions > 1) st.gnss_opt_sel = std::max(0, st.gnss_opt_sel - 1);
    else if (k == Key::kDown && kNumGnssOptions > 1) st.gnss_opt_sel = std::min(kNumGnssOptions - 1, st.gnss_opt_sel + 1);
    else if (k == Key::kOk) ctx.nav.Go(kGnssOptions[st.gnss_opt_sel].screen);
    else if (k == Key::kBack) ctx.nav.Back();
}

// The confirm: nothing destructive on a single press from the page.
void DrawGclear(Ctx& ctx) {
    Canvas& c = *ctx.c;
    const int y = DrawTitle(c, "Clear assist data", "");
    const int cx = (kMainX0 + kMainX1) >> 1;
    Text(c, cx, y + 30, "Clear saved satellite data?", Role::kS, kBlack, Align::kCenter);
    Text(c, cx, y + 48, "The next fix will take longer.", Role::kS, kBlack, Align::kCenter);
    FootInfo(c, "OK: clear.  Back: cancel");
}
void HintsGclear(Ctx&, Hints& h) {
    SetHint(h.ok, "Clear");
    SetHint(h.back, "Cancel");
}
void KeyGclear(Ctx& ctx, Key k) {
    UiState& st = ctx.st;
    if (k == Key::kOk) {
        st.gnss_clear_id = (uint8_t)(st.gnss_clear_id % 255 + 1);  // 1..255, echoed by the RP2040 with the result
        st.gnss_clear_t = ctx.D.fr->t_unix;
        if (ctx.nav.actions()) ctx.nav.actions()->GnssClearAssist(st.gnss_clear_id);
        st.screen = ScreenId::kGresult;  // replaces the confirm: Back from the result = the page
        st.full = true;
    } else if (k == Key::kBack) ctx.nav.Back();
}

// 1 cleared, 2 no answer, 0 still waiting (the simulator's gnssClearResult)
int ClearResult(const Ctx& ctx) {
    const UiFrame& fr = *ctx.D.fr;
    const GnssDiag& g = fr.gnss_diag.d;
    if (fr.gnss_diag.valid && g.assist_clear_id == ctx.st.gnss_clear_id && g.assist_clear_result)
        return g.assist_clear_result == GnssDiag::kAssistCleared ? 1 : 2;
    return fr.t_unix - ctx.st.gnss_clear_t >= kGnssClearTimeoutS ? 2 : 0;
}
void DrawGresult(Ctx& ctx) {
    Canvas& c = *ctx.c;
    const int y = DrawTitle(c, "Clear assist data", "");
    const int cx = (kMainX0 + kMainX1) >> 1;
    const int r = ClearResult(ctx);
    Text(c, cx, y + 30, r == 1 ? "Cleared, restarting receiver" : r == 2 ? "Receiver did not answer" : "Clearing...",
         Role::kS, kBlack, Align::kCenter);
    if (r == 1) Text(c, cx, y + 48, "The next fix will take longer.", Role::kS, kBlack, Align::kCenter);
    FootInfo(c, "");
}
void HintsGresult(Ctx&, Hints& h) { SetHint(h.back, "Done"); }
void KeyGresult(Ctx& ctx, Key k) {
    if (k != Key::kBack) return;
    if (ctx.st.depth) ctx.st.depth--;  // past the options, to the page
    ctx.nav.Back();
}

}  // namespace

const ScreenDef kGoptsScreen = {DrawGopts, HintsGopts, KeyGopts};
const ScreenDef kGclearScreen = {DrawGclear, HintsGclear, KeyGclear};
const ScreenDef kGresultScreen = {DrawGresult, HintsGresult, KeyGresult};

}  // namespace winglet_ui
