// Settings (menu -> Settings) and Options (hold OK on a home).
// Port of SHARED_SCREENS.settings / .options (simulator src/concepts/wl/product.js).
// Keys and hints: t-0473 foundation. Drawing: t-0477 (NVS storage: ui_settings_store.cpp).
#include <algorithm>
#include <cstdio>

#include "ui_shell.hh"

namespace winglet_ui {

namespace {
// The settings page and the Options page share one layout: rows of label (x 35) + value right-aligned (x 212), 16 px.
void DrawSettingRows(Ctx& ctx, int y0, int y1, const SettingId* ids, int n, int sel) {
    char vals[kNumSettings][24];
    ListRow lr[kNumSettings];
    for (int i = 0; i < n; i++) {
        lr[i].cells[0] = kSettings[ids[i]].label;
        lr[i].cells[1] = ShowValue(vals[i], sizeof vals[i], ctx.st.settings.Value(ids[i]));
    }
    ListCol cols[2];
    cols[0].x = kMainX0 + 3;
    cols[0].w = 110;
    cols[1].x = kMainX1 - 5;
    cols[1].align = Align::kRight;
    List(*ctx.c, kMainX0, kMainX1 - 2, y0, y1, lr, n, cols, 2, sel, 0, 16);
}

void DrawSettings(Ctx& ctx) {
    const int y = DrawTitle(*ctx.c, "Settings", "OK changes");
    ctx.st.set_sel = std::max(0, std::min((int)kNumSettings - 1, ctx.st.set_sel));
    SettingId ids[kNumSettings];
    for (int i = 0; i < kNumSettings; i++) ids[i] = (SettingId)i;
    DrawSettingRows(ctx, y + 1, 150, ids, kNumSettings, ctx.st.set_sel);
    char foot[64];
    snprintf(foot, sizeof foot, "%s%s", kSettingHelp[ctx.st.set_sel], ctx.st.saved_note ? ". Saved" : "");
    FootInfo(*ctx.c, foot);
}
void HintsSettings(Ctx&, Hints& h) {
    SetHint(h.up, "Prev");
    SetHint(h.ok, "Set");
    SetHint(h.down, "Next");
    SetHint(h.back, "Done");
}
void KeySettings(Ctx& ctx, Key k) {
    UiState& st = ctx.st;
    if (k == Key::kUp) st.set_sel = std::max(0, st.set_sel - 1);
    else if (k == Key::kDown) st.set_sel = std::min((int)kNumSettings - 1, st.set_sel + 1);
    else if (k == Key::kOk) {
        const SettingId id = (SettingId)st.set_sel;
        st.settings.Cycle(id);
        ctx.nav.SettingChanged(id);
    } else if (k == Key::kBack) ctx.nav.Back();
}

void DrawOptions(Ctx& ctx) {
    SettingId ids[3];
    const int n = OptionsOf(ctx.D.mode, ids);
    const int y = DrawTitle(*ctx.c, "Options", "OK changes");
    ctx.st.opt_sel = std::max(0, std::min(n - 1, ctx.st.opt_sel));
    DrawSettingRows(ctx, y + 1, y + n * 16, ids, n, ctx.st.opt_sel);
    FootInfo(*ctx.c, kSettingHelp[ids[ctx.st.opt_sel]]);
}
void KeyOptions(Ctx& ctx, Key k) {
    UiState& st = ctx.st;
    SettingId ids[3];
    const int n = OptionsOf(ctx.D.mode, ids);
    if (k == Key::kUp) st.opt_sel = std::max(0, st.opt_sel - 1);
    else if (k == Key::kDown) st.opt_sel = std::min(n - 1, st.opt_sel + 1);
    else if (k == Key::kOk) {
        st.settings.Cycle(ids[st.opt_sel]);
        ctx.nav.SettingChanged(ids[st.opt_sel]);
    } else if (k == Key::kBack) ctx.nav.Back();
}
}  // namespace

const ScreenDef kSettingsScreen = {DrawSettings, HintsSettings, KeySettings};
const ScreenDef kOptionsScreen = {DrawOptions, HintsSettings, KeyOptions};

}  // namespace winglet_ui
