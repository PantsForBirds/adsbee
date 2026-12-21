// Menu (Back on a home, or hold Back): C3-6 with the row affordance (chevron on every row that opens a page).
// Port of SHARED_SCREENS.menu + menuRows() (simulator src/concepts/wl/product.js, prod rules). Foundation (t-0473).
#include <algorithm>
#include <cstdio>

#include "ui_shell.hh"

namespace winglet_ui {

namespace {
struct MenuRow {
    ScreenId id;
    const char* label;
    char right[16];
    bool enabled;
};
int MenuRows(const Ctx& ctx, MenuRow* rows) {
    int n = 0;
    auto page = [&](ScreenId id, const char* label, const char* right, bool enabled) {
        rows[n].id = id;
        rows[n].label = label;
        snprintf(rows[n].right, sizeof rows[n].right, "%s", right);
        rows[n].enabled = enabled;
        n++;
    };
    char cnt[16];
    snprintf(cnt, sizeof cnt, "%d", ctx.D.fr->num_traffic);
    switch (ctx.D.mode) {
        case Mode::kCockpit:
            // backup attitude first: the emergency page is Back, OK from the home (2 presses)
            page(ScreenId::kAtt, "Backup attitude", ctx.D.ahrs_ok ? "" : "Not valid", ctx.D.ahrs_ok);
            page(ScreenId::kTraffic, "Traffic", "Home", true);
            page(ScreenId::kStatus, "Status", "", true);
            page(ScreenId::kGlist, "Aircraft list", cnt, true);
            break;
        case Mode::kGround:
            page(ScreenId::kGsum, "Summary", "Home", true);
            page(ScreenId::kGlist, "Aircraft list", cnt, true);
            page(ScreenId::kTraffic, "Traffic map", "", true);
            break;
        default:
            page(ScreenId::kFeeder, "Feeder status", "Home", true);
            page(ScreenId::kFinfo, "Feeder details", "IP", true);
            page(ScreenId::kGlist, "Aircraft list", cnt, true);
            break;
    }
    char pages[16];
    snprintf(pages, sizeof pages, "%d pages", kDiagPages);
    page(ScreenId::kDiag, "Diagnostics", pages, true);
    page(ScreenId::kSettings, "Settings", "", true);
    return n;
}
int ClampSel(int n, int i) { return std::max(0, std::min(n - 1, i)); }

void Draw(Ctx& ctx) {
    Canvas& c = *ctx.c;
    MenuRow rows[8];
    const int n = MenuRows(ctx, rows);
    ctx.st.menu_sel = ClampSel(n, ctx.st.menu_sel);
    char mode[24], right[32];
    snprintf(right, sizeof right, "Mode: %s", ShowValue(mode, sizeof mode, ctx.st.settings.Value(kSetMode)));
    const int y = DrawTitle(c, "Menu", right);
    ListRow lr[8];
    for (int i = 0; i < n; i++) {
        lr[i].cells[0] = rows[i].label;
        lr[i].cells[1] = rows[i].right;
        lr[i].chev = rows[i].enabled;
    }
    ListCol cols[2];
    cols[0].x = kMainX0 + 3;
    cols[0].w = 120;
    cols[1].x = kMainX1 - 5;
    cols[1].align = Align::kRight;
    cols[1].chev_x = kMainX1 - 13;
    ctx.st.menu_top = List(c, kMainX0, kMainX1 - 2, y + 1, kFootY - 3, lr, n, cols, 2, ctx.st.menu_sel, ctx.st.menu_top, 14);
    FootInfo(c, rows[ctx.st.menu_sel].enabled ? "OK: open.  Back: close the menu" : "Not available: AHRS not valid");
}
void GetHints(Ctx& ctx, Hints& h) {
    MenuRow rows[8];
    const int n = MenuRows(ctx, rows);
    const MenuRow& r = rows[ClampSel(n, ctx.st.menu_sel)];
    SetHint(h.up, "Prev");
    if (r.enabled) SetHint(h.ok, "Open");
    SetHint(h.down, "Next");
    SetHint(h.back, "Close");
}
void OnKey(Ctx& ctx, Key k) {
    MenuRow rows[8];
    const int n = MenuRows(ctx, rows);
    UiState& st = ctx.st;
    if (k == Key::kUp) st.menu_sel = st.menu_sel - 1 >= 0 ? st.menu_sel - 1 : st.menu_sel;
    else if (k == Key::kDown) st.menu_sel = st.menu_sel + 1 < n ? st.menu_sel + 1 : st.menu_sel;
    else if (k == Key::kOk) {
        const MenuRow& r = rows[ClampSel(n, st.menu_sel)];
        if (r.enabled) {
            if (r.id == ScreenId::kDiag) { st.diag_page = 0; st.gnss_detail = false; }
            if (r.id == ScreenId::kGlist) { st.list_sel = 0; st.list_top = 0; }
            ctx.nav.OpenFromMenu(r.id);
        }
    } else if (k == Key::kBack) ctx.nav.Back();
}
}  // namespace

const ScreenDef kMenuScreen = {Draw, GetHints, OnKey};

}  // namespace winglet_ui
