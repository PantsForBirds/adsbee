// Port of the simulator's src/concepts/wl/draw.js (frame, widgets, nearest line). Keep in step with it:
// the parity harness (gui/tools/parity/) compares every pixel.
#include "ui_draw.hh"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

#include "ui_primitives.hh"

namespace winglet_ui {

static constexpr double kPi = 3.141592653589793;

// ---- basic shapes ----------------------------------------------------------------------------------
void HLine(Canvas& c, int x0, int x1, int y, uint16_t color) { FillRectSafe(c, std::min(x0, x1), y, std::abs(x1 - x0) + 1, 1, color); }
void VLine(Canvas& c, int x, int y0, int y1, uint16_t color) { FillRectSafe(c, x, std::min(y0, y1), 1, std::abs(y1 - y0) + 1, color); }
void Dotted(Canvas& c, int x, int y0, int y1, int step) {
    for (int y = y0; y <= y1; y += step) SetPixelSafe(c, x, y, kBlack);
}
void DottedH(Canvas& c, int x0, int x1, int y, int step) {
    for (int x = x0; x <= x1; x += step) SetPixelSafe(c, x, y, kBlack);
}
void Box(Canvas& c, int x, int y, int w, int h, uint16_t color) {
    HLine(c, x, x + w - 1, y, color);
    HLine(c, x, x + w - 1, y + h - 1, color);
    VLine(c, x, y, y + h - 1, color);
    VLine(c, x + w - 1, y, y + h - 1, color);
}
int HaloText(Canvas& c, int x, int y, const char* s, Role r, Align a, uint16_t ink) {
    const uint16_t bg = ink == kBlack ? kWhite : kBlack;
    for (int oy = -1; oy <= 1; oy++)
        for (int ox = -1; ox <= 1; ox++)
            if (ox || oy) Text(c, x + ox, y + oy, s, r, bg, a);
    return Text(c, x, y, s, r, ink, a);
}
int TrendArrow(Canvas& c, int x, int y, int dir, uint16_t color) {
    if (!dir) return 0;
    VLine(c, x + 2, y, y + 6, color);
    if (dir > 0) { HLine(c, x + 1, x + 3, y + 1, color); HLine(c, x, x + 4, y + 2, color); }
    else { HLine(c, x + 1, x + 3, y + 5, color); HLine(c, x, x + 4, y + 4, color); }
    return 6;
}

void FillPolygonD(Canvas& c, const double* xs, const double* ys, int n, uint16_t color) {
    if (n < 3) return;
    double mn = ys[0], mx = ys[0];
    for (int i = 1; i < n; i++) { mn = std::min(mn, ys[i]); mx = std::max(mx, ys[i]); }
    if (!(mn < c.height()) || !(mx >= 0)) return;  // off-canvas or NaN
    int y0 = mn < 0 ? 0 : (int)std::floor(mn), y1 = mx >= c.height() ? c.height() - 1 : (int)std::ceil(mx);
    for (int y = y0; y <= y1; y++) {
        const double yc = (double)(float)(y + 0.5);
        double xc[8];
        int nx = 0;
        for (int i = 0; i < n && nx < 8; i++) {
            const int j = (i + 1) % n;
            const double yi = ys[i], yj = ys[j];
            if ((yi <= yc && yj > yc) || (yj <= yc && yi > yc)) {
                const double t = (double)(float)((double)(float)(yc - yi) / (double)(float)(yj - yi));
                xc[nx++] = (double)(float)(xs[i] + (double)(float)(t * (double)(float)(xs[j] - xs[i])));
            }
        }
        std::sort(xc, xc + nx);
        for (int i = 0; i + 1 < nx; i += 2) {
            // Clipped to the canvas (t-0532): a crossing far off-canvas used to cost one call per pixel of span.
            const double fa = std::max(xc[i] - 0.5, -1.0), fb = std::min(xc[i + 1] - 0.5, (double)c.width());
            if (!(fa <= fb)) continue;
            const int xa = (int)std::ceil(fa), xb = (int)std::floor(fb);
            for (int x = xa; x <= xb; x++) SetPixelSafe(c, x, y, color);
        }
    }
}

void RotPts(const double* px, const double* py, int n, double deg, double cx, double cy, double* ox, double* oy) {
    const double a = (deg * kPi) / 180, ca = std::cos(a), sa = std::sin(a);
    for (int i = 0; i < n; i++) {
        ox[i] = cx + px[i] * ca - py[i] * sa;
        oy[i] = cy + px[i] * sa + py[i] * ca;
    }
}

void Chevron(Canvas& c, int x, int yc, uint16_t color) {
    for (int dy = -3; dy <= 3; dy++) {
        const int k = 3 - std::abs(dy);
        SetPixelSafe(c, x + k, yc + dy, color);
        SetPixelSafe(c, x + k - 1, yc + dy, color);
    }
}

// ---- the screen frame -------------------------------------------------------------------------------
static void StatusWord(Canvas& c, int yc, const Row& r) {
    const int hs = CellH(Role::kS);
    const int y = yc - (hs >> 1);
    char s[16];
    Fit(s, sizeof s, r.word, Role::kS, kColumnW);  // every word fits; Fit is only a guard
    if (r.level == Level::kWarning) {
        FillRectSafe(c, 0, y - 1, 31, hs + 2, kBlack);  // x 0-30 (t-0472)
        Text(c, 15, y, s, Role::kS, kWhite, Align::kCenter);
    } else {
        Text(c, 15, y, s, Role::kS, kBlack, Align::kCenter);
        if (r.level == Level::kCaution) Box(c, 0, y - 2, 31, hs + 3);
    }
}
void DrawStatusColumn(Canvas& c, const Derived& D) {
    FillRectSafe(c, 0, 0, kColX1 + 1, kH, kWhite);
    Dotted(c, 30, 2, kH - 3);
    for (int i = 0; i < 5; i++) StatusWord(c, kPortRowY[i], D.rows[i]);
    StatusWord(c, 147, D.power);
    if (D.power.short_[0]) {
        char s[16];
        Text(c, 15, 154, Fit(s, sizeof s, D.power.short_, Role::kS, kColumnW), Role::kS, kBlack, Align::kCenter);
    }
    HLine(c, 1, 28, kFootY - 1);
    Text(c, 15, kFootY, D.clock, Role::kS, kBlack, Align::kCenter);
}

void DrawHints(Canvas& c, const Hints& h) {
    FillRectSafe(c, kHintX0 - 1, 0, kW - kHintX0 + 1, kH, kWhite);
    Dotted(c, kHintX0 - 1, 2, kH - 3);
    const int R = kW - 3;
    const int hs = CellH(Role::kS);
    if (h.up.on) {
        Text(c, R, kKeyRowY[0] - (hs >> 1), h.up.w, Role::kS, kBlack, Align::kRight);
        if (h.up.sub[0]) Text(c, R, kKeyRowY[0] + 7, h.up.sub, Role::kS, kBlack, Align::kRight);
    }
    if (h.ok.on) {
        if (h.ok.w[0]) Text(c, R, kKeyRowY[1] - (hs >> 1), h.ok.w, Role::kS, kBlack, Align::kRight);
        if (h.ok.hold[0]) {
            Text(c, R, kKeyRowY[1] + 8, "Hold:", Role::kS, kBlack, Align::kRight);
            Text(c, R, kKeyRowY[1] + 19, h.ok.hold, Role::kS, kBlack, Align::kRight);
        }
    }
    if (h.down.on) {
        if (h.down.sub[0]) Text(c, R, kKeyRowY[2] - (hs >> 1) - 12, h.down.sub, Role::kS, kBlack, Align::kRight);
        Text(c, R, kKeyRowY[2] - (hs >> 1), h.down.w, Role::kS, kBlack, Align::kRight);
    }
    if (h.back.on) {
        HLine(c, kHintX0 + 1, kW - 2, kFootY - 1);
        Text(c, R, kFootY + 0, h.back.w, Role::kS, kBlack, Align::kRight);
    }
}

int DrawBanner(Canvas& c, const Derived& D, int x0, int x1) {
    if (D.warning < 0) return 0;
    const Alert& a = D.alerts[D.warning];
    const int h = CellH(Role::kS) + 3;
    FillRectSafe(c, x0, 0, x1 - x0 + 1, h, kBlack);
    char s[64];
    Text(c, x0 + 3, 2, Fit(s, sizeof s, a.text, Role::kS, x1 - x0 - 6), Role::kS, kWhite);
    if (D.sounding) {
        FillRectSafe(c, x0, h, x1 - x0 + 1, 12, kBlack);
        Text(c, (x0 + x1) >> 1, h, "Any key silences", Role::kS, kWhite, Align::kCenter);
        return h + 12;
    }
    return h;
}

int DrawTitle(Canvas& c, const char* title, const char* right, int y, int x0, int x1) {
    const bool has_right = right && *right;
    char s[64];
    Text(c, x0 + 1, y + 1, Fit(s, sizeof s, title, Role::kS, x1 - x0 - (has_right ? TextW(right, Role::kS) + 6 : 0)), Role::kS, kBlack);
    if (has_right) Text(c, x1, y + 1, right, Role::kS, kBlack, Align::kRight);
    HLine(c, x0, x1, y + CellH(Role::kS) + 2);
    return y + CellH(Role::kS) + 4;
}

int Field(Canvas& c, int x, int y, const char* label, const char* value, Role role, const char* unit) {
    Text(c, x, y, label, Role::kS, kBlack);
    const int w = Text(c, x, y + 10, value ? value : "--", role, kBlack);
    if (unit && value && std::strcmp(value, "--")) Text(c, x + w + 2, y + 10 + CellH(role) - 12, unit, Role::kS, kBlack);
    return w;
}

void Kv(Canvas& c, int x0, int x1, int y, const char* label, const char* value, Role role) {
    Text(c, x0, y + (CellH(role) - 12), label, Role::kS, kBlack);
    char s[64];
    Text(c, x1, y, Fit(s, sizeof s, value ? value : "--", role, x1 - x0 - TextW(label, Role::kS) - 6), role, kBlack, Align::kRight);
}

void FootInfo(Canvas& c, const char* s, int x0, int x1) {
    char b[96];
    Text(c, x0, kFootY, Fit(b, sizeof b, s, Role::kS, x1 - x0), Role::kS, kBlack);
}

// ---- graphs -----------------------------------------------------------------------------------------
void Spark(Canvas& c, int x, int y, int w, int h, const double* series, int n, const SparkOpts& o) {
    Text(c, x, y, o.label, Role::kS, kBlack);
    if (o.value) Text(c, x + w - 1, y, o.value, Role::kS, kBlack, Align::kRight);
    const int gy0 = y + 12, gy1 = y + h - 11, gh = gy1 - gy0;
    HLine(c, x, x + w - 1, gy1);
    VLine(c, x, gy0, gy1);
    int nvals = 0;
    double vmax = 1;  // Math.max(...vals, 1)
    for (int i = 0; i < n; i++)
        if (!IsNull(series[i])) { nvals++; vmax = std::max(vmax, series[i]); }
    const double top = std::max(1.0, IsNull(o.max) ? vmax : o.max);
    for (int yy = gy0; yy < gy1; yy += 4) SetPixelSafe(c, x + 1, yy, kBlack);
    if (nvals) {
        const double dx = n > 1 ? (double)(w - 3) / (n - 1) : 0;
        bool have_p = false;
        int px = 0, py = 0;
        for (int i = 0; i < n; i++) {
            const double v = series[i];
            if (IsNull(v)) { have_p = false; continue; }
            const int X = (int)JsRound(x + 2 + i * dx), Y = (int)JsRound(gy1 - 1 - (std::min(v, top) / top) * (gh - 2));
            if (o.fill)
                for (int yy = Y + 2; yy < gy1; yy += 2) SetPixelSafe(c, X, yy, kBlack);
            if (have_p) DrawLineClipped(c, px, py, X, Y, kBlack);
            else SetPixelSafe(c, X, Y, kBlack);
            px = X; py = Y; have_p = true;
        }
        if (!o.value) {
            char m[24];
            snprintf(m, sizeof m, "Max %.0f", JsRound(top));
            HaloText(c, x + 4, gy0 + 1, m, Role::kS);
        }
    } else {
        Text(c, x + (w >> 1), gy0 + (gh >> 1) - 5, "Collecting", Role::kS, kBlack, Align::kCenter);
    }
    Text(c, x, gy1 + 1, o.span_text ? o.span_text : "", Role::kS, kBlack);
    Text(c, x + w - 1, gy1 + 1, o.now_text, Role::kS, kBlack, Align::kRight);
}

void Bar(Canvas& c, int x, int y, int w, int h, double frac) {
    Box(c, x, y, w, h);
    const double f = std::max(0.0, std::min(1.0, IsNull(frac) ? 0.0 : frac));
    FillRectSafe(c, x + 2, y + 2, (int)JsRound((w - 4) * f), h - 4, kBlack);
}

// ---- lists ------------------------------------------------------------------------------------------
int List(Canvas& c, int x0, int x1, int y0, int y1, const ListRow* rows, int n_rows, const ListCol* cols, int ncols, int sel,
         int top, int row_h) {
    const int n = std::max(1, (y1 - y0 + 1) / row_h);
    if (sel >= 0) {
        if (sel < top) top = sel;
        if (sel >= top + n) top = sel - n + 1;
    }
    top = std::max(0, std::min(top, std::max(0, n_rows - n)));
    for (int i = 0; i < n && top + i < n_rows; i++) {
        const ListRow& r = rows[top + i];
        const int y = y0 + i * row_h;
        const bool on = top + i == sel;
        if (on) FillRectSafe(c, x0, y, x1 - x0 + 1, row_h, kBlack);
        const uint16_t ink = on ? kWhite : kBlack;
        if (r.chev) Chevron(c, x1 - 6, y + (row_h >> 1), ink);
        for (int k = 0; k < kListMaxCells; k++) {
            if (k >= ncols || !r.cells[k]) continue;
            const ListCol& col = cols[k];
            const int cx = (r.chev && col.chev_x != -10000) ? col.chev_x : col.x;
            // a cell that does not fit its column in S drops to the pixel font (XS) before anything is cut (t-0479)
            char s[64];
            const Role rs[2] = {col.role, Role::kXs};
            const Role role = FitRole(s, sizeof s, r.cells[k], rs, col.role == Role::kS ? 2 : 1, col.w);
            Text(c, cx, y + ((row_h - CellH(role)) >> 1) + (role == Role::kXs ? 1 : 0), s, role, ink, col.align);
        }
    }
    if (n_rows > n) {  // scroll mark
        const int th = std::max(6, (int)JsRound((double)((y1 - y0) * n) / n_rows));
        const int ty = y0 + (int)JsRound((double)((y1 - y0 - th) * top) / std::max(1, n_rows - n));
        FillRectSafe(c, x1 + 1, ty, 1, th, kBlack);
    }
    return top;
}

// ---- nearest traffic ----------------------------------------------------------------------------------
const char* TagText(char* buf, size_t len, const TrafficItem& x, bool fixed) {
    if (!x.t->airborne) { snprintf(buf, len, "GND"); return buf; }
    if (fixed) {
        const double a = IsNull(x.t->baro_alt_ft) ? x.t->gnss_alt_ft : x.t->baro_alt_ft;
        if (IsNull(a)) snprintf(buf, len, "--");
        else snprintf(buf, len, "%03.0f", std::max(0.0, JsRound(a / 100)));
        return buf;
    }
    return RelAltTag(buf, len, x.rel);
}

void NearestTextOf(const Derived& D, NearestText& out) {
    out = NearestText();
    if (!D.fr->ownship.valid && !D.fixed) { snprintf(out.s, sizeof out.s, "-- (NO POSITION)"); return; }
    if (D.T.nearest < 0) { snprintf(out.s, sizeof out.s, "none placed"); return; }
    const TrafficItem& x = D.T.all[D.T.nearest];
    char a[16], b[16];
    out.has_item = true;
    CallsignOf(out.cs, sizeof out.cs, *x.t);
    if (D.fixed) {
        char alt[24];
        if (x.t->airborne) {
            const double al = IsNull(x.t->baro_alt_ft) ? x.t->gnss_alt_ft : x.t->baro_alt_ft;
            snprintf(alt, sizeof alt, "%s ft", FmtFt(b, sizeof b, al));
        } else snprintf(alt, sizeof alt, "GND");
        snprintf(out.s, sizeof out.s, "%s NM  %03.0f deg  %s", FmtNm(a, sizeof a, x.dist), JsRound(x.brg), alt);
        out.trend = 0;
        return;
    }
    snprintf(out.s, sizeof out.s, "%s NM  %d o'clock  %s", FmtNm(a, sizeof a, x.dist), ClockPos(x.brg, D.fr->ownship.track_deg),
             TagText(b, sizeof b, x, false));
    out.trend = x.t->airborne ? x.trend : 0;
}

void DrawNearestLine(Canvas& c, const Derived& D, int x0, int x1, int y, const char* prefix) {
    NearestText n;
    NearestTextOf(D, n);
    int w = Text(c, x0, y, prefix, Role::kS, kBlack);
    w += 1;
    char s[64];
    const int tw = Text(c, x0 + w, y, Fit(s, sizeof s, n.s, Role::kS, x1 - x0 - w), Role::kS, kBlack);
    int xx = x0 + w + tw + 2;
    if (n.has_item && n.trend) { TrendArrow(c, xx, y + 1, n.trend); xx += 8; }
    if (n.cs[0] && xx + TextW(n.cs, Role::kS) + 4 < x1) Text(c, x1, y, n.cs, Role::kS, kBlack, Align::kRight);
}

}  // namespace winglet_ui
