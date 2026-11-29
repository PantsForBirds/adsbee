// Port of the simulator's traffic scope (src/concepts/wl/draw.js: drawScope, placeTags, drawSymbol, drawOwnship2,
// drawTag, ringDotted; product.js: scopeInfo), concept #5 with the production rules (t-0471, C3-12). Keep in step
// with it: the parity harness (gui/tools/parity/) compares every pixel.
#include "ui_scope.hh"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "ui_draw.hh"
#include "ui_primitives.hh"
#include "ui_text.hh"

#ifdef ESP_PLATFORM
#include "esp_heap_caps.h"
#endif

namespace winglet_ui {

namespace {
constexpr double kPi = 3.141592653589793;
constexpr double kProxNm = 6, kProxFt = 1200;

// the simulator's IRound (half away from zero) on doubles
inline int IRoundD(double v) { return v < 0 ? -(int)std::floor(-v + 0.5) : (int)std::floor(v + 0.5); }

ScopeTerrainFn g_terrain = nullptr;

// Scope storage: one item per aircraft and three orderings. PSRAM on the device (never internal DMA RAM).
struct ScopeStore {
    ScopeItem own[kUiMaxTraffic];   // projected aircraft, D.T.positioned order
    ScopeItem list[kUiMaxTraffic];  // the draw list (declutter A), copied out of own[]
    int ordered[kUiMaxTraffic];     // draw order: farthest first
    int nearest_first[kUiMaxTraffic];
};
ScopeStore* Store() {
    static ScopeStore* s = nullptr;
    if (!s) {
#ifdef ESP_PLATFORM
        s = static_cast<ScopeStore*>(heap_caps_calloc(1, sizeof(ScopeStore), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
#else
        s = static_cast<ScopeStore*>(calloc(1, sizeof(ScopeStore)));
#endif
    }
    return s;
}

void Poly(Canvas& c, const double* xs, const double* ys, int n, uint16_t color) { FillPolygonD(c, xs, ys, n, color); }
void Outline(Canvas& c, const double* xs, const double* ys, int n, uint16_t color) {
    for (int i = 0; i < n; i++) {
        const int j = (i + 1) % n;
        DrawLineClipped(c, IRoundD(xs[i]), IRoundD(ys[i]), IRoundD(xs[j]), IRoundD(ys[j]), color);
    }
}

void RingDotted(Canvas& c, int cx, int cy, int r, int step) {
    const int n = std::max(24, (int)JsRound((2 * kPi * r) / step));
    for (int i = 0; i < n; i++) {
        const double a = ((double)i / n) * 2 * kPi;
        SetPixelSafe(c, (int)JsRound(cx + std::sin(a) * r), (int)JsRound(cy - std::cos(a) * r), kBlack);
    }
}

// tag text of an aircraft on the scope (a fixed station shows the altitude itself)
const char* ScopeTag(char* buf, size_t len, const TrafficItem& x, bool fixed) { return TagText(buf, len, x, fixed); }
int TagWidth(const TrafficItem& x, bool fixed) {
    char s[16];
    return TextW(ScopeTag(s, sizeof s, x, fixed), Role::kS) + (x.trend ? 7 : 0);
}
void DrawTag(Canvas& c, int tx, int ty, const TrafficItem& x, bool fixed) {
    char s[16];
    ScopeTag(s, sizeof s, x, fixed);
    HaloText(c, tx, ty, s, Role::kS);
    if (x.trend) {
        const int ax = tx + TextW(s, Role::kS) + 2;
        FillRectSafe(c, ax - 1, ty, 7, 9, kWhite);
        TrendArrow(c, ax, ty + 1, x.trend);
    }
}

void DrawOwnMark(Canvas& c, const Derived& D, int cx, int cy) {
    if (D.fixed) {  // fixed station: a cross and a 5 px box
        const int d[4][2] = {{-1, 0}, {1, 0}, {0, -1}, {0, 1}};
        for (const auto& o : d) {
            FillRectSafe(c, cx - 6 + o[0], cy + o[1], 13, 1, kWhite);
            FillRectSafe(c, cx + o[0], cy - 6 + o[1], 1, 13, kWhite);
        }
        FillRectSafe(c, cx - 6, cy, 13, 1, kBlack);
        FillRectSafe(c, cx, cy - 6, 1, 13, kBlack);
        Box(c, cx - 2, cy - 2, 5, 5);
    } else {
        DrawOwnship2(c, cx, cy, D.fr->ownship.track_deg);
    }
}

bool SameHex(const ScopeItem& a, const ScopeItem& b, const Derived& D) {
    return !std::strcmp(D.T.all[a.item].t->hex, D.T.all[b.item].t->hex);
}
}  // namespace

void SetScopeTerrainHook(ScopeTerrainFn fn) { g_terrain = fn; }

// ---- symbols ------------------------------------------------------------------------------------------
void DrawSymbol(Canvas& c, int x, int y, double deg, SymKind kind, bool on_ground) {
    if (on_ground) { FillRectSafe(c, x - 2, y - 2, 5, 5, kWhite); Box(c, x - 2, y - 2, 5, 5); return; }
    static const double kArrowX[4] = {0, 4.5, 0, -4.5}, kArrowY[4] = {-6, 5, 2.5, 5};
    static const double kDiamX[4] = {0, 4, 0, -4}, kDiamY[4] = {-5, 0, 5, 0};
    double px[4], py[4];
    if (IsNull(deg)) { for (int i = 0; i < 4; i++) { px[i] = x + kDiamX[i]; py[i] = y + kDiamY[i]; } }
    else RotPts(kArrowX, kArrowY, 4, deg, x, y, px, py);
    if (kind == SymKind::kAlert) {
        DrawRing(c, x, y, 9, 0, kWhite);
        DrawRing(c, x, y, 8, 0, kBlack);
        DrawRing(c, x, y, 7, 0, kBlack);
    }
    static const int kHalo[8][2] = {{-1, 0}, {1, 0}, {0, -1}, {0, 1}, {-1, -1}, {1, 1}, {-1, 1}, {1, -1}};
    for (const auto& o : kHalo) {
        double hx[4], hy[4];
        for (int i = 0; i < 4; i++) { hx[i] = px[i] + o[0]; hy[i] = py[i] + o[1]; }
        Poly(c, hx, hy, 4, kWhite);
    }
    if (kind == SymKind::kOther) { Poly(c, px, py, 4, kWhite); Outline(c, px, py, 4, kBlack); }
    else Poly(c, px, py, 4, kBlack);
}

// Body frame: u towards the right wing, v aft (px): fuselage 2.4 x 16, wing span 17 x 2.2, tail span 9 x 2.2.
static const double kOwnParts[3][3] = {{1.2, -8.5, 7.5}, {8.5, -2.6, -0.4}, {4.5, 5.3, 7.5}};  // half-span, v from, v to
static bool InOwn(double u, double v, double grow) {
    for (const auto& p : kOwnParts)
        if (std::fabs(u) <= p[0] + grow && v >= p[1] - grow && v <= p[2] + grow) return true;
    return false;
}
void DrawOwnship2(Canvas& c, int x, int y, double deg) {
    const double a = ((IsNull(deg) ? 0 : deg) * kPi) / 180, ca = std::cos(a), sa = std::sin(a);
    auto U = [&](double dx, double dy) { return dx * ca + dy * sa; };
    auto V = [&](double dx, double dy) { return -dx * sa + dy * ca; };
    for (int dy = -11; dy <= 11; dy++)
        for (int dx = -11; dx <= 11; dx++)
            if (InOwn(U(dx, dy), V(dx, dy), 1.6)) SetPixelSafe(c, x + dx, y + dy, kWhite);
    for (int dy = -10; dy <= 10; dy++)
        for (int dx = -10; dx <= 10; dx++) {
            int n = 0;
            for (int sy = 0; sy < 4; sy++)
                for (int sx = 0; sx < 4; sx++) {
                    const double px = dx - 0.375 + sx * 0.25, py = dy - 0.375 + sy * 0.25;
                    if (InOwn(U(px, py), V(px, py), 0)) n++;
                }
            if (n >= 7) SetPixelSafe(c, x + dx, y + dy, kBlack);
        }
}

// ---- the scope ----------------------------------------------------------------------------------------
void DrawScope(Canvas& c, const Derived& D, const ScopeOpts& o, ScopeResult& res) {
    res = ScopeResult();
    const UiFrame& fr = *D.fr;
    const auto& os = fr.ownship;
    const int cx = o.cx, cy = o.cy, r = o.r;
    const int ax0 = o.ax0, ay0 = o.ay0, ax1 = o.ax1, ay1 = o.ay1;
    const double px_per_nm = (double)r / o.range_nm;
    res.pos_valid = os.valid;
    res.ownship = {cx - 9, cy - 9, cx + 9, cy + 9};
    if (o.terrain && os.valid && g_terrain) {
        ScopeMapView v{true, (float)os.lat_deg, (float)os.lon_deg, (float)o.range_nm, (float)r, cx, cy};
        g_terrain(c, v);
    }
    // rings: outer and half range, dotted to keep ink (and ghosting) low; N mark
    RingDotted(c, cx, cy, r, 3);
    RingDotted(c, cx, cy, (int)JsRound(r / 2.0), 5);
    HaloText(c, cx, cy - r - 5, "N", Role::kS, Align::kCenter);
    res.furniture[res.num_furniture++] = {cx - 4, cy - r - 5, cx + 4, cy - r + 6};
    {
        char s[16];
        snprintf(s, sizeof s, "%d NM", o.range_nm);
        const int w = TextW(s, Role::kS), lx = cx - (int)JsRound(r * 0.72) - 2;
        const int rx = cx + (int)JsRound(r * 0.72) + 2, ly = cy - (int)JsRound(r * 0.72) - 8;
        ScopeBox b;
        if (lx - w >= ax0 + 1) { HaloText(c, lx, ly, s, Role::kS, Align::kRight); b = {lx - w - 1, ly, lx + 1, ly + 11}; }
        else if (rx + w <= ax1 - 1) { HaloText(c, rx, ly, s, Role::kS, Align::kLeft); b = {rx - 1, ly, rx + w + 1, ly + 11}; }
        else { HaloText(c, ax0 + 2, ay1 - 12, s, Role::kS, Align::kLeft); b = {ax0 + 1, ay1 - 12, ax0 + w + 3, ay1 - 1}; }
        res.furniture[res.num_furniture++] = b;
    }
    if (!os.valid) {
        const int y = cy - 14;
        FillRectSafe(c, cx - 64, y - 3, 129, 34, kWhite);
        Box(c, cx - 64, y - 3, 129, 34);
        Text(c, cx, y, "NO POSITION", Role::kM, kBlack, Align::kCenter);
        char s[32];
        snprintf(s, sizeof s, "%d heard, not placed", fr.num_traffic);
        Text(c, cx, y + 17, s, Role::kS, kBlack, Align::kCenter);
        return;
    }
    ScopeStore* S = Store();
    if (!S) return;
    // project: every aircraft at its true position (trueScale; nothing pushed out of the ownship mark)
    int n_own = 0;
    for (int k = 0; k < D.T.num_positioned; k++) {
        const int i = D.T.positioned[k];
        const TrafficItem& x = D.T.all[i];
        const double px = x.e * px_per_nm, py = -x.n * px_per_nm;
        const double d = JsHypot(px, py);
        if (d > r + 0.5) { if (x.alert) res.offscale++; continue; }
        res.in_range++;
        const int sx = (int)JsRound(cx + px), sy = (int)JsRound(cy + py);
        if (sx < ax0 + 5 || sx > ax1 - 5 || sy < ay0 + 6 || sy > ay1 - 6) { res.in_range--; if (x.alert) res.offscale++; continue; }
        const bool prox = x.dist <= kProxNm && !IsNull(x.rel) && std::fabs(x.rel) <= kProxFt;
        ScopeItem& it = S->own[n_own++];
        it = ScopeItem();
        it.item = i;
        it.sx = (int16_t)sx;
        it.sy = (int16_t)sy;
        it.kind = x.alert ? SymKind::kAlert : prox ? SymKind::kProx : SymKind::kOther;
        it.ground = !x.t->airborne;
        it.relevant = D.T.own_air ? x.t->airborne : true;
    }
    // priority (a set of hex ids): the alerts + the nearest K relevant aircraft
    int n_alert = 0, n_prio = 0;
    auto add_prio = [&](int j) {
        bool known = false;
        for (int q = 0; q < n_own; q++) if (S->own[q].prio && SameHex(S->own[q], S->own[j], D)) { known = true; break; }
        if (!known) n_prio++;
        for (int q = 0; q < n_own; q++) if (SameHex(S->own[q], S->own[j], D)) S->own[q].prio = true;
    };
    for (int j = 0; j < n_own; j++) if (S->own[j].kind == SymKind::kAlert) n_alert++;
    for (int j = 0; j < n_own; j++) if (S->own[j].kind == SymKind::kAlert) add_prio(j);
    for (int j = 0; j < n_own; j++) {
        if (n_prio >= o.k_tags + n_alert) break;
        if (S->own[j].relevant) add_prio(j);
    }
    // declutter A: an aircraft touching a placed one (11 x 11) joins its group ("+n")
    int n = 0;
    for (int j = 0; j < n_own; j++) if (S->own[j].prio) S->list[n++] = S->own[j];
    for (int j = 0; j < n_own; j++) {
        const ScopeItem& x = S->own[j];
        if (x.prio) continue;
        int hit = -1;
        for (int q = 0; q < n; q++)
            if (std::abs(S->list[q].sx - x.sx) < 11 && std::abs(S->list[q].sy - x.sy) < 11) { hit = q; break; }
        if (hit >= 0) {
            S->list[hit].group++;
            res.grouped++;
        } else {
            S->list[n++] = x;
        }
    }
    for (int q = 0; q < n; q++) S->list[q].tagged = S->list[q].prio;
    res.shown = n;
    for (int a = 0; a < n; a++)
        for (int b = 0; b < n; b++)
            if (a != b && std::abs(S->list[a].sx - S->list[b].sx) < 11 && std::abs(S->list[a].sy - S->list[b].sy) < 11) { res.sym_overlap++; break; }
    // draw: the ownship mark FIRST, then the traffic over it, farthest first (the nearest on top)
    for (int q = 0; q < n; q++) S->ordered[q] = q;
    std::stable_sort(S->ordered, S->ordered + n, [&](int a, int b) { return D.T.all[S->list[a].item].dist > D.T.all[S->list[b].item].dist; });
    DrawOwnMark(c, D, cx, cy);
    for (int q = 0; q < n; q++) {
        const ScopeItem& x = S->list[S->ordered[q]];
        DrawSymbol(c, x.sx, x.sy, D.T.all[x.item].t->direction_deg, x.kind, x.ground);
    }
    // tags and counts, nearest first (alerts before all), placed where they hit nothing already placed
    constexpr int kMaxBlocks = 3 + kUiMaxTraffic;
    // (box lists in PSRAM on the device: up to one per aircraft, never on the task stack)
    static ScopeBox* g_blocks = nullptr;
    static ScopeBox* g_used = nullptr;
    if (!g_blocks) {
#ifdef ESP_PLATFORM
        g_blocks = static_cast<ScopeBox*>(heap_caps_calloc(kMaxBlocks, sizeof(ScopeBox), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
        g_used = static_cast<ScopeBox*>(heap_caps_calloc(2 * kUiMaxTraffic, sizeof(ScopeBox), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
#else
        g_blocks = static_cast<ScopeBox*>(calloc(kMaxBlocks, sizeof(ScopeBox)));
        g_used = static_cast<ScopeBox*>(calloc(2 * kUiMaxTraffic, sizeof(ScopeBox)));
#endif
        if (!g_blocks || !g_used) return;
    }
    int nb = 0, nu = 0;
    g_blocks[nb++] = res.ownship;
    for (int f = 0; f < res.num_furniture; f++) g_blocks[nb++] = res.furniture[f];
    for (int q = 0; q < n; q++) g_blocks[nb++] = {S->list[q].sx - 5, S->list[q].sy - 6, S->list[q].sx + 5, S->list[q].sy + 6};
    const int hs = CellH(Role::kS);
    auto hits_any = [&](const ScopeBox& b) {
        for (int u = 0; u < nu; u++) if (BoxesTouch(g_used[u], b)) return true;
        for (int u = 0; u < nb; u++) if (BoxesTouch(g_blocks[u], b)) return true;
        return false;
    };
    for (int q = 0; q < n; q++) S->nearest_first[q] = q;
    std::stable_sort(S->nearest_first, S->nearest_first + n, [&](int a, int b) {
        const TrafficItem& A = D.T.all[S->list[a].item];
        const TrafficItem& B = D.T.all[S->list[b].item];
        if (A.alert != B.alert) return A.alert;
        return A.dist < B.dist;
    });
    int first_relevant = -1;
    for (int q = 0; q < n; q++) if (S->list[S->nearest_first[q]].relevant) { first_relevant = S->nearest_first[q]; break; }
    for (int q = 0; q < n; q++) {
        ScopeItem& x = S->list[S->nearest_first[q]];
        const TrafficItem& t = D.T.all[x.item];
        if (x.tagged && x.relevant) {
            const int tw = TagWidth(t, D.fixed);
            const bool above = (IsNull(t.rel) ? 0 : t.rel) > 0;
            int cand[8][2] = {
                {x.sx - (tw >> 1), above ? x.sy - 7 - hs : x.sy + 8},
                {x.sx - (tw >> 1), above ? x.sy + 8 : x.sy - 7 - hs},
                {x.sx + 8, x.sy - (hs >> 1)},
                {x.sx - 8 - tw, x.sy - (hs >> 1)},
            };
            // a symbol on or beside the ownship mark (or in an alert ring) needs room further out
            const int g = x.kind == SymKind::kAlert ? 11 : 10;
            const int more[4][2] = {{x.sx - (tw >> 1), x.sy - g - hs + 2}, {x.sx - (tw >> 1), x.sy + g},
                                    {x.sx + g + 1, x.sy - (hs >> 1)}, {x.sx - g - 1 - tw, x.sy - (hs >> 1)}};
            for (int k = 0; k < 4; k++) { cand[4 + k][0] = more[k][0]; cand[4 + k][1] = more[k][1]; }
            // the boxes a tag may not cross: its own symbol's box excluded (by its top-left, as the simulator)
            auto blocked = [&](const ScopeBox& b) {
                for (int u = 0; u < nu; u++) if (BoxesTouch(g_used[u], b)) return true;
                for (int u = 0; u < nb; u++)
                    if (!(g_blocks[u].x0 == x.sx - 5 && g_blocks[u].y0 == x.sy - 6) && BoxesTouch(g_blocks[u], b)) return true;
                return false;
            };
            bool pick = false;
            int px = 0, py = 0;
            ScopeBox pb{};
            for (const auto& cd : cand) {
                const ScopeBox b{cd[0], cd[1] + 1, cd[0] + tw - 1, cd[1] + hs - 2};
                if (b.x0 < ax0 + 1 || b.x1 > ax1 - 1 || b.y0 < ay0 + 1 || b.y1 > ay1 - 1) continue;
                if (!blocked(b)) { pick = true; px = cd[0]; py = cd[1]; pb = b; break; }
            }
            if (!pick && S->nearest_first[q] == first_relevant) {  // the nearest always gets its tag
                px = std::max(ax0 + 1, std::min(ax1 - tw, cand[0][0]));
                py = std::max(ay0 + 1, std::min(ay1 - hs, cand[0][1]));
                pb = {px, py + 1, px + tw - 1, py + hs - 2};
                pick = true;
                x.tag_forced = true;
            }
            if (pick) { DrawTag(c, px, py, t, D.fixed); g_used[nu++] = pb; x.has_tag = true; x.tag = pb; }
        }
        if (x.group) {
            char s[8];
            snprintf(s, sizeof s, "+%d", x.group);
            const int gw = TextW(s, Role::kXs);
            const int cand[4][2] = {{x.sx + 6, x.sy + 3}, {x.sx - 6 - gw, x.sy + 3}, {x.sx + 6, x.sy - 10}, {x.sx - 6 - gw, x.sy - 10}};
            for (const auto& cd : cand) {
                const ScopeBox b{cd[0], cd[1], cd[0] + gw - 1, cd[1] + 7};
                if (b.x0 < ax0 || b.x1 > ax1 || b.y0 < ay0 || b.y1 > ay1) continue;
                if (!hits_any(b)) { HaloText(c, cd[0], cd[1], s, Role::kXs); g_used[nu++] = b; x.has_count = true; x.count = b; break; }
            }
        }
    }
    // off-scale alerts: a mark on the outer ring at their bearing (never dropped, C1-11)
    for (int k = 0; k < D.T.num_alerts; k++) {
        const TrafficItem& x = D.T.all[D.T.alerts[k]];
        if (x.dist * px_per_nm <= r) continue;
        const double a = (x.brg * kPi) / 180;
        const double ex = (double)(int)JsRound(cx + std::sin(a) * (r - 4)), ey = (double)(int)JsRound(cy - std::cos(a) * (r - 4));
        static const double tx[3] = {0, 4, -4}, ty[3] = {-5, 3, 3};
        double qx[3], qy[3];
        RotPts(tx, ty, 3, x.brg, ex, ey, qx, qy);
        Poly(c, qx, qy, 3, kBlack);
    }
    res.items = S->list;
    res.num_items = n;
}

// Footer wordings, fullest first (simulator scopeInfoForms, t-0479): the traffic screen draws the first that fits, so
// no count is ever cut. forms[i] gets each wording; returns the number of forms (4).
int ScopeInfoForms(char (*forms)[96], const Derived& D, const Settings& s, const ScopeResult& res) {
    const bool all = !std::strcmp(s.Value(kSetAltband), "ALL");
    char band[32];
    ShowValue(band, sizeof band, s.Value(kSetAltband));
    struct { const char* band_text; const char* outside; bool grouped; } spec[4];
    char alt_band[48];
    snprintf(alt_band, sizeof alt_band, "Altitude %s", band);
    spec[0] = {all ? "All altitudes" : alt_band, "outside the band", true};
    spec[1] = {all ? nullptr : band, "outside the band", true};
    spec[2] = {all ? nullptr : band, "outside", true};
    spec[3] = {all ? nullptr : band, "outside", false};
    for (int f = 0; f < 4; f++) {
        char* buf = forms[f];
        const size_t len = sizeof forms[f];
        buf[0] = 0;
        auto add = [&](const char* p) { const size_t l = strlen(buf); snprintf(buf + l, len - l, "%s%s", l ? ", " : "", p); };
        char part[48];
        if (spec[f].band_text) add(spec[f].band_text);
        if (!res.pos_valid) { snprintf(part, sizeof part, "%d heard", D.fr->num_traffic); add(part); }
        else {
            snprintf(part, sizeof part, "%d in range", res.in_range); add(part);
            if (res.hidden) { snprintf(part, sizeof part, "+%d not drawn", res.hidden); add(part); }
            if (res.grouped && spec[f].grouped) { snprintf(part, sizeof part, "%d grouped", res.grouped); add(part); }
            if (D.T.hidden_band) { snprintf(part, sizeof part, "%d %s", D.T.hidden_band, spec[f].outside); add(part); }
        }
    }
    return 4;
}

}  // namespace winglet_ui
