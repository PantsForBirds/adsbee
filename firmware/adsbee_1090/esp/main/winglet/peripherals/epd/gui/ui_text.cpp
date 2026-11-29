#include "ui_text.hh"

#include <cstdio>
#include <cstring>

#include "ui_primitives.hh"

namespace winglet_ui {

const pFONT& FaceOf(Role r) {
    switch (r) {
        case Role::kXs: return spleen5_px;
        case Role::kS: return inter_S;
        case Role::kM: return inter_M;
        default: return inter_L;  // kL, kXl
    }
}
int CellH(Role r) {
    static const int kCell[] = {10, 12, 16, 20, 24};
    return kCell[(int)r];
}
int CapTop(Role r) {
    static const int kCap[] = {1, 1, 2, 2, 3};
    return kCap[(int)r];
}

static int KernOf(const pFONT& f, int a, int b) {
    int lo = 0, hi = (int)f.num_kern - 1;
    while (lo <= hi) {
        const int mid = (lo + hi) / 2;
        const pKernPair& k = f.kern[mid];
        const int c = k.left != a ? (int)k.left - a : (int)k.right - b;
        if (c == 0) return k.dx;
        if (c < 0) lo = mid + 1; else hi = mid - 1;
    }
    return 0;
}

int TextWidthP(const char* s, const pFONT& f) {
    int t = 0, prev = -1;
    for (const char* p = s; *p; p++) {
        const int code = (unsigned char)*p, g = code - f.first;
        if (prev >= 0 && f.kern) t += KernOf(f, prev, code);
        if (g >= 0 && g < f.count) t += f.adv ? f.adv[g] : f.widths[g];
        prev = code;
    }
    return t;
}

static int GlyphP(Canvas& c, const pFONT& f, int code, int ox, int oy, uint16_t color) {
    const int g = code - f.first;
    if (g < 0 || g >= f.count) return 0;
    const int w = f.widths[g], bpr = (w + 7) / 8, base = f.offsets[g], x0 = ox + (f.xo ? f.xo[g] : 0);
    for (int r = 0; r < f.height; r++)
        for (int b = 0; b < bpr; b++) {
            const uint8_t byte = f.data[base + r * bpr + b];
            if (!byte) continue;
            for (int bit = 0; bit < 8; bit++) {
                const int cp = b * 8 + bit;
                if (cp >= w) break;
                if (byte & (0x80 >> bit)) SetPixelSafe(c, x0 + cp, oy + r, color);
            }
        }
    return f.adv ? f.adv[g] : w;
}

void DrawTextP(Canvas& c, int x, int y_top, const char* s, const pFONT& f, uint16_t color, Align a) {
    const int tot = TextWidthP(s, f);
    int sx = a == Align::kCenter ? x - (tot >> 1) : a == Align::kRight ? x - tot : x;
    int prev = -1;
    for (const char* p = s; *p; p++) {
        const int code = (unsigned char)*p;
        if (prev >= 0 && f.kern) sx += KernOf(f, prev, code);
        sx += GlyphP(c, f, code, sx, y_top, color);
        prev = code;
    }
}

int TextW(const char* s, Role r) { return s ? TextWidthP(s, FaceOf(r)) : 0; }

int Text(Canvas& c, int x, int y, const char* s, Role r, uint16_t color, Align a) {
    if (!s || !*s) return 0;
    const pFONT& f = FaceOf(r);
    const int top = (int)f.ascent - (int)f.cap_height;
    DrawTextP(c, x, y + CapTop(r) - top, s, f, color, a);
    return TextWidthP(s, f);
}

void (*g_fit_cut_hook)(const char* in, const char* out, Role role, int max_w) = nullptr;

const char* Fit(char* out, size_t len, const char* s, Role r, int max_w) {
    snprintf(out, len, "%s", s ? s : "");
    if (TextW(out, r) <= max_w) return out;
    // the simulator: while (s.length > 1 && w(s + CUT_MARK) > maxW) s = s.slice(0, -1); s += CUT_MARK
    const size_t mark = std::strlen(kCutMark);
    size_t n = std::strlen(out);
    char tmp[160];
    for (;;) {
        snprintf(tmp, sizeof tmp, "%.*s%s", (int)n, out, kCutMark);
        if (n <= 1 || TextW(tmp, r) <= max_w) break;
        n--;
    }
    if (n + mark + 1 <= len) snprintf(out + n, len - n, "%s", kCutMark);
    else out[n] = 0;
    if (g_fit_cut_hook) g_fit_cut_hook(s ? s : "", out, r, max_w);
    return out;
}

Role FitRole(char* out, size_t len, const char* s, const Role* roles, int n, int max_w) {
    for (int i = 0; i < n; i++)
        if (TextW(s ? s : "", roles[i]) <= max_w) { snprintf(out, len, "%s", s ? s : ""); return roles[i]; }
    Fit(out, len, s, roles[n - 1], max_w);
    return roles[n - 1];
}

const char* FitFirst(char* out, size_t len, const char* const* cands, int n, Role r, int max_w) {
    for (int i = 0; i < n; i++)
        if (TextW(cands[i], r) <= max_w) { snprintf(out, len, "%s", cands[i]); return out; }
    return Fit(out, len, cands[n - 1], r, max_w);
}

}  // namespace winglet_ui
