// Backup attitude with GS / ALT / TRK tapes (menu row 1 in the cockpit; only while the AHRS is valid).
// Port of SHARED_SCREENS.att + drawAttitudeTapes (simulator src/concepts/wl/product.js, ATT_LAYOUT).
// Keys and hints: t-0473 foundation. Drawing: t-0477 (same coordinates, order and arithmetic as the simulator).
#include <algorithm>
#include <cmath>
#include <cstdio>

#include "ui_primitives.hh"
#include "ui_shell.hh"

namespace winglet_ui {

namespace {
constexpr double kPiD = 3.141592653589793;  // Math.PI

// ATT_LAYOUT: [x0, y0, x1, y1]
constexpr int kTitle[4] = {31, 0, 218, 12}, kSpd[4] = {32, 14, 64, 135}, kAdi[4] = {66, 14, 172, 135},
              kAlt[4] = {174, 14, 217, 135}, kTrk[4] = {66, 138, 172, 150}, kNfn[4] = {31, 152, 218, 163};
constexpr int kCy = 75;
constexpr double kKSpd = 2, kKAlt = 0.2, kKTrk = 3, kKPitch = 2;
constexpr int kAx0 = kAdi[0], kAy0 = kAdi[1], kAx1 = kAdi[2], kAy1 = kAdi[3], kCx = (kAx0 + kAx1) >> 1;

bool InWin(int x, int y) { return x >= kAx0 && x <= kAx1 && y >= kAy0 && y <= kAy1; }
bool InLad(int x, int y) {
    // the ladder stays inside the roll scale (a circle of R - 9), so its labels never meet the roll ticks
    return InWin(x, y) && (x - kCx) * (x - kCx) + (y - kCy) * (y - kCy) <= 39 * 39;
}

struct Pt { double x, y; };

// the simulator's seg(): sampled line, th px thick downwards, clipped by win
void Seg(Canvas& c, Pt a, Pt b, uint16_t color = kBlack, int th = 1, bool (*win)(int, int) = InWin) {
    const int n = std::max(1, (int)std::ceil(JsHypot(b.x - a.x, b.y - a.y)));
    for (int i = 0; i <= n; i++) {
        const int x = (int)JsRound(a.x + ((b.x - a.x) * i) / n), y = (int)JsRound(a.y + ((b.y - a.y) * i) / n);
        for (int t = 0; t < th; t++)
            if (win(x, y + t)) SetPixelSafe(c, x, y + t, color);
    }
}

// String(Math.round(v)) for the tape labels and readouts ("-0" prints as "0", as in JavaScript)
const char* IntStr(char* buf, size_t len, double v) {
    snprintf(buf, len, "%.0f", JsRound(v) + 0.0);
    return buf;
}

// vertical tape: label row on top, moving scale, readout box at cy pointing at the ADI
void VTape(Canvas& c, const int* rect, const char* label, double value, double k, double step, int side) {
    const int x0 = rect[0], y0 = rect[1], x1 = rect[2], y1 = rect[3], ty0 = y0 + 12;
    Text(c, side < 0 ? x0 + 1 : x1, y0, label, Role::kS, kBlack, side < 0 ? Align::kLeft : Align::kRight);
    Box(c, x0, ty0, x1 - x0 + 1, y1 - ty0 + 1);
    const int tick_x = side < 0 ? x1 : x0;  // ticks on the edge facing the ADI
    auto in_t = [&](int x, int y) { return x > x0 && x < x1 && y > ty0 && y < y1; };
    char s[32];
    if (!IsNull(value)) {
        const double span = (double)(y1 - ty0) / 2 / k + step;
        const double v0 = std::floor((value - span) / step) * step;
        for (double v = v0; v <= value + span; v += step / 2) {
            const int y = (int)JsRound(kCy - (v - value) * k);
            if (y <= ty0 + 1 || y >= y1 - 1) continue;
            const bool major = std::fabs(v / step - JsRound(v / step)) < 1e-6;
            const int len = major ? 4 : 2;
            for (int i = 1; i <= len; i++)
                if (in_t(tick_x - side * i, y)) SetPixelSafe(c, tick_x - side * i, y, kBlack);
            if (major && v >= 0 && y - 6 > ty0 + 1 && y + 6 < y1 - 1 && std::abs(y - kCy) > 15)
                Text(c, side < 0 ? x1 - 6 : x0 + 6, y - 6, IntStr(s, sizeof s, v), Role::kS, kBlack,
                     side < 0 ? Align::kRight : Align::kLeft);
        }
    }
    // readout box (white, framed) with a pointer notch towards the ADI
    if (IsNull(value)) snprintf(s, sizeof s, "--");
    else {
        const double q = k < 1 ? 10 : 1;
        IntStr(s, sizeof s, JsRound(value / q) * q);
    }
    const Role role = TextW(s, Role::kM) <= x1 - x0 - 4 ? Role::kM : Role::kS;
    const int bh = CellH(role) + 2, by = kCy - (bh >> 1);
    FillRectSafe(c, x0, by - 1, x1 - x0 + 1, bh + 2, kWhite);
    Box(c, x0, by, x1 - x0 + 1, bh);
    for (int i = 0; i < 4; i++) VLine(c, side < 0 ? x1 + 1 + i : x0 - 1 - i, kCy - 3 + i, kCy + 3 - i);
    Text(c, x1 - 2, by + 1, s, role, kBlack, Align::kRight);
}

void DrawAtt(Ctx& ctx) {
    Canvas& c = *ctx.c;
    const UiFrame& fr = *ctx.D.fr;
    const auto& a = fr.ahrs;
    const auto& o = fr.ownship;
    const int cx = kCx, cy = kCy;
    FillRectSafe(c, kTitle[0], kTitle[1], kTitle[2] - kTitle[0] + 1, kTitle[3] - kTitle[1] + 1, kBlack);
    Text(c, (kTitle[0] + kTitle[2]) >> 1, 1, "BACKUP ATTITUDE", Role::kS, kWhite, Align::kCenter);
    FillRectSafe(c, kNfn[0], kNfn[1], kNfn[2] - kNfn[0] + 1, kNfn[3] - kNfn[1] + 1, kBlack);
    Text(c, (kNfn[0] + kNfn[2]) >> 1, kNfn[1], "NOT FOR NAVIGATION", Role::kS, kWhite, Align::kCenter);
    if (!a.valid) {
        // t-0579 (firmware only; the menu does not offer this page while not valid): say why and when it may come
        // back, and print the live pitch / roll, so the page visibly works instead of looking frozen. No horizon:
        // an attitude the AHRS itself does not trust is not drawn as one.
        const int mx = (kMainX0 + kMainX1) >> 1;
        Text(c, mx, 22, "ATTITUDE NOT VALID", Role::kM, kBlack, Align::kCenter);
        const char* why1 = "No attitude data";
        const char* why2 = "";
        if (a.invalid_reason == 1) {
            why1 = "Turning without GNSS:";
            why2 = "the level would drift";
        } else if (a.invalid_reason == 2) {
            why1 = "Accelerometer disagrees:";
            why2 = "re-levelling after hard motion";
        }
        Text(c, mx, 46, why1, Role::kS, kBlack, Align::kCenter);
        if (why2[0]) Text(c, mx, 59, why2, Role::kS, kBlack, Align::kCenter);
        char s[48];
        if (a.invalid_reason != 0 && a.invalid_left_s > 0) {
            snprintf(s, sizeof s, "Valid again in %d s", (int)std::ceil(a.invalid_left_s));
            Text(c, mx, 80, s, Role::kS, kBlack, Align::kCenter);
            Text(c, mx, 93, "(longer while it keeps moving)", Role::kS, kBlack, Align::kCenter);
        }
        if (a.invalid_reason != 0) {
            snprintf(s, sizeof s, "Pitch %d  Roll %d", (int)std::lround(a.pitch_deg), (int)std::lround(a.roll_deg));
            Text(c, mx, 114, s, Role::kS, kBlack, Align::kCenter);
        }
        FootInfo(c, "This page leaves the menu while the AHRS is not valid");
        return;
    }
    const bool pos = o.valid && !ctx.D.fixed;

    // ---- ADI
    const double K = kKPitch, roll = (a.roll_deg * kPiD) / 180;
    const double ux = std::cos(roll), uy = -std::sin(roll), nx = std::sin(roll), ny = std::cos(roll);
    auto P = [&](double along, double below) { return Pt{cx + ux * along + nx * below, cy + uy * along + ny * below}; };
    const double pitch_off = a.pitch_deg * K;
    const int R = 48;
    for (int yy = kAy0; yy <= kAy1; yy += 2)
        for (int xx = kAx0 + ((yy >> 1) & 1); xx <= kAx1; xx += 2)
            if ((xx - cx) * nx + (yy - cy) * ny - pitch_off > 1.5) SetPixelSafe(c, xx, yy, kBlack);
    Seg(c, P(-150, pitch_off - 1), P(150, pitch_off - 1), kWhite);
    Seg(c, P(-150, pitch_off), P(150, pitch_off), kBlack, 2);
    static const int kRungs[8] = {-20, -15, -10, -5, 5, 10, 15, 20};
    for (int p : kRungs) {
        const double off = pitch_off - p * K;
        const int hw = p % 10 == 0 ? 14 : 7;
        Seg(c, P(-hw - 1, off - 1), P(hw + 1, off - 1), kWhite, 1, InLad);
        Seg(c, P(-hw - 1, off + 1), P(hw + 1, off + 1), kWhite, 1, InLad);
        Seg(c, P(-hw, off), P(hw, off), kBlack, 1, InLad);
        if (p % 10 == 0)
            for (int side : {-1, 1}) {
                const Pt l = P(side * (hw + 8), off);
                // inWin() takes the fractional label position as the simulator does
                const bool in = l.x - 6 >= kAx0 && l.x - 6 <= kAx1 && l.y - 5 >= kAy0 && l.y - 5 <= kAy1 &&
                                l.x + 6 >= kAx0 && l.x + 6 <= kAx1 && l.y + 6 >= kAy0 && l.y + 6 <= kAy1;
                if (in && JsHypot(l.x - cx, l.y - cy) <= R - 15) {
                    char s[12];
                    snprintf(s, sizeof s, "%d", std::abs(p));
                    HaloText(c, (int)JsRound(l.x), (int)JsRound(l.y) - 5, s, Role::kS, Align::kCenter);
                }
            }
    }
    static const int kRollTicks[11] = {-60, -45, -30, -20, -10, 0, 10, 20, 30, 45, 60};
    for (int d : kRollTicks) {
        const double t = (d * kPiD) / 180;
        const int len = d == 0 ? 0 : d % 30 == 0 ? 6 : 3;
        const Pt a0{cx + std::sin(t) * R, cy - std::cos(t) * R};
        const Pt a1{cx + std::sin(t) * (R + len), cy - std::cos(t) * (R + len)};
        Seg(c, {a0.x + 1, a0.y}, {a1.x + 1, a1.y}, kWhite);
        Seg(c, {a0.x - 1, a0.y}, {a1.x - 1, a1.y}, kWhite);
        if (d == 0) {
            const double tx[3] = {(double)cx, (double)cx - 4, (double)cx + 4};
            const double ty[3] = {(double)cy - R - 1, (double)cy - R - 7, (double)cy - R - 7};
            FillPolygonD(c, tx, ty, 3, kBlack);
        } else
            Seg(c, a0, a1);
    }
    {
        const double t = -roll, r0 = R - 1, r1 = R - 7;
        const double px[3] = {cx + std::sin(t) * r0, cx + std::sin(t) * r1 - std::cos(t) * 4,
                              cx + std::sin(t) * r1 + std::cos(t) * 4};
        const double py[3] = {cy - std::cos(t) * r0, cy - std::cos(t) * r1 - std::sin(t) * 4,
                              cy - std::cos(t) * r1 + std::sin(t) * 4};
        FillPolygonD(c, px, py, 3, kBlack);
    }
    static const int kWing[2][2] = {{kCx - 30, 20}, {kCx + 11, 20}};
    for (const auto& w : kWing) {
        FillRectSafe(c, w[0] - 1, cy - 2, w[1] + 2, 5, kWhite);
        FillRectSafe(c, w[0], cy - 1, w[1], 3, kBlack);
    }
    FillRectSafe(c, cx - 3, cy - 3, 7, 7, kWhite);
    FillRectSafe(c, cx - 2, cy - 2, 5, 5, kBlack);
    Box(c, kAx0, kAy0, kAx1 - kAx0 + 1, kAy1 - kAy0 + 1);

    // ---- vertical tapes
    double alt = kNull;
    if (pos) alt = !IsNull(o.baro_alt_ft) ? o.baro_alt_ft : o.gnss_alt_ft;
    VTape(c, kSpd, "GS kt", pos && !IsNull(o.gs_kts) ? o.gs_kts : kNull, kKSpd, 10, -1);
    VTape(c, kAlt, "ALT ft", alt, kKAlt, 100, 1);

    // ---- track tape (bottom, under the ADI): ticks every 5 deg, labels every 10 (cardinal letters at 0/90/180/270)
    {
        const int x0 = kTrk[0], y0 = kTrk[1], x1 = kTrk[2], y1 = kTrk[3];
        const double k = kKTrk;
        const double tr = pos && !IsNull(o.track_deg) ? JsMod(JsMod(o.track_deg, 360) + 360, 360) : kNull;
        Box(c, x0, y0, x1 - x0 + 1, y1 - y0 + 1);
        Text(c, kMainX0 + 1, y0 + 1, "TRK", Role::kS, kBlack);
        if (!IsNull(tr)) {
            const double span = (double)(x1 - x0) / 2 / k + 10;
            for (double d = std::floor((tr - span) / 5) * 5; d <= tr + span; d += 5) {
                const int x = (int)JsRound(cx + (d - tr) * k);
                if (x <= x0 + 1 || x >= x1 - 1) continue;
                const int dd = (int)JsMod(JsMod(d, 360) + 360, 360);
                const bool major = dd % 10 == 0;
                // a label every 10 deg (N E S W at the cardinal points, else tens of degrees); a tick where there is no label
                char s[12] = "";
                if (major) {
                    if (dd == 0) snprintf(s, sizeof s, "N");
                    else if (dd == 90) snprintf(s, sizeof s, "E");
                    else if (dd == 180) snprintf(s, sizeof s, "S");
                    else if (dd == 270) snprintf(s, sizeof s, "W");
                    else snprintf(s, sizeof s, "%02d", dd / 10);
                }
                const int w = s[0] ? TextW(s, Role::kS) : 0;
                if (s[0] && x - (w >> 1) > x0 + 1 && x + (w >> 1) < x1 - 1 && std::abs(x - cx) > (w >> 1) + 13)
                    Text(c, x, y0 + 1, s, Role::kS, kBlack, Align::kCenter);
                else
                    VLine(c, x, y0 + 1, y0 + (major ? 4 : 2));
            }
        }
        char s[12];
        if (IsNull(tr)) snprintf(s, sizeof s, "--");
        else snprintf(s, sizeof s, "%03d", (int)JsRound(tr) % 360);
        const int bw = TextW("000", Role::kS) + 6;
        FillRectSafe(c, cx - (bw >> 1) - 1, y0 - 1, bw + 2, y1 - y0 + 3, kWhite);
        Box(c, cx - (bw >> 1), y0 - 1, bw, y1 - y0 + 3);
        Text(c, cx, y0 + 1, s, Role::kS, kBlack, Align::kCenter);
        Text(c, kMainX1, y0 + 1, "deg", Role::kS, kBlack, Align::kRight);
    }
    FootInfo(c, "");
}
void HintsAtt(Ctx&, Hints& h) { SetHint(h.back, "Back"); }
void KeyAtt(Ctx& ctx, Key k) {
    if (k == Key::kBack) ctx.nav.Back();
}
}  // namespace

const ScreenDef kAttScreen = {DrawAtt, HintsAtt, KeyAtt};

}  // namespace winglet_ui
