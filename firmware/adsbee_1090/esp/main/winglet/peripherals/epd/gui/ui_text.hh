#ifndef UI_TEXT_HH_
#define UI_TEXT_HH_

#include <cstddef>
#include <cstdint>

#include "canvas.hh"
#include "pfont.h"

// Text for the Winglet UI (port of the simulator's src/concepts/wl/fonts.js + DrawTextP in src/epd/canvas.js).
//
// Drawing code never names a font: it asks for a ROLE and the role maps to a face (C3-9: Inter + Spleen):
//
//   role  used for                                    face          cell / cap top (px)
//   kXs   group counts on the scope (+3) only          Spleen 5x8    10 / 1
//   kS    labels, hints, list rows, status words      Inter S       12 / 1
//   kM    card values, readouts, NO POSITION          Inter M       16 / 2
//   kL    card title (callsign)                       Inter L       20 / 2
//   kXl   hero number (ground count, feeder verdict)  Inter L       24 / 3
//
// Layouts are written in cells: Text(c, x, y, ...) puts the capitals' top at y + cap top, whatever the face;
// H(role) is the cell height. Fit() shortens a string from the end until it fits a width (never draw past a box).

namespace winglet_ui {

enum class Role : uint8_t { kXs, kS, kM, kL, kXl };
enum class Align : uint8_t { kLeft, kCenter, kRight };

const pFONT& FaceOf(Role r);
int CellH(Role r);    // F.h(role)
int CapTop(Role r);

// Width of s in the role's face (kerning and advances included).
int TextW(const char* s, Role r);
// Draws s with its capitals' top at y + CapTop(role); returns its width. Null or empty: draws nothing, returns 0.
int Text(Canvas& c, int x, int y, const char* s, Role r, uint16_t color, Align a = Align::kLeft);
// Copies s into out; when it does not fit max_w it is cut, and a cut is always VISIBLE: characters are dropped from
// the end until s + kCutMark fits, then kCutMark is appended (t-0479/t-0480). Numbers must never be cut: screens choose
// a smaller role first (FitRole) or a shorter wording (FitFirst). Every cut calls g_fit_cut_hook when it is set.
constexpr const char* kCutMark = "..";
extern void (*g_fit_cut_hook)(const char* in, const char* out, Role role, int max_w);
const char* Fit(char* out, size_t len, const char* s, Role r, int max_w);
// The first role of roles[0..n) (largest first) in which s fits max_w uncut, with s copied into out. If none fits,
// the last role, and out = Fit(s) (cut, marked).
Role FitRole(char* out, size_t len, const char* s, const Role* roles, int n, int max_w);
// The first of cands[0..n) (fullest wording first) that fits max_w, copied into out; else the last one, cut (marked).
const char* FitFirst(char* out, size_t len, const char* const* cands, int n, Role r, int max_w);

// The low-level pFONT calls (DrawTextP / TextWidthP), top-anchored.
int TextWidthP(const char* s, const pFONT& f);
void DrawTextP(Canvas& c, int x, int y_top, const char* s, const pFONT& f, uint16_t color, Align a = Align::kLeft);

}  // namespace winglet_ui

#endif  // UI_TEXT_HH_
