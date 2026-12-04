#ifndef UI_SCOPE_HH_
#define UI_SCOPE_HH_

#include <cstdint>

#include "canvas.hh"
#include "ui_data.hh"
#include "ui_model.hh"

// The traffic scope (port of drawScope() and its helpers in the simulator's src/concepts/wl/draw.js, concept #5
// with the production rules, t-0471 / C3-12):
//   - terrain first (through a hook, so the host parity build needs no terrain code), dotted rings, N, range label;
//   - NO POSITION box when the ownship position is not valid;
//   - every aircraft at its TRUE position (nothing pushed out of the ownship mark): the ownship mark v2 is drawn
//     first, the traffic over it, farthest first so the nearest is on top, each symbol with a white halo;
//   - declutter A: an aircraft whose 11 x 11 box would touch a drawn one is not drawn, the drawn one gets "+n";
//   - tags on the alerts and the nearest 3 relevant aircraft, placed where they cross no other tag, symbol, the
//     ownship mark, N or the range label (the nearest always gets one);
//   - off-scale traffic alerts as a triangle on the outer ring.
// Pure C++ (no ESP-IDF): the host parity harness draws it unchanged.

namespace winglet_ui {

// ltrb box, inclusive (the simulator's [x0, y0, x1, y1])
struct ScopeBox {
    int x0, y0, x1, y1;
};
inline bool BoxesTouch(const ScopeBox& a, const ScopeBox& b) { return a.x0 <= b.x1 && b.x0 <= a.x1 && a.y0 <= b.y1 && b.y0 <= a.y1; }

enum class SymKind : uint8_t { kOther, kProx, kAlert };

// One aircraft on the scope (after projection).
struct ScopeItem {
    int item = -1;        // index into Derived::T.all
    int16_t sx = 0, sy = 0;
    SymKind kind = SymKind::kOther;
    bool ground = false, relevant = false, prio = false, tagged = false;
    int16_t group = 0;    // aircraft grouped into this one (declutter A)
    bool has_tag = false;
    bool tag_forced = false;  // no free place: the nearest's tag was put on its preferred side anyway (allowed overlap)
    ScopeBox tag{};       // the tag's ink box when has_tag
    bool has_count = false;
    ScopeBox count{};     // the "+n" box when has_count
};

struct ScopeOpts {
    int cx = 124, cy = 82, r = 66;
    int range_nm = 10;
    int ax0 = 32, ay0 = 1, ax1 = 217, ay1 = 150;  // the area symbols and tags must stay in
    bool terrain = true;
    int k_tags = 3;   // tags on the alerts + the nearest K relevant aircraft
};

struct ScopeResult {
    bool pos_valid = false;
    int in_range = 0, shown = 0, grouped = 0, hidden = 0, offscale = 0;
    int sym_overlap = 0;
    // the drawn symbols (draw list, nearest-first order of tagging is internal); storage owned by ui_scope.cpp
    const ScopeItem* items = nullptr;
    int num_items = 0;
    // map furniture and the ownship mark: tags and counts keep clear of them
    ScopeBox ownship{};
    ScopeBox furniture[2]{};  // N, range label
    int num_furniture = 0;
};

// Draws the scope into c; returns what was drawn (footer counts; the host tag-placement test).
void DrawScope(Canvas& c, const Derived& D, const ScopeOpts& o, ScopeResult& res);

// Footer line of the traffic screen: "All altitudes, 12 in range, 3 grouped" (+ "n outside the band").
// Footer wordings, fullest first (draw the first that fits: FitFirst). Returns the count (4).
int ScopeInfoForms(char (*forms)[96], const Derived& D, const Settings& s, const ScopeResult& res);

// Symbols (exposed for tests and other maps)
void DrawSymbol(Canvas& c, int x, int y, double deg, SymKind kind, bool on_ground);
// Ownship mark v2: one body-frame shape rasterised by area coverage (wing and tail parallel, symmetric).
void DrawOwnship2(Canvas& c, int x, int y, double deg);

// Terrain under the scope. The firmware registers the terrain renderer here (terrain_render.cpp:
// SetScopeTerrainLoader); the host build leaves it unset and draws no terrain (as the headless simulator).
using ScopeTerrainFn = void (*)(Canvas& c, const ScopeMapView& view);
void SetScopeTerrainHook(ScopeTerrainFn fn);

}  // namespace winglet_ui

#endif  // UI_SCOPE_HH_
