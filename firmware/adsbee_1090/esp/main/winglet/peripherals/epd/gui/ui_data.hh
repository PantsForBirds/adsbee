#ifndef UI_DATA_HH_
#define UI_DATA_HH_

#include <cstdint>

namespace winglet_terrain {
class TerrainLoader;  // fwd decl; keeps the UI layer light (no terrain headers here)
}

// Shared data structures and layout constants for the Winglet UI screens.
//
// The UI is rendered at the device's native e-paper resolution in the
// ROTATE_270 drawing space, which presents as 264 wide x 176 tall with upright
// text (see the Canvas the EPD driver owns). All coordinates below are in that
// space and are carried verbatim from the Claude Design reference renderer
// (winglet-draw.js, WD.productExp).

namespace winglet_ui {

// ---- Screen geometry ------------------------------------------------------
constexpr int kScreenWidth = 264;
constexpr int kScreenHeight = 176;

// Vertical dividers separating the left status rail and right icon rail from
// the central map. Each is a 2px-wide full-height black bar.
constexpr int kLeftRailDividerX = 28;
constexpr int kRightRailDividerX = 236;

// Ownship / map center.
constexpr int kMapCenterX = 132;
constexpr int kMapCenterY = 84;

// Map projection scale: the outer range ring's radius (px) represents range_nm,
// so pixels-per-nm = kOuterRingRadiusPx / range_nm. Shared by the map screen and
// the terrain renderer so both use one identical projection.
constexpr float kOuterRingRadiusPx = 70.0f;
constexpr float kNmPerDegLat = 60.0f;  // 1 deg latitude ~= 60 nautical miles

// Left-rail value rows align to the etched port labels (CO / GNSS / SUBG /
// 2.4G / 1090) on the physical device.
constexpr int kLeftRailRowY[5] = {9, 40, 71, 101, 133};

// Right-rail icon rows align to the physical Up / OK / Down buttons.
constexpr int kRightIconRowY[3] = {22, 88, 154};
constexpr int kRightIconColumnX = (kRightRailDividerX + kScreenWidth) / 2;  // 250

// Battery indicator: value ink-centered on a row mirrored from the top port
// spacing, glyph sitting just above it.
constexpr int kBatteryGlyphX = kLeftRailDividerX - 19;  // 9
constexpr int kBatteryGlyphY = 148;
constexpr int kBatteryValueRowY = kScreenHeight - kLeftRailRowY[0];  // 167

// Zoom-level text and scale bar (bottom right of the map, left of the divider).
constexpr int kZoomTextX = kRightRailDividerX - 4;  // 232
constexpr int kZoomTextY = 162;
// The bar is as long as the distance its label names: the label is the outer
// ring's range, so the bar is the outer ring radius (it was 42 px, 0.6x the label).
// tools/gen_ui_sprites.py bakes the sprite at this width.
constexpr int kScaleBarWidth = (int)kOuterRingRadiusPx;  // 70
// Moved left (was -31 = 205) to make room for the 3-digit zoom label ("200NM",
// left edge ~x177), settled halfway between the original and the fully-left
// position. Bar now spans 117..187.
constexpr int kScaleBarEndX = kRightRailDividerX - 49;  // 187
constexpr int kScaleBarY = 170;

constexpr int kNumRailRows = 5;

// ---- Terrain view ----------------------------------------------------------
// The old developer screens (Home menu, Live Map, Diagnostics dump, Settings stub) were removed in t-0473: the UI is
// the concept #5 port (ui_shell.hh, screens/scr_*.cpp). Terrain is drawn under the traffic scope (ui_scope.cpp,
// task a / t-0474) through this map view, as the simulator's MakeMapView (src/epd/terrain.js):
// px_per_nm = outer_ring_px / range_nm, ownship at (center_x, center_y) = (124, 82), outer ring r 66.
struct ScopeMapView {
    bool valid;
    float ownship_lat_deg;
    float ownship_lon_deg;
    float range_nm;       // the range the outer ring represents
    float outer_ring_px;  // the outer ring's radius
    int center_x, center_y;
};

}  // namespace winglet_ui

#endif  // UI_DATA_HH_
