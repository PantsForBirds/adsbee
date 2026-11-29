#ifndef UI_DRAW_HH_
#define UI_DRAW_HH_

#include <cstddef>
#include <cstdint>

#include "canvas.hh"
#include "ui_model.hh"
#include "ui_text.hh"

// Shared drawing for the Winglet UI (port of the simulator's src/concepts/wl/draw.js, concept #5): the screen
// frame (status column, key hints, clock, alert banner), titles, fields, lists, graphs and the nearest line.
// Coordinates are the firmware's 264 x 176 logical space (ROTATE_270). The traffic scope (symbols, tags,
// declutter, ownship mark) lives in ui_scope.cpp (task a).

namespace winglet_ui {

constexpr int kW = 264, kH = 176;
constexpr int kColX1 = 29;                   // status column x 0..29, divider at 30
constexpr int kMainX0 = 32, kMainX1 = 217;   // main area (divider columns at 30 and 219)
constexpr int kHintX0 = 220;                 // key hints x 220..263
constexpr int kPortRowY[5] = {9, 40, 71, 101, 133};  // centres of the printed port labels AUX..1090
constexpr int kKeyRowY[3] = {27, 88, 149};            // centres of Up / OK / Down (Back sits below the screen)
constexpr int kFootY = 165;                  // footer row y 165..175: clock (left), info (main), Back hint (right)

// ---- basic shapes ----------------------------------------------------------------------------------
void HLine(Canvas& c, int x0, int x1, int y, uint16_t color = kBlack);
void VLine(Canvas& c, int x, int y0, int y1, uint16_t color = kBlack);
void Dotted(Canvas& c, int x, int y0, int y1, int step = 3);
void DottedH(Canvas& c, int x0, int x1, int y, int step = 3);
void Box(Canvas& c, int x, int y, int w, int h, uint16_t color = kBlack);
// text with a 1 px halo of the opposite colour
int HaloText(Canvas& c, int x, int y, const char* s, Role r, Align a = Align::kLeft, uint16_t ink = kBlack);
// small trend arrow (5 px wide, 7 tall) pointing up (dir 1) or down (-1), top-left at x, y. Returns 6 (0 if dir 0).
int TrendArrow(Canvas& c, int x, int y, int dir, uint16_t color = kBlack);
// Scanline polygon fill with the simulator's exact arithmetic (double coordinates, float steps).
void FillPolygonD(Canvas& c, const double* xs, const double* ys, int n, uint16_t color);
// Rotates points (deg clockwise, y down) about (cx, cy): the simulator's rot().
void RotPts(const double* px, const double* py, int n, double deg, double cx, double cy, double* ox, double* oy);
// Right chevron (the row opens a page): 4 x 7 px, 2 px stroke, centred on yc, left edge x.
void Chevron(Canvas& c, int x, int yc, uint16_t color = kBlack);

// ---- the screen frame -------------------------------------------------------------------------------
// Status column beside the printed port labels: one state word per row, Caution = boxed, Warning = inverted;
// power and the clock at the bottom.
void DrawStatusColumn(Canvas& c, const Derived& D);
// A key hint: word, optional detail line (sub), optional long-press word (hold, OK key only).
struct Hint {
    bool on = false;
    char w[16] = "";
    char sub[16] = "";
    char hold[16] = "";
};
struct Hints { Hint up, ok, down, back; };
void DrawHints(Canvas& c, const Hints& h);
// Warning banner (inverted, top of the main area). Returns its height (0 when none).
int DrawBanner(Canvas& c, const Derived& D, int x0 = kMainX0 - 1, int x1 = kW - 1);
// Title bar of a page: title left, detail right, rule below. Returns the y below it.
int DrawTitle(Canvas& c, const char* title, const char* right, int y = 0, int x0 = kMainX0, int x1 = kMainX1);
// label (S) above value (role) [+ unit (S)]. Returns the value's width.
int Field(Canvas& c, int x, int y, const char* label, const char* value, Role role = Role::kS, const char* unit = nullptr);
// "Label ....... value" row
void Kv(Canvas& c, int x0, int x1, int y, const char* label, const char* value, Role role = Role::kS);
// One line of information in the footer (y 165), shortened to fit.
void FootInfo(Canvas& c, const char* s, int x0 = kMainX0, int x1 = kMainX1);

// ---- graphs -----------------------------------------------------------------------------------------
struct SparkOpts {
    const char* label = "";
    const char* value = nullptr;      // latest value top-right (nullptr: "Max n" inside the axis instead)
    const char* span_text = "";
    const char* now_text = "Now";
    double max = kNull;
    bool fill = false;
};
// Framed sparkline; series oldest first, NaN = gap.
void Spark(Canvas& c, int x, int y, int w, int h, const double* series, int n, const SparkOpts& o);
// Horizontal bar meter 0..1 with outline.
void Bar(Canvas& c, int x, int y, int w, int h, double frac);

// ---- lists ------------------------------------------------------------------------------------------
constexpr int kListMaxCells = 4;
struct ListRow {
    const char* cells[kListMaxCells] = {};
    bool chev = false;
};
struct ListCol {
    int x = 0;
    int w = 999;
    Align align = Align::kLeft;
    Role role = Role::kS;
    int chev_x = -10000;  // x used instead when the row has a chevron (-10000: none)
};
// rows (n), cols (ncols), sel (-1 none), top: returns the top row used. Selected row inverted, scroll mark at x1+1.
int List(Canvas& c, int x0, int x1, int y0, int y1, const ListRow* rows, int n, const ListCol* cols, int ncols, int sel,
         int top, int row_h);

// ---- nearest traffic ----------------------------------------------------------------------------------
// tag text: relative altitude in hundreds of ft ("+05"), "GND" on the ground; fixed station: altitude ("045")
const char* TagText(char* buf, size_t len, const TrafficItem& x, bool fixed);
struct NearestText {
    char s[64] = "";
    int trend = 0;
    bool has_item = false;
    char cs[12] = "";
};
void NearestTextOf(const Derived& D, NearestText& out);
void DrawNearestLine(Canvas& c, const Derived& D, int x0, int x1, int y, const char* prefix = "Nearest ");

}  // namespace winglet_ui

#endif  // UI_DRAW_HH_
