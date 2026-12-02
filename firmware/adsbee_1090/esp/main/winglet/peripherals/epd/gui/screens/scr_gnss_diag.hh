#ifndef SCR_GNSS_DIAG_HH_
#define SCR_GNSS_DIAG_HH_

#include "canvas.hh"
#include "ui_frame.hh"
#include "ui_model.hh"  // UiWork

// The GNSS page of Diagnostics (port of the simulator's src/concepts/wl/gnss_diag.js, concept #5, t-0512): the u-blox
// MAX-M10S UBX diagnostics from the RP2040 (UiFrame::gnss_diag).
//   page    per-satellite C/N0 bars by constellation (solid = used, hatched = tracked) + 14 key values
//   detail  every number on one dense page (OK opens it; OK or Back returns)
// Times are hh:mm / h min, never seconds, so the page does not push a refresh every second.

namespace winglet_ui {

constexpr double kGnssStaleS = 5;  // a block is asked for every second: older = the RP2040 / module stopped answering

// true when the page has a block with a module behind it (OK opens the detail page then).
bool GnssDiagHasData(const UiFrame& fr);
// Draws the page below the title at y. foot receives the footer text ("" = none): how old a stale block is. work holds
// the page's working set (UiWork::gnss_diag), so the page needs only a small stack frame.
void DrawGnssDiag(Canvas& c, int y, const UiFrame& fr, bool detail, char* foot, size_t foot_len, UiWork& work);

}  // namespace winglet_ui

#endif  // SCR_GNSS_DIAG_HH_
