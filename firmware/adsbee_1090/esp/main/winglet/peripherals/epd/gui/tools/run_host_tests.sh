#!/bin/sh
# Builds and runs every host test of the Winglet UI: unit tests, the parity harness and the fit gate. The NMEA parser
# tests are in the ADSBee 1090 host tests (firmware/adsbee_1090: build.sh test NMEAParser).
#   tools/run_host_tests.sh <work dir> [winglet-ui-sim checkout with data/]
# Without a simulator checkout the parity and fit-gate runs are skipped (they need its fixtures).
set -e
G=$(cd "$(dirname "$0")/.." && pwd)          # .../peripherals/epd/gui
E=$(cd "$G/.." && pwd)                       # .../peripherals/epd
C=$(cd "$G/../../../../../../../common/coprocessor" && pwd)  # gnss_diag.hh (UiFrame)
W=${1:?work dir}; SIM=$2
mkdir -p "$W"
CXX="${CXX:-g++} -std=c++17 -O1 -Wall -Wno-unused-function -ffp-contract=off -I$C"
INC="-I$G/tools/parity/stubs -I$G -I$G/screens -I$E/fonts -I$E/fonts/pfont"
UI="$G/ui_model.cpp $G/ui_text.cpp $G/ui_draw.cpp $G/ui_shell.cpp $G/ui_scope.cpp $G/screens/scr_*.cpp $G/canvas.cpp $G/ui_primitives.cpp $E/fonts/pfont/*.cpp"
fail=0
run() { name=$1; shift; printf '%-16s ' "$name"; if "$@" > "$W/$name.log" 2>&1; then tail -1 "$W/$name.log"; else echo "FAIL (see $W/$name.log)"; fail=1; fi; }
$CXX -I$G $G/tools/test_ui_input.cpp -o $W/test_ui_input
run ui_input $W/test_ui_input
$CXX -I$G $G/tools/test_key_injector.cpp -o $W/test_key_injector
run key_injector $W/test_key_injector
$CXX -I$G $G/tools/test_key_latency.cpp -o $W/test_key_latency
run key_latency $W/test_key_latency
$CXX -I$E/epaper_display $G/tools/test_epd_plan.cpp -o $W/test_epd_plan
run epd_plan $W/test_epd_plan
$CXX -I$G $G/tools/test_ui_history.cpp $G/ui_model.cpp -o $W/test_ui_history
run ui_history $W/test_ui_history
$CXX $INC $G/tools/test_ui_scope.cpp $UI -o $W/test_ui_scope
run ui_scope $W/test_ui_scope
$CXX $INC $G/tools/test_ui_settings.cpp $G/ui_settings_store.cpp $UI -o $W/test_ui_settings
run ui_settings $W/test_ui_settings
$CXX -I$G -I$G/screens $G/tools/test_frame_sources.cpp $G/ui_model.cpp -o $W/test_frame_sources
run frame_sources $W/test_frame_sources
$CXX $INC $G/tools/test_epd_loop.cpp $UI -o $W/test_epd_loop
run epd_loop $W/test_epd_loop
$CXX $G/tools/test_turn_gate.cpp -o $W/test_turn_gate
run turn_gate $W/test_turn_gate
if [ -n "$SIM" ]; then
  "$G/tools/parity/build.sh" "$W/parity" >/dev/null
  (cd "$SIM" && node tools/parity/export_fixtures.mjs "$W/fixtures" >/dev/null && node tools/parity/export_fixtures.mjs tools/parity/states_worst.json "$W/fixtures_worst" >/dev/null)
  mkdir -p "$W/out" "$W/out_worst"
  run parity "$W/parity/parity" --fit-gate "$W/fixtures" "$W/out"
  run fit_worst "$W/parity/parity" --fit-gate "$W/fixtures_worst" "$W/out_worst"
fi
[ $fail = 0 ] && echo "all host tests passed" || { echo "host tests FAILED"; exit 1; }
