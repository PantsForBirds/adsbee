#!/bin/sh
# Builds the parity harness on the host (g++), from the firmware's own UI sources.
#   tools/parity/build.sh [out dir]     -> <out>/parity
set -e
H=$(cd "$(dirname "$0")" && pwd)
G=$(cd "$H/../.." && pwd)                 # .../peripherals/epd/gui
E=$(cd "$G/.." && pwd)                    # .../peripherals/epd
C=$(cd "$G/../../../../../../../common/coprocessor" && pwd)  # gnss_diag.hh (UiFrame)
OUT=${1:-$H/out}
mkdir -p "$OUT"
CXX="${CXX:-g++} -std=c++17 -O1 -g -Wall -Wno-unused-function -ffp-contract=off -I$C -I$H/stubs -I$G -I$G/screens -I$E/fonts -I$E/fonts/pfont"
$CXX "$H/parity.cpp" \
  "$G/ui_model.cpp" "$G/ui_text.cpp" "$G/ui_draw.cpp" "$G/ui_shell.cpp" "$G/ui_scope.cpp" "$G/ui_settings_store.cpp" "$G"/screens/scr_*.cpp \
  "$G/canvas.cpp" "$G/ui_primitives.cpp" "$E"/fonts/pfont/*.cpp \
  -o "$OUT/parity"
echo "$OUT/parity"
