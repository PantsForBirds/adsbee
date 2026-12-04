#!/bin/sh
# Export the simulator's parity fixtures, build the harness and compare.
#   tools/parity/run.sh <winglet-ui-sim checkout (with data/)> <work dir> [state id prefix ...]
# Exit 1 if a foundation state fails (task states that are not done yet show as "pending").
set -e
H=$(cd "$(dirname "$0")" && pwd)
SIM=${1:?winglet-ui-sim checkout}; WORK=${2:?work dir}; shift 2
mkdir -p "$WORK/out"
(cd "$SIM" && node tools/parity/export_fixtures.mjs "$WORK/fixtures" >/dev/null)
"$H/build.sh" "$WORK" >/dev/null
"$WORK/parity" "$WORK/fixtures" "$WORK/out" "$@"
