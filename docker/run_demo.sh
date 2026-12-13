#!/bin/sh
# Headless demo of VI_discretized_TO in GNU Octave.
# Usage: run_demo.sh [example folder ...]
#   default: $VITO_DEMOS or "1_SinglePendulum 2_DoublePendulum 3_5_CartPendulum 7_Quadruped_2D"
# Results (CSV trajectories, generated dynamics, converted scripts) go to
# $VITO_OUT if set, otherwise to a fresh temporary directory.
set -eu

: "${VITO_ROOT:=/opt/vito}"
: "${CASADI_DIR:=/opt/casadi}"
export VITO_ROOT CASADI_DIR

if [ "$#" -gt 0 ]; then
    EXAMPLES="$*"
else
    EXAMPLES="${VITO_DEMOS:-1_SinglePendulum 2_DoublePendulum 3_5_CartPendulum 7_Quadruped_2D}"
fi

if [ -n "${VITO_OUT:-}" ]; then
    OUT="$VITO_OUT"
    mkdir -p "$OUT"
else
    OUT="$(mktemp -d)"
fi

CELL=""
for e in $EXAMPLES; do
    CELL="$CELL '$e'"
done

status=0
octave-cli --no-gui --eval "addpath('$VITO_ROOT/docker/octave'); ok = vito_demo({$CELL}, '$OUT'); exit(~ok);" || status=$?

if [ "$status" -eq 0 ]; then
    echo "[demo] RESULT: PASS"
else
    echo "[demo] RESULT: FAIL"
fi
exit "$status"
