#!/usr/bin/env bash
# Policy checks on both builds (CHICK_BUILD = full / skeleton): tracking + falls with pushes (play.py), base speed and
# pitch-rate kicks (push_test.py; its LQR line is the full robot only), pinned delays (delay_margin.py).
# Usage: PY=<python> bash training/eval_builds.sh <policy.npz> <out dir>
# The env has to be the profile the policy was trained in (inputs, policy rate): taken from the policy file unless
# CHICK_PROFILE is set; a file that names none (before v8) needs CHICK_PROFILE. Any check that fails makes the script
# fail: <out dir>/done only after all eight, <out dir>/failed otherwise.
set -u
PY=${PY:-python3}
POL=$1; OUT=$2; mkdir -p "$OUT"; rm -f "$OUT/done" "$OUT/failed"
if [ -z "${CHICK_PROFILE:-}" ]; then
  CHICK_PROFILE=$($PY -c "import sys, numpy as np; z = np.load(sys.argv[1]); print(str(z['profile']) if 'profile' in z.files else '')" "$POL") || exit 1
  [ -n "$CHICK_PROFILE" ] || { echo "$POL names no profile: set CHICK_PROFILE (v5 or v6 for a 19-input policy)" | tee "$OUT/failed"; exit 1; }
  export CHICK_PROFILE
fi
echo "profile $CHICK_PROFILE"
bad=0
run() {
  log=$1; shift
  "$@" > "$log" 2>&1 || { echo "FAILED: $(basename "$log"): $(tail -1 "$log" | cut -c1-160)"; bad=$((bad + 1)); }
}
for B in full skeleton; do
  export CHICK_BUILD=$B
  run "$OUT/play_$B.log" "$PY" -m training.play "$POL" --push
  run "$OUT/push_lin_$B.log" "$PY" -m training.push_test "$POL" lin
  run "$OUT/push_ang_$B.log" "$PY" -m training.push_test "$POL" ang
  run "$OUT/delay_$B.log" "$PY" -m training.delay_margin "$POL"
done
if [ $bad -gt 0 ]; then
  echo "$bad of 8 checks failed" | tee "$OUT/failed"
  exit 1
fi
echo "done" > "$OUT/done"
