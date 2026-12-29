#!/bin/sh
set -eu
cd "$(dirname "$0")/.."
out="$(pwd)/build/web-tests"
mkdir -p "$out"
if [ -z "${CHROME:-}" ] && [ -x "/Applications/Google Chrome.app/Contents/MacOS/Google Chrome" ]; then
  export CHROME="/Applications/Google Chrome.app/Contents/MacOS/Google Chrome"
fi
cd web/tests
for b in skeleton full; do
  ref="$out/ref-$b.json"
  CHICK_PROFILE=v5 "${REFPY:-python3}" make_ref.py "$b" "$ref"
  node parity.mjs "$ref"
  node smoke.mjs "$b"
done
node recovery.mjs
node jump.mjs
node browser.mjs "$out"
