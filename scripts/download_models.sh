#!/bin/sh
# Download the released policy networks into models/<name>/ (they are not kept in the repository).
#   sh scripts/download_models.sh              all five
#   sh scripts/download_models.sh v13p4        one or more by name
# CHICK_MODELS_URL overrides the download prefix (a mirror).
set -eu
cd "$(dirname "$0")/.."
BASE=${CHICK_MODELS_URL:-https://archive.spacemit.com/spacemit-ai/model_zoo/rl/microchick}
[ $# -eq 0 ] && set -- v5 v9a v10bc v12c v13p4
hash() {
  if command -v sha256sum >/dev/null 2>&1; then sha256sum "$1" | cut -d' ' -f1
  else shasum -a 256 "$1" | cut -d' ' -f1; fi
}
for v in "$@"; do
  want=$(awk -v f="$v/policy.npz" '$2 == f { print $1 }' models/SHA256SUMS)
  [ -n "$want" ] || { echo "unknown model: $v" >&2; exit 1; }
  mkdir -p "models/$v"
  if [ -f "models/$v/policy.npz" ] && [ "$(hash "models/$v/policy.npz")" = "$want" ]; then
    echo "verified models/$v/policy.npz"
    continue
  fi
  echo "downloading models/$v/policy.npz"
  curl -fsSL --retry 2 --connect-timeout 15 --max-time 120 -o "models/$v/policy.npz.tmp" "$BASE/$v/policy.npz"
  got=$(hash "models/$v/policy.npz.tmp")
  if [ "$got" != "$want" ]; then rm -f "models/$v/policy.npz.tmp"; echo "checksum mismatch: $v/policy.npz (got $got)" >&2; exit 1; fi
  mv "models/$v/policy.npz.tmp" "models/$v/policy.npz"
done
