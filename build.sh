#!/usr/bin/env bash
# Robotics SDK package entry point. No SSH, system pip changes or service activation.
set -euo pipefail
cd "$(dirname "$0")"
: "${PREFIX:?Select a Robotics SDK target or set PREFIX to a staging directory}"
[[ "$PREFIX" = /* && "$PREFIX" != / ]] || { echo "Use an absolute staging prefix other than /" >&2; exit 2; }

sh scripts/download_models.sh v5 v9a v10bc v13p4
mkdir -p "$PREFIX/share"
stage=$(mktemp -d "$PREFIX/share/.microchick.XXXXXXXX")
trap 'rm -rf "$stage"' EXIT
LOCAL="$stage/app" WHEEL='' bash scripts/deploy_k1.sh

# Never copy native libraries from the build host into a RISC-V runtime.
python3 -m pip install --disable-pip-version-check --no-compile --no-deps \
    --only-binary=:all: --platform any --require-hashes \
    --target "$stage/app/pylib" -r scripts/k1-requirements.txt

# The launcher is relocatable. The optional unit assumes an /opt/microchick prefix.
sed 's|/root/microchick|/opt/microchick|g' services/chick-front.service > "$stage/app/services/chick-front.service"
# pyserial console scripts carry the build interpreter's shebang.
if [[ -d "$stage/app/pylib/bin" ]]; then mv "$stage/app/pylib/bin" "$stage/tools"; fi
mv "$stage/app/bin" "$stage/launchers"
dest="$PREFIX/share/microchick"
if [[ -e "$dest" || -L "$dest" ]]; then
    [[ -d "$dest/src/microchick" && ! -L "$dest" && ! -e "$dest/state" ]] || {
        echo "Refusing to replace an unrelated or stateful directory: $dest" >&2
        exit 1
    }
    mv "$dest" "$stage/previous"
fi
if ! mv "$stage/app" "$dest"; then
    if [[ -d "$stage/previous" ]]; then mv "$stage/previous" "$dest"; fi
    exit 1
fi
install -d "$PREFIX/bin"
install -m 0755 "$stage/launchers/"* "$PREFIX/bin/"
