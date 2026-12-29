#!/bin/bash
# Stage the same allowlist locally (LOCAL=...) or on a K1. Never start motors or replace calibration.
set -euo pipefail
cd "$(dirname "$0")/.."
K1=${K1:-k1}
stage=$(mktemp -d)
trap 'rm -rf "$stage"' EXIT
mkdir -p "$stage"/{bin,models,config/lqr,services,src/microchick}
for cmd in microchick microchick-check microchick-run; do
  install -m 0755 scripts/k1_cli.sh "$stage/bin/$cmd"
done
cp services/chick-front.service "$stage/services/"
cp config/lqr/skeleton-robot-firm.json "$stage/config/lqr/"
cp src/microchick/{__init__,geometry,paths}.py "$stage/src/microchick/"
for pkg in control drivers calibration teleop policy; do
  mkdir -p "$stage/src/microchick/$pkg"
  cp src/microchick/"$pkg"/*.py "$stage/src/microchick/$pkg/"
done
cp src/microchick/teleop/webpad.html "$stage/src/microchick/teleop/"
for v in v5 v9a v10bc v13p4; do
  mkdir "$stage/models/$v"
  cp "models/$v/policy.npz" "$stage/models/$v/"
  grep -E "  $v/policy[.]npz$" models/SHA256SUMS >>"$stage/models/SHA256SUMS"
done
(cd "$stage/models" && if command -v sha256sum >/dev/null; then sha256sum -c SHA256SUMS; else shasum -a 256 -c SHA256SUMS; fi)
if [ -n "${WHEEL:-}" ]; then
  python3 -m zipfile -e "$WHEEL" "$stage/pylib"
fi
pack() { COPYFILE_DISABLE=1 tar -C "$stage" -cf - .; }
if [ -n "${LOCAL:-}" ]; then
  mkdir -p "$LOCAL"
  pack | tar -C "$LOCAL" -xf -
else
  # Use the same private site as calibration and the installed service.
  serial_wheel=0
  if [ -n "${WHEEL:-}" ]; then serial_wheel=1; fi
  # The 0/1 flag describes the local archive.
  # shellcheck disable=SC2029
  ssh "$K1" 'PYTHONPATH="$HOME/microchick/pylib" /usr/bin/python3 -' "$serial_wheel" <<'PY'
import sys
from importlib.metadata import PackageNotFoundError, version

if sys.version_info < (3, 10):
    raise SystemExit("K1 requires Python 3.10 or newer")
try:
    import numpy as np
except ImportError:
    raise SystemExit("K1 requires system NumPy >= 1.24 (apt install python3-numpy)") from None
if np.lib.NumpyVersion(np.__version__) < "1.24.0":
    raise SystemExit("K1 requires system NumPy >= 1.24")

def installed(name):
    try:
        return version(name)
    except PackageNotFoundError:
        return "missing"

imu, serial = installed("dm-imu"), installed("pyserial")
try:
    serial_ok = tuple(map(int, serial.split(".")[:2])) >= (3, 5)
except ValueError:
    serial_ok = False
if sys.argv[1] == "1":
    serial_ok = True  # The optional pyserial wheel is in the staged archive.
if imu != "1.0.0" or not serial_ok:
    raise SystemExit(
        f"K1 dependencies: dm-imu={imu}, pyserial={serial}. Run on the K1:\n"
        "/usr/bin/python3 -m pip install --upgrade --target \"$HOME/microchick/pylib\" 'dm-imu==1.0.0' 'pyserial>=3.5'"
    )
PY
  pack | ssh "$K1" '
    set -e
    mkdir -p ~/microchick
    cd ~/microchick
    tar xf -
    (cd models && sha256sum -c SHA256SUMS)
    PYTHONPATH=src:pylib /usr/bin/python3 -c "import serial, numpy, microchick.control.run; from dm_imu import ImuUSB"
  '
fi
