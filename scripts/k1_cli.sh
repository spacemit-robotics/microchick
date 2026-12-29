#!/bin/sh
# Resolve paths at launch so an SDK prefix can move from staging to the board.
set -eu
prefix=$(CDPATH='' cd -P "$(dirname "$0")/.." && pwd)
if [ -d "$prefix/share/microchick/src" ]; then
    root="$prefix/share/microchick"
    export MICROCHICK_STATE="${MICROCHICK_STATE:-/var/lib/microchick}"
else
    root="$prefix"
fi
export MICROCHICK_ROOT="$root"
export PYTHONPATH="$root/src:$root/pylib"
export PYTHONDONTWRITEBYTECODE=1
case "${0##*/}" in
    microchick)       module=teleop.front ;;
    microchick-check) module=calibration.check ;;
    microchick-run)   module=control.run ;;
    *) echo "Use microchick, microchick-check or microchick-run" >&2; exit 2 ;;
esac
exec "${MICROCHICK_PYTHON:-/usr/bin/python3}" -u -m "microchick.$module" "$@"
