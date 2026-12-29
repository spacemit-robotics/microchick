#!/bin/bash
set -eu
cd "$(dirname "$0")/.."
PY=${PY:-$(command -v mjpython || command -v python3)}
# Virtual environments can put the actual libpython outside mjpython's search path.
if [[ $(uname -s) == Darwin && ${PY##*/} == mjpython ]]; then
  launcher=$(command -v "$PY")
  lib=$("${launcher%/*}/python3" -c 'import sysconfig; print(sysconfig.get_config_var("LIBDIR"))')
  export DYLD_FALLBACK_LIBRARY_PATH="$lib:${DYLD_FALLBACK_LIBRARY_PATH:-/usr/local/lib:/usr/lib}"
fi
exec "$PY" -m microchick.simulation.viewer "$@"
