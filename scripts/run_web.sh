#!/bin/sh
set -eu
cd "$(dirname "$0")/.."
if [ ! -f web/assets/scene.json ] || [ ! -f web/vendor/mujoco/mujoco.wasm ]; then
  sh scripts/prepare_web.sh
elif [ ! -f web/assets/meshes/cover_rear.stl ] || [ resources/mjcf/chick.xml -nt web/assets/scene.json ] ||
     [ web/export.py -nt web/assets/scene.json ] || [ src/microchick/control/config.py -nt web/assets/scene.json ] ||
     ! grep -q '"torqueRate"' web/assets/scene.json; then
  sh scripts/download_models.sh v5 v9a v13p4
  "${PY:-python3}" web/export.py
fi
exec "${PY:-python3}" web/serve.py "$@"
