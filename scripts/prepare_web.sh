#!/bin/sh
set -eu
cd "$(dirname "$0")/.."
sh scripts/download_models.sh v5 v9a v13p4
npm --prefix web ci --ignore-scripts --no-audit --no-fund
sh web/vendor.sh
"${PY:-python3}" web/export.py
