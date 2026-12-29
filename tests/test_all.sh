#!/bin/bash
set -eu
cd "$(dirname "$0")/.."
exec "${PY:-python3}" -m pytest "$@"
