#!/usr/bin/env bash
cd "$(dirname "$0")/../.." || exit 1
exec "${PY:-python3}" hardware/cad/view_sim.py
