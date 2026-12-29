#!/usr/bin/env bash
cd "$(dirname "$0")/../.."
exec "${PY:-python3}" hardware/cad/view_sim.py
