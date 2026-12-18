#!/usr/bin/env bash
set -euo pipefail

cd "$(dirname "${BASH_SOURCE[0]}")/.."
export PYTHONPATH="$PWD/src${PYTHONPATH:+:$PYTHONPATH}"
export MUJOCO_GL="${MUJOCO_GL:-egl}"
export LIBERO_CONFIG_PATH="${LIBERO_CONFIG_PATH:-$HOME/.libero}"
PY="${LIBERO_PYTHON:-$HOME/miniconda3/envs/libero/bin/python}"
exec "$PY" -m pytest tests/sim --ignore=tests/sim/test_t701_pick_place.py -q "$@"
