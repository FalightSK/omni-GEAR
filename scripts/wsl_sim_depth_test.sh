#!/usr/bin/env bash
PY="$HOME/miniconda3/envs/libero/bin/python"
export MUJOCO_GL=egl
export LIBERO_CONFIG_PATH="$HOME/.libero"
# Run from the omni-GEAR checkout root
"$PY" -m pytest tests/sim -q > /tmp/simtest.log 2>&1
grep -E "passed|failed|FAILED" /tmp/simtest.log | head -4
grep -E "AssertionError" /tmp/simtest.log | head -3
echo DONE
