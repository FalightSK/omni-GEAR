# scripts/ — minimal active tooling

See the [current evaluation report](../docs/rollout-report.md) for the verified gates. Run `pai bench` only within the approved budget.

Only active, reusable scripts live here (historical one-off probes and setup scripts remain in git history).

| Script | Role |
| --- | --- |
| `wsl_sim_depth_test.sh` | Runs `pytest tests/sim -q` in WSL2 `libero` env with `MUJOCO_GL=egl` (G2 gate). |
| `check_model_access.py` | LLM endpoint / tool-call / vision preflight check. |
