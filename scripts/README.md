# scripts/ — minimal active tooling

See the [current evaluation report](../docs/rollout-report.md) for the verified gates. Run `pai bench` only within the approved budget.

Run the helpers from WSL2 with the appropriate conda environment. The LIBERO helper selects this checkout and returns the pytest exit code. Set `LIBERO_PYTHON` to override the default conda interpreter.

| Script | Role |
| --- | --- |
| `wsl_sim_depth_test.sh` | Runs the LIBERO suite in WSL2, excluding T701. Pass pytest filters such as `-k libero_interface_via_mcp` for a targeted check. |
| `check_model_access.py` | LLM endpoint / tool-call / vision preflight check. |
