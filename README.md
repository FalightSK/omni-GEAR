# omni-GEAR

A simulation project for lower-cost robot manipulation in LIBERO and reBot T701-HT. The model selects image points and steers contact. A local controller tracks one free-space endpoint per reach request. Calibrated RGB and robot feedback are the first sensing configuration.

**Status — M3a stopped at 24/48. Luna verified 0/12 and SOL 2/12.** The [five-tool MCP prototype](docs/control-contract.md#rgb-control-v2--opt-in-simulation-interface) is opt-in. Simulated empty and loaded reaches passed 40/40 tracking checks without a workspace certificate. Contact detection cannot guarantee collision prevention. The existing playground runs the installed policy. Its recordings do not validate the new design.

[Implementation plan](docs/plan.md) · [Architecture](docs/architecture.md) · [Interactive HTML](docs/architecture-report.html) · [Testing](docs/testing.md) · [Recorded results](docs/rollout-report.md)

## Local playground

With the [simulator environments](docs/testing.md) installed, activate conda `pai` on Windows and run `python -m cli.main serve` from the repository. Open [the local console](http://127.0.0.1:8780/). Keep ports 8780 and 8781 free, or use `--port` to choose the first of two adjacent ports.

1. Select LIBERO or reBot T701-HT. Search by name or ID, optionally filtering by suite. **Shuffle layout** samples a valid state and seed. Expand **Layout settings** to set either value, then choose **Preview**. Preview uses no model tokens.
2. For T701, **Joint tracking** defaults to **Standard**. Choose **Limit-aware (experimental)** before preview to try the controller used in the [exchange tests](docs/rollout-report.md#78---two-cube-exchange). Leave the command blank to use the task instruction, or enter a custom request. **Run with model** starts a paid SOL or Luna episode from the previewed initial conditions. Credentials come from the server environment or local `.env`.
3. Switch cameras and follow the activity log, actions and tokens during execution. **Stop** terminates the simulation and can leave incomplete records.
4. Inspect the last recorded observation, scrub the timeline or select **Replay**. Playback is free. **Continue scene** starts another paid command from the latest physical state, regardless of the playback position. Custom commands include the preceding request as context. **Reset layout** restores the initial state and clears that context. Server restarts restore recordings only. Commands, logs and recordings stay under `outputs/playground/`.

The simulator retains its native horizon. A terminal task, stop or lost connection requires a reset. The original task may end a custom command early. The console reports custom outcomes as unverified. Each command has a 100,000-token and 180-second limit with 40 actions, or 50 for Box on Box. Interactive runs are separate from the benchmark ledger.

## Quick start (Windows host, conda env `pai`)

```powershell
conda activate pai
python -m pip install -e '.[dev]'

pai doctor --env mock --task mock_pick_place
pai run --env mock --task mock_pick_place --out-dir outputs\demo --seed 0
pai summarize outputs\demo

# tests / lint
python -m pytest -m "unit or e2e_mock" -q
python -m ruff check src tests
```

Use Python 3.12 in conda. The mock example runs without a simulator or API key. Use a fresh output path for each run.
