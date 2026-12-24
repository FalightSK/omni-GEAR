# AGENTS.md

Guidance for OpenCode sessions working in this repository.

## Core design principle

Before changing prompts, perception, tools, planning, control or recovery, read [model-driven control](docs/architecture.md#core-principle-model-driven-control) through [the scope check](docs/architecture.md#scope-check-for-policy-changes). Apply it during design and review. Use the approved five-tool design. The model selects pixels directly from RGB. Exclude external object detectors and scripted skills. Only the model may change strategy.

- Identify the missing physical capability and explain how it transfers to another task. If the fix depends on a task name, target color, benchmark layout, mandatory candidate menu or scripted strategy, redesign it before implementation.
- Keep meaning, tool choice, ordering, arm selection, task parameters and recovery with the model. Keep sensing, bounded execution, feedback and mandatory safety checks in the harness. Preserve safe direct control and evaluator isolation.
- Include a transfer case and a relevant negative control when testing new capabilities. Report component results separately from verified task completion. Keep the direct-action control condition and historical replay intact.

## Repo state

- **Current evidence** is in the [campaign report](docs/rollout-report.md) and [ledger](docs/evidence/paid-episodes.csv). Preserve the tracked reports, CSV, summaries, recorded choices and selected videos under `docs/evidence/` when cleaning ignored directories. Use inline GIFs in GitHub Markdown and add dated evidence for later campaigns.

- **Only active tracker** — [M0–M5](docs/plan.md). Follow the [approved design](docs/architecture.md). Historical logs and archived benchmarks do not define work or authorize spending.
- **Control contract v1.5** is defined in `docs/control-contract.md`. Run the Windows `unit + e2e_mock` merge gate and the relevant offline WSL2 checks. LIBERO uses the `libero` environment. The T701-HT simulator uses `mujoco_t701`.
- `docs/` remains the design source of truth — when code and docs disagree, fix the code or discuss; do not silently rewrite docs to match a code mistake.

## Source-of-truth docs

To save context tokens, new sessions should start with **only** `AGENTS.md` and `docs/plan.md`. Read deeper docs only when touching their area:

- `docs/plan.md` — active step-by-step plan and progress tracker (read first).
- `docs/control-contract.md` — bounded delta-EE servo contract (v1.5). Any controller/MCP tool work must match it.
- `docs/decisions.md` — architectural decision log. Check before changing vision, depth or control architecture. Do not quietly overturn a decision.
- `docs/testing.md` — test tiers and pytest markers (`unit`, `e2e_mock`, `sim`, `smoke_llm`). New tests must declare a tier.
- `docs/roadmap.md` — frozen historical archive (do not append new progress here; read only when checking historical evidence).

## Way of work (evaluation, reporting, AI cost control)

### 1. Evaluation ladder (zero-cost gates first)
Every change climbs this ladder; never spend LLM tokens to debug what deterministic code can test:

1. **G1 — Fast local ($0, seconds):** `ruff check src tests` + `pytest -m "unit or e2e_mock" -q`. Mandatory on every code change; new behavior adds a unit/mock test in the same commit.
2. **G2 — Offline sim ($0, minutes):** `pytest tests/sim` or a scripted WSL2 probe (real `Session` + real LIBERO, no LLM). All physics, depth, camera, and bridge changes must pass deterministically here first. Any failure seen in an LLM run must be reproduced here before editing code.
3. **G3 — Online LLM smoke (max 1 run per major test):** At most **1 online LLM run per major test/milestone**, with hard caps on actions/tokens/wall-clock, and only after G1+G2 pass for a batch of changes. Never run ad-hoc hotfix legs.
4. **G4 — Multi-leg bench (explicit user OK only):** Multi-leg / multi-task `pai bench` runs require explicit user approval before launching. Output goes to `bench_summary.json` (SR, mean actions, mean tokens, mean `vlm_ms`/`sim_ms`, stop reasons).

### 2. Progress reporting (compact & single-source)
- **Single tracker:** Update the Progress Tracker table in `docs/plan.md` at the end of each step (never append long chronicles to `docs/roadmap.md`).
- **Chat step report (≤ 8 lines):**
  1. **Done:** step name + changed files.
  2. **Gates:** exact pass/fail counts (`unit/e2e`, `ruff`, `sim`, or `bench`).
  3. **Metrics:** key delta (SR, tokens/episode, latency, or LOC).
  4. **Next / Blocker:** next step or decision needed.
- **Decisions (`docs/decisions.md`):** Add a short ADR (≤ 8 lines: Decision / Why / Impact) only when architecture or contracts change.
- **No throwaway forensics scripts:** Use `pai summarize` and `pai bench`; do not create per-run analysis scripts.

### 3. AI cost-saving rules
- **Robot-policy LLM cost:** Keep the sliding image window active in the driver, enforce hard `model_actions` / `wall_seconds` / token caps, stick to **1 online LLM run per major test**, and get explicit user approval before multi-leg benches.
- **Coding-agent session cost:** Start sessions from `AGENTS.md` + `docs/plan.md` only (avoid re-reading historical logs unless needed), execute **one plan step at a time**, and prefer targeted file reads and minimal diffs.

## Hard constraints

- **Observation-only reasoning (D-069).** Improve what the model can observe without supplying the correct answer. Separate geometric correspondence, semantic identity and physical outcome. Treat missing evidence as uncertainty. Inspect within budget or abstain. Keep ground-truth identities, poses, fixture choices and hidden success predicates out of planning.

- **Python must use conda** — not system Python, not venv. Tool environment is `pai` (Python 3.12):
  ```powershell
  conda create -n pai python=3.12 -y
  ```
  Machine-local conda paths are intentionally kept out of the repo; they live in untracked `*.local.md` notes (gitignored).
- **Clean-room build**: implement independently. Never copy third-party robot controller code into the project.
- **MCP is the agent interface** and **bounded delta end-effector servo is the only core control mode** (per `docs/decisions.md`).
- **Sim-only for now**, but the control contract must stay hardware-portable (no environment-name checks deep in the stack; the Session talks only to the backend interface).
- Simulator dependencies never go into the tool env; each simulator gets its own interpreter.

## Verified developer commands

Activate the Python 3.12 environment using `conda activate pai`. Its `Scripts\` dir is NOT on PATH — use full paths or `python -m cli.main`.

```powershell
$py  = "$env:CONDA_PREFIX\python.exe"
$pai = "$env:CONDA_PREFIX\Scripts\pai.exe"

& $py -m pytest -m "unit or e2e_mock" -q        # the merge gate
& $py -m pytest tests\unit\test_controller.py -q # single file
& $py -m ruff check src tests
& $py -m pip install -e '.[dev]'                 # after changing pyproject.toml deps

& $pai doctor --env mock --task mock_pick_place
& $pai run --env mock --task mock_pick_place --out-dir outputs\demo --seed 0
& $pai summarize outputs\demo
```

Sim tier (real LIBERO in WSL2 `libero` env, dual-arm `t701` in WSL2 `mujoco_t701` env):

```bash
# LIBERO sim suite
PY="$HOME/miniconda3/envs/libero/bin/python"
export MUJOCO_GL=egl LIBERO_CONFIG_PATH="$HOME/.libero"
# Run from the omni-GEAR checkout root
bash scripts/wsl_sim_depth_test.sh

# T701 dual-arm sim gate (with WSL2 D3D12 GPU rendering)
MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA GALLIUM_DRIVER=d3d12 MUJOCO_GL=egl \
  "$HOME/miniconda3/envs/mujoco_t701/bin/python" -m pytest tests/sim/test_t701_pick_place.py -q
```

Milestone-1 LLM runs (few-shot, model from `.env` — gitignored):

```bash
# Historical few-shot example, requires a separate paid-run budget
# Run from the omni-GEAR checkout root
"$PY" -m cli.main drive --env libero --task libero_spatial/0 \
  --out-dir outputs/<new-dir> --seed 0 --init-state-index 0 \
  --reference libero_spatial-0
```

Quirks:

- Piping native-command stderr through PowerShell (e.g. pip's PATH warnings) can make the shell report `Exit code: 1` even on success — check the actual output, not just the exit code.
- `pai run` requires a **non-existing** out-dir; the server subprocess is spawned as `python -m cli.main mcp --transport stdio`.
- HTTP transport smoke (Phase 0-verified): run `pai mcp --transport streamable-http --port 8791`, then connect a client to `http://127.0.0.1:8791/mcp`.
- Tests must declare their tier via `pytestmark` (`unit`, `e2e_mock`, `sim`, `smoke_llm`); an undeclared tier silently deselects the test from the gate.

## Record-keeping (outputs/)

`outputs/` is untracked. Keep per-episode metadata, including `decisions.jsonl`, `result.json`, `handshake.json`, `runtime.json`, `driver_metrics.json` and the transcript. Keep current campaign recordings intact. Older per-action frames are reproducible. Preserve the per-leg records and original movies when retiring old runs. Verify archived records against their source files before cleanup.

See [run retention](docs/testing.md#run-retention) and [active helpers](scripts/README.md). Preserve the frozen historical record.


## Platform quirks (Windows host)

- Development happens on Windows. LIBERO and reBot T701-HT run in **WSL2** with `MUJOCO_GL=egl`. Keep cross-boundary communication portable via localhost HTTP or WebSocket.
- Keep the tool env minimal; heavy dependencies live in sim envs or containers (Phase 4).
- Git on Windows shows LF→CRLF warnings on commit; they are benign.
