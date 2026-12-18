# AGENTS.md

Guidance for OpenCode sessions working in this repository.

## Repo state

- **Current evidence:** [Step 19 rollout report](docs/rollout-report.md). Preserve the tracked report, CSV, summaries and selected videos in `docs/evidence/luna/` when cleaning ignored output directories. Add new dated evidence for later campaigns.

- **Active plan & tracker:** `docs/plan.md` (GPT-GEAR pure bounded-delta `act`, Zero-Shot core, real-time substep `--live` viewer + HTTP sim bridge, dual-arm `t701` MuJoCo env, and OpenAI Platform model access). `docs/roadmap.md` is a **frozen historical archive**.
- **Control contract:** **v1.5** (`docs/control-contract.md`); `unit + e2e_mock` merge gate is green on Windows (`169 passed` at the cleanup checkpoint); `tests/sim` runs in WSL2 (`libero` env for LIBERO, `mujoco_t701` env for `t701`).
- `docs/` remains the design source of truth — when code and docs disagree, fix the code or discuss; do not silently rewrite docs to match a code mistake.

## Source-of-truth docs

To save context tokens, new sessions should start with **only** `AGENTS.md` and `docs/plan.md`. Read deeper docs only when touching their area:

- `docs/plan.md` — active step-by-step plan and progress tracker (read first).
- `docs/control-contract.md` — bounded delta-EE servo contract (v1.5). Any controller/MCP tool work must match it.
- `docs/decisions.md` — architectural decision log (D-001…D-054+). Check before changing vision/depth/control architecture; do not quietly overturn a decision.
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

- **Python must use conda** — not system Python, not venv. Tool environment is `pai` (Python 3.12):
  ```powershell
  conda create -n pai python=3.12 -y
  ```
  Machine-local conda paths are intentionally kept out of the repo; they live in untracked `*.local.md` notes (gitignored).
- **Clean-room build**: borrow design ideas from GPT-GEAR, but never copy its code into this repo.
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

omnitec-bot in MuJoCo (`--env omnitec_mujoco`, in-process, conda env `mujoco_omnitec`, see `docs/omnitec_mujoco.md`):

```bash
MUJOCO_GL=egl ~/miniconda3/envs/mujoco_omnitec/bin/python -m pytest tests/sim/test_omnitec_mujoco.py -q
MUJOCO_GL=egl ~/miniconda3/envs/mujoco_omnitec/bin/python -m cli.main run --env omnitec_mujoco --task omnitec_mujoco_stackbox --out-dir outputs/<new-dir> --seed 0
```

Isaac Sim omnitec-bot over ROS 2 (`--env isaacsim`, Linux host, see `docs/isaacsim.md`). The backend needs `rclpy`, so it runs in the ROS Python behind the sim bridge; `pai` connects with `--remote-url`. The bridge resets the sim, so never point it at a namespace another run is using:

```bash
scripts/isaacsim_sim_serve.sh --task isaacsim_stackbox --seed 0 --port 8795   # needs omnitec_stack_env.py --depth running (or add --env isaacsim_rgb)
pai run --remote-url http://127.0.0.1:8795 --out-dir outputs/<new-dir> --seed 0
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

`outputs/` is untracked and kept lean: the per-leg run metadata
(`decisions.jsonl`, `result.json`, `handshake.json`, transcript) IS the
record — it carries the rate evidence and the failure anatomy. Per-act
camera frames (`observations/`, ~961 MB across 75 legs on 2026-12-11) are
reproducible and get deleted for every leg except the current campaign's
success legs (consistency_m4 kept as the complete-config success evidence).
One-shot probe scratch dirs are removed once their findings are in
`docs/decisions.md` / `docs/roadmap.md`. The retired-probes manifest:
`scripts/README.md`.

## Platform quirks (Windows host)

- Development happens on Windows; simulators (LIBERO, RoboDojo) run under **WSL2** with `MUJOCO_GL=egl`. Cross-boundary communication must be host-portable (localhost HTTP/WS — no Unix-only sockets).
- Keep the tool env minimal; heavy dependencies live in sim envs or containers (Phase 4).
- Git on Windows shows LF→CRLF warnings on commit; they are benign.
