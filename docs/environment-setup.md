# Environment Setup (Strategy)

For [Step 19](rollout-report.md), use the Windows conda tool environment and separate WSL2 simulator environments below. D-066 sets the LIBERO front camera to 512 square, overhead and wrist to 256. The archived paid runs used 256 for all views. T701 assets are external. The simulator and tests read `urdf_path` and `mesh_dir` from `configs/environments/t701.yaml`. The defaults use `~/sim/` in WSL2. For an existing installation under `/opt/sim/`, set the two paths in that YAML file. No test edits are needed.

## Verify a checkout in WSL2

From the repository root, use each simulator's conda interpreter. The LIBERO helper supplies the source path and passes pytest flags through. For T701, set the source path explicitly. The built-in MCP server uses the same checkout as its driver even when another editable install exists.

```bash
bash scripts/wsl_sim_depth_test.sh -k libero_interface_via_mcp
PYTHONPATH="$PWD/src" MUJOCO_GL=egl "$HOME/miniconda3/envs/mujoco_t701/bin/python" -m pytest tests/sim/test_t701_pick_place.py -q
```

Status: **implemented** — tool env `pai` on Windows + isolated WSL2 sim envs (`libero`, `mujoco_t701`) bridged via localhost HTTP (`pai sim-serve` / `--remote-url`).

## Conda

All Python work on the Windows host uses **conda** (miniconda; adjust commands to your local installation).

```powershell
# create the tool environment (harness side)
conda create -n pai python=3.12 -y
conda activate pai
```

> Machine-local installation paths are intentionally kept out of the repo. Record them in an untracked `*.local.md` note next to this file (gitignored), e.g. `docs/environment-setup.local.md`.

- **Tool env (`pai`):** harness, MCP server, CLI, driver agent, ICL pipeline. Python 3.12.
- **Sim envs:** each simulator gets its own interpreter inside WSL2, with its own dependencies (see below). Never install simulators into the tool env.

## Two-interpreter split (hosted tools vs simulators)

The proven pattern from GPT-GEAR, kept for the same reasons — **amended by D-016**:

| | Tool side | Sim side |
|---|---|---|
| Where | Windows host, conda `pai` (dev/verification of mock tiers) | WSL2 (Ubuntu) |
| Contains | MCP server, session, controller, CLI/service, driver, ICL | LIBERO / RoboDojo / MuJoCo + their dependency trees |
| Talks via | localhost HTTP/WS (host-portable) | the same bridge |

**Current runtime modes (D-016 / D-057 / D-059):**
- **In-process WSL2:** run `pai` directly inside the sim conda env (`libero` or `mujoco_t701`) when no cross-env split is needed.
- **Cross-boundary HTTP bridge:** run `pai sim-serve --env <env> --task <task> --port 8795` in WSL2 and connect from Windows `pai` via `--remote-url http://127.0.0.1:8795` (including real-time `/live_frames` substep streaming to `--live`).

Rules (unchanged):

- Sim dependencies load only in the sim interpreter; the core never imports simulator code.
- Environment variables and paths for sims apply to subprocesses only.
- Cross-boundary communication must work Windows↔WSL (HTTP/WS on localhost; no Unix-only sockets).

## WSL2

- Install Ubuntu 22.04/24.04 via `wsl --install`.
- Offscreen MuJoCo rendering uses `MUJOCO_GL=egl`. For hardware GPU rendering on WSL2 (instead of CPU `llvmpipe`), export `GALLIUM_DRIVER=d3d12` and `MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA` alongside `MUJOCO_GL=egl`.
- Each simulator gets its own conda env inside WSL2:
  - `libero` — LIBERO / robosuite benchmarks (`LIBERO_CONFIG_PATH="$HOME/.libero"`).
  - `mujoco_t701` — MuJoCo ≥ 3.2 (`MjSpec`) for the custom dual-arm `reBot-Arm-T701-HT` (`t701`) environment.
  - `mujoco_omnitec` — MuJoCo ≥ 3.2 + scipy for the omnitec-bot MuJoCo environment (`omnitec_mujoco`, see [omnitec_mujoco.md](omnitec_mujoco.md)).

## Docker (Phase 4)

- Tool image runs the harness service; sim images wrap each environment's WSL dependencies.
- Docker Desktop on Windows uses the WSL2 backend, so sim images remain Linux-native.

## Model access

`pai drive` and `pai bench` read model config from a **gitignored `.env`** at the repo root (see `.env.example`; loaded by `cli/envfile.py`, real environment variables take precedence):

- **OpenAI Platform (default, D-060):** set `PAI_LLM_BASE_URL=https://api.openai.com/v1`, `PAI_LLM_MODEL` (e.g. `gpt-4.1-mini`), and `PAI_LLM_API_KEY` or `OPENAI_API_KEY` (override env var name via `--api-key-env`). The driver automatically uses `max_completion_tokens` on OpenAI endpoints and omits `temperature` for reasoning/`gpt-5` models.
- **Other OpenAI-compatible providers:** point `PAI_LLM_BASE_URL` and `PAI_LLM_MODEL` at any OpenAI-compatible chat-completions endpoint.

Rules: `.env` and `*.local.md` are gitignored — keys and personal paths never enter the repo or its history.

## Validation habits

- `wsl --status` and GPU/EGL smoke checks before starting Phase 1 adapter work.
- Keep the tool env minimal; everything heavy lives in sim envs or containers.
