# Environment Setup (Strategy)

Use the Windows conda tool environment and a separate WSL2 environment per simulator. For the [current LIBERO evaluation](verification-19i.md), the front view is 512 × 512 and the wrist and overhead views are 256 × 256. The [original Luna campaign](rollout-report.md#original-campaign) used 256 × 256 for every view.

The [T701-HT configuration](../configs/environments/t701.yaml) defines four 512 × 512 cameras. The [shared tray](../configs/tasks/t701_pick_place.yaml) and [sorting task](../configs/tasks/t701_sort_pads.yaml) use the same external robot assets. Both the tests and the simulator read `urdf_path` and `mesh_dir` from this configuration. The defaults use `~/sim/` in WSL2. If your assets are elsewhere, update these paths locally. A missing simulator or missing robot assets can skip a test. Check the pass and skip counts before reporting a result.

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

## Docker (Phase 4)

- Tool image runs the harness service; sim images wrap each environment's WSL dependencies.
- Docker Desktop on Windows uses the WSL2 backend, so sim images remain Linux-native.

## Model access

`pai drive` and `pai bench` read model config from a **gitignored `.env`** at the repo root (see `.env.example`; loaded by `cli/envfile.py`, real environment variables take precedence):

- The [example configuration](../.env.example) selects `gpt-6-luna`, a 4,096-token reply cap, 75,000 tokens per episode and one recent image observation. Set `PAI_LLM_API_KEY` or `OPENAI_API_KEY` locally. The key environment variable can also be selected with `--api-key-env`.
- The driver uses Chat Completions with reasoning disabled for Luna. The [conditional SOL diagnostic](testing.md#conditional-sol-verification) uses a separate Responses request and a 150,000-token guard. Keep its score separate.
- For an OpenAI-compatible Chat Completions endpoint, set `PAI_LLM_BASE_URL` and `PAI_LLM_MODEL` to the desired provider and vision model.

Keep secrets and machine-specific paths in ignored `.env` and `*.local.md` files. Setting a token limit does not authorize an online run. See the [evaluation order](testing.md#verification-order) first.

## Validation habits

- `wsl --status` and GPU/EGL smoke checks before starting Phase 1 adapter work.
- Keep the tool env minimal; everything heavy lives in sim envs or containers.
