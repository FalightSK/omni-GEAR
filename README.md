# omni-GEAR

A clean-room, model-agnostic harness for **zero-shot and few-shot closed-loop robot manipulation**, with **MCP** (Model Context Protocol) as the universal robot interface.

The model selects objects from camera observations. The driver checks depth and executes bounded end-effector actions through MCP. The simulator supplies the success verdict. The project currently supports mock, LIBERO and dual-arm reBot T701 MuJoCo environments.

| Bowl to plate | Cream cheese to basket | Wine to rack |
|---|---|---|
| ![Bowl placement](docs/evidence/19i/bowl.gif) | ![Cream cheese placement](docs/evidence/19i/cheese.gif) | ![Wine rack contact](docs/evidence/19i/wine.gif) |

All three clips come from GPT-6 Luna on revision `40086a8`. The wine episode ended before release. The [fourth clip and state-by-state report](docs/verification-19i.md) show the previously unseen milk task.

## Verification status | 18 December 2026

**[GPT-6 Luna passed 12/12 LIBERO episodes](docs/verification-19i.md)** on one policy. Bowl, cream cheese, wine and previously unseen milk passed three consecutive initial states each. The gripper opened in nine episodes. LIBERO stopped all three wine runs while the bottle was still held. [GPT-6.1 SOL](docs/verification-19i.md#independent-sol-check) released the milk carton in a separate diagnostic.

**[Read the campaign results, costs and selected recordings](docs/rollout-report.md)**

Luna used 30,583 tokens. Across the nine sample states its usage fell 51.4% compared with earlier successful runs. [Replay the recorded choices](docs/testing.md#replaying-recorded-choices) to verify how the driver generated all 388 commands from fresh simulator observations without calling a model.

| Evaluation | Result |
|---|---|
| Original GPT-6 Luna sample tasks | Bowl, cream cheese and wine each reached 3/3 on different revisions |
| Step 19 first exposure to new tasks | 1/4 episodes passed across three tasks |
| [Step 19A](docs/verification-19a.md) | Tomato sauce to basket failed for both Luna and SOL before grasping |
| Step 19B | [Step 19B offline checks](docs/testing.md#step-19b-offline-transfer-checks) passed all 21 scripted placements across seven tasks, plus two additional tests on the original failed state. [Step 19B live check](docs/verification-19a.md#step-19b-live-check) on exposed tomato sauce state 0 scored Luna 0/1 and SOL 1/1. |
| [Step 19D](docs/verification-19d.md) | A plate and bowl shared one letter. Both models stopped before motion. The report shows the revised index. |
| [Step 19E](docs/verification-19e.md) | On the cookie box task Luna chose the wrong bowl and stopped before motion. SOL placed the correct bowl in 27 actions. |
| [Step 19F](docs/verification-19f.md) | Both stopped before motion. The revised controller subsequently moved the correct drawer bowl in three scripted tests. All ended before release. |
| [Step 19G](docs/verification-19g.md) | Luna 1/2 and SOL 1/1 on butter. The close-up and basket correction passed on three scripted selections. |
| [Step 19H](docs/verification-19h.md) | The gripper obscured one bowl in the ramekin task. Both models stopped before closing. |
| [Step 19I](docs/verification-19i.md) | 12/12 Luna on one policy, then 1/1 SOL on milk state 0. Rack stability after release remains unknown. |
| [T701-HT baseline](docs/testing.md#two-arm-sensor-baseline) | Both arms released their cubes in 3/3 scripted checks. A new autonomous simulation follows LIBERO acceptance. |

GPT-6.1 SOL passed [one exposed BBQ sauce case](docs/evidence/sol/bbq-state-0.gif) with the 512-pixel front view. The earlier Luna runs used 256 pixels. See the [improvement plan](docs/plan.md#step-19a-unseen-task-failure-analysis) for the comparison limits and next tests. The original wine runs reached native success before release. See the [active plan](docs/plan.md) for acceptance criteria and [handoff](docs/handoff.md) for the next evaluation.

The harness is simulation-only. Its clean-room design draws inspiration from [GPT-GEAR](https://github.com/6UOOON9/GPT-GEAR).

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

## Documentation

| Document | Contents |
|---|---|
| [docs/objective.md](docs/objective.md) | Goal statement, scope, non-goals, success criteria |
| [docs/architecture.md](docs/architecture.md) | System design, process topology, MCP tools, adapter interfaces |
| [docs/control-contract.md](docs/control-contract.md) | Bounded delta-EE servo control contract (v1.5) |
| [docs/icl-protocol.md](docs/icl-protocol.md) | In-context learning reference protocol (text steps first) |
| [docs/roadmap.md](docs/roadmap.md) | Frozen historical archive |
| [docs/testing.md](docs/testing.md) | Test tiers, monitoring, model-in-the-loop smoke runs, live viewer protocol |
| [docs/environment-setup.md](docs/environment-setup.md) | Conda, Windows/WSL2/Docker setup strategy |
| [docs/decisions.md](docs/decisions.md) | Decision log with rationale |

## Development environment

Python work uses **conda** (never system Python or venv):

```powershell
conda create -n pai python=3.12 -y
conda activate pai
```

Machine-local installation paths are kept out of the repo (see the untracked `*.local.md` notes, gitignored).

Details, WSL2/Docker strategy, and the tool-vs-simulator interpreter split are in [docs/environment-setup.md](docs/environment-setup.md).
