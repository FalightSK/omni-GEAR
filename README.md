# omni-GEAR

A clean-room, model-agnostic harness for **zero-shot and few-shot closed-loop robot manipulation**, with **MCP** (Model Context Protocol) as the universal robot interface.

The model selects objects from camera observations. The driver checks depth and executes bounded end-effector actions through MCP. The simulator supplies the success verdict. The project currently supports mock, LIBERO and dual-arm reBot T701 MuJoCo environments.

| Bowl to plate | Cream cheese to basket | Wine to rack |
|---|---|---|
| ![Bowl placement](docs/evidence/19i/bowl.gif) | ![Cream cheese placement](docs/evidence/19i/cheese.gif) | ![Wine rack contact](docs/evidence/19i/wine.gif) |

All three clips come from GPT-6 Luna on revision `40086a8`. The wine episode ended before release. The [fourth clip and state-by-state report](docs/verification-19i.md) show the previously unseen milk task.

## Verification status | 19 December 2026

**Box on Box passed 24/24 scripted trials and 1/2 live Luna attempts.** The first live gate stopped on a token guard before the second attempt moved. The table separates earlier task results from this new test. Every live trial used the simulator's native verdict and no demonstrations.

| Evaluation | Result | Reported tokens | What the recordings show |
|---|---:|---:|---|
| [LIBERO · Luna](docs/verification-19i.md) | 12/12 | 30,583 | Three consecutive states on each of four tasks. Nine releases. Wine ended with the bottle held in all three. |
| [LIBERO · SOL](docs/verification-19i.md#independent-sol-check) | 1/1 | 2,555 | Milk state 0, released. This was the single follow-up after Luna passed. |
| [T701-HT sorting · Luna](docs/verification-20.md) | 3/3 | 60,351 | Each hand released one cube. Both cubes stayed on their matching pads for 80, 64 and 60 ms. |
| [T701-HT Box on Box · Luna](docs/verification-23.md) | 1/2 | 52,391 | State 0 held a released stack for 130 ms. State 1 stopped during inspection. State 2 was skipped. |

[Full campaign report](docs/rollout-report.md) · [All 56 recorded episodes](docs/evidence/paid-episodes.csv) · [Offline reproduction](docs/testing.md#replaying-recorded-choices)

The three LIBERO samples use separate table, floor and kitchen scenes. Milk was a reserved task in the same floor scene family as cream cheese. On the nine matched sample states, Luna used **51.4% fewer tokens** than in earlier successful runs on different revisions. The [cost analysis](docs/verification-19i.md#cost-and-timing) describes the comparison.

### Box on Box

![A Luna rollout placing purple on the target before stacking orange on top](docs/evidence/23/first-pass.gif)

The robot must move the requested base to the green square, release it and measure its new position before moving the second box. The [controlled comparisons](docs/verification-23.md#controlled-comparisons) independently swap the colors, goal and order. The [coverage table](docs/testing.md#capability-coverage) explains which tasks test distinct abilities.

Repeating the successful 45 commands failed all three changes. With scripted choices and fresh measurements, the controller also passed [three trials with different box heights](docs/verification-23.md#changing-the-box-heights). These checks cover motion after selection.

### Two-arm sorting

![Luna lifts both cubes and releases each onto a matching pad while the wrist cameras track the grasps](docs/evidence/20/sort-1.gif)

Luna chooses a cube in each wrist view and a destination in the overhead image. The driver measures the targets and checks both grips. The evaluator checks actual support after release. [See both color arrangements and the limits of this test](docs/verification-20.md).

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
| [docs/plan.md](docs/plan.md) | Active plan and progress tracker |
| [docs/rollout-report.md](docs/rollout-report.md) | Campaign results, costs, failures and selected GIFs |
| [docs/handoff.md](docs/handoff.md) | Current checkpoint, reproducibility and open questions |
| [docs/objective.md](docs/objective.md) | Goals, scope and acceptance criteria |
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
