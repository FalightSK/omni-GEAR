# omni-GEAR

A clean-room, model-agnostic harness for **zero-shot and few-shot closed-loop robot manipulation**, with **MCP** (Model Context Protocol) as the universal robot interface.

The model identifies objects in camera views. With `--policy adaptive`, it also chooses which hand acts first and where to place an object if the destination moves. A local controller checks depth, grip and clearance and sends bounded end-effector actions through MCP. Only the evaluator sees simulator ground truth. The project supports mock, LIBERO and dual-arm reBot T701-HT MuJoCo environments.

| Bowl to plate | Cream cheese to basket | Wine to rack |
|---|---|---|
| ![Bowl placement](docs/evidence/31n/bowl.gif) | ![Cream cheese placement](docs/evidence/31n/cheese.gif) | ![Wine rack contact](docs/evidence/31n/wine.gif) |

These recordings show GPT-6 Luna on frozen revision `938f809`. The wine episode ended while the gripper still held the bottle. The [state table](docs/evidence/31n/results.md) separates native success, release and stable support.

## Verification status | 19 December 2026

**Latest controller** · [ReBot T701-HT results and recordings](docs/verification-31.md#measured-outlines-on-83345e8) on `83345e8` show 7/10 successes. Sorting and recovering from moved pads each passed 3/3. One stack used the wrong base and both signal trials stopped before motion. Adaptive remains opt-in. The last complete primary pass was on [9e844a9](docs/verification-31.md#selection-and-tracking-on-9e844a9).

### Matched comparison on 938f809

**Adaptive passed 15/15 primary episodes and 3/3 moving-target recoveries.** Both transfer tests fell short. The robot turned on the stove in 0/3 cases and chose the permitted cube in 1/3 Signal Select scenes. Generalization to new manipulation skills remains open.

| Same 24 starting states | Native successes | Tokens per attempt | Tokens per success |
|---|---:|---:|---:|
| Adaptive | 19/24 | 5,624 | 7,104 |
| Assisted | 13/24 | 5,593 | 10,326 |
| Minimal | 0/24 | 20,979 | Undefined |

The [matched comparison](docs/verification-31.md#matched-luna-comparison) includes every failure and uses the same GPT-6 Luna model, episode limits and initial poses. Minimal hit the token guard in all 24 trials, including 12 before motion. Adaptive spent 0.55% more tokens overall than assisted and completed six more episodes. All results are from simulation.

| Two-arm sorting | Corrected placement after a shift | Failure on a protected cube |
|---|---|---|
| ![Luna sorts both cubes](docs/evidence/31n/sort.gif) | ![The controller pauses to revise the destinations](docs/evidence/31n/recovery.gif) | ![The robot moves a cube it should leave alone](docs/evidence/31n/protected.gif) |

### Earlier assisted baselines

The following runs used separate revisions. They remain useful for comparing behavior over time.

| Evaluation | Result | Reported tokens | What the recordings show |
|---|---:|---:|---|
| [LIBERO · Luna](docs/verification-19i.md) | 12/12 | 30,583 | Three consecutive states on each of four tasks. Nine releases. Wine ended with the bottle held in all three. |
| [LIBERO · SOL](docs/verification-19i.md#independent-sol-check) | 1/1 | 2,555 | Milk state 0, released. This was the single follow-up after Luna passed. |
| [T701-HT sorting · Luna](docs/verification-20.md) | 3/3 | 60,351 | Each hand released one cube. Both cubes stayed on their matching pads for 80, 64 and 60 ms. |
| [T701-HT Box on Box · Luna](docs/verification-23.md) | 1/2 | 52,391 | State 0 held a released stack for 130 ms. State 1 stopped during inspection. State 2 was skipped. |

[Full campaign report](docs/rollout-report.md) · [Paid episode ledger](docs/evidence/paid-episodes.csv) · [Offline reproduction](docs/testing.md#replaying-recorded-choices)

The three LIBERO samples use separate table, floor and kitchen scenes. Milk was a reserved task in the same floor scene family as cream cheese. On the nine matched sample states, Luna used **51.4% fewer tokens** than in earlier successful runs on different revisions. The [cost analysis](docs/verification-19i.md#cost-and-timing) describes the comparison.

### Box on Box

| Place purple first | Place orange first |
|---|---|
| ![Luna moves purple first and stacks orange on top](docs/evidence/31n/base.gif) | ![Luna moves orange first and stacks purple on top](docs/evidence/31n/box.gif) |

These two [adaptive runs](docs/verification-31.md#primary-tasks-and-recovery) start with the same arrangement. The instruction changes which box must be the base. Luna chose the order in a single call per episode.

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
| [docs/verification-31.md](docs/verification-31.md) | Adaptive control, transfer, recovery and matched comparisons |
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
