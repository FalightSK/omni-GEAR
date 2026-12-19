# Project Objective

The current priority is to preserve correct ordering while adapting to a changed instruction or destination. In the [latest T701-HT test](verification-31.md#measured-outlines-on-83345e8), the robot recovered from three destination shifts. It still chose the wrong base once and stopped on both opposite signal rules. Requalify each ability on one frozen revision before claiming generalization.

On 18 December 2026, the [four-task LIBERO gate](verification-19i.md) passed three consecutive states for each of three distinct sample scenes and a reserved milk task. Milk tested a new object and instruction within the existing floor scene family. [Two-arm sorting](verification-20.md) then passed three states in the installed reBot T701-HT simulator. Wine placement after release, crossed transfers and physical hardware performance remain unverified.

On 19 December, [Box on Box](verification-23.md) introduced a sequential task in which the first object becomes the support for the second. The first Luna gate stopped after one success and a token stop before motion. The [coverage table](testing.md#capability-coverage) distinguishes five primary abilities. Position swaps, new box dimensions and additional seeds measure consistency within an ability.

The [matched evaluation](verification-31.md#matched-luna-comparison) on `938f809` established 15/15 primary successes and 3/3 moving-target recoveries with adaptive control. Selecting a permitted object from a visual cue and actuating an articulated switch remain open transfer problems. Keep the [individual trials](evidence/31n/results.md) distinct from subsequent development on these exposed tasks.

## Goal statement

Build a clean-room, model-agnostic harness for zero-shot and few-shot closed-loop robot manipulation with MCP as the robot interface. Measure whether the model can choose a strategy, revise it from physical observations and transfer it to new tasks. The [active goals](plan.md#acceptance-criteria) include consistency, recovery, cost and reproducibility.

The harness lets a large multimodal model (frontier API or locally deployed) directly control a simulated robot arm:

1. The model **observes** the scene through cameras and proprioception.
2. It **acts** by proposing bounded end-effector deltas or selecting a goal tied to a current camera observation. With the [adaptive policy](architecture.md#adaptive-execution), the driver turns the goal into individual bounded deltas and measures their effects.
3. It **adjusts** using execution feedback and fresh observations, in a closed loop.
4. It can **learn from demonstrations** in-context (few-shot / ICL) before and during the episode.

The environment — never the model — is the judge of success.

## In scope (v1)

- MCP server exposing the robot session (`observe`, `act`, `status`, `finish`, `read_reference`).
- Bounded delta end-effector servo control contract, per-arm, with declared budgets.
- Pluggable environment adapters:
  - **LIBERO** (first integration; validates the loop against a known baseline).
  - **RoboDojo** (dual-arm; second pre-built environment).
  - **Custom MuJoCo environments**, config-driven; default robot Franka Panda; any arm usable with valid model/description files.
- In-context learning from day one: text reference steps first; video frames and trajectories later.
- A built-in agent driver that wraps any text+image chat API, for headless and batch runs.
- Both a CLI and a headless service (REST/WS) over the same core.
- Episode recording, structured logging, and result summaries.

## Out of scope (for now)

- Real-robot hardware control. The control contract is designed to be hardware-portable, but no hardware backend is planned yet.
- Isaac-based simulators (RoboCasa, UniVTAC, RoboTwin) — they require Linux+GPU stacks beyond the chosen platform.
- Model fine-tuning, distillation, or training. All few-shot behavior is in-context.
- High-level motion commands in the core control protocol. The [optional driver](architecture.md#adaptive-execution) can compose multiple steps under bounded delta end-effector control.

## Success criteria

1. **Milestone 1:** a model completes LIBERO `libero_spatial/0` zero-shot, end-to-end, through the harness, with a recorded episode and an official success result.
2. Few-shot runs with text reference steps measurably work (episodes run, references delivered once, results recorded).
3. A custom MuJoCo environment can be defined via configuration alone (robot + scene + task) and driven by the model.
4. The same protocol drives at least two different environments (LIBERO + RoboDojo) with no protocol changes — proving adapter portability.
5. Unattended batch runs (queue of task × seed) complete without supervision and produce a summary.

## Current evaluation objective

The [adaptive evaluation](verification-31.md) tests whether a model can change object assignments, movement order and interrupted placements using current sensors. The [acceptance criteria](plan.md#acceptance-criteria) separate consistent completion, transfer, recovery, API usage and reproducibility. The current simulator pair is LIBERO and reBot T701-HT.

## Working mode

The [active plan](plan.md) tracks implementation and verification. The [original roadmap](roadmap.md) is archived. Keep sensor-based decisions, native scoring and replay results separate in every evaluation.
