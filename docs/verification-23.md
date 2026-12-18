# Box on Box | reBot T701-HT

**19 December 2026 · Steps 23–24 · Simulated robot**

The first GPT-6 Luna evaluation on `a6c0f18` stopped after **one success in two attempts**. The controller passed 24/24 scripted trials. Luna reached the controller on state 0. It spent state 1 inspecting the scene and stopped before commanding either arm. The required streak was incomplete.

## Live evaluations

### First gate

| State | Requested stack | Green square | Outcome | Actions | Tokens | Seconds |
|---:|---|---|---|---:|---:|---:|
| 0 | Orange on purple | Right | Stable for 130 ms | 45 | 20,617 | 16.801 |
| 1 | Orange on purple | Left | Token guard before motion | 0 | 31,774 | 15.141 |
| 2 | Purple on orange | Right | Skipped after state 1 | — | — | — |

![Luna places the purple base on the marker and then releases the orange box on top](evidence/23/first-pass.gif)

In state 0, the right hand moved purple first. The base qualified at step 408. The upper box crossed the lift threshold at step 520. Both hands opened. The released centers were about 2.83 mm apart horizontally. No motor command was rejected.

The [protocol](evidence/23/protocol.json) allowed 50 actions for Box on Box alone, 180 seconds and 75,000 tokens per episode. The [benchmark](evidence/23/bench_summary.json) spent **52,391 tokens** across 12 model requests. State 1 received a briefing, another observation and five rounds of depth inspection. Three depth patches exceeded the 1,024-pixel limit. The last was 33 × 32 pixels because the coordinates include both endpoints. At the eighth request the driver reserved 44,056 tokens with 43,226 remaining. It stopped before contacting the model. The 44,056 was a conservative estimate and incurred no charge.

The full two-arm prompt asked for a depth measurement before transport alongside an option that already measures the chosen regions. The paired driver had enough geometry to act on correct labels in the offline run. Luna never selected that transfer in state 1. Of the 52,391 reported tokens, 32,903 went to localization and 5,531 to the transfer decision.

[Sensor readings](evidence/23/sensor-checks.json) · [Recorded choices](evidence/23/recorded-choices.json) · [Source hashes](evidence/23/fingerprints.json) · [Paid ledger](evidence/paid-episodes.csv)

## Reproduction

A [physics replay](evidence/23/replay.json) matched the 45 accepted actions and two contact checks in state 0 with zero pose or grip drift. State 1 had zero actions. Its two completed depth probes and two contact checks matched, but strict image replay failed. The largest mean absolute channel difference across initial cameras was 0.00518 on a 0–255 scale. The replay retains its failed flag. All 196 camera references matched the digests of 194 distinct files. One unchanged wrist image was reused in each episode.

A separate [recorded-choice test](../tests/sim/test_t701_pick_place.py) passed both cases using the original prompt mode and all 12 saved replies. It regenerated the state 0 command hash and the state 1 token stop without inference. Reproducing a stop does not turn that attempt into a success.

## Step 24 | Shorter first decision

The first request now keeps the front image, labeled overhead and wrist views and measured arm state. It offers paired transfer, inspection or finish. A model can ask to inspect and then use the full controls. The driver rejects commands absent from the current request, including a motion returned during visual selection.

The [offline comparison](evidence/24/paired-replay.json) matched **1,527 of 1,527 commands** in 36 paired transfers. These were the 24 stacks, three sorting trials, six grasp regressions and three shared-tray trials. The first-request reserve for each stack fell from 30,082 to 24,073 tokens. This estimates the space the guard sets aside. The scripted replies cannot establish billed savings or whether Luna follows the shorter prompt.

The full-interface replay still reproduces the original failed inspection. The revised first request accepts the correct scripted choice in the same scene. Those results answer different questions. The former tests the failure diagnosis and the latter checks execution after the correct selection.

The [offline test record](evidence/24/offline.json) covers 335 unit and mock tests, 54 T701-HT simulator tests and 92 LIBERO simulator tests. Ruff passed. One LIBERO fixture initially submitted a depth request when only transfer preparation was available. We configured it for inspection, verified the advertised tools and checked both depth results. Its passing rerun counts once. Test totals include negative controls and reproduced failures.

## What the task measures

[Color sorting](verification-20.md) moves both hands at once to separate fixed pads. Box on Box has a dependency. The second destination comes into existence when the first hand releases the base. Moving the top early invalidates the episode. A controller that always moves the same hand first cannot pass states 0 and 2. Their starting boxes and green square occupy the same places, with opposite instructions.

The model chooses an arrangement and ordered image letters. The driver checks current depth, wrist pose, height above the operating surface and gripper motion. It observes the base again after the first hand clears the view. Only the simulator sees object identities, contact pairs, target coordinates and success timers. These checks can show that a load followed a hand. They cannot identify which color the user asked for.

The [native evaluator](../src/environments/t701/stack.py) requires the base to rise at least 25 mm, rest fully inside the marker for 60 ms with both grippers open, then support the independently lifted upper box. The final stack must remain upright, slow, free of robot contact and aligned within 10 mm for 120 consecutive milliseconds. The [protocol](testing.md#step-23-box-on-box-protocol) gives the full thresholds.

## Controlled comparisons

![Four scripted trials of Box on Box showing the reference layout and three independent changes](evidence/23/offline-controls.gif)

The four panels share a seed. Compare the reference with state 2 for the instruction, state 4 for the marker position and state 5 for the starting colors. Each changes one factor. These views use scripted selections, so they test the controller after the choice. The model receives its own images in the separate live evaluation.

As a negative control, we replayed the [same 45 commands](evidence/24/state-0-actions.json) from Luna's successful state 0 in all four layouts. [Only the reference passed](evidence/24/fixed-controls.json). The image-guided runs passed all four with the correct scripted selections.

| Change from state 0 | Fixed commands | What the evaluator observed |
|---|---|---|
| None | Pass | Purple rested on the target before orange moved. |
| Reverse the instruction | Fail | The robot touched purple first when orange had to be the base. |
| Move the marker | Fail | The correct base landed 68.9 mm from the new target along the left–right axis. |
| Swap the starting colors | Fail | The robot touched orange first when purple had to be the base. |

The fixed sequence still produced a stack in the wrong place or order. A picture of one box on another would have missed these errors. The controls check the evaluator and the need to adapt. They do not show whether Luna can select every order.

### Changing the box heights

We froze the [test settings and source hashes](evidence/24/height-protocol.json) on `e78ea3d` before changing the two 40 mm cubes to boxes 32 and 48 mm tall. The footprints, horizontal starts, targets and instructions stayed the same. The first run passed **3/3** using scripted selections from camera images. No controller parameters changed between conditions.

![Scripted state 1 with a 48 mm purple base followed by a 32 mm orange upper box](evidence/24/height-transfer.gif)

| State | Base / upper height | Measured support above floor | Actions | Center gap | Stable after release |
|---|---|---:|---:|---:|---:|
| 0 | 32 / 48 mm | 34.81 mm | 46 | 4.06 mm | 124 ms |
| 1 | 48 / 32 mm | 50.81 mm | 49 | 2.37 mm | 132 ms |
| 2 | 48 / 32 mm | 50.81 mm | 46 | 3.70 mm | 122 ms |

The [paired measurements](evidence/24/height-transfer.json) include the original runs, which measured the top of the released base at 42.81 mm above the floor. The marker itself is 3 mm tall. When the base height changed by 8 mm, the observed support height changed by the same amount. The controller generated different motions on every trial. State 1 left one action to spare. This checks adaptation to height on two known footprints and three layouts. Language selection, occlusion and different shapes remain separate questions.

### Failures found during development

- A tilted box struck the movable base while the hand was correcting sideways. One replay ended 11.7 mm off-center. The driver now projects the lowest edge from the measured grip height and width along the fingers. It slows before release and uses a tighter horizontal tolerance than vertical tolerance.
- A shadow split one box into two choices. A first change recovered the label but changed two historical sorting trajectories. The retained fix suppresses only a nested, touching patch with a similar median hue. A disconnected object of the same shade keeps its label.
- A half-resolution view shifted the estimated support center by a pixel. The driver remeasures at full resolution without an extra model request. A further trial still finished 11.1 mm off-center. It exposed the need for the tighter final alignment check.

## Offline measurements

The [measurements](evidence/23/offline.json) cover 1,108 actions, 264 local depth queries and zero model calls. All 24 runs ended with both grippers open, no premature interaction and no rejected action. At the freeze, Ruff passed, 325 unit and mock tests passed and all 44 T701-HT simulator checks passed.

| Seed | Passes | Actions by state, starting at 0 | Largest gap (mm) | Shortest final support (ms) |
|---:|---:|---|---:|---:|
| 0 | 8/8 | 45, 47, 46, 45, 45, 46, 45, 46 | 5.09 | 122 |
| 17 | 4/4 | 47, 47, 48, 45 | 5.69 | 144 |
| 29 | 4/4 | 47, 48, 47, 44 | 5.95 | 132 |
| 41 | 4/4 | 47, 47, 46, 46 | 5.95 | 126 |
| 53 | 4/4 | 45, 48, 44, 47 | 8.66 | 126 |

Each seed samples a pair of starting positions. The 24 runs exercise one stacking ability over five position samples. All informed development, so this is regression coverage. The [capability table](testing.md#capability-coverage) distinguishes sorting, stacking and the LIBERO tasks. The [parcel cases](verification-22.md) remain grip regressions. Arbitrary shapes, clutter, occluded supports, longer stability and physical hardware remain unverified.
