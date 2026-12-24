# omni-GEAR architecture

**Approved design · RGB MCP prototype implemented.** [Milestones and acceptance criteria](plan.md) · [Interactive walkthrough](architecture-report.html) · [Runtime contract](control-contract.md)

## Core principle: model-driven control

Help a lower-cost model manipulate objects reliably by delegating free-space travel. The model interprets the instruction, identifies objects in RGB and chooses each arm, viewpoint, measurement, endpoint, contact action and recovery. No external object detector, candidate menu, second planner, task-specific skill or automatic strategy change belongs in this design.

Use one model loop over MCP. The Session validates requests, enforces budgets and safety, records the result and returns fresh feedback. Only a bounded end-effector delta advances the robot. The evaluator alone may use hidden identities, poses and success predicates. The project targets LIBERO and reBot T701-HT simulation.

## RGB driver revision

**Vertical guidance candidate after [episode 889](rollout-report.md#episode-889).** The previous model made 27 unsuccessful position queries. The new model-facing interface requires no point correspondences. In [episode 890](rollout-report.md#episode-890), Luna moved but chose incorrect horizontal destinations. The next revision adds camera orientation cues.

### Reading the camera axes

Each image has an `image_xy` entry. It projects the world X and Y axes onto the camera’s right and up vectors at the image center and rounds to eight directions. A projected length below 0.25 is unclear. Missing or invalid orientation returns unknown. Recompute on each capture, including wrist rotation. These labels describe a moving point seen by a fixed camera. Moving the camera itself can reverse apparent scene motion.

A T701 overhead view shows +X down and +Y right. A target below the hand suggests increasing X at the same height. The labels provide no distance. The model chooses a relative offset for `act` or an absolute endpoint for `reach` using the current hand pose.

### What reaches the model

1. The driver fetches the initial synchronized images automatically. Every turn contains the same system message, one JSON user message and a single RGB mosaic. The message carries the command, per-arm limits, view rectangles, current feedback, up to three recent interactions, remaining tokens and seconds, and an optional model note.
2. The model chooses one exposed tool. Direct control excludes reach. The first extra observation on a frame refreshes the images. The driver then withholds observe until the frame changes. This eliminates repeated identical refresh requests through the offered tools, while leaving measurement, finish and motion available. A call to a withheld tool ends the session as invalid. No action is forced.
3. Every non-finish call can include a note. The driver strips it before MCP dispatch and keeps the first 240 characters for this episode. Omission preserves the note and an empty string clears it. The note is a hypothesis supplied by the model, never verified state. It cannot bypass a guard or select a tool.
4. After act or reach with fresh state, measured_delta_m reports each arm’s end-effector position change in world meters over the whole request. The model compares this with its command, contact and images. Displacement alone cannot establish payload retention. No new object labels or success signals enter the loop.

### DepthPro2-B research experiment

The shadow observer reads saved overhead and wrist RGB frames, loads one local model and writes maps to a sibling directory. It has no policy communication channel. These files are for evaluation only.

For offline mode L, the model selects a target and bare surface in a single image. Use calibrated focal length and camera rotation to project optical-axis depth into vertical distance in two 5×5 patches. Reject a table discrepancy above 5 mm or patch spread above 10 mm. Compare the target with the known surface plane and measured hand reference. Patch percentiles do not bound systematic prediction error. No metric XY or object identity is returned. [Results](rollout-report.md#episode-892).

### Optional vertical guidance

Use all current views for context and visual alignment. The model can issue direct bounded actions without measuring anything. It may still delegate travel to an explicit world endpoint when it has enough evidence. No transition is automatic.

For a rough height comparison, the model names a visible wrist or overhead view and supplies its own estimated target feature height range above the same work surface used by robot telemetry. The camera records the source of that judgment. The server reads only the synchronized end-effector height for the selected arm. It uses no depth image, hidden object pose, detector or task-specific rule.

Example request for a target feature thought to be 25–45 mm above the work surface

```json
{"frame": 20, "arm": "robot1", "camera": "birdview", "target_height_mm": [25, 45]}
```

At an end-effector reference height of 106 mm, the estimated gap is [61, 81] mm. Positive means above, negative means below and a range spanning zero leaves the ordering uncertain. The interval reflects only the model’s supplied range. It does not include calibration error, fingertip offsets or prove horizontal alignment. Never use the result as an automatic descent distance.

Omit the range if the target is hidden or its support height is unknown. The result then reports surface-relative robot height only. Missing surface telemetry yields no estimate. Replay recomputes the interval from the recorded request and replayed arm state. Historical pixel calls still use the offline ray solver.

### Verification

The unit tests cover signed intervals, missing references, invalid ranges, stale frames and the query cap. The transport tests check camera restrictions and replay. Scripted LIBERO and T701-HT tests request an overhead estimate before a short motion and compare the returned interval with current arm telemetry. These tests do not establish the quality of the model’s height estimates. A fresh online smoke test should check repeated calls, purposeful displacement, contact and verified outcome.

## Five model-facing tools

| Tool | Responsibility |
|---|---|
| `observe` | Return RGB, robot state, available contact signals, frame identity and remaining budget. |
| `estimate_position` | Compare end-effector height with a rough model estimate from a wrist or overhead view. |
| `reach` | Track one model-selected free-space pose while preserving the chosen arm and current grip. |
| `act` | Apply one model-selected bounded translation, rotation or gripper command. |
| `finish` | Report the observed outcome, a blocker or a clarification request. Independent scoring decides success. |

**Reaching** delegates bounded increments toward one endpoint. The model judges free space from all current images. Enforce reachability and measured motion limits at each step. The simulation does not require advance proof of the complete path. Stop on arrival, unexpected contact, stale measurements, inadequate progress or a limit. Report actual pose, residual, contact, stop reason and consumed actions. Reuse validated parts of the position controller. Never continue into a grasp or select another objective.

**Operating** gives the model direct feedback after each action. It may adjust alignment, test a grasp, change contact strategy, release or recover. Local safeguards interrupt motion without waiting for inference. Direct actions remain available in free space. Either intent may repeat or be skipped. No forced handoff or returning phase.

For example, the model may select a bowl rim, request another view to resolve its height, reach above it and use direct corrections to grasp. A transfer requires a new decision. A failed grasp never triggers an automatic retry.

## Sensor contract

Freeze one mode for each experiment. Declare camera calibration, available views and supported measurements in the handshake. Always keep depth maps local. No privileged geometry, simulated depth or ground-truth labels in G or L.

| Mode | Source and limits |
|---|---|
| G · primary | RGB plus synchronized robot height. The model estimates a target-height range from wrist or overhead RGB when useful. |
| L · software experiment | Same RGB with a local metric depth estimator. Validate scale by range and scene before using metric output. |
| R · sensor reference | Registered RGB-D. Deproject using intrinsics and the robot-to-camera calibration at exposure time. Reject missing, mixed or stale readings. |

### Active perception experiment

Use all synchronized RGB views. Wrist images show local grasp and alignment. Check external images for arm occlusion, the destination and surrounding objects. The model may request one bounded [wrist-relative arm adjustment](control-contract.md#wrist-relative-arm-inspection), then reassess every view. The arm and any payload move together. External cameras remain fixed. This experimental command has no authority to certify clearance. The separate virtual camera rail is excluded from this approach.

## Scope check for policy changes

1. Can the capability transfer to another task without naming an object, color, layout or scripted sequence?
2. Does the model choose every change of objective, view, arm, grip and recovery?
3. Can the controller stop independently and explain uncertainty or interruption without leaking scoring information?
4. Are a transfer case and a negative control covered by offline tests?

## Implementation boundary

The playground still uses the v1.5 contract. The opt-in v2 driver exposes rgb_direct and rgb_reach. The simulator allows bounded travel with feedback. No table-grid threshold or independent workspace certificate is required. The controller can detect contact after it occurs and cannot guarantee collision prevention. See [testing](testing.md) for the acceptance gates.
