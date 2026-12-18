# Step 31 | Does the robot change its plan?

This evaluation asks whether the model can select a goal, the controller can act on current measurements and the system can change course without seeing the evaluator's answer. A fixed command recording provides a control. All results refer to simulation.

## What counts

| Trial | Main difference | Evidence needed |
|---|---|---|
| Bowl Pickup | Several plausible bowls share a workspace | Select the bowl between the two named landmarks and place it on the plate. |
| Cream Cheese to Basket | A low package has to clear a rim | Inspect the chosen package, the basket and the release. |
| Wine to Rack | The source is tall and the support slopes | Report native contact and the measured gripper state separately. |
| Color Sorting | Both arms can move together | Lift both cubes, open both hands and leave each cube on its matching support. |
| Box on Box | The first object must become a stable support | Check which hand acts first, when the base settles and when the second lift begins. |
| Shifted pads | One or both destinations move after pickup | Identify the change, interrupt transport, obtain a new choice and place the same loads. |
| Reserved LIBERO task | The policy has received no examples from the held-out task | Keep the [reservation order](evidence/31/reservation.json), identify the new demand and score the native verdict. |
| Signal Select | A third visual cue rules out one of two possible actions | Leave the indicated cube untouched while moving only the other one. This is an [authored challenge](evidence/31/signal-reservation.json). |

The five primary tasks use states 0, 1 and 2 on one revision with seed 0. Each task must pass all three in order. A failure ends that streak. A new revision starts afresh. Extra measurement trials cannot complete an earlier streak. Milk and earlier exploratory tasks are exposed regressions. A change of seed, color or object size alone does not establish a new ability.

## Controls and independence

Box on Box states 0 and 2 use the same geometry and colors. The instruction reverses the base and top. State 4 changes only the target. Keep state 4 outside the primary denominator. Compare these choices with the [fixed stack commands](evidence/24/state-0-actions.json).

The [seven scripted assignments](evidence/31b/controls.json) produced 293 accepted actions. All four reference command hashes match their recorded controls. Fixed commands failed the instruction, target and color changes for the stack. They passed all three ordinary sorting scenes and failed all three shifts. These controls test physical execution and causal sensitivity. They do not measure independent recognition.

The [moving pads](../configs/tasks/regression/shifted_pads.yaml) follow a predetermined physical schedule. Native simulation steps 241 through 320 move the right pad, the left pad or both. The instruction is unchanged. The evaluator has no access to the model's proposed path when it moves a pad. The [fixed sorting commands](evidence/29/nominal-commands.json) were recorded before the disturbance test.

No independently authored, unused T701 benchmark was available locally. The [new cue task](../configs/tasks/t701_signal_select.yaml) uses a rule reserved after the driver was implemented. It tests conditional selection and the ability to leave an object alone. This remains a separate form of evidence from a previously unseen external benchmark.

## Protocol and costs

Each policy receives the same instruction and the same sensor configuration for a given case. The one-observation window limits image history. Every accepted movement uses the bounded end-effector `act` interface. The model receives no demonstration or information from earlier episodes. The controller cannot use native labels to choose an object. A depth measurement can support a physical claim such as a lift, but it cannot establish which product was picked.

Use GPT-6 Luna, 75,000 total tokens per episode, replies of at most 4,096 tokens, 24 depth reads, 180 seconds and 40 actions. Only Box on Box allows 50 actions. The one conditional [SOL diagnostic](verification-25.md) is outside the comparison.

The comparison requires matching identities, limits, initial poses and runtime fingerprints. Compare every original first frame against the adaptive camera on the same state. The maximum accepted mean absolute difference is 0.05 on the 8-bit scale per image. Record strict differences separately. The [LIBERO inputs](evidence/31/libero.json) and [T701 assets](evidence/31/t701.json) are hashed.

Count all reported usage on failures. Compute tokens per attempt and per native success and separately compare states that both policies passed. A policy with zero successes has no defined token cost per success. Lower usage counts as a saving only on a complete comparison with at least the minimal policy's native success rate. [Reproduction instructions](testing.md#matched-comparisons) cover the offline checks.

## Rehearsal

The [first freeze](evidence/31a/protocol.json) had no paid comparison episodes. An offline test with explicit finish calls exposed an accounting mismatch. The driver can leave the stop reason empty when the recorder reports `finished_by_client`. The checker now verifies that fallback while retaining both raw fields. All 18 episodes of the corrected offline rehearsal reconciled. Rehearsal tokens are synthetic and excluded from the [ledger](evidence/paid-episodes.csv). The [new protocol](evidence/31b/protocol.json) and [fingerprints](evidence/31b/files.json) include the updated checker.


The second freeze also stayed offline. In all three shifted scenes the release check tried to read a 25th depth patch. The first correction shared the 24 allowed reads fairly, but a falling cube left one hand without a second settled observation. The final correction waits one tick after opening when only two full observations fit. Both hands recheck color and fresh world coordinates. Only a small pixel search window can carry over for one frame from a stationary wrist. [Before and after](evidence/31b/support.json) shows identical command hashes, zero denials and two consecutive support readings per hand across all three scenes. Replaying three earlier Luna decisions reproduced all 119 actions.


## First live freeze

Luna passed 12 of 13 attempts on [a204885](evidence/31c/protocol.json). Four tasks passed three times in a row. The first Cream Cheese trial stopped after inspecting the scene. This revision missed the 15/15 primary gate and neither transfer task was opened.

| [Purple base](evidence/31c/gate31c_a_box/choices.json) | [Orange base](evidence/31c/gate31c_a_box/audit.json) |
|---|---|
| ![State 0 places purple before orange](evidence/31c/purple-base.gif) | ![State 2 places orange before purple](evidence/31c/orange-base.gif) |

The two recordings share the initial geometry. Luna chose B first in state 0 and C first in state 2. The native evaluator recorded a stable base before the top lift for all three stacks. Both hands opened. The stack's final stability comes from the evaluator. The controller did not have two independent readings of the final stack.

| Task | Native | Accepted actions by state | Reported tokens |
|---|---:|---|---:|
| [Bowl](evidence/31c/gate31c_a_bowl/bench_summary.json) | 3/3 | 21, 21, 23 | 7,875 |
| [Cream Cheese](evidence/31c/gate31c_a_cheese/bench_summary.json) | 0/1 | 7 | 2,620 |
| [Wine](evidence/31c/gate31c_a_wine/bench_summary.json) | 3/3 | 37, 36, 37 | 19,861 |
| [Sorting](evidence/31c/gate31c_a_sort/bench_summary.json) | 3/3 | 37, 37, 36 | 4,140 |
| [Box on Box](evidence/31c/gate31c_a_box/bench_summary.json) | 3/3 | 45, 47, 46 | 3,957 |

The [selection trace](evidence/31c/gate31c_a_cheese/choices.json) shows a request to compare G, which was already in the current view. The driver kept the old front crops alongside a new comparison that contained the same crops. Its next request needed a conservative 73,048-token reserve with 72,380 left. This stopped the episode before contact. Actual usage was 2,620 tokens.

In the [offline regression](evidence/31c/crop-review.json) the old request reserved 72,948 and stopped. Removing only the superseded crop panel lowered the reserve to 56,431 on the same input. The wrist close-up, orientation, full comparison, tool responses and safety margin remain. All three scripted comparisons ended in native success. No extra model calls were made for the diagnosis.

Luna used 38,453 tokens over 24 requests. All 13 strict replays passed. Replaying the [recorded choices](evidence/31c/reproduction.json) reproduced all 430 actions and outcomes, including the early stop. The native predicate ended all three wine trials with the gripper closed.
