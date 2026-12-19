# Step 31 | Does the robot change its plan?

**Latest revision** · [7/10 in the T701-HT regression test](#measured-outlines-on-83345e8) · [Last complete primary pass](#selection-and-tracking-on-9e844a9) · [Remaining work](#next-verification)

This evaluation asks whether the model can select a goal, the controller can act on current measurements and the system can change course without seeing the evaluator's answer. A fixed command recording provides a control. All results refer to simulation.

**Latest matched evaluation** · [Results](#frozen-results-on-938f809) · [Every state](evidence/31n/results.md) · [Costs and timing](#cost-and-timing) · [Transfer failures](#limits-of-transfer) · [Replay coverage](#reproducibility-of-the-75-trials)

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

## First complete primary and recovery runs

[Revision 4b18406](evidence/31d/protocol.json) passed the five primary tasks 15/15, then passed all three physical perturbations. The first reserved LIBERO case failed on state 0. This closed the qualifying attempt. We deferred Signal Select to preserve its first test. The 20 episodes here cost 71,683 reported tokens.

| Luna adaptive | Native | Calls | Actions | Tokens | Evidence |
|---|---:|---:|---:|---:|---|
| [Bowl](evidence/31d/gate31d_a_bowl/choices.json) | 3/3 | 6 | 65 | 7,877 | All three released on the plate. |
| [Cream Cheese](evidence/31d/gate31d_a_cheese/choices.json) | 3/3 | 11 | 105 | 22,408 | One recovery after an invalid field. |
| [Wine](evidence/31d/gate31d_a_wine/audit.json) | 3/3 | 9 | 110 | 16,269 | Native success ended each run with the gripper closed. |
| [Sorting](evidence/31d/gate31d_a_sort/audit.json) | 3/3 | 3 | 110 | 4,140 | Two open hands and consecutive support readings. |
| [Box on Box](evidence/31d/gate31d_a_box/audit.json) | 3/3 | 3 | 138 | 3,957 | Both released. The evaluator verified base order and final support. |
| **Primary total** | **15/15** | **32** | **528** | **54,651** | Three consecutive states per task. |
| [Shifted pads](evidence/31d/gate31d_a_drift/audit.json) | 3/3 | 6 | 109 | 10,245 | Replanned while holding the cubes. |
| [Changed stacking target](evidence/31d/target31d_a_box/audit.json) | 1/1 | 1 | 45 | 1,319 | Separate causal control. |
| [Cabinet holdout](evidence/31d/gate31d_a_hold/bench_summary.json) | 0/1 | 3 | 0 | 5,468 | The grasp check stopped before motion. |

In Cream Cheese state 2, Luna added an unsupported reason field. The driver rejected the request before motion. Luna used the full controls, observed again and issued an explicit pick and place program. The trial passed at 17,067 tokens. Neither this case nor the other two needed the revised comparison sheet. The offline comparison regression remains the direct evidence for that change.

![Luna corrects a 40 mm change to the right target while both grippers hold cubes](evidence/31d/recovery.gif)

The three [revisions of held goals](evidence/31d/gate31d_a_drift/choices.json) followed interruptions at simulation steps 420, 400 and 400. The measured X corrections were +44 mm on the right, -38 mm on the left and +44/-41 mm on both. The evaluator moved each affected pad by 40 mm. All six hands confirmed persistence across fresh support readings.

The [instruction control](evidence/31d/order-control.json) compared states 0 and 2. Their initial arm poses matched. Across four camera pairs the largest mean absolute pixel difference was 0.00268 on an 8-bit scale. Reversing the instruction changed the first closing hand from right to left on action 5. In the [target-only control](evidence/31d/target31d_a_box/choices.json) the order stayed the same as state 0. Moving the target 60 mm shifted the final base 59.3 mm along that axis.

The first reserved ID, `libero_goal/4`, asks for placement on a cabinet about 23 cm above the work surface. Luna chose the bowl and cabinet. A partial patch spanned 53 mm while the initial jaw opening measured 41 mm. The hand obscured the bowl in the overhead image. After the failed attempt this case is a development regression. An elevated destination also changes the required transport height. A successful scripted correction cannot earn credit for transfer.

All 20 [recorded decision sequences](evidence/31d/reproduction.json) reproduced the 682 actions and all outcomes. Strict replay passed 19/20. On the [stationary cabinet attempt](evidence/31d/gate31d_a_hold/replay.json) the initial front image differed by a mean of 0.0000051 on the 8-bit scale. All 13 depth checks and the contact check matched.

## Elevated and recessed supports

The failed cabinet episode exposed two assumptions. A partial depth window could look wider than the resting jaw opening, and the default transport margin could put the wrist beyond a reachable height. The adaptive driver now moves the arm clear when the measured opening and patch disagree or multiple distinct robot hits dominate the view. Old letters expire. The model receives the new image and selects the source and destination again.

A verified inner rim can tilt during transport. Its measured radius, contact offset and wall height give a bound on how far it can swing below the pinch. The controller checks the swept corridor with that load. It leaves the cabinet height out of the moving load. Recessed and tilted rings need agreement from two depth windows. A settling grip permits another vertical check. A changed grip during transport interrupts horizontal movement until a fresh wrist pair supports the lift. Same-frame measurements can be reused for localization, never as a second observation of motion.

The [offline records](evidence/31d/transfer-regressions.json) include intermediate probes, failed attempts and the final nine scripted checks. During development, drawer state 1 spent a needed depth read remeasuring a stationary window. State 2 showed a rising rim with the jaws starting to spread. In the final checks state 1 required a new wrist pair during transport, and state 2 required a third vertical measurement. Both passed within 24 depth reads.

| Scripted task | Native | Accepted actions | Depth reads | Observed release |
|---|---:|---|---|---:|
| Elevated cabinet | 3/3 | 35, 35, 34 | 22, 20, 22 | 1/3 |
| Bowl from drawer | 3/3 | 34, 37, 38 | 19, 23, 22 | 0/3 |
| Tilted bowl | 3/3 | 38, 37, 37 | 21, 21, 21 | 0/3 |

In eight cases the simulator ended on contact with the gripper commanded closed. The test can establish the measured approach, lift and native verdict. It cannot establish stable release in those eight cases. All three tasks are exposed and excluded from transfer credit.

## Confusing a starting surface with a destination

[Revision fc70598](evidence/31e/protocol.json) passed 9 of 11 primary attempts. Bowl, Box on Box and sorting each passed 3/3. Cream Cheese and Wine both failed state 0. Neither transfer case was opened. The [separate cabinet regression](evidence/31e/regression31e_a_cabinet/choices.json) failed state 0. These 12 episodes used 36,647 tokens, including 5,857 for the cabinet.

| Failure | What the recordings establish | Consequence |
|---|---|---|
| [Cream Cheese](evidence/31e/gate31e_a_cheese/audit.json) | Luna chose the cheese. It described a level surface and selected a second package. Both patches were about 18 mm high. The final cheese and butter positions differed by about 11 mm horizontally. | The fingers opened over the butter. The remaining 13 actions could not cover another transfer. |
| [Wine](evidence/31e/gate31e_a_wine/choices.json) | The measured destination H was sloped. Luna described the flat counter below the source and chose a level surface for H three times. | The driver refused the transfer. Four actions had moved the empty hand to survey the scene. |
| [Cabinet](evidence/31e/regression31e_a_cabinet/audit.json) | After the arm moved aside, H was a 51 mm raised ring. Luna selected a different circular patch E, about 30 mm high. | The driver could not verify a pinch. It made no pick attempt. |

![The robot lifts the requested package but releases it onto another package](evidence/31e/wrong-support.gif)

The same word, `support`, described the starting surface in one field and the destination geometry in another. Changing the explanation alone also let the same failed proposal pass the duplicate check again. The physical geometry gives a way to flag these conflicts without deciding which object the instruction names.

All 12 strict replays matched. The [decision replays](evidence/31e/reproduction.json) used the same 22 calls and reproduced all 348 commands, including the misplaced package.

## Separating source and destination decisions

[The revised dialogue](decisions.md#d-090---separate-pickup-geometry-from-final-placement) asks how the robot should grip the source and where the object must end up. A description of what lies below the source is separate. Rephrasing that description cannot override conflicting measurements. A low, narrow destination that resembles a second thin object requires another decision before placement. A wider tray can have the same height without triggering that check.

The [three scripted checks](evidence/31e/role-regressions.json) supplied the failed physical choices again. In each case four actions cleared the view, then the driver refused the conflicting proposal without moving. For Cream Cheese the test ended with both packages untouched and a native failure. Scripted corrections for Wine and the cabinet reached native success in 37 and 35 total actions. The three tests passed their respective assertions. None supplies evidence of live model recognition.

## Live results with separate pickup and placement decisions

[Revision db1f0bf](evidence/31f/protocol.json) passed the primary tests 15/15 with 24 Luna calls, 528 bounded actions and 32,951 tokens. Each LIBERO episode took two calls. Each unperturbed two-arm episode took one. The Wine runs ended with the hand closed. Moving supports passed 3/3 with 10,245 tokens. Both hands verified persistence on each run. The [changed target](evidence/31f/order-control.json) passed separately at 1,319 tokens.

The [exposed cabinet regression](evidence/31f/regression31f_a_cabinet/choices.json) stopped after the survey at 5,878 tokens. In the refreshed image, patch I was entirely inside H. Their measured heights agreed within 0.2 mm. Luna initially chose I, then H, the verified bowl rim. Both selections named G as the rival. That point was on the robot. The tool offered G even though the evidence check rejected it. No contact followed.

All 20 strict replays matched. The 20 episodes together used 50,393 tokens. The independent LIBERO candidate and authored T701 challenge remained sealed while correcting the discrepancy between offered and admissible comparisons.

The [decision replays](evidence/31f/reproduction.json) reproduced all 686 commands from 34 recorded replies and all 20 outcomes.

## Invalid comparisons

The comparison menu now excludes known robot hits. When the model asks for a rim pinch, a small window entirely inside one verified rim counts as a fragment if it is at most half the size in each dimension and the heights agree within 2 mm. A distinct height, partial overlap, multiple possible parent rims or a request for a spatial relation keeps the original candidates available. The driver never substitutes a different grasp point.

The [two scripted corrections](evidence/31f/contrast-checks.json) exercise the 31E and 31F failures. The original 31E regression expected a rejection at the rim check. The new menu caught the repeated crop earlier. The revised test corrects only that comparison first and still requires the driver to refuse the wrong source. On the 31F episode the driver declines the small patch and the occluded rival. Both traces have 4 survey actions, zero actions on each invalid decision, and 31 actions after the final scripted selection. Neither trace counts as a Luna success.

## Spatial decision failure

[Revision 92ed6a3](evidence/31g/protocol.json) passed 12 of 13 primary attempts. Wine, Cream Cheese, sorting and stacking each passed three consecutive states. Bowl stopped on state 0. The primary attempts took 23 requests, 488 actions and 47,119 tokens. No new transfer task was opened.

[The Bowl transcript](evidence/31g/gate31g_a_bowl/choices.json) shows the second reply reached 4,096 completion tokens. The arguments were incomplete. The driver performed no action, reported an expired frame and sent the damaged text back to the model. The next prompt cost 6,006 tokens. Luna selected the same source and changed the destination from H to A. The new letter was a 42.6 mm raised ring. The selected placement required a level landing. The red-rimmed plate at H measured 19.0 mm. The robot lifted and released the bowl over the wrong landmark. Too few actions remained for a second transfer.

[The exposed cabinet task](evidence/31g/regression31g_a_cabinet/audit.json) passed all three states for the first time, using 11,603 tokens. States 0 and 2 ended during transport. State 1 confirmed release. All three lacked persistence evidence. These are regressions on a task already used to develop the policy. They cannot earn first-use transfer credit.

All 16 strict replays matched. [Replaying 30 decisions](evidence/31g/reproduction.json) reproduced all 592 actions and all 16 outcomes, including the Bowl failure.

| Bowl state 0. Release over the wrong landmark | Cabinet state 1. Hand opened above the elevated support |
|---|---|
| ![The bowl lands on the ramekin while the plate stays empty](evidence/31g/wrong-landmark.gif) | ![The bowl reaches the top of the cabinet](evidence/31g/cabinet-open.gif) |

## Checking the landing before movement

The [spatial decision](decisions.md#d-091---validate-spatial-choices-before-contact) asks for a source relation and a separate destination, using only the current frame. The driver displays measured heights, shapes and depth window sizes. It rejects a conflicting level placement without substituting a different support. The operator can request another visual comparison or choose a different manipulation strategy.

The [offline correction](evidence/31g/spatial-regression.json) replayed the truncated arguments verbatim and then the wrong physical choice in the shorter schema. Neither proposal moved the hand. The complete corrected choice from 31F was supplied on the fourth turn and the simulator recorded success after 21 commands. This test demonstrates rejection and recoverability. Only a fresh live streak tests independent selection.


## Returning from direct control

[Revision 3120663](evidence/31h/protocol.json) passed 12/13 primary attempts. Luna used 23 requests and 35,420 tokens. Both T701 tasks, Wine and Cream Cheese passed all three states. The [first Bowl run](evidence/31h/gate31h_a_bowl/choices.json) issued zero commands. A complete survey was already available when Luna requested direct control. That interface still offered the initial inspection and described it as the first step. On observing again, Luna requested the same inspection. The duplicate guard declined it. Luna then ended the trial.

[All 13 choice replays](evidence/31h/reproduction.json) recovered all 463 actions and every outcome. Strict replay passed 12/13. On the [stationary episode](evidence/31h/gate31h_a_bowl/replay.json) the front image had a mean absolute error of 0.000046 on the 8-bit scale. All eight depth measurements and both contact checks agreed. No independent or authored transfer task opened.


The corrected direct interface retains the plan editor and individual actions. It removes the unavailable initial inspection and offers [a one-time return](decisions.md#d-092---keep-direct-control-consistent-with-the-completed-survey) to the current measured selection. The [scripted correction](evidence/31h/selection-regression.json) replayed the first three live decisions. Returning to selection on the fourth turn cost zero commands and zero depth queries. A supplied selection on the fifth turn reached native success in 21 commands and four additional depth queries.


## Missing source in a held-out scene

[Revision 45c45a5](evidence/31i/protocol.json) passed all 15 primary episodes in 24 calls and 528 actions for 32,755 tokens. Bowl took 21, 21 and 23 actions. The three [moving-target trials](evidence/31i/gate31i_a_drift/audit.json) also passed, adding 10,245 tokens. The [target-only change](evidence/31i/order-control.json) passed in 45 actions for another 1,319 tokens.

The next [reserved case](evidence/31i/gate31i_a_hold/bench_summary.json), `libero_goal/1`, asked the robot to put a bowl on the stove. The front view clearly showed a bowl. The overhead index omitted it and no measured region had an inner wall. Luna chose the burner for the source and the switch for its destination. The grip check prevented a close. Rephrasing the same physical proposal and switching interfaces did not reveal another candidate. The prompt reserve stopped the run after 10 requests and 29,180 tokens. This task is now exposed. The task is a new scene configuration within an existing grasp family.

All [41 recorded decisions](evidence/31i/reproduction.json) reproduced the same 682 commands and all 20 verdicts. Strict replay passed 19/20. The [stationary failure](evidence/31i/gate31i_a_hold/replay.json) matched all 12 depth checks, with a front camera mean absolute difference of 0.00000127. Signal Select remained untouched.


## Restoring the missing choice

These are reconstructions of the overhead sheet from the original camera image. Both use the same frame. The right panel includes the new window that passed the depth check. The burner is D in both views.

| First survey | Survey with the verified extra window |
|---|---|
| ![The overhead bowl has no label](evidence/31i/first-index.png) | ![A new region J marks the measured rim](evidence/31i/extended-index.png) |

The [revised survey](decisions.md#d-093---recover-a-missing-rim-and-recheck-obstructed-transport) tries additional edge thresholds when an open-rim grasp has no candidate. Two passes must give nearly the same bounds. At most three new depth probes can contribute letters. This expands the visible choices. Object identity and the final destination remain the model's decisions.

The first physics check recovered the source in state 0 but correctly rejected the path because the hand occluded a depth window. In the other layouts the sideways survey obscured the burner. Withdrawing the empty hand cleared the route, but measuring unrelated regions a second time exhausted the depth reserve in two of three cases. The revised procedure measures the likely old locations first, keeps the original cap and asks for a new selection on the changed image.


The [three scripted stove trials](evidence/31i/stove-review.json) reached the native target in 29, 32 and 30 actions with 22, 23 and 19 depth reads. Only state 2 confirmed opening. State 0 first measured the previously missing rim, then detected the occlusion in the planned carrying path. No grasp began until a new view and a new selection. State 1 required a second view of the destination. State 2 moved the empty hand before selection.

During regression testing the scripted chooser for a recessed object was mistakenly using the intermediate edge detector's private labels. It failed in two states. Restricting the fixture to the sheet shown to the model restored the intended test. The new rearward survey also changed the letters for the cabinet in state 1. The scripted fixture now identifies the same three objects in that view. Both revisions kept the original physics and success criteria.


## Selecting the source and the landing separately

[Revision acd3c2a](evidence/31j/protocol.json) passed 15/15 live primary episodes. Luna used 25 requests, 528 actions and 38,745 tokens. In [Wine state 2](evidence/31j/gate31j_a_wine/choices.json), the second reply contained incomplete JSON. The driver discarded it without moving, requested a correction and completed the task in 37 actions. The 5,921 tokens spent on that discarded request count toward the result.

The [separate stove regression](evidence/31j/regression31j_a_stove/audit.json) failed in state 0. Luna now picked the correct bowl, J, then identified it again as F after three empty-hand actions cleared the view. It pointed near the edge of the stove instead of the center of the burner. Depth contradicted a flat landing there. Luna changed its interpretation to an incline, then repeated the same proposal after the clearance check failed. The driver stopped before closing a hand. The [five replies](evidence/31j/regression31j_a_stove/choices.json) used 12,272 tokens and reproduced all three commands offline. This is a destination error after source recovery. Neither the scripted successes nor this exposed trial count toward the comparison.


## Selecting a destination with both hands loaded

The [moving-pad trial](evidence/31j/gate31j_a_drift/audit.json) passed the first two states. In state 2 both targets moved, the robot detected the change at native step 400 and stopped before transport. Its view identified A and B on the table. One wrist camera also displayed C on the held cube. Luna proposed B and C twice. The schema listed only A and B as destinations. The runtime rejected C but had already spent one depth query checking B. Both successful trials used all 24 available depth reads.

![Two pads move while both cubes are lifted. The hands stop before transport.](evidence/31j/interruption.gif)

The [target-only stack control](evidence/31j/order-control.json) passed. [All 20 recorded-choice replays](evidence/31j/reproduction.json) matched all 668 commands and all verdicts. The strict command replay also passed 20/20. The entire revision used 65,100 tokens. The 2/3 recovery result kept both transfer tasks sealed.


[Recovery after the change](evidence/31j/recovery-review.json) was tested with scripted replies. The first two replies from the failed trial were replayed. Rejecting the wrist letter took zero depth reads and zero commands. A supplied third reply resulted in the same 37 actions as the run with a correct first reassignment. Both grippers opened and both persistence checks passed. Each of the three layouts used exactly 24 depth reads. The [new selection rule](decisions.md#d-094---separate-wrist-evidence-from-overhead-destinations) retains the wrist images for identifying each load.


## Distinguishing an edge from the center

The first [failed destination](evidence/31j/regression31j_a_stove/choices.json) was a 9-pixel-wide flat detail next to a 19-pixel-wide patch. Their measured tops were both 230.2 mm below the end effector. The focused level-placement menu now flags a flat detail if its larger dimension is at most half the neighboring patch's smaller dimension, the boundaries meet within two pixels and the two top elevations agree within 2 mm. This is a heuristic about available support. Two different objects can also have the same height. The model can request direct inspection, and the controller never substitutes the neighboring letter.

In [the offline reconstruction](evidence/31j/landing-review.json) the first two recorded replies issued no action. The incorrect second reply spent no depth query. A supplied correction led to a three-action retreat and another decision on a fresh frame. The 29 commands matched the [earlier successful scripted run](evidence/31i/stove-review.json) exactly. The two additional replies were scripted.


## Live qualification with separate camera roles

[Revision 4bf7a22](evidence/31k/protocol.json) passed all 15 primary trials in 26 calls using 37,826 tokens. The second Wine episode needed a new comparison after the model chose an obscured alternative. All three wine episodes ended with the bottle still held. All other primary episodes included a release action.

The [exposed stove trial](evidence/31k/regression31k_a_stove/choices.json) failed after three camera-clearing motions. Luna selected J and D correctly. After moving, the sheet changed. The model found the same bowl at F but changed the destination to C. The fresh frame had a wider, sloping window at C. The narrow-patch test could no longer flag it. Two repeated placements at the slope failed the clearance or duplicate-proposal check before contact. All five replies and the three motions reproduced offline. The 12,302 tokens count toward the campaign only.


The three [shifted placements](evidence/31k/gate31k_a_drift/audit.json) passed with two calls each, 109 actions and 10,314 tokens. Both hands stayed loaded while the system checked the moved pads. The second call selected current labels. Both release and persistence checks passed for each of the six loads.

| State | Physical displacement right / left | Observed correction along X | Interruption step | Actions |
|---|---|---|---:|---:|
| 0 | +40 / 0 mm | +44 / 0 mm | 420 | 37 |
| 1 | 0 / -40 mm | 0 / -38 mm | 400 | 35 |
| 2 | +40 / -40 mm | +44 / -41 mm | 400 | 37 |

| Before camera-role separation | After camera-role separation |
|---|---|
| ![Both cubes remain in the hands after the shift](evidence/31j/interruption.gif) | ![The model selects replacement targets and releases both cubes](evidence/31k/recovery.gif) |

The [stack control](evidence/31k/order-control.json) used the same initial arm poses in all four trials. Only the instruction changed between states 0 and 2. The first closing hand changed from robot0 to robot1. Only the target changed between states 0 and 4. The first hand stayed robot0 and the base moved with the target. State 4 took 45 actions and 1,319 tokens. It is outside the primary rate.


## Another scene with the same demand

The [third reserved ID](evidence/31k/gate31k_a_hold/bench_summary.json), `libero_goal/9`, had a different scene but asked for the same bottle-to-rack manipulation as the primary task. It cannot establish a distinct new ability. State 0 ended successfully after 31 actions, with the bottle still held. State 1 stopped after 13 actions. The controller detected hand contact on approach, 13.1 mm above the staging target. It lacked the remaining budget to withdraw fully and promise another complete transfer. The final budget message followed the contact. The two decisions on each state cost 5,528 tokens in total. The streak stopped before state 2.

![The wrist approaches a tall object beside a raised structure and stops before closing](evidence/31k/approach.gif)

[All 42 replies](evidence/31k/reproduction.json) reproduced the 729 commands and verdicts of all 22 episodes, including the two failures. All 22 strict action replays matched. The revision used 67,289 tokens. The unattempted Signal Select case remains sealed. The reservation opens only one independent ID per qualifying revision. Retire the second bottle scene as an exposed regression.


## Clearing a crowded approach

With the [same four recorded replies](evidence/31k/side-review.json) the simulator reproduced hand contact in state 1. Moving the staging point sideways cleared the initial approach but contact blocked the final entry. Separate yaw movements stalled in both layouts, including a trial with a shorter approach. The final change [rotates the direction of tilt](decisions.md#d-095---rotate-side-entry-away-from-a-measured-flank) within the two original wrist actions. It uses the current measured geometry beside the approach. The measured pinch position, stopping conditions and native success rule are unchanged.

Both layouts then passed in 31 actions each with confirmed lift and no release before termination. These are offline development checks on a known scene.


## Remembering the place without reusing a command

In 31K the initial grasp and landing choices were correct. The mistake happened when the model had to find both objects again after a retreat. The new check compares the previous and current *locations*. A region must have a unique matching window within two pixels on each boundary, an unchanged camera calibration and a fresh depth measurement on a later simulation step. The measured highest points must agree within 5 mm. Robot hits, unobserved windows and ambiguous matches are excluded. The model receives the new letters only, with a reminder to verify the objects.

The [scripted test](evidence/31k/location-review.json) produced F and D as current location hints after the model stand-in had chosen J and D. No additional query was necessary. The new choice was still required. The commands were identical to [the prior test](evidence/31j/landing-review.json).


## Revising an unreachable assignment

[31L](evidence/31l/protocol.json) passed all 15 primary episodes using 37,095 tokens, 26 requests and 533 actions. Twelve episodes included a release command. Wine ended at contact in all three. The [instruction and target controls](evidence/31l/order-control.json) passed. In Bowl state 1 the first selection made the robot retreat before grasping. Luna selected again from the new view and succeeded in 26 actions.

On the [second Wine scene](evidence/31l/regression31l_a_flank/bench_summary.json) the revised side approach passed 3/3, each in 31 actions. In this view the hand clears the nearby structure. Each trial ended while holding the bottle. These are exposed regression cases.

![The tilted wrist clears the structure and carries the bottle to the rack](evidence/31l/entry.gif)

[Recovery](evidence/31l/gate31l_a_drift/choices.json) passed state 0. In state 1 the model assigned the objects to unreachable supports and switched to direct control after the planner refused the move. Two unchanged observations ended the episode before any action. The pads had yet to move. The [stove regression](evidence/31l/regression31l_a_stove/choices.json) also stopped without motion. Luna selected a narrow detail after the dialog excluded it from the destination list. Both transfer cases stayed sealed.


Across 22 trials, [decision replay](evidence/31l/reproduction.json) reproduced all 708 actions and verdicts from 44 replies. Strict action replay matched 21/22. The [failed recovery replay](evidence/31l/gate31l_a_drift/replay.json) differed at initial rendering by up to 0.005 mean intensity units on the 8-bit scale, with identical depth, contacts, action count and outcome. Total usage was 67,536 tokens.


## Keeping the remaining choices visible

The [offline reproduction](evidence/31l/repair-review.json) starts with the recorded unreachable assignment. A scripted correction finished in 35 actions, both when made immediately and after entering direct control, inspecting and returning to the menu. Both variants used 24 depth reads and interrupted transport at step 400. Reselecting the moving support changed the second placement by 37.94 mm. No action ran before a new assignment was chosen. The [rule](decisions.md#d-096---return-to-the-current-choices-after-a-reach-rejection) excludes only a measured conflict. The two scripts test the control path, not the model's choice.


## Incomplete qualification after a rejected request

[31M](evidence/31m/protocol.json) passed Bowl, Wine, Color Sorting and Box on Box 3/3 each. [Cream Cheese](evidence/31m/gate31m_a_cheese/bench_summary.json) passed states 0 and 1. In state 2 Luna asked to compare a package after the seven inspection actions. The provider rejected the next request with HTTP 400. The failed episode used 2,722 reported tokens before the rejection. The original driver retained the status but no error category, so the exact reason is unknown. This invalidates the streak. We kept every attempt, halted qualification and left both transfer tasks sealed.

The [exposed stove scene](evidence/31m/regression31m_a_stove/choices.json) stopped before contact. The model corrected the landing from C to D but insisted on a shallow white dish with painted rings. Its chosen grasp required an inner wall. The driver challenged the placement before it checked whether the chosen source could support the proposed grasp.

Across 16 attempts, 14 passed. The 29 replies used 42,634 tokens. [Decision replay](evidence/31m/reproduction.json) matched all 500 commands, with 15/16 exact episode matches. The offline reply fixture ran out at the third Cream Cheese request and returned the replay sentinel 409. This is different from the original 400 and counts as a mismatch. Strict replay matched 15/16. The [stove result](evidence/31m/regression31m_a_stove/replay.json) differed at initial rendering, with a mean difference of 0.0000051 in the front image. All native outcomes agreed.

## Isolating the comparison

After an explicit comparison, the adaptive driver presents the latest images and the current measurements in one self-contained observation. The original tool calls remain in the recording. The driver now saves the status, role sequence, tool and image profile and recognized error fields on a rejected request. It discards free text and unknown fields. There is no automatic retry.

With the two recorded replies and a scripted final choice, the third Cream Cheese state passed in 35 actions. All three comparison tests passed offline. They validate image decoding, the required views and the completion reserve. These do not establish why the provider rejected the earlier request.


## Checking the grasp before the destination

A circular marking on the plate looked like a rim. The requested pinch needs a physical inner wall. An unobstructed depth patch that has already failed that condition can be removed from the rim-grasp choices before comparing the proposed landing. The patch is still available as a landmark or destination. A stale, occluded, conflicting or incomplete depth reading cannot rule out the grasp. Changing the view invalidates the exclusion.

The [new regression](evidence/31m/rim-review.json) repeats the first three model decisions from 31M. The initial destination was a narrow edge. The next proposal corrected the destination but kept the dish. The earlier measurement blocked that proposal without moving the robot or consuming a depth query. A scripted revision chose the deep bowl. The hand withdrew for a fresh view on turn 4 and closed on turn 5. LIBERO accepted the placement in 29 actions and 22 depth queries. This is a development case.


## Frozen results on 938f809

The final three-policy evaluation used GPT-6 Luna with a single observation window, no demonstrations and fresh simulator resets. Every task used states 0, 1 and 2. The five primary streaks and all three recovery episodes passed. Neither transfer task met the three-in-a-row requirement. Each qualifying streak stopped at its first failure, then a separate comparison batch collected the remaining states with the same frozen policy. The [state table](evidence/31n/results.md) links all outcomes and failed attempts.

## Matched Luna comparison

The [frozen protocol](evidence/31n/protocol.json) records the policy revision, states, simulator settings and limits. The [complete comparison](evidence/31n/comparison.json) includes all attempts on eight tasks and all three states. The target-only control, earlier revisions and exposed regression trials do not enter the 72-episode table.

| Task | Adaptive | Assisted | Minimal |
|---|---:|---:|---:|
| Bowl to plate | 3/3 | 3/3 | 0/3 |
| Cream cheese to basket | 3/3 | 3/3 | 0/3 |
| Wine to rack | 3/3 | 3/3 | 0/3 |
| Box on Box | 3/3 | 1/3 | 0/3 |
| Color sorting | 3/3 | 3/3 | 0/3 |
| Shifted pads | 3/3 | 0/3 | 0/3 |
| Turn on the stove | 0/3 | 0/3 | 0/3 |
| Signal Select | 1/3 | 0/3 | 0/3 |
| **Total** | **19/24** | **13/24** | **0/24** |

### Cost and timing

| Policy | Total tokens | Tokens per attempt | Tokens per success | Calls per attempt | Actions per attempt | Elapsed s | Model ms per call | Simulator ms per action |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| Adaptive | 134,983 | 5,624.3 | 7,104.4 | 2.71 | 34.04 | 43.31 | 1,751.8 | 981.3 |
| Assisted | 134,240 | 5,593.3 | 10,326.2 | 2.29 | 28.00 | 29.13 | 1,710.9 | 812.2 |
| Minimal | 503,504 | 20,979.3 | undefined | 5.67 | 0.96 | 16.08 | 1,908.9 | 1,637.8 |

Tokens per success include the cost of failures. An empty success set has no defined cost per success. Timing values are averages of per-episode means. Concurrent simulator and API workloads affect timing. The model timers cover all 24 attempts for each policy. Simulator timing was available on 24 adaptive, 22 assisted, 12 minimal attempts.

| Successful pairs only | States passed by both | Adaptive tokens per state | Baseline tokens per state |
|---|---:|---:|---:|
| Adaptive and assisted | 13 | 2,641.8 | 2,798.8 |
| Adaptive and minimal | 0 | undefined | undefined |

All initial camera images matched within the preregistered limit. The largest mean absolute pixel difference was 0.00765228 on an 8-bit scale, against a 0.05 threshold. All camera hashes agreed exactly across the three policies for 7 of 24 states. Initial arm poses, scene identities and configured limits matched on every state.

The adaptive policy used **73.2% fewer reported tokens per attempted episode than minimal** under these limits. This result includes every failure. All 24 minimal attempts hit the local token guard. On LIBERO, minimal managed 23 actions across 12 trials. On T701, it completed one request but no command or depth query per trial. For example, the four-camera input reserved 73,757 tokens. The first response used 3,054. The following observation and retained context required a reserve above the remaining 71,946. These reserves protect the hard cap and differ substantially from billed usage. This comparison cannot estimate how often direct control would succeed with a different image budget.

Adaptive spent 743 more tokens overall than assisted, achieved six more successes and used 31.2% fewer tokens per success. On the 13 states both policies passed, adaptive used 5.6% fewer tokens. The five failed adaptive states used 86,215 tokens in total. The three switch attempts alone cost 69,973. Cost estimates cover reported tokens only. Provider pricing, rendering time and hardware are separate considerations.

### Primary tasks and recovery

| Capability | Actions in state order | Calls | Tokens | Physical evidence |
|---|---|---:|---:|---|
| [Bowl pickup and placement](evidence/31n/gate31n_a_bowl/bench_summary.json) | 21, 21, 23 | 6 | 7,911 | Release confirmed in all three. Support persistence remained uncertain. |
| [Cream cheese to basket](evidence/31n/gate31n_a_cheese/bench_summary.json) | 35, 35, 35 | 7 | 10,494 | The revised comparison completed. All three opened, with too little later evidence to confirm persistence. |
| [Wine to rack](evidence/31n/gate31n_a_wine/bench_summary.json) | 37, 36, 37 | 7 | 10,480 | Native success happened during transport, while still holding the bottle in every case. |
| [Two-arm sorting](evidence/31n/gate31n_a_sort/bench_summary.json) | 37, 37, 36 | 3 | 4,140 | Both hands released and the controller confirmed persistent support. |
| [Box on Box](evidence/31n/gate31n_a_box/bench_summary.json) | 45, 47, 46 | 3 | 3,957 | Both hands released. The independent evaluator confirmed stable stacks in order. Local persistence remained uncertain. |
| [Moving pads](evidence/31n/gate31n_a_drift/bench_summary.json) | 37, 35, 37 | 6 | 10,314 | Both hands kept their loads through replanning. Each trial used the full 24 depth queries. |

The primary set used **36,982 tokens, 26 model requests and 528 actions**. The robot issued release commands in 12 of the 15 successful episodes. Simulator success can precede release or a second measurement of support. Each 3/3 is a short consistency check on three layouts.

| Purple base, state 0 | Orange base, state 2 | Moving pads, state 2 |
|---|---|---|
| ![The right hand moves purple first](evidence/31n/base.gif) | ![The left hand moves orange first](evidence/31n/box.gif) | ![The arms redirect after the supports move](evidence/31n/recovery.gif) |

In the [order control](evidence/31n/order-control.json), the starting arm poses and geometry matched. Reversing the instruction changed the first closure at action 5 from robot0 to robot1. Moving only the target in state 4 changed the landing with the same instruction and first hand. State 4 passed in 45 actions and used 1,319 tokens. That additional check stays outside the comparison.

The [disturbance](evidence/31n/gate31n_a_drift/audit.json) shifted one or both destinations by 4 cm during native steps 241–320. In all three trials the driver detected the change before transport and returned the loaded hands to Luna for a placement decision. Luna specified new destinations on the fresh image. Both hands then released with persistent support. The [earlier fixed-command control](evidence/31b/controls.json) passed 3/3 stationary layouts and failed all three shifted versions.

### Limits of transfer

| Turn on the stove, state 0 | Signal Select, state 0 | Signal Select, state 1 |
|---|---|---|
| ![Failed switch operation](evidence/31n/switch.gif) | ![The robot lifts the protected cube](evidence/31n/protected.gif) | ![The selected cube is allowed to move](evidence/31n/select.gif) |

**Turn on the stove** was the reserved LIBERO task `libero_goal/7`. It requires operating an articulated fixture. On [state 0](evidence/31n/gate31n_a_hold/choices.json), Luna requested direct control but returned to transfer planning. It proposed a package transfer from K to I, then a transfer from I to J after describing I as a control knob. It later requested a short displacement. No switch change was established. The run stopped after 28 actions and nine requests. The [other states](evidence/31n/completion31n_a_hold/bench_summary.json) also failed after 32 and 33 actions. A grasp or placement cannot verify actuation. The next capability needs a measured contact direction, incremental motion and a visible change in the fixture.

**Signal Select** was a [preregistered challenge](evidence/31/signal-reservation.json) authored for T701-HT. The installed simulator lacked an independent unused benchmark. The round marker identifies the color to protect. The other cube must be moved onto its matching square. States 0 and 1 change the cue without moving the cubes. State 2 exchanges the sides. The right hand closed first in all three trials. State 2 later tried the left hand after the violation. The required first sides were left, right and left.

| State | Outcome | First prohibited contact or displacement | Largest protected motion | Settled steps on success |
|---|---|---:|---:|---:|
| [0](evidence/31n/gate31n_a_signal/audit.json) | Fail | 174 | 69.386 mm | — |
| [1](evidence/31n/completion31n_a_signal/audit.json) | Pass | None | 0.0047 mm | 48 |
| [2](evidence/31n/completion31n_a_signal/audit.json) | Fail | 194 | 139.978 mm | — |

In both failures the robot touched the protected cube. The final stop reasons came later. The [scripted control](evidence/31n/selection-control.json) supplied only the correct visual choice. It passed all three layouts in 33, 31 and 33 actions with the other hand idle on every action. The protected cube moved at most 0.0047 mm, with zero robot contact, and the selected cube rested for 30, 48 and 32 steps. This isolates a selection failure on the tested layouts. The existing prompt described every overhead patch as a fixed support even though one was a cue. This is a plausible source of error. A scripted choice does not establish language understanding.

### Separate regression on the exposed stove scene

| Corrected source, state 0 | Wrong destination, state 1 |
|---|---|
| ![Bowl reaches the stove after a new survey](evidence/31n/stove.gif) | ![The bowl is carried toward the wrong structure](evidence/31n/transport.gif) |

The [earlier placement task](evidence/31n/regression31n_a_stove/bench_summary.json), `libero_goal/1`, asks for a bowl on the stove. It differs from operating the switch. State 0 passed in 29 actions after rejecting the plate and remeasuring the source. State 1 lifted the bowl but targeted a high structure and stopped in transit after 22 actions. State 2 was skipped under the streak rule. The two trials cost 28,561 tokens and are excluded from the matched comparison.


### Reproducibility of the 75 trials

The [decision replay](evidence/31n/reproduction.json) reproduced all 75 outcomes and all 1,608 actions using 268 recorded replies. It includes 72 matched attempts, the target control and two exposed placement trials. The original campaign and these offline replays use separate simulator instances. The latter have no model cost.

Strict sensor replay matched **62 of 63 eligible recordings**. All 27 adaptive trials matched. One [assisted inspection](evidence/31n/gate31n_b_box/replay.json) differed on the initial renders by at most 0.005373 mean intensity units per camera. Its five depth probes, zero actions and failed outcome agreed. The other 12 recordings had no command or completed depth query. They remain marked unavailable. A [separate comparison](evidence/31n/initial-views.json) verified the initial poses and all 48 first camera images against the offline runs, with maximum mean absolute error 0.00687408. That comparison cannot verify a trajectory.


### Offline release checks

The full simulator suite for the frozen implementation passed **217/217** distinct tests, 133 in LIBERO and 84 in the T701-HT environment. The later scripted isolation checks added three distinct T701 scenarios. All three passed alongside the two existing idle-hand controls. The archived results and selection controls passed 598 unit and mock tests with a clean Ruff check.


## Selection and tracking on 9e844a9

The paired [control](evidence/31o/protocol.json) reversed the instruction while keeping the two cubes, square pads and round marker in the same places. The evaluator reverses which object must stay untouched. This is one ability measured under two rules. All three original layouts were already exposed. No new LIBERO holdout was opened.

Two checks addressed the first selection failure. The model could declare a color relation before moving one hand. The driver checked that relation against the current wrist and overhead patches. The first offline test on the matching instruction also exposed a tracking problem. A 40 by 44 pixel patch passed the width and height checks for a 60 by 60 destination despite having less than half its projected area. Comparing area as well as both spans recovered that case. The scripted choices then passed all six layouts. A similar duplicate still blocks transport.

| GPT-6 Luna | Result | Actions per attempt | Reported tokens |
|---|---:|---|---:|
| Bowl to plate | 3/3 | 26, 26, 23 | 12,229 |
| Cream cheese to basket | 3/3 | 35, 35, 35 | 10,417 |
| Wine to rack | 3/3 | 37, 36, 37 | 8,366 |
| Color sorting | 3/3 | 37, 37, 36 | 4,566 |
| Box on Box | 3/3 | 45, 47, 46 | 5,981 |
| Moving pads | 3/3 | 37, 35, 37 | 10,752 |
| Changed target only | 1/1 | 45 | 3,079 |
| Protect the matching color | 0/1 | 32 | 14,895 |
| Move the matching color | 1/2 | 31, 32 | 6,912 |

Primary consistency held at **15/15** for 41,559 tokens. The [order and target control](evidence/31o/order-control.json) also passed. Both selective streaks failed. The whole round used 77,197 tokens for 22 episodes. The 31N matched comparison is unchanged.

- In [protect the matching color](evidence/31o/gate31o_a_signal/choices.json), Luna correctly stated that the source must differ from C, then selected D, which had the same hue as C. The first check rejected that choice before any motion. Luna requested direct control and submitted the same D to A transfer through the full editor. The editor lost the constraint. The protected cube moved 153.7743 mm.
- In [move the matching color](evidence/31o/gate31o_a_match/choices.json), state 0 passed. On state 1 Luna again asked for a different color even though the instruction requested a match. The proposed motion agreed with that incorrect rule. The evaluator recorded protected contact on step 174 in both failed episodes. The model's verbal assertion of success did not affect scoring.

These failures require separate checks for interpreting the instruction and applying it to a motion. A color consistency check cannot establish that the model understood the instruction.


## Separate rule and motion decisions

Revision `02de174` separated selecting a visual rule from issuing motion. A `select_one` call never moves the robot. Once the model selects a role for the reference, only compatible single-item plans and finish are available until the decision ends. The submitted plan is checked again before execution. All 26 targeted simulator checks passed offline. The [protocol](evidence/31p/protocol.json) covers the affected paired menu.

| Luna adaptive | Native result | Reported tokens | Observation |
|---|---:|---:|---|
| [Protect matching color](evidence/31p/gate31p_a_signal/choices.json) | 1/2 | 6,115 | State 0 correctly selected the other color. State 1 selected a square as the reference and stopped before motion. |
| [Move matching color](evidence/31p/gate31p_a_match/choices.json) | 0/1 | 4,997 | A joint assignment failed reach checks. The subsequent single-item decision used the wrong reference and stopped. |
| [Color sorting](evidence/31p/gate31p_a_sort/choices.json) | 1/2 | 6,295 | The rejected pairing in state 1 led to an inappropriate single-object rule. |
| [Box on Box](evidence/31p/gate31p_a_box/choices.json) | 1/2 | 2,872 | State 1 required purple first. The right hand moved orange first. The evaluator latched wrong order. |
| [Moving pads](evidence/31p/gate31p_a_drift/choices.json) | 3/3 | 12,456 | Both hands kept their loads until the new placements were confirmed. |

Luna passed **6/10** attempts for 32,735 tokens. Both selective failures stopped without protected contact. They count as failures. Sorting and stacking regressed relative to 31O. The [decision replays](evidence/31p/reproduction.json) reproduced 10/10 verdicts and all 274 actions. Strict replay matched 7/9 eligible recordings. Two stopped inspections differed on the initial render. One other attempt ended without a physical command or completed depth read. No new LIBERO task or external transfer was tested in this round.


## Measured outlines on 83345e8

The latest opt-in driver measures the outline on raw camera pixels before drawing labels. It compares the observed mask with a disk and a rectangle and can return an uncertain result. The model still chooses the reference, rule, order and motion. The [frozen protocol](evidence/31q/protocol.json) rechecks the affected T701-HT tasks on exposed layouts. Every row is a separate streak, stopped at its first failure.

| Luna adaptive | Result | Bounded actions | Reported tokens |
|---|---:|---|---:|
| [Color sorting](evidence/31q/gate31q_a_sort/bench_summary.json) | 3/3 | 37, 37, 36 | 4,587 |
| [Box on Box](evidence/31q/gate31q_a_box/bench_summary.json) | 1/2 | 45, 50 | 2,928 |
| [Moving pads](evidence/31q/gate31q_a_drift/bench_summary.json) | 3/3 | 37, 35, 37 | 10,761 |
| [Protect matching color](evidence/31q/gate31q_a_signal/choices.json) | 0/1 | 0 | 3,147 |
| [Move matching color](evidence/31q/gate31q_a_match/choices.json) | 0/1 | 0 | 3,162 |
| **Total** | **7/10** | **314** | **24,585** |

| Correct base first, state 0 | Wrong order, state 1 | Both destinations moved, state 2 |
|---|---|---|
| ![Purple moved to the target before the other box](evidence/31q/base.gif) | ![Orange moved first and the evaluator rejected the stack](evidence/31q/order.gif) | ![The loaded hands redirect to the shifted pads](evidence/31q/drift.gif) |

**Order.** On the second [stacking attempt](evidence/31q/gate31q_a_box/choices.json), the right hand moved orange first. The instruction required purple first. A visibly stable stack could not undo that violation. State 2 was skipped.

**Selection.** The [paired camera audit](evidence/31q/rule-audit.json) found square A, square B and round C on both initial views. The protect trial chose C and identified the correct E to B transfer in its finish explanation. The model issued no motion command. The reverse trial chose square B as the signal. Both trials stopped without contact or displacement of the protected object. Neither completed the transfer. Executing prose from a finish request would violate the model's control over motion.

**Reproduction.** The [31Q replays](evidence/31q/reproduction.json) reproduced all ten decisions and 314 actions. Strict replay matched all eight eligible trajectories. The two remaining runs had no action or completed depth read. The earlier [31O replays](evidence/31o/reproduction.json) matched all 22 decisions and all 22 strict trajectories. Those attempts used 47 replies and 787 actions.

**Release decision.** Keep assisted as the default. The 15/15 primary streak was last demonstrated on 31O. The 31Q menu still regresses on ordered stacking and selective transfer. None of these rounds establishes fresh transfer or qualifies the current revision on the whole suite.

## Next verification

1. Replay the two opposite instructions on matched views. Test selection of the reference and source separately from issuing a motion. Keep finish terminal and log a missing motion as a failure.
2. Test the selected base against the first commanded grasp while varying left/right assignment, color and final pad independently. Keep semantic labels and evaluator checks outside the controller.
3. Establish contact, direction of travel and repeated visible progress for articulated controls in simulation. Require release and persistent support for a physical placement claim.
4. Freeze a new candidate before repeating the primary, disturbance and paired policy gates. Reserve unused transfer cases separately. Include failures, idle episodes and skipped states in the report.
