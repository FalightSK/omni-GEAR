# Step 19H | Bowl on a ramekin

**Luna and SOL both stopped with the gripper open.** Luna chose the bowl on the box. SOL chose the bowl on the ramekin, then lost sight of it when the camera view changed. Both selected the correct plate. The [registered check](testing.md#step-19h-preregistration) used `6073220` on 18 December 2026. Luna's failure on state 0 ended the streak. States 1 and 2 and the nine autonomous sample runs were skipped.

| Luna approached the wrong bowl | SOL moved to inspect the right bowl |
|---|---|
| ![Hand descending toward the bowl on checkered packaging, stopping open](evidence/19h/luna-approach.gif) | ![Hand rising and moving toward the right side of the image](evidence/19h/sol/occlusion.gif) |

## Results

| Model | Native | Actions | Depth reads | Tokens through first choice | Later tokens | Wall time | Mean model / action latency |
|---|---:|---:|---:|---:|---:|---:|---:|
| [GPT-6 Luna](evidence/19h/luna-and-check.json) | 0/1 | 12 | 11 | 2,623 | 12,588 | 49.664 s | 9,072 / 971 ms |
| [GPT-6.1 SOL](evidence/19h/sol/bench_summary.json) | 0/1 | 4 | 20 | 2,432 | 4,415 | 29.991 s | 6,008 / 1,158 ms |

Neither episode included a rejected action, a closure, a release or a false success claim. No median per success is available. The pair used **22,058 tokens**, bringing the [ledger](rollout-report.md) to 38 paid episodes and 1,878,995 reported tokens. Since episode 28 the total is 91,620 tokens. SOL's single diagnostic is outside the Luna gate.

## What the cameras showed

| Front at selection | Initial index | After SOL's inspection |
|---|---|---|
| ![The rear bowl rests on a ribbed round dish. The front bowl is on a checkered box.](evidence/19h/selection-front.png) | ![C is the rear bowl, E the front bowl and F the plate](evidence/19h/selection-index.png) | ![The wrist now covers the rear bowl. The front bowl is F and the plate is G.](evidence/19h/sol/after-survey.png) |

The target support was visible from the front. Initially the overhead depth window at C included the arm. The enlarged front strip contained E and F, leaving the rear bowl without a close-up. The filter accepted E as a geometrically accessible source. Accessibility could not establish which support was under it.

1. Luna described the rear support as a ribbed cylinder, then called the checkerboard under E the ramekin. Contact with the hand stalled the descent 7.4 mm above its aim. The pinch center was 35 mm above the table. Two more requests added no motion. The next request required a reserve of 65,056 tokens against 59,789 remaining, so the token guard stopped it.
2. SOL initially requested C and F. The default inspection moved the open gripper 170 mm in positive Y and 120 mm up. It covered C in the overhead view. The previous letters expired. SOL proposed a coordinate instead of a current letter and then declined to act.

Offline scoring confirmed which bowl rested on each support. The policy had no access to the object identities or simulator poses. The next controller check must keep both supports visible for comparison and avoid spending a fresh selection on an image still blocked by the arm.

## Reproduction

[All offline gates passed](evidence/19h/offline.json) before launch. The [nine sample checks](evidence/19h/scripted-samples.json) used scripted choices and are excluded from the streak. Six released. Three wine runs ended while gripping.

The [Luna replay](evidence/19h/luna-0-replay.json) and [SOL replay](evidence/19h/sol-replay.json) matched all 16 actions, contact checks and native outcomes. The Luna front image differed by a mean absolute pixel error below 0.00006. Other initial views matched byte for byte. EGL teardown warnings came after both results were recorded. This task is now exposed.

## Offline follow-up

| New front view with comparable details | Scripted selection on state 0 |
|---|---|
| ![The updated strip shows E on the ribbed dish, G on the square box and H on the plate](evidence/19h/cleared-context.png) | ![The arm clears the view, grasps the rear bowl and carries it to the plate](evidence/19h/controller.gif) |

The original support choice reproduced Luna's stall in 12 actions. The contact was 267 mm from the previous clear view along X. Returning there would take at least six bounded translations, leaving 22 actions against a 25-action transfer estimate. The revised driver stops instead of making repeated requests from contact.

In the other two states, the wrist and bowl edges merged. A texture match with a second, lightly smoothed image recovered the missing alternative. Shrinking the depth window removed the gripper and also clipped the rim. Moving the empty hand away from the visible surface instead brought both bowls into view.

The correct bowl still lacked a feasible contact. A 21 by 21 pixel depth patch showed the rim tilted about 16 degrees in state 0. The [new measurement](control-contract.md#tilted-rims) checks the fitted wall in two windows and preserves the highest measured point. With scripted source and destination choices, states 0, 1 and 2 reached native success in **38, 37 and 37 actions**. All three used 20 depth reads and ended while gripping. This result tests transport. It establishes neither release stability nor autonomous recognition.

The first version moved whenever the edge of a raised surface intersected the arm. This covered a rack during an alternate bottle approach and a bowl beside an unrelated stove. The revised condition requires another patch matching the obscured texture before a preselection move. A lone obstruction can still prompt an inspection once the model selects it.

| Scene | Unnecessary inspection | Revised view before grasp |
|---|---|---|
| Bottle, state 0, top grasp initially proposed | ![The left edge of the wrist covers the rack](evidence/19i/rack-covered.png) | ![A later inspection exposes the bottle and the rack](evidence/19i/rack-clear.png) |
| Bowl beside a ramekin, state 2 | ![The wrist covers the bowl on the right](evidence/19i/bowl-covered.png) | ![Keeping the initial view exposes the patterned bowl to the right of the white ramekin](evidence/19i/bowl-clear.png) |

The alternate bottle approach reached native success after 37 actions and 21 depth queries, with the bottle still held. Starting with a side grasp in the same state used 37 actions and nine queries. The second bowl test reached native success after 26 actions and 18 queries, with a final closure ratio of 0.104. These are scripted selection checks.
