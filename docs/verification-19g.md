# Step 19G | Butter to basket

**Luna released the butter into the basket on state 0 and approached the wrong package on state 1.** SOL passed the same state on its single diagnostic. The frozen revision was `c50e49d`. The [registered protocol](testing.md#step-19g-preregistration) stopped the Luna gate at 1/2 on 18 December 2026. State 2 and all nine sample episodes were skipped. There were no incorrect closures and no false success claims.

| Luna, state 0 | Luna, state 1 | SOL, state 1 |
|---|---|---|
| ![The gripper transports the small orange packet into the basket and opens](evidence/19g/luna-release.gif) | ![The hand descends onto the larger brown packet and stops open](evidence/19g/luna-blocked.gif) | ![SOL selects the smaller packet and the controller drops it in the basket](evidence/19g/sol/release.gif) |
| Released, native success | Approach blocked | Released, native success |

## Measurements

| Model and state | Actions | Depth reads | Tokens through first choice | Later tokens | Wall time | Mean model / action latency | Replay |
|---|---:|---:|---:|---:|---:|---:|---|
| [Luna 0](evidence/19g/luna-and-check.json) | 37 | 19 | 2,668 | 2,283 | 28.197 s | 3,115 / 428 ms | [37 matched](evidence/19g/luna-0-replay.json) |
| [Luna 1](evidence/19g/luna-and-check.json) | 15 | 19 | 2,722 | 12,664 | 24.163 s | 3,068 / 442 ms | [15 matched](evidence/19g/luna-1-replay.json) |
| [SOL 1](evidence/19g/sol/bench_summary.json) | 38 | 18 | 2,585 | 0 | 25.962 s | 3,564 / 420 ms | [38 matched](evidence/19g/sol-replay.json) |

The median per success was 4,951 tokens for Luna and 2,585 for SOL, each based on one success. All three runs used **22,922 tokens**. The cumulative ledger reached 36 episodes and 1,856,937 reported tokens, including 69,562 tokens since episode 28. This comparison is too small to rank models. SOL does not contribute to the Luna streak.

## Why state 1 failed

| Front view before selection | Current overhead letters | Wrist view at the stop |
|---|---|---|
| ![A small orange package behind a larger dark package at left](evidence/19g/selection-front.png) | ![D is the small orange packet, G the brown box and E the basket](evidence/19g/selection-index.png) | ![The wrist shows chocolate pudding lettering on the brown box](evidence/19g/blocked-wrist.png) |

1. On state 0, Luna first proposed H with uncertainty. That region lacked a verified front projection. After inspection it switched to E and selected basket F. The independent evaluator confirmed success on release.
2. On state 1, Luna called G a butter package and contrasted it with D. Both had valid depth and front projections. The wrist view subsequently showed chocolate pudding lettering. During descent, hand contact blocked further travel with the pinch center still 24 mm above its aim. The fingers stayed open.
3. Three more requests cost 12,664 tokens without moving the robot. The arm obstructed the scene. The first new view also lost the compact selection prompt, and the next choices lacked verified front projections. The driver stopped with `unresolved_selection`.
4. SOL chose D and basket E. It requested a close-up, but the existing preview rule compared thicknesses within 20%. The measured heights were 17.6 mm and 28.0 mm. Neither model received a dedicated wrist preview at selection. The two physically different packages were visually confusable.

Height above the operating surface was available to both models. It helped locate the proposed contact but could not establish package identity. The next offline checks should make both candidates easier to read before approach and bound recovery when a blocked hand obscures the view.

## Reproduction

[Ruff, 249 unit/mock checks, 71 LIBERO and 6 T701-HT checks](evidence/19g/offline.json) passed before launch. The [nine scripted sample successes](evidence/19g/scripted-samples.json) used supplied choices. The three wine episodes ended before release. All 90 recorded autonomous actions and three native results replayed successfully. The butter task is now exposed.

## Offline package checks

| New model-facing wrist view, state 1 | Scripted transfer, state 2 |
|---|---|
| ![Farm Fresh Butter is readable on the small packet](evidence/19g/wrist-preview.png) | ![The gripper releases the packet over the basket after the wider depth check](evidence/19g/scripted-release.gif) |

The original wrong selection reproduced the blocked approach in 15 actions. A restart needed at least 25 actions plus a retreat, with only 25 remaining. The revised driver stops at that point instead of asking again. In the new test it first takes five actions for a close-up. Supplying the wrong letter still produces an open-hand stop after 20 actions.

On state 2 the image index split the basket into fragments. One fragment yielded a 31 mm radius and a release outside the goal. Sampling the same aim over a wider region measured a 74 mm radius with a center 61 mm away. The wall heights differed by less than 1 mm. Both original points were inside that rim. The [wider check](decisions.md#d-076---check-labels-and-partial-container-walls-before-approach) corrected the drop location. Each of the three scripted transfers took 39 actions and 21 depth reads and ended with the gripper opening and native success. The wrist preview showed the butter label in all three states. These checks do not establish whether Luna would choose the right packet again.
