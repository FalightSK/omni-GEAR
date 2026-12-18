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
