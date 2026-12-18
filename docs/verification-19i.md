# Step 19I | Ten consecutive Luna successes

**The four-task gate is paused at 10 of 12 required episodes.** On 18 December 2026, GPT-6 Luna passed all three states of the unseen milk task, all three bowl states, all three cream cheese states and the first wine state. Wine states 1 and 2 have no online result. The first nine episodes ended with the fingers open. LIBERO ended the wine episode while the gripper was closed. SOL has not run on this revision.

| Bowl to plate | Cream cheese to basket |
|---|---|
| ![Luna picks the patterned bowl between the ramekin and plate and releases it on the plate](evidence/19i/bowl.gif) | ![Luna lifts the flat blue package and releases it into the basket](evidence/19i/cheese.gif) |
| **Wine to rack** | **Previously unseen milk to basket** |
| ![Luna carries the bottle to the rack. The episode ends while the bottle is still held.](evidence/19i/wine.gif) | ![Luna carries the red milk carton to the basket and opens the gripper](evidence/19i/milk.gif) |

All four clips show state 0 from the paid run at five actions per second. The three sample tasks use a table, a floor and a kitchen. The milk task shares the floor scene family with cream cheese. Its task index was unused and reserved before viewing it. This measures transfer to a new instruction and object within that family. It does not establish performance in an unfamiliar environment.

## Every online episode

All rows have a positive native verdict, zero rejected actions and stop reason `environment_ended`. Letters identify the source and destination in the current overhead image. A letter can change from one state to the next. [Benchmark summary](evidence/19i/luna-and-check.json) · [Measured gripper and height checks](evidence/19i/sensor-checks.json) · [Post-run visual review](evidence/19i/selection-review.json)

| Paid episode | Task | State | Pair | Actions | Depth reads | Tokens | Seconds | Final grip |
|---:|---|---:|---|---:|---:|---:|---:|---|
| 39 | Milk | 0 | E → F | 35 | 18 | 2,710 | 21.783 | Open |
| 40 | Milk | 1 | D → F | 36 | 18 | 2,717 | 22.101 | Open |
| 41 | Milk | 2 | F → G | 37 | 17 | 2,698 | 23.552 | Open |
| 42 | Bowl | 0 | E → H | 21 | 11 | 2,498 | 26.781 | Open |
| 43 | Bowl | 1 | E → H | 21 | 11 | 2,484 | 26.057 | Open |
| 44 | Bowl | 2 | D → G | 23 | 11 | 2,483 | 28.895 | Open |
| 45 | Cream cheese | 0 | G → F | 35 | 20 | 2,587 | 23.221 | Open |
| 46 | Cream cheese | 1 | F → E | 35 | 20 | 2,588 | 21.904 | Open |
| 47 | Cream cheese | 2 | F → E | 35 | 20 | 2,592 | 22.200 | Open |
| 48 | Wine | 0 | G → H | 37 | 9 | 2,408 | 25.063 | Closed |

### What the cameras and sensors establish

- The wrist images during lift showed the printed milk and cream cheese labels, the patterned bowl and the bottle cap. The bowl's initial overhead position lay between the ramekin and plate. The post-run review found no wrong-object closures, abstentions or false success claims. Reviewed pairs were checked with `pai summarize --review` and stayed outside the model inputs.
- All 20 model requests carried the pinch center's world Z, calibrated work-surface Z and signed height above that surface. The reported values agreed with the corresponding robot observations to within 0.2 mm. For example, the first bowl state began at 1.174 m in world coordinates, about 0.274 m above the tabletop. The first cream cheese state began 0.271 m above the floor.
- Final closure ratios were 0.086–0.105 after the nine releases and 0.791 in the wine episode. A native success while holding the bottle cannot show whether it would stay on the rack after opening. The harness sends no more actions once LIBERO terminates. The other episodes also lack a long post-release observation period.

## Cost and timing

Luna used **25,765 tokens** across 20 requests, with a median of 2,587.5 tokens per successful episode and a maximum of 2,717. Preparation used 6,497 tokens and selection used 19,268. No episode needed another model request after the first transfer choice. The largest additional model cost for recovery was zero. The driver issued 315 accepted actions and used 155 depth queries. Mean model and simulator latencies in the benchmark summary were 2,109.81 ms and 604.20 ms respectively. The ten episode timers sum to 241.557 seconds, excluding startup between episodes.

For the seven overlapping sample states, earlier successful runs used 35,356 tokens and the current run used 17,640, a **50.1% reduction**. The comparison pairs states 0–2 of [bowl](evidence/luna/campaign-04.json) and [cream cheese](evidence/luna/campaign-09.json), plus state 0 of [wine](evidence/luna/campaign-08.json). The earlier successes came from different revisions. This is a descriptive comparison, with no attribution to a single change. The [full ledger](evidence/paid-episodes.csv) includes failed attempts.

## Reproduction and remaining work

Commit `338c36a` reserved `libero_object/7`. Policy `40086a8` used the [registered command](testing.md#step-19i-preregistration), [configuration](evidence/19i/protocol.json) and [fingerprints](evidence/19i/fingerprints.json). The model chose from current images without demonstrations. The driver checked depth and executed bounded actions. [Ruff, 272 fast tests, 80 LIBERO checks and six T701-HT checks passed](evidence/19i/offline.json). The [nine scripted sample runs](evidence/19i/scripted-samples.json) and [three simulated tray runs](testing.md#two-arm-sensor-baseline) have no model calls and are excluded from the online streak.

Offline replays matched all 315 actions, all 20 contact checks and all ten native outcomes. Of 40 initial camera files, 38 matched byte for byte. The two remaining front images differed by less than 0.00004 mean absolute pixel intensity. Replays cover [milk](evidence/19i/milk-replay.json), [bowl](evidence/19i/bowl-replay.json), [cream cheese](evidence/19i/cheese-replay.json) and [wine](evidence/19i/wine-replay.json). EGL cleanup warnings followed the simulator results. Replay exercised no model decisions.

In a second check, the [driver recomputed each motion](testing.md#replaying-recorded-choices) from fresh simulator observations and the [20 recorded model replies](evidence/19i/recorded-choices.json). The ten ordered command sequences matched all 315 original actions. The system prompts, tool lists and camera roles matched at all 20 requests. The test needed no API credentials or previous recording folders. It measures controller repeatability with fixed choices. It adds no live episodes to the streak.

The separate [T701-HT replay](evidence/19i/tray-replay.json) matched all 92 actions in the three scripted shared-tray checks. The initial camera frames had small differences. Measured arm positions, rotations and gripper ratios matched throughout. This checks the existing simulated controller only. Autonomous performance on a new dual-arm task is still unknown.

The [episode ceiling](testing.md#episode-ceiling) preserved the last approved slot for SOL. The checkpoint confirms the ten recorded results, model receipts and frozen policy. At 48 of 49 episodes, finishing LIBERO needs two more authorized slots beyond the existing ceiling. Three additional T701-HT episodes would bring the total to 54. Keep the original output directory intact. A failure ends this streak, and the separate SOL diagnostic never contributes to it.
