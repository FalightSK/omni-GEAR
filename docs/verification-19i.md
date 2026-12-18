# Step 19I | Luna passed all 12 LIBERO episodes

**18 December 2026 · GPT-6 Luna · Assisted policy `40086a8`**

Luna achieved three consecutive native successes per task on states 0, 1 and 2. The post-run review found zero wrong-object closures and zero false success claims. The gripper opened in nine episodes. All three wine episodes ended with the bottle still held. **Stability on the rack after release remains unverified.** The independent GPT-6.1 SOL check also passed on milk state 0.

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
| 49 | Wine | 1 | G → H | 36 | 9 | 2,411 | 25.822 | Closed |
| 50 | Wine | 2 | G → H | 37 | 10 | 2,407 | 27.376 | Closed |
| 51 | Milk · SOL diagnostic | 0 | E → F | 35 | 18 | 2,555 | 28.295 | Open |

### What the cameras and sensors establish

- Episodes 39–50 used Luna. The overhead and wrist images showed the printed cartons, the patterned bowl and the bottle cap. The bowl started between the ramekin and the plate. The review checked the selected pairs with `pai summarize --review` after each run. No review labels reached the model.
- All 24 Luna requests included the pinch center’s world Z, the calibrated surface Z and the signed height above that surface. Each reading agreed with the observed robot state within 0.2 mm. At the start of bowl state 0 the pinch center was 1.174 m in world coordinates and 0.274 m above the tabletop. At the start of cream cheese state 0 it was 0.271 m above the floor.
- Final gripper closure ratios were 0.086–0.105 on the nine open-gripper runs and 0.791–0.792 for wine. The harness stopped immediately when LIBERO terminated. None of these episodes includes a long post-placement observation period.

## Independent SOL check

![SOL grasps the red milk carton and releases it inside the basket](evidence/19i/sol/milk.gif)

The [SOL diagnostic](evidence/19i/sol/bench_summary.json) ran once, after Luna reached 12/12. On milk state 0 both models chose E → F and released the carton after 35 actions. SOL used 2,555 tokens and 28.295 seconds. Luna used 2,710 tokens and 21.783 seconds. The [two SOL height readings](evidence/19i/sol/sensor-checks.json) matched the sensors within 0.2 mm. The single shared state cannot establish a model ranking. SOL is excluded from the Luna streak.

## Cost and timing

Luna used **30,583 tokens** over 24 requests. The median was 2,542.5 tokens per successful episode and the maximum was 2,717. Preparation used 7,787 tokens and selection used 22,796. No episode required another model request after the first transfer choice, so the largest recovery cost was zero additional tokens.

The driver issued 388 accepted actions and made 174 depth queries. Mean model and simulator latencies in the benchmark summary were 2,211.35 ms and 588.96 ms. The twelve episode timers total 294.755 seconds excluding startup between episodes. The full campaign including SOL used 33,138 tokens.

For the nine sample states, earlier successes used 46,183 tokens and the current run used 22,458, a **51.4% reduction**. The comparison matches states 0–2 of [bowl](evidence/luna/campaign-04.json), [cream cheese](evidence/luna/campaign-09.json) and [wine](evidence/luna/campaign-08.json). Those earlier successes came from three revisions. The comparison describes observed costs and cannot isolate the effect of a single change. The [full ledger](evidence/paid-episodes.csv) also includes failed attempts.

## Reproduction and limits

Commit `338c36a` reserved `libero_object/7`. Policy `40086a8` used the [registered command](testing.md#step-19i-preregistration), [configuration](evidence/19i/protocol.json) and [fingerprints](evidence/19i/fingerprints.json). The model chose from current images without demonstrations. The driver checked depth and executed bounded actions. Before paid evaluation, [Ruff, 272 fast tests, 80 LIBERO checks and six T701-HT checks passed](evidence/19i/offline.json). The [scripted samples](evidence/19i/scripted-samples.json) and [scripted shared tray](testing.md#two-arm-sensor-baseline) are separate offline checks.

The run paused at 10/12 because the [episode ceiling](testing.md#episode-ceiling) reserved one SOL slot. Increased authorization covered two more Luna episodes and one SOL check. The [checkpoint receipt](evidence/19i/resume.json) links the unchanged first ten rows at `16ae67e` with the completed report. The runtime and policy checks passed before resuming. The three additional episodes used 7,373 tokens.

Physics replay matched all 388 Luna actions, 24 contact checks and 12 native outcomes across [milk](evidence/19i/milk-replay.json), [bowl](evidence/19i/bowl-replay.json), [cream cheese](evidence/19i/cheese-replay.json) and [wine](evidence/19i/wine-replay.json). Of 48 initial camera files, 46 were byte-identical. The remaining two differed by less than 0.00004 mean absolute pixel intensity. [SOL replay](evidence/19i/sol/replay.json) matched all 35 actions, two contact checks and four initial camera files. EGL teardown warnings occurred after completed simulator results.

The [recorded choices test](testing.md#replaying-recorded-choices) replaced inference with the [24 recorded tool replies](evidence/19i/recorded-choices.json) and fed fresh simulator observations to the original driver. All 12 cases matched the system prompt hashes, camera roles, offered tools, height readings and 388 ordered commands. Neither replay measures fresh recognition.
