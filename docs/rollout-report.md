# omni-GEAR | Rollout report

**19 December 2026 · Current checkpoint**

The six-hour campaign used **1,704,465 reported tokens in 327 paid episodes**, including every failure, or 5.68% of the 30 million ceiling. The [ledger](evidence/paid-episodes.csv) covers episodes 57–383 plus the 56 earlier attempts.

The [latest T701-HT tests](verification-31.md#measured-outlines-on-83345e8) on `83345e8` passed 7/10. Sorting and moving pads each passed 3/3, stacking passed 1/2, and both opposite signal rules stopped before motion. See the [last full primary pass](verification-31.md#selection-and-tracking-on-9e844a9) for the earlier 15/15 streak. The matched results below belong to a separate freeze.

## Six-hour acceptance review

| Goal | Evidence | Status |
|---|---|---|
| Model controls the order and target | [Reversal and target checks](verification-31.md#frozen-results-on-938f809) changed the first grasp or destination. The latest [swapped-color case](verification-31.md#measured-outlines-on-83345e8) kept the same first hand and failed. | Demonstrated on an earlier revision. Regression open. |
| Three successes per primary task | [31O](verification-31.md#selection-and-tracking-on-9e844a9) passed 15/15. The later 31Q trial stopped stacking after 1/2. | Earlier pass only. Wine release remains unverified. |
| Recovery from disturbance | The robot redirected both hands on [3/3 moved-pad trials](evidence/31q/gate31q_a_drift/bench_summary.json). | Passed for this disturbance. |
| New skill in each simulator | [Stove switch and Signal Select](verification-31.md#limits-of-transfer) scored 0/3 and 1/3. Signal Select was authored for this project. | Failed. Both tasks are now exposed. |
| Lower cost at equal or better success | [Matched 31N comparison](verification-31.md#matched-luna-comparison) includes every failed attempt. Adaptive used 73.2% fewer tokens than minimal and 0.55% more than assisted. | Passed against minimal. |
| Reproducibility | [31N replay](verification-31.md#reproducibility-of-the-75-trials) matched all 75 decisions and 62/63 eligible strict recordings. [31Q](evidence/31q/reproduction.json) reproduced all ten decisions. | One strict comparison mismatch on 31N. |

The campaign included 326 GPT-6 Luna episodes and [one SOL stacking diagnostic](evidence/25/sol/bench_summary.json). Across 141 benchmark summaries, 252 attempts reached native success and 75 did not. These are development totals across different revisions, tasks and policies. They cannot estimate the final policy's success rate. The 327 attempted episodes had a combined configured ceiling of 24,507,000 tokens. Every recorded attempt stayed within its action, wall-time and token limits. No physical robot was used.

## What the robot can do

On frozen revision `938f809`, GPT-6 Luna with adaptive control passed **15/15 primary trials** and corrected placement on **3/3 moving targets**. Wine reached the rack while held in every trial. Only the simulator's native predicate counted that as success. The model changed which hand closed first when the stacking instruction reversed. The [full comparison](verification-31.md#matched-luna-comparison) and [per-state records](evidence/31n/results.md) cover every attempt.

| Frozen policy | Five primary tasks | Moving targets | Switch | Signal Select | All states | Tokens |
|---|---:|---:|---:|---:|---:|---:|
| Adaptive | 15/15 | 3/3 | 0/3 | 1/3 | 19/24 | 134,983 |
| Assisted | 13/15 | 0/3 | 0/3 | 0/3 | 13/24 | 134,240 |
| Minimal | 0/15 | 0/3 | 0/3 | 0/3 | 0/24 | 503,504 |

**Transfer remains unproven.** Luna reused a transfer strategy on a switch and moved a protected cube twice. The [failure review](verification-31.md#limits-of-transfer) separates semantic selection from physical execution. All 24 minimal trials hit the local token guard. On reBot that happened before the first action, limiting what we can infer about direct control.

| Replanned with both cubes held | Moved the protected cube | Failed to operate a switch |
|---|---|---|
| ![The arms update their destinations](evidence/31n/recovery.gif) | ![The wrong hand picks a protected cube](evidence/31n/protected.gif) | ![The gripper fails to actuate the stove](evidence/31n/switch.gif) |

## Development of adaptive control

Episodes 57–72 used 159,965 tokens. These trials tested separate revisions, so their results cannot be combined into a qualifying streak. [Adaptive trials and clips](verification-adaptive.md) include successful corrections and the early transport failure. The [paid ledger](evidence/paid-episodes.csv) covers the attempted episodes, including stops before the first motion.

| Episodes | Evaluation | Luna | SOL | Tokens | Decisive observation |
|---|---|---:|---:|---:|---|
| 57–58 | [Assisted stack](verification-25.md) | 0/1 | 1/1 | 19,162 | Luna requested simultaneous placement twice. SOL selected the required order. |
| 59–63 | [First adaptive programs](verification-adaptive.md#development-after-the-first-model-directed-skills) | 1/5 | — | 106,448 | Only cream cheese passed. All five decision replays matched. |
| 64–69 | [Replanning](verification-adaptive.md#live-decisions-after-interruption) | 4/6 | — | 21,432 | One successful placement correction with both hands loaded. |
| 70–72 | [Focused decisions](verification-adaptive.md#one-decision-per-measurement) | 2/3 | — | 12,923 | Bowl and cheese passed. Wine stopped before grasping. |
| 73–85 | [First frozen candidate](verification-31.md#first-live-freeze) | 12/13 | — | 38,453 | Four primary tasks passed three states each. The comparison reserve stopped Cream Cheese. |
| 86–105 | [Primary and recovery gate](verification-31.md#first-complete-primary-and-recovery-runs) | 19/20 | — | 71,683 | Primary 15/15, recovery 3/3 and changed target 1/1. Cabinet 0/1. |
| 106–117 | [Destination selection](verification-31.md#confusing-a-starting-surface-with-a-destination) | 9/12 | — | 36,647 | Primary 9/11. Cheese landed on the butter and Wine stopped after a conflicting depth measurement. Cabinet regression 0/1. |
| 118–137 | [Separate pickup and placement](verification-31.md#live-results-with-separate-pickup-and-placement-decisions) | 19/20 | — | 50,393 | Primary 15/15, recovery 3/3 and changed target 1/1. The cabinet regression stopped before contact after an occluded comparison. |
| 138–153 | [Visible comparison choices](verification-31.md#spatial-decision-failure) | 15/16 | — | 58,722 | Primary 12/13. The exposed cabinet passed 3/3, including one confirmed release. |
| 154–166 | [Switch to direct control](verification-31.md#returning-from-direct-control) | 12/13 | — | 35,420 | Bowl stopped before contact. The four other primary tasks passed all three states. |
| 167–186 | [Requalification and stove holdout](verification-31.md#missing-source-in-a-held-out-scene) | 19/20 | — | 73,499 | Primary 15/15, recovery 3/3 and target control 1/1. The stove holdout stopped before pickup, 0/1. |
| 187–206 | [Landing and interrupted transport](verification-31.md#selecting-a-destination-with-both-hands-loaded) | 18/20 | — | 65,100 | Primary 15/15, recovery 2/3 and target control 1/1. The exposed stove task failed after the correct bowl was identified. Transfer stayed sealed. |
| 207–228 | [Held revisions and restricted approach](verification-31.md#another-scene-with-the-same-demand) | 20/22 | — | 67,289 | Primary 15/15, recovery 3/3 and target control 1/1. Exposed stove 0/1, second wine layout 1/2. The latter repeated a primary demand. |
| 229–250 | [Reach and support](verification-31.md#revising-an-unreachable-assignment) | 20/22 | — | 67,536 | Primary 15/15, recovery 1/2 and target control 1/1. Exposed second Wine 3/3 and stove 0/1. |
| 251–266 | [Rejected comparison request](verification-31.md#incomplete-qualification-after-a-rejected-request) | 14/16 | — | 42,634 | Primary 14/15. HTTP 400 in Cream Cheese invalidated the gate. The stove regression stopped before contact. |
| 267–341 | [Frozen comparison and controls](verification-31.md#frozen-results-on-938f809) | 34/75 | — | 802,607 | Adaptive 19/24, assisted 13/24 and minimal 0/24. Target-only control 1/1, exposed placement 1/2. Both transfer streaks failed. |
| 342–363 | [Selection and tracking](verification-31.md#selection-and-tracking-on-9e844a9) | 20/22 | — | 77,197 | Primary 15/15, shifted pads 3/3, changed target 1/1. Both selective streaks failed. |
| 364–373 | [Separate rule and motion decisions](verification-31.md#separate-rule-and-motion-decisions) | 6/10 | — | 32,735 | Selection failures stopped without contact. Sorting and stacking regressed. |
| 374–383 | [Measured outlines](verification-31.md#measured-outlines-on-83345e8) | 7/10 | — | 24,585 | Sorting and recovery 6/6. Stacking 1/2. Both selection trials stopped before motion. |

## Earlier assisted evaluations

**Box on Box.** The [first Luna gate](verification-23.md) stopped at 1/2. State 0 placed the requested base first and produced a stable stack. Repeated inspection in state 1 reached the token guard before either arm moved. State 2 was skipped. All 24 scripted placements passed. The shorter first prompt has been checked offline.

**Controller adaptation.** Replaying the same 45 commands [passed only the reference layout](verification-23.md#controlled-comparisons). The three individual changes each defeated the fixed sequence. With camera feedback and scripted choices, the frozen controller passed [3/3 changed-height stacks](verification-23.md#changing-the-box-heights) in 46, 49 and 46 actions. These trials test stacking under changed conditions and count as one ability.

**Sorting regressions.** The [mixed parcel test](verification-21.md) initially scored 0/3. The [revised grasp checks](verification-22.md) passed those three cases and three changed dimensions. These trials and the scripted stacks are excluded from the paid ledger. The [capability table](testing.md#capability-coverage) counts a change in geometry as another trial of the same skill.

## Verification since the original campaign

[Luna passed 12/12 LIBERO episodes](verification-19i.md) on `40086a8`. Milk, bowl, cream cheese and wine each passed three consecutive states. All three wine episodes ended before release, so placement after opening remains unverified. [SOL released milk in one independent check](verification-19i.md#independent-sol-check).

[Luna then passed 3/3 reBot T701-HT simulations](verification-20.md) on `d5907fe`. Both cubes rested on the correct pads after both hands opened. The two simulators use different success tests. Keep these results separate.

The **first 56 paid episodes** used **2,024,875 tokens**. LIBERO accounted for 1,912,133 over 51 episodes. Five reBot simulations used 112,742. These subtotals cover ledger rows 1–56. Earlier exploratory runs and offline replays have no role in these rates.

| Episodes | Report | Luna | SOL | Tokens across both models | Decisive observation |
|---|---|---:|---:|---:|---|
| 1–22 | [Original campaign](#complete-episode-ledger) | 11/22 | — | 1,759,439 | Three sample streaks came from different revisions |
| 23 | [BBQ sauce](evidence/sol/bbq-state-0.json) | — | 1/1 | 4,320 | Already exposed, with a larger front view |
| 24–25 | [19A · Tomato sauce](verification-19a.md) | 0/1 | 0/1 | 14,643 | Both stopped before grasping |
| 26–27 | [19B · Tomato sauce](verification-19a.md#step-19b-live-check) | 0/1 | 1/1 | 8,973 | SOL picked the can in the exposed scene |
| 28–29 | [19D · Center bowl](verification-19d.md) | 0/1 | 0/1 | 12,020 | Two objects shared one region |
| 30–31 | [19E · Bowl on a box](verification-19e.md) | 0/1 | 1/1 | 23,832 | Luna chose the upper bowl on the cabinet |
| 32–33 | [19F · Drawer bowl](verification-19f.md) | 0/1 | 0/1 | 10,788 | Luna chose correctly but depth blocked motion |
| 34–36 | [19G · Butter](verification-19g.md) | 1/2 | 1/1 | 22,922 | Luna succeeded on state 0 and approached a pudding box on state 1 |
| 37–38 | [19H · Bowl on a ramekin](verification-19h.md) | 0/1 | 0/1 | 22,058 | The hand obscured one of two bowls during inspection |
| 39–51 | [19I · Milk and three samples](verification-19i.md) | 12/12 | 1/1 | 33,138 | Nine Luna releases and three native wine successes before release. SOL released milk. |
| 52–54 | [20 · Two-arm sorting](verification-20.md) | 3/3 | — | 60,351 | Both cubes stayed supported on matching pads in all three simulations |
| 55–56 | [23 · Box on Box](verification-23.md) | 1/2 | — | 52,391 | A released stack, then a token stop before motion |

[Full paid episode ledger (CSV)](evidence/paid-episodes.csv) · [LIBERO recordings](verification-19i.md) · [Sorting](verification-20.md) · [Stacking](verification-23.md) · [Scripted tray baseline](testing.md#two-arm-sensor-baseline)

Each fraction counts native successes among attempted episodes. Skipped episodes have no score. The policy changed between checks. The SOL diagnostics use selected states and never count toward a Luna streak. In the ledger, `summary` and `leg` identify the source report and its one-based episode number. A release action records a gripper command. Check the measured opening and final view before inferring release. Runs without motion have no mean simulator time.

## Original campaign

**Historical snapshot at the end of Step 19 · Episodes 1–22**

At the end of Step 19, GPT-6 Luna had completed three consecutive episodes on each of the three sample tasks, on **three different policy revisions**. Across three fresh tasks, only **one of four** autonomous attempts succeeded. No single revision had passed the required 12 episodes. The new reBot T701 task was pending.

[All 22 episodes (CSV)](evidence/luna/episodes.csv) · [Benchmark summaries and recordings](evidence/luna/) · [Test method](testing.md) · [Active plan](plan.md)

### What passed

| Scene and native objective | Campaign | States 0 / 1 / 2 | Mean actions | Mean tokens | Mean seconds |
|---|---|---|---:|---:|---:|
| Tabletop · black bowl between plate and ramekin onto plate | [04](evidence/luna/campaign-04.json) | Pass / Pass / Pass | 25.7 | 5,728 | 28.1 |
| Grocery floor · cream cheese in basket | [09](evidence/luna/campaign-09.json) | Pass / Pass / Pass | 34.3 | 3,698 | 19.8 |
| Kitchen · wine bottle on rack | [08](evidence/luna/campaign-08.json) | Pass / Pass / Pass | 36.0 | 5,969 | 26.1 |

The bowl task requires placement. Lifting alone earns no credit. The rack predicate ended all three wine runs before an explicit release. Bowl state 2 also ended without a recorded release. These count as native successes. Stability after release is unverified in those four cases.

### Selected recordings

Each GIF plays at the recorded frame rate and holds the final frame for one second before looping. The first three examples show the three distinct scenes. The paired dressing runs show why execution alone is insufficient. The final failure motivated the camera change.

| Tabletop · 04, state 0 | Grocery floor · 09, state 0 | Kitchen · 08, state 1 |
|---|---|---|
| ![Bowl rollout](evidence/luna/bowl.gif) | ![Cream cheese rollout](evidence/luna/cream-cheese.gif) | ![Wine rollout](evidence/luna/wine.gif) |
| **Bowl passed** · 25 actions | **Cream cheese passed** · 34 actions | **Wine passed** · 36 actions |

| Dressing · 10, state 0 | Dressing · 10, state 1 | BBQ sauce · 11, state 0 |
|---|---|---|
| ![Dressing success](evidence/luna/dressing-pass.gif) | ![Dressing failure](evidence/luna/dressing-fail.gif) | ![BBQ failure](evidence/luna/bbq-fail.gif) |
| **Passed** · correct bottle | **Failed** · ketchup selected | **Failed** · ketchup selected |

### Generalization

| First exposure | Native results in order | What happened | Later scripted placements |
|---|---|---|---:|
| Ketchup · `libero_object/4` | Fail | Survey obscured basket. Luna chose milk and a floor patch. | 3/3 |
| Salad dressing · `libero_object/2` | Pass, fail | State 1 selected ketchup. The model claimed success despite a negative native result. | 3/3 |
| BBQ sauce · `libero_object/3` | Fail | Ketchup reached the basket while the requested bottle stayed outside. | 3/3 |

The benchmark stops at the first failure. Unattempted states are unscored. These three tasks are now development fixtures and cannot serve as untouched holdouts. Four observations across changing policies are too few to estimate a stable success rate.

### What changed after the failures

- Campaigns 01-04 exposed empty grasps, furniture and distractor selection. The driver now associates lettered image regions with bounded depth windows, spatial relationships and rim contact points.
- Campaigns 05-08 exposed gripper occlusion, incorrect grasp geometry, narrow rack edges and similar packages. The driver surveys with an empty hand, checks height and support width, and obtains wrist detail when thin packages are ambiguous.
- Campaigns 09-11 exposed bottle confusion and off-center placement. The driver projects measured centers into front crops, uses fitted container rims, checks aperture after release and verifies lifts using relative image motion.

| Campaign 11 · original 256 px | Offline regression · 512 px |
|---|---|
| ![Original front view](evidence/luna/front-256.png) | ![Higher-resolution front view](evidence/luna/front-512.png) |

The later profile doubled front-view resolution along each axis. Overhead and wrist views stayed at 256 square. The higher-resolution view made printed labels easier to distinguish. The original campaign ended before a paid Luna test of this change. [Later evaluations](verification-19i.md) included other changes as well, so they cannot isolate the cost or benefit of the resolution change.

### Verification and cost

| Gate | Result | Interpretation |
|---|---:|---|
| Ruff | Clean | Source and tests |
| Unit and mock integration | 167/167 | Windows conda environment |
| Scripted LIBERO transfers | 18/18 | Six tasks, three states each, scripted visual selections through real MCP |
| Other LIBERO checks | 25/25 | Includes depth, contact, orientation, bridge and negative controls |
| Failed episode replays | 11/11 | All 264 accepted actions reproduced offline |
| T701 baseline | 3/3 previously | Existing simulation tests only. New task outstanding. |

The 43 LIBERO checks passed across targeted runs. One contact test initially clipped front-view coordinates at 255. Its rerun passed after using the configured image bound. Scripted selections supply the object choice, so they cannot certify autonomous identification.

| Paid episodes | Count | Reported tokens | Mean tokens | Mean actions | Mean seconds |
|---|---:|---:|---:|---:|---:|
| Native success | 11 | 56,947 | 5,177 | 32.1 | 24.0 |
| Native failure | 11 | 1,702,492 | 154,772 | 24.0 | 57.2 |
| All revisions | 22 | 1,759,439 | 79,975 | 28.0 | 40.6 |

Failures accounted for 96.8% of tokens. The 22 runs used 617 actions and 892.5 seconds in total. No dollar price is inferred. Seven failures stopped at the token guard and four ended by client request. The historical 50% success rate combines development revisions and early stops.

### Complete episode ledger

All runs used the assisted GPT-6 Luna driver, seed 0, no demonstration, 40 actions and 180 seconds per episode. Campaigns 01-09 allowed 250,000 tokens per episode. Campaigns 10-11 allowed 75,000. Campaign numbers link to the original summaries. The CSV also records latency, simulator steps and local recording identifiers. Paths under `outputs/` in the source data identify the original local runs.

| Campaign | Task | State | Native result | Actions | Tokens | Seconds | Stop |
|---|---|---:|---|---:|---:|---:|---|
| [01](evidence/luna/campaign-01.json) | `libero_spatial/0` | 0 | Fail | 12 | 220,354 | 73.3 | Token guard |
| [02](evidence/luna/campaign-02.json) | `libero_spatial/0` | 0 | Fail | 24 | 218,897 | 68.9 | Token guard |
| [03](evidence/luna/campaign-03.json) | `libero_spatial/0` | 0 | Fail | 20 | 219,208 | 109.6 | Token guard |
| [04](evidence/luna/campaign-04.json) | `libero_spatial/0` | 0 | Pass | 25 | 4,263 | 27.2 | Native end |
| [04](evidence/luna/campaign-04.json) | `libero_spatial/0` | 1 | Pass | 27 | 8,657 | 30.8 | Native end |
| [04](evidence/luna/campaign-04.json) | `libero_spatial/0` | 2 | Pass | 25 | 4,263 | 26.2 | Native end |
| [04](evidence/luna/campaign-04.json) | `libero_object/1` | 0 | Fail | 19 | 216,135 | 64.2 | Token guard |
| [05](evidence/luna/campaign-05.json) | `libero_90/27` | 0 | Fail | 13 | 220,025 | 58.1 | Token guard |
| [06](evidence/luna/campaign-06.json) | `libero_90/27` | 0 | Fail | 17 | 221,042 | 64.3 | Token guard |
| [07](evidence/luna/campaign-07.json) | `libero_90/27` | 0 | Pass | 36 | 7,045 | 24.4 | Native end |
| [07](evidence/luna/campaign-07.json) | `libero_90/27` | 1 | Fail | 39 | 119,617 | 61.6 | Client |
| [08](evidence/luna/campaign-08.json) | `libero_90/27` | 0 | Pass | 36 | 7,080 | 25.9 | Native end |
| [08](evidence/luna/campaign-08.json) | `libero_90/27` | 1 | Pass | 36 | 3,743 | 28.7 | Native end |
| [08](evidence/luna/campaign-08.json) | `libero_90/27` | 2 | Pass | 36 | 7,084 | 23.7 | Native end |
| [08](evidence/luna/campaign-08.json) | `libero_object/1` | 0 | Fail | 31 | 16,038 | 20.8 | Client |
| [09](evidence/luna/campaign-09.json) | `libero_object/1` | 0 | Pass | 34 | 3,821 | 19.2 | Native end |
| [09](evidence/luna/campaign-09.json) | `libero_object/1` | 1 | Pass | 34 | 3,427 | 18.4 | Native end |
| [09](evidence/luna/campaign-09.json) | `libero_object/1` | 2 | Pass | 35 | 3,845 | 21.8 | Native end |
| [09](evidence/luna/campaign-09.json) | `libero_object/4` | 0 | Fail | 27 | 218,662 | 67.4 | Token guard |
| [10](evidence/luna/campaign-10.json) | `libero_object/2` | 0 | Pass | 29 | 3,719 | 17.1 | Native end |
| [10](evidence/luna/campaign-10.json) | `libero_object/2` | 1 | Fail | 31 | 17,370 | 20.6 | Client |
| [11](evidence/luna/campaign-11.json) | `libero_object/3` | 0 | Fail | 31 | 15,144 | 20.1 | Client |

### What remained after episode 22

The first 22 episodes used 1,759,439 of the original 6,000,000 budgeted tokens. Two authorized episodes remained at that checkpoint, insufficient to establish a fresh three-run streak.

The later protocol reserved an untouched task before viewing the scene, froze the driver and camera profile, and required states 0–2 to pass on the holdout and three samples. Each failed streak stopped for offline reproduction. [Step 19I](verification-19i.md) completed that protocol. [Step 20](verification-20.md) then tested a new reBot T701-HT task.

The [tracker](plan.md) links the dated reports and their evidence. The [new stacking evaluation](verification-23.md) is scored separately from simultaneous sorting.
