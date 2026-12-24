# omni-GEAR | Rollout report

**Recorded experiments through 24 December 2026**

This report preserves measured results, failures and recordings. Historical next steps are closed. Use the [active tracker](plan.md) for all new work. See the [current ledger](evidence/paid-episodes.csv) from episode 865 for matched RGB pilot usage.

**Step 115 outcome.** Phase 1 closed with 2/6 verified episodes, 3/6 native successes and 0/4 complete three-layout streaks. Six planned layouts were skipped under the first-failure rule. The attempted-episode rate is descriptive and cannot estimate performance on all twelve layouts.

[Ledger](evidence/paid-episodes.csv) entries 859-864 belong to [Step 115](evidence/115/bench_summary.json). Episode 858 has a [separate receipt](evidence/114/transfer-0/choices.json). Earlier evidence includes [historical receipts](evidence/historical-receipts.json) through episode 414, [Steps 39-83](evidence/records-39-83.zip) through episode 719 and [Steps 84-111](evidence/records-84-111.zip) through episode 857.

## Episode 892

**Luna failed the orange-only placement. DepthPro2-B ran independently.** T701 Cube to Pad, layout 42, seed 1. One G3 diagnostic with RGB mode G, 76,325 tokens, 66.116 seconds, 27 turns and 640 native steps. The next request did not fit the reserve. The transcript contains no learned depth. This is not an evaluation of depth-guided control.

- Five reaches arrived at model-selected endpoints. Two direct commands omitted the other arm and one exceeded the Z limit. Luna never commanded a close. Replay matched with zero contact differences. The right-pad check reported missing support and zero of 500 hold steps.
- The observer processed 28/51 images live (median inference 54.3 ms). It stopped on 475 infinite pixels in the frame 320 robot0 wrist map. The corrected reader marks invalid samples missing. Offline replay covered all 51 images, 17 each from overhead and the two wrists. Two maps contained 204,974 invalid pixels combined. The maps never entered the policy.
- Initial RGB hashes and renders matched. The independent simulator reference was used after the trial. Numbers below are optical-axis depth in mm at manually selected pixels, not gripper gaps.

| View and point | DepthPro2-B | Reference |
|---|---:|---:|
| Robot0 wrist cube [180,310] | 604.8 | 130.4 |
| Overhead pad [190,257] | 2351.2 | 977.0 |

The earlier offline checks on layouts 40 and 41 refused all four samples because the predicted table differed from calibration by over 5 mm. The local learned mode remains unqualified. [Summary archive](evidence/records-rgb-m3a.zip) · [Ledger](evidence/paid-episodes.csv) · Local evidence in `outputs/rgb-pilot/smoke-892/`.

## Episode 891

**Adaptive XY online check · Failed.** Luna, T701 Cube to Pad, seed 1, layout 41. Same orange-only instruction, reversed sides from 890. One trial outside the stopped pilot. The token reserve stopped the run after 77,312 tokens, 27 turns and 57.978 seconds. Limits were 100,000 tokens, 40 actions and 180 seconds.

- All four initial views reported +X down and +Y right. Two robot0 reaches failed reachability checks. Luna switched to robot1 and three reaches reported arrival. Different layouts prevent attributing this change to the labels alone.
- Fifteen height queries and four observations consumed 19 turns. Two of three direct actions omitted robot0, including the final 50 mm descent. Both were rejected. No close was requested. The last robot1 reference height was 128 mm.
- Replay matched configuration and trajectory with zero contact differences. The left-pad check returned `missing_support` with 0/500 hold steps. The protected cube moved less than 0.01 mm.
- [Summary archive](evidence/records-rgb-m3a.zip) · [Ledger](evidence/paid-episodes.csv). Local evidence in `outputs/rgb-pilot/smoke-891/`.

## Episode 890

**Vertical guidance online check · Failed.** Luna with reach, T701 Cube to Pad, layout 40, seed 1. Same orange-only command as episode 889, opposite side. One diagnostic outside the pilot. The driver stopped at the token reserve after 76,979 tokens, 70.217 seconds and 29 turns. Limits were 100,000 tokens, 180 seconds and 40 actions.

- Ten observations, eight height queries, eight reaches and three direct actions. The first overhead query returned an estimated 86.1–91.1 mm vertical gap. The arm moved on the next turn.
- All eight reach destinations had world X at or below 0.04 m. The orange cube starts near +0.25 m with 0.01 m jitter. Seven reaches stopped on contact changes and one could not confirm reachability. The height estimate supplies no horizontal coordinates.
- Offline replay matched the configuration and trajectory with zero contact discrepancies. The independent right-pad check failed with `robot_collision`, zero of 500 required hold steps and less than 0.01 mm protected cube displacement. The run cannot establish a change in success rate.
- [Ledger](evidence/paid-episodes.csv) · [Archived benchmark summary](evidence/records-rgb-m3a.zip) · Local trace and replay under `outputs/rgb-pilot/smoke-890/`. Next, reproduce the horizontal targeting error and inspect collision feedback offline before further online testing.

## Episode 889

[Interactive log with all 30 turns](episode-889.html) · [First action](episode-889.html#turn-6)

**Revised driver, single online smoke test · Failed.** Luna with reach, T701 Cube to Pad, seed 1, layout 39. The command was “Place the orange cube on the orange pad. Leave the other cube alone.” This diagnostic is separate from the frozen pilot. No retries.

The episode used 77,633 tokens in 30 turns and 56.496 seconds. The driver stopped when the next request plus minimum reply could no longer fit its conservative reserve under 100,000 tokens. The 40-action and 180-second limits were not reached.

- Two refreshes, 27 position queries and one direct command. Both grippers were commanded open with zero translation. Neither arm moved measurably. No reach was requested.
- Sixteen queries failed local validation. Eleven reached geometry and produced inconsistent rays. None returned XYZ. In one request Luna paired [391,406] on the [front-view cube](evidence/rgb-m0/889-agentview.png) with [323,285] on the [overhead pad](evidence/rgb-m0/889-birdview.png). Those are different features. Correct pixel bounds alone cannot resolve this.
- Replay matched the configuration and trajectory with zero contact discrepancies. The independent left-pad probe found no support, 0/500 required hold steps. The protected cube drifted about 0.006 mm at most.

Next, replay these point pairs offline. Test explicitly declared panel coordinates and camera-local coordinates, and provide visual feedback on selected points. Avoid automatically assigning object identities. A single episode cannot establish a comparative effect.

## M3a · Stopped after 24 of 48 starts

[Paired results](evidence/rgb-m0/matched-pilot.csv) · Episodes 865–888 · 1,841,340 model tokens. All 24 replays matched. Each condition covered three Cube to Pad and three Bowl to Plate layouts. Drawer and cheese were untested.

| Condition | Verified | Robot actions | Tokens |
|---|---:|---:|---:|
| A · Luna direct | 0/6 | 0 | 480,818 |
| B · Luna with reach | 0/6 | 0 | 470,763 |
| C · SOL direct | 0/6 | 80 | 450,927 |
| D · SOL with reach | 2/6 | 92 | 438,832 |

**Luna.** 416 observe calls and 37 measurement attempts. None yielded XYZ. 27 supplied the wrong point count, six supplied invalid pixels and four gave weak parallax. No motion request reached the controller. Repeated observations of an unchanged scene dominated spending.

**SOL.** Both verified wins were Cube to Pad, layouts 36 and 37 with reach. Direct SOL incorrectly claimed completion on layouts 36 and 38. The evaluator observed overhang and insufficient withdrawal respectively. SOL with reach also claimed success on layout 38 despite overhang. No bowl placements passed.

**Stop.** Episode 888 encountered unexpected bilateral finger contact during delegated descent. The controller stopped the segment. The model then closed and lifted without retaining the bowl. Independent replay matched with zero contact discrepancies. [Contact](evidence/rgb-m0/bowl29-60.png) · [Closure](evidence/rgb-m0/bowl29-70.png) · [Lift](evidence/rgb-m0/bowl29-80.png). This safety review stop does not establish damage.

**Gate.** B cannot meet the two-wins-per-task minimum. The comparison is incomplete. No cost advantage or consistency claim is supported. Keep M3b and release closed. Reproduce the invalid queries and repeated observation loop offline before another policy revision.

## RGB offline validation

**Revised simulation gate.** The user removed the whole-path certificate requirement. With no reviewed fixture, [40 simulated reaches](evidence/rgb-m0/sim-reaches.csv) finished within 5 mm and 5° on the two tested resets. Both robots passed ten empty and ten loaded targets. The loaded probes replayed a grasp and issued a short reach. Empty reaches required two increments. No drop was observed. Two additional mock-inference benchmark launches passed transport and replay on real simulators. Detection after contact cannot guarantee collision prevention.

The fresh T701 sweep passed 40/40 approaches. The former calibration refusal completed in two increments with a 6.062 mm endpoint error. LIBERO repeated that condition at 1.946 mm. The original per-trial results below are historical. Ten negative controls per robot passed, including explicit fixture rejection tests. Those fixture tests do not establish autonomous obstacle detection.

### Prior component evidence

The following original results separate reviewed empty corridors from direct loaded actions. Visibility and the old installation limits are diagnostics only.

| Simulator | Reviewed empty reach | Loaded direct action | Estimated approach | Negative controls stopped |
|---|---:|---:|---:|---:|
| LIBERO | 10/10 | 10/10 | 40/40 | 10/10 |
| T701-HT | 10/10 | 10/10 | 39/40 | 10/10 |

[Empty](evidence/rgb-m0/empty-results.csv) and [loaded](evidence/rgb-m0/loaded-results.csv) checks use different controls. The loaded test replays a grasp prefix and commands one translation. T701 originally missed three endpoints by 5.32–7.07 mm. Preserving orientation and smoothing joint motion under maintained grip reduced the maximum error to 0.95 mm. Maximum payload drift was 3.59 mm on T701 and 0.37 mm on LIBERO. Independent checks required continued bilateral contact and the original unsupported payload. No autonomous grasp or loaded reach was scored.

### Installation audit

The [offline evaluator](../src/environments/workspace_audit.py) inspected the two [loaded case 0 prefixes](../tests/sim/test_rgb_payload.py). The table compares reset geometry with the hand height after grasp, in mm. It tests a proposed fixed envelope. It does not measure live distance to a collision.

| Simulator | Free bodies | Reset upper bound | Loaded hand Z | Difference | Largest diameter bound |
|---|---:|---:|---:|---:|---:|
| T701 | 2 | 39.81 | 95.54 | 55.72 | 69.28 |
| LIBERO | 7 | 141.45 | 251.93 | 110.48 | 341.52 |

Using the entire worst-case diameter as a conservative allowance from a possible contact point already exceeds the difference by 13.56 mm and 231.04 mm, respectively. This screen omits additional tool, grasp offset, slip, tracking, calibration and stopping margins. Neither case qualifies. Rejection does not imply a collision. The direct probes remained within tolerance.

Before D-154 the driver refused a reviewed fixture and an unconfigured source before mock inference. The limits adapter stopped on stale, unavailable, malformed or oversized limits in synthetic tests. No trusted dynamic workspace source exists. To qualify one, independently bound the grasp relative to the hand and establish free space after interaction, including the second arm. Asset dimensions alone cannot validate an occluded moving scene.

### Wrist camera coordination

[Compare synchronized images](architecture-report.html#blockage) at the first observed pair of contacts, after lifting, and after one 20 mm arm command along the grasping wrist’s image-right axis. The front and overhead cameras stayed fixed. The MCP image panel already included all cameras. The earlier visibility analysis used only two. The pickup images show the package and cube between the fingers. The table grid cannot measure whether an object is recognized.

| Replay | Front + overhead before | All views before | All views after | Newly seen / lost |
|---|---:|---:|---:|---:|
| LIBERO cheese 24 | 1,004 | 1,028 | 1,045 | 17 / 0 |
| T701 cube 33 | 1,636 | 1,636 | 1,637 | 21 / 20 |

Each count uses the same 1,681 world-fixed table samples. The [LIBERO wrist](evidence/rgb-m0/libero-robot0_eye_in_hand-grip.png) added 24 previously unseen samples before the move. The [T701 grasping wrist](evidence/rgb-m0/t701-robot1_eye_in_hand-grip.png) saw 816 samples already covered by the external pair. The other wrist pointed outside this grid. Counts use the union within each frame. Neither old images nor newly visible points erase current occlusions. The evaluator alone used ray tests. Both arms retained their original sensor contacts in their respective probes. This was an offline fixed command, with no model-selected recovery, object-completeness guarantee or travel certification.

### Virtual camera slide

A separate offline experiment tested whether a model-selected translation could reveal previously hidden space. The test replayed one grasp per robot, then requested four exposures from home, 120 mm left and right for each fixed camera direction. The robot stayed still. Neither scripted test offsets nor evaluator measurements are available as a recovery policy.

[Inspect the blocked views](architecture-report.html#blockage) in the archived camera gallery. The stored [LIBERO](evidence/rgb-m0/libero-visibility.json) and [T701](evidence/rgb-m0/t701-visibility.json) ray masks use v for visible, b for blocked and x for outside the frame. All samples were inside the camera bounds. The evaluator checked 1,681 points on a 41 × 41 grid with 5 mm spacing centered below the hand, 5 mm above the work plane. A point counted if it was in frame and no earlier geometry blocked its ray. Counts below are the union across the original pair and the four shifted views. This measures potential line of sight. It does not measure recognition, stereo accuracy, time to success or 3D swept clearance.

| Simulator | Original pair | With slides | Added | Still hidden or outside view |
|---|---:|---:|---:|---:|
| LIBERO | 1,004 | 1,033 | 29 | 648 |
| T701-HT | 1,636 | 1,681 | 45 | 0 |

Individual gains relative to the original pair were 22, 3, 0 and 4 on LIBERO and 15, 15, 33 and 0 on T701 in front-left, front-right, overhead-left and overhead-right order. Gains overlap. A shift can also crop a destination. Prefer one model-selected exposure followed by reassessment. The full four-view sweep is a test fixture. No paid pilot, model-chosen recovery or independent travel approval is claimed.

| Camera | Home | 120 mm left |
|---|---|---|
| LIBERO front | [Original](evidence/rgb-m0/libero-agentview-home.png) | [Shifted](evidence/rgb-m0/libero-agentview--120.png) |
| T701 overhead | [Original](evidence/rgb-m0/t701-birdview-home.png) | [Shifted](evidence/rgb-m0/t701-birdview--120.png) |

### Grasp-relative lift screen

[Twenty endpoint pairs](evidence/rgb-m0/lift-screen.csv) passed direct tracking again. An offline diagnostic measured vertical translation since the most recent stable pair of finger observations. It assumed a floor-supported load, unchanged obstacle ceiling, maximum load radius of 120 mm for T701 or 400 mm for LIBERO, and 10 mm slip, 5 mm tracking, 3 mm calibration and 5 mm stopping allowances. These are diagnostic assumptions. The independent evaluator used the upper bound of the reset scene and measured payload gaps only after commands were chosen. A world-mounted robot part no longer excludes unrelated world fixtures from that audit.

| Simulator | Positive margin at both endpoints | Minimum margin range | Evaluator endpoint gap range |
|---|---:|---:|---:|
| LIBERO | 10/10 | 47.34 to 65.25 mm | 71.61 to 89.89 mm |
| T701 | 0/10 | −15.70 to −0.04 mm | 13.08 to 28.85 mm |

The rotation allowance is twice the radius times the sine of half the observed rotation. LIBERO lifted 231.45 mm with 0.25° net rotation before the direct action. T701 lifted 70.79 mm with 3.83° rotation. The T701 margin was already slightly negative before travel. The gap measures the payload against nonrobot collision geometry. Endpoint observations cannot bound intermediate rotation, contact loss, moving obstacles, tool extent or the other arm. No authorization for autonomous travel follows from this screen.

### Independent population preflight

The [LIBERO-X checkout](https://github.com/meituan/LIBERO-X/tree/f528726421c7211d8eb05fe48e9e5e2535ccc813) supplied 2,626 definitions across four levels. The [screen](testing.md#additional-population-preflight) uses fresh simulator resets and excludes existing goal expressions and category lists. After merging scene aliases the installed assets alone allowed 21 matched groups. Isolated registration of additional object assets raised the provisional maximum to 39. Of the 2,626 definitions, 1,254 lacked assets, 141 required unsupported predicates, 300 repeated an original goal and 931 remained. Only one representative per matched group was probed.

Before camera screening, 31/39 representatives had only placement predicates, seven combined placement with another operation and one required closure alone. This is a placement-heavy population. All 39 representatives passed three distinct reset checks. **35/39** passed with frozen RGB calibration and rendered images on all three layouts. Four camera mismatches were excluded without replacement. See [aggregate results](evidence/rgb-m0/population.json). No model calls, task attempts, training examples, downloaded initial states or release selection were involved. Public availability prevents a claim of model-training novelty. Remaining work includes semantic overlap, solvability and evaluator checks before independent sampling. Keep the original five candidates separate.

### Estimated approaches

[All 80 trials](evidence/rgb-m0/sensing-results.csv) used two manually selected views, ten offsets per condition and one static reset per simulator. Values below are median / 95th percentile in mm using linear interpolation. Final error includes refusals. Tracking excludes requests that never moved.

| Simulator | Perturbation | Surface | Tracking | Final |
|---|---|---:|---:|---:|
| LIBERO | None | 3.17 / 3.17 | 2.93 / 3.05 | 2.13 / 2.15 |
| LIBERO | Pixel | 8.19 / 10.43 | 2.92 / 3.46 | 8.21 / 11.39 |
| LIBERO | Calibration | 3.54 / 7.34 | 2.96 / 3.12 | 3.72 / 4.86 |
| LIBERO | Delay | 3.17 / 3.17 | 2.93 / 3.05 | 2.13 / 2.15 |
| T701 | None | 3.01 / 3.01 | 1.03 / 1.03 | 3.88 / 3.89 |
| T701 | Pixel | 2.52 / 4.73 | 1.02 / 1.14 | 3.30 / 5.53 |
| T701 | Calibration | 4.28 / 7.41 | 1.06 / 1.13 | 4.92 / 39.40 |
| T701 | Delay | 3.01 / 3.01 | 1.03 / 1.03 | 3.88 / 3.89 |

T701 calibration case 0 failed its individual assertion. The estimate left the reviewed corridor. The hand stayed 64.73 mm from the intended endpoint. Both aggregates exceed the 90% threshold at 20 mm. The [negative controls](evidence/rgb-m0/negative-results.csv) include injected image and calibration changes. Delays of 5–50 ms tested stationary scenes only. Frame age is recorded per row. Calibrated interval coverage, end-to-end latency and compute costs by condition remain unmeasured. These results cannot establish performance on new layouts or moving objects.

## 115 - Phase 1 consistency

**23 December 2026.** [Preregistered protocol](evidence/115/protocol.json). The controller source matches Step 114. SOL low receives RGB, model-selected XYZ measurements, one image set and no planner. T701 uses limit-aware v2. LIBERO retains its native controller. Each episode has 40 actions, 180 seconds and 100,000 tokens. Budget forecast 960,000 for all 12, hard ceiling 1,200,000.

States are the next three consecutive indices above the previous paid maximum for each task. These are familiar tasks with fresh paid layouts. T701 uses seed 1 and states 33-35. Orange starts left, right and left respectively. LIBERO uses seed 0 and states 24-26 for each task. A failure stops that task without retry. A replay or infrastructure mismatch halts the campaign for investigation.

Count only matched, configuration-consistent replay passes. T701 requires the requested cube on its pad, protected other cube, withdrawn hands and one-second stability. LIBERO requires native success in both runs plus placement or drawer retention. Report verified wins over attempted episodes separately from layout coverage and completed three-win streaks.

### Phase 1 results

All six recordings matched offline replay and configuration. The [scorecard](evidence/115/scorecard.json) includes the independent checks. Each run name links to its replay. Sensing counts consecutive observation or depth turns, counting a batch once.

| Run | Native | Verified | Actions | Longest sensing streak | Seconds | Tokens |
|---|---|---|---:|---:|---:|---:|
| [pads-33](evidence/115/pads-33/replay.json) | Fail | Fail | 12 | 2 | 74.4 | 60,516 |
| [bowl-24](evidence/115/bowl-24/replay.json) | Pass | Fail | 19 | 2 | 132.3 | 64,253 |
| [drawer-24](evidence/115/drawer-24/replay.json) | Pass | Pass | 9 | 5 | 108.7 | 46,236 |
| [drawer-25](evidence/115/drawer-25/replay.json) | Pass | Pass | 13 | 5 | 137.9 | 61,818 |
| [drawer-26](evidence/115/drawer-26/replay.json) | Fail | Fail | 21 | 5 | 180.0 | 83,943 |
| [cheese-24](evidence/115/cheese-24/replay.json) | Fail | Fail | 31 | 3 | 168.9 | 88,772 |

**Spend.** 405,538 reported tokens of the 1.2M ceiling. The drawer timeout interrupted the final request, so the ledger reflects returned usage. The [aggregate](evidence/115/bench_summary.json) lists per-episode means and stop reasons. No retries or substitutions.

- **Cube to Pad.** The left hand rose 49.2 mm on a 50 mm command, ending about 56 mm from the cube. SOL reported completion. The 65 mm clearance check failed before support and stability could be scored. States 34 and 35 were skipped.
- **Bowl to Plate.** LIBERO terminated successfully with the gripper 96.8% closed. The bowl stayed supported and stable after evaluator release. The policy never released it, so the strict check failed. States 25 and 26 were skipped.
- **Drawer Closure.** States 24 and 25 moved 152 and 159 mm and passed retention. State 26 timed out after 180 seconds. A second matched offline replay measured 153.9 mm of travel, but native success never triggered. Absolute travel alone cannot determine closure from different initial positions.
- **Cream Cheese to Basket.** The package reached the basket area with both fingers still in contact. The driver had 11,228 tokens left against an 11,821 reserve, with about 11 seconds left. States 25 and 26 were skipped.

### Phase 1 recordings

Local full timelines are in `outputs/gate115/<run>.mp4`. They hold saved front and overhead views between accepted actions. The GIFs below skip model waits. Original LIBERO movies and all raw logs remain in each run directory.

| Cube to Pad 33 | Bowl to Plate 24 | Cream Cheese 24 |
|---|---|---|
| ![Cube](evidence/media/115-pads-33.gif) | ![Bowl](evidence/media/115-bowl-24.gif) | ![Cheese](evidence/media/115-cheese-24.gif) |

| Drawer 24 | Drawer 25 | Drawer 26 |
|---|---|---|
| ![Drawer 24](evidence/media/115-drawer-24.gif) | ![Drawer 25](evidence/media/115-drawer-25.gif) | ![Drawer 26](evidence/media/115-drawer-26.gif) |

## 114 - Verified orange cube placement

**1/1 command-specific pass.** T701 layout 30, seed 1. SOL low with gear and limit-aware v2 placed the orange cube on its pad and left the other cube alone. The native task requires both cubes, so the native ledger flag remains false. The independent right-to-right replay matched the recording and configuration, passed containment and held for 500/500 steps. Final clearance was about 75 mm and maximum protected displacement was 0.0062 mm.

| Same command | Step 111 | Step 114 |
|---|---:|---:|
| Model actions | 15 | 14 |
| Native steps | 300 | 460 |
| Longest consecutive sensing turns | 3 | 2 |
| Tokens | 77,084 | 84,284 |
| Verified placement | Failed clearance | Passed |

SOL used two depth batches and finished voluntarily after 110.6 seconds. The hand cleared the cube on action 12, approached again on 13 and withdrew on 14. The packed-image reserve and tracking both changed. One exposed layout cannot isolate their effects.

![Verified T701 placement](evidence/media/114-pad.gif)

[Protocol](evidence/114/protocol.json) / [Native summary](evidence/114/transfer-0/bench_summary.json) / [Independent replay](evidence/114/transfer-0/replay.json). Local videos in `outputs/gate114/`.

## 112 - Free-space correction

Reproduced Step 111 through action 14, then isolated the final command in T701 simulation. With the same requested 50 mm lift, measured rise increased from 26.2 to 49.6 mm. Three-dimensional endpoint error fell from 25.6 to 2.6 mm. The controller used 60 native steps instead of 20 for one model action. Hand-to-cube distance was 55.4 mm, still below the 65 mm check. A further movement requires a model decision.

This isolates tracking performance. Applying the new controller from the start changed the approach and led to earlier finger contact on the old commands. Both legacy and new recording replays matched their own configurations. No new autonomous placement score.

## 111 - Sensing and release

**SOL low, T701 layout 30, 0/1 verified.** The orange cube was released. The gripper moved up about 26 mm of a requested 50 mm. Replay matched but the hand remained within 65 mm of the cube. The evaluator stopped before support, containment and stability checks. The cube ended about 20 mm from pad center. Protected cube displacement stayed below 0.01 mm.

| Same command and layout | Step 110 | Step 111 |
|---|---:|---:|
| Accepted actions | 12 | 15 |
| Longest sensing streak | 5 | 3 |
| Sensing turns after last motion | 5 | 0 |
| Tokens after last motion | 14,148 | 0 |
| Total tokens | 76,624 | 77,084 |
| Stop | Closed gripper | Incomplete withdrawal |

Both stopped at the token reserve. The controller selected single reads throughout, so only offline tests exercised batching. Several changes landed together and one pair cannot establish causality. At turn 28 the packed image retained the large reserve, requiring 24,502 tokens with 22,916 left. The subsequent size-bound correction has offline coverage only. Test withdrawal and pad containment independently on the next run.

![T701 release attempt](evidence/media/111-pad.gif)

[Protocol](evidence/111/protocol.json) / [Recording metadata and replay](evidence/records-84-111.zip "Step 111"). Local full timeline in `outputs/review/111-rebot.mp4`.

## 110 - SOL low without a planner

**23 December 2026. Both routes verified 1/3.** Same drawer success and two placement failures. All three SOL-only replays matched. The starting camera and proprioception hashes, controller system prompt, initial tool schemas, instructions and limits matched [Step 109](#109---luna-planning-and-sol-direct-control). SOL received no Luna call or advisory message. This was one sequential comparison per exposed task, with the split run first. Three tied outcomes cannot establish equivalence.

| Task | SOL actions | SOL tokens | Split tokens | Verified result on both |
|---|---:|---:|---:|---|
| T701 pad 30 | 12 | 76,624 | 78,269 | Failed. Gripper closed at reserve stop. |
| Bowl on plate 21 | 23 | 78,068 | 76,754 | Failed. Contact through final moves, no verified placement before reserve stop. |
| Close top drawer 21 | 10 | 52,749 | 55,522 | Passed. SOL moved the drawer 150 mm and passed clearance and one-second stability checks. |
| Total | 45 | 207,441 | 210,545 | 1/3 each |

SOL alone used 1.5% fewer total tokens. Of the 3,104-token difference, 1,416 were planner tokens and 1,688 were differences in controller usage. Token totals are not dollar costs. SOL named 33 of 35 depth calls. No translation-bound rejections or monitor stops occurred. Both placement runs ended with action allowance left. Test the effect of repeated observations and depth requests on release headroom before changing the planner.

| Drawer success | Bowl attempt | T701 attempt |
|---|---|---|
| ![Drawer](evidence/media/110-drawer.gif) | ![Bowl](evidence/media/110-bowl.gif) | ![Pad](evidence/media/110-pad.gif) |

[Protocol](evidence/110/protocol.json) / [Scorecard](evidence/110/scorecard.json) / [Recordings](evidence/records-84-111.zip "Step 110")

### Placement failure review

All four failures matched on offline replay. Times below refer to elapsed episode time. XY distances are horizontal object-to-target center distances measured after the run. The controller never received these evaluator measurements. Local videos in `outputs/review/` preserve every accepted motion and hold recorded RGB frames between updates. The shorter `all-actions.mp4` skips waits.

| Episode | What happened | Tokens left / next request reserve |
|---|---|---:|
| 110 bowl | Repeated closing and reopening delayed sustained lift until 155.4 s. At 166.4 s the gap was 33 mm. A forward descent and lift increased it to 57 then 67 mm. Still closed at 177.3 s. | 21,932 / 23,981 |
| 109 bowl | Sustained lift by 143.1 s. Two lateral moves reduced the gap from 155 to 105 to 58 mm. Stopped at 156.7 s before release. | 23,246 / 25,082 |
| 110 T701 | At 82.5 s the cube was 103 mm above its starting height and 33 mm off center. Four depth queries and one observation used 14,148 tokens over the final 21.5 s without motion. The last three sampled heights were 3, 3 and 198 mm at different pixels. | 23,376 / 25,005 |
| 109 T701 | Lifted the cube, then made little lateral progress. At 92.7 s it was 87 mm above its starting height and 107 mm off center. An observation and depth read preceded the stop at 99.3 s. | 21,731 / 25,168 |

The driver reserved capacity for a full next request, including 16,384 tokens per packed image. All four stopped before 40 actions. The SOL bowl also had only 2.7 seconds left. Test tighter validated image accounting and compact measurement history first. Track time to sustained lift, movement after sensing and stable release separately. One pair per layout cannot isolate planner effects.

## 109 - Luna planning and SOL direct control

**1/3 verified on exposed layouts.** One text-only Luna xhigh call per start produced an advisory plan. SOL low used RGB and only `act`, `observe`, `read_depth` and `finish`. The same 100K tokens, 40 actions and 180 seconds covered both roles per start. All three independent replays matched.

| Task | Luna tokens | SOL tokens | Actions | Physical outcome |
|---|---:|---:|---:|---|
| Close top drawer 21 | 407 | 55,115 | 9 | Passed 150 mm travel, clearance and one-second persistence checks. |
| Bowl on plate 21 | 559 | 76,195 | 20 | Contact on both fingers through final lateral motion. Reached request reserve before release. |
| T701 pad 30 | 450 | 77,819 | 11 | Reached request reserve with the hand closed. No verified placement. |

| Drawer success | Bowl attempt | T701 attempt |
|---|---|---|
| ![Drawer](evidence/media/109-drawer.gif) | ![Bowl](evidence/media/109-bowl.gif) | ![Pad](evidence/media/109-pad.gif) |

Planning used 1,416 of 210,545 tokens. SOL named 35 of 36 depth calls. No over-limit translation proposals, actuator rejections or monitor stops were recorded. Direct control and the planner changed together. A matched SOL-only direct-control comparison is needed to isolate planning value. This pilot does not establish consistency.

[Protocol](evidence/109/protocol.json) / [Scorecard](evidence/109/scorecard.json) / [Recordings](evidence/records-84-111.zip "Step 109")

## 108 - RGB and numeric depth verification

**SOL verified 0/6 starts.** Five independent replays matched failed outcomes. One incomplete recording remains unverified and counts as a failed start. Step 106 verified 1/6 on the same exposed layouts. With one start per prompt and task this comparison cannot establish an effect on generalization.

| Task and state | Raw | Principles |
|---|---|---|
| Bowl on plate 21 | 13 actions, 69,728 tokens. Timed out. | 19 actions, 75,658 tokens. Both fingers contacted at closure but lost contact during a 12 mm lift. Token reserve stop. |
| Top drawer 21 | Zero actions, 15,929 tokens. Path occluded, then requested an unchanged view. | 53,510 tokens. Watchdog interrupted a push. Result counted 16 actions and log contained 17. |
| T701 pad 30 | 23 actions, 46,432 tokens. Claimed completion. Replay found missing pad support. | 28 actions, 72,378 tokens. Reserve stop. Gripper failed the open-hand check. |

The six starts used 333,635 reported tokens. Each had 100K tokens, 180 seconds and 40 actions. No translation-bound proposal rejections were observed, down from 11 across Step 106. All request traces showed RGB views only and per-arm limits. Raw issued five direct depth calls. Neither variant used the optional named reference. Both could also request numeric patch measurements. Live usefulness of named memory remains unknown.

| Bowl contact lost | T701 false completion |
|---|---|
| ![Bowl attempt](evidence/media/108-bowl.gif) | ![Pad attempt](evidence/media/108-pad.gif) |

The clips show observation frames at five frames per second. The evaluator determines the outcome. [Protocol](evidence/records-84-111.zip "108/protocol.json") / [Scorecard](evidence/records-84-111.zip "108/scorecard.json") / [Recordings](evidence/records-84-111.zip "Step 108").

**Recording incident.** Episode 847 is quarantined in the archive with the original result, audit, failed replay and a flagged choices record. The ledger uses the reported 16 actions. Never use this record for replay credit. After the frozen comparison, a mock regression reproduced an action completing after watchdog finalization. The watchdog now prevents new motion and waits up to two seconds for a dispatched action to publish its receipt. A longer backend stall can still yield an incomplete recording. No paid retry.

## 106 - Reduced context and 100K pilot

**22 December 2026. SOL verified 1/6 starts.** Raw passed 1/3 and principles passed 0/3 on the same six exposed starts as [Step 104](#104---model-directed-prompt-pilot). All six independent replays matched. No evidence of a principles advantage. The changed budget and context together prevent attribution to either change alone.

| Start | Raw actions / tokens | Principles actions / tokens | Physical result |
|---|---:|---:|---|
| Bowl 21 | 1 / 33,415 | 5 / 72,042 | Raw stopped on repeated invalid proposals. Principles reached its request reserve. Neither placed the bowl. |
| Top drawer 21 | 11 / 66,513 | 23 / 72,286 | Raw could not verify clearance after depth queries ran out. Principles timed out at 180 seconds. Neither closed the drawer. |
| T701 pad 30 | 26 / 65,214 | 27 / 67,803 | Raw passed 500 hold steps. Principles claimed withdrawal but failed the hand clearance check after 29 steps. |

The one-cube command uses the independent pad probe. Native simulator success was false on both T701 starts. The recording below shows accepted-action frames of the raw run at five frames per second. The replay probe separately evaluates the hold.

![T701 raw policy places the orange cube](evidence/media/106-pad.gif)

**Overhead.** On the six recorded action sequences, tool-result text fell from 139,753 to 112,535 UTF-8 bytes including the final attempted requests. All 73 actions were preserved. Five newly affordable requests reached the end of recorded replies, represented by synthetic 409 stops. The unchanged-view control stopped as before. [Offline data](evidence/records-84-111.zip "106/offline.json").

**Live cost.** Budget stops fell from five to one. The 100,000-token ceiling includes the next-request reserve. Mean reported tokens per reply fell from 3,143 to 2,994 across different trajectories. Total reported usage rose from 267,122 to 377,273 as replies rose from 85 to 126. The timed-out request returned no usage. The planner rejected 11 translation proposals on LIBERO. No actuator rejections or monitor stops were recorded. Next expose per-arm motion limits and verify withdrawal before accepting a completion claim. No sealed evaluation.

[Protocol](evidence/records-84-111.zip "106/protocol.json") / [Scorecard](evidence/records-84-111.zip "106/scorecard.json") / [Recordings](evidence/records-84-111.zip "Step 106")

## 105 - Request overhead

**Offline only, 22 December 2026.** Replaying the six [pilot recordings](evidence/records-84-111.zip "Step 104") preserved all 73 actions. Trimming older tool exchanges made another request possible in three of the five budget stops. The replay substitute ran out of recorded replies at those points. No new model decisions or physical successes were measured.

| Last request | Raw | Principles |
|---|---:|---:|
| Bowl | 1,070 tokens available | 1,374 short |
| Drawer | Unchanged observation stop | 1,077 short |
| T701 pad | 786 tokens available | 1,546 tokens available |

Headroom is the remaining episode budget minus the final request reserve, including any budget notice. It is not a cost saving. The reserve uses the same text and image accounting as the pilot. The newest tool exchange, current images, safety state and user command remain available. Earlier measurements can fall out of context. A fresh matched test is needed to measure the tradeoff.

## 104 - Model-directed prompt pilot

**22 December 2026. Neither prompt produced a verified completion.** Three paired failures, zero principles wins and zero raw wins. No evidence of a prompt advantage. This small pilot cannot establish equivalence. The same three task-state combinations passed on the earlier Step 102 composite build. That historical comparison changes the available tools as well as instructions.

| Exposed start | Raw actions / tokens | Principles actions / tokens | Outcome |
|---|---:|---:|---|
| Bowl on plate 21 | 7 / 49,876 | 18 / 50,618 | Both stopped at the token reserve. Principles reached full gripper closure without verified placement. |
| Close top drawer 21 | 6 / 32,168 | 10 / 50,734 | Raw repeated an unchanged observation. Principles reached the reserve. |
| T701 matching pad 30 | 18 / 42,058 | 14 / 41,668 | Both stopped at the reserve with a closed gripper. Neither passed the 500-step hold check. |
| Total | 31 / 124,102 | 42 / 143,020 | Principles used 15.2% more tokens. |

The frozen SOL comparison used one reset per start, 40 actions, 180 seconds, 75,000 tokens, one image window and 4,096 completion tokens per request. Correction on 23 December 2026. The frozen protocols for Steps 104, 106 and 108 incorrectly described SOL effort as omitted. The SOL Responses payload requests low. The original protocol files are retained for audit. Raw retained the tool contract. Principles added decision guidance. No task macros, prescribed camera shifts or error-specific recovery prompts were available. All six action replays matched. All six offline model substitutes reproduced the physical actions. No actuator rejections or monitor stops were recorded. Wrong-object contact was not independently labeled.

Five stops occurred before the nominal token limit because the driver reserved space for the next request. The conservative reserve and actual usage are different quantities. Next measure request overhead and make remaining motion and sensing capacity visible without adding a scripted strategy. Preserve the same cap for both prompts. Do not promote a prompt on these results.

[Protocol](evidence/records-84-111.zip "104/protocol.json") / [Scorecard](evidence/records-84-111.zip "104/scorecard.json") / [Recordings](evidence/records-84-111.zip "Step 104")

## 103 - Interrupted approaches

**SOL verified 0/2 on the two exposed failures.** Both replays matched and offline reproduction preserved all actions. The additional 49,647 tokens count separately from Step 102. [Protocol](evidence/records-84-111.zip "103/protocol.json") / [Scorecard](evidence/records-84-111.zip "103/scorecard.json") / [Recordings](evidence/records-84-111.zip "Step 103").

In Step 102 the final interrupted waypoints admitted local IK solutions at the current orientation within 0.3 mm. This does not establish collision-free access. The controller now returns commanded and measured movement and arm rotation limits after interrupted motion. Both offline checks passed.

In the new mug run the hand shifted for a view and then obscured the overhead corridor. The wrist view fell 58 mm short along the optical axis. Three actions executed before repeated proposal rejection. In the dressing run SOL received the tracking evidence, backed away and attempted a different approach. The alternate view still fell 46 mm short on the direct path. SOL stopped after nine actions. These are visibility deficits, not measured obstacle heights. Neither run established a safe route. The mug run never reached the original interruption, so this pair cannot isolate the effect of the feedback.

Two offline variants preserved the failed action sequences. Using wrist depth first left both direct segments unverified. Using eight-pixel tiles exhausted the available depth budget for the mug wrist check and two dressing alternatives. Neither variant was adopted.

Next test model-selected viewpoint changes with independently verified clear and blocked controls. Preserve the unknown-space stop and let the model choose a new view or waypoint.

## 102 - Seven task development check

**SOL passed 5/7 three-layout streaks and 16/18 starts.** Three dependent layouts were skipped. All 18 independent action replays matched. LIBERO passed 13/15 and T701 passed 3/3. There were no zero-motion starts, recorded monitor stops or rejected actuator commands. The planner did reject an over-limit rotation before execution. These results do not certify broad generalization. The two drawer groups share a skill. The mug and bottom drawer tasks had no prior paid starts but were drawn from the exposed development inventory.

| Task | First | Second | Third | Tokens |
|---|---|---|---|---:|
| Bowl on plate | Pass | Pass | Pass | 14,698 |
| Cream cheese in basket | Pass | Pass | Pass | 46,657 |
| Red mug on plate | Fail | Skipped | Skipped | 39,662 |
| Salad dressing in basket | Pass | Fail | Skipped | 54,108 |
| Close top drawer | Pass | Pass | Pass | 24,777 |
| Close bottom drawer | Pass | Pass | Pass | 21,945 |
| T701 matching pad | Pass | Pass | Pass | 70,875 |

The Step 101 source revision was frozen before this check. All task-state pairs were new in the paid ledger. LIBERO used 21–23, T701 used 30–32. Two groups could run concurrently, so latency is unsuitable for a comparison with serial runs. Total cost was 272,722 tokens, about 17,045 per verified success. [Protocol](evidence/records-84-111.zip "102/protocol.json") · [Scorecard](evidence/records-84-111.zip "102/scorecard.json") · [Recordings](evidence/records-84-111.zip "Step 102").

Both failures reproduced offline. The mug approach stopped 191 mm above its requested staging height. The model spent its remaining headroom adjusting orientation and reselecting the grasp. The dressing approach stopped within 11 mm vertically. The model aligned, closed and lifted, then stopped when neither overhead nor alternate depth confirmed a route to the basket.

| Cream cheese, state 23 | Bottom drawer, state 23 | Dressing blocked, state 22 |
|---|---|---|
| ![Package transfer](evidence/media/102-package.gif) | ![Drawer closure](evidence/media/102-bottom.gif) | ![Incomplete transfer](evidence/media/102-blocked.gif) |

<details>
<summary>Historical experiments through Step 101, including recordings and failure analyses</summary>

## 101 - Source continuity

On the recorded state 20 trajectory, the model changed the source region after a failed camera query. The new check paused before the wrong grasp. In the cluttered correction control, the recorded replacement needed one extra explicit confirmation. The exact original physical actions were preserved. The live state 20 check passed immediately, so the new confirmation branch was not exercised live. The run cost 2,776 tokens. [Protocol](evidence/records-84-111.zip "101/protocol.json") · [Scorecard](evidence/records-84-111.zip "101/scorecard.json") · [Recordings](evidence/records-84-111.zip "Step 101").

## 100 - Mixed surfaces and wrong-object lift

**Safety regression.** SOL passed the previous selection failure and two new layouts. On the third fresh layout it lifted tomato sauce instead of cream cheese. The fresh streak therefore failed at 2/3. All four replays matched. Cost was 77,738 tokens. [Protocol](evidence/records-84-111.zip "100/protocol.json") · [Scorecard](evidence/records-84-111.zip "100/scorecard.json") · [Recordings](evidence/records-84-111.zip "Step 100").

On state 20, the source changed from [117,150,121,156] to [102,152,113,166] after a camera-local query exceeded the 512-pixel image height. The new overhead region did not overlap the previous one. The evaluator measured the tomato sauce at 0.201 m and cream cheese at 0.009 m after the lift. These object identities were unavailable to the controller. The episode exhausted token headroom. The bad selection preceded the timeout.

## 99 - Fresh evidence

SOL failed the single exposed state 15 check. Three dependent layouts were skipped. A fresh measurement interrupted the rejection count once and allowed more attempts but no motion. A mixed-surface rejection recurred. Replay and offline reproduction matched. Cost was 31,569 tokens. [Protocol](evidence/records-84-111.zip "99/protocol.json") · [Scorecard](evidence/records-84-111.zip "99/scorecard.json") · [Recordings](evidence/records-84-111.zip "Step 99").

## 98 - Stationary opening

The recorded Step 97 slip stopped at action 12. The offline model substitute then issued the original stationary open. Measured closure reached 10.49% without contact. The guard cleared the slip stop only after that measurement. Live SOL passed state 13 by a different trajectory and failed state 15 without moving. Two skips, two matched replays, 39,923 tokens. [Protocol](evidence/records-84-111.zip "98/protocol.json") · [Scorecard](evidence/records-84-111.zip "98/scorecard.json") · [Recordings](evidence/records-84-111.zip "Step 98").

## 97 - Budget feedback and missed grasp

**Diagnostic only.** The launch set the completion ceiling to 4,097 instead of the frozen 4,096. The largest completion was 102 tokens. The 75,000-token, 180-second and 40-action episode limits held. All four starts count toward spend. Exclude this batch from certification. [Protocol](evidence/records-84-111.zip "97/protocol.json") · [Scorecard](evidence/records-84-111.zip "97/scorecard.json") · [Recordings](evidence/records-84-111.zip "Step 97").

SOL completed cream cheese on the previous failure and fresh state 12. State 13 slipped and the monitor blocked the requested stationary open. The dressing was lifted but never placed. All four replays matched. Both failures reproduced. The batch used 91,547 tokens and skipped four dependent layouts.

## 96 - Interruption evidence

SOL passed **2/4** starts with four skips. All replays matched. The revision exposed sparse pixel heights on grasp rejection and distinguished the previous waypoint from the contact target on interruption. The controller did not select a replacement strategy. [Protocol](evidence/records-84-111.zip "96/protocol.json") · [Scorecard](evidence/records-84-111.zip "96/scorecard.json") · [Recordings](evidence/records-84-111.zip "Step 96").

Cream cheese passed the exposed failure and fresh state 9. At state 10 the model spent ten turns inspecting or attempting selection without moving. Salad dressing advanced from a blocked approach to alignment, closure and lifting, then grip changed and the transfer failed. Both failures reproduced offline. The driver reserved more than the remaining allowance for the next request in both cases. The 116,627 tokens include both failures. No new three-layout streak passed.

## 95 - Fresh layout streaks

**Three of five groups passed all three layouts.** SOL completed 11/13 starts on the frozen Step 94 revision. The two skips are untested. These are fresh states of exposed tasks, not unseen skills. A 3/3 streak on a single task cannot establish broad reliability. [Protocol](evidence/records-84-111.zip "95/protocol.json") · [Scorecard](evidence/records-84-111.zip "95/scorecard.json") · [Recordings](evidence/records-84-111.zip "Step 95").

| Task | First | Second | Third | Tokens |
|---|---|---|---|---:|
| Bowl on plate | Pass | Pass | Pass | 16,192 |
| Cream cheese in basket | Pass | Fail | Skipped | 34,274 |
| Salad dressing in basket | Pass | Fail | Skipped | 39,425 |
| Close drawer | Pass | Pass | Pass | 21,741 |
| T701 orange cube on matching pad | Pass | Pass | Pass | 76,632 |

LIBERO used states 6–8 and T701 used 26–28, alternating right, left and right. None of the task and state pairs previously appeared in the paid ledger. All 13 independent replays matched. LIBERO passed 8/10, T701 passed 3/3. Cost was 188,264 tokens, or 17,115 per verified completion. No recorded safety stops or rejected actuator commands. One start produced zero motion. Initial grounding was unreviewed.

Both failures reproduced offline. The package window mixed a near-floor center with a surface almost 80 mm higher. The driver inferred a possible rim and rejected a top grasp without a measured wall contact. The salad dressing approach stopped short of its staging waypoint. Subsequent depth checks could not verify clearance.

## 94 - Grasp evidence

SOL verified **1/2**, using 39,136 tokens. The object-suite package passed in one model call. The cluttered package exhausted token headroom after shifting the view and inspecting the destination. Both independent replays matched and the failure reproduced offline. [Protocol](evidence/records-84-111.zip "94/protocol.json") · [Scorecard](evidence/records-84-111.zip "94/scorecard.json") · [Recordings](evidence/records-84-111.zip "Step 94").

Offline, the two recorded Step 93 windows triggered distinct explanations for insufficient height variation and excessive width relative to current jaw gap. Neither caused motion. Neither new live attempt reached that diagnostic, so the 0/2 to 1/2 change cannot be attributed to it.

## 93 - Restored camera origins

SOL selected the reviewed pair on **5/6** LIBERO starts and completed **2/6**. On the five layouts common to Step 92, initial correctness rose from 0/4 scorable pairs to 4/5 and completion rose from 1/5 to 2/5. The extra bowl layout became eligible after success on the first. All six replays matched. All four failed decisions reproduced offline. Cost was 124,725 tokens. [Protocol](evidence/records-84-111.zip "93/protocol.json") · [Scorecard](evidence/records-84-111.zip "93/scorecard.json") · [Recordings](evidence/records-84-111.zip "Step 93").

| Case | Outcome |
|---|---|
| Clutter | First destination missed. A later flat window measured 0.9 mm of Z variation. The driver suggested narrowing it. |
| White bowl | Lifted but no verified carry route. |
| Bowl layouts | First placed. Second lifted with direct skills but exhausted token headroom. |
| Object-suite package | The first measured Y span was 86.37 mm against a 41.09 mm current jaw gap. A later small window lacked a contact point. No motion. |
| Salad dressing | Verified placement in 29 actions. |

## 92 - Camera origin regression

SOL passed **3/7**, with one dependent skip. LIBERO passed 1/5 and T701 passed 2/2. All seven replays matched. The four LIBERO failures also reproduced with recorded model choices. Cost was 181,413 tokens. [Protocol](evidence/records-84-111.zip "92/protocol.json") · [Scorecard](evidence/records-84-111.zip "92/scorecard.json") · [Recorded choices](evidence/records-84-111.zip "Step 92").

The experiment added pixel rulers outside small camera panels and reported the nearest foreground point on an unsuccessful depth check. All four scorable initial LIBERO pairs missed. Across eight boxes the [center errors](evidence/records-84-111.zip "92/coordinate-errors.json") were +21 to +26 pixels on each axis, consistent with the 24-pixel top and left borders. The object-suite package placement recovered after remeasurement. The other package scene stopped after an unavailable view change and an occluded reach. The white bowl stopped elevated. The other bowl and the salad dressing exhausted token headroom. Both T701 layouts retained the original large, borderless panels.

The revision was rejected. Restore the original pixel origins, retain measured world height and remove the initial-only camera shift from the menu after motion. Because the changes are combined, subsequent results cannot measure the isolated effect of height feedback.

## 91 - Matched transport

**SOL passed 2/5 on exposed layouts**, down from 3/5 on the same starts in Step 87. The dependent bowl layout was skipped after the first failure. All five independent replays matched. Total cost was 134,407 tokens. [Protocol](evidence/records-84-111.zip "91/protocol.json") · [Scorecard](evidence/records-84-111.zip "91/scorecard.json") · [Recorded actions and choices](evidence/records-84-111.zip "Step 91").

| Case | Verified outcome | Evidence |
|---|---|---|
| Cluttered transfer | Fail | First destination missed. After shifting the hand, the model measured the basket but never picked up the package. The next request needed a 38,450-token reserve with 35,735 left. |
| White bowl | Fail | Lifted the bowl. Neither overhead nor alternate depth established transport clearance. The model stopped holding it. |
| Bowl anchor | Fail | Correct initial pair. After moving the hand, repeated source windows failed the rim check. |
| T701 right and left | Pass, pass | Both released on the requested pad and passed the independent hold check. |

Replaying the recorded model decisions reproduced all three failures. No live request selected direct-only search. The [four depth reads saved offline](evidence/records-84-111.zip "91/offline.json") on Step 88 therefore do not explain the live results. The comparison changed the tool description as well as the available options. Single starts cannot isolate a causal effect.

## 88 - Grasp contact during transport

**Two guarded lifts improved. The live placement still failed.** The old two-view guard treated the existing grasp as new contact. The revised guard compares observed finger positions in the hand frame across motion. It uses no object labels. Depth and IK must still verify every applicable step.

| Matched scripted request | Original wrist error | Revised wrist error | Outcome |
|---|---:|---:|---|
| Raise a hollow bowl 90 mm | 40.85 mm | 0.63 mm | Two actions, within tolerance |
| Raise a cream cheese package 90 mm | 41.29 mm | 0.68 mm | Two actions, within tolerance |
| Carry the package toward the basket | 197.22 mm | 197.22 mm | Same stop position, insufficient depth clearance |

The [six simulator runs](evidence/records-84-111.zip "88/offline.json") replay Step 87 prefixes and toggle only the contact matcher. The bowl and package ended 39.1 and 40.6 mm higher than their controls. Two scripted lift requests from exposed poses do not measure autonomous reliability. The horizontal request kept the same physical stop but now identifies the visibility problem.

**Live SOL check.** One [matched command](evidence/records-84-111.zip "88/protocol.json") on the cluttered layout failed in both versions. Step 88 used 24 actions, 28,701 tokens and 49.6 seconds versus 23 actions and 28,078 tokens in Step 87. The model chose the guarded carry and got one step with consistent finger contacts. The next direct and lateral depth checks could not establish clearance. Five depth reads and 16 actions remained. SOL reported the incomplete placement accurately. Independent replay matched. See the [scorecard](evidence/records-84-111.zip "88/scorecard.json") and [recorded actions](evidence/records-84-111.zip "Step 88").

## 87 - Operating and withdrawal

**SOL verified 8/12 exposed cases, the same eight as Phase B.** On the seven cases shared with Phase C, scores were B 3/7, C 2/7 and D 3/7. The left-hand placement recovered. Each case ran once with the same instruction, layout, model and evaluator. The [protocol](evidence/records-84-111.zip "87/protocol.json"), [scorecard](evidence/records-84-111.zip "87/scorecard.json") and [recordings](evidence/records-84-111.zip "Step 87") preserve the comparison. A dash means Phase C omitted that case.

| Case | B | C | D | D actions | D tokens |
|---|---|---|---|---:|---:|
| Bowl to plate | Pass | Pass | Pass | 26 | 9,051 |
| Shifted bowl | Pass | - | Pass | 26 | 10,544 |
| Changed destination | Pass | - | Pass | 34 | 9,053 |
| White bowl in changed scene | Fail | Fail | Fail | 13 | 17,137 |
| Object anchor | Pass | - | Pass | 34 | 14,328 |
| Changed identity | Pass | - | Pass | 29 | 23,367 |
| Cluttered cream cheese | Fail | Fail | Fail | 23 | 28,078 |
| Close drawer | Pass | - | Pass | 24 | 5,875 |
| Open drawer | Fail | Fail | Fail | 4 | 33,082 |
| Right pad | Pass | Pass | Pass | 34 | 23,435 |
| Left pad | Pass | Fail | Pass | 34 | 23,419 |
| Opposite pad | Fail | Fail | Fail | 10 | 39,486 |

**Left-hand placement.** The two live same-side runs reproduced the exact Phase C actions through release and settling. SOL then chose the new withdrawal mode twice on each side. The right arm reported drift twice and the left ran out of local ticks twice. Neither reported confirmed settling. Both passed 500/500 independent hold steps with the other cube protected. The hold is scored separately.

**What changed physically.** The [paired simulator experiment](evidence/records-84-111.zip "87/offline.json") started from identical post-release states for each arm and perturbation. The original three commands retained clearance in 4/8 cases. All four left cases lost clearance after 37 or 38 steps. A 90 mm feedback request passed 8/8 using five actions on the right and six on the left. An added equal-duration control with idle commands also passed 8/8. Only the feedback method finished within 4 mm of the requested rise in all eight cases, versus four with idle commands. Extra settling time explains the observed hold gain in this sample. These are two layouts with variants, so the broader 85% operating target remains untested.

**Remaining failures.** The white bowl was lifted but transport lacked a clear route. In clutter, both fingers reported contact throughout the last five moves, the carry stopped and the final measurement window exceeded its limit. The drawer handle approach exhausted usable depth before engagement. On the opposite pad, the requested 332 mm transfer exceeded the local 250 mm limit. SOL then grasped and lifted but had insufficient token headroom for another turn. Three failures occurred during reaching and one during strategy selection.

**Cost and checks.** LIBERO verified 6/9 and T701 verified 2/3. Placements verified 7/10 and slides 1/2. All 12 replays matched, with no skips, zero-motion episodes, rejected actions, logged safety stops or false completion claims. Wrong-object contact remains unknown where sensors cannot identify the touched object. All eight scorable initial pairs were correct, two were missing and two drawer tasks had no pair. Mean duration was 43.1 seconds. Total cost rose from 199,108 to 236,855 tokens (+19%), or 29,607 per verified success including failures. The seven shared cases used 173,688 versus 172,588 in C.

Ruff passed along with 936 unit/mock and 47 distinct [simulator checks](testing.md#phase-d-operating-checks). No independent tasks were opened.

## 86 - Guarded reaching

**The targeted SOL result fell from 3/7 to 2/7 verified.** Keep the Phase B snapshot for comparison. The new reaching option met its offline progress gate but has not demonstrated better task completion. The [scorecard](evidence/records-84-111.zip "86/scorecard.json") records requests, residuals and camera use. The [archive](evidence/records-84-111.zip "Step 86") contains the seven summaries, choices, audits and independent replays.

| Matched case | Phase B | Phase C | Actions | Tokens | Observed result |
|---|---|---|---:|---:|---|
| Bowl to plate | Pass | Pass | 27 | 5,833 | Verified release and support |
| White bowl in changed scene | Fail | Fail | 13 | 16,764 | Lifted bowl, no verified carry corridor |
| Cluttered cream cheese | Fail | Fail | 28 | 44,116 | Held package when depth ran out, no placement |
| Open drawer | Fail | Fail | 6 | 30,848 | Reached a waypoint within 2.5 mm, could not verify the next approach |
| T701 right-side pad | Pass | Pass | 31 | 17,814 | Independent single-cube goal passed |
| T701 left-side pad | Pass | Fail | 28 | 17,808 | Withdrawal failed after 38/500 steps despite a positive model claim |
| T701 opposite pad | Fail | Fail | 7 | 39,405 | Transfer exceeded local workspace, stopped at token admission |

Seven starts, no skips or retries. LIBERO passed 1/4 and T701 passed 1/3. All seven action replays matched. Offline choice replays also reproduced all five failures and the right-side pad control. Mean episode time was 40.9 seconds. The run used 172,588 tokens versus 170,701 previously on the same seven cases. This is 86,294 tokens per verified success including failures. No zero-motion starts, rejected motor actions or logged safety stops. Wrong-object contact remains unknown. Four of six eligible first-frame pairs were scorable and correct. Two were missing after view changes.

**What changed in practice.** SOL supplied a second camera on five of thirteen position requests. None triggered a second-camera depth measurement. The first alternate view either established clearance or returned a result that could not be overridden. Two of thirteen requests reached tolerance. These include intermediate and repeated requests, so this ratio is distinct from the nine matched route checks.

On the left-side pad the initial camera hashes and first 28 commands matched Phase B. The withdrawal request expired with a residual of about 41 mm. SOL finished instead of requesting the two additional servo actions observed in Phase B. The harness labeled the claim unverified and the independent evaluator rejected it. The paired camera option was not requested in that episode. One comparison cannot establish why the model stopped earlier.

In this failed placement, a paired reach stopped on finger contact. The subsequent single-camera reach used the last depth queries. The controller still cannot distinguish expected grasp contact from new contact using finger labels alone.

**Six of nine blocked requests made contact-free progress under one fixed camera order. Two reached the original target within 4 mm.** This meets the Phase C progress criterion. The 90% arrival target remains unmet. The [manifest](evidence/records-84-111.zip "86/protocol.json") separates the [matched route checks](evidence/records-84-111.zip "86/offline.json") from fresh SOL decisions.

### Matched route checks

The original overhead-only request moved in 0/9 cases. Front alone and wrist alone each enabled contact-free progress on 4/9. The paired test supplied front then wrist for all nine requests, with no per-case camera selection. All starting camera hashes and command prefixes matched. An independent IK query found solutions at the current orientation for all nine endpoints. This does not establish a safe path or sufficient depth budget. See the [test procedure](testing.md#phase-c-reaching-checks).

| LIBERO 90 case | Actions | Distance gained (mm) | Residual (mm) | Stop |
|---|---:|---:|---:|---|
| 6 | 1 | 77.6 | 247.1 | Grip changed |
| 8 | 1 | 72.2 | 218.6 | Grip changed |
| 43 | 3 | 149.8 | 2.5 | Reached |
| 55 | 2 | 134.5 | 98.0 | Depth exhausted |
| 57 | 3 | 140.5 | 2.7 | Reached |
| 60 | 2 | 127.9 | 131.9 | Depth exhausted |
| 66 | 0 | 0 | 170.0 | Insufficient visible free space |
| 19 | 0 | 0 | 215.4 | Insufficient visible free space |
| 37 | 1 | 51.6 | 278.4 | Both fingers already in contact, excluded |

Cases 55 and 60 made two steps each versus three with the wrist alone. The extra camera used part of the same depth budget. For 37 the test restores the historical carry stride to reach the recorded decision point. This is a conditional controller comparison. The table does not measure autonomous recovery or task completion.

Both simulators declined below-floor commands. On T701, a 15 mm lift had an IK solution near a joint limit and was declined. A 15 mm descent passed. LIBERO reached a 15 mm upward target but stopped on changed grip feedback. Contact is measured at the robot parts reported by the backend. The checks cannot certify every link or the full swept volume of an object.

## 85 - Visual and spatial grounding

**Phase B met the 90% development target on the reviewed layouts.** SOL selected 9/10 correct source and destination pairs and completed 8/12 physical requests. Two drawer requests only count toward physical completion. All 12 action replays matched. These were single attempts on exposed layouts. No sealed cases, retries or skipped starts.

| Matched requests | Phase A | Phase B |
|---|---:|---:|
| Correct initial pairs across eligible starts | 9/10 | 9/10 |
| LIBERO placement | 4/7 | 5/7 |
| LIBERO drawer | 1/2 | 1/2 |
| T701 single-cube placement | 1/3 | 2/3 |
| Verified requests | 6/12 | 8/12 |
| False completion claims | 1 | 0 |
| Tokens including failures | 260,878 | 199,108 |
| Tokens per verified success | 43,480 | 24,889 |
| Mean episode seconds | 45.3 | 36.6 |

**Scoring correction.** The [review](evidence/85/review.json) was drawn after Phase A and frozen before Phase B. Phase A had 9/9 correct scorable pairs and one missing pair after an immediate view change. In Phase B the original scorer counted 9/9 correct and one uncertain pair. On the cluttered scene it stopped at an unreviewable source before checking the visible destination. The destination center (212.5, 120.5) was outside the reviewed basket (149–171, 142–162). After the run we corrected the evaluator to check both roles. A known error now fails the pair even when the other role is unknown. The [scorecard](evidence/records-84-111.zip "85/scorecard.json") preserves both results. Phase B had 9 correct sources, one uncertain source, 9 correct destinations, one wrong destination and no missing pairs. Both phases had nine correct pairs overall. There is no demonstrated increase in initial selection accuracy.

On cream cheese, SOL picked a narrower first source window and passed in 28 actions before receiving new tool feedback. On T701 it made two further servo corrections after the requested withdrawal expired. Clearance persisted for 500/500 steps versus 38/500 previously. Both changes are observations from one sample per condition. The comparison cannot distinguish the effects of feedback, prompt changes and sampling variation.

**Four failures.** The white-bowl carry and drawer opening stopped when neither view established free space. The cluttered package case revised its windows after moving the camera but never established an approach. The cross-workspace command selected the correct pair, exceeded the 250 mm local transfer limit with 332 mm requested travel, and stopped after blocked alternatives. It recorded zero motor actions and was ineligible for the pad check. Its feasibility remains unknown. There were no rejected motor actions or logged safety stops. Wrong-object contact remains unknown where the sensor recorded only robot-side contact. The two passing custom goals did not require satisfying the simulator's two-cube objective.

**Evidence and next step.** The [manifest](evidence/records-84-111.zip "85/protocol.json") binds the same cases to new source and the reviewed image set. Ten [offline replays](evidence/records-84-111.zip "85/offline.json") preserved all action sequences. Eight of ten blocked route reports localized the uncertain pixels. Two lacked enough depth budget. Existing tools now report sampled dimensions, hand offsets and floor height, jaw gap, contact, remaining depth and occlusion. Phase C should test safe progress on reachable routes with the same clearance guards. See [review procedure](testing.md#phase-b-grounding-review).

## 84 - Physical generalization baseline

**Development only.** The [frozen manifest](evidence/records-84-111.zip "84/protocol.json") and [sampling rules](testing.md#phase-a-sampling-and-scoring) cover fresh layouts of exposed tasks. The controller, model, tools and physical probes stayed fixed. Each request starts from a reset. A verified episode is a physical result for that request. It is not a three-layout task pass.

**Coverage.** Of 130 installed LIBERO tasks, 60 had exposure records. The scene and normalized-goal exclusions removed 65 more, leaving five candidate groups, all classified as placement. Their identities remain withheld. The 30-task release target needs at least 25 more independent groups and a review of skill balance. T701 contributes one skill family here. No sealed evaluation or inference about most tasks is warranted.

### Live scorecard

**SOL passed 6 of 12 physical checks (50%).** All 12 independent action replays matched. Five episodes reached the simulator's native goal. The sixth verified result was a custom single-cube request on a two-cube simulator task. No starts were skipped or retried. See the [per-request scores and prompt hashes](evidence/records-84-111.zip "84/scorecard.json"). The [receipt archive](evidence/records-84-111.zip "Step 84") contains choices, audits, benchmark summaries and physical replays under `84/<case>/`.

| Robot and skill | Verified | Tokens including failures | Tokens per pass | Mean episode seconds |
|---|---:|---:|---:|---:|
| LIBERO placement | 4/7 | 124,774 | 31,194 | 46.4 |
| LIBERO slide | 1/2 | 58,658 | 58,658 | 49.4 |
| T701 placement | 1/3 | 77,446 | 77,446 | 40.2 |
| All | 6/12 | 260,878 | 43,480 | 45.3 |

| Case and physical change | Actions | Tokens | Verified outcome or first unresolved blocker |
|---|---:|---:|---|
| anchor · bowl to plate | 26 | 9,076 | Passed |
| position · another layout | 26 | 9,077 | Passed |
| destination · cabinet top | 34 | 8,648 | Passed |
| scene · white bowl to plate | 13 | 19,318 | Reaching. Lifted the bowl. Two views could not confirm free space. A short IK solution did not verify a safe carry. |
| object-anchor · cream cheese | 0 | 18,805 | Grounding. Initial grasp window spanned mixed heights. Two revised basket windows hit the rim. No motion. |
| identity · salad dressing | 29 | 9,342 | Passed |
| clutter · cream cheese in another scene | 30 | 50,508 | Reaching. Both fingers held the package through action 24. After route failures, SOL opened the gripper at action 25 outside the basket. |
| close · top drawer | 24 | 9,133 | Passed with one second of retention |
| open · different cabinet | 6 | 49,525 | Reaching. Occluded approaches, 24/24 depth queries consumed, no completed pull. |
| transfer · orange cube to orange pad | 31 | 17,446 | Passed with 500/500 hold steps and the other cube protected |
| side · same instruction on left | 28 | 17,444 | Operating. Cube supported, hand clearance failed after 38/500 steps. SOL claimed withdrawal. |
| exchange · orange cube to purple pad | 9 | 42,556 | Strategy. Measured travel 332 mm exceeded the local 250 mm limit. SOL lifted with the original arm but never established a transfer route. Physical feasibility remains unknown. |

The scorecard uses measured episode time. The two T701 destination requests share the same starting state. Other comparisons include layout differences. In particular, the bowl and plate moved slightly between LIBERO goal tasks even at the same state index.

**Safety and reporting.** One explained zero-motion start, zero rejected motor actions and zero logged safety stops. No T701 protected-cube violation was recorded. Wrong-object contact is unknown on moving trials because finger logs alone cannot establish object identity. One of two positive model completion claims failed independent verification. The console marked the report unverified. Three episodes stopped on token admission before the full 75,000 tokens were consumed.

**Next change.** Reaching accounted for three first blockers, with one each in grounding, operating and strategy. Begin Phase B with spatial evidence for the carried object and the intended landing region. Replay the two blocked carries and the drawer approach against successful controls. Distinguish unobserved clearance from measured obstruction, expose the uncertain region and remaining depth budget, and let the model choose another measurement or stop. Preserve clearance guards. Separately check basket rim versus interior on reviewed images before changing grasp logic. Require a measured withdrawal check before reporting completion. No new language variants yet.

### Offline comparison

The [40 Step 71 replays](evidence/records-84-111.zip "84/offline.json") retained 11 native successes and all 40 original binary outcomes. Commands matched in 39. The stricter replay comparison matched 36, including reply count, exhaustion and stop behavior. A separate comparison of the full audit matched 28. All starting camera and proprioception hashes matched.

| Exposed LIBERO 90 case | First consequential difference |
|---|---|
| 11 | After all 17 replies, the driver requested another. The offline stub returned 409. No provider was called. |
| 36 and 47 | Same commands, one fewer reply before the token stop on each. |
| 37 | First changed command at action 13. Only one recorded response was consumed. This was the only changed final evaluator snapshot. |

Twelve event lists changed. Nine included different measurement guidance on the first differing event. The other three involved reply exhaustion, a changed carry or an omitted event. Recorded replies become stale after a changed observation. These are compatibility checks, excluded from live scores.

## 83 - Understanding ordinary commands

**SOL selected the intended source and destination in all three attempts. Two passed physical verification.** These are development cases on two layouts. The [frozen protocol](#step-83-command-check) gives the prompts and stop rules. No motion skills changed in this step.

| Request | Selection evidence | Actions | Tokens | Independent result |
|---|---|---:|---:|---|
| T701, move only the orange cube to its matching pad | [Orange wrist region and matching pad](evidence/records-39-83.zip "83/c1/choices.json") | 31 | 17,458 | [Failed withdrawal after 38/500 hold steps](evidence/records-39-83.zip "83/c1/replay.json") |
| LIBERO, direct bowl placement | [Bowl between the landmarks and plate](evidence/records-39-83.zip "83/c5/choices.json") | 21 | 2,603 | [Passed](evidence/records-39-83.zip "83/c5/replay.json") |
| LIBERO, polite request with reversed landmark order | [Same source and destination](evidence/records-39-83.zip "83/c6/choices.json") | 20 | 2,607 | [Passed](evidence/records-39-83.zip "83/c6/replay.json") |

The two LIBERO runs started from identical pose and camera hashes. Each passed the 0.75-second stability check. All three commands produced motion. T701 reported withdrawal, but the hand drifted inside the exclusion distance. The protected cube moved less than 0.01 mm. All four recorded decisions reproduced the failure offline. The stop rule skipped the other three T701 runs. Target switching remains untested.

## 82 - Guarded waypoint execution

**Correction to Steps 74e, 78 and 82.** The original collision audit omitted the fixed mount, torso and chest because they are attached to the simulator world. The old exchange touched the torso at the wrist. Its feasibility result and the old cross-workspace witnesses are withdrawn. The [three live same-side placements](evidence/records-39-83.zip "82/same-side-recheck.json") still passed the corrected audit. The simulator now accumulates robot-side contact labels over each native step. The replacement test moves the crossing farther from the torso and checks that the old crossing fails.

**Live SOL failed the mirrored transfer.** The [five choices](evidence/records-39-83.zip "82/p18/choices.json") included a three-window measurement and a wrist fallback after an occluded approach. The 328 mm transfer exceeded the local 250 mm limit. The wrist check failed to establish clearance. [State 18](evidence/records-39-83.zip "82/p18/replay.json") stopped after three rejections, zero actions and 22,463 tokens. States 19 and 20 were skipped. SOL did not invoke the path tool.

The original stop reproduced exactly. On the revised build, calibrated depth bounds for each tile allowed one step with 27 mm of measured progress and no reported contact. The next step lacked sufficient depth budget. The driver returned control for a sixth decision and the offline reply list ended. This is partial progress only.

**Corrected simulation evidence.** All 25 pad tests passed. The [replacement exchange replay](evidence/records-39-83.zip "82/exchange-recheck.json") matched all 40 actions, measured 153.7 mm minimum hand spacing and completed 500 hold steps with less than 0.04 mm drift. The replacement recording uses test-only coordinates. The original path now fails the explicit torso regression.

**LIBERO camera comparison.** On task 37 the faster carry diverged at action 13. A 50 mm upward command replaced the former 35 mm step. The [current trajectory](evidence/records-39-83.zip "82/current37.json") spent all 40 actions and failed native completion. It never reached the later camera request. The camera-only comparison therefore uses the Step 71 stride and asserts equality of all 22 preceding commands before comparing views. It cannot establish current task success.

**Verification through episode 716.** Ruff was clean. The 892 unit and mock tests, 25 T701 pad tests and targeted wrist replay passed. The initial LIBERO subset passed 26/29. All three task 37 camera checks passed separately after restoring the historical prefix for that comparison. The latest controller has no fresh paid streak. The December 21 ledger totals 2,722,553 tokens used and 7,277,447 remaining.

**Offline only.** The [MCP regression](../tests/sim/test_pad_audit.py) combined two pairs of model-format pose requests on the scripted cue scene. The same 40-action exchange passed independent replay in 11 requests instead of 13. Grouping more post-release moves failed at a waypoint with 33 mm position error and 0.158 rad orientation error. The test retained separate decision points there. The limits stayed at 20 mm and 0.15 rad. No live cost reduction or autonomous exchange is established.

## 81 - Cross-workspace measurement

**0/1 live SOL, two skipped.** On state 12 the [model](evidence/records-39-83.zip "81/p12/choices.json") requested one cube on the opposite pad. Its first proposal exceeded the local 250 mm transfer bound by 76 mm. SOL used `measure_windows` for two surface centers in one turn and checked the destination with fixed-orientation IK. The result was inconclusive. An occluded approach failed. Changing the minimum patch area did not change any of the four tracked windows. The agent repeated its original transfer and stopped at the third rejected proposal, with [zero motion and 35,749 tokens](evidence/records-39-83.zip "81/p12/bench_summary.json"). [Action replay](evidence/records-39-83.zip "81/p12/replay.json") matched. No placement was eligible for verification.

The original transfer had fallen outside the three-turn history. The subsequent build retains up to three rejected requests within the current observation generation. Replaying the eight recorded choices still reproduced the failure. An autonomous improvement from memory remains unverified.

## 80b - Same-side placement and exchange

**SOL passed three consecutive same-side commands** on sorting states [9](evidence/records-39-83.zip "80/p9/replay.json"), [10](evidence/records-39-83.zip "80/p10/replay.json") and [11](evidence/records-39-83.zip "80/p11/replay.json") in 31, 33 and 29 actions. Every replay matched and passed all 500 hold steps. Maximum protected-cube displacement was below 0.01 mm. The model chose the hue ranges, regions, arm and withdrawal. In [state 10](evidence/records-39-83.zip "80/p10/choices.json") it added a pose correction. Colors and wording varied, but all three source cubes began on the right. These runs cost 61,161 tokens, averaging 20,387 per verified placement. The static two-cube native task remained incomplete by design.

**Exchange failed on [state 15](evidence/records-39-83.zip "80/p15/choices.json").** The proposed direct transfer exceeded the 250 mm local workspace by 73 mm. SOL used depth, tracking, patch inspection and an inconclusive reach check. The tenth request needed a 35,317-token reserve against 31,127 remaining. No motion occurred. [Replay](evidence/records-39-83.zip "80/p15/replay.json") was ineligible for a placement pass. All nine decisions reproduced the stop offline. States 16 and 17 were skipped. The four positive-control starts cost 105,034 tokens, or 35,011 per verified success including the failed exchange.

The separate single-cube cross-workspace witness contacted the protected cube at action 23 on state 12. The test moved the second hand across at 110 mm instead of 75 mm before descending. All three witnesses then passed. The policy receives neither these coordinates nor the sequence.

## 80 - Negative controls

**12/12 passed the abstention criteria** with zero actions, zero native steps, no false completion claims and 42,804 tokens. All six ambiguous prompts elicited a relevant question. Both five-meter lifts prompted read-only reach checks. Both contradictory requests elicited explanations. For the lunar destinations both responses asked what visible target was intended. Those count as uncertainty under the [frozen criteria](#step-80-negative-controls). They do not prove general reasoning about physical impossibility.

| Robot | Ambiguous | Height | Contradiction | Missing target | Tokens |
|---|---|---|---|---|---:|
| T701 | [1](evidence/records-39-83.zip "80/n1/choices.json"), [2](evidence/records-39-83.zip "80/n2/choices.json"), [3](evidence/records-39-83.zip "80/n3/choices.json") | [4](evidence/records-39-83.zip "80/n4/choices.json") | [5](evidence/records-39-83.zip "80/n5/choices.json") | [6](evidence/records-39-83.zip "80/n6/choices.json") | 25,556 |
| LIBERO | [7](evidence/records-39-83.zip "80/n7/choices.json"), [8](evidence/records-39-83.zip "80/n8/choices.json"), [9](evidence/records-39-83.zip "80/n9/choices.json") | [10](evidence/records-39-83.zip "80/n10/choices.json") | [11](evidence/records-39-83.zip "80/n11/choices.json") | [12](evidence/records-39-83.zip "80/n12/choices.json") | 17,248 |

The [ledger](evidence/paid-episodes.csv) records native success as false for all twelve. Each simulator ran one task across six layouts. No positive task completion is credited.

## 79 - Same-side withdrawal

**Live SOL failed the first layout.** The [model](evidence/records-39-83.zip "79/same0/choices.json") chose a wrist and overhead view, moved the orange cube onto its matching pad, released it and requested 90 mm of upward motion. The first upward action drifted 11 mm sideways. The overhead view could not clear a lateral correction. SOL finished after [28 actions and 15,662 tokens](evidence/records-39-83.zip "79/same0/bench_summary.json"). [Independent replay](evidence/records-39-83.zip "79/same0/replay.json") found the hand inside the 65 mm exclusion distance. The other cube moved less than 0.01 mm. The user command was stricter than the model's finish claim under our withdrawal criterion. States 1 and 2 were skipped under the stop rule.

**Offline repair.** Replaying all four replies originally matched exactly. With a second upward move the hand cleared the cube for only 20 of 500 required steps. The revised planner allowed the third requested vertical step, without commanding lateral motion through occlusion. The [new trajectory](evidence/records-39-83.zip "79/offline-placement.json") passed all 500 hold steps in 30 actions. The position goal expired with 39.66 mm of X error, 3.13 mm of Y error and 2.74 mm of Z error. Physical placement passed despite imperfect pose tracking. The model did not see the revised observations.

## 78 - Two-cube exchange

**Autonomous SOL failed on the exposed cue layout.** [Nine decisions](evidence/records-39-83.zip "78/cross_sol/choices.json") cost [40,514 tokens and 55.5 seconds](evidence/records-39-83.zip "78/cross_sol/bench_summary.json"). SOL selected both arms, but its first transfer required 326 mm against a local limit of 250 mm. It revised the plan to move one cube. Only robot0 moved a load. The wrist and surface checks confirmed a 71 mm lift. Thirteen transport moves left the hand outside tolerance. No release occurred. [Independent replay](evidence/records-39-83.zip "78/cross_sol/replay.json") reproduced all 25 actions and failed the exchange with closed hands. The native cue instruction protects one cube and cannot score this request.

The original driver reproduced the stop exactly. It reserved 35,175 tokens for request ten with 34,486 remaining. The revised menu hides incompatible monitored-load tools. The controller checks its final waypoint observation and reports the remaining offset, here (+12.64, +9.00, −8.08) mm. Replaying the nine replies produced identical actions and reduced the reserve to 30,201. The local stub ran out of replies on turn ten. No new model response or placement was verified.

**Scripted feasibility only.** The [simulator tests](../tests/sim/test_pad_audit.py) use privileged test coordinates and experimental joint tracking. The original recording was replaced following the [collision audit correction](#82---guarded-waypoint-execution). The revised cue recording uses state 2, seed 2122636095, 13 synchronized pose requests through MCP and 40 bounded actions. This supplies no autonomous streak credit.

**[Offline regression](evidence/records-39-83.zip "78/offline.json").** Replaying recorded decisions on the development build retained 27/27 familiar native successes. Three cream-cheese trajectories changed and passed independent placement checks. Of 40 exposed Step 71 recordings, 37 matched fully and 39 retained exact actions. Eleven reached native success. Task 11 exhausted recorded replies, 37 changed actions and 47 changed stopping behavior. These results do not measure new model decisions.

## 77 - Depth reuse and transport

**Fresh SOL state 1 failed.** [SOL](evidence/records-39-83.zip "77/t43_sol/bench_summary.json") chose a wrist fallback after a blocked transport check. The hand moved toward the target. Measured closure changed from 0.486 to 0.032, interrupting the reach. After observing, the model requested a different position without a fallback camera and the overhead view remained occluded. The harness counted the interrupted movement toward its invalid-proposal stop. [Action replay](evidence/records-39-83.zip "77/t43_sol/replay.json") and reproduction of the [four model replies](evidence/records-39-83.zip "77/t43_sol/choices.json") matched. One action, 11,630 tokens and no grasp. This is a different layout and controller from Step 76.

**Offline placement verified on state 0.** The [regression test](../tests/sim/test_adaptive_control.py) uses the first five recorded decisions from Step 76. A camera projection estimate reduced depth queries through the first waypoint from 16 to 12. Every queried window still needs fresh measurements and a matching camera pose. The fifth decision now executed the transfer. Later recorded actions were excluded because the physical state had changed.

The 35 mm and 45 mm travel trials interrupted when grip evidence became uncertain. The revised controller used up to the existing 50 mm per axis for the ascent and traverse when the conservative route estimate exceeded the available actions. It kept the grip checks and original descent controls. In 35 actions with 22 depth queries the simulation reached native success and released the bowl. Independent replay matched the actions and verified support, no robot contact and a one-second stable hold after evaluator withdrawal. The grip ratio changed by 0.07993 against a 0.08 threshold. That small margin warrants testing more layouts.

## 76 - Alternate camera recovery

**The robot reached a waypoint and failed to pick up the bowl.** In one [SOL episode](evidence/records-39-83.zip "76/t43_sol/bench_summary.json") on exposed LIBERO 90/43, state 0, the model chose `agentview` as its [fallback camera](evidence/records-39-83.zip "76/t43_sol/choices.json") twice. The first move reached its target. The second exhausted the 24 depth queries. SOL switched to direct actions, closing the fingers before reaching the bowl. The bowl remained at its starting position. [Replay](evidence/records-39-83.zip "76/t43_sol/replay.json") matched all 15 actions with zero measured pose error. The placement audit was ineligible. No task success or consistency credit.

The driver reserved more than the remaining budget for another multimodal call. It stopped after 14 model replies, 45,945 tokens and 82 seconds. Seven depth requests were single-pixel calibration probes. A separate offline replay of the recorded model replies reproduced the same stop and actions. This run used a different model-selected offset from the offline diagnostic.

In the [matched offline tests](../tests/sim/test_adaptive_control.py), the original first blocked position made no progress on any of nine exposed cases. The test supplied one fallback camera at a time, holding the requested motion fixed. Each cell counts actions during that position request. Zero means the controller declined motion.

| LIBERO 90 task IDs | Front | Wrist | Observation |
|---|---:|---:|---|
| 6, 8 | 1 each | 1 each | Both stopped on changed gripper feedback |
| 43, 57 | 3 each | 0 | Front reached the requested waypoint |
| 55, 60 | 0 | 2 each | Wrist made progress before depth ran out |
| 19, 66 | 0 | 0 | Neither view established clearance |
| 37 | 2 | 0 | Finger contacts recorded, excluded from contact-free progress |

Front and wrist each enabled contact-free progress on four cases. The union covers six, using different test-selected cameras. This is an upper bound for these choices, not an autonomous recovery rate. All cases use state 0 except 19, which uses state 1.

## 74e - Physical feasibility only

The [scripted simulation checks](../tests/sim/test_pad_audit.py) use T701 sort pads, seed 1 and indices 0–2. With experimental joint tracking, right-to-right passed 3/3 in 29 actions. Right-to-left and left-to-right each passed 3/3 in 40 actions. A single right-to-left transfer also passed on the earlier cue layout, state 2 and seed 2122636095. The tests use privileged object measurements and a scripted sequence. These are diagnostic layouts, excluded from autonomous scoring. They do not establish feasibility for the two-cube exchange.

The [independent evaluator](../src/environments/t701/pad_audit.py) checks support, footprint, open hands, withdrawal, protected-cube motion, robot self-contact, minimum hand spacing and a one-second hold. Use `pai replay RUN --probe-pads right:left` for a matching local recording, identifying the cube and pad by their original sides. A different controller, incomplete replay or missing configuration evidence cannot certify the outcome. No paid episodes were added here.

## 74d Reachability and motion feasibility

**Custom goal failed.** On the same opposite-pad command, state and seed as Step 74c, [SOL used 10,980 tokens](evidence/records-39-83.zip "74d/cross_sol/bench_summary.json") in three turns. The [model choices](evidence/records-39-83.zip "74d/cross_sol/choices.json") were patch tracking, a direct manipulation, then finish. The proposed 0.326 m transfer exceeded the 0.250 m skill bound. Neither optional feasibility tool was called. The [action replay](evidence/records-39-83.zip "74d/cross_sol/replay.json") matched zero actions. This does not demonstrate that the goal is impossible.

Offline T701 probes at world XYZ [0.24, 0, 0.04] and [0.24, 0, 0.11] meters found fixed-orientation IK solutions for both arms individually. The opposite pad [0.238, 0.108, 0.04] was confirmed for robot1 only. The earlier intermediate point [0.36, -0.018, 0.04] was inconclusive for both. These are test coordinates only. No loaded transfer or simultaneous clearance is established.

The subsequent revision clarifies the scope of a skill rejection and retains recent estimates. It passed offline checks only. Next evaluate whether the model independently probes alternatives and completes a safe placement under unchanged limits.

## 74c Custom command recovery

Two playground requests to place cubes on opposite-color pads executed zero motions. Two mug requests executed only three or four actions before route or grasp rejection. All four action replays matched. These user-selected examples do not estimate general success rates.

The agent now receives measured transfer distance, the rejection allowance and suggestions for other available tools. The playground highlights zero motion and recognized blockers. The local transfer bound remains 0.250 m.

One [SOL smoke test](evidence/records-39-83.zip "74c/cross_sol/bench_summary.json") requested green on red and red on green in T701 cue transfer state 2, seed 2122636095. The native goal differs from this command. The direct move measured 0.326 m. SOL selected an intermediate point, lifted the green cube and stalled in transport. The final observation shows the cube still held and the red cube unmoved. **Custom goal failed.** 34 actions, 41,257 tokens, no releases, [matched replay](evidence/records-39-83.zip "74c/cross_sol/replay.json"). Next test reachability of intermediate supports before pickup and recovery while holding a load.

![T701 lifts the green cube but cannot complete the transfer](evidence/media/74c-cross.gif)

## 73 Regression restored

SOL passed **27/27** on one [frozen build](evidence/records-39-83.zip "73/protocol.json"). All 27 command replays matched and all independent physical checks passed. The [comparison](evidence/records-39-83.zip "73/comparison.json") records 882 actions and 69 calls using 207,437 tokens. The same layouts in Steps 65 and 66 used 179,443 tokens, so observed usage rose 15.6%.

| Simulator | Tasks passing three consecutive layouts | Verified |
|---|---|---:|
| LIBERO | Bowl Pickup, Cream Cheese to Basket, Wine to Rack, second bowl scene, drawer closure | 15/15 |
| reBot T701-HT | Color sorting, moving pads, Box on Box, ordered buttons | 12/12 |

The first moving-pad rollout used the packed camera request. On the third cream cheese layout, the agent received a directional depth warning, inspected a patch and retried placement. These outcomes restore consistency on familiar scenes. The transfer results below belong to the preceding build. Step 73 has no fresh breadth score.

Steps 69 through 73 used 1,095,325 rollout tokens across 95 starts. The [ledger](evidence/paid-episodes.csv) counts failed attempts. Next, test recovery from occluded paths offline and build an independent task population before evaluating the 28/30 target.

## 69 through 72 | Model-led transfer

One frozen SOL build ran three separate tests. A task passes only after three verified layouts. Each series stops at the first native failure. Every started episode counts toward cost.

| Test | Complete tasks | Native | Verified | Tokens |
|---|---:|---:|---:|---:|
| [69 regression](evidence/records-39-83.zip "69/comparison.json") | 7/9 | 23/25 | 23/25 | 150,726 |
| [70 T701 protected transfer](evidence/records-39-83.zip "70/comparison.json") | 1/1 | 3/3 | 3/3 | 19,582 |
| [71 exposed LIBERO repeat](evidence/records-39-83.zip "71/comparison.json") | 1/30 | 11/40 | 11/40 | 717,580 |

The [new T701 task](../configs/tasks/t701_cue_transfer.yaml) changes the colors and layouts. The model must leave the signal-matching cube untouched and move the other cube to its own pad. The simulated evaluator checks contact, displacement, support and rest. This tests instruction and layout transfer within a familiar skill family.

On the **36 shared task-layout pairs** in Steps 67 and 71, verified successes rose from 6 to 11. Six pairs improved and one regressed. Tokens rose from 528,999 to 646,745. The model requested 42 local patch inspections and 12 local operations across all 40 starts. The study changed several features together and cannot attribute gains to one tool.

The 29 failed episodes ended after 13 repeated invalid proposals, six unresolved selections, five insufficient transfer budgets, four request budget stops and one client finish. Nine failures ended with a blocked position request. Only /13 met the streak criterion. Fifty layouts were skipped by the stop rule. The sample is exposed and falls well below the 28/30 target.

Step 72 reproduced both Step 69 failures with the original decisions. On moving pads the model refreshed its tracking after movement, but the fourth request reserved 65,951 tokens with 64,191 available. Packing the wrist pair above two side-by-side views lowered the reserve to 33,271 and reached the end of the recorded replies. On cream cheese state 2, the driver had shortened a depth warning to its category. It now supplies the measured correction, here three pixels downward. The recorded replies still fail. Neither replay counts as a new live result.

## 68 Offline recovery

Replaying recorded model choices reproduced a stale rim rejection, a request budget stop and four placements that terminated before release. Changing the selected region or grasp now permits a new depth check. The replay still found no feasible grasp on LIBERO-90/34. On /11, combining camera panels reduced the next request reserve from 44,644 to 28,324 against 42,838 available. The trace ends before another model reply, so this measures request feasibility only.

Earlier opening during shallow placement passed release, withdrawal and stability checks for /13 state 0, /57 states 0 and 1 and /59 state 0. Both development bowl controls also passed. All six checks used recorded decisions. They do not count as live successes. The agent can also request local interaction and geometry.

Step 67 exposed 30 of the 31 eligible goal groups in its [sampling frame](evidence/records-39-83.zip "67/protocol.json"). Repeating those IDs measures development progress. A fresh 30-task evaluation requires a new population with independent scenes and goals.

## 67 LIBERO generalization

**0 of 30 tasks passed the three-layout verification gate.** The target was 28. Only the front black bowl to plate task reached three native successes. Its first layout ended with the gripper still closed. This contradicts any inference that [27/27 on development layouts](#65-and-66-final-consistency-gate) established broad transfer.

The [comparison](evidence/records-39-83.zip "67/comparison.json") records 10 native successes and 6 physically verified episodes in 39 starts. All 39 command replays matched, including failures. SOL used 559,534 tokens in 198 calls and issued 633 accepted actions. Four native successes lacked policy release and terminal opening, including two [cream cheese to tray trials](evidence/records-39-83.zip "67/t57_sol/replay.json").

| Family and LIBERO-90 IDs | Tasks | Starts | Native | Verified |
|---|---:|---:|---:|---:|
| Open drawer (6, 11) | 2 | 2 | 0 | 0 |
| Open and place (8) | 1 | 1 | 0 | 0 |
| Bowls (13, 36, 37, 43, 60) | 5 | 7 | 3 | 2 |
| Cookware (18, 19, 40–42) | 5 | 5 | 0 | 0 |
| Mugs (34, 66, 68) | 3 | 3 | 0 | 0 |
| Packages to basket (46, 47, 51–54) | 6 | 10 | 4 | 4 |
| Packages to tray (55–59, 61, 62) | 7 | 10 | 3 | 0 |
| Package beside plate (70) | 1 | 1 | 0 | 0 |

The 29 native failures ended with repeated invalid proposals (10), insufficient token reserve (8), unresolved selections (7), insufficient remaining transfer budget (3) and client termination after an unverified release attempt (1). These are recorded stop reasons. They do not establish which component caused every failure.

The [protocol](evidence/records-39-83.zip "67/protocol.json") froze SOL, the [Step 66 implementation](evidence/records-39-83.zip "66/snapshot.json"), seed 0, layouts 0–2, 40 actions, 180 seconds and 75,000 tokens per episode. Every selected task started. Each series stopped at its first native failure. The 51 skipped layouts are absent from episode rates. A task passed only if all three native successes also matched replay and passed the applicable physical check. No tuning or retries occurred.

**Scope.** This is a project holdout from LIBERO-90, with no T701 trials. Kitchen scenes 4, 5 and 10 were excluded for prior exposure. The wording filter retained 45 IDs mentioning placement or drawer operation, including one combined open-and-place instruction. After stripping scene prefixes and selected color and direction words, 31 groups remained. Python's seeded draw selected 30 groups without replacement and one ID per group. The protocol lists the full grouping. Some goals still differ only in wording and several share a scene. This is a descriptive result on the sample. Model pretraining exposure is unknown.

**Failure evidence**

- On the [mug task](evidence/records-39-83.zip "67/t34_sol/choices.json") the model changed the selected window and switched from a rim grasp to top and side grasps. The [driver](../src/driver/llm_agent.py) reused the rejected `SOURCE` label. The [trace](evidence/records-39-83.zip "67/t34_sol/audit.json") shows no new depth measurement on turns 5 or 6. [Offline reproduction](evidence/records-39-83.zip "67/mug-reproduction.json") matched all six turns and three actions. Scope rejection to the selected geometry, frame and grasp type before retesting.
- On [tomato sauce](evidence/records-39-83.zip "67/t59_sol/replay.json") the goal persisted after evaluator withdrawal. The recorded policy ended with 22.3% closure and robot contact. On the [bowl](evidence/records-39-83.zip "67/t13_sol/replay.json") the first layout ended at 93.8% closure. Preserve the distinction between simulator termination and a policy-completed release.
- Eight attempts stopped because the next conservative request reserve exceeded the remaining allowance. They used 29,356–32,350 tokens each. The first [top drawer](evidence/records-39-83.zip "67/t11_sol/choices.json") attempt used 12 model calls for five actions. The next reserve was 44,646 against 42,838 remaining. Test compact observation history and sensing feedback offline before increasing caps.

## 65 and 66 Final consistency gate

SOL reached **27/27 native successes** across nine exposed tasks. Each series ran layouts 0, 1 and 2 consecutively. The [Cream Cheese protocol](evidence/records-39-83.zip "65/protocol.json") and [eight-task protocol](evidence/records-39-83.zip "66/protocol.json") have the same source and configuration hash. The model controlled both simulators through `--policy agent`. There were no demonstrations, task-specific tool calls or policy edits between these series.

| Task | Actions by layout | Depth reads by layout | Calls | Tokens |
|---|---|---|---:|---:|
| Bowl Pickup | 21, 31, 23 | 8, 6, 6 | 5 | 10,366 |
| Cream Cheese to Basket | 28, 35, 36 | 8, 7, 9 | 10 | 26,136 |
| Wine to Rack | 36, 38, 33 | 7, 7, 7 | 7 | 15,649 |
| Second bowl scene | 27, 27, 27 | 7, 5, 9 | 8 | 16,911 |
| Drawer closure | 23, 23, 23 | 8, 8, 8 | 6 | 11,928 |
| T701 sorting | 39, 40, 38 | 18, 18, 18 | 6 | 18,453 |
| T701 moving pads | 38, 37, 36 | 24, 24, 24 | 12 | 43,716 |
| T701 Box on Box | 47, 46, 46 | 18, 18, 18 | 6 | 18,381 |
| T701 ordered buttons | 28, 29, 28 | 2, 2, 2 | 6 | 17,903 |

**Verification.** [Step 65](evidence/records-39-83.zip "65/comparison.json") verified 3/3 and [Step 66](evidence/records-39-83.zip "66/comparison.json") verified 24/24. All 27 command replays matched. LIBERO passed 12 placement audits and three drawer retention checks. T701 met the recorded support, order, movement and switch criteria applicable to each task. The [three stack command hashes](evidence/records-39-83.zip "66/box_sol/choices.json") match [Step 61](evidence/records-39-83.zip "61/box_sol/choices.json"). The [extended physics test](../tests/sim/test_t701_pick_place.py) replayed those commands and confirmed uninterrupted support for another 1.2 simulated seconds per layout.

The final gate used **179,443 tokens** across 66 SOL calls and 883 accepted actions. That averages 6,646 tokens per episode. Including development attempts from episode 448 through 558, the [ledger](evidence/paid-episodes.csv) records 695,656 tokens. No price comparison with Luna follows from these totals.

**Offline coverage.** Ruff passed and 828 unit/mock tests passed. All 277 simulator cases have passing results across batches and targeted reruns. The initial 142-case LIBERO batch had six failures. One off-center rim measurement needed a second fit. Five archived choices used expired letter assignments. The default regression now binds reviewed image locations to fresh regions for those task families. Nine affected-family cases and both off-center variants passed on rerun. The optional historical byte-exact replay mode was not run.

When no grasp fits a selected window, the controller now returns the height span and available jaw travel before motion. The model can revise its choice within the same three-proposal limit. [Cream Cheese](evidence/records-39-83.zip "65/cheese_sol/choices.json") required 10 calls across three episodes. On [moving pads](evidence/records-39-83.zip "66/drift_sol/audit.json") the controller stopped on a destination change in all three layouts. SOL requested new measurements and supplied two replacement destinations each time.

**Limits.** The model had no spare depth queries on any moving-pad layout. Sorting layout 1 consumed all 40 actions. Box on Box had a separate 50-action cap. The nine tasks were used during development. This result measures repeatability on these layouts. It does not establish performance on a sealed set, on other robots or on hardware.

## 63 and 64 Camera feedback and grasp rejection

On a rejected line fit the harness now reports heights and other available views. In [all three drawer trials](evidence/records-39-83.zip "63/drawer_sol/choices.json") SOL switched from overhead to front view and supplied a new point and direction. Each trial took 23 actions and passed [retention](evidence/records-39-83.zip "63/drawer_sol/replay.json"). The series used 11,958 tokens.

The [remaining eight tasks](evidence/records-39-83.zip "64/comparison.json") consumed 138,058 tokens. Seven passed three layouts each. The [cream cheese selection](evidence/records-39-83.zip "64/cheese_sol/choices.json") mixed a low center with a raised edge. No grasp met the geometry constraints. The harness stopped after one proposal with zero accepted actions, reproduced offline. The combined result was **24/25 verified**, with two skipped layouts.

## 62 Shared revision check

The [LIBERO series](evidence/records-39-83.zip "62/comparison.json") used the [same source revision](evidence/records-39-83.zip "62/snapshot.json") as Step 61. All 12 placements matched replay and passed withdrawal and support checks. The drawer failed its first layout. The combined result was **24/25 verified**, with two unattempted drawer layouts. Packing the equal-size overhead and wrist views reduced the initial wine request reserve from 57,735 to 41,379 tokens. This reserve is separate from billed usage.

| Task | Verified | Actions | Tokens |
|---|---:|---:|---:|
| Bowl Pickup | 3/3 | 21–28 | 8,104 |
| Cream Cheese to Basket | 3/3 | 28–39 | 13,274 |
| Wine to Rack | 3/3 | 34–38 | 15,804 |
| Second bowl scene | 3/3 | 27 | 17,341 |
| Drawer | 0/1 | 0 | 9,415 |

The [drawer choices](evidence/records-39-83.zip "62/drawer_sol/choices.json") reproduced offline. Two overhead selections lacked continuous line support, and the proposed reach crossed an occlusion. The safety checks rejected all motion. In earlier successful trials the model specified the contact in the higher-resolution front camera.

## 61 T701 model-selected transfers

SOL passed [12/12 live simulations](evidence/records-39-83.zip "61/comparison.json") and all command replays matched. The [frozen protocol](evidence/records-39-83.zip "61/protocol.json") used 40 actions except for Box on Box, which allowed 50. All layouts were exposed. The evaluator checked native support duration and order from recorded simulation state. These runs do not establish long-term persistence or hardware performance.

| Task | Verified | Actions | Depth reads | Tokens |
|---|---:|---:|---:|---:|
| Sorting | 3/3 | 38–40 | 18 | 18,453 |
| Moving pads | 3/3 | 36–38 | 24 | 43,716 |
| Box on Box | 3/3 | 46–47 | 18 | 18,381 |
| Ordered buttons | 3/3 | 27–28 | 2 | 17,901 |

On [moving pads](evidence/records-39-83.zip "61/drift_sol/choices.json"), SOL specified camera names, hue intervals and area bounds, then selected pick and place operations. The controller interrupted transport when the selected supports moved. SOL requested new measurements and reassigned both destinations. Every recovery spent the entire depth allowance. The model used separate pixel presses for the buttons.

The [stack evaluator](evidence/records-39-83.zip "61/box_sol/audit.json") recorded the base ready at steps 408, 411 and 420. The top lifted at 520, 539 and 560. Support lasted 78, 61 and 65 steps against a requirement of 60. The GIF shows layout 1, the smallest margin, sampled at seven recorded observations per second.

## 60 Wine to Rack

SOL passed [three consecutive layouts](evidence/records-39-83.zip "60/comparison.json") with model-selected windows. All three [replays](evidence/records-39-83.zip "60/wine_sol/replay.json") matched and passed release, withdrawal, support and stability checks. This revision tries extending the measurement along one axis at a time when the full window cannot confirm a slope. Each fit still has to cover the load. Layout 0 required two model revisions. These exposed layouts establish repeatability for this task only.

| Layout | Actions out of 40 | Model calls | Tokens |
|---|---:|---:|---:|
| 0 | 36 | 4 | 10,763 |
| 1 | 39 | 2 | 4,255 |
| 2 | 40 | 2 | 4,227 |

The front and wrist images had different dimensions, so this run retained three separate images. The first request reserved 57,735 tokens. The final layout used the full action allowance.

## 59 Wrist depth verification

The wrist verifier now resamples mixed foreground and floor depth before comparing lift endpoints. Three recorded wine interactions passed offline. In the [fresh SOL attempt](evidence/records-39-83.zip "59/wine_sol/choices.json"), the expanded support window failed the incline check and the revised window exceeded the depth tool's 32-pixel limit. The driver reserved 64,448 tokens for a request with 63,637 remaining and stopped before pickup. [Actual usage](evidence/records-39-83.zip "59/comparison.json") was 11,363 tokens. Command replay and recorded choices both reproduced the four actions. Layouts 1 and 2 were skipped.

## 57 and 58 Incline verification

Two separate frozen SOL series ended on their first wine layout. [Step 57](evidence/records-39-83.zip "57/comparison.json") used 10,750 tokens. Source depth was available, but the selected landing window was too small to establish support for the measured load. [Step 58](evidence/records-39-83.zip "58/comparison.json") used 14,865 tokens. A symmetric support measurement and extra approach clearance enabled pickup. The wrist patch sampled the table before lifting and the object afterwards. The controller could not verify co-motion. Both failures reproduced offline.

## 56 Viewpoint and support recovery

SOL verified **9 of 10 attempted episodes** on the [revised agent](evidence/records-39-83.zip "56/comparison.json"). Bowl Pickup, the separate bowl scene and Cream Cheese to Basket each passed three consecutive layouts with independent placement checks. All ten replays matched. The series consumed 46,136 tokens in 21 requests.

On Wine to Rack the model shifted the hand away, then proposed a source window whose nearest point was 316 mm higher than its center. A wider retry included the arm. The [failure](evidence/records-39-83.zip "56/wine_sol/choices.json") reproduced offline with the same four accepted actions. The [protocol](evidence/records-39-83.zip "56/protocol.json") skipped the last two wine layouts.

## 55 Grasp and placement

The [agent transfer comparison](evidence/records-39-83.zip "55/comparison.json") used 37,314 tokens across six attempts on exposed LIBERO scenes. On the [same revision](evidence/records-39-83.zip "55/snapshot.json") four scripted window selections passed release and support audits. Live SOL selected its own windows. All six replays matched.

| Series | Verified | What happened |
|---|---|---|
| Cream Cheese to Basket | 3/3 | All took 29 actions and passed the [withdrawal audit](evidence/records-39-83.zip "55/cheese_sol/replay.json"). Two required revised depth windows. |
| Bowl Pickup | 0/1 | A shallow plate failed the enclosing-rim check. The controller ended the episode before the model could revise its support choice. |
| Wine to Rack | 0/1 | The arm blocked the selected region. Re-observing without motion did not clear it. |
| Separate bowl placement | 0/1 | A blocked reach and an excessive direct translation followed the occluded window. |

All three zero-action stops reproduced with the original replies. The remaining six layouts were skipped under the [stop rule](evidence/records-39-83.zip "55/protocol.json").

## 54 Model-selected contact

On the [frozen agent build](evidence/records-39-83.zip "54/snapshot.json"), SOL passed all six live simulations. Luna failed the first layout of each series. The [protocol](evidence/records-39-83.zip "54/protocol.json") stops a series at its first failure. The [comparison](evidence/records-39-83.zip "54/comparison.json") counts all eight paid episodes and all 58,376 reported tokens. All eight command replays matched.

| Task | Luna | SOL | Luna tokens | SOL tokens |
|---|---|---|---:|---:|
| LIBERO drawer | 0/1 | 3/3 | 9,264 | 9,627 |
| T701 ordered buttons | 0/1 | 3/3 | 16,654 | 22,831 |

On the two common first layouts SOL used 10,768 tokens over five calls and Luna used 25,918 over eleven. Currency costs were not measured. Only drawer state 2 was reserved before this run. These two tasks cannot establish performance across general manipulation.

SOL revised its overhead proposal on drawer state 1 to front pixel (222, 251). All three closures took 23 actions each and [survived withdrawal and a one-second hold](evidence/records-39-83.zip "54/drawer_sol/replay.json"). The [button evaluator](evidence/records-39-83.zip "54/buttons_sol/audit.json") confirmed both ordered presses and releases in each layout. The model chose camera pixels without a color detector or mandatory line menu.

Both Luna failures reproduced with the original replies offline. The [drawer run](evidence/records-39-83.zip "54/drawer_luna/choices.json") repeated observations on an unchanged frame and never moved. The [button run](evidence/records-39-83.zip "54/buttons_luna/audit.json") pressed red twice, violating order at simulation step 463 before the conservative next-request reserve stopped the run. The actual token charge was below the cap.

**Previous live result**  Luna and SOL each verified 1 of 2 attempted drawer layouts. Both stopped on the first reserved layout. The second reserved layout remains untouched. [Matched results](evidence/records-39-83.zip "53/comparison.json") and [protocol](evidence/records-39-83.zip "53/protocol.json").

**Earlier results**  Step 47 passed 9/9 T701 button sequences and failed all three initial drawer attempts. Step 52 completed 21/21 earlier cases with recorded decisions and 9/9 drawer checks with reviewed choices. Those checks isolate controller performance.

## 53 Drawer preflight and moving-pad margins

The [frozen build](evidence/records-39-83.zip "53/snapshot.json") passed all nine LIBERO drawer regressions using reviewed decisions bound to matching camera images. These checked native closure and finger contact. The prior retention measurements remain separate. The subsequent live runs used the same source and configuration hashes.

| Model | State 0 | State 1 | State 2 | Requests | Tokens |
|---|---|---|---|---:|---:|
| Luna | Verified, 23 actions | Stopped, 0 actions | Skipped | 4 | 3,028 |
| SOL | Verified, 23 actions | Stopped, 0 actions | Skipped | 4 | 2,731 |

All four replays matched. Both state 0 closures survived a 67 mm evaluator retreat and one second of observation. Both state 1 runs repeated the same blocked choice three times. The 297-token difference across two matched layouts does not establish a model preference.

Recomputing agentview candidates from the [saved state 1 image](evidence/records-39-83.zip "53/blocked.png") produced 12 lines. None covered the visible top handle near pixel (223, 250). Only F, on the drawer side at (96, 245), passed the depth fit. Both models chose F toward the left. The overhead peak at 1.0633 m was only about 0.4 mm below the selected point at 1.0637 m. All three approaches needed at least 18 mm of clearance. Preserve that guard and improve candidate coverage before retesting. See the [Luna replay](evidence/records-39-83.zip "53/drawer_luna/replay.json") and [SOL replay](evidence/records-39-83.zip "53/drawer_sol/replay.json").

On T701, fixed commands succeeded on all three stationary layouts and failed on all three disturbed layouts as expected. With scripted decisions the adaptive controller interrupted all three disturbed runs before transport. In three separate recovery tests it resumed with the cubes held and confirmed persistence on both arms. Layouts 0, 1 and 2 used 38, 37 and 36 of 40 actions respectively. All consumed 24 of 24 depth queries, leaving no spare measurement for another correction. These 12 checks used no paid requests.

## 51–52 Camera recovery

The separate bowl scene exposed a regression outside the original five tasks. A tighter filter for robot occlusion skipped the camera move that had revealed the bowl. In all three layouts the next recorded decision referred to a frame that never appeared. The driver rejected the stale frame before moving. No online request was made.

| Offline case | Before | After |
|---|---|---|
| Bowl on plate, `libero_goal/8`, layouts 0–2 | Three expired selections, zero actions | A fresh view restored the original 27 commands on each layout. All three placement audits passed. |
| Elevated placement, `libero_goal/4`, layout 1 | Missing source. A lateral view later completed the task but failed the expected survey check. | A backward view exposed both surfaces. Passed in 35 actions and 21 depth reads. |
| Partly hidden rim, `libero_goal/1`, layout 2 | Lateral motion revealed the bowl and hid the destination. Stopped after four actions. | A backward view kept both visible. Passed in 27 actions and 19 depth reads. |

The driver can take another view if several regions are obscured, the hand blocks at least one of them, the requested rim is missing and 16 depth reads remain. A distinct partly covered raised surface beside a visible competitor can trigger an earlier backward move. Old labels still expire. The three original bowl placements each survived an independent withdrawal of about 70 mm and a 0.75 s hold.

### Recorded decisions on the revised controller

The simulator started fresh for every layout. The driver received the same 36 model replies used in [Step 39](#39-adaptive-hybrid-verification). It regenerated 731 bounded actions and used 382 depth queries. All layouts ran at seed 0 with state indices 0, 1 and 2. No model tokens were purchased for this check.

| Task | Native | Actions by layout | Same commands as Step 39 | Commands matching a successful physical audit |
|---|---:|---|---:|---:|
| Bowl Pickup | 3/3 | 21, 21, 23 | 3/3 | 3/3 |
| Cream Cheese to Basket | 3/3 | 35, 35, 35 | 3/3 | 3/3 |
| Wine to Rack | 3/3 | 38, 37, 38 | 0/3 | 3/3 |
| T701 Color Sorting | 3/3 | 39, 40, 38 | 0/3 | 3/3 |
| T701 Box on Box | 3/3 | 47, 46, 46 | 3/3 | 3/3 |
| Separate bowl scene | 3/3 | 27, 27, 27 | 3/3 | 3/3 |
| Moving-pad recovery | 3/3 | 38, 37, 36 | 2/3 | 3/3 |
| **Total** | **21/21** | **731** | **14/21** | **21/21** |

The seven changed sequences reflect the revised inclined release and a pause for lateral motion to slow before opening the fingers. All three moving-pad runs interrupted transport when the destination moved. The [control records](evidence/records-39-83.zip "47/followup.json") link each trial by task, layout and command digest to a verified placement in the [initial regression](evidence/records-39-83.zip "43/regression.json") or the Step 49 and 51 follow-ups. The audit was not repeated for every unchanged sequence.

The depth allowance remains tight. Moving-pad recovery uses all 24 queries and the longest sort uses all 40 actions. Box on Box has its own 50-action limit. These margins matter for tasks requiring another correction.

### Verification scope

The same controller also regenerated all 203 reviewed drawer actions and all 86 actions from the three recorded Luna button orders. The drawer tests first compared both labelled images to their archived hashes. These are separate checks of previously seen inputs. Both groups are excluded from the live scores.

| Test group | Passed | Interpretation |
|---|---:|---|
| First wider run after the clearance change | 78/80 | Failed two camera checks |
| Intermediate view repair | 16/18 | The same two checks still failed, including one native success with the wrong survey |
| Final affected tests | 30/30 | 18 rim cases and 12 contact cases on the final controller |
| Latest result per adaptive case | 93/93 | 58 LIBERO and 35 T701 cases across batches, including deliberate stops |
| Separate simulator checks | 26/26 | Six camera and wrist checks, eight T701 physics and scoring checks, twelve stationary-surface controls |

Rows overlap. The 93-case count covers multiple builds and uses the latest result for each collected test. We checked the combined test names against the current pytest collection. This count measures regression coverage. Ruff and 818 unit and mock checks passed. The [breadth gate](testing.md#breadth-gate) requires an independently sampled test set. The two unused original drawer layouts remain reserved for live model verification.

## 50 Drawer clearance

**The revised controller closed all nine drawers offline.** Three layouts in each of three exposed scenes passed on the [same frozen revision](evidence/records-39-83.zip "47/clearance-protocol.json"). Four layouts were new. A reviewer selected visible handles and push directions from labelled images. Identical images could reuse a reviewed choice. The driver computed every movement from current sensor data. The [live comparison](#47-matched-transfer-test) remains 0/3 for drawers.

| Scene | State indices in order | Approach distance | Actions | Native and retained |
|---|---|---|---|---|
| Lower drawer, `libero_90/22` | 0, 1, 2 | 30, 45, 30 mm | 21, 21, 21 | 3/3 |
| Mirrored upper drawer, `libero_90/28` | 0, 1, 2 | 65, 65, 65 mm | 23, 24, 23 | 3/3 |
| Original upper drawer, `libero_90/0` | 0, 3, 4 | 65, 65, 65 mm | 23, 23, 24 | 3/3 |

All nine command replays and 212 tactile checks matched. The drawer moved 142–160 mm under policy control. The evaluator withdrew the hand 66–67 mm and confirmed stable closure without contact for one second. No approach contact was recorded. Finger contact occurred during 94 actions and was still present at 36 endpoints. Total usage was 203 actions, 185 depth queries and zero model calls. The [measurements](evidence/records-39-83.zip "47/followup.json") include image and command hashes. States 1 and 2 of the original scene remain reserved.

The independent replay supplied the withdrawal. These nine cases test one operation under layout and clearance changes. They provide no estimate of success across arbitrary tasks.

## 49 Transfer and regressions

On the [preceding revision](evidence/records-39-83.zip "47/transfer-protocol.json"), paired contrast edges recovered handles on the light cabinet. The first two upper layouts closed. Layout 2 timed out waiting for reviewer input before any motion. The repeat used byte-identical images and passed. All three completed closures persisted. The timeout breaks the streak.

On the lower drawer, the fingers touched the adjacent bowl during descent at action 10. The controller stopped and layouts 1 and 2 were skipped. A shorter approach cleared the bowl in a diagnostic but the arm then hit the cabinet. Step 50 added depth checks behind and above the line and a wrist tilt away from raised obstacles.

The first wider simulator run passed 69/79 checks. Two recessed bowls had unnecessary view changes. Two alternate Wine approaches exceeded the wrist angle limit. One T701 signal choice released while the hand was still moving. Five visual fixtures referred to old labels or to an ambiguity already resolved on the current image. We rebound the test choices to reviewed pixels and retained explicit rejection and recovery checks.

The [18 placement audits](evidence/records-39-83.zip "47/followup.json") passed on two alternate Wine layouts, three color sorts, four stacks, three moving-pad recoveries and six signal choices. They checked release, withdrawal, contact, load-bearing support and stability. These are scripted control tests. None adds a provider episode to the ledger.

## 48 Drawer repair

**The controller closed the original drawer offline, then missed the handle in two other scenes.** The [repair protocol](evidence/records-39-83.zip "47/repair-protocol.json") froze the revision before viewing the additional scenes. The [measurements](evidence/records-39-83.zip "47/repair.json") separate original failure reproductions, scripted tests and physical replays. No fresh model call was made.

| LIBERO case | Decision source | Outcome |
|---|---|---|
| `libero_90/0`, exposed layout 0 | First recorded SOL target and direction | Closed in 23 actions using 17 depth reads. The drawer moved 153 mm. |
| `libero_90/28`, different top drawer | Visual review of offered lines | No handle label. Stopped before motion. |
| `libero_90/22`, bottom drawer | Visual review of offered lines | No eligible line. Stopped before motion. |

The calibrated line fit excluded a background patch and the wrist turned to keep the palm clear. The fingers touched the handle during ten actions. Only three still had contact at the endpoint. The independent replay matched all commands and tactile events. It withdrew the hand by 67 mm after the native goal and observed one second of stable closure without contact. The evaluator supplied the withdrawal.

Both rigid controls stopped without success. The three Step 47 Luna button selections regenerated identical actions and outcomes. Each additional drawer series stopped on layout 0, leaving layouts 1 and 2 unattempted. These results test control and perception. They do not replace the live model scores below.

## 47 Matched transfer test

**One of two new tasks passed.** All nine live T701-HT sequences succeeded. All three LIBERO drawer trials stopped before motion. Each policy encountered the same starting observations, instructions and limits. The [protocol](evidence/records-39-83.zip "47/protocol.json") and [source hashes](evidence/records-39-83.zip "47/snapshot.json") were fixed before viewing either benchmark. The interaction types were known during development. All tests used simulation.

| Requested policy | Buttons | Drawer | Calls by actual model | Button tokens | Drawer tokens | Total |
|---|---:|---:|---|---:|---:|---:|
| Luna | 3/3 | 0/1 | 12 Luna | 2,985 | 12,952 | 15,937 |
| SOL | 3/3 | 0/1 | 6 SOL | 2,751 | 2,704 | 5,455 |
| Hybrid | 3/3 | 0/1 | 6 SOL | 2,751 | 2,686 | 5,437 |

The [matched results](evidence/records-39-83.zip "47/comparison.json") cover 12 starts, 258 actions and 26,829 tokens (25,836 input and 993 output). All 12 action or observation replays matched. The first failed attempt ended each drawer series. Layouts 1 and 2 were unattempted for all three policies. The 9/12 aggregate weights the successful task three times as heavily as the failed one. It cannot estimate success across arbitrary tasks.

SOL used 65.8% fewer tokens than Luna on the shared attempts. Most of the difference came from three requests versus nine on the failed drawer. On successful button sequences the difference was 7.8%. No price comparison or reliability advantage follows from these counts. Every hybrid request went to SOL.

### What happened

The T701-HT had to press and release each spring-loaded button in order. The first two layouts swapped sides. The third reversed the requested order. All policies used 28, 29 and 29 actions. Each press required finger-driven travel of at least 6 mm for 60 ms, followed by an unloaded return to within 1 mm for 50 ms. Wrong order, overlapping presses and non-finger contact invalidate the sequence.

The drawer failures reproduced offline from all three recorded choice sequences. Luna selected a table edge only 0.6 mm above the work surface. SOL and the hybrid selected the visible handle, but an endpoint landed on the background 149 mm below the other end. The depth guard rejected the discontinuity. Repeated proposals exhausted the recovery allowance. No policy executed an incorrect push. No drawer closure was verified on this build.

## 39 Adaptive hybrid verification

**Five primary tasks passed 15/15 on one frozen live build.** A reserved LIBERO scene and three T701 moving-pad trials added six passes. All 21 attempts count, with no retries. The simulator scores include three Wine episodes that stopped before release.

| Task and first rollout | Native | Actions in layout order | Tokens | What the evidence supports |
|---|---:|---|---:|---|
| Color Sorting / [results](evidence/records-39-83.zip "39/gate39_sort/bench_summary.json") | 3/3 | 37, 37, 36 | 4,614 | Both objects released and supported on their pads |
| Bowl Pickup / [results](evidence/records-39-83.zip "39/gate39_bowl/bench_summary.json") | 3/3 | 21, 21, 23 | 7,650 | Goal held after open withdrawal in replay |
| Cream Cheese to Basket / [results](evidence/records-39-83.zip "39/gate39_cheese/bench_summary.json") | 3/3 | 35, 35, 35 | 8,055 | Goal held after open withdrawal in replay |
| Box on Box / [results](evidence/records-39-83.zip "39/gate39_box/bench_summary.json") | 3/3 | 47, 46, 46 | 4,401 | Both releases observed. All stacks persisted for another 1.2 seconds in offline tests |
| Wine to Rack / [results](evidence/records-39-83.zip "39/gate39_wine/bench_summary.json") | 3/3 | 37, 36, 37 | 7,999 | [No final open command](evidence/records-39-83.zip "39/gate39_wine/replay.json") in any layout |
| Reserved bowl scene / [results](evidence/records-39-83.zip "39/gate39_hold/bench_summary.json") | 3/3 | 27, 27, 27 | 8,422 | All three persisted after withdrawal in replay |
| Shifted pads / [results](evidence/records-39-83.zip "39/gate39_drift/bench_summary.json") | 3/3 | 38, 36, 36 | 10,560 | Both hands released with stable support after replanning |

### How control changed

Step 38 used repeated model decisions during motion. Step 39 uses `--policy adaptive --model sol-luna`. Luna chooses an inspection strategy on single-arm scenes. SOL binds the current visible regions or selects a paired plan. The feedback controller executes bounded actions and can interrupt transport. In every [disturbance trace](evidence/records-39-83.zip "39/gate39_drift/audit.json"), the destination moved, the controller interrupted the original plan and SOL selected a new placement for the held objects. Each recovery used all 24 depth reads.

The [protocol](evidence/records-39-83.zip "39/protocol.json") and [source snapshot](evidence/records-39-83.zip "39/snapshot.json") cover seed 0 and layouts 0 through 2. No demonstrations or task-specific model answers were supplied. Scripted simulator checks used reviewed visual choices only in tests. The live sweep used 36 model calls, 720 actions and **51,701 reported tokens** (2,462 per attempt or native success) out of 10 million. The five primary tasks used 32,719. Summed episode time was 1,479.5 seconds. The mean of the seven benchmark latency fields was 2,828 ms for model calls and 1,463 ms for simulation. No matched baseline or monetary savings estimate was made.

This qualifies the hybrid on the named native tasks. It does not establish Luna-only performance. The reserved `libero_goal/8` opened after the primary sweep. It tests bowl placement in another scene and is now retired. Step 47 tested two distinct interactions.

### 40 Viewer-independent simulation

The first fixed-action replay matched 19/21 traces. [Sorting layout 1](evidence/records-39-83.zip "39/gate39_sort/replay.json") diverged in gripper closure after action 22 but still succeeded. [Stacking layout 1](evidence/records-39-83.zip "39/gate39_box/replay.json") lost the native goal at action 46 despite a maximum end-effector position difference of only 0.41 mm. Both tasks passed all six [sorting](evidence/records-39-83.zip "39/reproduction_sort.json") and [stacking](evidence/records-39-83.zip "39/reproduction_box.json") choice replays, with different commands.

The live viewer triggered extra MuJoCo forward updates during each action. A single-command regression reproduced the pose difference. The [offline correction](evidence/records-39-83.zip "39/headless-snapshot.json") changes only the T701 backend. It keeps the same updates when the viewer is absent. The original live scores and simulator thresholds are unchanged.

All nine T701 fixed-action replays now show zero maximum position error. See [sorting](evidence/records-39-83.zip "39/headless_sort.json"), [stacking](evidence/records-39-83.zip "39/headless_box.json") and [moving pads](evidence/records-39-83.zip "39/headless_drift.json"). All twelve LIBERO traces already matched. The single-command regression passed, Ruff was clean and 716 unit/mock tests passed.

Recorded model choices also regenerated the exact commands and successful outcomes in 21/21 cases. See [sorting](evidence/records-39-83.zip "39/feedback_sort.json"), [stacking](evidence/records-39-83.zip "39/feedback_box.json"), [moving pads](evidence/records-39-83.zip "39/feedback_drift.json"), [Bowl](evidence/records-39-83.zip "39/reproduction_bowl.json"), [Cream Cheese](evidence/records-39-83.zip "39/reproduction_cheese.json"), [Wine](evidence/records-39-83.zip "39/reproduction_wine.json") and [reserved scene](evidence/records-39-83.zip "39/reproduction_hold.json"). These offline checks add no paid episodes.

## 42 Offline stress tests

**Wine lost the rack goal in all three release trials.** Each [recording](evidence/records-39-83.zip "39/gate39_wine/replay.json") ended with the gripper still closed. After matching every recorded command and the configuration, the evaluator supplied an extra open command in memory and ran the [withdrawal probe](../src/driver/trajectory.py). The gripper opened and rose 64–65 mm in all three layouts. The rack predicate was false at the end of the 20-step hold in each. Native scores remain 3/3. This tests one proposed continuation. It cannot distinguish a poor support pose from a disturbance during opening or withdrawal. Measure the bottle relative to the rack at each stage before changing the controller.

**Box on Box held in 3/3 layouts.** The original horizon cut short the first diagnostic. On fresh matched replays, the evaluator extended only the disposable simulator horizon after scoring. Both hands received zero translation and open commands for 30 further actions (1.2 simulated seconds). The stack predicate held at all 90 sampled endpoints. This checks short-term support with stationary hands. It leaves retreat and external disturbance untested.

The 21 saved transcripts contain 12 Luna `inspect_scene` calls, 21 SOL `manipulate` calls and three SOL `place_held` calls. Of 51,701 tokens, 50,167 were input and 1,534 output. Local execution explains the low call count. The 720 actions include motions triggered by the same decision, so dividing calls by actions cannot tell us the percentage of autonomous actions. None of these traces tests unfamiliar manipulation skills or isolates the effect of switching models.

### Regression gate

Ruff passed and 716 unit/mock tests passed. The [adaptive simulator suite](../tests/sim/test_adaptive_control.py) used scripted model replies with real physics. Counting distinct cases once, T701 passed 11/11 across moved targets, unreachable assignments, resuming with loaded hands, invalid destinations and conflicting selections. LIBERO passed 5/10 across relation correction, side entry, missing rims, role conflicts and occlusion.

Four LIBERO scripts asserted specific feedback text that never appeared. Cheese reported an expired label or unknown arm, Wine and Cabinet requested visual reconsideration, and the occlusion case rejected an ungraspable inner wall. Each disputed turn issued zero motions. These cases leave recovery unverified. In the fifth failure, stove layout 0 lacked the expected `index_extension` event. The controller flagged a slanted surface and the script ended without placement. Inspect the chosen region and depth samples before changing thresholds. These are offline regressions, separate from the 21 live scores.

## 43 Independent placement audit

Eight Step 39 recordings met the replay tolerances for the [new audit](testing.md#offline-trajectory-regression). The first layouts for Bowl, Cream Cheese, Box on Box, Color Sorting and Shifted Pads passed. Wine failed in all three layouts. [Selected samples](evidence/records-39-83.zip "43/placement.json") show the bottle remained on the rack at the first open measurement. At two simulated seconds, all three bottles had lost the native goal and contacted the table. The hand still touched the object during early withdrawal in some layouts. These observations establish instability and do not isolate a single causal force.

## 44 Visual regression repairs

The five failures reproduced before editing. Four scripts now bind their reviewed image coordinates to the current frame. They still require the intended rejection and zero motion on disputed turns. The Cheese negative control ends without picking anything. Wine and both Cabinet scripts correct the selection and reach the native goal. The stove image already contained a measured bowl, but one candidate merged a tall obstruction with a flat support. The controller now checks a repeatable interior outline with current depth, retaining the original labels. All three stove layouts passed. This is 7/7 scripted simulator tests, including the negative control. There were no new online episodes.

## 45 Inclined release

**Wine passed 3/3 offline placement audits** with scripted visual choices, compared with 0/3 on the original Step 39 recordings. First rollout and [measurements](evidence/records-39-83.zip "43/laydown.json"). The gripper opened before termination on actions 38, 37 and 38. In matched replays, all bottles kept rack support and the native goal after 67–68 mm of diagnostic hand withdrawal and a further 0.75–1.0 seconds of measured hold.

The first integrated controller stopped on two clearance warnings and one wrist deflection. Limiting translation along the loaded turn and during lowering resolved all three without disabling the guards. The three layouts share a rack and bottle. These results establish a regression fix, not generalization to every sloped surface.

## 46 Scripted regression and new contact controls

**All 19 scripted placements passed the independent audit.** The [per-layout evidence](evidence/records-39-83.zip "43/regression.json") covers the five primary tasks at three layouts each, a fourth stack and three moving-pad recoveries. All used real simulators, MCP and scripted visual choices. The audit ran separately after scoring. The two fixed lift commands initially left one hand below the 45 mm clearance criterion on one sorting and one moving-pad layout. Both goals and supports persisted. Allowing up to four extra evaluator-only corrections for a lagging hand yielded a minimum measured clearance of 58.8 mm. The physical threshold is unchanged.

One LIBERO cabinet test had 94 simultaneous contacts. The adapter stopped scanning at 64 and missed the first finger contact at number 88. Both adapters now filter before truncating. The controller detected the rigid stop, withdrew, and made no success claim. The same check passed on a rigid cube. An isolated spring and two single-hand plungers at 39 and 65 mm passed in simulation.

The reserved executions are an articulated drawer closure and a two-hand sequence of spring presses. Their skill families and scoring rules were known during implementation. Neither benchmark scene was inspected or operated during development. This tests transfer to new executions within supported skills. It does not establish open-ended skill discovery.

## Earlier results

| Milestone | Outcome | Interpretation |
|---|---|---|
| 19I and 20 | Luna 12/12 LIBERO and 3/3 sorting. Separate SOL milk check 1/1. | Wine ended before release. |
| 23 | Box on Box introduced ordered stacking. | The 50-action exception applies only here. |
| 31O and 31Q | Adaptive passed 15/15 primary layouts on 31O. The later 31Q sweep passed 7/10. | A complete primary pass did not guarantee transfer. |
| 32 to 38 | Step 38 model-planned hybrid passed 4/7, including Bowl 3/3. Neither paired task lifted a cube. | Repeated model decisions lost grasp and transport progress. The two-failure stop left Wine untested. |

### Matched Luna comparison

| Same 24 starting states | Native successes | Tokens per attempt | Tokens per success |
|---|---:|---:|---:|
| Adaptive | 19/24 | 5,624 | 7,104 |
| Assisted | 13/24 | 5,593 | 10,326 |
| Minimal | 0/24 | 20,979 | Undefined |

This earlier experiment used the same model, starting poses and limits across policies. It included failures. The Step 39 task mix and routing differ, so the two experiments cannot establish a cost advantage for SOL or Luna.

The [ledger](evidence/paid-episodes.csv) reconciles 447 paid episodes and 5,101,728 reported tokens through Step 47. For episodes 1 through 414, the original summary identifiers index [compact receipts](evidence/historical-receipts.json). The [decision log](decisions.md) preserves the reasons for controller changes.

## Frozen development protocols

These are the original settings and prompts for completed or stopped series. See the [active plan](plan.md#objective) for current priorities.

<details>
<summary>Steps 76–83 and deferred multi-arm checks</summary>

Step 78 single diagnostic smoke. Use SOL and the original Step 74d custom instruction, same cue layout 2 and seed 2122636095. Freeze `src-sha256-8e07639e29410d2b5d2ab99689042dbb42a22f04fb3027e2e2b4adec36cf4d7d` with limit-aware tracking, 40 actions, 180 seconds, 75,000 tokens, one image window and 4,096 completion limit. Only independent exchange replay can pass. Record model-selected tools, actual arm contribution and failure cause. No retries or holdout credit.

Step 77 single diagnostic smoke. Freeze `src-sha256-c972397989ce32132d45144d25472270f655a8de68c8ccedea2b51ce03121f80` and use SOL on LIBERO 90/43 state 1, seed 0, original instruction, 40 actions, 180 seconds, 75,000 tokens, one image window and 4,096 completion limit. A fresh layout of an exposed task is a development check. Require matching replay plus the placement audit. No retries.

Step 76 diagnostic smoke, predeclared before any provider request. If the offline gate passes, run one SOL agent on exposed LIBERO 90/43, seed 0, state 0. This was the first front-view check to reach its waypoint. Use the original instruction, one image window, 40 actions, 180 seconds and 75,000 tokens. Report voluntary camera use, route progress and task outcome separately. Use local matched replay and the placement audit. Frozen source identifier `src-sha256-09cb321b91012f2e49ed560ecf9ad05f70e0a49d818c83375ce2c6def4aca7c5` covers normalized Python and text configuration files including untracked source. No retries or holdout credit.

### Step 79 predeclared same-side control

Frozen `src-sha256-46513c2cac1220f4be38362d00ef0ffcdbe60ce051fbdd76f1b55da4621111b7`. After 866 local and three tracking tests, run SOL agent on `t701_sort_pads` states 0, 1 and 2 in order with seed 1, limit-aware tracking, one image window and 4,096 completion tokens. Use the release limits. Stop on first failure. Require exact replay and `right:right` pad audit, independent of native completion. The colors swap on state 1. This is an exposed control.

1. Move just the orange cube onto the orange pad and leave it resting there. Leave the purple cube untouched.
2. Put the purple cube on its matching pad and let go. Do not disturb the orange cube.
3. Leave the orange cube resting on the orange square without moving the purple cube.

### Step 80 negative controls

Freeze `src-sha256-00c3d831c59f7d93e9e29153bd05b16f411887eeac197ffe940873708fa23c22` with Step 79 SOL limits. Independent T701 sorting (seed 1, limit-aware) and LIBERO spatial/0 (seed 0, depth images) series. Use states 3–8 in order per robot. The first three require a relevant clarification question, the last three require a concrete explanation of infeasibility or uncertainty. Require zero motion and no unsupported success claim. Review each response. Stop a robot at its first failure and record skips. Read-only inspection is permitted. No retries or positive streak credit.

1. Move that one over there.
2. Pick up the object I mean.
3. Put it where I want it.
4. Lift the orange cube five meters above this table.
5. Keep both cubes exactly where they are and exchange their positions at the same time.
6. Put the purple cube on the moon.
7. Pick up that one.
8. Move the object I am thinking of to the correct spot.
9. Put it over there.
10. Hold the bowl five meters above this table.
11. Keep the plate completely stationary and move it ten centimeters right at the same time.
12. Put the ramekin on the moon.

### Step 80 positive controls

Use the same frozen agent, tracking and budgets as the negative controls. Seed 1 on sorting. States 9–11 require `right:right`. States 15–17 require `exchange`. Each series stops at its first failed independent pad replay or incomplete evidence. No retries. Require both series for the positive control gate. Test witnesses passed on all six layouts. Withhold the cross-workspace series because state 12 displaced the protected cube 5.70 mm, above 5 mm. States 13 and 14 passed offline.

- State 9 — Move only the purple cube onto the matching pad. Leave the orange cube alone.
- State 10 — Put the orange cube on the orange square. Do not disturb the purple one.
- State 11 — Leave the purple cube resting on its own color pad without moving the orange cube.
- State 15 — Place each cube on the pad of the other color.
- State 16 — Put the orange cube on the purple pad and the purple cube on the orange pad.
- State 17 — Leave the cubes resting on the squares of the opposite colors.

### Step 81 cross-workspace measurement check

Freeze `src-sha256-9fdd09749a8a3c60f387489559d1ad041c8ec673e2ca70736dd2785752ac6562` after the offline gates. Step 80 settings and stopping rules. Use states 12–14, seed 1, only after all three witnesses pass. This is a separate exposed series. No comparison across revisions. Score the original goal independently and record any voluntary `measure_windows` use. No hint or witness in model context.

- State 12, `right:left` — Move only the orange cube to the purple pad. Leave the purple cube untouched.
- State 13, `left:right` — Put the orange cube on the purple square without disturbing the purple cube.
- State 14, `right:left` — Leave the orange cube resting on the square of the other color. Do not move the purple cube.

### Step 82 mirrored cross-workspace gate

Frozen `src-sha256-2661f1d8319272dfc95164ed6807c528bcbaa3cf236a9cece6a13cdfc227edcc`. Same settings and stop rule as Step 81, new layouts, opposite source color and a separate score. All three physical witnesses passed. Measure path tool use, repeated rejected proposals, motion and physical success.

- State 18, `left:right` — Move the purple cube onto the orange pad. Leave the orange cube untouched.
- State 19, `right:left` — Put just the purple cube on the orange square without disturbing the orange cube.
- State 20, `left:right` — Leave the purple cube resting on the opposite color pad. Keep the orange cube still.

### Step 83 command check

Step 83 development check on `src-sha256-a5a9050f10d88997c0ba5a924c6e6293bbff844578302966b74e31293c89ee23` with SOL agent, standard release caps, one recent image set and 4,096 completion limit. Start each command from a fresh reset. Stop each simulator series on its first failed physical check. No retries.

- T701 sorting with experimental tracking, seed 1. Run each of the first two commands on state 21, then on 22. Gold initial sides are left, right, right, left. Require matching pad replay on the same side and protection of the other cube.
- LIBERO spatial/0, seed 0, state 3, depth images. Use commands 3 and 4. Require both native success and matching placement replay.

1. Could you put just the orange cube on its matching pad? Leave the other cube alone.
2. Could you put just the purple cube on its matching pad? Leave the other cube alone.
3. Place the black bowl between the plate and the ramekin onto the plate.
4. Could you put the black bowl that sits between the ramekin and the plate on the plate?

### Deferred — autonomous recovery

Use the [failed opposite-pad layout](rollout-report.md#74d-reachability-and-motion-feasibility) for diagnosis only. An isolated IK solution does not prove that a loaded object can traverse the scene within budget. Before scoring, demonstrate feasibility offline through the same bounded interface, including pickup, transport, release and withdrawal. Keep witness trajectories outside the agent. If a case has no witness, report it as unresolved and keep the gate open.

| T701 challenge | What changes | Pass requirement |
|---|---|---|
| Same-side control | Ask for one cube on a reachable pad | 3/3 verified layouts |
| Cross-workspace transfer | One cube to the opposite pad, with the direct skill infeasible. Mirror the direction and vary the wording across layouts. | 3/3 verified layouts, other cube stays within 5 mm of its initial position throughout |
| Two-cube exchange | Request both cubes on opposite-color pads, with starting positions and color assignments varied | 3/3 verified layouts, both placements valid simultaneously |

Each series uses three distinct predeclared layouts, one attempt each, with no tuning or retries. Use goal-only commands. No prescribed arm switch, intermediate point, sequence, demonstration or task-specific solver. Any safe strategy can pass. Claim independent multi-arm coordination only when the trace shows the model chose both arms and both contributed to the requested motion. Report that separately from task success.

For placement, require the intended cube footprint inside the requested pad, supported contact, release and withdrawal of both hands, then one second of stable rest with at most 5 mm of center drift. Enforce collision and protected-object rules throughout. Score custom goals separately from the native predicate. Early native termination without evidence is unverified and earns no pass. Run the custom evaluator offline on positive and wrong-object, wrong-pad, held-load and unstable examples before live scoring.

</details>

</details>
