# reBot T701-HT | Two-arm sorting

18 December 2026 · MuJoCo simulation · GPT-6 Luna · Assisted policy `d5907fe`

**Luna passed three consecutive starting states.** It lifted both cubes, placed each one on its matching pad and opened both hands. The simulator measured simultaneous support for 80, 64 and 60 ms. All 110 motion commands were accepted.

| State 0 · Orange on the viewer's left | State 1 · Purple on the viewer's left |
|---|---|
| ![Both hands lift one cube each and release onto the same-color pads](evidence/20/sort-0.gif) | ![Both hands repeat the transfer after the colors exchange sides](evidence/20/sort-1.gif) |

The front and two wrist views show the paid runs at five actions per second. For these two episodes the video starts with the last saved observation before motion. [Camera provenance](#replay-and-camera-provenance) explains why.

## Every paid episode

| Episode | State | Right hand | Left hand | Actions | Model calls | Tokens | Seconds | Both supported |
|---:|---:|---|---|---:|---:|---:|---:|---:|
| 52 | 0 | C → A | D → B | 37 | 8 | 35,109 | 79.830 | 80 ms |
| 53 | 1 | C → B | D → A | 37 | 5 | 19,087 | 38.031 | 64 ms |
| 54 | 2 | C → A | D → B | 36 | 2 | 6,155 | 15.369 | 60 ms |

Each row ended with `environment_ended` and a positive native verdict. Letters identify current camera regions. The right hand is `robot0`, on the viewer's left in the front camera. C and D come from individual wrist cameras. A and B come from the overhead camera. See the [benchmark summary](evidence/20/bench_summary.json), [sensor measurements](evidence/20/sensor-checks.json) and [episode ledger](evidence/paid-episodes.csv).

## How the test works

The [sorting task](../configs/tasks/t701_sort_pads.yaml) uses two 40 mm cubes, separate 90 mm square pads and up to 10 mm of variation along each horizontal starting coordinate. The two colors exchange sides in state 1. Both pinch centers start 106.1 mm above the work surface.

Luna receives the instruction, camera images and arm feedback. It chooses the two wrist sources and the two overhead destinations. The driver measures those four regions, checks that paths stay separated and verifies grip and wrist appearance during lift. All motion goes through the existing bounded end-effector interface. Only the simulator knows the object identities and exact target geometry.

The [success test](testing.md#step-20-sorting-protocol) requires both cubes to rise at least 25 mm, both grippers to open and each cube to touch the correct pad with its entire footprint inside. The objects must remain clear of the finger pads and below the speed limits for 30 consecutive physics steps of 2 ms each. The driver held still for three, three and two control periods after release. Final gripper ratios were below 0.008 in all six readings.

## Cost and unnecessary work

The three episodes used **60,351 of 225,000 approved tokens**, with a median of 19,087 per success. Mean model and simulator latencies in the benchmark were 7,242.45 ms and 4.60 ms. The episode timers totaled 133.230 seconds. Each run stayed within 40 actions, 180 seconds and 75,000 tokens. There were no retries after motion began.

| Phase | Requests | Tokens |
|---|---:|---:|
| Request the briefing | 3 | 7,998 |
| Inspect depth | 7 | 29,069 |
| Refresh the observation | 2 | 8,565 |
| Select both transfers | 3 | 14,719 |

The first three phases consumed **45,632 tokens (75.6%)**. Of 22 depth results, 14 were successful measurements, seven patches were too large and one reading was cached. The guard rejected those patches before motion. No motor command was rejected. State 2 went directly from the briefing to the paired choice.

The next cost experiment should make paired selection the first option when both wrist sources and both supports are visible, retain inspection for ambiguity and show the depth patch bound before a request. Validate it offline against the [recorded calls](evidence/20/recorded-choices.json). A new model run would be needed to measure actual savings.

## Replay and camera provenance

Before model access, the [offline suite](evidence/20/offline.json) passed 288 fast, 92 LIBERO and ten T701-HT checks. The [scripted color assignments](evidence/20/scripted.json) and [scripted replay](evidence/20/scripted-replay.json) tested the motion path and evaluator. They are excluded from the live score. The [protocol](evidence/20/protocol.json) and [source fingerprints](evidence/20/fingerprints.json) were committed before the paid run.

The first physics replay flagged invalid initial images in states 0 and 1. Both runs repeated an observation before moving. The original recorder reused the same filename, replacing four initial camera files in state 0 and three in state 1. In each case the retained bytes matched the later digest and size at the same step. The original seven PNGs are unavailable. An exact pixel comparison for them is impossible.

After the [recorder fix](decisions.md#d-080---preserve-repeated-camera-observations), the [physics replay](evidence/20/replay.json) identified all seven replacements and matched 110/110 actions, 5/5 contact checks and 3/3 native outcomes with zero measured pose or gripper drift. A separate [fresh simulation](testing.md#offline-sorting-replay) used the 15 saved high-level model replies. It regenerated the same 110 commands and verified every new image against its event digest. Neither replay used inference.

## Scope

This result extends the [LIBERO evaluation](verification-19i.md) to a second simulated robot and a new task. Both cubes always stay on their own side, so spatial proximity also predicts the correct pad. The three states do not isolate color reasoning, test crossed paths, establish long-term stability or validate hardware safety. The earlier [shared-tray baseline](testing.md#two-arm-sensor-baseline) used scripted choices.
