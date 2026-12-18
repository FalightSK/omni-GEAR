# omni-GEAR | Active plan and progress tracker

**Next work** · [Persistent goal and execution plan](#persistent-goal) · [Acceptance criteria](#acceptance-criteria) · [Budget and stopping rules](#budget-and-stopping-rules)

The [LIBERO verification](verification-19i.md) passed on `40086a8`. Luna scored 12/12 with no incorrect closures or false success claims. All three wine episodes ended before release. SOL scored 1/1 on its separate milk check. [Two-arm sorting](verification-20.md) passed 3/3 on `d5907fe` in the reBot T701-HT simulator.

**Checkpoint on 19 December 2026.** The [campaign ledger](evidence/paid-episodes.csv) contains 72 episodes and 2,184,840 tokens. The [adaptive development checks](verification-adaptive.md) scored 1/5 and then 4/6 including the moving-pad trial. The [Box on Box run](verification-23.md) stopped after state 1. It used two of three authorized episodes and 52,391 of the 225,000 tokens. The 50-action exception applies only to Box on Box.

The [roadmap](roadmap.md) remains a frozen historical archive.

**Evaluation history.** The [campaign report](rollout-report.md) preserves the initial 22 Luna attempts, later failures and both completed evaluations. The plan below retains historical task reservations and budgets as of each experiment. The six-hour execution window and budget below supersede historical episode ceilings.

## Progress Tracker

| Step | Scope | Status | Gate / Key Metrics |
|---|---|---|---|
| **Step 0** | Discard broken WIP & reset baseline | `done` | `105` unit/e2e, `ruff` clean |
| **Step 1** | Strip `guided_close`/`guided_release` → pure GPT-GEAR `act` | `done` | `85` unit/e2e + `4` sim green, `ruff` clean; `session.py` 1,655 → 539 LOC |
| **Step 2** | Zero-shot perception & memory (dense depth + sliding window) | `done` | `91` unit/e2e + `5` sim green, `ruff` clean |
| **Step 3** | Real-time architecture (`--live` viewer + watchdog + HTTP sim bridge) | `done` | `95` unit/e2e + `5` sim green, `ruff` clean |
| **Step 4** | Multi-task zero-shot bench & doc sync | `done` | `96` unit/e2e + `7` sim green, `ruff` clean; G4 results in Step 9 |
| **Step 5** | Dual-arm `t701` MuJoCo env, real-time substep `--live`/bridge & OpenAI Platform migration | `done` | `114` unit/e2e + `8` LIBERO sim + `1` T701 sim green, `ruff` clean |
| **Step 6** | Profile-aware driver, episode token guard and T701 horizon accounting | `done` | 118 unit/e2e + 8 LIBERO sim + 3 T701 sim passed, Ruff clean |
| **Step 7** | Offline driver regression coverage | `done` | 122 unit/e2e passed, Ruff clean, 3 T701 sim passed including real stdio with scripted model |
| **Step 8** | Capped online LIBERO smoke | ran, task incomplete | `outputs/step8_live_smoke` on libero_spatial/0, 12 accepted actions, 0 rejected, 55,288 tokens, 129.887 s, token guard |
| **Step 9** | Zero-shot benchmark | `done` | GPT-6 Luna 0/15, 10.7 actions per episode, 12 token stops, 2 API errors, 1 model finish |
| **Step 10** | Optional comparison | deferred | User chose a Luna-only baseline without a comparison |
| **Step 11** | Three-scene Luna evaluation | completed 1/9 | Ruff clean, 126 unit/e2e + 9 LIBERO + 3 T701 passed |
| **Step 12** | Offline trajectory replay and run provenance | `done` | 132 unit/e2e, 9 LIBERO, 3 T701, Ruff clean. 5/7 trajectories matched, 2/2 differences isolated |
| **Step 13** | Terminal handling and phase metrics | done | 135 unit/e2e, Ruff clean. 4/4 historical successes matched without legacy mode. Terminal batch interruption and per-phase usage recorded |
| **Step 14** | Grounding and geometry | done | 138 unit/e2e, Ruff clean. Snapshot cache, crops, cross-view agreement and per-arm translation bounds |
| **Step 15** | Verify effects | done | 143 unit/e2e, Ruff clean. Paired source and arm displacement, slip and uncertain evidence, separate native success |
| **Step 16** | Recovery | done | 148 unit/e2e, Ruff clean. Repeated pose and budget checks, evidence-gated lateral carry, direct contact fallback |
| **Step 17** | Offline transfer checks | done | Ruff clean, 149 unit/e2e, 22 LIBERO including 12/12 held-out negative controls, 3 T701 passed. 9/9 development replays matched. No model calls |
| **Step 18** | Luna online smoke | ran, task incomplete | Bowl state 0 (local `outputs/step18_luna/driver_metrics.json`), 17 accepted, 0 rejected actions, 205,477 tokens, 74.589 s, token guard. Offline replay (local `outputs/step18_replay.json`) matched all 17 actions and native failure |
| **Step 18 follow-up** | [Automatic lift evidence](testing.md#lift-evidence-regression) | offline verified | Ruff clean, 151 unit/e2e, 23 LIBERO and 3 T701 passed. Lift and lateral motion reproduced without new depth or model calls after grasp. Placement remains untested with the change. |
| **Step 19** | Cost control and consecutive native success | verification | [Attempt 04](evidence/luna/campaign-04.json) achieved 3/3 bowl, 0/1 floor. [Attempt 08](evidence/luna/campaign-08.json) achieved 3/3 wine, 0/1 floor. [Attempt 09](evidence/luna/campaign-09.json) achieved 3/3 cream cheese, 0/1 ketchup. [Attempt 10](evidence/luna/campaign-10.json) achieved 1/2 salad dressing. [Attempt 11](evidence/luna/campaign-11.json) achieved 0/1 BBQ sauce. 22/24 paid episodes used, 1,759,439 reported tokens. Ruff clean, 167 unit/mock and 43 LIBERO sim passed across targeted runs. Up to 24 total. |
| **Step 19A** | [Unseen-task failure analysis and improvement plan](#step-19a-unseen-task-failure-analysis) | verification failed | 19A.1 reconciled five historical selections. 19A.2 validated source coverage on nine exposed states. 19A.3 added cue and rival checks plus one inspection. 19A.4 bounded retries and checked native status. 19A.5 passed Ruff, 180 fast, 43 LIBERO and 3 T701 checks across runs. [Step 19A verification](verification-19a.md) used 14,643 tokens. 25/36 episodes used. |
| **Step 19B** | Preserve identity while choosing a feasible grasp | offline passed | [Step 19B offline checks](testing.md#step-19b-offline-transfer-checks) passed all 21 scripted placements across seven tasks, plus two additional tests on the original failed state. [Step 19B live check](verification-19a.md#step-19b-live-check) on exposed tomato sauce state 0 scored Luna 0/1 and SOL 1/1. Ruff clean, 183 fast, 48 LIBERO across targeted runs and 3 T701 baseline tests passed. Live check used 8,973 tokens. 27/36 episodes used. |
| **Step 19C** | Observation-only object evidence (D-069) | first offline checks passed | [One inspection](testing.md#step-19c-observation-only-inspection) probes missing candidates and preserves competing views. Ruff clean, 186 unit/mock and 5 targeted LIBERO tests passed. The second choice was scripted. No new paid calls. |
| **Step 19D** | [Center bowl to plate](verification-19d.md) | failed before motion | `libero_spatial/2` was reserved in `b425a25`. Luna 0/1, SOL 0/1. The plate and second bowl shared a candidate. Both selected the correct source and stopped before closing. All four scripted reproductions failed. Retire this holdout. |
| **19D.1** | [Verify lifts over plain surfaces](testing.md#step-19d-lift-confirmation) | offline passed | D-071 recovered all three exposed `libero_spatial/1` states from 0/3 with scripted selections, using 31, 30 and 32 actions. The original bowl task passed 3/3. Ruff clean, 192 fast and 19 targeted LIBERO checks passed, including 12 stationary controls. |
| **19D.2** | [Match observations to the decision](testing.md#step-19d-request-checks) | offline passed | Use one front view for preparation. Link crop letters to locations on a live map for selection. Log actual request prompt hashes, camera roles, reserves and provider usage. Ruff clean, 194 fast, 6 T701 and 4 targeted LIBERO checks passed. |
| **19D.3** | Refresh evidence and reserve actions | offline passed | A single visible front crop was being dropped. Keep it and remeasure up to five regions after wrist motion. Allow a 45 mm step within the advertised bounds for stable, centered top grasps. Cream cheese passed 3/3 scripted selections in 36 actions each and 19–20 depth reads. State 0 previously needed all 40 actions. Ruff clean and 196 fast checks passed. |
| **19D.4** | Make recovery available with the right tools | targeted checks passed | A blocked view previously suggested an unavailable survey. One budgeted refresh followed by a new scripted selection completed wine state 0 in 36 actions. Short motion probes retain direct tools. All 12 stationary controls passed again, Ruff clean, 198 fast and 6 T701 baseline checks passed. |
| **19D.5** | [Freeze the four-task policy](testing.md#step-19d-preregistration) | offline passed | On the frozen code, Ruff passed, 198 unit/mock tests passed, all 53 LIBERO tests passed in four disjoint groups and all 6 T701 baseline tests passed. The 28 indexed LIBERO checks use scripted selections. No paid calls during development. |
| **Step 19E** | [Bowl on a cookie box](verification-19e.md) | failed before motion | Reserved in `d41e21f`, run on `f42d938`. Luna 0/1, SOL 1/1. The cabinet and its bowl were mistaken for a box and bowl. One failed state, one conditional check and 23,832 tokens. Retire `libero_spatial/3`. |
| **19E.1** | Replay an abstention | offline passed | [Sensor replay](evidence/19d/sensors.json) reproduced all eight initial frames and 16 depth queries with zero drift on both failed 19D episodes. Ruff clean, 200 fast and 6 T701 tests passed. |
| **19E.2** | Check sensor frames and jaw motion (D-072) | offline passed | The independent wrist camera failed 3/3 rotation checks before the correction and passed 3/3 afterward. The bounded servo now waits for explicit gripper goals and measures both slides. Ruff clean and 219 fast tests passed. |
| **19E.3** | Separate targets, verify route and recheck grasp (D-073) | targeted checks passed | [Revised index](verification-19d.md#step-19e-offline-follow-up). The formerly merged target is independently selectable. Three exposed states reached native success in scripted checks. Two grip changes were recovered with a vertical check. Three cream cheese states took 35 actions each. Ruff clean, 232 fast tests and 6 T701 baseline tests passed. |
| **19E.4** | [Freeze and verify the registered policy](testing.md#step-19e-preregistration) | offline passed | Ruff clean, 232 unit/mock, 60 distinct LIBERO checks in four groups (13, 20, 12 and 15) and 6 T701-HT checks passed. The 32 scripted indexed transfers include all four previous reproductions. The [file and prompt hashes](evidence/19e/fingerprints.json) matched before exposure. |
| **Step 19F** | [Drawer bowl](verification-19f.md) | failed before motion | Reserved in `58daf36`, run on `335c9bf`. Luna 0/1 chose the correct bowl. SOL 0/1 chose the upper bowl. Both geometry checks blocked motion. All 26 depth samples replayed exactly. Retire `libero_spatial/4`. |
| **19F.1** | Separate visual contrast from grasp feasibility | targeted checks passed | All five new scripted cases failed on the 19E code. A visible stack can now be a rival. A blocked source gets the correct role and one review. State 0 passed in 27 actions, changing the blocked choice also passed and repeating it stopped before motion. Ruff clean, 235 fast tests passed. |
| **19F.2** | Check settling during the initial lift | targeted checks passed | On states 1 and 2 the grip narrowed by about 0.10 during lift. A moving patch permitted another vertical measurement. Both scripted episodes reached native success in 28 actions apiece. No sideways motion is authorized by the partial measurement. Ruff clean, 235 fast tests passed. |
| **19F.3** | [Show visible supports](verification-19e.md#front-view-after-the-correction) | targeted checks passed | Preserve the full front view and enlarge up to three depth-aligned regions beneath it. Keep all overhead letters and reserve 11 depth reads. Ruff clean, 237 fast and 8 targeted LIBERO checks passed across two exposed tasks. |
| **19F.4** | [Show operating height](testing.md#operating-surface-calibration) and use it for carry planning | targeted checks passed | Compact prompts had dropped the pinch center's Z above the work surface. The floor also read 35 mm low. After D-074 all three scenes agreed with depth within 2 mm before and after motion. A higher carry cleared both angled-grasp regressions. Ruff clean, 246 fast, 6 T701, 3 cream cheese, 12 other floor and 4 wine checks passed during development. |
| **19F.5** | Distinguish a raised support from a tall object | targeted checks passed | A scripted alternate instruction moved the upper bowl to the plate in 38 actions in each of three states. Two depth samples agreed on the local rim. The native goal specified the lower bowl and stayed false in all three. These are diagnostic releases only. |
| **19F.6** | [Freeze the policy](testing.md#step-19f-preregistration) | offline passed | [Ruff clean, 246 unit/mock, 68 distinct LIBERO and 6 T701-HT checks passed](evidence/19f/offline.json). The 37 indexed tests use scripted choices. All 13 file digests matched before exposure. |
| **Step 19G** | [Butter to basket](verification-19g.md) | failed state 1 | Reserved in `dc706aa`, run on `c50e49d`. Luna 1/2, SOL 1/1. No incorrect closures. All 90 actions replayed. Retire `libero_object/6`. |
| **19G.1** | [Measure a recessed rim](verification-19f.md#offline-drawer-checks) | targeted checks passed | After replay, state 0 reproduced the stop and state 1 hit a high wall. Independent ridge fits, finger clearance and a bounded lift check yielded native success on three scripted choices in 34, 37 and 33 actions. All three ended before release. |
| **19G.2** | Expose a missing visual alternative | targeted checks passed | Recover one matching patch from repeated texture. The state 2 image now has separate letters for the two patterned bowls. The state 0 map stayed identical. Ruff clean, 249 fast checks and 6 T701-HT baseline tests passed. |
| **19G.3** | [Freeze and test the registered policy](testing.md#step-19g-preregistration) | offline passed | [Ruff clean, 249 unit/mock, 71 distinct LIBERO and 6 T701-HT checks passed](evidence/19g/offline.json). The 40 indexed tests include [all nine sample runs](evidence/19g/scripted-samples.json) with scripted choices. The gripper opened in six. The three wine runs ended before release. |
| **Step 19H** | [Bowl on a ramekin](verification-19h.md) | failed state 0 | Reserved `libero_spatial/5` in `139c960`. On `6073220` Luna 0/1, SOL 0/1. Both stopped open. All 16 actions matched in replay. Retire this index. |
| **19H.1** | [Read a package and check the basket rim](verification-19g.md#offline-package-checks) | targeted checks passed | A 15-action blocked approach reproduced offline. With the close-up, a forced wrong choice stopped open after 20 actions. A wider check corrected a 61 mm error on state 2. Three butter and three cream cheese transfers passed with scripted choices. |
| **19H.2** | [Freeze the registered policy](testing.md#step-19h-preregistration) | offline passed | [Ruff clean, 250 fast, 75 distinct LIBERO and 6 T701-HT checks passed](evidence/19h/offline.json). The [nine scripted samples](evidence/19h/scripted-samples.json) matched Step 19G. All 13 file and 3 prompt fingerprints matched in WSL2. |
| **Step 19I** | [Milk to basket and sample tasks](verification-19i.md) | passed | `338c36a` reserved `libero_object/7` with no previous matches. On `40086a8`, Luna passed all 12 states and SOL passed the milk diagnostic. Milk is now exposed. |
| **19I.1** | [Compare supports and grasp a tilted rim](verification-19h.md#offline-follow-up) | targeted checks passed | Both supports appear in all three states. Scripted transfers succeeded in 38, 37 and 37 actions, each ending before release. A forced wrong selection stopped open. |
| **19I.2** | [Bound the verification cost](testing.md#episode-ceiling) | tests passed | Ruff clean, 271 fast checks on Windows and 122 targeted unit checks in the WSL2 simulator environment. An incomplete streak can pause at the authorized limit without triggering SOL. |
| **19I.3** | [Limit inspection to visual competitors](verification-19h.md#offline-follow-up) | both regressions fixed | The first suite passed 78/80. Moving before selection covered the rack and a bowl. Requiring a similar texture elsewhere in the frame restored both cases in 37 and 26 actions. Ruff clean, 272 fast, 123 targeted WSL2 unit tests and 6 T701-HT checks passed. |
| **19I.4** | [Verify the registered policy](testing.md#step-19i-preregistration) | offline passed | [Ruff clean, 272 fast, 80 distinct LIBERO and 6 T701-HT checks passed](evidence/19i/offline.json). The [nine scripted sample runs](evidence/19i/scripted-samples.json) matched Step 19H. Both hands released in the [three tray recordings](testing.md#two-arm-sensor-baseline). All 14 file and 3 prompt hashes matched. |
| **19I.5** | [First ten Luna episodes](verification-19i.md#every-online-episode) | paused then resumed | At the original budget limit 10/10 passed, 9 released, 0 actions were rejected and 25,765 tokens were used. Replay matched all 315 actions and 20 contact checks. |
| **19I.6** | [Verify published evidence](testing.md#checking-the-published-results) | offline passed | All 48 paid episodes reconcile across 27 reports. All 20 prompt heights match the corresponding sensor readings within 0.2 mm. Ruff clean, 274 fast and 125 targeted WSL2 unit checks passed. The policy and receipt digests still match. |
| **19I.7** | [Replay both arms](testing.md#two-arm-sensor-baseline) | offline passed | The shared-tray baseline reproduced 92/92 actions and 3/3 contact checks. A unit test verifies the records against all 407 published Step 19I actions across both simulators. Ruff clean, 275 fast and 126 targeted WSL2 tests passed. |
| **19I.8** | [Recompute motions from recorded model choices](testing.md#replaying-recorded-choices) | offline passed | A clean checkout passed all 80 previous LIBERO and 6 T701-HT checks. Ten new LIBERO cases regenerated the same 315 commands from 20 recorded choices. All 20 request profiles matched on system prompt, tools, camera roles and measured height. Ruff clean, 276 fast and 28 targeted WSL2 unit checks passed. The paid checkpoint is unchanged. |
| **T701 baseline extension** | Two-arm RGB-D selection and transfer (D-070) | offline | Existing task only. Three distinct simulated states passed with scripted view assignments in 32, 29 and 31 actions. Ruff clean, 191 fast and 6 T701 tests passed. The new task remains separate. |
| **19I.9** | [Complete the frozen gate](verification-19i.md) | passed | Preserved the first ten receipts. Wine states 1 and 2 and the separate SOL milk diagnostic passed in 7,373 additional tokens. Luna 12/12 with nine releases and 30,583 tokens. SOL 1/1 with 2,555 tokens. Replay matched all 423 actions. All 12 recorded-choice tests, 277 fast and 29 targeted WSL2 unit checks passed. Ruff clean. |
| **Step 20** | [Two-arm color sorting on the reBot T701-HT](testing.md#step-20-sorting-protocol) | passed | Both cubes lifted, left the fingers and rested fully on their matching pads in all three Luna episodes. |
| **20.1** | Add independent support checks and a bounded wait after release | offline passed | [Scripted image choices](evidence/20/scripted.json) passed states 0–2 in 37, 37 and 36 actions. [Physics replay](evidence/20/scripted-replay.json) matched all 110 actions and all three contact checks. |
| **20.2** | Freeze the [sorting protocol](evidence/20/protocol.json) and [source digests](evidence/20/fingerprints.json) | offline passed | [Ruff clean, 288 fast tests, 92 distinct LIBERO tests and 10 T701-HT tests passed](evidence/20/offline.json). Exact replay regenerated the 388 LIBERO commands from Luna’s 24 replies. |
| **20.3** | [Run Luna on states 0–2](evidence/20/bench_summary.json) | passed | On `d5907fe`, Luna passed 3/3 with 110 accepted actions, zero rejected actions and 60,351 tokens. Verified support lasted 80, 64 and 60 ms. Episode 54 closed the paid campaign. |
| **20.4** | [Preserve repeated views and replay all 15 replies](testing.md#offline-sorting-replay) | offline passed | Two same-step recaptures had replaced seven PNGs. [Replay](evidence/20/replay.json) identified the missing originals and matched all 110 actions and five contacts. Exact replay after D-080 reproduced all three episodes with valid camera digests. Ruff clean and 298 fast tests passed. |
| **20.5** | [Publish the campaign report](rollout-report.md) and [sorting recordings](verification-20.md) | verified | All 54 ledger entries reconcile with 29 reports. The clean checkout passed 298 fast and 13 T701-HT tests. All 2,576 retained camera files matched their final logged digests. [Earlier runs](testing.md#local-run-archives) remain recoverable. |
| **21** | [Test generalization to unequal parcels](verification-21.md) | 0/3 offline | Two genuine lifts failed wrist verification. One grip changed during lift. Replay matched 51/51 commands. Ruff clean, 299 fast and 13 existing T701 checks passed. Three known parcel failures reproduced. No paid episodes used. |
| **22** | [Verify moving grasps and changing jaw width](verification-22.md) | 6/6 offline | The three Step 21 failures now complete in 33, 35 and 36 actions. Changed dimensions passed in 37, 39 and 37. Both sets are sorting regressions. No paid parcel episodes. |
| **23.1** | [Box on Box and distinct task coverage](testing.md#capability-coverage) | [24/24 scripted stacks](evidence/23/offline.json) | Ruff clean, 325 fast and 44 T701 checks passed. The [controlled trials](evidence/23/offline-controls.gif) change start colors, order and destination. All 24 stacks took 44–48 actions and settled within 8.66 mm. |
| **23.2** | [Verify Box on Box with Luna](verification-23.md) | 1/2 attempted | State 0 passed with a 130 ms stack. State 1 stopped on the token guard before motion. State 2 skipped. Offline replay regenerated 45 commands and reproduced the token stop. The no-motion replay detected small initial camera differences. |
| **24.1** | [Ask for a paired visual decision first](verification-23.md#step-24--shorter-first-decision) | offline passed | Ruff clean, 334 fast and 51 T701 checks passed. [36 paired trials](evidence/24/paired-replay.json) matched all 1,527 commands. The guard reserved 6,009 fewer tokens per initial request. A [fixed sequence](evidence/24/fixed-controls.json) passed the reference and failed all three single-factor controls. |
| **24.2** | [Box height transfer](verification-23.md#changing-the-box-heights) | 3/3 scripted | The [frozen controller](evidence/24/height-protocol.json) stacked 32 and 48 mm boxes in 46, 49 and 46 actions. [Full offline checks](evidence/24/offline.json) passed with clean Ruff, 335 unit/mock, 54 T701 and 92 LIBERO tests. No additional paid runs. |
| **25** | Establish the assisted baseline and freeze the comparison rules | [baseline recorded](verification-25.md) | Luna 0/1, SOL 1/1 separately. 19,162 tokens. Both recorded-choice replays passed. Strict initial camera comparison failed on the stationary run. Ruff clean, 336 fast tests. |
| **26** | Introduce opt-in adaptive control | offline passed | Ruff clean, 358 unit/mock tests. Stale and cancelled motion rejected over MCP in both simulators. The second LIBERO request reserved 39,468 tokens after removing obsolete images, down from 72,991 in development. |
| **27** | Build interruptible motion primitives | offline passed | Explicit pick and place order, synchronized movement, released supports and interruption. Ruff clean, 368 unit/mock, 6 adaptive T701, 12 adaptive LIBERO and 19 assisted T701 checks passed. [Live state 0](verification-adaptive.md) passed 1/5. All 47 decisions reproduced the same 109 actions. The audit adds three fast tests (371 passed). |
| **28** | Plan short motion segments from observations | [18/18 scripted](evidence/28/offline.json) | 636 bounded actions. Both expiry checks passed. Ruff clean and 388 fast tests passed. Detour and blockage covered by controlled tests. The T701 baseline suite passed 53/53 selected checks. |
| **29** | Monitor effects and invalidate stale plans | [offline passed](evidence/29/controls.json) | 400 fast tests and 20 ordinary simulator checks passed. Detected all three target changes. Original commands passed 3/3 unchanged and 0/3 shifted. Recovery pending. |
| **30** | Return decisions to Luna on meaningful events | [offline passed](verification-adaptive.md#replanning-exercises) | Ruff clean and 407 fast tests. 27 adaptive checks passed across the two simulators. Three loaded-hand corrections and one corrected spatial choice, all scripted. Live development passed 4/6, including the first moving-pad trial. All six decision replays matched. |
| **30.1** | Limit decisions to the current observations and measured grasp options | offline passed | Ruff clean, 408 unit/mock and 13 LIBERO simulator checks passed. Live development passed 2/3. All three outcomes replayed exactly. |
| **30.2** | Choose the receiving surface after a lateral survey | offline passed | Ruff clean, 411 unit/mock tests. The three wine states and the recorded incorrect support hypothesis followed by a scripted correction passed (4/4). |
| **30.3** | Let the model choose one hand and keep the other idle | offline passed | Ruff clean, 412 fast tests, 15 adaptive T701 checks. Each one-hand control lifted and released one cube while leaving the other arm idle. Both scored as failures on the two-object task. |
| **31.0** | Prepare matching and check camera selection | offline passed | Matched baseline state selection, usage guards and tool schema hashes added. Archive includes command traces and separate evaluator records. Cost checks reject incomplete pairs. [Reserved six unused Goal IDs](evidence/31/reservation.json) by digest before inspection. Ruff clean, 446 unit/mock checks. [Sensor-directed view](evidence/31/surveys.json) passed all seven side-approach checks after three milk regressions. |
| **31.1** | Add an authored transfer challenge without changing any policy | evaluator checked | [Signal Select](evidence/31/signal-reservation.json) reserved after the policy change. Ruff clean, 458 unit/mock, two protection counterexamples and three scripted stack checks passed. [Scoring rule](decisions.md#d-089---evaluate-selective-handling-without-exposing-the-answer). |
| **31.2** | Rehearse the frozen comparison | [offline passed](verification-31.md#rehearsal) | Candidate `e077936` stayed offline. The stop-reason fix passed 459 unit/mock checks and both 9-episode rehearsals. State 4 passed the target-only scripted control. |
| **31.3** | Check that both hands can verify a release | [offline passed](evidence/31b/support.json) | `eba49b4` stayed offline. 108 LIBERO and 81 T701 checks passed. All three shifted cases had one denied depth read each. After the fix, Ruff clean, 465 unit/mock and 12 targeted T701 checks passed. Six of six hands confirmed persistence with no denials. Three recorded decision sequences reproduced all 119 commands. |
| **31.4** | Evaluate the three policies and report costs | [ready to freeze](verification-31.md) | Five primary tasks, recovery, independent LIBERO transfer and an authored T701 challenge. |

## Persistent goal

> Implement and verify an opt-in adaptive policy for omni-GEAR. Give Luna authority over object identity, manipulation strategy, order and recovery. Execute only bounded MCP actions with fresh sensor feedback. Preserve minimal and assisted as independent baselines. Work through Steps 25–31, using offline tests first. Demonstrate three consecutive successes per task on one frozen revision, recovery under disturbance and lower measured token use than minimal. Keep all failures in the report. Respect approved spending and stop at the boundaries below.

The user authorized implementation and unlimited rollout count under a 30,000,000-token aggregate ceiling from 18 December 2026 19:13 UTC until 19 December 2026 01:13 UTC. This covers all new robot-model calls, including failures and SOL. The CLI offers `minimal`, `assisted` and opt-in `adaptive`. Keep assisted as the default until a separate decision. Use the [control contract](control-contract.md), [evaluation ladder](testing.md) and [decision log](decisions.md). Simulation only.

### Execution sequence

1. **25 — Baseline.** Reconcile the [paid ledger](evidence/paid-episodes.csv), [first stacking gate](verification-23.md) and recorded-choice replays. Capture revision, model, prompts, camera roles, policies, seeds, limits and native predicates in a versioned manifest. Test budget and early-stop behavior with fake replies. If approved, verify the shorter assisted prompt on Box on Box states 0–2 from scratch. A single state 1 diagnostic cannot complete a streak. Keep this baseline separate from Step 31. Continue offline development while paid work is pending.
2. **26 — Policy boundary.** Add `adaptive` to drive and bench in `src/cli/main.py` and isolate its driver in `src/driver/`. Represent a goal with current observation ID, chosen arm, observed region or relative pose, intended effect, constraints and expiry. Expose direct `act`, observation, inspection, cancellation and finish. Reject stale references, unavailable tools and malformed goals before motion. Test single and dual arms, caps, cancellation and unchanged baseline tool schemas. Record the architecture decision when implemented.
3. **27 — Primitives.** Extract reusable geometry and feedback from the transfer, coordinated and stacking drivers. Start with approach, close, move while holding, make contact, open and retract. Each primitive has entry evidence, a bounded step, a completion check, a timeout and an interrupt path. The model selects the sequence. No adaptive dispatch by task ID, instruction keyword, color, simulator identity or known waypoint. Demonstrate reversed order and cancellation between consecutive actions. Replay both baselines after extraction.
4. **28 — Local planning.** Generate short candidate motions from depth, measured arm pose, operating-floor height, grip state and the active goal. Reject violations of workspace, pose, arm separation and visible clearance. Rank feasible candidates by progress, clearance and motion cost. Execute one bounded delta, then refresh before continuing. Unknown clearance triggers inspection or a stop. Test a clear route, a blocked route with a detour, a moved target and a fully blocked route. Record rejection reasons.
5. **29 — Physical evidence.** Track gripper state, relative wrist and object displacement, support height, release and persistence. Return confirmed, contradicted or uncertain evidence with its age. Invalidate the current plan before further transport after a slip or stale observation. Test stationary lookalikes, false closures, partial support, lost visibility and premature termination. Simulator truth, object IDs and native success remain evaluator-only. Geometry cannot prove semantic identity.
6. **30 — Replanning.** Return to the model at a goal boundary or when evidence contradicts the plan, progress stalls or an alternative strategy is needed. Supply the latest views, attempted motion, measured effect and remaining budget. Never retry an unchanged failed proposal indefinitely. Check cancellation, repeated failures, token reserve and timeouts with recorded or mock replies. Demonstrate recovery in both simulators through real Session and MCP. Track 2–5 calls as an efficiency hypothesis, never as a reason to skip verification.
7. **31 — Frozen evaluation.** Freeze code, prompts, tool schemas, parameters, dependencies and scoring before opening holdouts. Select unused cases by opaque ID after checking history, local runs and fixtures. Record their order and hashes. Keep evaluation inputs outside the policy. Run authorized comparisons on identical initial conditions with no demonstrations, cross-episode memory or policy tuning. Archive the manifest, summaries, decisions, commands, replays, sensor evidence, ledger and representative success and failure GIFs. Update the [report](rollout-report.md), tracker and [handoff](handoff.md).

### Acceptance criteria

| Question | Proposed gate | Required evidence |
|---|---|---|
| Can the model direct the robot? | An instruction reversal changes the first manipulation with unchanged geometry. A target shift changes placement. | Log the model decision, observed references and resulting commands. Repeat with fixed commands as a negative control. |
| Is it consistent? | Luna adaptive passes states 0–2 consecutively for each of the [five primary tasks](testing.md#capability-coverage) on one revision, 15/15 total. | Report native success per task, identity, order, release and support separately. Wine contact alone cannot establish released stability. |
| Does it transfer? | Two previously unexposed tasks, one per simulator, each 3/3. Require a distinct manipulation demand and no new controller code. | Reserve before inspection. Already discussed examples and changed colors, heights or seeds are development checks. If a backend lacks a suitable unseen case, report that gap. |
| Can it recover? | Three predeclared disturbance trials, each completed after detecting and correcting a changed condition. | Log when the evaluator perturbed the scene, sensor evidence, plan cancellation, revised decision and outcome. A safe stop passes the safety check only. |
| Is it cheaper? | Lower mean reported tokens per attempted episode than minimal on the same complete set, with at least equal native success. | Include failures. Also report tokens per success, matched successful pairs, requests, wall time, model and simulator latency. Zero successes makes cost per success undefined. No savings claim from incomplete pairs or prompt reserves. |
| Is it reproducible? | Clean Ruff, full unit/mock and relevant simulator gates, recorded action and choice replays, no unexplained baseline regression. | Keep strict mismatches visible. Scripted selections never count toward live streaks. |

### Budget and stopping rules

- **Box baseline.** The previous two attempts used 52,391 tokens. A fresh three-state gate at 57,000 per episode is authorized under the new ceiling. It starts from state 0 and stops at the first failure.
- **Proposed Step 31 ceiling.** Five primary tasks, two holdouts and one disturbance set give 24 episodes per policy. A complete three-policy Luna comparison would take 72 episodes. At a proposed 75,000 tokens per episode that is at most 5.4 million tokens. Stage the comparison, start with adaptive, and stop a failed qualifying streak early. An incomplete comparison remains inconclusive. The separate conditional SOL diagnostic adds at most one episode and 75,000 tokens within the aggregate allowance. No routine SOL comparison. Use it once after Luna passes the gate or once on the first Luna failure, on the same case.
- **Hard limits.** Preserve 40 actions, 180 seconds, one observation window and bounded reply size. Box on Box alone allows 50 actions. Check remaining episode and aggregate ceilings before every launch. Stop on exhausted budget, unapproved spend, invalid evidence or repeated unsafe proposals. Never treat silence as approval.
- **Persistent loop.** Start from this tracker and the latest evidence. Work one step at a time. For code changes run Ruff and the unit/mock gate in conda `pai`, then real offline WSL2 checks in `libero` and `mujoco_t701` as applicable. Reproduce live failures offline before editing. Keep the original failure, change one cause, test regressions and refreeze. Retire exposed holdouts after tuning. Never join streaks across revisions or run ad hoc paid retries.
- **Exit.** Mark complete only when every acceptance criterion has evidence. Otherwise record which gates remain open, the exact blocker, budget used, last verified revision and next authorized action. Continue independent offline work while a paid gate is blocked. Stop when no authorized work remains or the user stops the effort.

## Scope & Design Direction

- **Target (current stage):** Simulation-first real-time closed-loop robot control (live-watchable simulation, fast VLM loop over local 20 Hz servo, hardware-portable `EpisodeBackend` / bounded-delta `act` contract preserved).
- **Control model:** Pure GPT-GEAR bounded-delta end-effector `act` + stronger perception & memory — retire task/object-specific scripted macros (`guided_close`, `guided_release`) from `Session`.
- **Priority tracks (in parallel/interleaved after cleanup):**
  - **Track A:** Zero-shot reliability across tasks (dense depth perception, bounded observation memory, task-agnostic briefing/prompting, multi-task `pai bench`).
  - **Track C:** Real-time simulation architecture (`--live` viewer, watchdog + latency telemetry, host-portable Windows ↔ WSL2 HTTP/WS sim bridge).
- **Explicitly parked for later:**
  - Few-Shot ICL from Reference Video & Motion (keep `read_reference` clean and extensible; demo sources to be designed later).
  - Real-robot hardware backend.
  - Additional simulators (RoboDojo) — custom dual-arm MuJoCo (`t701`) is now landed and verified.

---

## Step-by-Step Plan

### Step 0 — Discard Broken WIP & Reset Baseline
- Revert uncommitted edits in `src/session/session.py` and `tests/unit/test_guided_close.py`.
- Delete untracked `configs/references/libero_object-1.json`.
- **Exit gate:** `pytest -m "unit or e2e_mock"` green, `ruff check src tests` clean, `git status` clean.

### Step 1 — Strip `guided_close` / `guided_release` Back to Pure GPT-GEAR Control
- Record **D-055** in `docs/decisions.md`: retire `guided_close` / `guided_release` in favor of pure bounded-delta `act` + perception/memory; retain all general physics/sensing fixes (D-026, D-027, D-028, D-029, D-036, D-038, D-047/D-050, D-051, `scene_gt` diagnostics).
- Remove `guided_close` / `guided_release` (~1,050 lines) from `src/session/session.py` and unregister them in `src/server/mcp_server.py`.
- Remove their handlers from `src/driver/llm_agent.py` (`TOOL_HANDLERS`) and their schema block from `src/session/reference.py` (keep `read_reference` / `text_steps` intact).
- Retire `tests/unit/test_guided_close.py` and guided-only probe scripts in `scripts/`.
- De-specialize `configs/environments/libero.yaml`: remove bowl/plate/ramekin/z≈0.90 prose from the global briefing; keep only robot, camera, and action-principle facts.
- **Exit gate:** `unit + e2e_mock` green, `ruff` clean, `tests/sim` green in WSL2.

### Step 2 — GPT-GEAR Perception & Memory Upgrades (Zero-Shot Core)
1. **Dense / Annotated Depth Maps:** Add optional colorized/annotated depth-map image delivery (via `observe` config toggle or `read_depth`) alongside RGB as MCP `ImageContent`, while keeping `read_depth(camera, region)` with `rel.*_rel_ee` + `on_robot` for numeric queries.
2. **Structured Observation History & Bounded Context Window:**
   - Replace unbounded image accumulation in `src/driver/llm_agent.py` with a sliding image window (initial frame + last `K` observations) to cap token growth and latency.
   - Upgrade `_DriverContext` into a structured observation/action memory (poses, contacts, gripper ratios, depth reads) available in context and via `status`.
3. **Task-Agnostic Zero-Shot Prompting & Compact Feedback:** Tighten driver system prompt to a clean observe → localize → bounded-delta approach → verify contact/ratio → carry → place → verify loop with compact proprio feedback.
- **Exit gate:** Unit tests for depth-image rendering, sliding-window pruning, and memory echo; WSL2 sim integration test for dense depth + `read_depth`.

### Step 3 — Real-Time Architecture & Live Viewer (`--live`)
1. **Live Viewer (`--live`):** Add `src/recording/live_viewer.py` subscribing to `Session`'s existing `EventEmitter` and `RecordingSink`:
   - `GET /` — single-file bundled HTML viewer (camera switcher, live step/budget/proprio HUD, decision timeline synced by step index).
   - `GET /video/<camera>` — MJPEG live stream.
   - `GET /events` — SSE event stream (`decisions.jsonl` events).
   - Wire `--live` and `--live-port` into `pai drive`, `pai run`, and `pai mcp`.
2. **Deterministic Watchdog & Latency Telemetry:** Enforce per-turn wall-clock timeout and hang detection with fail-closed artifact flush (`result.json` + `episode.mp4`); record per-turn `vlm_ms`, `sim_ms`, `total_ms`, and token usage.
3. **Host-Portable Sim Bridge (Windows ↔ WSL2):** Add `src/environments/remote_backend.py` + `pai sim-serve` implementing `EpisodeBackend` over localhost HTTP/WS so the sim runs in WSL2 (`libero`) while the harness/driver/viewer run cleanly on Windows (`pai`) or WSL2.
- **Exit gate:** `e2e_mock` tests for `--live` endpoints (HTML/MJPEG/SSE), remote HTTP `EpisodeBackend` round-trip, and watchdog fail-closed timeout.

### Step 4 — Multi-Task Zero-Shot Evaluation & Doc Sync
- Extend `pai bench` to aggregate **success rate, mean actions, mean tokens, mean latency (`vlm_ms`/`sim_ms`), and stop-reason breakdown** across multiple tasks.
- Run scripted offline sim probes on `libero_spatial/0`, `libero_spatial/1`, `libero_object/1`, then run zero-shot `pai bench` (`n ≥ 5` per task) to establish an honest baseline.
- Reconcile `AGENTS.md`, `docs/roadmap.md`, and `docs/control-contract.md` with the final codebase state.

### Step 6 — Driver and simulation limits
- The driver exposes single-arm helpers only for a profile containing exactly `robot0`. Other profiles use synchronized `act` with every arm ID. An empty command keeps an arm in place.
- `PAI_LLM_EPISODE_TOKENS` defaults to 500,000 input plus completion tokens per episode. `PAI_LLM_MAX_TOKENS` defaults to 4,096 completion tokens per response. Both must be positive.
- Each request reserves serialized text bytes, framing overhead and 16,384 tokens per image before allocating completion tokens. This estimate can stop a run early. Provider-specific input accounting can exceed the estimate on the last request. A missing usage report stops further calls. Inspect `driver_metrics.json` for `driver_stop_reason`, `token_limit` and reported usage.
- T701 reports remaining physics steps and ends the episode at its horizon. Task success takes precedence on the last step.
- Both stdio drivers forward simulator rendering and LIBERO config settings. The offline T701 driver test runs a synchronized action through real MCP with scripted model responses. The WSL2 T701 environment now uses MCP 1.30.0 as required by the project's MCP 1.x constraint.

## Steps 7-10 evaluation protocol

- Exercise the driver offline with scripted model responses, including a real T701 MCP subprocess. Verify deadline cancellation and policy selection.
- Step 8 used GPT-4.1-mini, seed 0, initial state 0, no reference, RGB plus wrist depth, 40 accepted actions, 180 session seconds and a 150,000-token episode budget. Keep one recent image observation. Exclude the live smoke from the benchmark.
- For Step 9 use `pai bench --env libero --tasks libero_spatial/0,libero_spatial/1,libero_object/1 --legs 5 --seed 0 --init-state-index 0 --max-model-actions 40 --max-wall-seconds 180 --depth-images` with `PAI_LLM_EPISODE_TOKENS=200000`, `PAI_LLM_IMAGE_WINDOW=1`, `--model gpt-6-luna --policy assisted` and a new `--out-root`. The larger budget allows for the conservative image reserve observed in Step 8. Luna Chat Completions uses `reasoning_effort=none` for tool calls per the [model guide](https://developers.openai.com/api/docs/models/gpt-6-luna).
- `--policy minimal` uses direct synchronized actions, raw per-arm feedback and a short prompt. `--policy assisted` adds the single-arm prompt, motion helpers, interpretation and recovery heuristics. The comparison measures the combined assistance package. Repeated runs on a fixed scene measure repeatability, not variation across initial states.

**Step 8 result.** G1 passed 122 tests with Ruff clean. G2 passed 8 LIBERO and 3 T701 tests. The single live smoke reached 8 turns and 120 physics steps with 3 depth queries. Mean model latency was 14,289.86 ms. The next prompt reserve exceeded the 94,712 tokens remaining. The session recorded `finished_by_client` with client reason `token_budget_exhausted`. Placement was incomplete. EGL reported a cleanup warning after artifact recording. No retry.

### Step 9 results — GPT-6 Luna assisted baseline

The benchmark summary (local `outputs/step9_luna/bench_summary.json`) records 0/5 on each task. Mean accepted actions were 13.2 on libero_spatial/0, 10.4 on libero_spatial/1 and 8.6 on libero_object/1. Total session time was 490.1 seconds. The 13 episodes with complete driver metrics averaged 85,022 tokens and 2.19 seconds per model call (mean of episode means). Their reported usage was 1,105,285 tokens. Transcripts for the two interrupted episodes add 12,056 reported tokens, for 1,117,341 in total.

The token guard stopped 12 episodes before another prompt could fit its conservative reserve. Of three `finished_by_client` records, object/1 leg 3 ended when the model reported the basket rim blocked access. Spatial/1 leg 4 and object/1 leg 5 ended on HTTP 400 after an observe call and two depth reads shared a turn. The driver interleaved an image message with outstanding tool replies. The offline reproduction failed before the fix. The driver now groups replies before images. Post-fix gates passed with Ruff clean, 123 unit/e2e, 9 LIBERO and 3 T701 tests. The benchmark predates that change and no paid legs were repeated.

These results measure this fixed-state harness and budget. They do not isolate model capability. The next offline priority is to calibrate the prompt reserve against recorded usage while retaining a safety margin.

### Step 11 — Three distinct scenes, three rollouts each

The Step 11 evaluation used `pai bench --env libero --three-scenes --legs 3 --policy assisted --model gpt-6-luna --seed 0 --init-state-index 0 --max-model-actions 40 --max-wall-seconds 180 --depth-images --out-root outputs/three_scenes_luna` with `PAI_LLM_EPISODE_TOKENS=250000` and `PAI_LLM_IMAGE_WINDOW=1`. Use a fresh output root for future authorized campaigns. The preset advances initial states 0, 1 and 2 independently for each scene. No reference demonstrations are supplied.

| Case | Task | Scene | Native success predicate |
|---|---|---|---|
| Bowl Pickup | `libero_spatial/0` | Tabletop | Place the black bowl between the plate and ramekin onto the plate |
| Cream Cheese to Basket | `libero_object/1` | Floor | Put the cream cheese inside the basket |
| Wine to Rack | `libero_90/27` | Kitchen Scene 4 | Put the wine bottle on the top region of the wine rack |

Offline replay of the first Step 9 bowl episode reproduced the stop at turn 12 with 90,799 tokens reported. With the revised estimate the same 12 responses allowed a scripted 13th turn. For Luna, 256x256 PNG camera images reserve 1,024 tokens each. Other sizes and models retain the 16,384 fallback. These are estimates. Lift and release feedback includes camera snapshots for visual verification. HTTP failures retain previously reported usage and a distinct driver stop reason. The changed task set, initial states, driver and limits preclude attributing success-rate differences to any single change.

**Step 11 results.** Nine rollouts (local `outputs/three_scenes_luna/bench_summary.json`) yielded 1/3 bowl, 0/3 cream cheese and 0/3 wine. The bowl placement succeeded on initial state 1 in 26 actions. Seven episodes stopped at the token guard. Luna ended the remaining unsuccessful bowl run citing occlusion. No HTTP failures occurred. Mean actions were 25.9 and reported tokens totaled 1,793,360. In the first two floor runs butter ended near the basket while cream cheese remained away. The third kitchen run lifted the bottle but stopped before release. Grasp identity and completion within budget remain unresolved.

## Transfer criteria for Steps 12-19

- Treat the three-scene campaign as development data. Use its recordings as regression fixtures only. The policy receives task instructions, configured capabilities, camera measurements and proprioception. Keep task IDs, seed-indexed poses, recorded commands, simulator object IDs and ground-truth state outside policy decisions.
- Model the requested effect separately from execution. Pick and place requires evidence of acquisition, transport and release. Pushing may require sustained contact without closing. Opening a drawer requires motion along a constrained axis. Skip irrelevant stages. If the requested effect is unsupported or evidence is missing, expose uncertainty and preserve the direct bounded-action interface.
- Derive candidate positions, clearances, units and reachability from calibration, measurements and arm limits. Use configured cameras and arm IDs. Avoid a single-arm or fixed-resolution assumption in new policy logic. Check predictions against withheld observations and scenes. Treat contacts as supporting evidence, never proof of object identity.
- Before tuning further, reserve initial states 3-5 and separate transfer probes such as `libero_object/8` (different package), `libero_goal/6` (different receptacle), `libero_goal/5` (push) and `libero_goal/0` (drawer). These are evaluation cases only. No target-specific exceptions. Keep a new holdout if any of these cases become tuning data. Evaluate label swaps, changed distractors, occlusion, missing depth and multi-arm holds offline.
- Separate trajectory reproducibility from closed-loop competence. Report replay agreement, native task success, phase denominators, invalid actions and stop reasons separately. Account for failed requests, refusals and timeouts. Compare frozen variants on identical initial states, budgets, views and model settings. Three trials per task are exploratory. A transfer claim requires independent held-out policy runs.

### Step 12 results

Current replay (local `outputs/step12_replay.json`) matched both recorded motions and outcomes in five of seven episodes. All three recent failures reproduced (bowl state 0, cream cheese state 0, rack state 2). Three of four historical successes still succeeded. Wine-to-cabinet state 1 succeeded with drift. Bowl state 0 failed with up to 30.2 mm of position drift. Both diverged on the first omitted gripper field at action 1. Diagnostic replay (local `outputs/step12_legacy.json`) changed only the handling of omitted gripper fields and reproduced both historical trajectories and successes. Initial RGB images differed by less than one intensity level on average per camera. No policy inference was performed.

Do not revert the live hold behavior on this evidence. Explicitly test opening, retaining a wide grasp, and holding an idle arm before changing gripper semantics. Historical cabinet placement is distinct from rack placement. The replay verifies execution, not the cause of model choices. See [offline replay](testing.md#offline-trajectory-regression).

### Steps 13-17 results

LIBERO initializes each gripper command once from the settled aperture and retains subsequent explicit commands across omissions. Historical replay (local `outputs/step13_gripper.json`) now matches all four successful trajectories with the default controller, up from two exact trajectory matches. Three-scene replay (local `outputs/step17_replay.json`) matches all nine recorded trajectories, including one bowl success and eight failures. This isolates an initialization defect while preserving the evidence of policy failures.

The assisted driver checks the terminal flag between actions and records usage by phase. A label supplied during a depth read is a hypothesis. Cross-view agreement, measured arm displacement and source displacement inform recovery. The driver can defer repeated closes and unverified lateral transport. Direct bounded actions remain available. These checks cannot guarantee object identity, collision-free reachability or placement.

The driver stayed frozen during [offline transfer checks](testing.md#offline-transfer-checks). The scripted probes test whether free-space motion leads to false positive evidence across different scenes. Closed-loop transfer and autonomous success rates remain unmeasured for the revised driver.

### Step 18 results

One assisted GPT-6 Luna smoke used the Step 11 settings on the tabletop bowl task, seed 0 and initial state 0. Exclude this smoke from benchmark rates. Two oversized depth windows were rejected and three reads succeeded. After closing, Luna requested repeated transport moves without remeasuring the labeled bowl. The driver recorded four uncertainty events and ended awaiting evidence. Review of the video (local `outputs/step18_luna/episode.mp4`) shows a successful pickup. The target bowl rises with the gripper as the end effector climbs about 10.8 cm from steps 140 to 180. The bowl remains held in the last frame and the plate stays empty. The driver did not verify this lift during the rollout. The predictive token guard stopped before turn 20. Transport accounted for 83,548 of 205,477 reported tokens. Replay checks the executed actions only.

### Step 19A unseen-task failure analysis

**Goal.** Pass three consecutive states on each of four tasks with one frozen policy. Preserve the two-call path for clear scenes and spend extra calls only when they can prevent a wrong grasp.

**Working hypothesis.** The main opportunity is before gripper closure. In all three failed first-exposure episodes Luna selected the wrong source. SOL subsequently selected correctly on one exposed scene with a different camera and API. Keep Luna as default. Freeze the bounded servo and contract v1.5 unless a correctly selected pair fails in execution.

| Question | Evidence available | Decision |
|---|---|---|
| Can the robot execute a correct selection? | 18/18 scripted placements, including 9/9 on exposed holdouts | Preserve these cases as motion regressions. |
| Can the model identify the target? | Luna passed 1/4 first-exposure episodes. SOL passed one exposed BBQ state. | Audit which candidates and views actually reached the model. |
| Did the camera or model cause the improvement? | Camera resolution, model, API and reasoning settings changed together. | Leave attribution open. Use matched inputs for a future comparison. |
| When should SOL run? | One check can diagnose a failure or verify one passing state. | Trigger once on the first Luna failure or after 12/12. |

#### Evidence from first exposures

The [episode ledger](evidence/luna/episodes.csv) records one native success in four episodes across three tasks and different policies. Each failure stopped its campaign. The remaining states are unobserved. All three failures reproduced offline (27 + 31 + 31 accepted actions). Replay reproduces actions, not the model's reasoning.

| Campaign / state | Selection and outcome | Tokens through transfer request | Later tokens |
|---|---|---:|---:|
| [09](evidence/luna/campaign-09.json) / 0, ketchup | D to J. Milk selected. The survey hid the basket, no raised ring was measured and J was floor. Transport interrupted. | 3,814 | 214,848 |
| [10](evidence/luna/campaign-10.json) / 0, dressing | H to G. Correct bottle and basket. Native success. | 3,719 | 0 |
| 10 / 1, dressing | E to F. Ketchup placed in basket. Luna requested status, then claimed completion. Native failure. | 3,723 | 13,647 |
| [11](evidence/luna/campaign-11.json) / 0, BBQ sauce | D to F. Ketchup placed in basket. Luna observed and ended uncertain. Native failure. | 4,005 | 11,139 |

Counts use the first two assistant requests versus all subsequent requests in the local transcripts. Later calls used 239,634 of 254,895 tokens (94.0%). Campaign 09 alone accounts for 214,848 of those later tokens. These are historical costs, not a forecast under the newer 75,000-token cap.

- **Identity.** All four preparations offered three tall candidates. The failed dressing run measured E at 146.7 mm and G at 146.4 mm. Both satisfy the side-grasp check. Tags change with the observation. Geometry filters grasp compatibility but cannot establish product identity.
- **Visibility.** Only campaign 11 used a front-camera calibration query in preparation. All four used the old 256-pixel front view. The new 512 view and revised survey are plausible improvements. Luna has no live result on the new view. SOL passed one case with it. A projected center can still be obscured.
- **Execution.** Correct scripted selections passed 9/9 on the exposed tasks. The [sim fixtures](../tests/sim/test_libero_via_mcp.py) choose nearest regions using known pixels and check the presence of front crops. They do not test Luna's choice or prove every crop is correctly associated.
- **Recovery.** Both wrong-bottle placements consumed 31/40 actions, leaving nine. The successful dressing run needed 29. A complete second attempt is unlikely to fit. The authoritative native result correctly rejected the false completion claim.

#### Implementation sequence

Complete one row at a time. Record the outcome and any regression in the tracker. The criteria below are proposed gates for the next revision.

| Order | Work and location | Evidence required to advance |
|---|---|---|
| 1. Establish a baseline | In [driver telemetry](../src/driver/llm_agent.py) and [bench summaries](../src/cli/main.py), join observation step, visible letters, camera sizes, measured geometry, chosen pair, failure stage, native outcome and per-phase usage. | Reconcile all four Luna exposures and the SOL baseline with the ledger. Mark missing evidence unknown. Separate launch failures from executed episodes. |
| 2. Check visibility | In [grounding](../src/driver/grounding.py), verify projected crops against same-step depth, field of view and occlusion. Reject stale associations after motion. | Review all nine exposed task/state pairs. Require correct source and destination coverage within one refresh in each case and zero incorrect associations marked usable. Count abstentions. |
| 3. Improve selection | In [the assisted driver](../src/driver/llm_agent.py), replace automatic commitment when multiple candidates fit. Request a visible distinguishing cue and the strongest alternative in the existing selection call. | Mock clear, ambiguous and contradictory cases. Clear scenes retain two calls. Ambiguous scenes never close without supporting evidence. One extra view at most, followed by fresh localization or an explicit stop. |
| 4. Bound recovery | In [recovery](../src/driver/recovery.py) and the driver, check native status after release and compare remaining budgets with measured costs for the grasp strategy. | No unsupported success claims, retries that cannot fit, or repeated unchanged observations. Test honest failure, stale views, insufficient headroom and success on first placement. |
| 5. Freeze and verify | Run [the test ladder](testing.md) and record commit, configuration, prompts and model settings before opening a fresh scene. | Ruff clean, all existing 170 unit/mock and 43 LIBERO checks plus new tests green. Run the three T701 baseline checks if shared interfaces change. Only then consider paid verification. |

**How to diagnose the next failure**

- If the target is missing, clipped or hidden, fix view selection or projection first. An incorrect association must never be treated as a model identification error.
- If both candidates are visible and correctly associated, compare the requested cue with the chosen object. Test shuffled letters, near-equal heights, distracting text, objects without text and spatial instructions. Use task IDs, known pixels and simulator identities only for offline scoring.
- If the source and destination are correct, trace contact, lift, carry, release and the native predicate in order. Reproduce the earliest failing stage in simulation before editing control code.
- If there is too little evidence, abstain and log why. Abstentions count as failed episodes during acceptance. A client finish cannot override the native result.

#### Cost and model comparison

Before any paid call, test the actual first and second request shapes offline with the [prompt reserve calculation](../src/driver/llm_agent.py). Include tools, text, images and completion headroom. Log the estimated reserve separately from billed usage. Five fallback images alone reserve 81,920 tokens for SOL. Do not weaken the guard to make a request fit.

Luna runs first with 75,000 tokens per episode. Run SOL once with 150,000 tokens on the first failed Luna state, or on holdout state 0 after a clean streak. Infrastructure failures interrupt the campaign. SOL cannot rescue a Luna streak. Both use 512 front and 256 overhead and wrist images. The one diagnostic tests whether SOL can complete that state under its own budget.

The [completed LIBERO gate](verification-19i.md) brought the campaign to 51 paid episodes and 1,912,133 reported tokens. [T701-HT sorting](verification-20.md) used all three additional slots and 60,351 of the 225,000-token limit. Episodes 28–54 together used 185,109 of the 1,275,000-token allowance. The [Box on Box gate](testing.md#step-23-box-on-box-protocol) has a separate approval.

#### Frozen acceptance protocol

1. Pre-register an unused transfer task before viewing its scene. Prefer a different scene family with non-text cues. Check references, test fixtures and run inventory. Exclude the exposed object-suite tasks 4, 2 and 3.
2. Record the commit, configuration fingerprint, prompt hash, model, API, reasoning setting and budgets. Keep seed 0, states 0/1/2 per task, no demonstrations, one recent image window, 40 actions and 180 seconds. Use a new output root and `--require-streak --legs 3`.
3. Run the holdout first, then bowl, cream cheese and wine. Stop at the first failure. Preserve the failed run, reproduce it offline and retire any holdout used for tuning. Never combine partial streaks across revisions.
4. Require **12/12 native successes on one revision**, zero wrong-object closures and zero false success claims. Review release separately, including early native termination. Report every attempted state, abstentions, median tokens per success, total spend, worst recovery cost and latency. Compare like-for-like cases only.
5. Preserve the [dated Luna report](rollout-report.md), add a new results table and GIFs, then proceed to the new simulated reBot T701 task only after acceptance. Four tasks establish repeatability within that sample. Broader generalization remains a separate question.

### SOL baseline before Step 19A implementation

[Rollout GIF](evidence/sol/bbq-state-0.gif) and [benchmark summary](evidence/sol/bbq-state-0.json). GPT-6.1 SOL passed `libero_object/3` at seed 0, state 0. It chose G (BBQ sauce) and F (basket), released the bottle and reached native task completion in 34 actions, two model calls, 4,320 tokens and 27.536 seconds. Local replay matched all 34 actions and native success. One exposed case gives no evidence of a fresh streak.

The only runtime change was SOL API compatibility. Use Responses with low reasoning effort and stateless input. Luna remains the default. The 75,000-token guard blocked one launch before inference and Chat Completions rejected two launches before any model response. All three recorded zero tokens and zero actions. The completed episode used the 150,000-token ceiling because five fallback image reserves alone total 81,920. Keep the 40-action, 180-second limits and one recent observation. No Step 19A selection or motion changes were applied.

Campaign 11 used Luna, Chat Completions and a 256-pixel front view. SOL used a 512-pixel view. The different results cannot establish which model is better. Keep this separate from the historical 22 Luna episodes. Paid usage now totals 23/24 episodes and 1,763,759 reported rollout tokens. Ruff clean, 170 unit/mock, one LIBERO interface test and the scripted BBQ state 0 passed.

### Step 19 evaluation history

The following notes describe the state of the project at each attempt. Their remaining budgets and task reservations are historical. The [campaign report](rollout-report.md) lists the later results.

The original protocol was to freeze the policy for one campaign on `libero_spatial/0`, `libero_object/1`, `libero_90/27` and held-out `libero_object/4`, in that order. No demonstrations. Require three consecutive native successes on initial states 0, 1 and 2 per task at seed 0. The held-out task did not appear in the archived run results or the Step 17 test matrix. Use `pai bench --env libero --tasks libero_spatial/0,libero_object/1,libero_90/27,libero_object/4 --require-streak --legs 3 --model gpt-6-luna --policy assisted --seed 0 --init-state-index 0 --max-model-actions 40 --max-wall-seconds 180 --depth-images --out-root outputs/streak_luna_01` with `PAI_LLM_EPISODE_TOKENS=250000` and `PAI_LLM_IMAGE_WINDOW=1`. Each passing campaign requires 12 successful episodes with the same policy. Stop on failure, replay offline and use a fresh output root for the next revision. The revised ceiling is 24 paid episodes and 6M budgeted tokens across campaigns.

[Attempt 01](evidence/luna/campaign-01.json) failed on the first state after an empty closure. 220,354 tokens in 30 turns (7,345 per turn, compared with 10,815 over 19 turns for Step 18). The episode cost in tokens increased despite the smaller requests. Replay (local `outputs/streak_luna_01/replay.json`) matched all 12 accepted actions. An off-center depth window mixed the rim with nearby surfaces. A new regression uses those two initial depth windows and measured geometry to complete a scripted placement. Keep this separate from autonomous success.

Attempts [02](evidence/luna/campaign-02.json) and [03](evidence/luna/campaign-03.json) chose furniture and a distractor respectively. Offline replay matched both. The assisted driver now presents current RGB crops with lettered regions and estimates bracketing pairs in image space. The bounded context retains four recent tool exchanges and a fresh memory summary. [Attempt 04](evidence/luna/campaign-04.json) completed the three bowl states using 17,183 reported tokens in total. The first floor attempt selected a can. Replay matched all 19 actions. Further changes cover small and overlapping regions, elevated containers, free-hand surveys, side entry and explicitly selected inclined surfaces.

For the next frozen campaign, order the tasks as kitchen, floor, tabletop, then holdout to detect costly failures earlier. The three successful bowl runs remain attributed to their original revision. The pass criterion is a fresh 12/12 on one revision. An episode ends immediately on native simulator success, including when the target first contacts the destination while gripped. Record these cases separately from verified releases.

[Attempt 05](evidence/luna/campaign-05.json) stopped on the first kitchen episode. The initial source measurement included the gripper. The policy changed candidates instead of clearing the view. Offline replay (local `outputs/streak_luna_05/replay.json`) matched 13 accepted actions. The next assisted revision uses a short visual selection prompt before manipulation, a one-time survey suggestion on occlusion and a same-pair retry suggestion for an explicitly inclined target. The nine scripted selections reached the native goal across the development states after correcting one clipping warning on a well-supported ring.

[Attempt 06](evidence/luna/campaign-06.json) picked the short distractor, with 17 actions reproduced (local `outputs/streak_luna_06/replay.json`). A new preparation step chooses top or side grasp from the front view, surveys for side entry, and checks up to eight candidate windows while preserving depth budget for corrections. [Attempt 07](evidence/luna/campaign-07.json) succeeded on rack state 0. In state 1 the gripper carried the bottle toward a narrow edge crop. Replay (local `outputs/streak_luna_07/replay.json`) matched 39 actions. Suppress embedded edge features when a wider region is available and flag narrow inclined destinations. Preparation and transfer are driver-only tools. They obtain measurements via MCP and honor session budgets.


[Attempt 08](evidence/luna/campaign-08.json) averaged 5,969 tokens per successful kitchen episode. On the floor Luna placed butter in the basket. Replay (local `outputs/streak_luna_08/replay.json`) matched all 31 actions. The next revision inspects similarly thin candidates from behind, refreshes overhead letters, and presents a rotated wrist detail when the candidate can be matched. The scripted test checks that association separately from the native result. Nine approved episodes remain, so report per-task streaks separately from the single-revision 12/12 gate.

[Attempt 09](evidence/luna/campaign-09.json) completed all three floor placements at 3,698 reported tokens per episode. The held-out ketchup task failed after the survey hid the basket. The model targeted milk and an empty floor patch. Replay (local `outputs/streak_luna_09/replay.json`) matched 27 actions. This task is now development data. Reserve `libero_object/2` as the next unseen task, selected by unused task index before inspecting its scene. Five approved episodes remain. Use a 75,000-token ceiling per episode to limit recovery costs.

[Attempt 10](evidence/luna/campaign-10.json) passed state 0. In state 1 Luna placed ketchup instead of dressing and called finish. Native failure stands. Replay (local `outputs/streak_luna_10/replay.json`) matched 31 actions. The driver now projects measured overhead centers into front crops using one same-step calibration query. A container survey retreats from the workspace, a flat floor fails the destination check, and a fitted rim supplies the placement center. Record the next unused task index `libero_object/3` before any evaluation. Three approved episodes remain, 1,744,295 reported tokens used.

[Attempt 11](evidence/luna/campaign-11.json) placed ketchup instead of BBQ sauce. The model acknowledged uncertainty. Replay (local `outputs/streak_luna_11/replay.json`) matched all 31 actions. The front camera now renders at 512 square with independent per-camera dimensions. Wrist and overhead remain 256. The labels are readable and all three scripted BBQ placements passed. This does not verify live identification. Two episodes remain, insufficient for three consecutive unseen successes. The three sample streaks belong to different revisions. Keep the new T701 task pending until the LIBERO gate passes.


Camera regression gate: 18/18 scripted placements and 25/25 other LIBERO checks passed across targeted runs. The contact test initially clipped its depth query at pixel 255. Its rerun passed with the configured front frame bound and the same orientation assertions. No paid episode has evaluated the new 512 front camera.
