# Adaptive manipulation trials

The opt-in driver turns explicit model choices into bounded MCP actions. Keep development trials separate from the frozen comparison. The [ledger](evidence/paid-episodes.csv) includes failures.

## Development after the first model-directed skills

Revision `e8db5e6`, Luna, seed 0 and state 0. Each case had 75,000 total tokens, a 4,096-token reply bound, 180 seconds, one image observation and 40 actions (50 for the stack). All 18 scripted trials passed, including three known milk states. Luna independently completed **1/5** at a cost of 106,448 tokens.

| Task and receipt | Calls | Actions | Tokens | Outcome |
|---|---:|---:|---:|---|
| [Box on Box](evidence/27/dev27_box/bench_summary.json) | 7 | 30 | 16,174 | Submitted just the first pair. Transport stalled, later picks required an open hand and the budget guard stopped the run. |
| [Bowl Pickup](evidence/27/dev27_bowl/bench_summary.json) | 7 | 0 | 16,402 | Twice chose a bowl inconsistent with the supplied bracketing objects. Motion was withheld. |
| [Sort Pads](evidence/27/dev27_sort/bench_summary.json) | 10 | 40 | 22,082 | Requested sequential moves, then one pair at a time. Exhausted the action budget. |
| [Wine to Rack](evidence/27/dev27_wine/bench_summary.json) | 15 | 4 | 33,869 | Repeated the initial inspection after the objects had already been measured. |
| [Cream Cheese to Basket](evidence/27/dev27_cheese/bench_summary.json) | 8 | 35 | 17,921 | Native task passed after release. |

[Replaying the recorded choices](evidence/27/reproduction.json) generated all 109 accepted commands again, with identical action hashes, decisions consumed and outcomes. Independent command replay matched each moving episode. The [stationary check](evidence/27/dev27_bowl/replay.json) matched the eight depth reads and differed slightly on the wrist image. It remains a strict replay failure.

![First adaptive stack attempt stops without establishing a base](evidence/27/transport-stop.gif)

The model used a direct open command after transport stalled. The simulator still measured the cube center 98.5 mm above the table when the episode ended. The base never qualified. Phase counters alone can miss an opening issued through direct control.

These trials distinguish physical feasibility from the model's ability to express and repair a plan. Next steps include checking path feasibility before motion, monitoring the load, showing only valid next decisions and returning specific evidence when a goal needs revision.


## Route planning and calibrated depth

The driver evaluates a short relative motion against the latest pose, gripper ratio and floor. It compares direct movement, detours and a lift. A changed support, expired goal or insufficient evidence interrupts the request. Before carrying a load, overhead measurements and local wrist checks constrain transit height. Each synchronized action is still validated by MCP. A sparse camera survey cannot rule out every hidden obstacle or certify whole-arm collision avoidance.

The first T701 preflight stopped on a gripper in the overhead view. The wrist now samples the nearby gap. A one-pixel read also exposed an inconsistent right and bottom boundary in the depth backend. Both simulators now include the final pixel. The first package trial reserved three depth reads after the route check and ran out of allowance. Reserving one required grasp read allowed the same scene to finish with 22 reads in total. The ceiling remains 24.

The [planner tests](../tests/unit/test_planning.py) cover left and right bypasses, vertical clearance, missing evidence, an unreachable goal, arm interference and rotation limits. The [real simulator tests](../tests/sim/test_adaptive_control.py) use scripted choices and no provider calls. This stage measures feasibility and interruption, independently of the model's decision quality.


## Preregistered recovery check

[Moving pads](../configs/tasks/regression/shifted_pads.yaml) uses the ordinary Sort Pads instruction and starting geometry. In states 0, 1 and 2 a controlled external motion shifts the right pad by +40 mm along world X, the left by ?40 mm, and both respectively. Motion begins at native step 241 and ends at 320 independently of the robot's actions. Seed 0, 40 actions, 180 seconds, 24 depth reads, 75,000 tokens and one observation window. The time and offsets are confined to the simulation and evaluator.

Require a sensor-based interruption, a new model decision from the updated image, and the original native stability, contact and containment criteria at the shifted locations. Reuse the original sequence as a negative control. A stop alone demonstrates detection. Count each state once in order on the final frozen model revision. This condition tests recovery and does not count as another unseen task.


## Physical evidence and negative controls

The [18 scripted programs](evidence/29/offline.json) retained their native results. Neither the first closure nor a color patch alone establishes a lift. A top surface sampled from the calibrated wrist image confirmed the expected elevation in two different observations for each of the six cube placements. This is visual consistency. Full containment and contact remain independent evaluator checks. On all three wine episodes the monitor recorded an uncertain release and uncertain persistence.

The [fixed commands](evidence/29/nominal-commands.json) passed the original three scenes and failed all three moving-pad scenes. The [monitor](evidence/29/controls.json) correctly identified which destinations changed and interrupted each plan before transport. Those three safety stops are failures under the native predicate. A policy must still reobserve, revise its goal and complete the task to claim recovery.


## Replanning exercises

With scripted model replies and the real simulator, the [three loaded-hand revisions](evidence/30/scripted-recovery.json) passed in 37, 35 and 37 actions. Each used all 24 depth reads. In the first development run the stand-in incorrectly reused old labels on the third scene. The crossed proposal stopped at action 20. The revised test uses the actual labels in the second image. The two-arm controller received no timing, layout or identity fields.

The [LIBERO exercise](evidence/30/scripted-reselection.json) replayed the unsuccessful bowl choice at the selection stage. Zero actions preceded the corrected pair. Both sets use supplied decisions. A new live run is required to evaluate Luna's decisions.


## Live decisions after interruption

Revision `b8d2046`, Luna, same state-zero limits. **4/6** at 21,432 tokens. All [six decision replays](evidence/30/reproduction.json) matched, including both failures. The independent command replays matched each result.

| Task and receipt | Calls | Actions | Tokens | Observation |
|---|---:|---:|---:|---|
| [Box on Box](evidence/30/dev30_box/bench_summary.json) | 1 | 45 | 1,300 | Chose the correct order. Two releases and stable support. |
| [Bowl Pickup](evidence/30/dev30_bowl/bench_summary.json) | 3 | 0 | 4,849 | Corrected the middle letter, then changed the intended top grasp to an infeasible side grasp. |
| [Moving pad](evidence/30/dev30_drift/bench_summary.json) | 2 | 37 | 3,381 | Detected the shift, requested new destinations and placed both loads without a second grasp. |
| [Sort Pads](evidence/30/dev30_sort/bench_summary.json) | 1 | 37 | 1,347 | Both cubes supported after opening. |
| [Wine to Rack](evidence/30/dev30_wine/bench_summary.json) | 3 | 37 | 5,265 | Confirmed an inclined goal after measurement. Native success before release. |
| [Cream Cheese to Basket](evidence/30/dev30_cheese/bench_summary.json) | 3 | 7 | 5,290 | Chose the correct package and basket twice but gave an unrelated spatial constraint. No closure. |

![Luna revises both placement targets when a pad shifts](evidence/30/moving-pad.gif)

The clip is sampled at five actions per second. The moving pad appears in the overhead panel. This is a single development episode.


## One decision per measurement

Revision `c2cd091` exposed explicit spatial relations only when requested. A chosen grasp could change only after a measurement ruled it out. Repeating the three known LIBERO cases at state 0 produced **2/3** for 12,923 tokens. [All eight replies](evidence/30d/reproduction.json) reproduced all 52 accepted actions and the same stop reasons. Strict command replays passed 3/3.

| Task and receipt | Calls | Actions | Tokens | Outcome |
|---|---:|---:|---:|---|
| [Bowl Pickup](evidence/30d/dev30d_bowl/bench_summary.json) | 2 | 21 | 2,633 | Chose E between A and H and placed it on H. Native success. |
| [Cream Cheese to Basket](evidence/30d/dev30d_cheese/bench_summary.json) | 3 | 28 | 5,137 | Requested another comparison. Native success after placing F on E. |
| [Wine to Rack](evidence/30d/dev30d_wine/bench_summary.json) | 3 | 3 | 5,153 | Chose a container survey. A tall candidate had conflicting depth. Both proposed sources failed front correspondence. Stopped before contact. |

The initial support guess had determined how an empty hand moved to reveal the source. It also restricted destination verification to containers. The revised side approach first clears the overhead view laterally. The model then identifies the receiving surface using the measured shapes. A late container choice still requires front correspondence and a measured rim. The failure remains in the ledger.


## Choosing a camera view from depth

Always moving the hand sideways exposed the sloped support in three scripted wine states, but **0/3** known milk states passed under the same rule. The arm occluded the old destination in two states. In the third, moving the arm changed the visible regions, so the earlier source letter no longer described the intended tall item. These were offline regression failures before the first frozen evaluation.

The revised survey checks at most two broad current regions with spare depth reads. A visible rim favors a retreat. A measured incline favors lateral clearance. Ambiguous readings preserve the initial hypothesis. Either move expires all letters and depth measurements. The model still selects the source, destination and support type from the new view. Both variants retain the 24-read limit.


The [camera survey evidence](evidence/31/surveys.json) includes all three failures, the three restored milk cases, the three wine states and the original conflicting support hypothesis followed by a corrected decision. The revised views passed 7/7 scripted checks. None count toward a live streak.
