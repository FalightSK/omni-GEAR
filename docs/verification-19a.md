# Step 19A | Tomato sauce to basket

18 December 2026. **Acceptance failed on the first state.** The [frozen launch](testing.md#step-19a-preregistration) used revision `4b27cac`, seed 0 and state 0 of `libero_object/5`. This was a previously unused task in a familiar suite. Luna stopped the streak. SOL ran once on that state. States 1 and 2 and all three sample tasks were unattempted on this revision.

| Model | Native | Actions | Tokens through selection + later | Wall time | Mean model / sim latency |
|---|---:|---:|---:|---:|---:|
| [Luna](evidence/19a/luna-and-check.json) | 0/1 | 3 | 3,297 + 2,752 | 9.051 s | 2,166 / 496 ms |
| [SOL diagnostic](evidence/19a/sol.json) | 0/1 | 3 | 3,495 + 5,099 | 14.890 s | 3,094 / 471 ms |

Both clients finished honestly after a rejected request. Each used 30 native steps for camera positioning, zero post-selection actions, zero grasp attempts and zero releases. Neither retried. Median tokens per success is undefined. The campaign used 14,643 of 1,050,000 additional tokens. Including [Step 19](rollout-report.md) and the [SOL baseline](plan.md#sol-baseline-before-step-19a-implementation), 25 of 36 episodes have used 1,778,402 reported tokens. Eleven episodes cannot cover a fresh 12-run streak plus one SOL diagnostic.

## Selected rollouts

| Luna, overhead grasp preparation | SOL, side grasp preparation |
|---|---|
| ![Luna positions the camera and stops](evidence/19a/luna.gif) | ![SOL surveys the scene and stops](evidence/19a/sol.gif) |

**Luna** requested I to J. Its prepared view contained only two measured candidates, E and I, both tall. No front visibility checks were recorded for that view. Destination J failed the container test. The source identity remains unconfirmed.

**SOL** requested H to G. The driver marked G as a raised ring and H as visible. SOL described a tomato label and silver lid. H measured 79.7 mm, below the 100 mm tall threshold. Because D and F were tall, the side-grasp validation rejected H before closure. The description alone cannot establish identity or prove that the grasp would have worked.

Both runs used the same system prompt digest, front resolution 512 and overhead and wrist resolution 256. The selected views differed. These two attempts cannot rank the models. Offline replay matched all six actions with zero position or gripper error, no contact differences and maximum rotation error below 0.000003 degrees. Replay verifies motion only.

## Offline work proposed after the failure

1. Reproduce both preparation paths on this now-exposed task. Require a measured container and a current source view before offering transfer. Refresh an incomplete view once within budget.
2. Evaluate grasp feasibility independently of semantic identity. Test short cylinders, flat packages and tall distractors around the height boundary. Preserve the selected physical target through any change in grasp strategy.
3. Recheck the 18 scripted placements and all negative controls. Reserve another unseen task before a new authorized gate. The new T701 task remains pending.

Ruff passed. The fast gate passed 180 tests. Across targeted runs 43 LIBERO checks passed, including the cream cheese regression after the preview fix, and three existing T701 tests passed. Scripted source coverage does not independently validate every distractor association.

## Step 19B follow-up

[Step 19B offline checks](testing.md#step-19b-offline-transfer-checks) passed all 21 scripted placements across seven tasks, plus two additional tests on the original failed state. The live check follows below.

With scripted choices the robot used a top grasp on all three tomato sauce states. On state 0 it succeeded with both initial suggestions and recovered from an artificially cropped basket with one wider depth check. During development a wrist preview aimed at a distractor consumed the remaining action margin. A separate thin-package option now requests that view. The test supplies this option for cream cheese. All transfers retained the 40-action ceiling.

Across targeted runs Ruff passed, 183 unit/mock tests passed, 48 LIBERO tests passed and 3 T701 baseline tests passed. These include 21 distinct scripted task/state pairs, 2 additional transfer scenarios and 25 other LIBERO tests. The offline phase used no inference. A new supervised budget decision is needed before a complete 12-plus-one evaluation.

## Step 19B live check

Revision `634a7a4`, exposed `libero_object/5`, seed 0, initial state 0. Both models received the same prepared candidates. Each had 40 actions and 180 seconds. The Luna cap was 75,000 tokens and SOL had 150,000. Only the first Luna failure triggered SOL.

| Model and evidence | Native result | Actions | Seconds | Tokens | Releases |
|---|---|---:|---:|---:|---:|
| [GPT-6 Luna](evidence/19b/luna.json) | Failed | 3 | 10.894 | 5,444 | 0 |
| [GPT-6.1 SOL](evidence/19b/sol.json) | Passed | 39 | 27.341 | 3,529 | 1 |

| Luna stopped after surveying | SOL placed the can |
|---|---|
| ![Luna survey](evidence/19b/luna.gif) | ![SOL pickup and placement](evidence/19b/sol.gif) |

Luna selected I and basket G twice. I had no verified front projection. The extra inspection did not resolve identity, so the driver stopped before closure. Offline replay matched all three actions with no contact differences. SOL selected H and G using the silver lid and tomato label. The planner kept H and switched from side to top. Native success followed release. EGL cleanup warnings appeared after recording, with both native results and identities available.

The two episodes used 8,973 tokens, bringing cumulative usage to 27 of 36 episodes and 1,787,375 reported tokens. This single diagnostic does not count toward Luna's streak. The next offline check should examine how unverified letters are presented during selection and inspection.
