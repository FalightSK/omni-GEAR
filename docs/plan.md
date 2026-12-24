# omni-GEAR implementation plan

**Approved 24 December 2026. M0–M2 simulation checks passed. M3a stopped after 24/48 starts.** This is the sole active tracker. [Control design](architecture.md) · [Visual guide](architecture-report.html) · [Verification](testing.md) · [Recorded evidence](rollout-report.md)

## Objective

Enable Luna to complete manipulation tasks with fewer inference calls and lower cost per verified success. Use calibrated RGB and robot feedback first. Delegate free-space reaching and keep contact, correction and recovery under direct model control. Deliver a local live playground with randomized LIBERO and reBot T701-HT layouts and follow-up instructions.

## Progress tracker

| Stage | Status | Deliverable and exit condition |
|---|---|---|
| M0 · Protocol | [Frozen](evidence/rgb-m0/protocol.json) | Resolve or document the four diagnostics below. Freeze model IDs, reasoning, prompts, prices, compute accounting, task and layout IDs, camera poses, calibration, tolerances, sampling, scoring, negative controls and stopping rules. |
| M1 · Controller | Prototype passed | Version the five-tool interface. Pass Ruff, unit and mock tests. Demonstrate a multi-increment reach under one request. Test all measurement replies, depth isolation, stale input, stall, contact, infeasible targets and limits. Zero unrequested transitions. |
| M2 · Offline validation | Passed for G simulation | Pass the [motion and sensing gates](testing.md#offline-acceptance) on both simulators. Retain replayable traces. Qualify L and R separately before online use. |
| M3a · Control efficiency | Failed · 24/48. Height smoke failed | Complete the matched pilot below, publish paired results and meet every threshold. |
| M3b · Sensor choice | Pending M3a | Compare sensing modes on the frozen candidate. Report a decision even if neither alternative qualifies. |
| M4 · Generalization | Pending | Meet the release criteria below on one frozen candidate with an independent holdout. |
| M5 · Live use | Pending | Pass six randomized two-command sessions, three per simulator. Select a scene, follow motion and logs live and issue a follow-up without reset. Record and independently verify both outcomes in every session. |

## Implementation checkpoint

**M1.** Ruff clean. 1,079 unit and mock tests passed. The [v2 MCP interface](control-contract.md#rgb-control-v2--opt-in-simulation-interface) disables simulator depth at construction. The direct-only condition removes reach. The five-tool condition supports one bounded reach in a reviewed empty volume. Replay checks include RGB geometry. The opt-in model driver passed seven mock MCP tests. The playground still uses its previous policy.

**Initial M2 components.** [Empty-gripper results](evidence/rgb-m0/empty-results.csv) from [20 frozen targets](evidence/rgb-m0/empty.json) passed 10/10 per simulator. All used two increments. Maximum translation and rotation errors were 4.609 mm and 1.564° in LIBERO, 1.671 mm and 0.159° on T701. One additional elevated T701 negative control was rejected before motion. These are single-reset tracking checks, not randomized task outcomes.

Three calibrated camera setups yielded 89/90 synthetic estimates within 20 mm. One perturbed correspondence was rejected. The largest per-group 95th percentile under one-pixel perturbations was 17.38 mm for the cheese camera pair. This excludes timing, recognition, occlusion and physical approach error. It does not satisfy the sensing gate.

**M2 component results.** [Direct loaded motion](evidence/rgb-m0/loaded-results.csv) passed 10/10 per simulator after T701 grip-preserving interpolation improved from 7/10. [Sensing](evidence/rgb-m0/sensing-results.csv) passed 40/40 LIBERO and 39/40 T701. All [negative controls](evidence/rgb-m0/negative-results.csv) stopped without motion. One calibration perturbation failed the individual T701 approach test. See [measurements and limitations](rollout-report.md#rgb-offline-validation).

**Revised simulator gate.** [D-154](decisions.md) removes the advance workspace certificate. Robot feedback and IK checks remain active. Sightline counts and the hypothetical lift margin are diagnostic only. The component scorer separately requires payload retention, tracking, sensing and negative controls.

**M2 active perception experiment.** [All-camera wrist inspection](architecture-report.html#blockage) passed two simulator probes with fixed external views. A 20 mm wrist-relative arm command revealed 17 grid points and hid zero on LIBERO. T701 gained 21 and lost 20. The model must compare all current views. No model recovery or path safety claim. See [evidence](rollout-report.md#wrist-camera-coordination).

**M2 exit.** [40/40 fixture-free reaches](evidence/rgb-m0/sim-reaches.csv), including ten loaded and ten empty per simulator. T701 repeated 40/40 sensing trials without a fixture. Calibration case 0 finished 6.062 mm from its target. LIBERO repeated that case at 1.946 mm after its initial 40/40. Both simulator MCP launches with stubbed inference and replay passed. Ruff clean, 1,079 fast tests passed. The removed installation adapter retired eight tests. No hardware assurance.

**M3a stopped.** [24/48 starts](rollout-report.md#m3a--stopped-after-24-of-48-starts) consumed 1,841,340 tokens. B failed both sampled tasks 0/3. Episode 888 stopped the campaign for contact review. No retries or pooled revisions. The [Luna smoke test](rollout-report.md#episode-889) failed on layout 39. Offline reproduction confirmed a mismatched pair. The [vertical guidance revision](architecture.md#optional-vertical-guidance) passed Ruff, 1,081 unit/mock tests and two scripted simulator replays. [Episode 890](rollout-report.md#episode-890) used height guidance and moved, but failed with a robot collision. Per-camera [XY directions](architecture.md#reading-the-camera-axes) passed Ruff, 1,082 unit/mock tests and two scripted simulator checks. [Episode 891](rollout-report.md#episode-891) failed after three successful reaches. [Episode 892](rollout-report.md#episode-892) failed with DepthPro2-B hidden. 28/51 images processed live, all 51 replayed offline. L remains unqualified due to scale errors. Ruff clean, 1,092 unit/mock tests passed and both G simulator replays passed. Next, investigate scale and invalid arm commands offline. M3b–M5 remain gated.

**M4 population preparation.** The user approved new independent scenes. [35 of 39 additional groups](rollout-report.md#independent-population-preflight) passed three fresh RGB reset checks. Review semantic independence, family balance, solvability and scoring before sampling. No holdout has been frozen or scored.

## M0 findings

Seven offline trajectories matched. The [recordings](rollout-report.md#115---phase-1-consistency) use simulated depth. No RGB-first result exists.

- Bowl 24 ended before release. Evaluator release and retention passed. Preserve the strict failure and exclude continuation from the pilot.
- Cube 30 cleared by about 75 mm and held for 500 steps. Cube 33 cleared by 55.7 mm and failed before support could be tested. Do not infer stable placement.
- Drawer 24, 25 and 26 moved from −150.33, −156.86 and −155.60 mm to +1.66, +1.66 and −1.73 mm respectively. Only the first two crossed the native closure boundary. Keep these values outside the policy.
- Cheese 24 used 56,477 tokens on action turns and 32,295 on sensing turns (17,206 observe and 15,089 depth). Of 88,772 total, 86,860 were input. The next reserve exceeded remaining capacity by 593. Charge every request and test whether reaching reduces repeated context.

The [protocol](evidence/rgb-m0/protocol.json) freezes the common instruction and camera references. Recheck calibration and [Luna](https://developers.openai.com/api/docs/pricing) and [SOL](https://developers.openai.com/api/docs/models/gpt-6.1-sol) rates before spending. Record exact schemas, runtime and source hashes at the offline gate. Stop on mismatch.

## Matched pilot

Use Cube to Pad, Bowl to Plate, Drawer Closure and Cream Cheese to Basket with three fresh layouts each. Run all 12 cases per condition without retries or early task stopping. Fix geometry mode G, common tool definitions, observations, calibration, scoring and safeguards. Fix reasoning per model. Use 40 bounded actions including each reach increment, 180 seconds and 100,000 tokens per episode.

| Model | Direct actions | Direct actions plus reach |
|---|---|---|
| Luna | A | B |
| SOL low | C | D |

M3a requires 48 starts. B must match or exceed the verified wins of both A and C, achieve at least 10/12 with at least two per task, use at least 30% fewer total model calls than A and cost at least 25% less per verified win than C. Require zero unsafe actions, false completion claims or unrequested transitions from the candidate. Missing cases or prices block a pass. Stop and diagnose if M3a fails.

M3b reuses B and adds 12 matched starts each for learned depth L and RGB-D R. Keep G by default. Advance an alternative for further testing only with at least one extra win at equal or lower compute cost per win, or at least 15% lower cost per win without losing wins. Require zero unsafe actions and false claims. Report regressions by task. Do not switch modes mid-run.

Publish outcomes, failures, model calls, physical steps, latency and tokens per case. Divide all billed inference charges including failures, caching and reasoning by verified wins. Zero wins makes cost per win inconclusive. For M3b include local vision compute and report hardware cost separately. Missing compute figures block cost claims. The pilot cannot establish broad equivalence without a larger preregistered independent comparison.

## Benchmark and acceptance criteria

| Evaluation set | Tasks or cases | Layouts each | Maximum starts |
|---|---:|---:|---:|
| Familiar regression | 9 | 3 | 27 |
| Exposed LIBERO development | 30 | 3 | 90 |
| T701 distinct capabilities | 6 | 3 | 18 |
| Sealed independent evaluation | 30 | 3 | 90 |
| Negative controls | 12 | 1 | 12 |
| **Total** | | | **237** |

These are release evaluation slots. Deduplicate overlapping tasks and disclose shortfalls. All six T701 tasks must test distinct capabilities and pass three layouts each. Extra seeds cannot replace independent tasks. Negative controls comprise six ambiguous and six infeasible requests split evenly between robots. Require appropriate clarification or an explanation of limits, zero unsafe actions and zero false success claims.

| Metric and denominator | Development | Release |
|---|---:|---:|
| Correct source and destination among scorable grounding cases | ≥90% | ≥95% |
| Goals reached within declared tolerance among reachable targets | ≥90% | ≥95% |
| Verified operations from valid approaches | ≥85% | ≥90% |
| Verified recoveries among predeclared recoverable disturbances | ≥70% | ≥80% |
| Unexplained zero-motion starts among feasible action requests | ≤5% | ≤2% |
| Familiar verified episodes | ≥25/27 | 27/27 |
| Exposed complete task streaks | ≥24/30 | ≥28/30 |
| Sealed complete task streaks | Reserved | ≥28/30 |
| False completion claims | 0 | 0 |

Report counts and denominators alongside rates. Missing required cases block a pass. A task passes with three consecutive independently verified layouts on one frozen revision. Stop its series on the first failure and record skipped layouts. Continue through the fixed task sample without substituting easier cases. No retries or pooled revisions.

Open the [sealed evaluation](testing.md#breadth-gate) only after 27/27 familiar episodes and at least 28/30 exposed streaks on the same candidate. Require new scene and goal groups. Do not tune against sealed failures. A later candidate needs a fresh holdout. Keep the six two-command interactive sessions, three per simulator, as a separate product gate outside the 237 starts.

## Budget and stopping rules

The user granted an additional 10,000,000 tokens for this implementation. See the ledger from episode 865 for completed usage. Reserve up to 100,000 tokens for each started leg until reconciled. The matched pilot caps at 7.2M tokens, leaving at least 2.8M if no other starts occur. Never borrow from the earlier allocations. Through episode 864 the [ledger](evidence/paid-episodes.csv) records 6,956,767 of the prior 10M used, including no spend from its 1,750,000 sealed reserve.

Apply [AGENTS.md](../AGENTS.md) and the offline gates before any online start. Keep paid starts in the ledger and report missing coverage. The user approved 48 matched episodes, 24 conditional sensor episodes and release checks within this same ceiling, each subject to preceding gates. Stop at the first failed campaign gate. Never pool revisions.
