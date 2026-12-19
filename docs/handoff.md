# omni-GEAR handoff | 19 December 2026

Start with the [progress tracker](plan.md#progress-tracker) and [campaign report](rollout-report.md). The opt-in adaptive policy uses control contract v1.5. The [ledger](evidence/paid-episodes.csv) includes failed and stationary attempts. The first 56 episodes used 2,024,875 tokens before the current 30 million token allowance.

## Adaptive evaluation

Start with [the current failures](verification-31.md#measured-outlines-on-83345e8) and [next verification](verification-31.md#next-verification). Revision `83345e8` scored 7/10 in the affected T701-HT menu. Preserve the assisted default. The time-limited campaign closed after episode 383 with 1,704,465 reported tokens across 327 paid attempts. New multi-leg runs require a new approval.

- The [matched run](verification-31.md#matched-luna-comparison) uses `938f809`. The [state table](evidence/31n/results.md) contains all 72 matched attempts. Adaptive passed 19/24, assisted 13/24 and minimal 0/24. Primary consistency and moving-target recovery passed. Both transfer tasks failed their qualifying streaks. All 75 decision replays agreed, including three extra controls. See the [limits of strict replay](verification-31.md#reproducibility-of-the-75-trials).
- Retire `libero_goal/7` and `t701_signal_select` from future unseen counts. The [scripted isolation test](evidence/31n/selection-control.json) shows that the transfer skill can move the correct cube safely on these layouts. Luna picked the right-hand cube every time, touching the protected cube in states 0 and 2.

- [Steps 25–30](verification-adaptive.md) moved the model's decisions to observed scene changes and manipulation boundaries. The model chooses objects, order, grasp type, support and recovery. The driver measures the path and verifies individual actions. Use `--policy adaptive` to select it. The default remains unchanged.
- The first three reserved LIBERO tasks became [cabinet](verification-31.md#elevated-and-recessed-supports), [stove](verification-31.md#missing-source-in-a-held-out-scene) and [bottle](verification-31.md#another-scene-with-the-same-demand) regressions. Keep `libero_goal/4`, `libero_goal/1` and `libero_goal/9` out of future unseen counts. The bottle scene repeated the same manipulation as Wine to Rack.
- The [reservation file](evidence/31/reservation.json) fixes the order of LIBERO candidates. A task becomes exposed once inspected. [Signal Select](evidence/31/signal-reservation.json) was authored here because the installed T701-HT simulator did not include an independent unused task.

## Earlier baselines

- [LIBERO](verification-19i.md) on `40086a8` passed 12/12 with GPT-6 Luna. Nine releases were observed. The native predicate ended all three wine runs while the bottle was held. GPT-6.1 SOL passed the single separate milk diagnostic.
- [reBot T701-HT](verification-20.md) on `d5907fe` passed 3/3 with Luna. Both cubes landed on the correct pads. The hands opened every time. The setting uses two visually distinct cubes on separate, same-side paths in MuJoCo.
- [Box on Box](verification-23.md) on `a6c0f18` passed 24/24 scripted stacks. Luna passed state 0 and hit the token guard during inspection on state 1. State 2 was skipped. The [shorter first decision](testing.md#paired-visual-selection) keeps inspection available. All 1,527 scripted commands matched across 36 transfers.
- On `e78ea3d`, the [height control](verification-23.md#changing-the-box-heights) passed all three trials with scripted choices. The 49-action run has little margin. A fixed replay of state 0 failed when the instruction, marker or starting colors changed independently.
- [Recording and replay](testing.md#offline-sorting-replay) on `dd0c42b` preserves repeated renders at one native step. Seven original camera files had been replaced across the first two reBot runs. The later images and all motion records are intact.

## Local replay

A clean checkout with the simulator assets can reproduce [LIBERO choices](testing.md#replaying-recorded-choices) and [reBot choices](testing.md#offline-sorting-replay) without API access. Exact mode regenerated 388 LIBERO commands from 24 replies and 110 reBot commands from 15 replies. The separate SOL action replay matched 35 commands.

See [adaptive controller checks](testing.md#adaptive-controller-checks) for replay commands. Use the policy revision named in each archive. The `choices.json` file supplies recorded model replies to a real simulator. The separate `replay.json` records the check of the original accepted commands. The `audit.json` file includes final scene data for evaluation only. Local recordings live under the directories in the corresponding `bench_summary.json`.

The [first stacking replay](evidence/23/replay.json) matched all 45 motions. State 1 matched both depth queries and contacts but had a small initial camera difference. `outputs/t701_baseline_19i` holds the older shared-tray checks. [Local archives](testing.md#local-run-archives) retain earlier episodes. Preserve the originals for diagnosis.

## Next experiments

1. Separate instruction-dependent choices from physical failures. Test protected-object selection on exposed layouts. For articulated fixtures, first demonstrate guarded contact and observation of a state change offline.
2. Use a separate evaluation of post-release stability for wine. The current LIBERO success data cannot answer that question.
3. Reserve a new scene and task before looking at images for any further generalization claim. The color pairs in sorting switched sides together. A same-side heuristic could also pass.

## Invariants

- Use camera images, robot state and measured depth. The model assigns identities. Geometry may block unsafe or unsupported actions. Native task success is an evaluator result.
- Keep the [single SOL diagnostic](testing.md#conditional-sol-verification) outside Luna's streak. Independent streaks on older revisions cannot be combined. Record native termination before release.
- Steps 19A and 19B exposed the sauce tasks. Reserve fresh tasks before viewing their instructions. Check the local results and scripted fixtures as well as tracked files.
- Keep the [scripted shared-tray checks](testing.md#two-arm-sensor-baseline) separate from the live sorting episodes. No physical robot is involved.
