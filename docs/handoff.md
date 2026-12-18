# omni-GEAR handoff | 18 December 2026

Start with the [progress tracker](plan.md#progress-tracker) and [campaign report](rollout-report.md). Control contract v1.5 is unchanged. The [ledger](evidence/paid-episodes.csv) reconciles 54 paid episodes across 29 summaries, with 1,972,484 tokens reported. The authorized episode count is exhausted.

## Current state

- [LIBERO](verification-19i.md) on `40086a8` passed 12/12 with GPT-6 Luna. Nine releases were observed. The native predicate ended all three wine runs while the bottle was held. GPT-6.1 SOL passed the single separate milk diagnostic.
- [reBot T701-HT](verification-20.md) on `d5907fe` passed 3/3 with Luna. Both cubes landed on the correct pads. The hands opened every time. The setting uses two visually distinct cubes on separate, same-side paths in MuJoCo.
- [Recording and replay](testing.md#offline-sorting-replay) on `dd0c42b` preserves repeated renders at one native step. Seven original camera files had been replaced across the first two reBot runs. The later images and all motion records are intact.

## Local replay

A clean checkout with the simulator assets can reproduce [LIBERO choices](testing.md#replaying-recorded-choices) and [reBot choices](testing.md#offline-sorting-replay) without API access. Exact mode regenerated 388 LIBERO commands from 24 replies and 110 reBot commands from 15 replies. The separate SOL action replay matched 35 commands.

The ignored folders `outputs/gate19i_01` and `outputs/gate20_01` contain the current paid recordings. `outputs/t701_baseline_19i` holds the older shared-tray checks. [Local archives](testing.md#local-run-archives) retain earlier episodes. Preserve the originals for diagnosis.

## Next experiments

1. Test a shorter path to two-arm selection. In the sorting batch, inspection and briefing consumed 45,632 tokens before the transfer requests. Compare the same image choices with and without redundant reads. Keep an inspection option when evidence is ambiguous.
2. Use a separate evaluation of post-release stability for wine. The current LIBERO success data cannot answer that question.
3. Reserve a new scene and task before looking at images for any further generalization claim. The color pairs in sorting switched sides together. A same-side heuristic could also pass.

## Invariants

- Use camera images, robot state and measured depth. The model assigns identities. Geometry may block unsafe or unsupported actions. Native task success is an evaluator result.
- Keep the [single SOL diagnostic](testing.md#conditional-sol-verification) outside Luna's streak. Independent streaks on older revisions cannot be combined. Record native termination before release.
- Steps 19A and 19B exposed the sauce tasks. Reserve fresh tasks before viewing their instructions. Check the local results and scripted fixtures as well as tracked files.
- Keep the [scripted shared-tray checks](testing.md#two-arm-sensor-baseline) separate from the live sorting episodes. No physical robot is involved.
