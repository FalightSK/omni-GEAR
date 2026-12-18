# omni-GEAR handoff | 18 December 2026

Start with the [progress tracker](plan.md#progress-tracker), [verification report](verification-19i.md) and [test protocol](testing.md#step-19i-preregistration). Contract v1.5 remains in force. The [paid ledger](evidence/paid-episodes.csv) covers Luna and SOL. Full local transcripts and replay inputs stay under ignored `outputs/`.

## Resume point

Keep `outputs/gate19i_01` intact. The [ten successes](verification-19i.md) on policy `40086a8` paused at the budget ceiling. The next Luna episode is `libero_90/27` state 1. Preserve the earlier successes only with unchanged policy, runtime and receipts. Milk, the [ramekin task](verification-19h.md) and all earlier holdouts are exposed for future revisions.

There is one remaining authorized slot at 48/49, reserved for SOL. After explicit approval for at least 51 total, use the [Step 19I command](testing.md#step-19i-preregistration) with `--resume-capped` and replace `--max-episodes 11` with `--max-episodes 13`. This [capped resume](testing.md#episode-ceiling) needs worst-case headroom of 300,000 tokens. Exit on any receipt mismatch. Never start a new directory to bypass the pause.

## Invariants

For an offline check without local outputs, [replay the recorded choices](testing.md#replaying-recorded-choices). The two recorded replies per episode let the driver recompute all 315 commands. This leaves the paid checkpoint untouched.

- Use camera images, robot state and measured depth. The model assigns identities. Geometry may block unsafe or unsupported actions. Native task success is an evaluator result.
- Keep the [single SOL diagnostic](testing.md#conditional-sol-verification) outside Luna's streak. Independent streaks on older revisions cannot be combined. Record native termination before release.
- Steps 19A and 19B exposed the sauce tasks. Reserve fresh tasks before viewing their instructions. Check the local results and scripted fixtures as well as tracked files.
- The original T701-HT pick-and-place task has three assisted checks with scripted visual choices. A new autonomous task follows the LIBERO gate. No hardware is involved.
