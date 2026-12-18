# omni-GEAR handoff | 18 December 2026

Start with the [progress tracker](plan.md#progress-tracker), [verification report](verification-19e.md) and [test protocol](testing.md#step-19e-preregistration). Contract v1.5 remains in force. The [original 22-episode ledger](evidence/luna/episodes.csv) covers Luna only. Full local transcripts and replay inputs stay under ignored `outputs/`.

## Resume point

The [latest paid check](verification-19e.md) used `libero_spatial/3`. Luna chose the wrong bowl and stopped before motion. SOL passed. Both this task and [the center-bowl task](verification-19d.md) are exposed. Check the progress tracker for the next reservation.

## Invariants

- Use camera images, robot state and measured depth. The model assigns identities. Geometry may block unsafe or unsupported actions. Native task success is an evaluator result.
- Keep the [single SOL diagnostic](testing.md#conditional-sol-verification) outside Luna's streak. Independent streaks on older revisions cannot be combined. Record native termination before release.
- Steps 19A and 19B exposed the sauce tasks. Reserve fresh tasks before viewing their instructions. Check the local results and scripted fixtures as well as tracked files.
- The original T701-HT pick-and-place task has three assisted checks with scripted visual choices. A new autonomous task follows the LIBERO gate. No hardware is involved.
