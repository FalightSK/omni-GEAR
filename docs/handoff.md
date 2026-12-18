# omni-GEAR handoff | 18 December 2026

Start with the [progress tracker](plan.md#progress-tracker), [verification report](verification-19d.md) and [test protocol](testing.md#step-19e-preregistration). Contract v1.5 remains in force. The [original 22-episode ledger](evidence/luna/episodes.csv) covers Luna only. Full local transcripts and replay inputs stay under ignored `outputs/`.

## Resume point

The most recent paid check used `libero_spatial/2`. Both models identified the correct source and failed before motion because the overhead index merged two candidates. The [report](verification-19d.md) contains the original and revised views. Treat this holdout as exposed. Commit `d41e21f` reserves the next one.

## Invariants

- Use camera images, robot state and measured depth. The model assigns identities. Geometry may block unsafe or unsupported actions. Native task success is an evaluator result.
- Keep the [single SOL diagnostic](testing.md#conditional-sol-verification) outside Luna's streak. Independent streaks on older revisions cannot be combined. Record native termination before release.
- Steps 19A and 19B exposed the sauce tasks. Reserve fresh tasks before viewing their instructions. Check the local results and scripted fixtures as well as tracked files.
- The original T701-HT pick-and-place task has three assisted checks with scripted visual choices. A new autonomous task follows the LIBERO gate. No hardware is involved.
