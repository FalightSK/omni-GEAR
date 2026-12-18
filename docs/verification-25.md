# Step 25 | Assisted Box on Box baseline

**19 December 2026 · reBot T701-HT simulation**

Luna chose the correct wrist regions and target on state 0. It requested simultaneous placement instead of establishing a support first. The collision check blocked both attempts. The [streak](evidence/25/bench_summary.json) stopped before states 1 and 2. The [single SOL diagnostic](evidence/25/sol/bench_summary.json) selected ordered stacking on its first request and passed.

| State 0 | Calls | Actions | Reported tokens | Seconds | Result |
|---|---:|---:|---:|---:|---|
| GPT-6 Luna | 6 | 0 | 17,850 | 23.632 | Two blocked simultaneous paths, inspection, token stop |
| GPT-6.1 SOL | 1 | 45 | 1,312 | 9.960 | Two releases, stack qualified |

![SOL releases orange on top of purple in the T701 simulator](evidence/25/sol/first-stack.gif)

Both runs used the same [initial prompt and views](evidence/25/protocol.json), limits of 50 actions and 180 seconds, and [frozen controller](evidence/25/fingerprints.json). Luna's seventh request required a reserve of 39,504 tokens with 39,150 remaining. SOL's conservative initial reserve was 70,153. A 57,000-token preflight therefore made no API request. The single live SOL check used the planned 75,000-token diagnostic allowance. These two outcomes establish a strategy difference in one case. They cannot establish comparative model quality or consistency.

## Reproduction

The [Luna replies](evidence/25/recorded-choices.json) reproduce the two blocked proposals and the budget stop. Its [no-motion replay](evidence/25/replay.json) matched all six successful depth measurements and both contact checks. Strict image replay failed on the initial cameras, with maximum mean absolute channel difference 0.00545 on a 0–255 scale. The [SOL replies](evidence/25/sol/recorded-choices.json) generated the same action digest as the [original successful stack](evidence/23/recorded-choices.json). The [action replay](evidence/25/sol/replay.json) matched all 45 commands.

This baseline is separate from the [adaptive evaluation](plan.md#acceptance-criteria). It used 19,162 reported tokens. Preserve the failed attempt when reporting the new policy.
