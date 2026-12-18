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

These trials distinguish physical feasibility from the model's ability to express and repair a plan. Next steps include checking path feasibility before motion, monitoring the load, showing only valid next decisions and returning specific evidence when a goal needs revision.
