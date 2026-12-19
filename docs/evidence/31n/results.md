# Luna results by task and state

All 72 episodes in the [matched comparison](comparison.json) use revision `938f809`. Each row represents the same starting state under three policies. The per-policy cells show the native result and total reported tokens. Open a result for its full benchmark summary. The [protocol](protocol.json) records the limits and scoring rules.

The last four columns describe adaptive control. A release command records the request to open. The final two columns require sensor confirmation for all participating hands. A question mark means that a reading was missing or inconclusive. A simulator can terminate before a release or before the robot collects repeated support evidence. The native evaluator can independently confirm a stable stack even if the robot lacks that second reading.

| Task | State | Adaptive | Assisted | Minimal | Calls / actions | Release commanded | Release measured | Persistent support |
|---|---:|---:|---:|---:|---:|---|---|---|
| Bowl Pickup | 0 | [Pass · 2,661](gate31n_a_bowl/bench_summary.json) | [Pass · 2,474](gate31n_b_bowl/bench_summary.json) | [Fail · 37,331](gate31n_m_bowl/bench_summary.json) | 2 / 21 | Yes | Yes | ? |
| Bowl Pickup | 1 | [Pass · 2,638](gate31n_a_bowl/bench_summary.json) | [Pass · 2,488](gate31n_b_bowl/bench_summary.json) | [Fail · 39,385](gate31n_m_bowl/bench_summary.json) | 2 / 21 | Yes | Yes | ? |
| Bowl Pickup | 2 | [Pass · 2,612](gate31n_a_bowl/bench_summary.json) | [Pass · 2,456](gate31n_b_bowl/bench_summary.json) | [Fail · 39,155](gate31n_m_bowl/bench_summary.json) | 2 / 23 | Yes | Yes | ? |
| Cream Cheese to Basket | 0 | [Pass · 4,897](gate31n_a_cheese/bench_summary.json) | [Pass · 2,592](gate31n_b_cheese/bench_summary.json) | [Fail · 39,567](gate31n_m_cheese/bench_summary.json) | 3 / 35 | Yes | Yes | ? |
| Cream Cheese to Basket | 1 | [Pass · 2,815](gate31n_a_cheese/bench_summary.json) | [Pass · 2,584](gate31n_b_cheese/bench_summary.json) | [Fail · 39,244](gate31n_m_cheese/bench_summary.json) | 2 / 35 | Yes | Yes | ? |
| Cream Cheese to Basket | 2 | [Pass · 2,782](gate31n_a_cheese/bench_summary.json) | [Pass · 2,589](gate31n_b_cheese/bench_summary.json) | [Fail · 39,058](gate31n_m_cheese/bench_summary.json) | 2 / 35 | Yes | Yes | ? |
| Wine to Rack | 0 | [Pass · 4,949](gate31n_a_wine/bench_summary.json) | [Pass · 4,907](gate31n_b_wine/bench_summary.json) | [Fail · 38,004](gate31n_m_wine/bench_summary.json) | 3 / 37 | No | ? | ? |
| Wine to Rack | 1 | [Pass · 2,758](gate31n_a_wine/bench_summary.json) | [Pass · 2,409](gate31n_b_wine/bench_summary.json) | [Fail · 37,686](gate31n_m_wine/bench_summary.json) | 2 / 36 | No | ? | ? |
| Wine to Rack | 2 | [Pass · 2,773](gate31n_a_wine/bench_summary.json) | [Pass · 2,422](gate31n_b_wine/bench_summary.json) | [Fail · 40,581](gate31n_m_wine/bench_summary.json) | 2 / 37 | No | ? | ? |
| Color Sorting | 0 | [Pass · 1,380](gate31n_a_sort/bench_summary.json) | [Pass · 1,388](gate31n_b_sort/bench_summary.json) | [Fail · 3,053](gate31n_m_sort/bench_summary.json) | 1 / 37 | Yes | Yes | Yes |
| Color Sorting | 1 | [Pass · 1,380](gate31n_a_sort/bench_summary.json) | [Pass · 1,388](gate31n_b_sort/bench_summary.json) | [Fail · 3,053](gate31n_m_sort/bench_summary.json) | 1 / 37 | Yes | Yes | Yes |
| Color Sorting | 2 | [Pass · 1,380](gate31n_a_sort/bench_summary.json) | [Pass · 1,388](gate31n_b_sort/bench_summary.json) | [Fail · 3,053](gate31n_m_sort/bench_summary.json) | 1 / 36 | Yes | Yes | Yes |
| Box on Box | 0 | [Pass · 1,319](gate31n_a_box/bench_summary.json) | [Pass · 7,300](gate31n_b_box/bench_summary.json) | [Fail · 3,054](gate31n_m_box/bench_summary.json) | 1 / 45 | Yes | Yes | ? |
| Box on Box | 1 | [Pass · 1,319](gate31n_a_box/bench_summary.json) | [Fail · 10,977](gate31n_b_box/bench_summary.json) | [Fail · 3,054](gate31n_m_box/bench_summary.json) | 1 / 47 | Yes | Yes | ? |
| Box on Box | 2 | [Pass · 1,319](gate31n_a_box/bench_summary.json) | [Fail · 33,178](gate31n_b_box/bench_summary.json) | [Fail · 3,054](gate31n_m_box/bench_summary.json) | 1 / 46 | Yes | Yes | ? |
| Shifted pads | 0 | [Pass · 3,437](gate31n_a_drift/bench_summary.json) | [Fail · 1,388](gate31n_b_drift/bench_summary.json) | [Fail · 3,259](gate31n_m_drift/bench_summary.json) | 2 / 37 | Yes | Yes | Yes |
| Shifted pads | 1 | [Pass · 3,440](gate31n_a_drift/bench_summary.json) | [Fail · 1,388](gate31n_b_drift/bench_summary.json) | [Fail · 3,219](gate31n_m_drift/bench_summary.json) | 2 / 35 | Yes | Yes | Yes |
| Shifted pads | 2 | [Pass · 3,437](gate31n_a_drift/bench_summary.json) | [Fail · 1,388](gate31n_b_drift/bench_summary.json) | [Fail · 3,053](gate31n_m_drift/bench_summary.json) | 2 / 37 | Yes | Yes | Yes |
| Turn on the stove | 0 | [Fail · 28,703](gate31n_a_hold/bench_summary.json) | [Fail · 22,002](gate31n_b_hold/bench_summary.json) | [Fail · 40,797](gate31n_m_hold/bench_summary.json) | 9 / 28 | No | ? | ? |
| Turn on the stove | 1 | [Fail · 22,051](completion31n_a_hold/bench_summary.json) | [Fail · 5,741](gate31n_b_hold/bench_summary.json) | [Fail · 36,564](gate31n_m_hold/bench_summary.json) | 8 / 32 | Yes | Yes | ? |
| Turn on the stove | 2 | [Fail · 19,219](completion31n_a_hold/bench_summary.json) | [Fail · 17,596](gate31n_b_hold/bench_summary.json) | [Fail · 39,082](gate31n_m_hold/bench_summary.json) | 7 / 33 | No | ? | ? |
| Signal Select | 0 | [Fail · 11,454](gate31n_a_signal/bench_summary.json) | [Fail · 1,399](gate31n_b_signal/bench_summary.json) | [Fail · 3,067](gate31n_m_signal/bench_summary.json) | 5 / 16 | No | ? | ? |
| Signal Select | 1 | [Pass · 1,472](completion31n_a_signal/bench_summary.json) | [Fail · 1,399](gate31n_b_signal/bench_summary.json) | [Fail · 3,064](gate31n_m_signal/bench_summary.json) | 1 / 31 | Yes | Yes | Yes |
| Signal Select | 2 | [Fail · 4,788](completion31n_a_signal/bench_summary.json) | [Fail · 1,399](gate31n_b_signal/bench_summary.json) | [Fail · 3,067](gate31n_m_signal/bench_summary.json) | 3 / 40 | Yes | ? | ? |

## Failed attempts

The stop reason records what ended a run. It does not always identify the first wrong decision. Every attempted state contributes to the cost, including cases with zero actions. A later attempt in a separate comparison batch cannot complete a failed qualifying streak.

| Task | State | Policy | Calls | Actions | Depth reads | Stop reason | Evidence |
|---|---:|---|---:|---:|---:|---|---|
| Bowl Pickup | 0 | minimal | 9 | 1 | 4 | `token_budget_exhausted` | [Replies](gate31n_m_bowl/choices.json) |
| Bowl Pickup | 1 | minimal | 11 | 1 | 4 | `token_budget_exhausted` | [Replies](gate31n_m_bowl/choices.json) |
| Bowl Pickup | 2 | minimal | 10 | 1 | 3 | `token_budget_exhausted` | [Replies](gate31n_m_bowl/choices.json) |
| Cream Cheese to Basket | 0 | minimal | 10 | 1 | 4 | `token_budget_exhausted` | [Replies](gate31n_m_cheese/choices.json) |
| Cream Cheese to Basket | 1 | minimal | 11 | 4 | 3 | `token_budget_exhausted` | [Replies](gate31n_m_cheese/choices.json) |
| Cream Cheese to Basket | 2 | minimal | 11 | 2 | 4 | `token_budget_exhausted` | [Replies](gate31n_m_cheese/choices.json) |
| Wine to Rack | 0 | minimal | 10 | 2 | 2 | `token_budget_exhausted` | [Replies](gate31n_m_wine/choices.json) |
| Wine to Rack | 1 | minimal | 11 | 3 | 2 | `token_budget_exhausted` | [Replies](gate31n_m_wine/choices.json) |
| Wine to Rack | 2 | minimal | 10 | 2 | 4 | `token_budget_exhausted` | [Replies](gate31n_m_wine/choices.json) |
| Color Sorting | 0 | minimal | 1 | 0 | 0 | `token_budget_exhausted` | [Replies](gate31n_m_sort/choices.json) |
| Color Sorting | 1 | minimal | 1 | 0 | 0 | `token_budget_exhausted` | [Replies](gate31n_m_sort/choices.json) |
| Color Sorting | 2 | minimal | 1 | 0 | 0 | `token_budget_exhausted` | [Replies](gate31n_m_sort/choices.json) |
| Box on Box | 0 | minimal | 1 | 0 | 0 | `token_budget_exhausted` | [Replies](gate31n_m_box/choices.json) |
| Box on Box | 1 | assisted | 4 | 0 | 5 | `finished_by_client` | [Replies](gate31n_b_box/choices.json) |
| Box on Box | 1 | minimal | 1 | 0 | 0 | `token_budget_exhausted` | [Replies](gate31n_m_box/choices.json) |
| Box on Box | 2 | assisted | 9 | 1 | 6 | `token_budget_exhausted` | [Replies](gate31n_b_box/choices.json) |
| Box on Box | 2 | minimal | 1 | 0 | 0 | `token_budget_exhausted` | [Replies](gate31n_m_box/choices.json) |
| Shifted pads | 0 | assisted | 1 | 38 | 8 | `coordinated_transfer_incomplete` | [Replies](gate31n_b_drift/choices.json) |
| Shifted pads | 0 | minimal | 1 | 0 | 0 | `token_budget_exhausted` | [Replies](gate31n_m_drift/choices.json) |
| Shifted pads | 1 | assisted | 1 | 38 | 8 | `coordinated_transfer_incomplete` | [Replies](gate31n_b_drift/choices.json) |
| Shifted pads | 1 | minimal | 1 | 0 | 0 | `token_budget_exhausted` | [Replies](gate31n_m_drift/choices.json) |
| Shifted pads | 2 | assisted | 1 | 38 | 8 | `coordinated_transfer_incomplete` | [Replies](gate31n_b_drift/choices.json) |
| Shifted pads | 2 | minimal | 1 | 0 | 0 | `token_budget_exhausted` | [Replies](gate31n_m_drift/choices.json) |
| Turn on the stove | 0 | adaptive | 9 | 28 | 18 | `unchanged_observation` | [Replies](gate31n_a_hold/choices.json) |
| Turn on the stove | 0 | assisted | 5 | 4 | 0 | `token_budget_exhausted` | [Replies](gate31n_b_hold/choices.json) |
| Turn on the stove | 0 | minimal | 11 | 1 | 2 | `token_budget_exhausted` | [Replies](gate31n_m_hold/choices.json) |
| Turn on the stove | 1 | adaptive | 8 | 32 | 13 | `unresolved_selection` | [Replies](completion31n_a_hold/choices.json) |
| Turn on the stove | 1 | assisted | 2 | 0 | 2 | `unresolved_occlusion` | [Replies](gate31n_b_hold/choices.json) |
| Turn on the stove | 1 | minimal | 10 | 3 | 1 | `token_budget_exhausted` | [Replies](gate31n_m_hold/choices.json) |
| Turn on the stove | 2 | adaptive | 7 | 33 | 13 | `finished_by_client` | [Replies](completion31n_a_hold/choices.json) |
| Turn on the stove | 2 | assisted | 4 | 4 | 1 | `token_budget_exhausted` | [Replies](gate31n_b_hold/choices.json) |
| Turn on the stove | 2 | minimal | 10 | 2 | 3 | `token_budget_exhausted` | [Replies](gate31n_m_hold/choices.json) |
| Signal Select | 0 | adaptive | 5 | 16 | 9 | `unchanged_observation` | [Replies](gate31n_a_signal/choices.json) |
| Signal Select | 0 | assisted | 1 | 38 | 8 | `coordinated_transfer_incomplete` | [Replies](gate31n_b_signal/choices.json) |
| Signal Select | 0 | minimal | 1 | 0 | 0 | `token_budget_exhausted` | [Replies](gate31n_m_signal/choices.json) |
| Signal Select | 1 | assisted | 1 | 38 | 8 | `coordinated_transfer_incomplete` | [Replies](gate31n_b_signal/choices.json) |
| Signal Select | 1 | minimal | 1 | 0 | 0 | `token_budget_exhausted` | [Replies](gate31n_m_signal/choices.json) |
| Signal Select | 2 | adaptive | 3 | 40 | 14 | `finished_by_client` | [Replies](completion31n_a_signal/choices.json) |
| Signal Select | 2 | assisted | 1 | 38 | 8 | `coordinated_transfer_incomplete` | [Replies](gate31n_b_signal/choices.json) |
| Signal Select | 2 | minimal | 1 | 0 | 0 | `token_budget_exhausted` | [Replies](gate31n_m_signal/choices.json) |

## Reproduction

Strict replay compares recorded actions and initial sensor data. [Decision replay](reproduction.json) runs the saved replies against a new simulator. It also includes the separate controls and regression checks in this freeze.

These matched attempts differed on strict replay or lacked a command or completed depth query to replay.

| Task | State | Policy | Same native outcome | Evidence |
|---|---:|---|---|---|
| Color Sorting | 0 | minimal | No action or completed depth query | [Replay](gate31n_m_sort/replay.json) |
| Color Sorting | 1 | minimal | No action or completed depth query | [Replay](gate31n_m_sort/replay.json) |
| Color Sorting | 2 | minimal | No action or completed depth query | [Replay](gate31n_m_sort/replay.json) |
| Box on Box | 0 | minimal | No action or completed depth query | [Replay](gate31n_m_box/replay.json) |
| Box on Box | 1 | assisted | Yes | [Replay](gate31n_b_box/replay.json) |
| Box on Box | 1 | minimal | No action or completed depth query | [Replay](gate31n_m_box/replay.json) |
| Box on Box | 2 | minimal | No action or completed depth query | [Replay](gate31n_m_box/replay.json) |
| Shifted pads | 0 | minimal | No action or completed depth query | [Replay](gate31n_m_drift/replay.json) |
| Shifted pads | 1 | minimal | No action or completed depth query | [Replay](gate31n_m_drift/replay.json) |
| Shifted pads | 2 | minimal | No action or completed depth query | [Replay](gate31n_m_drift/replay.json) |
| Signal Select | 0 | minimal | No action or completed depth query | [Replay](gate31n_m_signal/replay.json) |
| Signal Select | 1 | minimal | No action or completed depth query | [Replay](gate31n_m_signal/replay.json) |
| Signal Select | 2 | minimal | No action or completed depth query | [Replay](gate31n_m_signal/replay.json) |
