# Active Execution Plan — GPT-GEAR Reset, Zero-Shot Core, and Real-Time Simulation

**Current checkpoint** [Step 19 report and GIFs](rollout-report.md). The dated entries below preserve the sequence of evaluations. Holdouts /4, /2 and /3 in the object suite have all been exposed.

Status: **Approved plan (2026-12-13)** — supersedes the `guided_close` / `guided_release` trajectory (D-040..D-045).  
This file is the **active progress tracker**; `docs/roadmap.md` is kept as a frozen historical archive.

**Repository cleanup** The WSL helper now propagates pytest results and separates simulator environments. Local MCP subprocesses use the driver checkout. Ruff passed, 169 unit/mock tests passed, and targeted simulation checks passed (3 T701 and 1 LIBERO interface). No paid runs were added. The [dated evaluation](rollout-report.md) retains the original counts.

## Progress Tracker

| Step | Scope | Status | Gate / Key Metrics |
|---|---|---|---|
| **Step 0** | Discard broken WIP & reset baseline | `done` | `105` unit/e2e, `ruff` clean |
| **Step 1** | Strip `guided_close`/`guided_release` → pure GPT-GEAR `act` | `done` | `85` unit/e2e + `4` sim green, `ruff` clean; `session.py` 1,655 → 539 LOC |
| **Step 2** | Zero-shot perception & memory (dense depth + sliding window) | `done` | `91` unit/e2e + `5` sim green, `ruff` clean |
| **Step 3** | Real-time architecture (`--live` viewer + watchdog + HTTP sim bridge) | `done` | `95` unit/e2e + `5` sim green, `ruff` clean |
| **Step 4** | Multi-task zero-shot bench & doc sync | `done` | `96` unit/e2e + `7` sim green, `ruff` clean; G4 results in Step 9 |
| **Step 5** | Dual-arm `t701` MuJoCo env, real-time substep `--live`/bridge & OpenAI Platform migration | `done` | `114` unit/e2e + `8` LIBERO sim + `1` T701 sim green, `ruff` clean |
| **Step 6** | Profile-aware driver, episode token guard and T701 horizon accounting | `done` | 118 unit/e2e + 8 LIBERO sim + 3 T701 sim passed, Ruff clean |
| **Step 7** | Offline driver regression coverage | `done` | 122 unit/e2e passed, Ruff clean, 3 T701 sim passed including real stdio with scripted model |
| **Step 8** | Capped online LIBERO smoke | ran, task incomplete | `outputs/step8_live_smoke` on libero_spatial/0, 12 accepted actions, 0 rejected, 55,288 tokens, 129.887 s, token guard |
| **Step 9** | Zero-shot benchmark | `done` | GPT-6 Luna 0/15, 10.7 actions per episode, 12 token stops, 2 API errors, 1 model finish |
| **Step 10** | Optional comparison | deferred | User chose a Luna-only baseline without a comparison |
| **Step 11** | Three-scene Luna evaluation | completed 1/9 | Ruff clean, 126 unit/e2e + 9 LIBERO + 3 T701 passed |
| **Step 12** | Offline trajectory replay and run provenance | `done` | 132 unit/e2e, 9 LIBERO, 3 T701, Ruff clean. 5/7 trajectories matched, 2/2 differences isolated |
| **Step 13** | Terminal handling and phase metrics | done | 135 unit/e2e, Ruff clean. 4/4 historical successes matched without legacy mode. Terminal batch interruption and per-phase usage recorded |
| **Step 14** | Grounding and geometry | done | 138 unit/e2e, Ruff clean. Snapshot cache, crops, cross-view agreement and per-arm translation bounds |
| **Step 15** | Verify effects | done | 143 unit/e2e, Ruff clean. Paired source and arm displacement, slip and uncertain evidence, separate native success |
| **Step 16** | Recovery | done | 148 unit/e2e, Ruff clean. Repeated pose and budget checks, evidence-gated lateral carry, direct contact fallback |
| **Step 17** | Offline transfer checks | done | Ruff clean, 149 unit/e2e, 22 LIBERO including 12/12 held-out negative controls, 3 T701 passed. 9/9 development replays matched. No model calls |
| **Step 18** | Luna online smoke | ran, task incomplete | Bowl state 0 (local `outputs/step18_luna/driver_metrics.json`), 17 accepted, 0 rejected actions, 205,477 tokens, 74.589 s, token guard. Offline replay (local `outputs/step18_replay.json`) matched all 17 actions and native failure |
| **Step 18 follow-up** | [Automatic lift evidence](testing.md#lift-evidence-regression) | offline verified | Ruff clean, 151 unit/e2e, 23 LIBERO and 3 T701 passed. Lift and lateral motion reproduced without new depth or model calls after grasp. Placement remains untested with the change. |
| **Step 19** | Cost control and consecutive native success | verification | [Attempt 04](evidence/luna/campaign-04.json) achieved 3/3 bowl, 0/1 floor. [Attempt 08](evidence/luna/campaign-08.json) achieved 3/3 wine, 0/1 floor. [Attempt 09](evidence/luna/campaign-09.json) achieved 3/3 cream cheese, 0/1 ketchup. [Attempt 10](evidence/luna/campaign-10.json) achieved 1/2 salad dressing. [Attempt 11](evidence/luna/campaign-11.json) achieved 0/1 BBQ sauce. 22/24 paid episodes used, 1,759,439 reported tokens. Ruff clean, 167 unit/mock and 43 LIBERO sim passed across targeted runs. Up to 24 total. |
| **Step 19A** | [Unseen-task failure analysis and improvement plan](#step-19a-unseen-task-failure-analysis) | planned | Identity, recovery and frozen-policy verification. No new paid episodes. |
| **Step 20** | New reBot T701 task | pending | Begin after all four LIBERO tasks pass three consecutive states each. |

## Scope & Design Direction

- **Target (current stage):** Simulation-first real-time closed-loop robot control (live-watchable simulation, fast VLM loop over local 20 Hz servo, hardware-portable `EpisodeBackend` / bounded-delta `act` contract preserved).
- **Control model:** Pure GPT-GEAR bounded-delta end-effector `act` + stronger perception & memory — retire task/object-specific scripted macros (`guided_close`, `guided_release`) from `Session`.
- **Priority tracks (in parallel/interleaved after cleanup):**
  - **Track A:** Zero-shot reliability across tasks (dense depth perception, bounded observation memory, task-agnostic briefing/prompting, multi-task `pai bench`).
  - **Track C:** Real-time simulation architecture (`--live` viewer, watchdog + latency telemetry, host-portable Windows ↔ WSL2 HTTP/WS sim bridge).
- **Explicitly parked for later:**
  - Few-Shot ICL from Reference Video & Motion (keep `read_reference` clean and extensible; demo sources to be designed later).
  - Real-robot hardware backend.
  - Additional simulators (RoboDojo) — custom dual-arm MuJoCo (`t701`) is now landed and verified.

---

## Step-by-Step Plan

### Step 0 — Discard Broken WIP & Reset Baseline
- Revert uncommitted edits in `src/session/session.py` and `tests/unit/test_guided_close.py`.
- Delete untracked `configs/references/libero_object-1.json`.
- **Exit gate:** `pytest -m "unit or e2e_mock"` green, `ruff check src tests` clean, `git status` clean.

### Step 1 — Strip `guided_close` / `guided_release` Back to Pure GPT-GEAR Control
- Record **D-055** in `docs/decisions.md`: retire `guided_close` / `guided_release` in favor of pure bounded-delta `act` + perception/memory; retain all general physics/sensing fixes (D-026, D-027, D-028, D-029, D-036, D-038, D-047/D-050, D-051, `scene_gt` diagnostics).
- Remove `guided_close` / `guided_release` (~1,050 lines) from `src/session/session.py` and unregister them in `src/server/mcp_server.py`.
- Remove their handlers from `src/driver/llm_agent.py` (`TOOL_HANDLERS`) and their schema block from `src/session/reference.py` (keep `read_reference` / `text_steps` intact).
- Retire `tests/unit/test_guided_close.py` and guided-only probe scripts in `scripts/`.
- De-specialize `configs/environments/libero.yaml`: remove bowl/plate/ramekin/z≈0.90 prose from the global briefing; keep only robot, camera, and action-principle facts.
- **Exit gate:** `unit + e2e_mock` green, `ruff` clean, `tests/sim` green in WSL2.

### Step 2 — GPT-GEAR Perception & Memory Upgrades (Zero-Shot Core)
1. **Dense / Annotated Depth Maps:** Add optional colorized/annotated depth-map image delivery (via `observe` config toggle or `read_depth`) alongside RGB as MCP `ImageContent`, while keeping `read_depth(camera, region)` with `rel.*_rel_ee` + `on_robot` for numeric queries.
2. **Structured Observation History & Bounded Context Window:**
   - Replace unbounded image accumulation in `src/driver/llm_agent.py` with a sliding image window (initial frame + last `K` observations) to cap token growth and latency.
   - Upgrade `_DriverContext` into a structured observation/action memory (poses, contacts, gripper ratios, depth reads) available in context and via `status`.
3. **Task-Agnostic Zero-Shot Prompting & Compact Feedback:** Tighten driver system prompt to a clean observe → localize → bounded-delta approach → verify contact/ratio → carry → place → verify loop with compact proprio feedback.
- **Exit gate:** Unit tests for depth-image rendering, sliding-window pruning, and memory echo; WSL2 sim integration test for dense depth + `read_depth`.

### Step 3 — Real-Time Architecture & Live Viewer (`--live`)
1. **Live Viewer (`--live`):** Add `src/recording/live_viewer.py` subscribing to `Session`'s existing `EventEmitter` and `RecordingSink`:
   - `GET /` — single-file bundled HTML viewer (camera switcher, live step/budget/proprio HUD, decision timeline synced by step index).
   - `GET /video/<camera>` — MJPEG live stream.
   - `GET /events` — SSE event stream (`decisions.jsonl` events).
   - Wire `--live` and `--live-port` into `pai drive`, `pai run`, and `pai mcp`.
2. **Deterministic Watchdog & Latency Telemetry:** Enforce per-turn wall-clock timeout and hang detection with fail-closed artifact flush (`result.json` + `episode.mp4`); record per-turn `vlm_ms`, `sim_ms`, `total_ms`, and token usage.
3. **Host-Portable Sim Bridge (Windows ↔ WSL2):** Add `src/environments/remote_backend.py` + `pai sim-serve` implementing `EpisodeBackend` over localhost HTTP/WS so the sim runs in WSL2 (`libero`) while the harness/driver/viewer run cleanly on Windows (`pai`) or WSL2.
- **Exit gate:** `e2e_mock` tests for `--live` endpoints (HTML/MJPEG/SSE), remote HTTP `EpisodeBackend` round-trip, and watchdog fail-closed timeout.

### Step 4 — Multi-Task Zero-Shot Evaluation & Doc Sync
- Extend `pai bench` to aggregate **success rate, mean actions, mean tokens, mean latency (`vlm_ms`/`sim_ms`), and stop-reason breakdown** across multiple tasks.
- Run scripted offline sim probes on `libero_spatial/0`, `libero_spatial/1`, `libero_object/1`, then run zero-shot `pai bench` (`n ≥ 5` per task) to establish an honest baseline.
- Reconcile `AGENTS.md`, `docs/roadmap.md`, and `docs/control-contract.md` with the final codebase state.

### Step 6 — Driver and simulation limits
- The driver exposes single-arm helpers only for a profile containing exactly `robot0`. Other profiles use synchronized `act` with every arm ID. An empty command keeps an arm in place.
- `PAI_LLM_EPISODE_TOKENS` defaults to 500,000 input plus completion tokens per episode. `PAI_LLM_MAX_TOKENS` defaults to 4,096 completion tokens per response. Both must be positive.
- Each request reserves serialized text bytes, framing overhead and 16,384 tokens per image before allocating completion tokens. This estimate can stop a run early. Provider-specific input accounting can exceed the estimate on the last request. A missing usage report stops further calls. Inspect `driver_metrics.json` for `driver_stop_reason`, `token_limit` and reported usage.
- T701 reports remaining physics steps and ends the episode at its horizon. Task success takes precedence on the last step.
- Both stdio drivers forward simulator rendering and LIBERO config settings. The offline T701 driver test runs a synchronized action through real MCP with scripted model responses. The WSL2 T701 environment now uses MCP 1.30.0 as required by the project's MCP 1.x constraint.

## Steps 7-10 evaluation protocol

- Exercise the driver offline with scripted model responses, including a real T701 MCP subprocess. Verify deadline cancellation and policy selection.
- Step 8 used GPT-4.1-mini, seed 0, initial state 0, no reference, RGB plus wrist depth, 40 accepted actions, 180 session seconds and a 150,000-token episode budget. Keep one recent image observation. Exclude the live smoke from the benchmark.
- For Step 9 use `pai bench --env libero --tasks libero_spatial/0,libero_spatial/1,libero_object/1 --legs 5 --seed 0 --init-state-index 0 --max-model-actions 40 --max-wall-seconds 180 --depth-images` with `PAI_LLM_EPISODE_TOKENS=200000`, `PAI_LLM_IMAGE_WINDOW=1`, `--model gpt-6-luna --policy assisted` and a new `--out-root`. The larger budget allows for the conservative image reserve observed in Step 8. Luna Chat Completions uses `reasoning_effort=none` for tool calls per the [model guide](https://developers.openai.com/api/docs/models/gpt-6-luna).
- `--policy minimal` uses direct synchronized actions, raw per-arm feedback and a short prompt. `--policy assisted` adds the single-arm prompt, motion helpers, interpretation and recovery heuristics. The comparison measures the combined assistance package. Repeated runs on a fixed scene measure repeatability, not variation across initial states.

**Step 8 result.** G1 passed 122 tests with Ruff clean. G2 passed 8 LIBERO and 3 T701 tests. The single live smoke reached 8 turns and 120 physics steps with 3 depth queries. Mean model latency was 14,289.86 ms. The next prompt reserve exceeded the 94,712 tokens remaining. The session recorded `finished_by_client` with client reason `token_budget_exhausted`. Placement was incomplete. EGL reported a cleanup warning after artifact recording. No retry.

### Step 9 results — GPT-6 Luna assisted baseline

The benchmark summary (local `outputs/step9_luna/bench_summary.json`) records 0/5 on each task. Mean accepted actions were 13.2 on libero_spatial/0, 10.4 on libero_spatial/1 and 8.6 on libero_object/1. Total session time was 490.1 seconds. The 13 episodes with complete driver metrics averaged 85,022 tokens and 2.19 seconds per model call (mean of episode means). Their reported usage was 1,105,285 tokens. Transcripts for the two interrupted episodes add 12,056 reported tokens, for 1,117,341 in total.

The token guard stopped 12 episodes before another prompt could fit its conservative reserve. Of three `finished_by_client` records, object/1 leg 3 ended when the model reported the basket rim blocked access. Spatial/1 leg 4 and object/1 leg 5 ended on HTTP 400 after an observe call and two depth reads shared a turn. The driver interleaved an image message with outstanding tool replies. The offline reproduction failed before the fix. The driver now groups replies before images. Post-fix gates passed with Ruff clean, 123 unit/e2e, 9 LIBERO and 3 T701 tests. The benchmark predates that change and no paid legs were repeated.

These results measure this fixed-state harness and budget. They do not isolate model capability. The next offline priority is to calibrate the prompt reserve against recorded usage while retaining a safety margin.

### Step 11 — Three distinct scenes, three rollouts each

The Step 11 evaluation used `pai bench --env libero --three-scenes --legs 3 --policy assisted --model gpt-6-luna --seed 0 --init-state-index 0 --max-model-actions 40 --max-wall-seconds 180 --depth-images --out-root outputs/three_scenes_luna` with `PAI_LLM_EPISODE_TOKENS=250000` and `PAI_LLM_IMAGE_WINDOW=1`. Use a fresh output root for future authorized campaigns. The preset advances initial states 0, 1 and 2 independently for each scene. No reference demonstrations are supplied.

| Case | Task | Scene | Native success predicate |
|---|---|---|---|
| Bowl Pickup | `libero_spatial/0` | Tabletop | Place the black bowl between the plate and ramekin onto the plate |
| Cream Cheese to Basket | `libero_object/1` | Floor | Put the cream cheese inside the basket |
| Wine to Rack | `libero_90/27` | Kitchen Scene 4 | Put the wine bottle on the top region of the wine rack |

Offline replay of the first Step 9 bowl episode reproduced the stop at turn 12 with 90,799 tokens reported. With the revised estimate the same 12 responses allowed a scripted 13th turn. For Luna, 256x256 PNG camera images reserve 1,024 tokens each. Other sizes and models retain the 16,384 fallback. These are estimates. Lift and release feedback includes camera snapshots for visual verification. HTTP failures retain previously reported usage and a distinct driver stop reason. The changed task set, initial states, driver and limits preclude attributing success-rate differences to any single change.

**Step 11 results.** Nine rollouts (local `outputs/three_scenes_luna/bench_summary.json`) yielded 1/3 bowl, 0/3 cream cheese and 0/3 wine. The bowl placement succeeded on initial state 1 in 26 actions. Seven episodes stopped at the token guard. Luna ended the remaining unsuccessful bowl run citing occlusion. No HTTP failures occurred. Mean actions were 25.9 and reported tokens totaled 1,793,360. In the first two floor runs butter ended near the basket while cream cheese remained away. The third kitchen run lifted the bottle but stopped before release. Grasp identity and completion within budget remain unresolved.

## Transfer criteria for Steps 12-19

- Treat the three-scene campaign as development data. Use its recordings as regression fixtures only. The policy receives task instructions, configured capabilities, camera measurements and proprioception. Keep task IDs, seed-indexed poses, recorded commands, simulator object IDs and ground-truth state outside policy decisions.
- Model the requested effect separately from execution. Pick and place requires evidence of acquisition, transport and release. Pushing may require sustained contact without closing. Opening a drawer requires motion along a constrained axis. Skip irrelevant stages. If the requested effect is unsupported or evidence is missing, expose uncertainty and preserve the direct bounded-action interface.
- Derive candidate positions, clearances, units and reachability from calibration, measurements and arm limits. Use configured cameras and arm IDs. Avoid a single-arm or fixed-resolution assumption in new policy logic. Check predictions against withheld observations and scenes. Treat contacts as supporting evidence, never proof of object identity.
- Before tuning further, reserve initial states 3-5 and separate transfer probes such as `libero_object/8` (different package), `libero_goal/6` (different receptacle), `libero_goal/5` (push) and `libero_goal/0` (drawer). These are evaluation cases only. No target-specific exceptions. Keep a new holdout if any of these cases become tuning data. Evaluate label swaps, changed distractors, occlusion, missing depth and multi-arm holds offline.
- Separate trajectory reproducibility from closed-loop competence. Report replay agreement, native task success, phase denominators, invalid actions and stop reasons separately. Account for failed requests, refusals and timeouts. Compare frozen variants on identical initial states, budgets, views and model settings. Three trials per task are exploratory. A transfer claim requires independent held-out policy runs.

### Step 12 results

Current replay (local `outputs/step12_replay.json`) matched both recorded motions and outcomes in five of seven episodes. All three recent failures reproduced (bowl state 0, cream cheese state 0, rack state 2). Three of four historical successes still succeeded. Wine-to-cabinet state 1 succeeded with drift. Bowl state 0 failed with up to 30.2 mm of position drift. Both diverged on the first omitted gripper field at action 1. Diagnostic replay (local `outputs/step12_legacy.json`) changed only the handling of omitted gripper fields and reproduced both historical trajectories and successes. Initial RGB images differed by less than one intensity level on average per camera. No policy inference was performed.

Do not revert the live hold behavior on this evidence. Explicitly test opening, retaining a wide grasp, and holding an idle arm before changing gripper semantics. Historical cabinet placement is distinct from rack placement. The replay verifies execution, not the cause of model choices. See [offline replay](testing.md#offline-trajectory-regression).

### Steps 13-17 results

LIBERO initializes each gripper command once from the settled aperture and retains subsequent explicit commands across omissions. Historical replay (local `outputs/step13_gripper.json`) now matches all four successful trajectories with the default controller, up from two exact trajectory matches. Three-scene replay (local `outputs/step17_replay.json`) matches all nine recorded trajectories, including one bowl success and eight failures. This isolates an initialization defect while preserving the evidence of policy failures.

The assisted driver checks the terminal flag between actions and records usage by phase. A label supplied during a depth read is a hypothesis. Cross-view agreement, measured arm displacement and source displacement inform recovery. The driver can defer repeated closes and unverified lateral transport. Direct bounded actions remain available. These checks cannot guarantee object identity, collision-free reachability or placement.

The driver stayed frozen during [offline transfer checks](testing.md#offline-transfer-checks). The scripted probes test whether free-space motion leads to false positive evidence across different scenes. Closed-loop transfer and autonomous success rates remain unmeasured for the revised driver.

### Step 18 results

One assisted GPT-6 Luna smoke used the Step 11 settings on the tabletop bowl task, seed 0 and initial state 0. Exclude this smoke from benchmark rates. Two oversized depth windows were rejected and three reads succeeded. After closing, Luna requested repeated transport moves without remeasuring the labeled bowl. The driver recorded four uncertainty events and ended awaiting evidence. Review of the video (local `outputs/step18_luna/episode.mp4`) shows a successful pickup. The target bowl rises with the gripper as the end effector climbs about 10.8 cm from steps 140 to 180. The bowl remains held in the last frame and the plate stays empty. The driver did not verify this lift during the rollout. The predictive token guard stopped before turn 20. Transport accounted for 83,548 of 205,477 reported tokens. Replay checks the executed actions only.

### Step 19A unseen-task failure analysis

**Decision to test.** Before spending most of the action budget on a transfer, distinguish the requested object from its strongest alternative and verify that the destination is visible. Keep the existing bounded servo as the baseline. Revisit motion only when a correctly selected pair fails.

#### Evidence from first exposures

The [episode ledger](evidence/luna/episodes.csv) records one native success in four episodes across three tasks and different policies. Each failure stopped its campaign. The remaining states are unobserved. All three failures reproduced offline (27 + 31 + 31 accepted actions). Replay reproduces actions, not the model's reasoning.

| Campaign / state | Selection and outcome | Tokens through transfer request | Later tokens |
|---|---|---:|---:|
| [09](evidence/luna/campaign-09.json) / 0, ketchup | D to J. Milk selected. The survey hid the basket, no raised ring was measured and J was floor. Transport interrupted. | 3,814 | 214,848 |
| [10](evidence/luna/campaign-10.json) / 0, dressing | H to G. Correct bottle and basket. Native success. | 3,719 | 0 |
| 10 / 1, dressing | E to F. Ketchup placed in basket. Luna requested status, then claimed completion. Native failure. | 3,723 | 13,647 |
| [11](evidence/luna/campaign-11.json) / 0, BBQ sauce | D to F. Ketchup placed in basket. Luna observed and ended uncertain. Native failure. | 4,005 | 11,139 |

Counts use the first two assistant requests versus all subsequent requests in the local transcripts. Later calls used 239,634 of 254,895 tokens (94.0%). Campaign 09 alone accounts for 214,848 of those later tokens. These are historical costs, not a forecast under the newer 75,000-token cap.

- **Identity.** All four preparations offered three tall candidates. The failed dressing run measured E at 146.7 mm and G at 146.4 mm. Both satisfy the side-grasp check. Tags change with the observation. Geometry filters grasp compatibility but cannot establish product identity.
- **Visibility.** Only campaign 11 used a front-camera calibration query in preparation. All four used the old 256-pixel front view. The new 512 view and revised survey are plausible improvements. There is no live evidence yet that they resolve identification. A projected center can still be obscured.
- **Execution.** Correct scripted selections passed 9/9 on the exposed tasks. The [sim fixtures](../tests/sim/test_libero_via_mcp.py) choose nearest regions using known pixels and check the presence of front crops. They do not test Luna's choice or prove every crop is correctly associated.
- **Recovery.** Both wrong-bottle placements consumed 31/40 actions, leaving nine. The successful dressing run needed 29. A complete second attempt is unlikely to fit. The authoritative native result correctly rejected the false completion claim.

#### Proposed implementation order

1. **Make selection errors measurable.** In the driver and benchmark summary, record the observation step, candidate letters, camera dimensions, measured shapes, selected pair, transfer stage, native result and token/action counts before and after transfer. Distinguish missing candidate, wrong selection, wrong destination, failed lift, transport interruption, release and unverified completion. Use reviewed annotations only in evaluation. Keep simulator identities, task IDs and known pixels out of the policy. Require all four archived cases to receive the expected classifications, with unknowns explicit.
2. **Validate the views before changing prompts.** In [grounding](../src/driver/grounding.py), compare projected centers with visible depth at the same step and flag inconsistent, clipped or overlapping crops. Test shuffled candidate order, a missing target, two similar-height objects, camera occlusion and stale letters after motion. Check front-to-overhead correspondence against reviewed images on all nine exposed states. Require no incorrect associations marked usable. Track abstentions and require usable source and destination evidence after at most one refresh per state.
3. **Resolve ambiguity before closing.** In [the assisted driver](../src/driver/llm_agent.py), replace the unconditional instruction to transfer immediately when competing candidates remain. Ask for a distinguishing visible feature and the strongest alternative in the existing selection call. Use the same rule for non-text cues and spatial relations. When evidence is missing or contradictory, allow one targeted view if the remaining budgets cover inspection and transfer. Reacquire letters and depth after movement. Otherwise return an explicit unresolved selection. Test that ambiguous cases cause no close command and clear cases retain the two-call path. Do not infer correctness from model confidence alone.
4. **Bound recovery and verify outcomes.** After release, inspect the native result before allowing a success claim. Record native success separately from confirmed release. Permit an honest unsuccessful finish. Stop repeated observations or identical probes without new evidence after one refresh. Budget a retry from observed action costs for the current grasp strategy. Never start a new transfer when it cannot fit. Mock false completion, frozen frames, insufficient budget and a successful first attempt.
5. **Verify without contaminating the holdout.** Run Ruff and unit/mock tests, then the 18 scripted placements and 25 other LIBERO checks. Require no regressions. Report candidate coverage, wrong-object closes, abstentions, native results and tokens separately. Scripted checks cannot establish semantic accuracy. If separately authorized, compare paired 256/512 views on exposed states with the same model and prompt before attributing gains to resolution. Count all model requests against an explicit budget.

#### Live acceptance and cost

Freeze the commit, camera profile, prompt, model and settings. Preselect an unused transfer task before inspecting any image, preferably from a different scene family with non-text cues. Check prior references, fixtures and run inventory for overlap. Run it first, then bowl, cream cheese and wine. Use seed 0, states 0/1/2, no demonstrations, 40 actions, 180 seconds, 75,000 tokens and one recent image window per episode. Count every attempt including abstentions. Stop on failure, replay offline and retire any exposed holdout used for development.

Require **12/12 native successes on one revision**, no wrong-object closes and no false success claims. Report release confirmation separately. Compare median tokens per success, total spend and worst failed recovery with the historical data. This gate tests repeatability on four tasks, not broad cross-suite generalization.

At the Luna checkpoint two of 24 paid episodes remained. The SOL baseline below used one. A fresh twelve-episode campaign now needs at least eleven additional authorized episodes (35 total if all twelve pass). The 900,000-token campaign estimate assumes a 75,000-token limit compatible with the chosen model. The new T701 task follows the LIBERO gate.

### SOL baseline before Step 19A implementation

[Rollout GIF](evidence/sol/bbq-state-0.gif) and [benchmark summary](evidence/sol/bbq-state-0.json). GPT-6.1 SOL passed `libero_object/3` at seed 0, state 0. It chose G (BBQ sauce) and F (basket), released the bottle and reached native task completion in 34 actions, two model calls, 4,320 tokens and 27.536 seconds. Local replay matched all 34 actions and native success. One exposed case gives no evidence of a fresh streak.

The only runtime change was SOL API compatibility. Use Responses with low reasoning effort and stateless input. Luna remains the default. The 75,000-token guard blocked one launch before inference and Chat Completions rejected two launches before any model response. All three recorded zero tokens and zero actions. The completed episode used the 150,000-token ceiling because five fallback image reserves alone total 81,920. Keep the 40-action, 180-second limits and one recent observation. No Step 19A selection or motion changes were applied.

Campaign 11 used Luna, Chat Completions and a 256-pixel front view. SOL used a 512-pixel view. The different results cannot establish which model is better. Keep this separate from the historical 22 Luna episodes. Paid usage now totals 23/24 episodes and 1,763,759 reported rollout tokens. Ruff clean, 170 unit/mock, one LIBERO interface test and the scripted BBQ state 0 passed.

### Step 19 evaluation history

The original protocol was to freeze the policy for one campaign on `libero_spatial/0`, `libero_object/1`, `libero_90/27` and held-out `libero_object/4`, in that order. No demonstrations. Require three consecutive native successes on initial states 0, 1 and 2 per task at seed 0. The held-out task did not appear in the archived run results or the Step 17 test matrix. Use `pai bench --env libero --tasks libero_spatial/0,libero_object/1,libero_90/27,libero_object/4 --require-streak --legs 3 --model gpt-6-luna --policy assisted --seed 0 --init-state-index 0 --max-model-actions 40 --max-wall-seconds 180 --depth-images --out-root outputs/streak_luna_01` with `PAI_LLM_EPISODE_TOKENS=250000` and `PAI_LLM_IMAGE_WINDOW=1`. Each passing campaign requires 12 successful episodes with the same policy. Stop on failure, replay offline and use a fresh output root for the next revision. The revised ceiling is 24 paid episodes and 6M budgeted tokens across campaigns.

[Attempt 01](evidence/luna/campaign-01.json) failed on the first state after an empty closure. 220,354 tokens in 30 turns (7,345 per turn, compared with 10,815 over 19 turns for Step 18). The episode cost in tokens increased despite the smaller requests. Replay (local `outputs/streak_luna_01/replay.json`) matched all 12 accepted actions. An off-center depth window mixed the rim with nearby surfaces. A new regression uses those two initial depth windows and measured geometry to complete a scripted placement. Keep this separate from autonomous success.

Attempts [02](evidence/luna/campaign-02.json) and [03](evidence/luna/campaign-03.json) chose furniture and a distractor respectively. Offline replay matched both. The assisted driver now presents current RGB crops with lettered regions and estimates bracketing pairs in image space. The bounded context retains four recent tool exchanges and a fresh memory summary. [Attempt 04](evidence/luna/campaign-04.json) completed the three bowl states using 17,183 reported tokens in total. The first floor attempt selected a can. Replay matched all 19 actions. Further changes cover small and overlapping regions, elevated containers, free-hand surveys, side entry and explicitly selected inclined surfaces.

For the next frozen campaign, order the tasks as kitchen, floor, tabletop, then holdout to detect costly failures earlier. The three successful bowl runs remain attributed to their original revision. The pass criterion is a fresh 12/12 on one revision. An episode ends immediately on native simulator success, including when the target first contacts the destination while gripped. Record these cases separately from verified releases.

[Attempt 05](evidence/luna/campaign-05.json) stopped on the first kitchen episode. The initial source measurement included the gripper. The policy changed candidates instead of clearing the view. Offline replay (local `outputs/streak_luna_05/replay.json`) matched 13 accepted actions. The next assisted revision uses a short visual selection prompt before manipulation, a one-time survey suggestion on occlusion and a same-pair retry suggestion for an explicitly inclined target. The nine scripted selections reached the native goal across the development states after correcting one clipping warning on a well-supported ring.

[Attempt 06](evidence/luna/campaign-06.json) picked the short distractor, with 17 actions reproduced (local `outputs/streak_luna_06/replay.json`). A new preparation step chooses top or side grasp from the front view, surveys for side entry, and checks up to eight candidate windows while preserving depth budget for corrections. [Attempt 07](evidence/luna/campaign-07.json) succeeded on rack state 0. In state 1 the gripper carried the bottle toward a narrow edge crop. Replay (local `outputs/streak_luna_07/replay.json`) matched 39 actions. Suppress embedded edge features when a wider region is available and flag narrow inclined destinations. Preparation and transfer are driver-only tools. They obtain measurements via MCP and honor session budgets.


[Attempt 08](evidence/luna/campaign-08.json) averaged 5,969 tokens per successful kitchen episode. On the floor Luna placed butter in the basket. Replay (local `outputs/streak_luna_08/replay.json`) matched all 31 actions. The next revision inspects similarly thin candidates from behind, refreshes overhead letters, and presents a rotated wrist detail when the candidate can be matched. The scripted test checks that association separately from the native result. Nine approved episodes remain, so report per-task streaks separately from the single-revision 12/12 gate.

[Attempt 09](evidence/luna/campaign-09.json) completed all three floor placements at 3,698 reported tokens per episode. The held-out ketchup task failed after the survey hid the basket. The model targeted milk and an empty floor patch. Replay (local `outputs/streak_luna_09/replay.json`) matched 27 actions. This task is now development data. Reserve `libero_object/2` as the next unseen task, selected by unused task index before inspecting its scene. Five approved episodes remain. Use a 75,000-token ceiling per episode to limit recovery costs.

[Attempt 10](evidence/luna/campaign-10.json) passed state 0. In state 1 Luna placed ketchup instead of dressing and called finish. Native failure stands. Replay (local `outputs/streak_luna_10/replay.json`) matched 31 actions. The driver now projects measured overhead centers into front crops using one same-step calibration query. A container survey retreats from the workspace, a flat floor fails the destination check, and a fitted rim supplies the placement center. Record the next unused task index `libero_object/3` before any evaluation. Three approved episodes remain, 1,744,295 reported tokens used.

[Attempt 11](evidence/luna/campaign-11.json) placed ketchup instead of BBQ sauce. The model acknowledged uncertainty. Replay (local `outputs/streak_luna_11/replay.json`) matched all 31 actions. The front camera now renders at 512 square with independent per-camera dimensions. Wrist and overhead remain 256. The labels are readable and all three scripted BBQ placements passed. This does not verify live identification. Two episodes remain, insufficient for three consecutive unseen successes. The three sample streaks belong to different revisions. Keep the new T701 task pending until the LIBERO gate passes.


Camera regression gate: 18/18 scripted placements and 25/25 other LIBERO checks passed across targeted runs. The contact test initially clipped its depth query at pixel 255. Its rerun passed with the configured front frame bound and the same orientation assertions. No paid episode has evaluated the new 512 front camera.
