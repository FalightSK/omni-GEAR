# Roadmap (Historical Archive)

> **Archived (2026-12-13):** This file is preserved as historical evidence for Phases 0–2 and the Milestone-1 / consistency campaigns. For the active execution plan and live progress tracker, see [`docs/plan.md`](plan.md).

Working mode: part-time, exploratory. Each phase ends with something runnable.

## Phase 0 — Core scaffold

**Status: complete (2026-11-29).** Exit criterion verified: a scripted MCP client completes a mock episode end-to-end; 37 tests green (`unit` + `e2e_mock`), ruff clean. See `docs/control-contract.md` for the frozen v1 spec.

- Project layout, packaging, tooling (conda env `pai`, lint, pytest with markers `unit` / `e2e_mock` / `sim` / `smoke_llm`).
- MCP server + tool schemas (`observe`, `act`, `status`, `finish`), with a `--mock-env` launch path and selectable stdio/HTTP transport for tests.
- Session, capability handshake, budget accounting.
- Bounded delta-EE servo controller against a **mock environment**.
- **Scripted replay client** (first-class in-repo artifact): drives episodes via MCP with fixed action sequences.
- Always-on decision recording: `decisions.jsonl` (tool-call events) next to `result.json`.
- Control contract v1 frozen (`docs/control-contract.md` draft → spec).
- CLI skeleton: create session, drive with scripted tool calls, record results.

**Exit criterion:** scripted (non-LLM) client completes a mock episode end-to-end via MCP, with `result.json` + `decisions.jsonl` recorded.

## Phase 1 — LIBERO adapter, Milestone 1, live viewer, LLM smoke

- LIBERO adapter under WSL2 (identity, control profile, native calls, success check).
- Observation pipeline: multi-camera RGB + proprioception; recording (`episode.mp4`, `observations/`, `decisions.jsonl`), `result.json`.
- Minimal **live viewer**: `--live` serves MJPEG video + SSE decision feed + a bundled single-file HTML page on localhost (see [testing.md](testing.md)).
- **LLM smoke tests (`smoke_llm`)**: Orca subagent as the robot policy (task + action budget prompt, cheap model); deterministic watchdog + monitor agent for analysis. Never a merge gate.
- First end-to-end milestone: **model completes LIBERO `libero_spatial/0` zero-shot through the harness**, driven by any MCP-capable client (subagent or interactive session).

**Status (2026-11-29, campaign paused by user):** adapter complete and verified (`tests/sim` green via real MCP in WSL2, incl. `episode.mp4` recording). **Milestone 1 attempted — not yet achieved.** Nine zero-shot LLM runs of LIBERO `libero_spatial/0` (evidence per run in `outputs/milestone1*`: `result.json`, `decisions.jsonl`, `episode.mp4`):

- Full harness stack proven end-to-end with real models (OpenCode Go gateway: `glm-5.3-flash`, `gpt-6-luna`): MCP tool loop, bounded servo, budget accounting, artifacts.
- Best run (attempt 8, `gpt-6-luna` + birdview camera): complete grasp→carry→descend pipeline, gripper fully closed 37 acts, descended to surface at the plate area — placement not verified before budget.
- Blockers identified from decision logs: (a) high cross-run policy variance at temperature 0.2 (stall loops, early finishes), (b) visual target localization / placement precision — the documented GPT-GEAR weakness, (c) one config interaction (budget vs `steps_per_action`) fixed mid-campaign.
- Harness improvements landed during the campaign: birdview camera (multi-view observation), `camera_names` pass-through fix in the adapter, tool-error transparency in the driver, action params recorded in `act_accepted` events, decisive-grasp/release-low prompt guidance.
- Model-access findings (see D-018): vision capability varies within the same gateway family — verify with `scripts/check_model_access.py` before runs.

**Next options (unstarted):** more attempts across models (`gemini-4-argon`, `claude-haiku-5-5`) / seeds / init states; prompt iteration from decision-log evidence; then Phases 2–4 as planned below.

**Exit criterion:** Milestone 1 green — recorded episode, official success result, and a watchable live/replayed run.

# Milestone 1 — ACHIEVED (2026-11-30, attempt 19)

**`libero_spatial/0` completed: `success: true, reason: task_complete, stop_reason: environment_ended`** — the environment's own predicate confirmed the pick-and-place. 23/80 model actions, 36 turns, 2 depth queries, few-shot (text-steps reference). Evidence: `outputs/milestone1_attempt19_sane/` (result.json, decisions.jsonl, transcript.json, episode.mp4, observations/).

### Consistency round j (2026-12-06/07): controller lever closed, grasp cycle mechanically verified, execution reliability is the binding constraint

**Controller-layer orientation authority — measured and REJECTED (D-037).** The D-032 Phase-3 path (stiffer OSC rotation gains) was probed (`scripts/wsl_probe_orkp.sh`): rotation kp 300/450/600 prevents the catch entirely (jaws close on nothing) and spikes the tilt to 97-166° during the contact fight. The soft passive hold is the bite mechanism — contact compliance lets the jaws roll into the rim. This closes the controller lever with evidence; `ArmProfile.orientation_kp` stays plumbed (optional, unset).

**The grasp cycle is now mechanically verified END-TO-END (2/2 seeds, `scripts/wsl_probe_fullcycle.sh`)** — touch-servo stall-catch (walk 5 mm/step toward the bowl on empty closes; stall <0.45 = catch; converge ≤8 close acts from any Y offset +2..+6 cm and X −1..+2 cm) → cradle lift (1 cm/act; the bowl rides the closed-jaw cradle ~4 cm below the EE at a fixed (+4.5, −4.5) cm offset; ratio reads ~0.95 during the ride = NOT "closed on nothing") → cradle carry (1-2 cm/act lateral, verified across the table) → release (descend to z≈0.96, open; the bowl drops onto the plate). The reference (`configs/references/libero_spatial-0.json`) teaches this complete cycle with the verified numbers.

**Eight legs (j1-j8) on the evolving recipe: 0/8.** Per-leg forensics (readers `scripts/read_j*.py`): every failure decomposes into rule-execution variants, each addressed in the reference (all committed): j1 fabricated a budget exhaustion; j2 followed the old deep-centered waypoints and the cavity pinch self-ejected on lift (deep closes removed); j3 closed at z=0.96 instead of 0.93; j4/j5 both caught (stall 0.098/0.12) then DESTROYED the catch by reopening to "verify" (the stall decision is now unconditional: <0.45 = catch, never reopen — the lift IS the verification); j6 ended on the tilt wall (settled 80.9°) before any close decision; j7 followed the z-precondition but aborted the close depth on hand/table contact (now taught as expected and harmless); j8 executed the full loop textbook (stall → no-reopen → 1 cm lift → depth-verify → honest retry ×3) but its stalls refused to ride despite in-window X offsets — episode-state variance not reproducible dead-reckoned.

**The recurring killer is the tilt random walk** (j3: 76°, j6: 80.9°, j7: 72°, j8: 91° settled). Contact events add tilt; the settle-retreat cycle recovers it only in comfortable configurations; episodes that grind past ~2-3 failed closes hit the 60-75° guard band and stop honestly. The walk is inherent to the compliant bite (D-032/D-037) — no restoring authority exists at any layer that does not destroy the catch itself.

**Conclusion:** the method is no longer mechanical-limited — the full grasp cycle is verified and taught — it is **execution-limited**: the recipe requires holding ~±1-2 cm precision on two axes plus conditional rule-following across ~50 turns, and gpt-6-luna's closed-loop execution delivers ±2-3 cm with per-run rule-interpretation variance. Rate across the last 14 valid legs: 2/14 (both fast first-or-second-close successes). Next levers, in order: (1) 3-5 more legs on the current (fully-tightened) recipe for a clean rate estimate; (2) the perception-side micro-adjust loop (wrist-camera close-up servoing for sub-cm centering — Phase-2b entry point); (3) model sweep is LOCKED (gpt-6-luna is the baseline per user directive).

What it took — the harness had to become trustworthy before the model could succeed. The causal chain of the campaign's 18 failed attempts resolved into five harness bugs, each found by refusing to blame the model and probing the sim directly:
1. **D-023 — the model never received a single image** (attempts 1–13): the driver's observe handler dropped the MCP `ImageContent` blocks silently.
2. **D-022 — 128px vision** (half of GPT-GEAR's resolution).
3. **D-026 — depth probes of the robot's own arm** were indistinguishable from objects → `on_robot`/geom flags.
4. **D-027 — the scene never settled**: init states place objects at non-resting poses (bowl hung 7.2 cm high and fell); the verified grasp envelope (EE z 0.878–0.938) was unknowable in a free-falling scene.
5. **D-028 — the saved frames were upside-down** (raw GL bottom-left origin; mj_ray-grid verified 0.358 m → 0.035 m after flip): every image the model saw was vertically mirrored and every depth reading was taken from the mirrored frame — this alone explains the "frame mapping" failures of attempts 15–17.

Attempt 19 ran with all five fixed plus the Phase-2 core (D-024 bootstrap grounding, D-025 one-time text-steps reference): the model identified the target by the instructed spatial relation, approached, grasped at the verified height, verified the grasp via `gripper_ratio`, carried, and released on the plate on the first supported attempt.

**Status: implemented and verified (2026-11-29).**

- **Probes:** robosuite 1.4.0 depth = raw GL window buffer (linearize with the render context's `frustum_near/far`); camera axes = `cam_xmat` columns; image rows go DOWN while mujoco's Y_cam points up, so `u = cx + f·(X·rel)/z`, `v = cy − f·(Y·rel)/z` — verified by ray-casting a 5×5 grid around the projected bowl (hit error **1.8 cm**) and a full-frame ray/depth structural comparison (`outputs/ray_full.png`).
- **`read_depth(camera, region)`**: shipped — bounded region (≤32×32 px), world-frame `center_3d`/`closest_3d`/points + stats, own `depth_queries` budget (default 40), `depth_query` events; observe-first rule; mock gets exact analytic depth. Tool schemas in the driver now come from MCP `list_tools` (auto-adapts to new tools).
- **Briefing (`get_briefing` + handshake + system-prompt injection)**: shipped with env-declared robot specs and action principles for both environments.
- **Verification:** 48 unit+e2e tests green; sim-tier LIBERO tests green including `read_depth` bowl localization via real MCP (best point within 8 cm of env-internal ground truth; known caveat: hollow bowls read their interior — `closest_3d` addresses this).
- **A/B legs recorded:** attempt 10 (depth-on): model never called `read_depth` (variance). Attempt 11 (depth-on, instrumented with new per-episode `transcript.json`): model called `read_depth` 6× and acted 7×, then self-terminated "unable to reliably identify and grasp the specified bowl". Notable observation: the task says "black bowl" but the bowls render metallic-silver — a perception/naming mismatch worth studying.

**Resume options:** prompt emphasis on depth-first localization; task-instruction disambiguation experiments; more attempts across models/seeds; then Phases 2–4 as planned below.

### Consistency round k (2026-12-07/08): the guided-tool pipeline — 3 successes, every stage instrumented

**User decision (2026-12-07):** adopt Option A — the harness executes the verified close walk (`guided_close`, D-040), because 12 legs had failed one at a time on close-loop discipline while the mechanical walk was probe-verified.

**Built and landed (all committed):**
- D-038: persistent position anchor for hold acts — probe 1.9 measured zero-delta holds random-walking [+23,−44,+38] mm with tilt 3.2→51.3° (the OSC per-act goal re-baselines to the sagged pose); the anchor collapses hold drift to ~5 mm. Per-act delta execution verified accurate (1-4 mm, clean AND tilted) — the "execution error under tilt" suspect was CLEARED.
- D-039: driver state echo (rolling depth history + last close injected into act results) + the budget-claim rule (j1 fabricated an exhaustion).
- D-040 `guided_close`: gate → hover-locate (3×3 depth grid, D-042) → descend → move_out → pair-close walk (the jaws need ~2 acts to finish their sweep — single-act closes only half-sweep and read empty everywhere) → ride verification (D-041: stall/pinch candidates are lift-4 cm + wrist-cam depth-probed; false wedges rejected in-call) → caught/rejected_catch/oscillated/settle_first.
- D-041 ride verification: real catches confirmed by the bowl's elevated reading through the wrist cam; false wedges rejected without a tilt cost.
- D-042 `depth_query(min_world_z)`: elevated-points centroid — the locate finds the bowl via its RIM RING (a ring's centroid sits over the centre), wrist-cam only (the birdview's elevated filter caught the arm, k28), run at the HOVER (at the close depth the wrist cam reads its own jaws, k30).
- D-043 `fingertip_positions()`: the walk targets the TRUE kinematic jaw-tip XY — at 33° tilt the quat estimate is ~4 cm off; probe-verified the walk stalls at tilt ~3° and never at 33° uncompensated; with true tips the offline catch rate is 5/5 at catch-time tilt ~49°.
- D-044 `guided_release`: descend-until-resting (depth-verified), open, settle, verify the placement — 4 carried runs had released off-target (k6/k7/k19/k29).
- Reference: localization-trust rule (earliest clean read wins, k1), close-precondition (never close above 0.94), palm-contact-is-expected, settle-before-finish after release, depth-verified release descent, tilt guard realigned to the compensated reality (<50 grasp normally, 50-75 one more attempt, >75 stop).

**Rate:** k5 ✓, k23 ✓, k33 ✓ (all `environment_ended` task completions, 18-22 acts); k6/k7 released on the plate but finished before the predicate evaluated (the settle-before-finish rule landed after them). ~1/3-1/5 in the late legs vs 0/8 in round j. **Offline, the tool catches 5/5** from a fixed start (`scripts/wsl_probe_gcrate.sh`) — the in-leg residual is the bowl's micro-position after model-driven approaches (the ±3 cm locate grid cannot resolve sub-cm nudges) and the tilt wobble at rest (the settled tilt OSCILLATES: 25→57→20 — any fixed gate sometimes blocks; the current gate is 48° with `tilt_wait_acts`=10 holds waiting for recovery).

**Next levers:** (1) more legs on the current config for a clean rate; (2) a deeper locate grid / a second locate pass after descending; (3) the tilt-wobble gate (a median-of-3 settled tilt instead of a single reading); (4) RoboDojo / Phase 2 queue configs — the harness mechanisms are all scene-independent; scene knowledge lives only in the reference package.

### Round l (2026-12-10): 0/3 — the wobble high-phases and empty closes dominate; the restore lever parked with evidence

**Batch (offline-validated first, per the discipline):** the median-of-3 settled tilt gate (D-049), the native-counter alignment + the terminated-episode graceful end (D-050), `tilt_axis_deg` in the proprio (D-048). Tier 0-1: 99 unit+e2e green, ruff clean. Tier 2.5: `wsl_probe_gcrate.sh` 5/5 caught through the session (the median gate in the path); the offline E2E honest through the env's horizon — catches now land on attempt 3 from the fixed start (deterministic chaos reshuffled by the gate's 2 extra settled holds), and a 3-attempt close does not fit the env's 1000-step horizon, so the episode ends before the carry with honest verdicts.

**The legs (gpt-6-luna, seed 0, init 0, few-shot; 3 legs = the user's round minimum):**
- **l1 ✗** — the model reached the taught close waypoint at settled tilt 19.7° and ran `guided_close` twice (`exhausted` → `rejected_catch`), then the wobble's high phase (77.3°) exceeded the 75° abort on the retry. Honest exit, no fabrication. 25 acts.
- **l2 ✗** — clean bounded descent to the waypoint, `guided_close` `exhausted` (the trace shows NO bowl contacts — the jaws closed empty at the reference offsets), retreat + re-localize, retry → `aborted_tilt`. 15 acts.
- **l3 ✗ (the closest)** — attempt 1 `rejected_catch` (28 acts), attempt 2 **caught** (12), the model carried, `guided_release` → `not_placed`, and the horizon was exhausted (990 native steps) — no retry budget. 14 acts.

**Rate: 0/3** (round k late legs: ~1/3). The failure anatomy is now uniform and honest: (1) the tilt wobble's high phases (49.7°→57.6°→77.3° across holds) consume the retry budget; (2) the walk closes EMPTY at the reference offsets — the bowl's micro-position after the model's approach differs from the reference trajectory's (the ±3 cm locate grid cannot resolve sub-cm nudges); (3) when a catch lands, the horizon is too spent for the release + a retry — the FIRST attempt must land. The median gate did not convert legs at n=3 (it passed the gate correctly in every walk; the wobble killed the legs at the ABORT limit, above the gate).

**Next levers (ordered by the measured failure anatomy):** (1) a **contact-driven close** — the walk's pair-closes stop-and-shift when the touching list never shows the bowl (a lateral search instead of 9 blind pairs), raising the first-attempt catch rate and freeing horizon; (2) the release's placement verify failed in l3 with the bowl measured at the plate — audit the hang-offset carry rule against `not_placed` (the offset was measured once, the release drifted); (3) the wobble's high-phase abort (77.3°) is above the gate — a settled-tilt abort limit bump is cheap but only buys retries the horizon may not fund; (4) the reference's approach stage should teach a VERTICAL descend explicitly (the models still shortcut diagonally — turn 9 in l1/l3).

### Round m prep (2026-12-10): the rotation channel was SIGN-INVERTED; the orientation anchor adopted — the catch transformed, the carry cradle is the residual

**The batch (all offline-validated for the catch):** the rotation-channel negation + the orientation anchor (D-051's update; the user's design point: parallel-mode grasp, ~0 quaternion control — the harness holds the down-facing wrist). Measured: the tilt holds 3-10° under holds (was a 25-77° random walk), recovers ~11-14° deliberate tilts to ~3.5° in 3 acts, the catch walk lands **5/5 in 3 acts at tilt 3.9°** (round l's legs: 11+ acts at 42°, empty closes), and the offline E2E catches **5/5 on attempt 1** (round l: attempt 3). 104 unit+e2e green.

**The measured residual (blocks the round-m legs until fixed):** the vertical catch holds the LIFT by wall friction and drops the bowl when the CARRY starts (the offline E2E 5/5: the post-release GT returns the bowl to its original table spot; the release's precondition reads bowl_contacts=0). The old tilted catch accidentally cradled the rim ACROSS the open jaw tips — the old carry rode the whole way at gripper_ratio 0.01 with the bowl bridging the two tips. **The fix (next):** an open-and-settle cradle step in the post-catch sequence (open the jaws slightly under the lifted bowl, let the rim settle onto the tips, verify the bridging by depth) before any carry; the carry cadence returns to 0.01 m/act.

### Round m (2026-12-11): the squeeze carry + the endgame teaching — **m4 SUCCESS (task_complete)**; m1-m3 mapped the model's endgame gaps

**The batch (all offline-validated):** the cradle attempt was measured and REVERTED (the vertical catch holds the ring at the tips' SIDE, not their tops — opening mid-carry drops the bowl straight down; measured 5/5); the SQUEEZE CARRY is the mechanism — the lift and carry keep gripper 1.0, the release opens at the end (D-052). The offline E2E places 5/5 and the predicate completes the task at 379/1000 native steps. Plus the release's seated-criterion descent (a perched bowl also "stops following"; the loop now descends until stable AND at the seated rim height, pushing the bowl off the perch onto the plate).

**The legs:** m1 ✗ (placed 2× then re-grasped the placed bowl, 30+ acts wasted — no finish rule); m2 ✗ (flawless 18-action execution: caught 3 acts, carried 16, released placed, settled, status → predicate false → finished honestly — the bowl was perched, not seated; the seated-criterion descent fixes the tool side); m3 ✗ (the release's push slid the bowl off the plate edge — the hang offset drifts during the carry — then 40+ acts of hand-closing recovery that never held; the RECOVERY RULE landed: re-run guided_close, it re-catches in 3-4 acts); **m4 ✓ — `task_complete`, `environment_ended`, the predicate fired at 14 model actions / 12 acts, the leanest leg ever** (caught in 3 acts, the squeeze carry, the release placed with the seated descent, the finish rule verified and stopped).

**Rate:** 1/4 in round m, but the failures are sequential teaching gaps, each closed: m1 → the finish rule; m2 → the seated criterion; m3 → the recovery rule; m4 → the first leg on the complete config, and it succeeded on the first try at 14 actions. **m5 ✗ / m6 ✓ — the complete config runs 2/3 (m4 ✓ 14 actions, m5 ✗ 19, m6 ✓ 17): at the 60% target for the first time.** m5's model followed the endgame rules exactly (2 releases → the retry budget exhausted → honest finish at 16 acts/377 native) — its failure is the carry's landing precision (a perched bowl again), and the rim-height reading cannot diagnose it (m4's success read 0.9305, m5's failures 0.939-0.941). **The scene_gt diagnostics are now in the recorded result** (`4f505c6`): the next failed leg states the bowl's actual GT position. **The raw-prompt comparison:** the round-j legs were the raw model with minimal tools — **0/8**; the harness's guided tools are why any leg completes at all, and the model's cost fell from 18-22 acts (round k) to 12-19 (round m).

**Next:** m7-m9 to extend the complete-config sample (the consistency claim needs more n); m5-class failures now come with the bowl's GT for the landing-precision fix; then the wall-clock goal and the second task as the generality check.

### GPT-GEAR comparison and plan (2026-12-11): what they do, where we stand, what to adopt

**What GPT-GEAR does (their paper arXiv 2610.28259 + the design decisions we already borrowed):** a research evaluation harness for LLM robot control — the bounded delta-EE servo `act` interface (D-004), the two-interpreter process split (D-005), 256×256 cameras (D-022), a systematic SR+token-cost evaluation across tasks, an observation-history mechanism behind `observe` callbacks, and an ICL (in-context learning) pipeline. Their depth ablation found their back-projection tool their WEAKEST depth option — our EE-relative `rel` block (D-031) already answers that lesson.

**Where we stand vs them:**

| Their mechanism | Our status |
| --- | --- |
| Bounded delta-EE servo | ✅ Adopted (D-004) — plus the anchor (D-038) and the measured sign-inversion fix (D-051), which they do not document |
| Two-interpreter split | ✅ Adopted (D-005) |
| 256×256 cameras | ✅ Adopted (D-022) |
| EE-relative depth output | ✅ Adopted and improved (D-031: their weak back-projection replaced by `rel` + `closest_3d_rel_ee`) |
| Observation history / retrieval | 🟡 Partial — the driver state echo (D-039: the rolling depth history + the last close); no structured retrieval |
| ICL pipeline (the experience → exemplars) | ❌ Missing — our few-shot reference is static, hand-authored text |
| Systematic SR+token bench across tasks | 🟡 Partial — the rounds are manual (`read_kleg.py` one reader at a time); no one-command aggregate |
| Dense depth map to the model | ❌ Missing — we return region stats + `rel`; their ablation says dense maps beat back-projection |
| Zero-shot scene adaptation | ➕ We are AHEAD — D-054 (the runtime-derived close depth) targets what their calibrated references presumably bake in |

**The plan, prioritized against the consistency demand:**
1. **`pai bench`** — one command: N legs per task → the aggregated rate, the acts, the stop-reasons, the wall time (the GPT-GEAR eval methodology, industrialized). This turns "2/3, n=3" claims into cheap n≥10 measurements and is the direct answer to the consistency demand.
2. **The observation history** — extend the state echo (D-039) to a bounded, structured store with retrieval via `status`: the past tool results' key facts (the localizations, the verdicts, the offsets), queryable when the model needs to re-decide. The user's earlier "memory may be insufficient" point.
3. **The ICL flywheel** — after each successful episode, extract the decision points (the localization → the catch → the carry → the release verdicts) into a dynamic exemplars section the few-shot reference serves. The consistency gains compound: the system's own successes teach the next episodes.
4. **The dense depth overlay** — `read_depth` gains an optional annotated depth image for the region (their ablation's strong option; cheap for us since the depth pipeline exists).
5. **D-054 zero-shot** — continue (the `resting_z` derivation next); this is where we exceed GPT-GEAR's design rather than match it.

### Full testing (2026-12-11): task 0 at 2/3 on the complete config; task 1's first legs map the carry-slide gap — the GT diagnostics driving every fix


**Task 0 (libero_spatial/0), the complete config:** m4 ✓ (14 actions), m5 ✗, m6 ✓ (17) — **2/3, at the 60% target**, 12-19 model actions per leg.

**Task 1 (libero_spatial/1), the first LLM legs — 0/3, each failure measured by the scene_gt diagnostics and each fix landed:**
- **t1 ✗** — caught (5 acts), placed ×2, predicate false. Found: `_finish` dropped the `scene_gt` diagnostics (fixed, `3878e85`).
- **t2 ✗** — **the GT diagnostic's first catch**: the bowl ended HELD 11 cm below the EE above the plate (the release's open left the rim bridging the open jaw tips — the peg catch), AND the seated-height push criterion (597368e) had SHOVED the light plate 2 cm across the table. Fixed (`432c854`): the push reverted; the release now reads the bowl before the open and, if it still reads held, passes the ring down (max 2×1 cm) until the reading drops. Offline regression: task 0's E2E 5/5 unchanged.
- **t3 ✗** — caught (2 acts!), but the carry's squeeze let the bowl SLIDE 4.8 cm off its measured hang (the squeeze is a friction hold, not rigid) — the release honestly refused (`not_placed` with the bare-plate reading, then `not_carrying`), and the model did NOT re-run `guided_close` (the recovery rule not followed; 59 actions of hand attempts). The plate stayed put this time — the shove fix holds.

**The residual (the next fixes, in order):** (1) the hang-slide — the carry's landing precision is bounded by the squeeze's friction; candidate: the model re-measures the offset right before the release (the bias cancels against the catch-time measurement) and corrects the EE; (2) the recovery-loop compliance — when the release returns not_carrying and the close subgoal's budget has room, the model must re-run guided_close; if teaching alone won't carry it, the tracker resets the carry/place budgets on each new caught verdict (a chain-restart semantic).

**The honest score:** task 0 **2/3** on the complete config; task 1 **0/3** on legs that each isolated one measured gap (all tool-side gaps now fixed; the model-side loop is next). The GT diagnostics turned every failure into a measurement instead of a guess.

### Generality check (2026-12-11): task `libero_spatial/1` passes 5/5 offline with ZERO code changes



The second task ("pick up the black bowl next to the ramekin and place it on the plate") uses the same object family (akita black bowl / plate / ramekin) at new positions: the bowl [−0.195, 0.315], the plate [0.070, 0.188]. The generality claim — "the harness mechanisms are scene-independent; scene knowledge lives only in the reference package" — was tested by authoring `configs/references/libero_spatial-1.json` as a **data-only patch** of task 0's package (the centre_prior, the 9 trajectory waypoints, the plate-centre mentions; the procedure numbers, teaching steps, and subgoals transfer verbatim), generated by `scripts/author_ref_task1.py` and validated through the shipped loader.

**Result (`scripts/wsl_probe_e2e_task1.sh`): 5/5 offline trials — caught on attempt 1 every time, the squeeze carry held, the release seated the bowl at [0.076, 0.216, 0.909] on the plate, and the env predicate fired.** No code path, threshold, or teaching note was touched. The mechanisms that made it transfer: the orientation anchor (the wrist holds), the squeeze carry, the seated-criterion release, the honest verdicts, and the subgoal budgets — all scene-independent by construction.

**Next for the second task:** a task-1 leg launcher (a `wsl_consistency_run.sh` variant with `--task libero_spatial/1 --reference libero_spatial-1`) and a few LLM legs — the model must localize the bowl at the NEW position from its own depth reads (the offline probe's scripted approach already proves the harness side).


### Round k final (2026-12-08): the guided pipeline is honest and complete; the ride-hold variance is the measured residual



**The offline E2E exists** (`scripts/wsl_probe_e2e.sh`): the full task through the real Session + guided tools with NO model — approach → `guided_close` (ride-verified catch) → 1 cm lifts → carry → `guided_release` (descend-until-resting + placement verify) → the env's own predicate. It runs end-to-end and its verdicts are HONEST: when the cradle hold survives the lift+carry, `_check_success()` returns True with the bowl on the plate; when the ride slips (≈50% of catches — the wedge's hold varies with where the rim wedged), the release's carrying precondition (persistent bowl contacts, NOT the wrist-cam height — the closed jaws read elevated themselves) and the placement verify (the rim-height elevated centroid: a bare plate reads ~0.90, the bowl's rim on the plate ~0.95+) correctly refuse.

**Fixes this round:** the fingerpad-geom tip readout (the finger BODY origins overstated the tip offset ~5-6 cm and pushed every walk past the stall zone), the pair-close rhythm (single-act closes only half-sweep and read empty at every offset), the env's own horizon as the real native budget (D-047: LIBERO ends episodes at `horizon`=1000 timesteps — measured: an E2E died at 609 with our budget at 3000; `env_horizon_remaining` is now in the budgets panel and every budget check), the D-045 subgoal tracker (the plan's state + retry budgets in the session), and the release's honest verdicts.

**What remains:** the catch-to-carry conversion (~50%: the wedge's hold varies with the rim's contact micro-state — chaos at the contact level, confirmed by deterministic scripts drawing different outcomes from ±2 cm approach differences); the tilt wobble at rest (25→57→20); the model's approach quality (diagonal descents tilt the wrist — the reference stages hover-then-descend but the models shortcut). All three are managed by the retry structure (the tracker's budgets + the honest verdicts), not eliminable at these layers — the D-032/D-037/D-038 evidence closed the alternatives.

**Next levers:** (1) more legs on the current config for a clean rate; (2) a deeper locate grid / a second locate pass after descending; (3) the tilt-wobble gate (a median-of-3 settled tilt instead of a single reading); (4) RoboDojo / Phase 2 queue configs — the harness mechanisms are all scene-independent; scene knowledge lives only in the reference package.

- **Driver dispatch bug found and fixed:** attempt 11's six `read_depth` calls never reached the harness — the driver's inline `else: status` branch silently answered them with session status JSON (`decisions.jsonl` showed 0 `depth_query` events while the transcript showed 6 calls). The leg was invalidated; the depth backend itself is proven correct.
- **GPT-GEAR depth research (arXiv 2610.28259, §4.4.1 Table 1):** their back-projection tool returning world coordinates was their WEAKEST depth option (60% SR, 1.38M tokens — the model must relate world points to the robot itself); dense ground-truth depth maps were the best (67.5%, fewest action rounds); camera parameters alone gave +12.5 pts; forced explicit depth estimation gave a modest gain (62.5%). Implication for our bounded-delta-EE servo: the actionable number is `target − ee`, so the harness should do that subtraction.
- **v1.2 shipped:** `read_depth.rel` block (EE-relative companion values anchored at the snapshot, `ee_at_snapshot` for staleness detection); strict driver dispatch (module-level `TOOL_HANDLERS`, unknown tools corrected, never silently substituted); driver tool-coverage regression test; mock `closest_3d` for uniform payloads; briefings gained a `depth_check` action principle (declare target estimate relative to the gripper before acting).
- **Verification:** 54 unit+e2e tests green (incl. dispatch-coverage regression + handler-forwarding e2e); sim tier green incl. rel-field consistency against real LIBERO; ruff clean.
- **Attempt 12 (first fair depth leg, v1.2 — gpt-6-luna, seed 0, init 0, `outputs/milestone1_attempt12_depth_v12`):** harness side fully verified — 20 `read_depth` calls reached the harness (attempt 11: 0), 15 completed, 5 rejected with actionable reasons and the model self-corrected its regions to ≤32 px within bounds; rel values delivered and used (model quoted gripper-relative estimates, e.g. "(0,0,−0.25) m", then verified with depth — the `depth_check` declaration protocol worked as designed). Behavior: full arc approach → close → lift → carry → descend → release → post-release depth verification (29/80 acts, no budget pressure), honest finish. **Not successful** (env predicate False): the grasp happened at z≈1.47 while the bowl's surface is at z≈0.97 — depth data shows the model probed the birdview center region (which contains its own gripper, z≈1.6) and treated elevated readings as the target; the carry was likely empty. Same perception confound as before: the "black bowl" renders metallic-silver. **Next levers:** briefing note that the birdview center shows the gripper itself (self-observation confusion); target-identification rule (verify the target's z from depth and descend to just above it before closing); the naming-mismatch experiment.
- **Attempt 13 (256×256 cameras, D-022):** run completed but exposed **D-023 — the campaign-defining harness bug**: the model received ZERO images in every observe (transcript: `images delivered = 0`; the model itself reported "text-only image references"). Root cause: the driver's observe handler parsed only the text meta from the MCP result and silently dropped the MCP `ImageContent` blocks that carry the camera images — the image path was dead since Phase 0. **All of attempts 1–13 were vision-degraded runs** (proprio+depth only); attempt 10's "observations were not visually available" was literally true, and attempt 12's relative success is explained by depth being the only real sensor it had. A one-shot gateway probe (`scripts/probe_vision_256.py`) with a real 256px frame confirmed the vision path works end-to-end once images are delivered.
- **Attempt 14 (256px + FIXED image delivery — the first actual vision run, `outputs/milestone1_attempt14_vision`):** images flowed perfectly (3 named cameras per observe, 17 observes at 60–100 KB each, vs 3 observes in attempt 12). Vision+depth integration visibly worked: 58 reasoning turns reference what the model sees; it declared gripper-relative estimates then verified with depth (`depth_check` protocol end-to-end); it even diagnosed wrist occlusion of the birdview. Three grasp attempts at **z≈0.98–1.01 — the bowl's actual surface height (0.97)** vs attempt 12's 0.5 m-off grasp; 37/80 acts, 8 depth queries, honest finish: "bowl was not securely grasped on the initial attempt, and subsequent recovery attempts did not establish a confirmed grasp". **Not successful** — remaining blockers: object identity among the metallic-silver lookalikes (the "black bowl" naming mismatch) and grasp security. This is the campaign's true vision baseline; all earlier comparisons are reinterpreted per D-023.
- **Attempt 15 (levers 1+2: disambiguation + grasp-checklist briefing, `outputs/milestone1_attempt15_disambig`):** protocol-level the levers WORKED — the model identified "the silver bowl between the plate and the ramekin", distinguished it from "the bowl farther right", used the gripper_ratio verification on every close (correctly diagnosing all empties at 0.97–0.98), and persisted 70/80 acts (9 grasp cycles). **But every grasp/probe was at x≈−0.3 while the target bowl is at x=−0.063** — object-GT probe (`wsl_probe_objgt.sh`): plate [+0.053, 0.205], ramekin [−0.197, 0.189], target bowl [−0.063, 0.202] (uniquely satisfies "between", all on the y≈0.2 row), distractor bowl_2 [−0.189, 0.32]. The model hunted BEYOND the ramekin — the inverted birdview frame mapping (image-UP = world −X, verified by `wsl_probe_camaxes.sh`).
- **Attempt 16 (+ verified image-direction keys in the briefing, `outputs/milestone1_attempt16_framekeys`):** the model cited the keys but STILL anchored at [−0.3, 0.2] for 69 acts — its birdview pixel reads fit a bottom-left row origin (flipped convention), and once grasping began it discounted falsifying depth evidence ("table-level readings = occlusion/reflections") and looped on its first visual belief. Depth probes covered x ∈ [−0.37, −0.13] — never the target.
- **Assessment after 16:** levers 1+2 are verified working at the protocol level; the residual blocker is the model's persistent image→world mapping error feeding a self-confirming belief loop that depth evidence does not overturn. Two consecutive stuck runs at the same wrong XY indicate prompt-level fixes are exhausted; the evidence-backed path is the Phase 2 ICL reference (GPT-GEAR: text steps 64→78%, +trajectory 82–86%) — a demonstration would pin BOTH which object and how to reach/grasp it. Optional cheap prompt patch before that: "trust measured depth over visual beliefs when they conflict".
- **Phase 2 start (D-024/D-025, contract v1.3):** bootstrap grounding (driver pre-fetches the initial observation; computed per-camera parameters merged into the briefing) + one-time `read_reference` (text steps, validated, driver-injected after the initial observation). Attempt 17 slot: first few-shot run (reference = text steps for libero_spatial/0), to be recorded here.

## Phase 2 — ICL text steps, built-in driver, batch runs

- Reference validation, caching, one-time `read_reference` delivery for text steps.
- Offline text-step generation command (optional VLM annotation).
- **Built-in driver**: MCP client agent loop over any text+image provider (YAML config); takes over repeatable `smoke_llm` runs and adds full reasoning text to the decision timeline.
- Queue configs (task × seed), resume/retry, summaries, watchdog-integrated batch runs.

**Exit criterion:** few-shot run with text references completes and is comparable to a zero-shot run differing only in reference config.

## Phase 3 — Custom MuJoCo environment + RoboDojo

- Config-driven custom MuJoCo env: robot (Franka Panda default), scene, task success predicate, cameras.
- RoboDojo adapter (dual-arm — exercises multi-arm control contract).
- ICL formats 2–3: video frames, trajectories (validators per environment).

**Exit criterion:** one custom env defined purely by configuration, driven zero-shot and few-shot.

## Phase 4 — Service layer + packaging

- Headless REST/WS service over the core: start task → stream progress → results.
- Docker packaging (tool image + sim images), live episode viewer productionized.
- Viewer polish: replay UI (scrub `episode.mp4` by step index against the `decisions.jsonl` timeline), multi-camera switching, run summaries.

**Exit criterion:** unattended batch run completes in service mode without supervision.

---

## Open questions (answer during design, not blocking Phase 0)

1. Config format: YAML vs Python DSL vs both.
2. Driver context policy defaults (sliding window vs summarized history).
3. Default episode budgets (model actions, native steps, wall clock).
4. First 2–3 tasks for the custom MuJoCo env.
5. Open-source/license plans.
6. Project naming (repo is `physical_ai_harness`; CLI/service names TBD).
