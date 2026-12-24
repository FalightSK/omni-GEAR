# Decision log

## D-158 — Evaluate local DepthPro2-B on Z only

Decision - Isolate learned depth in a research-only Conda worker. Keep the default RGB policy and adaptive XY cues unchanged.
Why - Direct wrist predictions missed the measured scale. A plausible-looking patch can still be inaccurate.
Impact - Mode L remains offline. An independent observer can read RGB files without sending estimates to Luna. No object detector or automatic motion.

## D-157 — Explain world XY in each RGB view

Decision - Derive signed screen directions from current camera orientation and label weak projections unclear.
Why - Episode 890 confused horizontal coordinates. Cameras can have different rotations.
Impact - The model retains object selection, distance estimation and motion choice. No new tools or hidden poses.

## D-156 — Use optional vertical guidance for RGB control
**Decision.** Replace the exposed pixel query with a signed height range. Keep all observation views and allow wrist or overhead as the source for an estimated target height.
**Why.** In episode 889 the model failed every point query. Direct corrections should not depend on precise cross-view correspondence.
**Impact.** Supersedes the point schema in D-155. No measured target depth or fingertip clearance is claimed. Preserve offline ray diagnostics and historical replay.

## D-155 — Repair model requests in the RGB driver
**Decision.** Narrow point schemas, give local validation hints, offer one refresh per frame and preserve an optional model note and measured motion feedback.
**Why.** Luna repeated observations and never obtained XYZ in the pilot.
**Impact.** The MCP wire contract stays unchanged. The candidate needs fresh evaluation. No strategy, motion or task verdict is inferred by the driver.

## D-154 — Remove advance path certification in simulation

**Decision.** The user removed the full-path proof requirement. Simulated reach uses a model-selected endpoint, bounded increments and current feedback. Supersede D-151 and the certificate requirement of D-150.
**Why.** The installation had no live certificate provider. Visibility percentages did not cause the blanket refusal.
**Impact.** Keep fixed cameras for scoring. Stop on contact changes, invalid frames, failed IK, stalls and limits. Score unsafe motion and drops independently. No hardware permission follows.

## D-153 — Inspect with the robot arm and all onboard views

**Decision.** Keep external cameras fixed. Let the model request a bounded wrist-relative arm translation through act. Return all synchronized images.
**Why.** A table visibility audit missed the grasp evidence in the wrist cameras. Moving the arm may uncover one region and hide another.
**Impact.** Compare current views separately from coverage across time. Count every adjustment as robot motion. Keep virtual slides out of wrist inspection and both experiments out of the frozen pilot.

## D-152 — Model-directed virtual camera slide

**Decision.** Extend observe only in an opt-in simulator experiment. The model chooses the camera and signed image-plane displacement. A bounded rail sets the pose for one exposure.
**Why.** Translation provides parallax while preserving the robot state and avoiding a scripted search.
**Impact.** Invalidate old frames, restore the home pose and log the shift. Keep fixed cameras for the pilot. Visibility cannot authorize motion.

## D-151 — Require independent installation limits

**Decision.** Retain the frozen cameras and every release gate. Require workspace and payload limits before autonomous travel. Separate offline inference stubs from the paid driver.
**Why.** A reviewed corridor or static reset cannot establish live clearance after interaction.
**Impact.** Keep asset bounds in offline evaluation. Recheck the trusted source every increment. Never supply hidden simulation geometry to the model or the controller.

## D-150 — Keep the frozen camera protocol

**Decision.** Reject unverified travel. Use the same RGB views for every pilot arm. Keep reviewed corridors offline.
**Why.** Stereo correspondence locates a visible surface. It cannot establish empty space behind a held object.
**Impact.** Block reach-enabled inference without independent clearance. Test loaded direct actions separately. Preserve v1 replay.

## D-149 — Isolate the RGB controller

**Decision.** Opt in to a separate v2 MCP allowlist and disable depth at simulator construction. Report rays for underspecified views. Bound reach by independent clearance evidence.

**Why.** Omitting depth images leaves the sensor API accessible. Calibrated views alone cannot establish an unobstructed path.

**Impact.** Preserve v1 replay. Reviewed corridors are restricted to offline component checks. Require independent scene clearance and loaded transfer tests before a paid pilot.

## D-148 — RGB-first model-directed manipulation

**Decision.** Use [one five-tool interface](architecture.md), with autonomous free-space reaching and model-directed bounded contact actions. Exclude external detectors and scripted task logic.

**Why.** Test whether Luna can reduce inference calls and cost while preserving verified outcomes.

**Impact.** Follow [M0–M5](plan.md) for all new work. Version the handshake before implementation. Keep v1.5 replay and independent evidence intact.

<details>
<summary>Historical decisions through D-147 · for replay and audit only</summary>

Earlier strategies and experiment instructions below are historical context only. D-148 supersedes conflicting design guidance. Existing runtime and safety contracts remain binding until explicitly versioned.

See [earlier results](rollout-report.md#earlier-results) for the assisted driver summary. Historical paths in these decisions describe the original experiments. See [run retention](testing.md#run-retention) for the evidence that remains available.

## D-147 - Re-solve the same endpoint during free-space tracking

Decision - T701 limit-aware v2 permits up to three synchronized servo periods within one model action. Recompute IK from measured joints against the original absolute target.
Why - The recorded 50 mm withdrawal moved 26.2 mm in one period. Two correction periods reduced endpoint error to 2.6 mm.
Impact - Stop corrections on contact, insufficient progress, completion, terminal state or budget. Preserve v1 recordings and count every physics step. No automatic extension of the commanded displacement.

## D-146 - Give the controller sensing history without forcing motion

Decision - Accept up to four model-selected depth calls per gear turn. Report sensing turns and exact region reuse since the last accepted action.
Why - Sequential localization consumed placement time. Repeated pixels alone cannot establish whether a motion is safe or useful.
Impact - Keep single-motion dispatch, individual MCP limits and independent scoring. Step 111 initially reserved 4,096 tokens per SOL PNG up to 512 by 1,024. After the smoke, extend this estimate to packed views up to 1,048,576 pixels and 1,536 per axis. Retain the larger fallback elsewhere.

## D-145 - Separate planning from direct visual control

Decision - Use a text-only Luna planner at xhigh and SOL at low for vision and direct bounded control under an opt-in policy.
Why - Test model planning without granting a planner physical execution or introducing a scripted task sequence.
Impact - Share budgets and record role, requested reasoning effort and usage per reply. Keep the default playground policy unchanged.

## D-144 - RGB observations and numeric depth

Decision - Remove depth maps from model images. Expose world XYZ and per-arm offsets for model-selected RGB regions. Keep the MCP depth contract unchanged.
Why - The model needs calibrated coordinates and clear indications of missing evidence across both robots.
Impact - Keep named points as bounded historical observations. Motion invalidates freshness. No inferred object identity or grasp target.

## D-138 - Keep strategy in the model

Decision - Apply the [policy scope check](architecture.md#scope-check-for-policy-changes) before extending control. Local feedback may execute one requested physical effect. The model decides subsequent objectives and recovery.
Why - A composite routine can silently choose the strategy even when the model selects the tool.
Impact - Preserve existing comparisons. Require transfer and negative controls for new capabilities and report end-to-end outcomes separately.

## D-139 - Let the model limit local path search

Decision - Allow an optional direct-only reach under the same guards. Distinguish optical shortfall from measured vertical margin.
Why - Detour checks consume depth that the model may want for a different waypoint or observation.
Impact - Default search remains available. Failed checks return attempted steps and evidence without selecting recovery.

## D-140 - Preserve camera-local pixel origins

Decision - Keep camera pixels at their original panel coordinates. Report nearest visible world samples separately from optical depth shortfall.
Why - Adding a 24-pixel top and left border shifted eight model-selected box centers by 21 to 26 pixels in Step 92.
Impact - Test both panel origins and preserve current motion guards. A foreground height cannot establish a clear route.

## D-141 - Permit a stationary open after observed empty closure

Decision - Follow the single-arm recovery conditions for a model-requested stationary open.
Why - Step 97 blocked even a request to reopen an empty hand after a slip.
Impact - Preserve the stop until fresh measured release without contact. Other stops, transport, rotation and uncertain loads stay blocked.

## D-142 - Review discontinuous pickup selections

Decision - Pause for model review of a disjoint replacement source before a relocation begins. Bind an explicit change confirmation to the proposed pixels and frame.
Why - Step 100 lifted a distractor after the source jumped between non-overlapping patches.
Impact - Preserve the model's right to revise the choice. Overlap is a continuity check only. Independent scoring remains necessary.

## D-143 - Model authorization for each physical objective

Decision - Use the same single-effect tool allowlist in the playground principles policy and the minimal raw comparison. Retain historical modes for replay.
Why - A scripted grasp, carry and release obscures which decisions the model can make and confounds prompt evaluation.
Impact - Preserve motor-level feedback and stops. Score new policies independently on matched starts and report regressions.

<details>
<summary>Earlier decisions D-001 through D-137</summary>

## D-001 — Project goal: practical robot control stack

**Decision:** Build a practical robot-control stack, not (only) a research evaluation harness like GPT-GEAR.
**Why:** The end goal is reliable robot control by general-purpose models; evaluation is a means, not the product.
**Consequences:** Reliability, observability, and hardware portability are first-class. Evaluation features (queues, seeds, official results) exist to validate the stack, not as the primary product.

## D-002 — Clean-room build, inspired by GPT-GEAR

**Decision:** Build clean-room, borrowing GPT-GEAR's proven design decisions but writing our own code.
**Why:** Full control over architecture and licensing; the learning is part of the point.
**Consequences:** We re-make interface decisions explicitly (see below) instead of inheriting them. Nothing is copied from the GPT-GEAR repository.

## D-003 — MCP as the agent interface

**Decision:** The harness exposes the robot as an MCP server; any MCP-capable client can drive it.
**Why:** MCP decouples the model side from the robot side. Claude, Codex, or custom clients connect without harness changes; MCP is an emerging standard with broad client support.
**Consequences:** The harness must also ship a **built-in driver** (an MCP client agent loop that wraps arbitrary text+image chat APIs) so headless/batch runs don't depend on a specific vendor client. Local model support arrives later via the same driver seam.

## D-004 — Bounded delta end-effector servo as the core control mode

**Decision:** The model controls the robot by proposing small, bounded end-effector deltas, executed by a local servo controller.
**Why:** Proven by GPT-GEAR: gives the model closed-loop adaptability, keeps actions safe (bounded), and works across arms without model-specific IK knowledge.
**Consequences:** Absolute EE targets, joint-space control, and skill primitives are deferred (possible later layers; each task config could declare which layers are exposed). Gripper control mode is per-environment config.

## D-005 — Environments: custom MuJoCo first-class, LIBERO + RoboDojo pre-built

**Decision:** Primary target is a custom, config-driven MuJoCo environment (default Franka Panda; any arm with valid files). LIBERO and RoboDojo are supported as pre-built adapters.
**Why:** The custom env is the actual use target; LIBERO/RoboDojo provide known baselines to validate the loop.
**Consequences:** Isaac-based environments are out of scope for v1. The environment adapter interface must cover single-arm (LIBERO) and dual-arm (RoboDojo) from the start.

## D-006 — ICL from day one, text steps first

**Decision:** Few-shot / in-context learning is supported from the start. Text reference steps are implemented first; video frames and full trajectories follow.
**Why:** Demos are core to how the harness will be used. Text steps are the cheapest format and work with every model.
**Consequences:** The reference protocol (validation, caching, one-time delivery) must be designed for all three formats up front, even though only text ships first.

## D-007 — Sim-only, but hardware-portable

**Decision:** Simulation only for now; the control contract, budgets, and safety bounds are designed so a real-robot backend can plug in later.
**Consequences:** No environment-name checks deep in the stack; the Session talks to a backend interface only. Bounded actions and timeouts exist from day one (they map to real-robot safety later).

## D-008 — Service + CLI

**Decision:** The core runs headless as a service (REST/WS), with a CLI wrapper; both share the same core.
**Why:** A practical stack gets embedded into larger systems and monitored live; a CLI keeps quick runs frictionless.
**Consequences:** The core must not depend on CLI or web-framework details. Service layer is a later phase (see roadmap); CLI comes first.

## D-009 — Platform: Windows host, WSL2, Docker

**Decision:** Develop on the Windows host with conda (machine-local install paths stay out of the repo); run simulators under WSL2; package with Docker later.
**Why:** All chosen environments are MuJoCo/robosuite-based and work under WSL2 (EGL rendering); Isaac-based sims would need a Linux+GPU box, which is out of scope.
**Consequences:** Harness (tool) Python and simulator Python are separate environments, like GPT-GEAR's split. Cross-boundary communication must be host-portable (HTTP/WS, not Unix-only mechanisms).

## D-010 — First milestone: LIBERO zero-shot end-to-end

**Decision:** The first end-to-end proof is LIBERO `libero_spatial/0`, zero-shot.
**Why:** A known baseline validates the entire loop (MCP ↔ session ↔ controller ↔ adapter) before custom environments complicate the picture.
**Consequences:** LIBERO adapter work leads the roadmap; the custom MuJoCo env follows once the loop is proven.

---

## D-011 — Layered testing: deterministic tiers in-repo, LLM smoke via platform agents

**Decision:** Four test tiers. Tiers 1–3 (unit, contract E2E with the mock env, sim integration) are deterministic, scripted, and live in-repo under pytest with markers `unit`, `e2e_mock`, `sim`. Tier 4 (`smoke_llm`) drives the harness with a real LLM — an Orca/OpenCode subagent in Phase 1, the built-in driver from Phase 2 — and is never a merge gate.
**Why:** An LLM-driven suite is non-deterministic and costly; the merge gate must be reproducible by any contributor on any machine, independent of the Orca platform. Subagents can't be checked into git — they are orchestration wrappers, not test infrastructure.
**Consequences:** Phase 0 must ship the scripted replay client and a `--mock-env` MCP launch path. Monitoring splits into a deterministic in-repo watchdog (timeouts, budgets, hangs) and an Orca-hosted monitor/analyst agent that classifies results and reports. See `docs/testing.md`.

## D-012 — Always-on decision recording + minimal live viewer in Phase 1

**Decision:** Every episode records tool-call-level events (`decisions.jsonl`), written by the MCP server — uniform for all client types. A minimal live viewer (`--live`: MJPEG video + SSE decision feed + a bundled single-file HTML page) lands in Phase 1 with the first LLM smoke runs; replay UI polish waits for Phase 4. Reasoning text stays at tool-call level until the built-in driver (Phase 2) exposes full model reasoning.
**Why:** LLM-driven episodes must be watchable in real time and reviewable afterward — seeing what the model decided, and what happened, is the point of the smoke tests.
**Consequences:** Recording and live events share one code path, so live and post-hoc views cannot disagree. The video file stays clean (no burned-in overlay); the viewer syncs by step index. No mandated `note:` field on `act`, and no Orca-transcript correlation for v1. The output-directory contract gains `decisions.jsonl` as a stable, machine-readable component.

---

## D-013 — Naming: package `pai`, CLI `pai`

**Decision:** Python package `pai`, CLI entry point `pai` (matching the conda env name).
**Why:** Short, consistent across env/package/CLI; decided from open question #6 before the scaffold.
**Consequences:** Imports are `from control... import ...` / `from session... import ...` (functional packages under `src/`, GPT-GEAR-style layout). The `pai.exe` script lands in `$env:CONDA_PREFIX\Scripts`, which is not on PATH — use the full path or `python -m cli.main`.

## D-014 — Config format: YAML

**Decision:** Environments and tasks are declared in YAML files under `configs/environments/` and `configs/tasks/`, validated at load (ConfigError with the file/field named).
**Why:** Human-reviewable, diffable, matches the planned queue workflow; a task config must declare its `env` (boundary check — the only place environment names appear).
**Consequences:** `pyyaml` is a core dependency; no Python DSL for now (revisit only if configs need computation).

## D-015 — v1 numeric defaults and contract freeze

**Decision:** Episode budgets default to 40 model actions / 600 native steps / 600 s wall clock; the mock control profile bounds are ±0.05 m per axis and 0.35 rad rotation; `delta_quat` may be omitted; feedback/result schemas are frozen as documented. The control protocol is versioned `pai-control-v1`.
**Why:** The contract needed concrete numbers before adapters could be built; these are now verified by the Phase 0 test suite (37 tests, unit + e2e_mock, all green).
**Consequences:** `docs/control-contract.md` is a frozen spec; changes require a version bump and handshake change. Mock-specific numbers are per-adapter defaults, not global physics truths.

## D-016 — Phase 1 topology: single-world inside WSL2

**Decision:** For Phase 1 the harness core (MCP server, session, controller, adapter) and LIBERO run in **one interpreter setup inside WSL2** (conda env `libero`, Python 3.9-class); Windows-side MCP clients connect over `localhost:<port>` streamable-HTTP (WSL2 forwards it). The Windows conda env `pai` remains the development/verification environment for the mock-based tiers. The Windows↔WSL cross-interpreter **bridge is deferred to Phase 4**, where the service layer will need it anyway.
**Why:** Phase 0 proved the Session↔backend seam is process-agnostic, so a bridge adds protocol risk without being on the critical path to Milestone 1. Single-world removes an entire failure surface from the first real-simulator integration.
**Consequences:** Amends D-009's two-interpreter table: the "tool side" and "sim side" are the same world for Phase 1; the host-portable-transport rule still holds because the MCP transport itself (HTTP) crosses the Windows boundary. `pai run` for LIBERO executes inside WSL (`python -m cli.main ...` in the `libero` env); Windows-side clients only need the HTTP URL.

## D-017 — Multi-view observation: add the birdview camera

**Decision:** The LIBERO adapter exposes three cameras (`agentview`, `robot0_eye_in_hand`, `birdview`), configured in `configs/environments/libero.yaml` and passed through to the environment at construction.
**Why:** Two consecutive gpt-6-luna runs grasped the bowl but failed to localize the target from a single oblique view ("Unable to establish visual target localization" in the model's own words). A straight-down view gives the model an XY layout reference — harness-side capability, not a per-task hint; it preserves zero-shot semantics.
**Consequences:** Camera lists are now part of the observation profile and must actually exist in the arena — the adapter validates missing camera keys with a clear ConfigError (a pass-through bug that caused a silent default-camera set was fixed during the campaign).

## D-018 — OpenCode Go model access

**Decision:** `pai drive` supports the OpenCode gateway dialect: base URL normalization (append `/chat/completions` when missing), an optional provider prefix (`PAI_LLM_PROVIDER_PREFIX`, e.g. `opencode-go`) applied when the model name has no `/`, and an automatic `x-opencode-session` header for `opencode-go/` models (required for subscription-billed routing).
**Why:** The user's OpenCode Go key authenticates against `https://opencode.ai/inference/openai/v1` but only routes to subscription billing with the provider prefix + session header; without them requests 402 (pay-as-you-go credits) or 400.
**Consequences:** Model capability must be verified per model — vision support varies within the same family (`glm-5.3-flash` accepts images, `glm-5.3` does not). `scripts/check_model_access.py` (chat/tools/vision preflight) and `scripts/sweep_gateway_models.py` exist for this; keys stay in gitignored `.env`.

## D-019 — Bounded depth retrieval (`read_depth`), Rollout 2

**Decision:** Add a `read_depth(camera, region)` MCP tool that answers from the **saved** depth frame of the current observation (no physics advance), for a **bounded pixel region** (≤ 32×32 px, full-frame rejected), returning back-projected **world-frame 3D points** (region center + downsampled ≤16 points) plus depth statistics — meters, world frame, the same frame as `act` deltas. Depth queries consume their **own budget** (`depth_queries`, default 40) so depth access is measurable and A/B-comparable across runs. The tool is registered only when the observation profile declares depth.
**Why:** The Milestone-1 campaign isolated visual target localization as the blocker (the models' own words: "unable to establish visual target localization"; release-point misses). Numeric back-projected 3D converts localization into arithmetic the model can execute; region bounds keep it a *query*, not a data dump. This simulates the depth-perception capability GPT-GEAR studied (measured depth vs model-estimated), as a harness-side capability toggle.
**Consequences:** Depth conventions (units, intrinsics, extrinsics) are probed empirically before implementation (`scripts/wsl_probe_depth.sh`); camera pose is captured at observe time so moving cameras (wrist) stay consistent. The mock environment provides analytic depth so contract tests remain env-agnostic. Control contract bumps to v1.1 (additive fields only).

## D-020 — Pre-planning briefing (robot spec + action principle)

**Decision:** Every session exposes a **briefing** — robot specs (arm model, gripper type, actuation rates, workspace notes) and the action principle (bounded deltas → composed targets → servo realization times, gripper actuation speed, hold semantics), plus camera/scene descriptions — declared by the environment adapter (env YAML `briefing:` section), delivered two ways: a `get_briefing()` MCP tool (protocol-level, available to any MCP client) and an additive `handshake.briefing` field. The built-in driver injects it into the system prompt **before the first tool call**.
**Why:** Campaign evidence shows models discovering our action semantics by trial (hover-loops while unaware the gripper actuates slowly; budget mismanagement). Knowing the robot spec and action principle before planning is the user requirement for Rollout 2, and mirrors GPT-GEAR's per-environment control prompts — but delivered through the protocol so every client benefits, not just ours.
**Consequences:** The Session stays generic: it renders whatever briefing the adapter declares. Briefing content is advisory (bounds/budgets remain enforced mechanically); it is frozen as part of contract v1.1 alongside D-019.


## D-021 — EE-relative depth output + strict driver dispatch (v1.2)

**Decision:** Two changes that make depth usable in practice. (1) `read_depth` responses (v1.2, additive) carry a `rel` block alongside the world-frame points: `ee_at_snapshot` (per-arm EE position captured in the SAME saved observation the depth answers from), plus `center_3d_rel_ee` / `closest_3d_rel_ee` — the same points expressed relative to that anchor, so they are directly usable as `act` `delta_pos` values while the arm has not moved since the snapshot. Single-arm sessions get flat fields (`rel.arm` names the arm; `per_arm` keeps multi-arm forward-compatible). (2) The driver's tool dispatch becomes an explicit module-level handler map (`TOOL_HANDLERS`); unknown tool names receive a strict corrective message naming the available tools — never a silent substitute — and a unit test asserts the driver handles every tool the MCP server registers.
**Why:** GPT-GEAR's depth ablation (arXiv 2610.28259, Table 1) found that a back-projection tool returning world coordinates was their WEAKEST depth option (60% SR, +25% tokens vs dense depth maps): the model must still relate world points to the robot itself. Their `act` interface — like ours — consumes EE-relative deltas, so the actionable number is `target − ee`; computing that subtraction is exactly the mental math models fumble. Attempt 11 compounded this: its driver dispatch fell into a silent `else: status` branch, so six `read_depth` calls never reached the harness and the leg had to be invalidated. Strict dispatch + a registration-completeness test make that failure class impossible to reintroduce silently; EE-relative output removes the remaining algebra from the model's side.
**Consequences:** Contract bumps to v1.2 (additive only). The mock backend now returns `closest_3d` (uniform payload across backends). Briefings (env YAML) gain a `depth_check` action principle: the model declares its target-position estimate relative to the gripper before acting, and `read_depth` serves as measured ground truth to score those declarations against (mirrors GPT-GEAR's explicit-depth-estimation probe, 62.5% vs 60% SR). Staleness rule: `rel` values are anchored to the snapshot; after acting, re-observe before trusting them (`ee_at_snapshot` makes this detectable).

## D-022 — 256×256 cameras for LIBERO (GPT-GEAR alignment)

**Decision:** LIBERO cameras render at 256×256 (was 128×128), matching GPT-GEAR's `--image-size 256`. The backend's render size is now **derived from the per-camera entries** in the environment YAML (registry single source of truth — previously the render size came from a separate `camera_heights/widths` key that the YAML didn't even set, a latent mismatch risk). The `read_depth` region cap stays **32×32 pixels** regardless of resolution (contract v1.2 unchanged): it is a pixel-bound on a targeted probe, and the ≤16 downsampled points keep payload size independent of resolution.
**Why:** Attempt 12 proved the v1.2 harness end-to-end but also showed visual identification is the remaining blocker (the model depth-probed its own gripper in the birdview center and closed the gripper 0.5 m above the bowl). Camera-geometry verification (probe `wsl_probe_camgeo.sh`) confirmed the agentview is the standard upright LIBERO camera — so the resolution, not the view, is what our setup runs worse than GPT-GEAR's: half their linear resolution. The bump quadruples pixels per observe (~4× image tokens per observe; acceptable — attempt 12 observed only 3 times in 47 turns).
**Consequences:** Sim-tier test helpers now read the camera size from the YAML (no hardcoded 128). Depth queries cover a quarter of the angular field per region at 256px — models may need more queries to scan; if attempt 13 shows query starvation, revisit the cap as a contract change (v1.3), not silently.

## D-023 — Driver image path was dead: the model never received a single image (attempts 1–13)

**Decision:** The built-in driver's `observe` handler extracted only the text JSON from the MCP observe result (`json_text` returns the first text block). The MCP server has always sent camera images as MCP `ImageContent` blocks with the meta JSON alongside — but no code ever consumed those blocks. Net effect: `cameras_b64` was empty in every observe result the driver processed, `_observe_user_content` received an empty dict, and **no image ever reached the model in any of attempts 1–13**, at any resolution. Fixed (v1.2 follow-up): the handler now extracts the `ImageContent` blocks, matches them to camera names by position (both `cameras_b64` and `meta["cameras"]` derive from the same observation dict in the same iteration order — pinned by unit + real-MCP e2e tests), labels each image with its camera name in the follow-up user message, and logs per-camera image sizes to the transcript.
**Why:** Attempt 13's model said it outright: "I can't reliably distinguish the bowl and neighboring objects from the text-only image references" — the transcript showed `observe images delivered = 0` in every observe while the backend saved valid PNGs. Re-reading the earlier attempts under this light: attempt 10's "observations were not visually available" was literally true; attempt 12 did best precisely because depth was the only real sensor it had; the "vision demonstrably worked in attempts 4/6/8" inference from behavior was wrong (localization there was proprio/luck-guided). A one-shot gateway probe with a real 256px frame confirmed the vision path works end-to-end once images are actually delivered ("a robot arm extends from the bottom center over the gray tabletop, with several metal bowls... visible to its right").
**Consequences:** All pre-attempt-14 LLM results are vision-degraded runs; treat them as proprio+depth-only baselines, not vision baselines. The image-size conclusions of D-022 are unaffected (the gateway accepts 256px images fine). Attempt 14 (same config as 13) is the first actual vision run of the campaign. Transcript files gain `image_bytes` per observe (observability so this class of silent failure can never hide again).

## D-024 — Bootstrap grounding: pre-fetched initial observation + computed camera parameters (v1.3)

**Decision:** Two additive bootstrap changes mirroring GPT-GEAR's Algorithm 1 step 1 and their camera-parameters ablation. (1) The built-in driver pre-fetches the initial observation during bootstrap and delivers images + proprio in the first user message — the model no longer starts blind (previously it burned a turn calling observe, and its first spatial belief formed on its own, unaided reading). (2) The `EpisodeBackend` interface gains an optional `camera_parameters()`; the Session merges the result into `briefing.scene.camera_parameters` — per-camera world pose, fovy, and the image-axis direction vectors (image-RIGHT = X_cam, image-UP = Y_cam) computed from the live sim at session start, replacing hand-maintained geometry. Moving cameras (wrist) note that their live pose arrives with every `read_depth` response.
**Why:** The pre-16-attempt comparison showed GPT-GEAR delivers the initial observation and reference BEFORE the model's first decision ("Observe(); Reference(); while budget: Act"), while our model started blind; their camera-parameters configuration was their single biggest zero-shot jump (+12.5 pts). Our attempts 15–16 diagnosed that the model's image→world mapping errors are the residual blocker — computed direction vectors (from the same xmat our 1.8 cm-verified depth math uses) remove the hand-maintained-text drift risk.
**Consequences:** Contract bumps to v1.3 (additive). `camera_parameters` is briefing content (any MCP client receives it via handshake). The bootstrap observe is driver-level (not wire protocol), like the strict dispatch note. System prompt updated: the first observation is delivered with the first message; the model observes after every act.

## D-025 — Phase 2 ICL references v0: one-time `read_reference` (text steps)

**Decision:** Phase 2's core lands: a per-task **reference package** (JSON under `configs/references/`, validated: schema, task match, ordered text steps) delivered one time per episode. `read_reference` is an MCP tool registered only when a reference is configured (CLI `--reference <name-or-path>`); the first call returns the package (`outcome: completed`), later calls are rejected `reference_already_delivered` (budget-free); a `reference_delivered` event is recorded. The built-in driver auto-fetches it during bootstrap and injects it as a user message AFTER the initial observation, BEFORE the first act — mirroring GPT-GEAR's `Reference()` placement in Algorithm 1. Modality scope for v0: **text steps only**; action trajectories and video keyframes are deferred until demo-data infrastructure exists (Phase 2 continued).
**Why:** GPT-GEAR's ICL ablation is the strongest documented lever in the paper (no context 64% → text steps 78% → trajectory+text 82% → all three 86%), and our attempts 15–16 hit exactly the failure class references address: the model's self-confirmed wrong object location that depth evidence did not overturn. A prevalidated demonstration pins which object, where, and how to approach/grasp it.
**Consequences:** Reference content is per-task data (config, not code) — clean-room: authored from our own verified scene probes, borrowed format ideas only. Fair-comparison note: few-shot runs with a reference are no longer zero-shot; attempts must record which reference (if any) was configured. The reference is validated for shape and task match at load; a mismatch is a config error, not a silent pass-through.

## D-026 — `read_depth` self-observation flag (v1.4)

**Decision:** `read_depth` responses gain `center_on_robot` / `closest_on_robot` (bool) and `center_geom` / `closest_geom` (mujoco geom name): the backend ray-casts from the saved camera pose through the center/closest back-projected points and reports whether the hit surface belongs to the robot (`robosuite` bodies are named `robot0/...`). The briefing and the tool description instruct: a probe flagged `on_robot` is the robot's own arm — never a scene object; discard it and probe elsewhere. The mock provides analytic equivalents.
**Why:** Attempt 17 delivered the cleanest proof of the campaign's recurring killer: the model's bootstrap identification was CORRECT ("the target bowl... around world (x=−0.06, y=0.20)" — the reference worked), but its very next depth probe hit its own forearm crossing the birdview at [−0.31, 0.25, 1.02] (elevated, "rim-like"), and it overrode the reference with that reading ("the initial depth coordinates place it at x≈−0.33... not the reference's approximate x") — then spent 74/80 acts grasping empty space. Point-query depth gives no context; the geom identity restores exactly the missing bit: whose surface is this?
**Consequences:** Contract bumps to v1.4 (additive). Ray-casting adds two `mj_ray` calls per query (negligible). The sim-tier test asserts both directions: a bowl-region probe reads `on_robot=False`, and a birdview CENTER probe (which contains the gripper) reads `closest_on_robot=True`.

## D-027 — Scene settling after `set_init_state` (v1.4)

**Decision:** The LIBERO backend performs 10 zero-action settle steps after `set_init_state`, before the session starts. Verified by the grasp-envelope probe (`wsl_probe_grasp.sh`): LIBERO init states place objects at NON-RESTING poses — the target bowl hung **7.2 cm above the table** (declared z=0.970, resting z=0.898) and fell as soon as physics advanced, so every prior episode began with the scene in free-fall. NO close height held the bowl in the unsettled probe. After settling, the verified grasp envelope is EE z ≈ 0.878–0.938 (bowl held, lift +15 cm, holding ratio 0.83–0.88); closing at rim height (0.958–0.998) closes empty (ratio 0.96–0.99).
**Why:** The campaign's depth readings kept "disagreeing" with references computed from init-state GT ("table-level surfaces" vs declared 0.97) — both were right about their own frame: the readings described the settled scene, the references described the init pose. Settling makes the scene deterministic from the first observation.
**Consequences:** Sim-tier test helpers settle identically. Reference packages must use settled object positions. Object XY is stable under settling; Z is not. Settle steps consume sim time before the policy (10 of the env horizon — negligible).

## D-028 — Frame orientation: saved camera frames are raw GL bottom-left origin (v1.4)

**Decision:** All saved camera frames (RGB and depth buffers) are flipped once at capture (`np.flipud`) so every consumer — the PNGs delivered to the model, the depth back-projection, the episode recordings — works in top-left image coordinates. The u/v projection conventions are unchanged (mj_ray-verified: `u = cx + f·(X·rel)/z`, `v = cy − f·(Y·rel)/z`).
**Why:** The deepest harness bug of the campaign, found while debugging why NO grasp height held the bowl: a full-grid `mj_ray`-vs-depth comparison (`wsl_probe_raygrid2.sh`) measured median |ray−depth| = **0.358 m** with rows as-read vs **0.035 m** on vertically mirrored rows — the saved frames were upside-down relative to the physics frame. Consequences of the bug: **the model has been looking at an upside-down world in every attempt**, and every depth reading was vertically mirrored — this retro-explains the inverted image→world mappings of attempts 15–17 (the "birdview frame confusion"), the plate/bowl positions that never matched the physics projection, and why prompt-level fixes kept losing to the model's (correct!) observation that the scene didn't match the briefing.
**Consequences:** Attempt-18-and-earlier vision data is orientation-corrupted; the reference's spatial descriptions were validated against the (correct) physics frame and remain valid. The mock is unaffected (analytic, self-consistent). The pre-settle verifications that "passed" did so under the flipped interpretation (self-consistent reading of a flipped buffer); their conclusions about the scene geometry are re-derived from the settled, correctly-oriented frame.

## D-029 — `proprio.tilt_deg`: grasp-axis tilt from vertical (v1.5)

**Decision:** Every observation's proprio gains `tilt_deg` per arm: the angle between the gripper's grasp-approach axis and world −Z (straight down), computed as `arccos(R[2,2])` of the EE rotation. Convention VERIFIED by probe (`wsl_probe_tilt.sh`): at the settled init pose the EE's local z-axis points world +Z (0.998) — the jaws approach along local −z — so a vertical tabletop grasp reads ≈0° and the init pose reads ≈3.5°. Briefing and reference teach the check ("keep under ~15° while grasping").
**Why:** Consistency validation after Milestone 1's first success showed wrist-orientation drift is the dominant failure mode (2 of 5 runs lost to it): models could not see "how tilted am I" from a raw quaternion, and corrective-rotation loops accumulated into badly misoriented wrists (run a2/a3: 27/22 acts carried `delta_quat`; the models' own words: "severely misoriented wrist"). A scalar, mechanically meaningful readout is directly actionable.
**Consequences:** Contract bumps to v1.5 (additive). Mock returns 0.0 (identity orientation by construction). Superseded in practice by D-030 for locked tasks (tilt stays ≈0 automatically), but remains the right readout for unlocked tasks and future orientations.

## D-030 — Orientation lock: tasks can declare no wrist reorientation is needed (v1.5)

**Decision:** `ArmProfile` gains `orientation_lock` (config: `control.arms.<id>.orientation_lock`, default false). When set, acts containing `delta_quat` are **REJECTED** with actionable feedback (never silently ignored — rejections consume no budget), and the servo holds the current orientation automatically; the model acts purely in translation space. LIBERO declares the lock for the Milestone-1 task class; unlocked tasks keep the full v1 contract.
**Why:** The consistency evidence is unambiguous: of 6 post-fix runs, the ONLY success (attempt 19) used pure translations with a stable wrist, while all 5 failures involved self-inflicted wrist drift from accumulated corrective `delta_quat` loops (b2: grasps caught at 0.78-0.79 but the wrist went "substantially misoriented during attempts to correct it"; b1 derailed before reaching the bowl). An orientation that the task doesn't need is an unstable degree of freedom for a stochastic planner — constraining the action space to the stable subspace is the same philosophy as per-act bounds (D-015): mechanically enforced task-shaped constraints, not model-side discipline.
**Consequences:** Contract bumps to v1.5. Per-task overrides of the lock (some LIBERO tasks DO need wrist reorientation) arrive with the Phase-2 per-task config layer; for now the env-level declaration covers the Milestone-1 task class. The briefing states the lock explicitly; the system prompt's generic `delta_quat` mention is corrected at runtime by the first rejection (budget-free).

## D-031 — Rotation-remainder frame bug: hold orientation now actually holds (v1.5)

**Decision:** The LIBERO servo's per-step realized-rotation measurement is now a **world-frame** delta (`q_new ⊗ conj(q_cur)`), matching the remaining-rotation frame (`q_target ⊗ conj(q_cur)`). Previously the loop measured the LOCAL-frame delta (`conj(q_cur) ⊗ q_new`) while commanding in the world frame — the hold/correction loop subtracted local from world, so micro-corrections misapplied every block and orientation drifted: consistency run c1 showed **tilt 3.2° → 53.2° over seven pure-translation acts** (with the D-030 lock active, i.e. zero rotation commands). Regression test added (sim tier): five full-bound lateral acts with held orientation must keep `tilt_deg` within 10°.
**Why:** The frame mismatch is invisible when the arm moves slowly/vertically (attempt 19 succeeded through it), but pure lateral translation at full bounds exposes it — and the D-030 lock made pure translation the ONLY motion, so the latent bug became the dominant failure. The consistency-validation loop (measure → diagnose → fix → re-measure) found it in one run.
**Consequences:** Contract stays v1.5 (bug fix, no surface change). All prior orientation-adjacent failures (wrist drift in a2/a3/b1/b2, and likely some of the earlier "misoriented wrist" complaints even when models commanded rotations) are attributable to this loop. Re-run the consistency validation after the fix.

## D-032 — Orientation control: active anchor REJECTED; passive hold is the validated semantics (v1.5)

**Decision (final):** The servo holds orientation **passively** — the composed target quat equals the current quat, `remaining_rot ≈ 0`, and the model never sends rotations on locked tasks (D-030). Two active-correction variants were built, measured, and REJECTED:
1. *Session-start anchor* (correct every act toward the vertical reference): diverged — post-c1 tests showed tilt 3.2°→69.5° through the validated approach and 5.1°→88.4° under recovery holds at bowl-adjacent configurations; a full-scale probe (`wsl_probe_bigrot.sh`) measured the closed-loop response as inverted, axis-crossed, and 10×-attenuated at drifted configurations.
2. *Contact-gated + hold-only anchor* (yield under contact, correct when clear, gated on a generic mujoco contact check): the gate itself worked (the contact test stopped diverging), but the correction still amplified drift (9.4°→69.5°) because the rotation channel's signal-to-noise is marginal — the per-block command response (~0.0125 rad) is the same order as the passive drift rate (~0.015 rad), so the loop cannot reliably outrun the sag.
3. *Empirical frame calibration* (D-033): rejected with it (see below).
**Why passive wins:** both successful runs (attempt 19, c3) held orientation passively; the measured passive drift through the validated approach regime is bounded (≈26°) and grasp-tolerated; every active variant regressed the basic hold-act test. The root physical fact: the robosuite OSC's rotation response is slow (impedance, ~9% of the commanded error per 20 Hz block) while passive drift runs at a comparable rate — active correction operates at SNR ≈ 1 and is not robustly stabilizable in this stack.
**Consequences:** `tilt_deg` (D-029) stays as the honest readout (it shows the passive drift — models are told it may grow and that grasp tolerance is wide). The lock (D-030) stays. The D-031 world-frame measurement fix stays (correct for any future unlocked-task rotation). If a future task genuinely needs orientation authority, the fix is a stiffer orientation controller (higher kp or feedforward), not model-side loops — parked for Phase 3.

## D-033 — Rotation-command frame calibration: built, measured, REJECTED (v1.5 attempt)

**Decision (final):** An empirical self-calibration of the rotation-command frame (3-axis probe at startup → linear map M0 → compensated commands) was implemented and rejected in the same session. The calibration *identified* the frame correctly (a +x world command realizes ≈ a −z world rotation — the command frame's axis points down the grasp approach, rotating with the EE), but compensating through the marginal-SNR loop (D-032) amplified rather than stabilized: the calibration probes themselves left residual pose drift (>5 mm position, regressing the hold-act test), and the compensated loop still diverged. Removed; the rejected-variant evidence lives in the probe scripts (`wsl_probe_rotresp.sh`, `wsl_probe_bigrot.sh`, `wsl_probe_threeway.sh`, `wsl_probe_gripsep.sh`, `wsl_probe_svals.sh`, `wsl_probe_sat.sh`, `wsl_probe_jlim.sh`) for future revisit.
**Why recorded:** the user's directive — *ensure the method does not overfit the specific scene* — is satisfied by the final design precisely because the calibration was rejected: the surviving mechanism (passive hold + lock + tilt readout + D-031 frame fix) contains no scene-tuned constants; every remaining piece is robot-level (bounds, settling, orientation readout) or env-level (frame flip). Scene knowledge lives only in reference packages, which are per-task data by design (D-025).
**Consequences:** the backend's rotation servo returns to the exact validated state of the successful runs. Future orientation-authority improvements belong in the controller (stiffer gains / feedforward), not in harness-side loops.

## D-038 — Persistent position anchor for hold acts (v1.5)

**Decision:** Zero-delta ("hold") acts now hold the LAST COMMANDED position instead of re-baselining to the current (sagged) pose; every nonzero-delta act re-arms the anchor (`src/environments/libero/backend.py`, position channel only — the orientation channel stays passive per D-032/D-037).

**Why (probe 1.9, `scripts/wsl_probe_execfidelity.sh`):** the OSC's per-act goal re-baselines to the current pose, so a chain of holds is a sequence of weak per-act corrections anchored to the sagged pose — a cumulative random walk. Measured with the arm extended: **[+23, −44, +38] mm drift and tilt 3.2°→51.3° over 10 zero-delta acts** — a "hold still" can silently move the arm centimetres AND worsen tilt (a falling arm torques the wrist). Mid-episode position uncertainty (j7's "drifted past the intended XY center") traces here. With the anchor: hold drift collapses to [−4, −1, −5] mm (clean and tilted states); commanded-delta execution was already accurate (1–4 mm realized error, both states) and is unchanged.

**Consequences:** The passive-hold semantics keep their name but are now anchored in position; the tilt float during holds remains (rotation channel untouched, D-032/D-037) though the fall-driven tilt component disappears. The 1.9 suspect ("execution error under tilt") is CLEARED — per-act execution is accurate in both clean and tilted states; the model's mid-episode position uncertainty was harness-induced and is now fixed.

## D-049 — Orientation restore PARKED on measured plant evidence; the tilt gate becomes median-of-3 (round l)

**Decision:** (1) The model-facing orientation restore loop (direction-informed `delta_quat` swings) is parked — NOT adopted. (2) The `guided_close` tilt gate passes on the **median of the last 3 settled readings** instead of a single reading (`src/session/session.py`).

**Why (probes v3-v6, `scripts/wsl_probe_orient.sh`):** the restore drift was NOT a contact artifact (jaws open, `touching=[]` throughout). The rotation plant itself is unreliable: a single-step rot_cmd of 0.2 realizes ~0.01-0.02 rad in a **scrambled direction** at extended poses (`wsl_probe_rotresp.sh`); act-level applied rotations are erratic (0.4×-2.9× of commanded, axis flips, deterministic per pose — three identical trials reproduce the same round trip 43.7°→25.4°→43.9°, never converging). Root observation: robosuite's OSC applies the rotation delta in the **EEF-local frame** (`set_goal_orientation` right-multiplies, line 47 of osc.py) while the harness loop composes and feeds back in the world frame — the loop's fixed point is stable only for some axis/pose combinations. No harness-side pacing (adaptive settling removed the momentum tails; the swing act itself stayed erratic), gain change, or axis mapping fixes a plant with scrambled per-step response. This closes the D-032/D-037/D-048 chain with evidence: orientation control through `delta_quat` is information-complete but the LIBERO plant cannot deliver it reliably; `delta_quat` stays in the contract (hardware-portable) and passive holds remain the orientation strategy (they are rock-stable: 65.0°→65.0° over 8 acts).

**Why the median gate:** the settled tilt OSCILLATES at rest (25→57→20, k24-k28) — a single-reading gate randomly opens on a wobble spike or blocks a settling pose. The median of 3 settled readings (1 hold act apart) is robust to single-spike passes; unit-tested for both the false-open ([20, 60, 55] must NOT pass) and the settle-low pass ([40, 20, 15] passes).

**Consequences:** The gate costs 2 extra settled readings (~20 native steps of the env's 1000-step horizon). In-leg catch reliability is unchanged by the gate (round l: 0/3, the residual is the walk's empty closes + wobble high-phases, not gate verdicts). A future backend with a trustworthy rotation plant can revisit the restore; the contract does not change.

**UPDATE (2026-12-10, probes v8-v11, `scripts/wsl_probe_rotsweep.sh` + `wsl_probe_orient.sh`):** the "plant" was measurable after all — the earlier chaos traced to a **SIGN-INVERTED rotation channel with ~1.0 gain**: a commanded +0.2 rad about +Y realizes −11.0° about +Y (fresh-reset, deterministic; magnitude preserved: 0.1 → 5.6°), while the position channel is not inverted (sub-cm verified). The prior "applied = −dq nominal" conv-test and the restore-loop divergence both trace to it: the loop's per-step re-commanding was re-inverting every dq's compensation. The backend loop now negates the rotation command, and the orientation **anchor** (the D-038 counterpart, config-gated `orientation_anchor`) is ADOPTED: rotation-free acts bias the wrist back toward the anchored grasp orientation with a bounded (≤5°/act) corrective rotation. Measured: the tilt holds a 3-10° band under holds (the passive drift random-walked to 51°), recovers 11.1°→3.4° and 14.4°→3.5° from deliberate tilts in ~3 acts, and the catch walk lands 5/5 in 3 acts at tilt 3.9° (was 11 acts at 42.3°) — the parallel pinch this task needs (the user's design point: parallel-mode grasp, ~0 quaternion control). The 3.5°↔9.5° hold oscillation is the design working: the passive drift (~5°/act, D-038) balanced by the capped bias. **Residual (measured, next round):** the vertical catch holds the lift by wall friction and drops the bowl when the carry starts — the old tilted catch accidentally cradled the rim across the open jaw tips (the old carry rode at gripper_ratio 0.01, bridging); the fix is an open-and-settle cradle step in the post-catch sequence before any carry.

## D-050 — Native step counter starts at the settle count; terminated-episode acts degrade gracefully

**Decision:** The LIBERO backend's `_native_steps` initializes to the D-027 scene-settling count (10) instead of 0, and `execute()` catches the env's `ValueError("executing action in terminated episode")`, ending the act gracefully instead of crashing the session (`src/environments/libero/backend.py`).

**Why (offline E2E, `scripts/wsl_probe_e2e.sh`):** the settle steps consumed the env's own horizon invisibly — our counter read 982 while the env's `timestep` was at 992+, so an act that "fit" per the counter raised through `session.act` and killed the driver. The budgets panel (`native_step_remaining`) already read the env's own attribute and was truthful; the counter was the liar. With the alignment: the session's horizon guards (`after_policy_action`, the execute-loop break, `_native_budget_ok`) all fire at the env's real boundary, and `env_horizon_remaining` in the act feedback now matches the session's own accounting.

**Consequences:** Episodes end ~10 native steps earlier per the model's view (the settle steps are now visible budget). A terminated env never crashes a run — the raw-act guard pattern (`not s.active or backend.ended()`) in scripted clients is now belt-and-braces. Recorded: the offline E2E from a fixed start now catches on attempt 3 (deterministic chaos reshuffled by the gate's 2 extra holds) and the horizon ends the episode before the carry — the pipeline stays honest, and 3-attempt closes do not fit the horizon; the FIRST attempt must land.

## D-054 — Zero-shot environments: the calibrated scene numbers become runtime perception (in progress)

**Decision:** The per-task manual calibration (a probe measuring the close depth, the resting heights, the placement thresholds before a reference can be authored) is architecturally wrong — the user's point: "it should fit any environment zero-shot". The tools ALREADY carry the perception machinery (the depth reads, the touch map, the fingertip positions, the ride verification); the scene numbers in the reference are crutches that must become **runtime-derived, with the reference keeping only the task semantics** (the instruction, `target_object`, the spatial relation, the verify rule).

**Landed:** `guided_close.depth_z` is now OPTIONAL — when the reference omits it, the descend target derives at runtime: one depth read of the surface under the gripper (the wrist-cam projection + `depth_query`) plus the RUNTIME tip reach from `fingertip_positions()`, the tips landing 3 cm below the measured surface (the mid-wall grasp); a bounded fallback (~10 cm below the EE) when the read fails. The stall and the ride verification arbitrate the actual grasp. 104 unit+e2e green; the task-0/1 references keep their `depth_z` (the validated path unchanged).

**Remaining zero-shot pieces (the order):** (1) `resting_z` — the locate's min_world_z filter and the release's placement thresholds must derive from the measured surface/frame (CRITICAL: the default 0.90 is wrong for the object suite's ~z0 frame — the locate would filter everything out); (2) the placement verify's absolute thresholds → relative checks (the object's reading drop at the open + the drift vs the model-measured receptacle centre); (3) the trajectory waypoints → optional hints the model refines from its own reads. **Validation ladder per piece:** the tier-2.5 offline probes (gcrate/e2e with the calibrated references as the regression gate, then the zero-shot path on `libero_object/0`).

## D-055 — Retire `guided_close` / `guided_release` → Pure GPT-GEAR Bounded-Delta `act` (2026-12-13)

**Decision:** Retire `guided_close`, `guided_release`, and the D-045 `subgoals` tracker (superseding D-040..D-045) and return to pure bounded-delta end-effector `act` + perception/memory upgrades (GPT-GEAR direction). Retain all general physics/sensing fixes (orientation anchor, hold anchor, `tilt_deg`, `touching`, `on_robot`, scene settling, GL flip, native horizon alignment).
**Why:** Guided tools grew `Session` to 1,600+ lines coupled to LIBERO bowl mechanics and per-task calibration priors, blocking true zero-shot generalization.
**Impact:** `Session` drops to ~540 lines (`EpisodeBackend`-clean), `configs/environments/libero.yaml` briefing is task-agnostic, and zero-shot improvements move to dense depth + bounded driver memory (`docs/plan.md`).

## D-056 — Dense depth maps, sliding image window & structured driver memory (2026-12-13)

**Decision:** Add optional colorized/annotated depth map images (`observation.depth.include_image` / `--depth-images`, `depth_to_rgb`), bounded sliding-window image pruning (`prune_image_history`, keeping bootstrap + last `K` visual obs), and structured `action_history` + `depth_history` (`on_robot`, `rel_ee`) in `llm_agent.py`.
**Why:** GPT-GEAR ablations show dense depth maps outperform point-only back-projection, while unbounded image history inflates token cost and latency.
**Impact:** Zero-shot perception improves without bloating context; `driver_metrics.json` records `total_tokens` and `mean_vlm_ms` for `pai bench`.

## D-057 — Live viewer (`--live`), deterministic watchdog & HTTP sim bridge (2026-12-13)

**Decision:** Ship `LiveViewerServer` (`--live`: MJPEG + SSE + single-file HTML), `EpisodeWatchdog` (`watchdog_timeout` fail-closed flush), `sim_ms` telemetry, and `SimBridgeServer`/`RemoteBackend` (`pai sim-serve` + `--remote-url`) over localhost HTTP using stdlib `http.server`/`urllib`.
**Why:** Real-time observability and Windows↔WSL2 process separation require zero-extra-dep host-portable streaming and hang protection.
**Impact:** Episodes are watchable live, hang-safe, and runnable across interpreter boundaries; `pai bench --tasks` aggregates SR, tokens, `vlm_ms`, and `sim_ms`.

## D-058 — Real-time substep MJPEG streaming across in-process & HTTP sim bridge (2026-12-17)

**Decision:** Stream physics substeps directly to `LiveViewerServer.on_rgb_frames` via `EpisodeBackend.set_live_frame_callback` (both in-process and over `SimBridgeServer` `GET /live_frames` NDJSON → `RemoteBackend`), serve thumbnails via `/snapshot/<cam>` (`image/jpeg`), switch primary views via `/select?cam=` with `_active_stream_id` superseded-stream close, enable `TCP_NODELAY`, and use PNG `compress_level=1`.
**Why:** Persistent thumbnail MJPEG sockets saturated browsers' 6-connections-per-origin limit, and synchronous `/execute` bridge calls buffered until an entire action completed before updating `--live`.
**Impact:** Camera switching is instant, substep video streams live during LLM/MCP `act` and `servo_to` calls (including Windows↔WSL2 `--remote-url`), and post-act capture avoids PNG→JPEG double-encoding.

## D-059 — Custom MuJoCo dual-arm `reBot-Arm-T701-HT` environment (`t701`) (2026-12-17)

**Decision:** Add `T701Backend` (`configs/environments/t701.yaml`, `configs/tasks/t701_pick_place.yaml`) in a dedicated WSL2 `mujoco_t701` conda env with dual 7-DoF arms (`robot0` + `robot1`), Jacobian DLS IK + gravity compensation, `512×512` 4-camera studio rendering (`agentview`, `birdview`, dual eye-in-hand), bitmasked primitive self-collision proxies (`torso_col`, `chest_col`, arm link boxes), and WSL2 D3D12 GPU EGL rendering (`GALLIUM_DRIVER=d3d12`, `MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA`).
**Why:** Validates multi-arm hardware portability of the v1.5 bounded-delta contract outside LIBERO while keeping high-FPS collision-free visuals (~35–49 FPS on RTX 5080 vs ~2.3 FPS on CPU `llvmpipe`).
**Impact:** `tests/sim/test_t701_pick_place.py` verifies dual-arm cooperative pick-and-place, depth queries, and live streaming end-to-end in ~9–11 s.

## D-066 - Per-camera rendering and calibrated front crops

**Decision** Honor each configured camera size and use 512 square for the LIBERO front view. Keep overhead and wrist at 256. For ambiguous container transfers, project measured candidates into the front view using a same-step camera pose.
**Why** At 256 square the bottle labels were unreadable. Interpolating those crops cannot recover missing detail.
**Impact** One bounded calibration query when needed. No object metadata enters the policy. Rendering and image token costs can increase. Historic replays need their original camera profile for pixel agreement.

## D-065 - Wrist inspection and smooth-object lift evidence

**Decision** Use a bounded free-hand preview for ambiguous thin items. Rematch candidates on a new overhead observation and query current depth before grasping. For a lift, allow a stable saturated silhouette with peripheral motion alongside the texture test.
**Why** Small overhead crops hide lettering. Smooth caps can lack enough texture for correlation.
**Impact** Both tests require measured vertical displacement, stable aperture and limited lateral drift. Neither establishes semantic identity or native success. The MCP action contract is unchanged.

## D-064 — Assisted visual selection and measured transfers

**Decision:** Offer the assisted single-arm driver a one-time survey and a transfer helper. The model chooses current image regions. The driver composes depth reads, bounded approach, lift verification and transport. Reject mismatched spatial relations or stale letters.
**Why:** Repeated vision requests consumed the budget while object coordinates and identities drifted. A bounded recent history and fresh target memory reduce repetition.
**Impact:** No new MCP action or simulator state input. Letters expire after accepted motion. The direct and multi-arm paths keep their tools. A scripted region selection is a component test and cannot count as an autonomous rollout.

## D-063 — Optional depth ridge summary

**Decision:** Summarize a raised circular edge enclosing lower samples within an existing overhead depth window. The assisted driver keeps a suggested wall contact separate from the object center.
**Why:** A window center can hit a raised edge. Centroids over neighboring objects can put the gripper over empty space.
**Impact:** Optional depth metadata only, no new actuation mode. This fits a geometric hypothesis using depth samples alone. The policy still selects the object and commands the motion.

## D-062 — Separate lift evidence from source verification

**Decision:** Allow assisted transport after a measured vertical lift with stable closure, coherent wrist texture near the grasp and changing background. Retain the labeled depth path for source verification.
**Why:** In Step 18 the bowl rose with the gripper while contacts were empty and the policy requested no post-lift depth reads.
**Impact:** Existing action observations only. This heuristic depends on wrist framing and texture. It establishes neither semantic identity nor native task success. Contradictory measurements revoke support. MCP and the controller are unchanged.

## D-061 — Initialize the LIBERO command latch once from the settled gripper

**Decision:** Convert the settled aperture ratio to the simulator input convention once at reset. Omitted commands retain the previous input. Explicit open and close replace it.
**Why:** A neutral input before the first explicit command diverged from successful historical trajectories. Recomputing input from contact-limited aperture on every step risks opening a wide grasp.
**Impact:** LIBERO initialization only. No change to the v1.5 tool schema, other backends, or explicit commands.

## D-060 — OpenAI Platform API default (`pai drive`) (2026-12-18)

**Decision:** Switch default LLM configuration to OpenAI Platform (`https://api.openai.com/v1`, `gpt-4.1-mini` in `.env` / `.env.example`), check `OPENAI_API_KEY` alongside `PAI_LLM_API_KEY`, send `max_completion_tokens` on OpenAI endpoints, and omit `temperature` for reasoning/`gpt-5` models (`o1`/`o3`/`o4`/`gpt-5`).
**Why:** Project moved from OpenCode gateway keys to direct OpenAI Platform keys; modern OpenAI models reject `max_tokens` and non-default `temperature`.
**Impact:** `pai drive` and `pai bench` work directly against OpenAI Platform models without OpenCode-specific routing headers or prefixes.

## D-045 — Subgoal tracker: the plan's state lives in the session (v1.5)




**Decision:** The reference package may declare `subgoals: [{name, verify, retry_max}]` — the task's plan as structured data with a verification criterion and a retry budget per subgoal. The session owns the state (`current`, attempts, verdict tail), injects it into EVERY act/feedback payload (`subgoal` snapshot), and the guided tools report their structured verdicts into it. The tracker advances a subgoal only on a PASSED verdict (`caught`/`placed`) and enforces the retry budgets: once a subgoal's failed attempts reach `retry_max`, the tool rejects further attempts with `subgoal_budget_exhausted` — the model's only honest exit is to finish. The reference formatter renders the plan for prompt injection.

**Why:** rounds j/k's 34 legs failed overwhelmingly on subgoal TRANSITIONS and verification discipline — the model re-derived "where am I" from its own transcript every run (j1's fabricated budget claim, k1's unverified re-estimate, k2-k8's close misreads, k6/k7/k19/k29's unverified placements), and re-interpreted the same recovery policy differently each run. The three successes (k5/k23/k33) were episodes where the implicit chain happened to execute cleanly. Moving the state and the budgets into the harness removes that variance class; the model keeps scene judgement and cannot grind a failing subgoal past its budget (the tilt-wall + bowl-pushing failure mode).

**Consequences:** The model's task loop is now explicitly: locate → approach → close → carry → place, each with a declared verification and budget. Hand-executed subgoals (locate/approach/carry) have model-evaluated criteria (taught in the reference); guided subgoals (close/release) have tool-enforced ones. A per-episode generative planner was explicitly rejected — the task is deterministic and the reference IS the plan; a planner earns its place in Phase 3+ for novel scenes.

## D-044 — `guided_release`: the harness executes the placement loop (v1.5)

**Decision:** New MCP tool `guided_release(plate_center_xy)` (available whenever the reference declares the `guided_close` procedure): while carrying the bowl, it descends in 1 cm acts depth-probing the bowl under the gripper each act (the riding bowl's reading tracks the gripper; it STOPS dropping when the bowl rests on the plate — that is the release height), opens, settles ~6 acts, then verifies the placement (the bowl reading within resting_z±0.02-0.04 at the plate's XY, drift ≤6 cm) and returns `placed` / `not_placed` / `aborted_tilt`.

**Why:** 4 carried runs released off-target or before the predicate evaluated (k6, k7, k19, k29 — the release loop was the model's remaining unholdable mechanical loop; the settle-before-finish rule also kept being executed late or not at all).

**Consequences:** The model's task loop is now: localize → approach → `guided_close` (catch, ride-verified) → carry (model, ≤1-2 cm acts with depth verification) → `guided_release` (placement, depth-verified). Everything the model retains is scene judgement; everything repetitive is harness-executed with bounded-delta primitives.

## D-043 — `fingertip_positions()`: true kinematic jaw-tip positions (v1.5)

**Decision:** `EpisodeBackend.fingertip_positions()` returns the world-frame fingertip positions from the kinematics (the LIBERO backend reads the finger bodies' `body_xpos` via the touching map's geom ids; the mock raises NotImplementedError and `guided_close` falls back to a quat-based tip estimate). The guided close's walk targets the tips' ACTUAL mean XY.

**Why:** the walk's stalls require the jaw tips (not the EE) to be at the taught offsets. At 33° wrist tilt the quat-based estimate is off by ~4 cm horizontally — probe-verified: the same walk stalls twice at tilt ~3° and NEVER at 33° uncompensated. With true tips the offline catch rate went 5/5 at catch-time tilt ~49° (`scripts/wsl_probe_gcrate.sh`).

**Consequences:** The tilt gate loosened to 48° (compensated tips make moderate-tilt walks viable). The tilt still rises per attempt; in-leg catch rate ~1/3 (vs 5/5 offline at a fixed start pose) — the residual is the bowl's micro-position after model-driven approaches, which the ±3 cm locate grid cannot fully resolve.

## D-042 — `depth_query(min_world_z)`: the elevated-points centroid (v1.5)

**Decision:** `depth_query` gains an optional `min_world_z`: when set, `center_3d` is the centroid of the region's back-projected points whose WORLD height is at least that value (falling back to all points when none qualify). `guided_close`'s locate phase uses it with `resting_z + 0.05` to find the bowl's RIM RING — a ring's centroid sits over the bowl centre.

**Why:** the first locate version picked the patch whose plain mean read highest — that sat on the rim EDGE (k26: recentered 5.6 cm off) because the rim top reads higher than the bowl's interior mean. Later: the elevated filter caught the ROBOT ARM's links in the birdview/agentview (k28), so the locate now uses the wrist camera only (its downward view has no arm in frame; at the close depth the wrist cam reads its own jaws — k30 — so the locate runs at the HOVER, before descending).

**Consequences:** The locate is honest about a moved bowl but its residual error is ±1-2 cm (a partial ring's centroid is biased toward the visible arc); combined with the 5 mm walk steps it lands inside the catch zone most attempts.

## D-041 — Ride verification inside `guided_close` (v1.5)

**Decision:** A stall (ratio ≤ stall_max) or a rim-pinch read (0.45-0.75 with finger contacts on the bowl) is verified by LIFTING 4 cm and depth-probing the bowl at its known XY through the wrist camera: elevated = a real catch; table-level = a false wedge — the walk reports `rejected_catch` and hands control back (walking on would oscillate around the bowl centre and squeeze it, k10). All camera calls pass `cam.name` strings (k15-k17: two call sites passed CameraSpec objects); any exception inside the verification is recorded as a `verify_error` trace entry, never fatal (k16).

**Why:** the stall signature is ambiguous (real wedge vs outer-lip jam), and j4/j5/j8/k8 showed catches that did not hold the bowl. In-episode ride verification converts false catches into free retries inside one tool call — no tilt cost per false catch.

## D-040 — `guided_close`: the harness executes the verified close walk (v1.5)

**Decision:** New MCP tool `guided_close(bowl_center_xy)` (available when the reference package declares the optional `guided_close` procedure — the scene numbers live in the reference data, never in code). The model localizes and approaches as before, then hands the CLOSE to the harness, which executes the probe-verified touch-servo walk with bounded-delta primitives (per-act deltas ≤5 mm, orientation passive per D-030/D-032): descend to the taught depth, close one act at a time, read the ratio (1=closed), stop on a stall (ratio ≤ stall_max = the CATCH), step one `step_m` toward the model-supplied bowl centre on every non-stall read, until caught / act limit / tilt guard (aborts above the reference's `abort_tilt_deg`). Consumes native steps and exactly ONE model action; emits a `guided_close` event with the trace.

**Why:** 12 legs (j1-j8, k1-k4) failed one at a time on close-loop discipline — each run misread a different branch of the taught close decision tree (mid-travel aborts, reopen-after-catch, same-spot re-closes, wrong-bowl closes), while the mechanical walk itself was verified 5/5 (probe 3) and 2/2 end-to-end (full-cycle probe) in dead-reckoned probes. The compound probability of following ~15 conditional rules correctly in one episode was the binding constraint. Moving the walk into the harness removes the loop from the model's per-turn error surface while keeping localization, approach, lift/carry/release and aborts model-driven.

**Consequences:** The model's role narrows for the close step (user-approved, 2026-12-07); the `touching`-gated cadence and trend rules remain in the reference as the fallback hand-close path. The walk's per-iteration trace lands in the result payload and the `guided_close` event for forensics. The reference loader validates the procedure block (`axis`, `depth_z`, `step_m` ≤ 0.05, `stall_max_ratio`, `empty_min_ratio`, `max_close_acts`, `abort_tilt_deg`); `empty_min_ratio` is currently used only as a trace annotation (the probe walk steps on every non-stall read).

## D-039 — Driver-side state echo: within-episode memory aid (v1.5)

**Decision:** The driver maintains a rolling echo of the model's OWN recent findings — the last ≤4 depth reads (deduplicated, `center_3d`/`closest_3d` per camera) and the last close outcome (turn, `gripper_ratio`) — and injects it as a compact `state_notes` block into every act result (`src/driver/llm_agent.py`). Scene-independent: a pure echo of tool outputs the model produced itself. Also: the system prompt now forbids claiming a budget is exhausted without quoting the actual used/limit numbers from the budgets panel (j1 fabricated an exhaustion at 200/2000 steps and aborted).

**Why:** gpt-6-luna under-uses its own transcript — j5 called the bowl position "uncertain" immediately after probing it, and re-probing burns the depth budget and turns. The echo makes the model's own measurements cheap to consult at the point of decision.

**Consequences:** The depth tool's accuracy was measured sub-cm when the patch is well-aimed (probe 2.5: 2–5 mm at the GT-projected patch; ±8 px patch offsets move the reading ±5 cm because the patch physically moves — patch-aiming sensitivity, not tool noise), so the category-2 error floor is clean and the remaining localization failures belong to patch aiming and rule execution, not instrument noise.

## D-037 — Rotation-authority stiffening measured and REJECTED; the soft hold is load-bearing for the catch (v1.5)

**Decision:** `ArmProfile.orientation_kp` (optional, None = stock) plumbed through `control_profile_from_config` and applied by the sim backend as an OSC rotation-channel kp override (kp indices 3:6, kd scaled by the same per-element ratio) AFTER `reset()` — LIBERO's `hard_reset=True` re-creates the controllers, so a pre-reset patch is silently wiped. **The stiffening itself is REJECTED with probe evidence** (`scripts/wsl_probe_orkp.sh`): at rotation kp 300/450/600 the wedge contact no longer forms (close reads 0.88-0.92 = closed on nothing, vs the stock 0.03 stall) and the tilt EXPLODES during the contact fight (97-166°, vs stock hold ≈27°). The soft passive hold is not merely tolerated — it is the bite mechanism: the compliant wrist rolls with the contact torque, letting the jaws wedge onto the rim edge. Stiffening fights the contact, flings the arm, and prevents the catch. This closes the controller-layer orientation-authority lever (the D-032 Phase-3 entry point) with measurement: the remaining drift wall is inherent to the compliant bite and is managed at the recipe layer (settle-retreat cycle, D-036) and by keeping episodes short (trajectory replay).

**Why:** D-032 documented "stiffer rotation gains or feedforward" as the Phase-3 fix path for the drift wall without measuring it. The probe falsified the hypothesis the same way the D-032/D-033 active-correction variants were falsified: contact-compliance and restoring authority trade off against each other, and the bite needs the compliance.

**The same probe found the wedge-catch** (`scripts/wsl_probe_wedgecarry.sh`, 5/5 carry): pressing the jaws into the rim at a +5 cm offset along the closing axis (world Y), descending to rim depth (z≈0.92-0.94) and closing until the ratio STALLS near 0.03 produces a friction-wedge grip that carries the bowl (6.6-9.5 cm lift) reliably at stock gains. Its catch window is ~2× wider than the cavity-pinch window and its failure mode is observable in-band (stall 0.03 vs empty 0.91), so it is now the reference's primary close (WEDGE-CATCH note in `configs/references/libero_spatial-0.json`).

**Consequences:** `orientation_kp` stays plumbed (hardware-portable; backends without such a channel ignore it) but is unset in `configs/environments/libero.yaml` — stock gains are the validated semantics. The tilt guard remains the drift-wall management tool; the wedge-catch shortens episodes further (a stall is one close act, not a grind).

## D-036 — `touching` contact readout + the rim-edge centering rule (v1.5)

**Decision:** (1) Every observation's proprio gains `touching`: the live mujoco contact list between the robot's collision geoms and the scene — per contact: `part` (left/right finger + pads, hand, arm — classified from robosuite's `important_geoms`), `other` (the other geom's BODY name), `point` (world xyz). Capped at 6. GENERIC robot-level sensing (the same class as `on_robot`). (2) The localization rule the failure analysis exposed: **a small region's `center_3d` reads the surface point under the centre pixel — for a bowl that is the NEAR RIM EDGE, ~5 cm off the bowl's centre** (the rim occludes the centre from the oblique camera; measured: the reading stayed constant at [−0.011, 0.186, 0.951] across a centering loop while the bowl's centre is at [−0.063, 0.202]). The taught recipe: probe a MAX-SIZE region (32×32), average the xyz of the ELEVATED points (≥0.93) — that centroid is the object's centre.
**Why:** the consistency failures decomposed into (a) the catch lottery — the model centres on `center_3d`, lands ~5 cm off, the jaws catch the rim edge, ratio reads a plausible 0.61-0.85, the bowl slips on lift (h2: a 0.61 close inside the "secure" band slipped — the ratio measures jaw closure, not grasp security); (b) the orientation random walk (contacts knock the wrist, passive hold freezes the result, no restoring authority — D-032). The contact list lets the model tell a two-jaw pinch from a one-jaw edge push after every close; the centroid rule removes the systematic 5 cm centering bias.
**Consequences:** Contract stays v1.5 (additive). The mock returns `[]` (no contact simulation). The sim-tier contact test asserts the payload shape with real mujoco contacts (which part touches depends on the chaotic contact outcome — dead-reckoned maneuvers miss the finger bite as often as the models do, which is precisely the point). The centroid rule is reference data (per-task procedure), the sensor is harness-generic.

## D-034 — Episode budget raised for the retry loop (v1.5)

**Decision:** LIBERO episode budgets raised to 160 model actions / 2000 native steps / 1800 s / 60 depth queries (was 80/1000/900/40, D-015). Scene-independent (env-level config).
**Why:** The consistency campaign measured the grasp catch as a **stochastic contact event**: at the model's ~1-3 cm positioning precision, each close cycle catches with p≈0.1-0.35, and the recovery loop (re-localize → re-descend → re-close) is working as taught — but every budget-exhausted failure (d4, d5, f1: 78-80 acts) died MID-GRIND with the loop still converging. The retry distribution was truncated by the budget, not by the method. GPT-GEAR's own LIBERO configuration budgets 4000 native steps and 100+ decision rounds.
**Consequences:** The D-015 budget rationale (40/600/600 mock; 80/1000/900 libero) is amended by campaign evidence. Success rate at n retries follows 1−(1−p)^n — doubling the budget roughly doubles the effective attempts. Wall-clock cost per failed run grows; acceptable for the milestone.

## D-035 — Native env end must terminate the session gracefully (v1.5)

**Decision:** Two fixes for the lost-result crash class discovered in the consistency round (g3/g4). (1) `after_policy_action` (base + LIBERO) now checks `ended()` and returns `"environment_ended"` — when the env terminates natively (the success predicate fires mid-episode), the SESSION learns of it at the next act boundary, records the result, and the model's subsequent acts receive the graceful `episode_ended` rejection payload. Previously only the native-step horizon was checked, so a natively-terminated episode left `stop_reason` unset and the model's next act hit the backend's terminated-episode guard — the MCP tool errored, the driver crashed, and a SUCCESSFUL run was recorded as `episode_failed/no_result_recorded`. (2) The driver's dispatch loop catches tool-level `RuntimeError`s, logs a `tool_error` transcript entry, and breaks gracefully instead of crashing.
**Why:** g3 crashed at turn 130 with an unhandled TaskGroup exception; g4 reproduced with `RuntimeError: tool error: Error executing tool act: executing action in terminated episode` — the run's real outcome (likely a success) was unrecoverable. The successful episodes (attempt 19, c3, d1, d2, g1) survived only because their models happened to call `finish`/`status` after the env ended.
**Consequences:** Results are recorded for every terminated episode regardless of model behavior. The mock inherits the base guard (the same crash class existed there). No contract change (session-level behavior).

## D-067 - Evidence before assisted transfer

Decision. Check projected source visibility against current depth. For competing candidates request a cue, alternative and contrast, allowing one inspection before abstaining.
Why. A geometrically feasible grasp can transport the wrong object. A client finish cannot establish task success.
Impact. Invalidate visual evidence after motion, preserve bounded delta control and score native outcomes. Keep reviewed identities offline and report the single SOL diagnostic separately from Luna.

## D-068 - Choose the grasp after identifying the target

Decision. Survey container tasks before selection, treat the initial grasp as advice and rank approaches for the same source using live geometry, estimated jaw travel, access and remaining actions.
Why. A short upright object was rejected when taller distractors existed. An automatic wrist trip for a different object could exhaust the action budget.
Impact. The wrist label view is optional. A missing rim permits one concentric probe. LIBERO exposes optional joint travel and foreground extents as diagnostics. The MCP commands and bounded servo remain unchanged.

## D-069 - Observe the scene without supplying the answer

Decision. The harness improves what the model can observe. The model infers identity from the instruction and sensor evidence. Geometry verifies correspondence and physical feasibility only.
Why. An unmeasured object might be the requested target. A successful grasp alone cannot establish identity.
Impact. Inspect uncertain objects within budget, keep competing views available and abstain if ambiguity remains. Keep simulator identities, true poses, reviewed labels and hidden predicates out of planning. Native termination and scoring remain evaluator responsibilities.

## D-070 - Sensor-based paired transfers

Decision. Offer an assisted helper for two ratio-controlled hands with depth and wrist cameras. The model assigns current wrist regions to overhead supports. The driver checks same-step geometry, separate paths, grip stability and observed lift for each hand.
Why. The arm itself hides tabletop objects from overhead. The old scripted baseline used private coordinates and could not verify perception.
Impact. Direct act remains available. The helper composes bounded MCP commands. No semantic labels or task configuration enter the driver. T701 state indices select reproducible jitter streams, preserving state zero.

## D-071 - Verify a lift against a plain background

Decision. For assisted transfers with little background texture, compare a wrist depth patch before and after the vertical lift. Require a coherent non-robot surface to move with the gripper at stable aperture. A partial rise permits one more vertical check.
Why. Little visible parallax can obscure a successful pickup. A rim can also settle during the first lift, leaving the object moving slower than the hand.
Impact. Spend at most three depth reads and use at most one additional vertical segment. Block lateral carry without evidence. Standalone grasp commands retain their requested lift. The check cannot establish identity or native success.

## D-072 - Calibrate LIBERO tool feedback against independent sensors

Decision. Convert robosuite's xyzw flange pose into the v1.5 wxyz tool frame with a fixed local half turn about X. Apply world rotations directly. Compute aperture from both robot slides and wait for commanded finger travel within the native horizon.
Why. The earlier sign correction hid a reversed Y rotation and coupled X and Z. The wrist camera contradicted feedback on all three axes. A stationary wrist also ended some close commands after one native step.
Impact. This supersedes the earlier rotation sign workaround. Negative world Y pitches the downward tool toward positive X. A grasp blocked by an object can report partial. Old motion recordings can diverge. The wire contract and native success criteria stay unchanged.

## D-073 - Bound recovery with fresh depth evidence

Decision. Keep the depth windows of newly separated silhouettes on their own sides of the image boundary. Check the original aim before accepting a wider source rim or a level inner support. Check the full projected path before shortening low transfers. If an already supported rim grasp becomes uncertain, allow one vertical depth test.
Why. A taller neighbor can bias the landing point even after visual separation. A change in jaw width can mean settling or a slip.
Impact. Arm occlusion takes precedence over centering advice. A failed or partial recheck cannot resume transport. Sensor evidence authorizes motion only. The model still selects identities and only the native evaluator can declare success.

## D-074 - Measure height from the operating surface

Decision. Preserve the current pinch center's height above the calibrated base work surface in compact model requests. Use the same reference for motion and guarding. Report local elevation separately.
Why. A floor scene's object initialization offset was 35 mm below the measured floor. The shortened prompt also discarded the height reading. A raised support can make a short object appear tall.
Impact. LIBERO reads fixed workcell calibration without movable-object poses. Depth on bare ground independently checks the reference. Absent calibration stays unknown. Signed top differences describe vertical separation only. The MCP action and observation schema is unchanged.

## D-075 - Check the inner rim and its surrounding clearance

Decision. Fit the first ridge around a measured depression independently of the highest edge. Require agreement across two windows and room for the open gripper. A partially rising rim can use a third vertical segment for lift evidence.
Why. The top edge of a drawer biased the grasp outward. A rotating bowl then moved out of the first wrist patch.
Impact. An optional depth diagnostic preserves both heights. Additional measurements and vertical actions count toward the episode limits. Only fresh lift evidence permits a carry. The evaluator and bounded action interface are unchanged.

## D-076 - Check labels and partial container walls before approach

Decision. Before a top-down container transfer, consider low objects with similar visible widths or heights for one close-up. Verify a destination rim narrower than the gripper travel in a wider window with the same aim.
Why. Two differently shaped packages looked alike at a distance. A fragment of one basket also produced an off-center fit.
Impact. The model sees a fresh letter and a possible rival. Only overlapping walls at consistent height can qualify an off-center destination. A blocked approach ends when retreat and a new transfer cannot fit. The same camera, depth and action budgets apply.

## D-077 - Preserve visible alternatives and measure tilted rims

Decision. For a partially covered raised surface with a visually similar alternative, move the empty hand away from its measured center before comparing supports. Check a sloping rim in two depth windows before using it for contact.
Why. A fixed inspection direction covered the intended source. The exposed bowl rested at an angle and its highest points alone did not describe its full rim.
Impact. One survey expires all prior letters. An optional `tilted_ring` measurement preserves the physical high point. Return to the previous view counts against the restart estimate. The agent still chooses the object.

## D-078 - Cap paid episodes across the whole verification gate

Decision. Reserve one SOL slot inside the gate ceiling. Only an uninterrupted prefix of confirmed Luna successes can pause for budget and resume after approval with the same settings and evidence.
Why. A failure can leave fewer than 13 approved episodes. A completed prefix has useful evidence but cannot establish the full streak.
Impact. A budget pause exits with status 3, without triggering SOL. Verify the source, runtime, ordered episode identities, results and usage before another request. Invalid or missing usage stops the gate.

## D-079 - Check support after two-arm release

Decision. In the matching-pad simulation, require both cubes to lift, leave the fingers and rest fully on their own pads for 60 ms. Count consecutive simulation steps. Reading status cannot advance this interval.
Why. Open hands and cube centers near a target also occur during a fall or with a cube hanging over the edge.
Impact. After the hands open, the driver can hold still for up to four bounded actions while awaiting the native verdict. It stops on termination, rejected motion or lost feedback. Goal coordinates and contact identities stay inside the evaluator. The shared-tray criterion and v1.5 control interface are unchanged.

## D-080 - Preserve repeated camera observations

Decision. Keep the original filename for each step and camera. A changed render at that same step gets a digest suffix. Consumers read the logged path.
Why. An additional observation without motion replaced seven original images in two sorting runs. The physics and the later checksums were intact.
Impact. For old recordings, mark the first image unavailable only when the same camera path, same step and later logged size and digest prove replacement before motion. Other mismatches remain errors. Never report a pixel comparison against a replacement.

## D-081 - Verify a grasp by observing a moving surface

Decision. Require stable gripper readings and measure a near-hand patch of the assigned color before and after lifting. Check its displacement against the hand in three dimensions.
Why. Shading and partial visibility caused false stops with a fixed central crop. Matching color alone also accepts a stationary pad.
Impact. The two-arm driver reserves four additional depth reads. A missing, stale, stationary or slipping measurement prevents transport. The simulator retains responsibility for scoring.

## D-082 - Separate ordered stacking from parallel placement

Decision. The model chooses the arrangement, the ordered source letters and their destination. A stack uses one marked support, followed by a fresh measurement of the moved base. All motion remains bounded MCP act calls.
Why. Two simultaneous paths to one location collide. The released base can settle away from the marker center.
Impact. The independent evaluator remembers whether the base was lifted, released and stable before interaction with the top. Count paired trials as one skill in the coverage table. Preserve v1.5 and existing tasks.

## D-083 - Ask for a paired visual decision before manual localization

Decision. When a two-arm assisted episode starts with complete labeled views, offer coordinated transfer, inspection or finish. Inspection restores full controls. Dispatch only tools offered in the current request.
Why. An extra briefing, repeated observations and manual depth calls consumed the next request's budget before Luna selected a pair. The transfer driver already verifies both wrists and the destination.
Impact. Keep the full front view, annotated panels, current pinch heights, budgets and native checks. Skip this shortcut for references, missing images or minimal control. Historical tests reproduce the original full prompt separately.

## D-084 - Give the model an independent adaptive policy

Decision. Expose an opt-in adaptive driver. The model chooses observable goals or direct synchronized actions. Each local execution has an observation number, deadline and action allowance.
Why. A repeated simultaneous placement was infeasible. A new strategy must come from the model. Preserving the old camera sheet can also exhaust the next request's reserve.
Impact. Keep one fresh labeled observation and complete tool exchanges. Expire stale targets and check interruption before each act. Preserve the v1.5 MCP contract, minimal interface and assisted default.


## D-085 - Bind the order of manipulation to an explicit choice

Decision. In adaptive mode the model names the hand, source, support and order of each operation. A place can refer back to an object already released. Independent picks can run together.
Why. A previously feasible pair of destinations can require different sequences. A missing dependency must be resolved before moving either hand.
Impact. Reuse measured grasp and support skills with per-action feedback. Keep the assisted scheduler and direct delta interface. Check every reference against the current camera sheet.


## D-086 - Use projected depth for short-horizon motion

Decision. Before adaptive transport, measure the corridor from camera calibration and measured contacts. Rank transit heights by distance, clearance and time. For relative position goals compare straight, lateral and upward proposals at the current pose.
Why. A destination within the nominal workspace can have an occluded or blocked approach. The overhead camera may see the gripper instead of the space near the grasp.
Impact. Recheck Cartesian and orientation bounds, floor and arm separation before each MCP action. Use wrist samples for pickup gaps. Unmeasured routes return to the model. Honor the inclusive final pixel on both backends.


## D-087 - Distinguish observed effects from evaluator outcomes

Decision. Track lift, grip, progress, support location, opening and persistence by arm and observation generation. A changed destination, expired grip, stall or lost wrist evidence interrupts the pending action.
Why. An open gripper does not prove placement. A side-wall depth reading can look too low, and a simulator can end a task before release.
Impact. Reproject the expected top into a live wrist view. Require separate observations for persistence. Keep support schedules and native checks outside the driver. Treat a detection without a corrected outcome as an incomplete recovery.


## D-088 - Offer current choices and preserve verified loads across replanning

Decision. Offer an inspection or the eligible visual plans at an ordinary goal boundary. Keep the full operation editor and direct deltas available through take_control. When a destination moves after lifting, require a new model choice with fresh support letters.
Why. Unrestricted repeated inspection consumed the reply allowance. One interrupted grasp can remain valid even though its destination is stale.
Impact. Derive alternatives from labeled camera regions without task keywords. Reject stale or repeated proposals. Validate the new route and grip, then resume only the authorized place sequence. Log measured and revised goals separately.


## D-089 - Evaluate selective handling without exposing the answer

Decision. Add an optional visual cue and an independent no-contact check to stationary two-pad simulations. A layout specifies scene geometry and cue separately. Only the evaluator receives the rule, target side and ground-truth contact history.
Why. An unchanged two-object plan can satisfy ordinary sorting. Changing only the cue must change which hand acts, with the other object protected throughout the episode.
Impact. The selected cube must lift, contact the matching pad, fit completely and settle after release. Robot contact with the protected cube or displacement beyond 5 mm irreversibly fails the trial. This is an authored transfer challenge, separate from external benchmark coverage. No change to the v1.5 control contract.


## D-090 - Separate pickup geometry from final placement

Decision. In single-arm adaptive inspection, ask the model to choose pick and place independently. A clue about what lies below the source refers only to the initial scene.
Why. A model can correctly describe the counter under an upright item while repeatedly calling the sloping destination level. A second thin package can also look like a landing surface.
Impact. Require a measured rim before a rim pinch. Flag conflicts between depth and placement before contact. A changed description alone cannot clear a destination conflict. This changes the adaptive model tools only. Use the recorded revision for replay. MCP remains at v1.5.


## D-091 - Validate spatial choices before contact

Decision. For an adaptive spatial request, use the measured bracketing relation as the source comparison. Ask separately for a destination from current observations. A raised rim, slope or occluded depth reading cannot establish a level landing.
Why. An incomplete tool reply followed by a valid but inconsistent destination produced a wrong release. The relation check already has both landmarks and gains no evidence from another description.
Impact. Keep the original reply for replay, omit malformed arguments from model history and reject them before dispatch. Preserve comparison, strategy changes and bounded manual control. This changes the adaptive tool schema only. MCP remains at v1.5.


## D-092 - Keep direct control consistent with the completed survey

Decision. After the first inspection, direct mode keeps the full editor and motion tools. Offer a one-time return to the measured choice using the current frame. Hide the completed initial inspection.
Why. The previous prompt still asked for the initial survey in direct mode, so the model requested a duplicate and abandoned a feasible plan.
Impact. A matching observation can retain the selection. Motion, cancellation, changed regions, a blocked or loaded hand and new grasp or destination constraints prevent resuming. The return issues no command or depth query. Only adaptive model tools change.


## D-093 - Recover a missing rim and recheck obstructed transport

Decision. If no rim is measured for a requested top rim grasp, compare two stronger RGB edge passes. Probe up to three previously unlabeled patches that agree within two pixels. Only depth-confirmed rims receive additional letters. A partial robot obstruction or blocked sweep can trigger a retreat before contact.
Why. A visible object can be missing from the menu. Finding it does not clear the carrying path. Moving the empty hand sideways can obscure the destination.
Impact. Previous regions prioritize remeasurement only. The model must select again after motion. Reserve depth for the route and grip. A failed wall check excludes that pinch until new physical evidence. No control contract change.


## D-094 - Separate wrist evidence from overhead destinations

Decision. After an interruption with a load, keep both wrist images and show selectable labels only on current overhead regions. Advertise placement only when there are enough distinct supports. Validate all assignments and fresh grip readings before probing depth.
Why. A wrist letter was mistaken for a support. A partial proposal consumed one of the readings needed to verify both releases.
Impact. The model still chooses the assignment. Each loaded arm needs a separate current region for this recovery skill. Manual inspection and finish remain available. The MCP contract and the initial two-arm menu stay unchanged.


## D-095 - Rotate side entry away from a measured flank

Decision. For an adaptive side pinch with sufficient jaw margin, check current overhead samples for a raised patch alongside the approach. If one side is crowded, rotate the tilt direction 30 degrees away and shorten the empty-hand waypoint to the measured entry clearance plus 8 mm.
Why. A lateral offset alone still swept the palm through the obstruction. Separate vertical-axis rotations stalled at staging.
Impact. Keep the measured final contact, the two bounded tilt commands, the collision stops and lift checks. A sparse sweep cannot certify the entire arm. No extra queries or baseline changes.


## D-096 - Return to the current choices after a reach rejection

Decision. For a two-hand proposal rejected before motion on reach or separation, exclude that exact choice on the current observation. Direct inspection can return to the menu only with the same observation generation, identical regions and no suspected load or active stop.
Why. The planner rejected an unreachable pairing but repeated inspection alone could not repair the assignment.
Impact. The model chooses a revision. No arm swap is automatic. New motion invalidates the permission. For single-hand transfers a rejected edge also identifies the adjacent measured patches. No MCP or baseline change.


## D-097 - Check the declared relation before moving one hand

Decision. In the adaptive two-hand menu a single pick requires the model to name its source color relation to a current overhead letter and its placement color relation to the selected source. Either can be unrestricted. Compare the observed saturated patches on a circular hue scale. Reject contradictions and ambiguous comparisons before motion.
Why. Treating every overhead region as a destination erased a distinction between landmarks and supports. The first trial and its cue reversal selected the same hand.
Impact. No candidate is picked automatically. Full orderings and direct control remain available. A model can still misunderstand or omit a constraint. Identity, task rules and evaluator verdicts stay outside the driver.


## D-098 - Check the visible footprint of a tracked support

Decision. Apply the existing fixed-view size tolerance to projected bounding-box area as well as width and height.
Why. A same-color patch with less than half the area could match both span limits and interrupt an otherwise visible placement.
Impact. Only one plausible patch can confirm continued tracking. A missing match, similar duplicate or inconclusive displacement still prevents initial transport. No controller access to task identities or object poses.


## D-099 - Separate a single-object rule from authorization to move

Decision. Use a motionless select_one decision before offering single-object transfers in the paired menu. The model declares a current reference, whether to move or protect its color and a placement relation. It must then choose a compatible plan on the same observation or finish.
Why. A model could state one relation but choose a conflicting hand, then bypass the rejection through direct control. The full editor cannot supersede an active single-object instruction.
Impact. During confirmation, deny manual mode and incompatible proposals. Validate the relation again immediately before execution. New observations invalidate the pending rule. No change to MCP, baseline schemas or the single-arm path. A wrongly declared rule can still fail.


## D-100 - Describe outlines before drawing region labels

Decision. In a paired adaptive view, compare a saturated overhead patch in the original image with an ellipse and its filled bounding rectangle. Report round, oval, square, rectangular or uncertain evidence. Reuse the current reference letters.
Why. After the model separated the color rule from movement, it twice described a square patch as the round reference. The white annotation boxes can obscure silhouette cues.
Impact. This description cannot choose a reference, move a hand, determine a task or certify the object's identity. Unclear or small patches have no asserted shape. The label overlays, selection guard and motor contract remain unchanged.

## D-101 - Let the model choose the control mode

Decision. Offer reaching and operating as distinct driver tools in the opt-in model_planned policy. Defer returning.
Why. Free-space goals can use geometric planning while contact decisions need fresh evidence and model authority.
Impact. Each operating decision issues at most one bounded act. The driver never switches modes automatically. MCP stays at v1.5.

## D-102 - Separate visual labels from measured references

Decision. Expire image labels on movement and retain selected world coordinates as static landmarks.
Why. An image index belongs to one observation. Repeated requests for stale regions consumed the 32B budget.
Impact. The model selects the contact feature and each subsequent motion. A landmark cannot establish object motion or grasp success.

## D-103 - Make motion recommendations visible

Decision. In measured transfer mode, suggest a control from jaw feedback, measured offsets and recent progress. Include RGB tone samples for landmark comparisons.
Why. The model switched targets before arrival and repeated stalled commands.
Impact. This is a hybrid policy. Recommendations encode grasp and transport heuristics. The model may override them and still commands each precision action. A pass measures the combined system.

## D-104 - Validate shared landmarks before accepting measured points

Decision. For simple between instructions with an exactly repeated destination phrase, ask first for the destination and source feature. Require a measured source bracketed by that destination and another landmark.
Why. A reminder did not prevent inconsistent selections. The cue can be checked without simulator labels.
Impact. Direct control remains available. The check cannot establish object identity. A wrong destination or an inaccurate depth measurement can still mislead the model.

## D-105 - Select a contact after measuring the source

Decision. Refine D-104 by requesting only the support first. Offer source and feature together, excluding center pinches on rings wider than estimated open travel.
Why. A 101 mm bowl could not fit through an 80 mm opening. The model chose a surface before seeing its candidate geometry.
Impact. This filter uses current travel and normalized closure and leaves direct commands available. Unknown capacity does not exclude a grasp.

## D-106 - Probe release after strict replay only

Decision. Evaluate withdrawal in an opt-in, disposable LIBERO replay after scoring a matched release. Keep the live terminal state, budgets and MCP v1.5 unchanged.
Why. Native termination during release provides no persistence window.
Impact. Bounded, validated diagnostic actions and sampled evaluator measurements are separate from the policy, recorded success and live streak.

## D-107 - Retain progress and check measured carries in both modes

Decision. Compare synchronized motion and jaw readings against the requested point. Require a reason to undo progress or press again after resistance. Share measured load clearance checks across Reaching and Operating.
Why. 32G backed out of a converging descent and dipped after lifting. A failed reach also led to an unchecked precision carry.
Impact. The model retains the option to correct course. A reason cannot override collision checks. A relative wrist match supports a past lift, never identity or continued retention. Unmeasured obstacles remain possible.

## D-108 - Inspect multiple regions on one observation

The model-planned driver accepts up to four distinct depth windows in a read-only turn. It checks all windows and the remaining budget before dispatch. A failed or mismatched reply invalidates the batch. Motion still requires a separate decision.
The 32L driver dropped four valid requests together. Fresh explicit depth evidence now allows at most three extra stationary turns. Cached reads and repeated observations cannot extend this allowance.
The MCP interface and the one-action Operating limit stay unchanged. Sensor calls already made still count if a later reply fails.

## D-109 - Recover visibility before moving

When the robot blocks both the overhead and front views, Reaching can inspect the same projected path from the moving wrist. Every tile must clear the original margin on the current step with matching camera geometry.
The 32K approach had no usable external view. Either a camera quaternion or validated image axes can establish the projection. Stale, incomplete or obstructed measurements still stop that path.
For transfers, the measured destination peak and estimated load below the pinch set a lower bound on carry height. These checks cover visible geometry and cannot certify full-body clearance or object identity.

## D-110 - Bound feedback cost and damp repeated precision steps

The model-planned driver delivers native initial wrist views and 256-pixel previews after multi-arm motion. Sensor queries continue to address the native grid. Two 512-pixel wrists previously reserved 32,768 image tokens on each Luna request. The two previews reserve 2,048. These are local estimates.
For an unchanged `toward_xyz` target, if observed travel differs from the previous command by over 5 mm, subtract 40% of observed travel before bounding the new command. The reBot arms drifted and oscillated during descent.
Fresh targets, explicit deltas and Reaching retain their existing semantics. Evaluate fine-detail loss and live model decisions separately.

## D-111 - Check landmarks and sample visible multi-arm surfaces

For a shared destination in a between relation, require measured surfaces at both ends. Permit the model to clear its selection before motion on the current frame. Preserve the sensor cache. A model-requested finish records the claim separately from native completion.
The previous controller offered a relation with an occluded endpoint and accepted a wrong-object completion report.
On multi-arm setups, sample up to two compact color regions per wrist and overhead at startup, reserving six queries. Show RGB and fixed world coordinates without assigning roles. Self hits and stale readings are excluded. Edge-clipped and neutral regions may be absent. Manual sensing remains available.

## D-112 - Bound SOL participation in model-planned control

Use the opt-in `--policy model_planned --model sol-luna` route. SOL receives up to two initial turns until a point set or action exists. After four turns without an accepted action, one additional SOL recovery call is possible before the normal inactivity stop. Luna handles other turns.
Step 35 showed different source choices under identical observations. This route tests selection without paying SOL rates for every motion.
Use one shared token, action and time budget. Each request uses its routed model's prompt reserve. Log per-turn model, route and cache count when supplied. Decision replay rejects a changed model sequence. Existing single-model defaults remain unchanged.

## D-113 - Share static arm positions between models

For hybrid multi-arm sessions with visible survey samples, expose `map_points` before movement. The model supplies named world XYZ coordinates for every arm. A valid map transfers control to Luna and can be replaced before motion.
Step 35 repeated observations and never moved. The new context removes duplicate observation calls, retains manual sensing, and omits the overhead preview after mapped motion when a front camera exists.
Each `nudge` requires the current step, one name and explicit jaw states. It expands to one checked Operating action. The map stores no sequence. Direct corrections remain available. The driver checks structure and motion limits but cannot establish object identity.
Wrist sampling uses the contiguous tone around the midpoint to reduce side-face bias. Paired targets use a 20 mm descent cap and 0.8 drift compensation instead of 0.4 after tracking error. Direct deltas remain unchanged.

## D-114 - Preserve paired transport intent through sensing

Step 37 opened both hands while moving back toward the pickup positions after two sensing turns.
For paired maps remember the last target per arm, recent command count and hand height at the first accepted close command. Report signed travel from closure and residual distance on subsequent decisions. A close command cannot prove object retention.
Reject a first open command with at least 4 mm lateral travel. More than 25 mm above closure, require an explicit reason for stationary release so elevated placements remain possible. Apply the checks to both named and direct Operating commands.
After a fresh mapped observation, use compact proprioception and the current images instead of replaying earlier motion replies. Keep sensing replies and interruptions until a new observation.

## D-115 - Route model calls at adaptive decisions

Step 38 lost grasps and transport progress across repeated motion decisions.
Allow the opt-in sol-luna router on adaptive programs. Luna handles initial single-arm inspection. SOL can select from current measurements or paired menus and reconsider blocked operations, up to two calls per role if the request fits.
The model selects manipulation intent. Local feedback controls bounded motion and can interrupt it. Record the actual model and route on every call.
Keep model_planned separate. Its empty-hand warning combines closure, height above a nearby visual patch and lack of upward travel. Treat the warning as a reason to inspect, never as proof of object identity.

## D-116 - Keep T701 dynamics independent of the viewer

Step 39 recorded a successful stack that failed in fixed-action replay. A single identical command produced different measured poses with and without live frames.
Run the existing live MuJoCo forward updates on the same substeps in headless mode. Only rendering and delivery depend on the callback.
Preserve original replay receipts and check the same commands and model choices again. The live dynamics, tolerances and scoring remain unchanged.

## D-117 - Separate native success from a load-bearing placement

Allow a disposable matched replay to measure free-body poses and MuJoCo contact forces after scoring. No evaluator data or continuation commands enter the live policy.
The Wine rack goal could be true with the bottle still gripped. Require a recorded open command after closure, measured opening, maintained goal, clearance and stable support. A diagnostic opening cannot pass on behalf of the policy.
This audit applies to translated free objects. Articulated and in-place skills need separate criteria. Native termination and MCP v1.5 stay unchanged.

## D-118 - Reorient long loads across measured inclines

For an adaptive side grasp with model-selected inclined placement, fit the current depth grid and align the long axis across the grade. Reject inadequate span, ambiguous slope, unconfirmed grip or inadequate measured rotation.
Upright release failed on an incline. The new skill limits lateral corrections during loaded turns and descent, then opens while lowering a short distance. It uses public observations only.
The wrist rotation is a proxy for the object. The skill cannot prove that a surface will prevent rolling. Report independent support measurements separately.

## D-119 - Sensor-guided non-grasping contact

Offer the model a stroke for a press or horizontal push instruction. Bind its order or target and push direction to this observation. Measure each selected patch with depth, validate robot separation and stop on unexpected contact, insufficient travel or a changed target. The executor uses ordinary bounded MCP actions.
Read all simulator contact pairs before capping the reported finger contacts. A cluttered scene had 94 pairs and the first relevant pair was number 88.
Keep actuator travel, spring return, goal persistence and support in offline or simulator evaluators. Model-visible touch data contains only robot parts and measured points. A command or motor stall cannot certify success.

## D-120 - Calibrate contact lines and preserve brief tactile events

Fit a raised line from multiple same-frame depth windows before asking for a target. Keep semantic choice and push direction with the model. Align the closed fingers with the line using measured wrist orientation.
A partially occluded handle had a spurious background endpoint. Contact while sliding disappeared before most observations. The palm struck the cabinet when the fingers faced across the line.
Record optional robot-part names sampled within the last accepted action and check them in replay. Preserve endpoint contact for dwell, release and backoff. No object identity, new action or change to the required v1.5 handshake.

## D-121 - Measure clearance before a horizontal stroke

Use the same-frame overhead depth to measure the corridor behind the selected line and the space above its forward path. Shorten the entry if a neighboring object blocks descent. Lean the wrist away from a raised obstacle while keeping the fingers aligned.
A nearby bowl obstructed the fingers and the upper cabinet caught the arm even after a shorter approach. A single height test could only detect one obstruction.
Stop on missing depth or unexpected contact. The measurements describe visible surfaces only. The controller continues to use bounded end-effector actions.

## D-122 - Model-driven control and optional tools

Decision — Adopt [P4](architecture.md#core-principle-model-driven-control) as the target. The model owns task interpretation, tool selection, ordering, parameters and recovery.
Why — In Step 53 a mandatory candidate menu excluded a visible handle for both models.
Impact — Keep D-120 line fitting available as optional assistance in P4. Preserve D-121 clearance checks, bounded direct actions and independent evaluation. Retain adaptive as P0 for comparisons.

## D-123 - Local interaction and geometry

Decision - Offer optional model-parameterized local operations and RGB-D inspection in the agent policy. Keep reach and withdrawal under model control.
Why - A rejected grasp can require another measurement or a small adjustment before retrying.
Impact - Scope rejections to the selection. Preserve bounded servo actions, ordinary budgets and independent physical checks.

## D-124 - Local playground

Decision - Run a loopback console in WSL. Isolate previews and bounded driver episodes in their respective simulator interpreters.
Why - Reuse MCP, the live viewer and the existing policy without coupling simulator dependencies to the Windows client.
Impact - Match previews by seed and state. Each run resets the scene. Custom commands cannot inherit the benchmark success label.

## D-125 - Optional robot feasibility evidence

Decision - Give the agent read-only reach and straight-segment estimates for a model-selected arm and pose. The model owns decomposition, arm choice, staging and ordering.
Why - Rejection by a local skill establishes only that the proposed maneuver failed its constraints.
Impact - Use robot kinematics and public observations only. Preserve existing bounds. Never inject a handover routine, automatic arm switch or solution hint. Invalidate estimates when the observation generation changes.

## D-126 - Opt-in joint tracking for T701

Decision - The experimental limit_aware backend uses joint-limit-aware IK and bounded position actuator targets with inertia and damping compensation.
Why - A feasible endpoint did not guarantee tracking while transporting a load.
Impact - Preserve the default controller and prior replay behavior. No pose writes, gain changes or task logic. Keep scripted witnesses and pad scoring outside policy execution.

## D-127 - Preserve a playground scene across commands

Decision - A preview owns a private loopback bridge and one simulation thread. Each command connects through a fresh bounded MCP session. This supersedes D-124's per-command reset.
Why - Follow-up requests require the actual resulting state. EGL rendering must remain on the owner thread.
Impact - Preserve native horizon. Include the preceding request as unverified context for custom commands. Reset, stop, terminal state or loss of the worker ends continuity. Restored recordings are read-only.

## D-128 - Model-selected alternate visibility

Decision - Offer an optional fallback camera on a position request. Query it only when the robot masks the overhead corridor.
Why - An occluded overhead sample cannot establish a physical obstruction.
Impact - Preserve grip and action guards, reject stale measurements, recheck every step and charge the same depth budget. The model selects the view. A measured clear direct step takes priority over extra detour probes in this mode.

## D-129 - Synchronized pose requests and optional joint tracking

Decision - Let the model supply synchronized short pose goals. Keep bounded MCP deltas and opt in separately to T701 joint-limit-aware tracking.
Why - A feasible endpoint alone gives no evidence of a stable loaded trajectory.
Impact - Record the tracking mode in replay identity. The 4.5 rad/s cap applies to joint references only. Keep standard tracking as default and scripted witnesses outside policy input.

## D-130 - Separate model reports from verification

Decision - Keep the agent's finish text in an unverified event. Send a neutral stop reason through MCP and display the response separately from the outcome.
Why - A model can report completion after a partial action or ask a useful question without moving.
Impact - Clarifications remain visible. Only an independent check can establish physical success. Zero-motion negative controls are scored separately.

## D-131 - Bounded batches of measurements and poses

Decision - Permit one model request for up to six depth centers or two to three unchanged-grip pose segments. Keep per-read and per-action accounting.
Why - Repeated single-window queries and motion requests consume the decision budget even on feasible paths.
Impact - Reject malformed batches before execution. Invalidate stale measurements and interrupt on tracking errors. All semantic choices and waypoint values remain model inputs.

## D-132 - Include fixed structure and transient contact

Decision - Treat the T701 fixed mount, chest and torso as robot geometry. Accumulate contact parts across the native steps in each action.
Why - End-of-action fingertip sensing missed a brief wrist collision with the world-mounted torso.
Impact - Recheck prior pad witnesses. Reject self-contact during independent scoring. Return only robot-side part labels to the model. Preserve measured motion separately from goal completion.

## D-133 - Separate the current command from operating instructions

Decision - Put the active agent request in a user message after history pruning. Provide prior intent only for a custom follow-up.
Why - The old format embedded the command in system instructions and repeated it alongside the prior request.
Impact - The request is recorded separately. A correction can replace a target. Compare paraphrases and changed targets under matched initial observations, with interpretation scored separately from execution.

## D-134 - Separate spatial evidence from action authorization

Decision - Return measured spans, hand offsets, closure and contact with current depth. Identify uncertain clearance windows in camera-local pixels. Keep reviewed source and destination regions in the offline evaluator.
Why - The same correct selection can precede an occluded approach, failed grasp or failed release. A visible patch cannot establish complete object dimensions.
Impact - The model chooses measurements and recovery. No new tool, prescribed sequence or weaker motion guard. Score the initial pair against matching camera hashes separately from physical replay.

## D-135 - Guard a second model-selected view during reaching

Decision - Extend D-128 with an optional second alternate RGB camera. Check each proposed step against current IK, orientation, joint margin and observed clearance in this mode.
Why - Two single-camera tests covered different exposed routes. Choosing the best camera after seeing outcomes overstated reliability.
Impact - Respect the supplied order, stop on contact, missing or stale evidence, and preserve the original budgets. Report geometric tolerance and contact-free progress independently.

## D-136 - Separate observed hand settling from object persistence

Decision - Offer vertical withdrawal through the existing model-selected `operate` skill. Keep the standard bounded commands and report measured drift and contact history.
Why - An open hand can lose clearance after a moving final frame even when the object stays supported.
Impact - Require two quiet samples to report a settled hand. The model chooses the arm, rise, timing and allowance. Only independent replay can certify the requested placement.

## D-137 - Recognize established grasp contact during guarded motion

Decision - In the two-view reach mode, allow persistent opposing finger contacts only when their measured points already moved with a single hand. Compare both adjacent observations and the original request.
Why - The earlier guard stopped a transport step on the grasp itself. Finger names alone cannot distinguish a stable load from new contact.
Impact - Preserve depth, joint and IK checks. Stop on missing or changing evidence. The bounded sensor list cannot exclude every collision or certify identity.

</details>

</details>
