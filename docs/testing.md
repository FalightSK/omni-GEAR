# Testing Strategy

## Current verification checkpoint

[Step 19 report and GIFs](rollout-report.md) records 167 unit/mock tests and 43 LIBERO checks passing across targeted runs. The 18 scripted placements test execution under supplied selections. Only native model-driven runs count toward the four-task gate. Maintain the dated evidence bundle when adding new reports.

Run deterministic tiers in conda. Paid evaluations use the built-in driver through MCP and require the authorization described in [AGENTS.md](../AGENTS.md).

The cleanup checkpoint added two unit tests for asset resolution and local MCP server selection. The fast gate passed 169 tests at that checkpoint. Step 19A passed 180. The targeted WSL2 rerun covered three T701 baseline tests and the LIBERO interface. See [checkout verification](environment-setup.md#verify-a-checkout-in-wsl2).

## Test tiers

| Tier | Marker | Driver | Environment | Merge gate? |
|---|---|---|---|---|
| 1 — Unit | `unit` | none (pure Python) | none | ✅ |
| 2 — Contract E2E | `e2e_mock` | scripted fake-model client (in-repo) | mock env via `--env mock` | ✅ |
| 3 — Sim integration | `sim` | scripted client, fixed seed/init state | LIBERO and dual-arm T701 in separate WSL2 environments; skipped when absent | ✅ (when sim available) |
| 4 — LLM smoke | `smoke_llm` | built-in driver with a live model | real sim | ❌ on-demand |

Rules:

- Tier 4 is **never a merge gate** — LLM output is non-deterministic and costs money. The merge gate must be reproducible on any machine without the Orca platform.
- The **scripted replay client** is a first-class in-repo artifact, reused by Tiers 2 and 3.
- The MCP server needs a `--mock-env` launch path with selectable stdio/HTTP transport, so tests can start and stop it (a Phase 0 requirement).
- The output-directory contract — `result.json`, `episode.mp4`, `observations/`, `decisions.jsonl` — is stable and machine-readable: the watchdog, the monitor analyst, and the live viewer all consume it.

CI selection:

```bash
pytest -m unit                  # fast, runs everywhere
pytest -m "unit or e2e_mock"    # the Phase 0 gate
pytest -m sim                   # only with WSL2 sims installed
pytest -m smoke_llm             # on demand, never in CI
```

## Model-in-the-loop smoke run (Tier 4)

How an LLM smoke run is orchestrated once Phase 1 lands:

```mermaid
sequenceDiagram
    participant O as Operator browser
    participant P as Policy agent (Orca subagent / built-in driver)
    participant H as Harness MCP server (episode with --live)
    participant E as Environment (WSL2 sim)
    participant W as Watchdog (in-repo script)
    participant M as Monitor agent (Orca subagent / automation)

    O->>H: open localhost viewer (MJPEG + SSE)
    W->>H: watch timeout, budget exhaustion, hangs
    loop until finish or budget exhausted
        P->>H: observe / act (bounded deltas)
        H->>E: execute bounded action
        E-->>H: feedback + camera frames
        H-->>P: outcome + new observation
        H-->>O: live frame + decision event
        H->>H: append decisions.jsonl
    end
    Note over H,W: episode ends; result.json + episode.mp4 written
    W->>M: outputs ready
    M->>M: classify results, review episode.mp4, summarize anomalies
    M-->>O: report
```

Notes:

- The policy agent is prompted with the task instruction and an explicit **action budget**, on a cheap/fast model. Its session transcript doubles as a prompt-ergonomics artifact.
- From Phase 2, the **built-in driver** (any text+image provider) takes over repeatable Tier-4 runs; Orca subagents remain as independent, zero-prior-knowledge usability probes — an honest test of whether a fresh agent can figure out the tools.
- Smoke runs are launched with `--live`, so the episode is watchable in real time (video + decision timeline) and fully recorded for replay.

## Monitoring: script + agent analyst

- **Watchdog (in-repo, deterministic):** timeouts, budget exhaustion, hang detection, `result.json` presence. Plain code — an LLM never decides whether a test hung.
- **Monitor/analyst (Orca subagent or automation):** spawned after runs to classify result categories, review the episode video, summarize anomalies, and report back. Automations can schedule nightly smoke runs.

## Live viewer protocol (Phase 1 minimal)

| Piece | Choice | Why |
|---|---|---|
| Video | MJPEG over localhost HTTP | no codec dependencies, any browser, crosses the WSL2 boundary |
| Decisions | SSE event feed | one event per tool call, trivial to consume |
| UI | single bundled HTML page | no build tooling, no framework |
| Sync | by step index | video file stays clean — no burned-in overlay |

Reasoning text is captured at tool-call level for external MCP clients; full model reasoning appears in the timeline once the built-in driver (Phase 2) makes the API calls itself.

## The change-to-rollout discipline (way of work, 2026-12-08)

Learned the hard way in consistency rounds j/k (34 legs in two days, most spent debugging single changes): **rollout legs are the final gate, not the debugging instrument.** Every change climbs the tier ladder; a leg is never the first thing a change touches.

**The ladder for any mechanics/harness change:**

1. **Tier 0-1 (seconds):** ruff + the unit/e2e suite; a scripted-backend test for new tool logic (the `ScriptedBackend` pattern in `tests/unit/test_guided_close.py`) in the same commit.
2. **Tier 2.5 — the offline session probe (minutes, NO LLM):** exercise the change end-to-end through the REAL session + sim with a scripted client, deterministic seeds, n≥3-5 trials. The reference implementation is `scripts/wsl_probe_gcrate.sh` (the offline catch-rate test). This is THE debugging loop: it reproduces leg failures (approach tilt, phase ordering, camera-name bugs) in minutes without model tokens, and its 5-trial rate is a real measurement, not a coin flip.
3. **Tier 3+ rollout legs — the final gate only:** run on a **batch** of changes that passed 1-2.5, minimum **3-5 legs**, as a **rate measurement** — one pass of the parameterized reader (`scripts/read_kleg.py` pattern; never a new per-leg script), one rate number recorded in the roadmap.

**Hard rules:**

- **No hotfix legs.** A failed leg first goes to the offline probe: if it reproduces there, fix it there; if it does not, it is model variance — the response is more legs for the rate, never an immediate code change.
- **No rollout after a 1-2 line change.** One leg is a coin flip at the current success rate; accept/reject verdicts on single legs are noise. Batch validated changes, then roll out the batch.
- **Failures that reveal genuinely new mechanisms** (e.g. the settle-before-finish predicate miss, D-035-class) get an offline reproduction attempt first; only what cannot reproduce offline is debugged from leg artifacts — in batch, not per-leg.
- **Legs measure rates; probes find causes.** Per-leg forensics is allowed only when a leg surfaces a mechanism with no offline reproduction.

Rationale: an LLM rollout leg costs the episode's own tokens plus per-leg analysis tokens and 10-30 wall-clock minutes; the offline probe costs minutes and no model tokens. The k-round demonstrated the ratio: two of its three successes came after the offline loop was adopted.


## Offline trajectory regression

Run `pai replay <run-directory> [more-directories ...] --report <new-report.json>` inside the matching simulator conda environment. Replay opens a fresh local simulator per run. It uses the original seed, initial state, observation profile and budgets, then submits the recorded accepted actions through the current Session. No policy is queried. Keep recordings out of model prompts and training inputs. The CLI never writes into the recording unless explicitly given a new report path there.

- A match requires the same number of accepted actions, native step indices, action outcomes, recorded contact checkpoints, final success flag and arm measurements within 1 mm, 0.1 degrees and 0.001 gripper ratio. Exit code 1 reports any discrepancy or invalid input. A replayed failure can match. The original client termination reason is not a physics predicate.
- Compare initial camera PNG hashes separately from decoded mean absolute pixel differences in 8-bit channel units. Missing archived images have no pixel measurement. Camera diagnostics and configuration hashes do not determine the motion verdict.
- Use `--legacy-measured-gripper` only to test recordings made before omitted gripper fields retained the previous command. It fills an omitted field with the current replay measurement. It never reads target poses from historical feedback. Run the unchanged controller first.
- New local CLI runs record the parsed environment and task configuration hash, depth-image setting in the hash, Python version and installed package versions in `runtime.json`. Model runs record model ID, system prompt hash, image window and completion limit in `driver_metrics.json`. Remote clients do not claim knowledge of server packages. Historical missing values remain unknown.

## Offline transfer checks

Run `python -m pytest tests/sim/test_transfer.py -q` in the WSL2 LIBERO conda environment with the same rendering settings as the simulator suite. The test replaces the chat call and runs the real driver, MCP server and physics backend. It requires no model credentials. The four tasks use initial states 3 through 5. Keep these fixtures separate from tuning data.

The scripted client reads a stationary reference twice, moves the arm in free space and rechecks the same patch. Each case should use two depth queries and one accepted action. The duplicate read should reuse the first measurement, and the post-motion read should be fresh. The driver should withhold a positive motion claim and provide a recovery suggestion. Native task success would invalidate this negative control. Reported token usage is synthetic.

Run `python -m pytest tests/unit/test_grounding.py tests/unit/test_effects.py tests/unit/test_recovery.py -q` in the pai environment for complementary checks of conflicting views, label changes, missing measurements, occlusion, motion evidence, independent arm commands and recovery limits. Neither these checks nor recorded-action replay measures autonomous success on unseen tasks.

## Lift evidence regression

In the LIBERO environment run `python -m pytest tests/sim/test_libero_via_mcp.py -k lift_allows -q`. The fixture reproduces the Step 18 approach, runs the assisted grasp helper and requests one lateral step. The test checks for `lift_supported`, measured lateral travel above 1 cm and no extra depth requests. The initial birdview read is the only depth query. This is a development regression and does not score policy success or placement.

The wrist check uses RGB from `<arm>_eye_in_hand`. It expects a view of the grasp near the center and background above it. When this framing is unavailable or the object lacks texture, use the existing labeled depth checks. Repeated patterns and moving backgrounds may give misleading evidence. A lift alone cannot establish which object was grasped.

## Consecutive native success

Use `pai bench --require-streak --legs 3 --tasks ...` with approved budgets and a fresh output root. The driver advances the initial state per task. A missing, unsuccessful or mismatched native result stops the campaign with a nonzero exit code. Inspect `streak_passed`, `legs_detail` and per-leg metrics. A successful contact can terminate LIBERO before release. Exclude replays, scripted runs and earlier revisions from the streak.

The eighteen development cases in `tests/sim/test_libero_via_mcp.py -k indexed_transfer` use scripted visual choices. They measure execution from specified selections with the real MCP server. These fixtures never supply training examples or target locations to a live model. The assisted selection prompt uses only the instruction, current images and current tool feedback. Attempt 09 exposed `libero_object/4`, now a regression fixture. Attempt 10 exposed `libero_object/2`, also a regression fixture. Attempt 11 exposed `libero_object/3`. All three exposed tasks are now development fixtures. Choose an unused task for future live verification.

## Conditional SOL verification

Offline review uses `pai summarize RUN_DIR --review docs/evidence/selection-review.json`. Reviewed identities are for scoring only. Inspect the first transfer request, native outcome, release count and usage before and after selection. Request reserves are estimates and must stay separate from reported usage.

After G1, G2 and explicit campaign approval, use a fresh output directory and a preregistered unused task as HOLDOUT. In the LIBERO environment run

```bash
PAI_LLM_EPISODE_TOKENS=75000 PAI_LLM_IMAGE_WINDOW=1 pai bench --env libero --tasks HOLDOUT,libero_spatial/0,libero_object/1,libero_90/27 --require-streak --verify-sol --legs 3 --model gpt-6-luna --policy assisted --seed 0 --init-state-index 0 --max-model-actions 40 --max-wall-seconds 180 --depth-images --out-root NEW_DIRECTORY
```

Luna stops at the first failure. Check `bench_summary.json` for its streak and `sol_check` for a single separate diagnostic on the failed state or the first holdout state after 12 passes. SOL uses Responses with low reasoning and 150,000 tokens. Inspect `sol/bench_summary.json` independently. Never rerun the command to recover an interrupted comparison without checking spend and authorization.

### Episode ceiling

For a four-task gate, `--max-episodes N` limits the cumulative number of paid episodes in this output directory, including the one reserved for SOL. Set a value from 2 to 13 together with `--verify-sol`. Luna stops at the first failure. Any missing usage, identity mismatch or provider error stops verification before another model call. An incomplete sequence of successful states pauses at N − 1 with exit code 3 and a `budget_pause` entry in the summary. It cannot qualify as a streak.

After increased authorization, rerun the same command from the same directory with `--resume-capped` and the larger **cumulative** ceiling. The gate checks the configuration, source files, runtime, ordered results and model usage receipts before continuing at the next state. A failed attempt, altered history or different policy is ineligible. Review token headroom independently before launching or resuming.

### Step 19A preregistration

Use `libero_object/5` first. The frozen launch below fixes the WSL rendering environment and task order. The Git revision fixes prompt assembly. The driver records each rendered system prompt digest and bench configuration with the result. Luna uses Chat Completions with reasoning disabled. Do not reuse this directory.

```bash
export MUJOCO_GL=egl LIBERO_CONFIG_PATH=~/.libero MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA GALLIUM_DRIVER=d3d12 PAI_LLM_EPISODE_TOKENS=75000 PAI_LLM_IMAGE_WINDOW=1; ~/miniconda3/envs/libero/bin/python -m cli.main bench --env libero --tasks libero_object/5,libero_spatial/0,libero_object/1,libero_90/27 --require-streak --verify-sol --legs 3 --model gpt-6-luna --policy assisted --seed 0 --init-state-index 0 --max-model-actions 40 --max-wall-seconds 180 --depth-images --out-root outputs/gate19a_01
```

## Step 19B offline transfer checks

Run `bash scripts/wsl_sim_depth_test.sh -k indexed_transfer` in WSL. Scripted letters come from test-only image locations. The fixture requests a wrist label view on the thin-package task. It checks the first two request reserves for both models, the selected source, the actual approach on short cylinders and the native result.

Both suggestions on the exposed tomato sauce state must retain the source and choose a top grasp. A separate test clips the basket depth patch to 5 by 5 pixels. One centered expansion may confirm the rim. An unrelated rim, conflicting measurement or unresolved depth must never authorize a pickup. Unit tests cover negative cases.

For live evidence, `pai summarize RUN_DIR` includes the suggested and selected approaches, their scores and geometry in the selection audit when available. The width estimate covers visible foreground and jaw travel is a joint displacement estimate. Neither proves collision-free clearance. Other backends may omit those measurements.

## Step 19C observation-only inspection

Run `bash scripts/wsl_sim_depth_test.sh -k indexed_transfer_reconsider`. This regression scripts the unmeasured proposal from the [Step 19B failure](verification-19a.md#step-19b-live-check), then independently supplies a different candidate. Both choices live only in the test. Neither the correct identity nor the benchmark predicate is provided to the selector.

The first proposal must consume depth queries without moving the hand. The comparison includes all current overhead letters, with front crops only for depth-consistent projections. Blank crops mean missing evidence. The driver keeps four depth queries in reserve and permits one inspection. The test checks both model request reserves and native success after the scripted second choice. It cannot establish autonomous recognition.

`pai summarize` associates each selection with the observations available at that time. An inspection can change the next attempt's evidence without retroactively changing the first. Image correspondence is scoped to the current observation. The test makes no claim about persistent semantic identity across motion.

## Replay before any motion

For a completed episode with depth measurements and zero accepted commands, `pai replay RUN_DIR` checks the initial cameras and repeats every successful uncached depth query through the session. It compares the center and closest points within 1 mm, checks query order and requires an intact transcript. The report marks the scope as `observation_and_depth`. Empty, incomplete or inconsistent records cannot pass. A matching replay reproduces the physical evidence and native outcome. It makes no inference requests and cannot show what another model would select.

## Step 19D lift confirmation

Run `bash scripts/wsl_sim_depth_test.sh -k 'indexed_transfer and libero_spatial'`. The exposed `libero_spatial/1` task adds three states with little visible background parallax to the original three bowl controls. The scripted fixture selects the source and plate. The simulator scores native placement.

When the textured surface rises only partway with the jaws, the driver may measure it again after another vertical segment. The next measurement must independently support the lift before transport. See `wrist_depth_lift` in the transcript. Unit tests reject static and incoherent surfaces, robot pixels, stale samples, camera mismatches, aperture changes and partial motion alone. Keep the original RGB-only regression and the stationary patch controls.

## Step 19D request checks

The single-arm assisted selection prompt uses the front view for preparation. For object selection it receives the front view, an overhead scene with labeled regions and matching crops, and any current wrist detail or front crops. A second look can supply a comparison sheet. Direct control and reference episodes retain their usual observation path.

The indexed transfer tests exercise the image window, verify the presence of decision-specific images and check reserves with completion headroom for Luna and SOL. Look in `selection.requests` for the actual system prompt hash, tool names, view roles, estimated prompt reserve and reported usage for each response. The top-level prompt hash identifies the base instructions. Match each request with its transcript turn to inspect tool arguments.

Run `bash scripts/wsl_sim_depth_test.sh -k 'upright_top_suggestion or stationary_patch'` to cover two failure paths. In the first, an inaccurate approach suggestion leaves the wrist in the way. The empty arm may move aside once, within the remaining action and depth budgets. The new view requires another model decision before grasping. In the other 12 cases, a four-action limit cannot fit a transfer. The driver must preserve the direct tools and depth probes. None of these stationary controls can support a successful manipulation.

### LIBERO orientation calibration

Run `bash scripts/wsl_sim_depth_test.sh -k world_rotation_matches_wrist_camera` in WSL2. Each case begins at reset. It requests a positive 0.12 radian world rotation about one axis. The declared tool pose and the independently measured wrist camera pose must each follow that rotation within 0.03 radians. The fixed camera mounting offset cancels when comparing world rotations.

| Requested axis | Original tool error (rad) | Original camera error (rad) | After D-072 |
|---|---:|---:|---|
| X | 0.21032 | 0.36835 | Both below 0.03 |
| Y | 0.00072 | 0.24031 | Both below 0.03 |
| Z | 0.20151 | 0.36163 | Both below 0.03 |

The old Y feedback could appear accurate while the camera rotated in the opposite direction. Use separate checks for measurement agreement, grasp evidence and native task success. Replay comparisons across this adapter change can diverge even when the same deltas are submitted.

### Step 19D preregistration

The [protocol](evidence/19d/protocol.json) fixes the two model settings and task order. Its SHA-256 is `6e07075ce7204be84f2443e487e0c464b2e840395539c111ad9340671115e883`. Commit `b425a25` reserved the holdout before scene inspection. The three samples use a tabletop, a grocery floor and a kitchen. The holdout tests a new instruction in a familiar suite.

This is the paid launch command in WSL2. A replay or a developer test cannot extend a live streak. Keep the conditional SOL result separate. Use a fresh output root and obtain approval for another campaign before repeating it.

```bash
export PYTHONPATH=src MUJOCO_GL=egl LIBERO_CONFIG_PATH=~/.libero MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA GALLIUM_DRIVER=d3d12 PAI_LLM_EPISODE_TOKENS=75000 PAI_LLM_IMAGE_WINDOW=1 PAI_LLM_MAX_TOKENS=4096
~/miniconda3/envs/libero/bin/python -m cli.main bench \
  --env libero --tasks libero_spatial/2,libero_spatial/0,libero_object/1,libero_90/27 \
  --require-streak --verify-sol --legs 3 --model gpt-6-luna --policy assisted --seed 0 --init-state-index 0 \
  --max-model-actions 40 --max-wall-seconds 180 --depth-images --out-root outputs/gate19d_01
```

### Step 19E preregistration

Commit `d41e21f` reserved `libero_spatial/3` before viewing its instruction or scene. The [frozen protocol](evidence/19e/protocol.json) has SHA-256 `96a4a852c353fcfa45d358962e6b3b794abd9d2bd6412cfefba03e60956834b4` with LF line endings. This is a new task from a familiar suite. Run it first. All four tasks use seed 0 and initial states 0, 1 and 2. Only one revision can qualify.

The [source fingerprints](evidence/19e/fingerprints.json) include the base prompt template and selection logic before task exposure. The instruction changes the final prompt. Compare the per-request hashes in the recorded selection data when auditing a run.

The scripted regressions for `libero_spatial/2` use the formerly ambiguous central bowl, a plate, and either the neighboring bowl or the package as the visual alternative. The two obstructed layouts require fresh selections after the camera moves. A clipped rim must still surround the original aim. A clipped support needs a level inner patch above the background. A low route requires fresh depth over the whole projected footprint. Sensor checks have no access to the target's simulator identity.

The paid command below requires authorization and passing local gates. It permits one SOL diagnostic after the first Luna failure or after all twelve native successes. Use a new output root for any newly authorized campaign.

```bash
export PYTHONPATH=src MUJOCO_GL=egl LIBERO_CONFIG_PATH=~/.libero MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA GALLIUM_DRIVER=d3d12 PAI_LLM_EPISODE_TOKENS=75000 PAI_LLM_IMAGE_WINDOW=1 PAI_LLM_MAX_TOKENS=4096
~/miniconda3/envs/libero/bin/python -m cli.main bench --env libero \
  --tasks libero_spatial/3,libero_spatial/0,libero_object/1,libero_90/27 \
  --require-streak --verify-sol --legs 3 --model gpt-6-luna --policy assisted --seed 0 --init-state-index 0 \
  --max-model-actions 40 --max-wall-seconds 180 --depth-images --out-root outputs/gate19e_01
```

### Step 19F preregistration

Commit `58daf36` reserved the index `libero_spatial/4` before viewing its instruction, scene or results. The [protocol](evidence/19f/protocol.json) has SHA-256 `933773be7c88a4c10f78f9765b206bccae125537d24a6ebc3c8f0dbdb59ace4f` with LF endings. Check the [source and prompt hashes](evidence/19f/fingerprints.json) before running. The holdout is a new task in a familiar suite. Run it first, stop at the first Luna failure, then use SOL once on the failed state or on the first holdout state after a clean 12/12.

Use the environment exports above with a fresh output directory. Paid runs require approval.

```bash
~/miniconda3/envs/libero/bin/python -m cli.main bench --env libero \
  --tasks libero_spatial/4,libero_spatial/0,libero_object/1,libero_90/27 \
  --require-streak --verify-sol --legs 3 --model gpt-6-luna --policy assisted --seed 0 --init-state-index 0 \
  --max-model-actions 40 --max-wall-seconds 180 --depth-images --out-root outputs/gate19f_01
```

On the exposed cookie-box task a scripted alternative transfers the upper bowl. Require a visible support cue, two agreeing depth measurements, a release and an unsatisfied native goal. The three alternate instructions exercise motion without contributing to the benchmark. One preliminary assertion assumed the hand was always below the highest surface. A reading of +0.7 mm in state 1 showed why the test must check the actual signed difference.

### Step 19G preregistration

Commit `dc706aa` reserved `libero_object/6` before inspecting its instruction or scene. The [protocol](evidence/19g/protocol.json) has SHA-256 `24eae235bd2e31e09fbc344f65096cbefa032f0123fb3e87a3d5ce7650e96dff` with LF endings. Compare the [fingerprints](evidence/19g/fingerprints.json) before launch. This measures a new task within a familiar suite. It does not test a new robot or a new environment family.

The gate uses the same WSL2 exports and episode limits as Step 19F. It requires explicit authorization and passing offline tests. The first failure ends the Luna streak. SOL runs once on the failed state or on holdout state 0 after a clean 12/12.

```bash
~/miniconda3/envs/libero/bin/python -m cli.main bench --env libero \
  --tasks libero_object/6,libero_spatial/0,libero_object/1,libero_90/27 \
  --require-streak --verify-sol --legs 3 --model gpt-6-luna --policy assisted --seed 0 --init-state-index 0 \
  --max-model-actions 40 --max-wall-seconds 180 --depth-images --out-root outputs/gate19g_01
```

The [drawer regressions](verification-19f.md#offline-drawer-checks) script both source and destination in the exposed scene. Require distinct visual alternatives, two current measurements of the same inner wall, a feasible opening and native success. Negative fixtures include a wall alone, an incomplete arc, an obstruction inside the rim, conflicting fits and insufficient space for either finger. The stationary-patch tests still apply.

The [offline sample ledger](evidence/19g/scripted-samples.json) records the last gripper command and measured closure ratio. These are tests with scripted choices and no model calls. They are separate from acceptance. An open command does not by itself establish a stable placement.

| Sample | Native success | Actions in states 0, 1, 2 | Depth queries | Terminal gripper |
|---|---:|---|---|---|
| Bowl to plate | 3/3 | 21, 21, 23 | 11, 11, 11 | Opened in all three |
| Cream cheese to basket | 3/3 | 35, 35, 35 | 20, 20, 20 | Opened in all three |
| Wine to rack | 3/3 | 37, 36, 37 | 9, 9, 10 | Still gripping in all three |

### Step 19H preregistration

Commit `139c960` reserved `libero_spatial/5` by index before accessing its instruction or scene. The [protocol](evidence/19h/protocol.json) has SHA-256 `3aa9451ca7dc1e3f15a1fe9b78be7c64227ed5f1ad28e63c9f11f6009c789d4f` with LF endings. Verify the [source and prompt digests](evidence/19h/fingerprints.json) and the spending allowance before launch. Use the WSL2 exports above. Stop at the first Luna failure. Run SOL once on that state, or on the first holdout state if Luna passes all twelve.

```bash
~/miniconda3/envs/libero/bin/python -m cli.main bench --env libero \
  --tasks libero_spatial/5,libero_spatial/0,libero_object/1,libero_90/27 \
  --require-streak --verify-sol --legs 3 --model gpt-6-luna --policy assisted --seed 0 --init-state-index 0 \
  --max-model-actions 40 --max-wall-seconds 180 --depth-images --out-root outputs/gate19h_01
```

The exposed [package regressions](verification-19g.md#offline-package-checks) use the same observation and depth path as the policy. They require a fresh wrist crop, a measured destination and native success on three scripted transfers. A separate wrong-package test must stop before closing and without a request for another transfer. The rim check rejects displaced neighbors, different elevations and unverified surfaces.

The [nine repeated sample checks](evidence/19h/scripted-samples.json) matched all recorded fields from [Step 19G](evidence/19g/scripted-samples.json), including depth queries, commanded and measured grip, and terminal world height. These runs supply the image choices. They test controller repeatability only.

### Step 19I preregistration

Commit `338c36a` reserved `libero_object/7` by index before opening the scene. The [protocol](evidence/19i/protocol.json) has SHA-256 `f762141ede52e79fd1e73aa01d45131fe54dd882708806bf119628962615a73d` with LF endings. Check the [source and prompt digests](evidence/19i/fingerprints.json) in the LIBERO environment. The 11 authorized slots at registration allow at most 10 Luna episodes and one conditional SOL check, with at most 900,000 tokens reserved. A longer successful streak requires a higher [episode ceiling](#episode-ceiling).

```bash
export PYTHONPATH=src MUJOCO_GL=egl LIBERO_CONFIG_PATH=~/.libero
export MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA GALLIUM_DRIVER=d3d12
export PAI_LLM_EPISODE_TOKENS=75000 PAI_LLM_IMAGE_WINDOW=1 PAI_LLM_MAX_TOKENS=4096
~/miniconda3/envs/libero/bin/python -m cli.main bench --env libero \
  --tasks libero_object/7,libero_spatial/0,libero_object/1,libero_90/27 \
  --require-streak --verify-sol --max-episodes 11 --legs 3 --model gpt-6-luna --policy assisted \
  --seed 0 --init-state-index 0 --max-model-actions 40 --max-wall-seconds 180 \
  --depth-images --out-root outputs/gate19i_01
```

### Checking the published results

Run `python -m pytest tests/unit/test_rollout_evidence.py -q` in the `pai` conda environment. It reads only versioned evidence and checks that each benchmark leg appears once in the [paid ledger](evidence/paid-episodes.csv). Include the standalone SOL report once. The embedded diagnostic is a copy. Check native success, release commands, token totals, timing, ordered sensor rows and reviewed image pairs separately. A budget pause must keep the gate incomplete.

With the ignored local recordings present, `pai summarize outputs/gate19i_01/libero_object_7_leg_01 --review docs/evidence/19i/selection-review.json` applies the offline review to a recorded episode. The review file remains outside the driver. Reproduce the physics with `pai replay` in the LIBERO conda environment. Keep the original output root for a budget pause and write replay reports to fresh filenames.

## Operating surface calibration

`test_libero_multitask_zero_shot_readiness` checks the tabletop, floor and kitchen configurations. Compare the world Z of the pinch center minus `ee_z_above_floor_m` to an independent depth reading on a bare patch before and after motion. Tolerance is 2 mm. The initial floor test failed at a world Z of 0.270843 m. Feedback reported 0.3058 m of height but depth measured the surface at −0.000001 m. The fixed floor plane replaces the object placement offset. All three scenes then passed.

The assisted transfer tests verify the height in the actual preparation, selection and refreshed prompts, with the same token cap. T701-HT tests read both arms from the model-facing observation and compare heights with the calibrated tabletop. Missing readings are omitted and current zero or negative values are preserved.

## Two-arm sensor baseline

Run this from the repository root in WSL2 with the installed T701-HT assets.

```bash
export MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA GALLIUM_DRIVER=d3d12 MUJOCO_GL=egl
PYTHONPATH="$PWD/src" "$HOME/miniconda3/envs/mujoco_t701/bin/python" -m pytest tests/sim/test_t701_pick_place.py -q
```

The original motion test uses simulator coordinates. The assisted tests instead script only current image letters through the model interface. The driver uses MCP depth and gripper feedback, separated trajectories, and a wrist appearance check at lift. State indices 0, 1 and 2 produce distinct deterministic position jitter at seed zero. Confirm both arms lift and release and read the independent native result. A scripted test does not establish autonomous semantic selection.

In the [three recorded checks](evidence/19i/scripted-t701.json), both arms opened on the final action, at 32, 29 and 31 actions respectively. Each episode used four depth queries. A second run on the frozen controller reproduced all commands and measured arm states. [Offline physics replay](evidence/19i/tray-replay.json) then matched all 92 actions and all three contact checks without measured pose or gripper drift. The maximum mean absolute pixel difference among the initial images was below 0.009. The clip shows state 0 of the existing shared-tray simulation.

![Both arms grasp one cube each and release them over the green tray](evidence/19i/t701-tray.gif)

The helper supports separated top-down grasps of compact, visibly colored objects on a low surface with a calibrated floor height. It cannot clear arbitrary clutter, reason about unseen hazards or certify real-world safety.
