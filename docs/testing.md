# Testing Strategy

## Current verification checkpoint

The [latest targeted check](verification-31.md#measured-outlines-on-83345e8) on `83345e8` covered 12 scripted LIBERO and 27 scripted T701-HT cases. All 39 passed. Live Luna decisions passed 7/10 on T701-HT. The scripted cases supply choices from a test fixture and cannot qualify the model's decision quality.

The [adaptive evaluation](verification-31.md) tests five primary tasks, three recovery episodes and two transfer cases. The [matched comparison](#matched-comparisons) uses the same 24 task and state combinations for each of three driver policies. Only live model decisions with native simulator results count toward a streak. [Step 19I](verification-19i.md) and [Step 20](verification-20.md) cover earlier assisted runs in LIBERO and T701-HT. See the [campaign report](rollout-report.md) for all attempts.

The [31N state table](evidence/31n/results.md) reports 19/24 adaptive, 13/24 assisted and 0/24 minimal. Run `pytest tests/unit/test_adaptive_evidence.py -q` for receipt consistency. In the T701 simulator, `pytest tests/sim/test_adaptive_control.py -k "signal_select or one_pair" -q` tests scripted selection with the idle hand, contact and settling checks. The [first-frame audit](evidence/31n/initial-views.json) covers the 12 recordings without a completed action or depth query. They have no strict trajectory result.

Use conda for every tier. See [checkout verification](environment-setup.md#verify-a-checkout-in-wsl2) for the two simulator environments. A clean checkout can run the offline checks without API credentials, local transcripts or previous recordings.

## Capability coverage

Each primary task needs a distinct decision or physical skill and a way to detect its failure. Count a change in color, object dimensions, initial pose, seed or model as another trial of that skill. Keep the historical scores and report each simulator separately.

| Primary task | Ability under test | Decisive check |
|---|---|---|
| LIBERO Bowl Pickup | Resolve a spatial reference among similar objects | Select the bowl between the ramekin and the plate, then place it on the specified plate. Review the selected object separately from the native result. |
| LIBERO Cream Cheese to Basket | Clear a container rim and release inside it | Carry the low package over the rim. Record whether the hand actually opened inside the basket. |
| LIBERO Wine to Rack | Control a tall object at a narrow support | Bring the bottle to the rack. Track grip at termination. Step 19I establishes native contact only, leaving stable release unverified. |
| T701-HT Color Sorting | Coordinate two hands simultaneously along separate paths | Both objects must be supported on matching pads after both hands open. Side also predicts the correct pad, so this cannot isolate color recognition. |
| T701-HT Box on Box | Follow an ordered instruction and use a moved object as a support | Establish the requested base on the changing target before touching the top. Reobserve the base and leave a released, stable stack. |

The [Signal Select challenge](evidence/31/signal-reservation.json) tests a protected object and a conditional rule. A round light identifies the color that must stay untouched. Move only the other cube to its matching square. Two trials change only the light. The third swaps the color layout. Document this authored task separately from independent benchmark transfer.

The [opposite-rule control](../configs/tasks/regression/matching_signal.yaml) keeps the same geometry, layout indices, palette, cue and acceptance thresholds. The instruction requires moving the matching color. Require opposite first closures, an idle protected hand, no protected contact, at most 5 mm of protected displacement, and at least 30 settled simulation steps. A correct action on one version cannot pass the other. Count the two instructions as a single conditional selection capability. The original 31N recordings remain exposed.

The shared-tray task checks basic motion and the simulator interface. Unequal parcels stress grip and visual verification within sorting. Milk tests transfer to another item in the cream-cheese scene family. Keep these as regression or transfer checks and exclude them from the count of distinct abilities. The historical four-task LIBERO gate still includes milk.

For Box on Box, contrast the same scene with reversed instructions, then change only the target and check that the placement follows it. Treat the eight combinations as one task. The scripted simulator tier supplies correct label choices. It measures manipulation and scoring. Only live model trials measure recognition and instruction following.

## Test tiers

| Tier | Marker | What runs | Environment |
|---|---|---|---|
| Unit | `unit` | Contracts, control, accounting and evidence checks | Windows `pai` |
| Mock integration | `e2e_mock` | Scripted client and real MCP transport | Windows `pai` |
| Simulator | `sim` | Fixed initial states and scripted or recorded choices | WSL2 `libero` or `mujoco_t701` |
| Model smoke | `smoke_llm` | Live model and simulator, on demand | Matching simulator environment |

## Verification order

Follow the [repository rules](../AGENTS.md) for each change. The test markers identify what a test uses. The gates below determine when it runs.

1. **G1** runs Ruff and the unit and mock tests. Include a regression test with a behavior change.
2. **G2** runs the relevant offline simulator checks, including reproduction of observed failures. Use [recorded choices](#replaying-recorded-choices) to test the driver's decisions and [action replay](#offline-trajectory-regression) to test the physics. A replay can reproduce a failed episode exactly.
3. **G3** allows one bounded online smoke per major milestone after the offline checks pass. Keep model actions, time, tokens and image history bounded.
4. **G4** requires explicit approval for a multi-episode evaluation. Use `pai bench` with the registered settings for [LIBERO](#step-19i-preregistration) or [sorting](#step-20-sorting-protocol). Preserve `bench_summary.json` and update the [progress tracker](plan.md#progress-tracker). A failure ends the streak. Reproduce it offline before changing the policy.

Run the fast gate from the repository root in the `pai` conda environment.

```powershell
python -m ruff check src tests
python -m pytest -m "unit or e2e_mock" -q
```

Run the LIBERO suite in WSL2 with `bash scripts/wsl_sim_depth_test.sh`. The [two-arm checks](#two-arm-sensor-baseline) use their own interpreter.

## Online observation and reporting

The assisted driver sends camera observations and measured arm state to the model. It checks the proposed transfer against current depth and issues bounded MCP actions. The independent simulator evaluator decides success. A gripped object can satisfy the native predicate before release. Report the final grip, release count and any unverified placement separately.

Use `--live` for the optional localhost MJPEG viewer and SSE events. The default port is 8780. Episode folders contain `result.json`, `decisions.jsonl`, `handshake.json`, camera observations and a recording when enabled. Model runs add `transcript.json` and `driver_metrics.json`. Use `pai summarize` for review and keep post-run labels outside policy inputs.

## Replaying recorded choices

The [recorded replies](evidence/19i/recorded-choices.json) contain the preparation and transfer arguments from each successful Luna episode in Step 19I. The [simulator test](../tests/sim/test_recorded_choices.py) substitutes those two replies at the model interface. The driver receives fresh RGB-D frames and arm feedback. It must finish using at most 40 actions, with no rejected commands, the recorded height references within 0.2 mm and at least the original number of releases. Usage values come from the original receipts to exercise budget accounting. The test makes no API calls.

Run this command from the repository root in WSL2. Use a checkout that includes the tests and the unchanged source and configuration from `40086a8`.

```bash
export MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA GALLIUM_DRIVER=d3d12
PAI_EXACT_REPLAY=1 bash scripts/wsl_sim_depth_test.sh -k recorded_choices
```

Exact mode also compares per-turn system prompt hashes, available tools, camera roles, action counts by phase and the ordered command digest. The digest uses SHA-256 over the accepted action dictionaries in event order, encoded as a compact JSON array with sorted keys. The default mode permits different motion paths. Both modes reuse the original object choices, so neither tests fresh visual recognition.

## Offline trajectory regression

Run `pai replay <run-directory> [more-directories ...] --report <new-report.json>` inside the matching simulator conda environment. Replay opens a fresh local simulator per run. It uses the original seed, initial state, observation profile and budgets, then submits the recorded accepted actions through the current Session. No policy is queried. Keep recordings out of model prompts and training inputs. The CLI never writes into the recording unless explicitly given a new report path there.

- A match requires the same number of accepted actions, native step indices, action outcomes, recorded contact checkpoints, final success flag and arm measurements within 1 mm, 0.1 degrees and 0.001 gripper ratio. Exit code 1 reports any discrepancy or invalid input. A replayed failure can match. The original client termination reason is not a physics predicate.
- Compare initial camera PNG hashes separately from decoded mean absolute pixel differences in 8-bit channel units. Missing archived images have no pixel measurement. Camera diagnostics and configuration hashes do not determine the motion verdict.
- Read the [logged camera path](control-contract.md#output-directory-contract-v1) for each render. Legacy same-step replacements are reported as `superseded: true` and `saved: false` only with a matching later digest and byte count. The first and last hashes are retained. A different step, intervening arm motion or unverified data fails the check.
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

The first run paused after ten Luna successes. With approval to finish LIBERO, the same command used `--resume-capped --max-episodes 13` in place of `--max-episodes 11`. The [receipt](evidence/19i/resume.json) covers the ten preserved legs and their ordered digest. The directory is now complete. For a new evaluation reserve an unused task and a new output root.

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

## Step 20 sorting protocol

The [new task](../configs/tasks/t701_sort_pads.yaml) uses two 40 mm cubes and two separate 90 mm square pads. Cube positions vary by up to 10 mm along each horizontal axis. State 1 exchanges the colors of the two cube-and-pad pairs. Each destination remains on the same side as its cube. This tests simultaneous, separated transfers. Crossed trajectories remain out of scope.

Run the [T701-HT tests](#two-arm-sensor-baseline) first. The offline stand-in assigns wrist and overhead letters from the visible colors. The live model receives camera observations, the instruction and arm feedback including each pinch center's height above the work surface. The driver samples depth at the selected regions. Neither receives ground-truth poses, contact identities or an answer key. The backend records final poses in `result.json` for review after the episode.

The independent evaluator requires both cubes to have risen at least 25 mm above their starting height. For 60 consecutive milliseconds, both gripper ratios must be at most 0.15, both cubes must be free of finger-pad contact and each rotated footprint must fit entirely on the matching pad in physical contact. Linear and angular speeds must stay at or below 0.03 m/s and 1 rad/s. The driver can spend up to four actions holding still after release within the original budget.

The paid protocol uses a fresh root and stops on the first failed state. The completed batch used three Luna episodes and 60,351 of 225,000 available tokens. Each episode had a one-observation image window, a 4,096-token reply limit, 40 actions and 180 seconds. A repeat requires separate authorization. The following command records the completed configuration.

```bash
export PYTHONPATH=src MUJOCO_GL=egl MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA GALLIUM_DRIVER=d3d12
export PAI_LLM_EPISODE_TOKENS=75000 PAI_LLM_IMAGE_WINDOW=1 PAI_LLM_MAX_TOKENS=4096
"$HOME/miniconda3/envs/mujoco_t701/bin/python" -m cli.main bench \
  --env t701 --task t701_sort_pads --require-streak --legs 3 \
  --model gpt-6-luna --policy assisted --seed 0 --init-state-index 0 \
  --max-model-actions 40 --max-wall-seconds 180 --out-root outputs/gate20_01
```

### Offline sorting replay

The [sorting calls](evidence/20/recorded-choices.json) and [first stacking calls](evidence/23/recorded-choices.json) include extra images, oversized depth patches and the final paired choices, where made. These historical tests bypass the newer first-request shortcut and substitute the saved model replies. They use the original full prompt, sensor readings from a fresh simulation, the real driver and native evaluator. Exact mode compares the system prompt, tool names, camera roles, action phases and a SHA-256 digest of the ordered commands. The failed stacking case must reproduce the budget stop before motion. Count it as a failed live episode even when replay passes.

```bash
export PYTHONPATH=src MUJOCO_GL=egl MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA GALLIUM_DRIVER=d3d12
PAI_EXACT_REPLAY=1 "$HOME/miniconda3/envs/mujoco_t701/bin/python" -m pytest \
  tests/sim/test_t701_pick_place.py -k replay_t701_model_choices -q
```

This command needs the simulator and robot assets only. With the original local run directory, `pai replay outputs/gate20_01/leg_0{1,2,3}` in Bash checks the recorded commands directly. The [physics report](evidence/20/replay.json) distinguishes missing original frames from action and contact agreement.

## Step 23 Box on Box protocol

[Box on Box](../configs/tasks/t701_box_on_box.yaml) uses two free 40 mm cubes and a green 90 mm square. The two possible target centers are 60 mm apart. Their acceptable base-center regions are disjoint. A single fixed placement cannot satisfy both. Each seed jitters the initial centers by up to 6 mm in each horizontal direction, identically for all eight layouts.

| State | Right arm starts over | Left arm starts over | Base first | Upper box | Target side |
|---:|---|---|---|---|---|
| 0 | Purple | Orange | Purple | Orange | Right |
| 1 | Orange | Purple | Purple | Orange | Left |
| 2 | Purple | Orange | Orange | Purple | Right |
| 3 | Orange | Purple | Orange | Purple | Left |
| 4 | Purple | Orange | Purple | Orange | Left |
| 5 | Orange | Purple | Purple | Orange | Right |
| 6 | Purple | Orange | Orange | Purple | Left |
| 7 | Orange | Purple | Orange | Purple | Right |

Right and left use the robot's perspective. States 0 and 2 show the same scene with the instruction reversed. Compare 0 with 4 for the target alone, and 0 with 5 for a swap of box colors alone. These controls catch fixed move order, fixed destination and fixed arm assignments.

The 24 offline trials cover all eight layouts at seed 0, then the four distinct physical paths at each of seeds 17, 29, 41 and 53. Repeating the other four layouts at those seeds would recolor the same motions. Report each seed separately. Positions used for tuning become regression tests.

The model chooses the two source letters, their order and a shared destination with `coordinated_transfer(arrangement="stack", moves=...)`. The driver uses camera depth, pose and gripper feedback. It remeasures the released base in the overhead view before closing on the second box. The arm commands stay within the [control contract](control-contract.md).

The [independent evaluator](../src/environments/t701/stack.py) checks every 2 ms physics step.

1. The requested base must rise at least 25 mm, then rest fully on the green square for 60 ms. Early robot contact with the upper box or more than 5 mm of displacement invalidates the order.
2. The upper box must then rise by at least 25 mm. It must contact the base, with horizontal centers no more than 10 mm apart. The base must remain fully supported on the target throughout the final 120 ms.
3. Both intervals require open grippers and no robot contact with the resting boxes. Each resting box must be upright within 5 degrees, with speed at most 0.03 m/s and angular speed at most 1 rad/s. A status request cannot advance the timers.

Run the offline tests in WSL2. Scripted choices receive images and the instruction. Simulator identities and ground truth are used only in post-run assertions.

```bash
export PYTHONPATH=src MUJOCO_GL=egl MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA GALLIUM_DRIVER=d3d12
PAI_EXACT_REPLAY=1 "$HOME/miniconda3/envs/mujoco_t701/bin/python" -m pytest \
  tests/sim/test_t701_pick_place.py -q
```

The [first Luna gate](verification-23.md#first-gate) was limited to seed 0, states 0–2, stopping on the first failure. Box on Box alone has a 50-action ceiling. Each episode had 180 seconds and 75,000 tokens including replies, with a one-observation window and a 4,096-token reply cap. The three episodes together were limited to 225,000 tokens. The [sorting protocol](#step-20-sorting-protocol) retains 40 actions.

### Paired visual selection

The [initial decision](decisions.md#d-083---ask-for-a-paired-visual-decision-before-manual-localization) offers `coordinated_transfer`, `observe` and `finish` when the front, overhead and two wrist views are available and labeled as needed. After `observe`, manual depth and bounded movement are available. A 32 × 32 patch uses inclusive endpoints, so its upper bounds are 31 pixels above its lower bounds. Larger patches can exceed the 1,024-pixel area cap.

The current scripted tests check the first request under a 57,000-token budget on Box on Box. They verify the four camera roles, all paired motions and the ability to inspect before using direct controls. Another test sends a stale actuator call during selection and requires rejection before any motion. Simulated usage figures exercise accounting only. Compare real costs using the [paid ledger](evidence/paid-episodes.csv).

Run `test_fixed_stack_controls` in the T701 simulator to check that replaying [the same 45 bounded actions](evidence/24/state-0-actions.json) only solves the original layout. The action digest must match Luna’s state 0 recording. The three [negative controls](verification-23.md#controlled-comparisons) vary instruction, target and starting colors individually. Each should fail its native placement check without any action rejection.

Run `test_stack_height_transfer` for [the height control](verification-23.md#changing-the-box-heights). The [fixture](../configs/tasks/regression/changed_stack_heights.yaml) changes the right and left box heights from 40 mm to 32 and 48 mm. A registry test checks that the rest of the configuration matches Box on Box. This is one physical variation of the stacking task. It uses the same 50-action limit and no model calls.

## Adaptive controller checks

Use the same conda environments as the simulator tests. The script replaces only the model transport. It uses the real session, public images, depth and action tools. The single-arm portion requires LIBERO and the two-arm portion requires the T701 simulator.

```bash
export MUJOCO_GL=egl PYTHONPATH=src
~/miniconda3/envs/libero/bin/python -m pytest tests/sim/test_adaptive_control.py -k libero -q
~/miniconda3/envs/mujoco_t701/bin/python -m pytest tests/sim/test_adaptive_control.py -k t701 -q
```

The [spatial regression](evidence/31g/spatial-regression.json) exercises a recorded truncated reply followed by an inconsistent destination. To isolate it, run the LIBERO command above with `-k spatial_decision`. The robot must wait for the fourth decision before issuing any command. The test also checks that the raw reply survives in the transcript and its malformed text disappears from subsequent model input.

The elevated and recessed support checks use exposed scenes. They supply visual selections through a scripted model. A correct selection alone cannot pass. On the elevated task, the test requires fresh regions after the arm moves, clearance for the observed load and a new wrist check after grip drift. The two recessed tasks require agreement between the inner wall and a second, larger depth patch. In all nine trials LIBERO must accept the placement. Replaying them measures execution only.

The adaptive cache holds up to 24 distinct depth windows for one sensor snapshot. Hits spend no further depth reads and provide no new evidence of movement. The next action or simulation step expires the cache. A rise during grip settlement permits one more vertical measurement within the bounded lift. Only confirmed motion can authorize transport. A later grip change interrupts transport again.

The [unreachable assignment regression](evidence/31l/repair-review.json) starts with a recorded incorrect decision. One variant requests a new pairing immediately. The other enters direct control and calls `observe` before resuming. Both must stay still until a replacement is proposed, then detect the moving destination and place the held loads within the same depth budget. Run `test_t701_repair_unreachable_assignment` in the T701 simulator environment.

Two single-arm regressions replay a failed decision before providing a scripted replacement. The [comparison test](verification-31.md#isolating-the-comparison) validates the images, role sequence and token reserve after a reinspection request. An exhausted offline reply fixture returns HTTP 409. It cannot reproduce a provider-side rejection. The [landing test](evidence/31m/rim-review.json) checks that measured depth rules out an unsupported rim grasp without spending a query on a new destination.

The decision replay command consumes the recorded provider replies and usage, with the transport replaced by an offline iterator. Use the controller revision recorded in `choices.json` and a new output path. For Step 27, use `676d16e`, which adds the replay utility to the original controller. A policy revision may deliberately reject a previously offered tool. The recorded command hash, native result, consumed replies and driver stop reason must all match for exact reproduction. The separate `pai replay` check verifies the original action trajectory against the simulator.

```bash
python -m driver.receipts reproduce docs/evidence/27/dev27_box --out outputs/check-box
```

For campaign maintainers, `python -m driver.receipts archive --step <step> --revision <commit> outputs/<run>` validates the model usage, command count and image hashes before appending a new entry in the project ledger. Run once per batch from the repository root. An optional `replay.json` in the benchmark folder must describe the same recordings in the same order.

## Local run archives

Git tracks the [campaign ledger](evidence/paid-episodes.csv), compact reports, selected recordings and replay fixtures. Full working directories, credentials, rendered review videos and local archives stay outside Git.

On the evaluation machine, start with `outputs/gate19i_01`, `outputs/gate20_01`, `outputs/gate23_01` or `outputs/t701_baseline_19i`. The older paths in historical reports identify the original runs. Their contents are available under `artifacts/local-archive/outputs/<original-folder>`. The compact archives under `outputs/history/` preserve episode metadata, original movies and other records, excluding per-step PNGs and pytest's temporary links.

| Local archive | Contents |
|---|---|
| `model-runs.zip` | 55 earlier result files and 55 movies, plus logs and summaries |
| `simulator-checks.zip` | 216 offline result files and 198 movies, plus logs and summaries |

Archive counts include exploratory and scripted work. For campaign costs use the uniquely identified ledger entries. To inspect an older run, open its archived directory directly or extract a ZIP into a new empty directory. Verify the local checksum manifest before restoring. Never extract over a current gate.


## Matched comparisons

On a clean checkout, run `python -m pytest tests/unit/test_adaptive_evidence.py -q` in conda `pai`. The checks join archived choices, command hashes, action counts, decisions and evaluator outcomes. The order control compares the requested hand with the first actual closing command. The cost check recalculates the published rates from all matching attempts. Verifying the camera differences independently requires the original images.

Use `pai bench --require-streak --legs 3 --init-state-index 0` to qualify a task on states 0, 1 and 2. The first failed state ends that streak. For a baseline, `--vary-states` advances the same indices even after a valid task failure. It records `states_complete` independently of the success rate. Select one mode. The comparison mode requires the original instruction, an explicit model, unique local tasks and no reference.

For both modes with an explicit model, a missing or over-budget token count, mismatched episode identity, missing native verdict, incorrect model or recorded provider failure interrupts the sequence. Preserve the incomplete report. Each recorded model reply includes a digest of the tools actually offered. The reply reaching the token ceiling is charged and archived without executing its actions.


For a new comparison, run `python -m driver.receipts archive --step STEP --revision FROZEN_REVISION OUTPUT_ROOT ...` after `pai replay`. The archive writes a reply fixture, a summary and a separate evaluator audit. The audit stores every accepted command, timing steps, initial sensor hashes and selected sensor events. The policy replay reads only the reply fixture and run settings.

Use `python -m driver.comparison --protocol PROTOCOL --out RESULT --pixels ARCHIVE_ROOT ...` on the original machine. Supply exactly the archived batches for the specified tasks. The checker requires matching revisions, seeds, runtime and configuration, initial poses, limits and reconciled usage. It checks mean absolute difference in the original initial PNGs against the preregistered 8-bit threshold. Without `--pixels`, differing PNG hashes leave the cost gate unverified. A pixel tolerance does not change strict replay results.

Report the arithmetic mean across episodes for each timing metric. Model and simulator latency are the episode means per request and per step respectively. Report missing simulator timers separately. Tokens per success divide all tokens, including failed attempts, by successes. Successful pairs are counted only when both policies passed the same task and state.


### Reserve cases before inspection

Run `python -m cli.protocol inventory` from the repository root. It scans identifiers in Git patches, local metadata, fixtures and archived ZIPs. Check local history beyond the current tracked files. An absent identifier does not prove that an equivalent action has never been seen. Exclude discussed or previously demonstrated tasks. The [Step 31 reservation](evidence/31/reservation.json) records the order before opening a case. Its entries are reservations, not evidence of prior use.

Run `python -m cli.protocol freeze` from a clean code and configuration tree. For the simulator fingerprints run `python -m cli.protocol libero --tasks OPAQUE_ID ...` or `python -m cli.protocol t701` under the respective conda interpreter. Use a new `--out FILE` for each command. Hashing reads the task and state bytes without displaying their contents.
