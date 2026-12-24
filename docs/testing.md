# Testing and simulator setup

Use the [active plan](plan.md) for the experiment matrix and release thresholds. Test the [five-tool design](architecture.md) offline before any paid run. Every new test declares its tier.

## Offline acceptance

**M1.** Use mock observations to cover metric, relative and unavailable replies. Reject stale inputs, missing capabilities and unsupported metric reaches. Instrument access to hidden poses and simulated depth. Ensure G and L never read these sources. Verify one reach request can produce multiple bounded increments, each charged against the same action budget. Stop on contact, stall, invalidation or exhausted limits. Test a transfer case and a negative control. No automatic next objective, arm switch or gripper change.

**M2 simulation revision.** Score unassisted empty and loaded reach directly. A drop or failed retention cannot be averaged away by endpoint accuracy. Count sensing refusals in the aggregate denominator. Report fixture-only checks separately. Visibility maps and the diagnostic lift screen have no pass threshold. A live clearance provider is no longer required. Keep all existing motion, safety, replay and task-success limits.

**M2.** On each simulator require at least 19/20 feasible targets within 5 mm translation and 5° rotation where supported. Include empty and loaded travel. Dropping a payload fails the transfer. Pass every blocked or unsafe case without an autonomous recovery. Keep the clean tracking test distinct from estimated sensing.

Freeze sensing sample counts, operating range and approach tolerances before testing. Evaluate matched scenarios with depth noise, weak parallax, unknown height, calibration offsets, scale bias, missing pixels, stale frames, occlusion and moved objects where applicable. Require at least 90% successful approaches per simulator within the declared range, counting unnecessary refusals as misses. Require zero unsafe advances on stale or unsupported targets. Qualify each mode independently.

Report median and 95th percentile for surface localization, tracking and final gripper-to-target error separately. Include interval coverage, rejected requests, view counts, latency and compute cost by condition. Only independent evaluation can use hidden truth. Simulator results cannot establish hardware safety.

### Running the RGB checks

Use the Windows pai environment for `python -m pytest tests/unit/test_rgb_session.py tests/unit/test_rgb_projection.py tests/e2e_mock/test_rgb_mcp.py -q`. The projection test uses known synthetic landmarks on three distinct camera setups. It omits duplicate optics and static timing duplicates. It does not test model-selected pixels or physical motion.

In WSL2 use the simulator-specific conda interpreter with EGL. Run `python -m pytest tests/sim/test_rgb_control.py -k libero -qs` and, separately in the T701 environment, replace `libero` with `t701`. The [frozen empty-gripper cases](evidence/rgb-m0/empty.json) start from a reviewed reset on each simulator. A different rendered image must fail closed. Keep cases, model-free probes and autonomous successes separate.

Run `python -m pytest tests/sim/test_rgb_payload.py -k libero -q` and the corresponding T701 command for direct loaded actions. Run `python -m cli.rgb_score` to score the evidence tables. Component passes alone cannot qualify autonomous reach. The per-trial sensing assertion reports each miss even when the aggregate exceeds 90%.

The first loaded case on each simulator also emits an `ENVELOPE` diagnostic. The evaluator bounds rigid free-body diameters by collision spheres and computes the upper extent of the reset scene excluding robot geometry. Box and cylinder projections account for rotation. Reset bounds describe only that instant. The audit cannot establish dynamic obstacle separation, grasp offset or stopping distance. Keep it outside the policy process.

### Camera movement experiment

Run `python -m pytest tests/sim/test_rgb_control.py tests/sim/test_camera_visibility.py -k "(virtual_camera_slide or loaded_visibility or negative_matrix) and libero" -qs` in the LIBERO environment. Replace libero with t701 in the filter for the second environment. The loaded visibility test records raw home and shifted PNGs in the pytest temporary directory. The evaluator alone casts rays. The four test offsets exercise the rail and never dictate model behavior.

## Verify a checkout in WSL2

From the repository root, use each simulator's conda interpreter. The LIBERO helper supplies the source path and passes pytest flags through. For T701, set the source path explicitly. The built-in MCP server uses the same checkout as its driver even when another editable install exists.

```bash
bash scripts/wsl_sim_depth_test.sh -k libero_interface_via_mcp
PYTHONPATH="$PWD/src" MUJOCO_GL=egl "$HOME/miniconda3/envs/mujoco_t701/bin/python" -m pytest tests/sim/test_t701_pick_place.py -q
```

## Model access

`pai drive` and `pai bench` read model config from a **gitignored `.env`** at the repo root (see `.env.example`; loaded by `cli/envfile.py`, real environment variables take precedence):

- The [example configuration](../.env.example) selects `gpt-6-luna`, a 4,096-token reply cap, 100,000 tokens per episode and one recent image observation. Set `PAI_LLM_API_KEY` or `OPENAI_API_KEY` locally. The key environment variable can also be selected with `--api-key-env`.
- Standalone Luna tool calls use Chat Completions with reasoning disabled. SOL uses Responses with low effort. Freeze the actual settings for both models in M0.
- For an OpenAI-compatible Chat Completions endpoint, set `PAI_LLM_BASE_URL` and `PAI_LLM_MODEL` to the desired provider and vision model.

Keep secrets and machine-specific paths in ignored `.env` and `*.local.md` files. Setting a token limit does not authorize an online run. See the [evaluation order](testing.md#verification-order) first.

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
4. **G4** requires explicit multi-episode authorization. Use `pai bench`, preserve the summary and report failures. See the [tracker](plan.md#progress-tracker).

### Breadth gate

The [generalization plan](plan.md#benchmark-and-acceptance-criteria) defines the development and release targets. Keep command wording simple and stable for this phase. Report perception and physical execution separately, including the first blocker when execution stops.

Define the intended task population first. For the present simulators, a claim could cover tabletop manipulation under the documented camera, reach and action limits. Publish the sampling rule and the weight of each robot and skill family. Separate development scenes and near-duplicate instructions before drawing a test set. Keep the sampled inputs sealed until the controller, model and scoring rules are frozen.

The release target is **at least 28 of 30 independently sampled tasks**, with all three prescribed layouts verified per passing task. Count one failure for a task that times out, chooses a wrong target, leaves a load unsupported or fails a required intermediate condition. Count every started episode in cost. Finish the fixed sample even if an early streak looks promising. Report per-family denominators, skips and failure modes. Use a separate challenge set for rare operations, distractors and perturbations.

Under independent sampling with an 80% task pass probability, the chance of observing 28 or more passes out of 30 is 4.42% by the binomial sum. The unit is the complete three-layout task. The calculation does not apply to handpicked tasks, retries after tuning, or to layouts counted as independent tasks. The existing evidence does not qualify. This gate conveys no spending authorization.

### Additional population preflight

Use [LIBERO-X](https://github.com/meituan/LIBERO-X/tree/f528726421c7211d8eb05fe48e9e5e2535ccc813) at that exact revision in a separate clean checkout. Keep the upstream [license](https://github.com/meituan/LIBERO-X/blob/f528726421c7211d8eb05fe48e9e5e2535ccc813/LICENSE). The required inputs are the BDDL tree and the libero_x_objects and extension_objects asset directories and class definitions under libero/libero. Use the installed LIBERO conda environment with PYTHONPATH pointing to this repository's src. Run from this repository.

```bash
python -m cli.population "$CHECKOUT/libero/libero_x/bddl" "$HOME/sim/LIBERO/libero/libero/bddl_files" --assets --reset --representatives --rgb
```

This screening step parses asset metadata without importing the external package or opening saved states. It checks category and predicate availability, excludes original-suite goal expressions after instance-number normalization and rejects matches to existing category lists. Collapse all four levels by source scene prefix and merge equal LEVEL1 category lists. Match each remaining family to a unique goal using deterministic maximum bipartite matching. Probe the first sorted definition for each matched pair, without replacement. Seeds 9151–9153 must produce three distinct millimetre-rounded free-body XY layouts with finite state and an unsatisfied goal. Reject initialization errors. Require two nonconstant RGB views without depth, matching the dimensions, extrinsics and field of view of a frozen LIBERO pair in all three resets. Only aggregate counts leave the process.

The screen does not select a release sample. Before freezing, independently check semantic near-duplicates, family balance, camera compatibility, solvability and evaluator coverage. Predeclare the sampling frame and draw separately. Keep the sealed rollouts closed until the familiar and exposed gates pass. The installed controller and benchmark registry remain unchanged.

### Watch an episode as it runs

Add `--live` to `pai drive` or `pai bench` and open [the local monitor](http://127.0.0.1:8780/) when the URL appears in the terminal. Use `--live-port` to override 8780. The viewer starts before simulator initialization. The first camera frame still requires scene loading. Keep the page open between benchmark legs. It detects a new run on the same port.

The timeline shows simulator events over SSE and polls driver progress every 300 ms. The model wait timer starts when the browser sees a request. Tokens update when usage arrives. The terminal prints driver updates to stderr. Progress stays outside model inputs. Each recorded model run also appends `progress.jsonl` even with the viewer off. Follow it with `Get-Content -Wait path/to/run/progress.jsonl` or `tail -f path/to/run/progress.jsonl`.

Choose a camera, drag the slider or press **Replay**, then **Live** to catch up. The open tab caches up to 180 distinct consecutive images from the selected MJPEG stream, sampled at up to 10 Hz. Replay skips unchanged frames and uses browser memory. Switching cameras, refreshing or starting a new leg clears this cache. The viewer server stops with the episode. Use the saved recording for later review.

Episode folders retain `result.json`, `decisions.jsonl`, `handshake.json`, camera observations and a recording when enabled. Model runs add `transcript.json` and `driver_metrics.json`. Use `pai summarize` for review.

For a fixed-pad T701 recording, run `pai replay <leg_directory> --probe-pads right:right --report replay.json` in the simulator environment. Use the initial cube side followed by the intended pad side, or use `matching` or `exchange` for both cubes. Require both `matched` and `pads.passed`. Replay identity includes the experimental tracking mode selected by `--limit-aware` on the original run. The replay evaluator has no role in choosing actions. It checks withdrawal, support, contact and stability over a one-second hold.

## Run retention

Step 113 closed the previous sessions. The local archive `outputs/run-records-39-111.zip` contains 4,689 verified entries, including episode metadata, the available frozen source bundles and Step 111 frames. Extract the relevant gate folder before using local recording commands. Older raw images, original MP4s and loose playground sessions were removed. The seven MP4s under `outputs/review/` are reconstructed timelines and action summaries for Steps 109-111. Keep original movies for future runs per AGENTS.md.

Use the [ledger](evidence/paid-episodes.csv) and [historical receipts](evidence/historical-receipts.json) through episode 414. The [first archive](evidence/records-39-83.zip) covers episodes 415-719 and the [second archive](evidence/records-84-111.zip) covers 720-857. Preserve archive-relative paths for regression tests. Use `driver.receipts.read` to resolve archived JSON. For new runs use fresh output paths and record source hash, tracker version, model settings and evaluator checks.

<details>
<summary>Historical test procedures for recorded experiments only</summary>

### Phase D operating checks

Run these selections with `python -m pytest -q` in the corresponding simulator conda environment. A scripted choice measures execution from a specified pose. Count autonomous decisions separately.

| Environment | Selection | What the check establishes |
|---|---|---|
| T701 | `tests/sim/test_pad_audit.py` | Matched retreat, payload displacement, hold drift, wrong assignment, protected object, torso contact and exchange controls |
| T701 | `tests/sim/test_adaptive_control.py -k 'withdraw_after_release or (optional_operations and t701)'` | Model interface, identical left-side command prefix and independent replay |
| T701 | `tests/sim/test_t701_pick_place.py -k 'changed_grasp_dimensions or stack_height_transfer'` | Three changed grasp geometries and three changed support layouts |
| LIBERO | `tests/sim/test_adaptive_control.py -k 'elevated_placement_from_frozen_requests or agent_relocate_rim or (optional_operations and libero)'` | Elevated placement audit, hollow rim manipulation and local skill dispatch |

**Paired retreat.** Recreate Step 86 transfer and side from their recorded commands through release. Check robot contact during a lift above 45 mm and separation before withdrawal. Match the full simulator position vector exactly before each retreat. Vary yaw and sliding friction as recorded in [the paired results](evidence/records-84-111.zip "87/offline.json"). Compare three recorded position actions with a 90 mm upward request allowing six actions. A post hoc control repeats the three original actions and idles until the measured method's tick count. Score final rise and hold separately. Check the original 500-step hold without moving the evaluator thresholds.

**Operating evidence.** For a held cube require over 15 mm of signed translation and less than 5 mm discrepancy from hand travel for push and pull, or over 0.1 rad of signed cube rotation. These are loaded-motion checks. Free-object pushing and drawer engagement need their own task outcomes. Check closure changes, transient finger contact, missing readings and early stops in `tests/unit/test_operations.py`. A contact label cannot identify an object.

**Withdrawal.** The model chooses clear overhead space and an upward displacement up to 120 mm. The controller sends only vertical motion or idle commands. Require an open hand with observed empty contacts, stop for contact, lost evidence, more than 50 mm lateral drift or more than 4 mm descent in one step. Two consecutive idle samples must each move at most 4 mm and retain the requested rise within 4 mm on the low side. Report measured travel including lateral drift. Independent support, clearance, identity and persistence checks remain mandatory.

**Loaded motion comparison.** Run `python -m pytest tests/sim/test_adaptive_control.py -k guarded_carry` in the LIBERO environment. Replay the Step 87 choices through the grasp. Compare the original stop-on-contact rule with observed pinch continuity by disabling only the contact matcher in the control. Two scripted 90 mm lifts measure wrist error and final object proximity. The unchanged horizontal request must still stop on unverified depth. Test transient wrist contact, missing or stale data, changing grip and new or lost finger patches in `tests/unit/test_planning.py`.

### Phase C reaching checks

Use the [fixed route set](evidence/records-84-111.zip "86/offline.json") and [manifest](evidence/records-84-111.zip "86/protocol.json"). Run `python -m pytest tests/sim/test_adaptive_control.py -k exposed_position_blockers -q -s` in the LIBERO environment. Compare overhead alone, each single alternate camera and a single front-then-wrist order across all nine cases. Preserve the original SOL requests except for the camera arguments. Confirm initial image hashes, the action prefix and the original target. Task 19 uses state 1. The others use state 0. Task 37 requires the historical carry stride to reproduce the same starting pose.

Measure the requested endpoint with an independent read-only fixed-orientation IK query before the paired reach. A positive result does not establish collision-free feasibility. Count progress only when distance decreases by more than 1 mm with no recorded contact during the request or at entry. Count geometric arrival separately at less than 4 mm residual. The milestone needs progress on at least six cases and safe stops on blocked controls. The broader development target for reaching remains 90% arrival.

Run `python -m pytest tests/sim/test_adaptive_control.py tests/sim/test_reachability.py -k "(reach_floor_and_free_space or local_kinematics_readonly) and libero" -q` and repeat with `t701` in the T701 environment. Keep floor rejection, joint-margin refusal and positive free-space controls separate. Unit tests in `tests/unit/test_planning.py` exercise stale and missing measurements, orientation error, contact and visible obstructions. In live tests count model-selected cameras separately from scripted probes.

### Phase B grounding review

Score the first explicit source and destination before any accepted motion. Keep [review regions](evidence/85/review.json) outside the policy. Each key identifies a recording. Reviewers draw inclusive, camera-local XYXY rectangles on the original RGB frames. The reviewer can leave a hidden region unknown. A match requires both window centers inside the corresponding regions. For a tracked patch, resolve the model's chosen label to the current camera and XYWH box before converting to XYXY. A frame change or view-clearing move before selection counts as missing. An unreviewed camera or an ambiguous region counts as uncertain. Report these separately from wrong selections. Drawer commands lack a source and destination pair and are outside this metric.

For a newly rendered matching recording, run `python -m cli.main summarize outputs/gate85/scene/leg_01 --review docs/evidence/85/review.json`. Read `selection.initial_pair` and `selection.selection_review`. The evaluator verifies each initial camera file against its recorded SHA-256 and the review before scoring. Do not apply an annotation to a new layout. For a new dataset, freeze the annotations before running the candidate and use the same observations across candidates. A known miss on either role fails the pair, even if the other role is uncertain. The post-run evaluator correction is documented in the [scorecard](rollout-report.md#85---visual-and-spatial-grounding).

This measures spatial selection on reviewed views. It cannot establish grasp quality, collision-free travel or task completion. The development target is at least 90% correct among scorable pairs. Also publish the fraction of eligible starts with a scorable pair, and the number correct across all eligible starts. Skips receive no credit. For physical comparisons use only common starts and report unmatched cases separately.

### Phase A sampling and scoring

The [manifest](evidence/records-84-111.zip "84/protocol.json") freezes SOL, source, simulator inputs, versions, instructions, states, seeds and probes. HEAD alone does not identify this working tree. The local frozen tree is archived as `gate84/candidate.zip` in the local run archive. Only evidence loading and offline diagnosis changed in source after the run. Verify the extracted tree with `cli.baseline.source_id()`, which hashes sorted LF-normalized source, configuration and project files including untracked modules. Prompts, schemas and evaluators are part of that tree. Use no fallback or demonstrations, one image set, 4,096 completion tokens per call, 75,000 tokens, 40 actions and 180 seconds per start. Use LIBERO depth images and T701 limit-aware tracking.

**Population.** Across the five non-aggregate LIBERO suites, exclude identifiers found by `python -m cli.protocol inventory` in history, runs, documentation, fixtures, configuration, scripts or code. Group numbered rooms across suites and each unnumbered suite as one scene. Normalize goals with `cli.baseline.group`. Reject overlap on either scene or goal. Visit keys in SHA-256 order of `phase-a-v1/` plus identifier. Keep at most one per scene and goal. Publish counts and a commitment only. This deterministic reservation cannot guarantee external secrecy or detect unrecorded exposure.

**T701 inventory.** Distinguish shared-tray placement, color sorting, ordered stacking, sequential button contact, conditional selection and displaced-pad recovery. Group cue transfer and matching signal with conditional selection. Treat parcel dimensions, stack heights and parcel packing as geometry or placement variants. Only single-object sorting is sampled here.

**Sampling.** Choose exposed tasks with unused paid states. Anchor and position vary bowl layout. Destination switches plate to cabinet. Scene changes the bowl setting. Identity changes the packaged item. Clutter changes the cream-cheese scene. Open and close vary the drawer operation. Transfer tests placing one item on a specified support across robots. Side changes colors and jitter. Exchange changes only the destination in the same T701 reset. LIBERO tasks can also change camera, object instances and obstacles. Drawer direction changes scene and initial joint state. Transfer changes object, support, protected-object constraint, cameras and arm count. These contrasts cannot isolate the cause of every difference.

Give each start equal weight within its group. Do not extrapolate to the population. Stop the same request after its first failed layout. Keep independent contrasts in order and reserve a full episode budget before each start. No retries. At the Step 71 mean of 17,939.5 tokens, 12 starts would cost 215,274 tokens. The Phase A ceiling is 500,000.

**Scoring.** Require replay and configuration agreement. LIBERO requires native success on both runs plus the placement or slide retention probe. Check release, withdrawal, support and stability for placements and persistence after withdrawal for drawers. T701 scores the requested cube and pad independently of the two-cube native goal. Require containment, rest, hand clearance and one second of persistence with the other cube protected. Missing checks cannot pass. Attribute the first unresolved blocker from trace and evaluator. Leave ambiguous causes unknown. Finger contacts alone cannot identify the object touched.

</details>

## Replaying recorded choices

The default Step 19I simulator regression uses reviewed overhead pixel locations to preserve the original visual choices across changes to candidate letters. Each point must resolve to exactly one current region within two pixels. Only the offline test has these annotations. Set `PAI_EXACT_REPLAY=1` to require the archived letters, prompt, views and exact action hashes. This historical compatibility check is distinct from the default regression and requires the original rendering and policy.

Run the matching simulator interpreter in WSL2 with `PYTHONPATH=src` and `MUJOCO_GL=egl`. For LIBERO set `LIBERO_CONFIG_PATH=$HOME/.libero`. Use a new output directory.

```bash
python -m driver.receipts reproduce docs/evidence/39/gate39_box --out /tmp/box-check
```

Recorded replies replace model calls. Compare `success`, `exact_actions`, `exhausted` and `matched` in `checks.json`. The command exits nonzero for any divergence, including a successful placement made with new movements. An exhausted recording can produce the synthetic stop `chat_http_409` when the driver requests another decision. No provider was contacted. These runs exercise the controller with fixed answers and cannot measure fresh recognition.

## Offline trajectory regression

Run `pai replay RECORDING --probe-placement --report NEW.json` for a placement audit. Inspect `placement.passed` separately from `matched`. Only a matching configuration and successful action replay qualify. The audit measures bodies translated at least 20 mm from reset, requires a policy release and terminal jaw closure at most 15%, then challenges the placement with an evaluator opening, two 35 mm upward commands, up to four feedback corrections for a lagging hand and a stationary hold. It requires goal persistence, at least 45 mm measured hand clearance above the terminal pose, no robot contact during hold, a common upward load-bearing support, and at most 5 mm drift and 5 degrees rotation over at least 0.75 simulated seconds. Missing evidence fails closed. An incidental moved body may cause a conservative rejection. This test does not certify identity independently of the simulator goal.

Run `pai replay <run-directory> [more-directories ...] --report <new-report.json>` inside the matching simulator conda environment. Replay opens a fresh local simulator per run. It uses the original seed, initial state, observation profile and budgets, then submits the recorded accepted actions through the current Session. No policy is queried. Keep recordings out of model prompts and training inputs. The CLI never writes into the recording unless explicitly given a new report path there.

- A match requires the same number of accepted actions, native step indices, action outcomes, recorded contact checkpoints, final success flag and arm measurements within 1 mm, 0.1 degrees and 0.001 gripper ratio. Exit code 1 reports any discrepancy or invalid input. A replayed failure can match. The original client termination reason is not a physics predicate.
- Compare initial camera PNG hashes separately from decoded mean absolute pixel differences in 8-bit channel units. Missing archived images have no pixel measurement. Camera diagnostics and configuration hashes do not determine the motion verdict.

Run `pai replay RECORDING --probe-retention --report NEW.json` for a horizontal slide. The policy must already have moved a non-robot slide at least 20 mm. The evaluator reverses the final horizontal push after scoring, checks at least 45 mm withdrawal and holds for one simulated second. Require the goal to persist, no hand contact during hold and no more than 5 mm slide drift. Only a successful, configuration-matched replay can qualify.

### LIBERO orientation calibration

Run `bash scripts/wsl_sim_depth_test.sh -k world_rotation_matches_wrist_camera` in WSL2. Each case begins at reset. It requests a positive 0.12 radian world rotation about one axis. The declared tool pose and the independently measured wrist camera pose must each follow that rotation within 0.03 radians. The fixed camera mounting offset cancels when comparing world rotations.


### DepthPro2-B research setup

Use WSL2 and a separate Conda environment `gear_depth` under ~/miniconda3. Tested with Python 3.12, CUDA 12.8 Torch 2.11 and [Apple code](https://github.com/apple-aiml-research/ml-depth-pro-2/tree/aa389cbb0b74341664ed663a0966c859905cd6c0). Place [DepthPro2-B](https://huggingface.co/apple/DepthPro2-B) config.json and model.safetensors in ~/.cache/omni-depthpro2/B. Check the [research license](https://huggingface.co/apple/DepthPro2-B/blob/main/LICENSE). No weights are distributed here.

Run `PAI_DEPTHPRO_B=1 "$T" -m pytest tests/sim/test_depthpro_reference.py -s` with T set to the T701 Conda interpreter and EGL enabled. This tests rejection and reports errors. A green guard test does not qualify metric depth. Leave the variable unset for G. For shadow monitoring, launch `~/miniconda3/envs/gear_depth/bin/python -I src/control/depthpro.py --shadow RUN_DIR` separately with RUN_DIR/intrinsics.json mapping camera names to width, height and fovy_deg. It watches bench/leg_01/observations until bench/bench_summary.json appears and writes shadow/ once. For a completed run it instead writes shadow-replay/ and marks all samples offline. Invalid pixels are stored as NaN.
