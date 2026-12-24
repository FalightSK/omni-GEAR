# Control Contract

## RGB control v2 · opt-in simulation interface

Run `pai mcp --env mock --task mock_pick_place --rgb-control` in conda for local testing. The v2 handshake records `pai-control-v2`, mode G, relative end-effector height, world axes and one source view per height query. The model receives capabilities on observation. The driver must use the returned frame for each measurement or movement. The RGB path rejects depth images, remote sessions and demonstration references. Scene identities, hidden object positions and contact counterpart names stay out of model feedback.

For offline experiments only, `PAI_DEPTHPRO_B=1` selects mode L and replaces the height arguments with `estimate_position(frame, arm, camera, pixel, surface_pixel)`. Supply two camera-local [x,y] pixels in a single view for the target top and a nearby bare surface. The reply gives vertical gap only. Replaying mode L requires the same configuration. A separate shadow observer leaves the G interface unchanged.

- `observe()` returns RGB in camera order, current simulation step, arm feedback, contact parts and remaining budgets. The simulator does not advance during inference.
- Each RGB snapshot includes `image_xy` keyed by camera. Signed world X and Y directions describe motion near image center at fixed camera pose. Weak projections are unclear and missing calibration is unknown. No metric scale is implied.
- `estimate_position(frame, arm, camera, target_height_mm?)` accepts one available wrist view or `birdview`. The model estimates a [low, high] target height above the work surface in millimeters. The tool returns the signed end-effector reference height minus that range, ordered low to high. Omitting the range returns only measured end-effector height with a null gap. Missing surface references, invalid ranges, unsupported cameras, unknown arms, stale frames and exhausted budgets cannot yield a gap. The server allows 24 queries. Camera selection identifies the view used by the model. The tool does not infer object height from pixels.
- `reach(frame, arm, target_xyz, max_actions)` permits up to 12 bounded translations along one segment. Omit gripper and rotation commands to preserve them. Recheck the measured endpoint, contacts, progress, budgets and available inverse kinematics on each increment. Stop within 5 mm. Each accepted increment is logged and charged separately.
- `act(frame, arms)` accepts one direct action under the bounded contract below. `finish(reason)` stops the session. Add `--rgb-direct` to remove reach from the tool list for the direct condition.

### Wrist-relative arm inspection

Use `pai mcp --env libero --task libero_goal/8 --init-state-index 24 --rgb-control --wrist-view` in the simulator environment. This mode is for offline MCP testing only. It excludes fixtures, virtual slides and the frozen pilot. Normal direct actions remain available.

After observing all current images, the model may call `act(frame=frame, arms={"robot0":{"wrist_mm":[20,0]}})`. Select exactly one arm. The two numbers specify right and up along that wrist image in millimetres, with vector length 1–20 mm. The harness projects the requested displacement into world axes using the current wrist calibration. It charges one bounded direct action, preserving rotation and grip commands and requesting zero translation for other arms. The resulting pose can differ from the requested one. Recheck all images and contacts. Do not combine the adjustment with a grip command or infer that all objects are visible. An arm adjustment can carry the payload into an obstacle. It has the same safeguards and limitations as direct act.

### Virtual camera slide

For offline testing only, start a local simulator MCP session in the appropriate WSL conda environment.

```bash
python -m cli.main mcp --env libero --task libero_goal/8 --init-state-index 24 --rgb-control --camera-slide
```

Call `observe()` first. For example, with frame 1, call `observe(frame=1, camera="agentview", right_mm=-80, up_mm=0)`. The optional parameters are exclusive to this experiment. Choose agentview or birdview. Offsets are signed integers along image right and image up from the unshifted optical center. The Euclidean distance must be 10–120 mm. The virtual camera translates without rotating or changing intrinsics. Four shifted exposures are allowed per session.

Use the returned frame for all subsequent measurements and actions. Every new exposure invalidates prior frame IDs even when the native step stays unchanged. The shifted RGB and pose are paired for measurement. The backend restores the camera immediately, including on render errors. A normal observation or action returns home views. Each shifted capture emits a camera_slide event. The experiment forbids reviewed workspaces and the frozen model driver rejects this configuration. The virtual camera has no physical body or collision model. No permission to move a physical sensor follows from this API.

**Driver.** Use `--policy rgb_direct` or `--policy rgb_reach` with an explicit instruction. The simulation requires no advance free-space certificate. Compare active contact parts independently of how many collision points each pad reports. Reject changed intrinsics or camera translation drift above 3 mm since capture. This cannot detect a constant calibration bias.

**Simulation travel.** The model selects a free-space endpoint using current RGB and robot feedback. Recheck IK when supported, calibration, budget, progress and contacts. Changes in active contact sensors stop a reach. Contact may occur before detection. Keep hardware excluded. Neither camera coverage nor estimated spare height is a numerical release requirement.

**Optional offline fixture.** A reviewed fixture restricts travel only when explicitly supplied. The optional `--reviewed-workspace` accepts an offline JSON fixture with arm, camera, raw RGB SHA-256, low and high bounds in metres and a positive inward margin. See [the simulator fixtures](../tests/sim/test_rgb_control.py). The independent reviewer must account for the tool, nearby arms, tracking and stopping error. The image digest binds a review to a reset, it cannot infer free space. Contact, direct control or one executed reach invalidates that review. Do not use a fixture for generalization scores, loaded motion or hardware.

The following sections describe the existing protocol, preserved for replay. Only bounded actions advance the robot.

Status: **v1.5 — frozen 2026-12-06** (v1 frozen at Phase 0; v1.1 depth + briefing per D-019/D-020; v1.2 `read_depth.rel` + strict dispatch per D-021; v1.3 bootstrap grounding + `read_reference` per D-024/D-025; v1.4 adds the `read_depth` self-observation flag per D-026, scene settling per D-027, and the frame-orientation flip per D-028; v1.5 adds `proprio.tilt_deg` per D-029, the optional per-arm `orientation_lock` per D-030, the D-031 servo measurement-frame fix, and the D-034 budget amendment; the reference schema gains the `text_steps+trajectory` modality per D-025's Phase-2 continuation). Any change to the fields below requires a protocol-version bump and a new handshake.

## Purpose

Optional capability discovered through MCP tool listing under D-125. `check_reachability(arm, target_xyz)` accepts an arm ID and absolute world meters after observation. It holds current orientation fixed and returns a local IK estimate with residuals. A confirmed endpoint requires at most 5 mm position error and 0.035 radians rotation error. A null result is inconclusive. The first unconfirmed sample is reported separately. Up to 24 queries per episode consume no action or physics steps. Existing handshake and bounded action fields are unchanged.

Defines how a model's action proposals become robot motion, safely and portably. The same contract must hold for LIBERO (single arm), RoboDojo (dual arm), custom MuJoCo (any configured arm), and eventually a real robot.

## Core model: bounded delta end-effector servo

The model never emits raw joint or actuator commands. It proposes **bounded deltas relative to the current end-effector pose**, and a local servo controller executes them natively (OSC/IK, per-environment), closing the gap between slow model decisions (1–10 s for cloud APIs) and fast physics.

## Action format (per arm)

```jsonc
{
  "action": {
    "arms": {
      "<arm_id>": {              // every configured arm must appear explicitly
        "delta_pos": [dx, dy, dz],        // meters, environment (world) frame
        "delta_quat": [w, x, y, z],       // unit quaternion, wxyz, left-multiplied
        "gripper": { /* mode-specific, see below */ }
      }
    }
  }
}
```

- Displacements in **meters**, in the frame declared by the control profile.
- Orientation deltas as **unit quaternions, wxyz order**, applied by left multiplication.
- Omitted or zero deltas mean "hold".
- Actions outside declared bounds are **rejected with actionable feedback** (never silently clamped).

## Gripper modes (per-environment config)

| Mode | Model input | Notes |
|---|---|---|
| `ratio` | continuous 0–1 | simplest; default where supported |
| `open_close` | boolean | for discrete grippers |
| `metric` | finger position in meters | limits/tolerance declared in profile |
| `hand_targets` | raw joint targets | last resort; requires trusted configs |

Completion of a gripper command is judged by the controller using declared tolerances; the controller does not import environment-specific gripper logic.

## Budgets

Declared per environment in the control profile:

- **model-action budget** — max `act` calls per episode
- **native-step budget** — max physics/servo steps
- **wall-clock timeout** — episode-level

Arms may finish or exhaust independently and hold position; native execution remains one synchronized step across arms. The `status` tool always reports remaining budgets.

## Feedback after `act`

Every `act` returns: execution outcome (completed / partial / rejected + reason), resulting arm poses, gripper state, step accounting, and the **next observation**. Feedback is trimmed to a compact, model-readable format.

## Capability handshake

Session open binds and verifies:

1. Protocol version (`control-contract` v0 → v1 at first freeze)
2. Arm set and per-arm bounds
3. Gripper mode(s) and limits/tolerances
4. Budget units and initialization accounting (e.g., do env setup steps count?)
5. Observation profile digest
6. Reference digest (when ICL is configured)

Version mismatches reject the session immediately. Old active sessions are never resumed.

## Safety posture (sim now, hardware later)

- Bounds are hard, not advisory; the servo controller cannot exceed them.
- Every action is attributable (parameter digest, timing) for audits.
- Timeouts and cancellation are fail-closed: an interrupted episode ends uncertain, never "success".
- The contract intentionally mirrors what a real-robot backend needs (bounded velocities, watchdogs, per-arm hold) so the sim-to-real seam is a backend swap, not a redesign.

## Frozen v1.4 addition (D-026): `read_depth` self-observation flag

Every completed `read_depth` response gains four additive fields:

```jsonc
"center_on_robot": false,    // true = the center back-projection hit a robot geom
"center_geom": "akita_black_bowl_main",   // mujoco geom name (or null on miss)
"closest_on_robot": true,    // same for the closest (min-depth) surface
"closest_geom": "robot0/link7"
```

- Semantics: `on_robot=true` means the probed surface is part of the robot itself (robosuite bodies `robot0/...`) — e.g. its own arm crossing a birdview probe. Models must treat such readings as self-observations, not scene objects.
- Implemented by ray-casting (`mj_ray`) from the saved camera pose through the back-projected point; the mock provides analytic equivalents (`cube`, `floor`).
- Attempt-17 evidence (D-026): the model's correct bootstrap identification was overridden by a depth probe that had hit its own forearm at 12 cm above the table — this field makes that failure class detectable at the payload level.
- Also v1.4 (D-027/D-028): the backend **settles** the scene after `set_init_state` (objects rest at deterministic poses; the bowl's base rests at z≈0.90, not the declared 0.97), and saved camera frames are **flipped to top-left origin at capture** — the frames robosuite hands over are raw GL bottom-left origin (mj_ray-grid verified: depth readings mirrored vertically before the fix). Briefings and references must describe settled positions; models see upright images.

## Frozen v1.5 additions (D-029 tilt, D-030 orientation lock)

- **`proprio.tilt_deg`** gives the angle between local negative Z and world negative Z. A vertical tabletop grasp reads 0 degrees.
- **`orientation_lock`** is a per-arm flag. When enabled, the controller rejects explicit `delta_quat` without consuming a motion action. **`orientation_anchor`** independently allows a bounded correction to the last commanded orientation during translation.
- **LIBERO** converts the flange's xyzw sensor into the downward-facing wxyz tool frame before composing world deltas. A negative Y rotation pitches the tool toward positive X. D-072 corrects the adapter and preserves the [rotation contract](testing.md#libero-orientation-calibration).
- **Gripper feedback** measures the separation of both slides. A command with an explicit gripper goal may end early when both the wrist and jaws arrive. Reaching the native step limit against a grasped object can leave the command partial. An omitted gripper command preserves the last demand.

### Operating height

Where calibrated, each arm's existing `ee_z_above_floor_m` reading equals the world Z of the pinch center minus the world Z of the base work surface. Positive points up. The reference may be a tabletop or a floor. A shelf, a package or another object resting on it has its own elevation. An unavailable calibration does not imply zero.

The assisted and adaptive drivers preserve this reading with `ee_z_world_m` and `floor_z_world_m` in their compact prompts. For a measured candidate, `ee_z_above_top_m` is the signed difference from the highest measured surface in its overhead window. Negative means the top is above the pinch center. Neither quantity establishes a clear path for a hand or a carried object. These latter fields are derived in the driver and do not change the MCP wire format.

### Recessed rims

The optional `read_depth` diagnostic `recessed_ring` describes a hollow surface with a taller neighbor. Its `center_xy`, `radius_m`, `top_z` and `base_z` are measured in world meters. `observed_y_m` gives the distances from the fitted center toward −Y and +Y, up to the nearest higher boundary or the limits of the observed strip. This estimate cannot certify free space. The highest measured point in `closest_3d` remains unchanged.

The single-arm driver compares the same aim in two current overhead windows before using the interior wall. It estimates opening from slide separation and closure ratio and leaves room for the finger body and servo error. Conflicting fits or insufficient space block this grasp. A recessed rim is geometric evidence only. It supplies no object identity.

### Tilted rims

When a horizontal fit fails, an optional `tilted_ring` describes a sloping ridge around a depression. The depth adapter fits the peaks in twelve angular sectors to a plane and checks circular support after leveling the measured points. The original sensor positions and elevations stay in the world frame.

`top_z` is the measured maximum, `base_z` the local low point, and `level_z` the plane height at `center_xy`. The dimensionless `slope_xy` components give rise per meter along world X and Y. The remaining fields use the same units as `recessed_ring`. The driver requires two same-step windows to agree on center, radius, slope and heights. It uses the predicted wall elevation on the closing axis and keeps the measured maximum for clearance. An absent or conflicting fit cannot authorize this grasp.

## Frozen v1.3 additions (D-024 bootstrap grounding, D-025 references)

### `read_reference` tool (only when a reference is configured)

```jsonc
// request: {} (no arguments)
// response — first call:
{
  "outcome": "completed",
  "reference": {
    "schema_version": "pai-reference-v1",
    "task": "libero_spatial/0",
    "kind": "text_steps",
    "steps": [ { "title": "...", "detail": "..." }, ... ],
    "notes": [ "...scene/procedure notes..." ]
  }
}
// later calls: { "outcome": "rejected", "reason": "reference_already_delivered", ... }
```

- Registered only when the server was started with `--reference <name-or-path>`; name resolution: `configs/references/<name>.json`.
- Validated at load (schema, task match, non-empty ordered steps) — a mismatch is a config error.
- One-time delivery; repeats are rejected and consume **no** budget. The event `reference_delivered` is recorded in `decisions.jsonl`.

### Briefing — computed camera parameters (D-024)

`briefing.scene.camera_parameters` (when the backend provides them): per camera — `pos` (world), `image_right_world` (X_cam), `image_up_world` (Y_cam), `fovy_deg`, captured at session start. Cameras that move note that their live pose arrives with every `read_depth` response. Computed from the live sim, not hand-maintained.

### Driver bootstrap (driver-level, not wire protocol)

- The driver pre-fetches the initial observation and delivers it (images + meta) in the first user message — the model never starts blind (D-024).
- When `read_reference` is registered, the driver fetches it during bootstrap and injects it as a user message after the initial observation, before the first act (D-025).

## Frozen v1.2 addition (D-021): EE-relative depth output + strict dispatch

### `read_depth` response — additive `rel` block

Every completed `read_depth` response gains:

```jsonc
"rel": {
  "frame": "ee_snapshot",                 // anchor: EE pose at the SAVED observation
  "ee_at_snapshot": { "robot0": [x, y, z] },  // per-arm anchor from that snapshot
  "arm": "robot0",                        // present when exactly one arm is configured
  "center_3d_rel_ee":  [dx, dy, dz],      // = center_3d  − ee_at_snapshot[arm]
  "closest_3d_rel_ee": [dx, dy, dz],      // = closest_3d − ee_at_snapshot[arm]
  "per_arm": { "robot0": { /* the two fields above, per arm (multi-arm forward-compat) */ } }
}
```

- The anchor is the end-effector position **captured in the same saved observation** the depth answers from (frozen-frame semantics — same snapshot as the depth buffer and `camera_pose`); answers never advance physics.
- `center_3d_rel_ee` / `closest_3d_rel_ee` are **directly usable as `act` `delta_pos`** while the arm has not moved since the snapshot. Staleness is detectable: after acting, compare the act feedback `ee_pos` against `ee_at_snapshot` — if they differ, re-observe first.
- Relative coordinates express the measured displacement from end effector to target in the world frame.
- Uniform payload: both backends return `closest_3d` (mock gained it in v1.2).
- Briefings declare a `depth_check` action principle: models declare their target-position estimate relative to the gripper before acting; `read_depth` provides measured truth to score those declarations.

### Driver dispatch (built-in driver, not part of the wire protocol)

- Dispatch is an explicit module-level handler map; every tool the MCP server registers must have a handler (unit-tested).
- Unknown tool names get a strict corrective message naming the available tools — the v1.1 silent `else: status` fallback is retired (it swallowed `read_depth` calls in attempt 11, invalidating that leg).

## Frozen v1.1 additions (D-019 depth, D-020 briefing)

### `read_depth` tool (when the observation profile declares depth)

```jsonc
// request
{ "camera": "birdview", "region": { "x0": 40, "y0": 40, "x1": 70, "y1": 70 } }
// response (meters, world frame — the same frame as act deltas)
{
  "outcome": "completed" | "rejected",
  "reason": null | "actionable string",
  "camera": "birdview",
  "region": { "x0": 40, "y0": 40, "x1": 70, "y1": 70 },
  "depth_stats": { "min_m": 0.92, "max_m": 1.10, "mean_m": 0.97, "std_m": 0.03 },
  "center_3d": [x, y, z],                     // world-frame position of the region center pixel
  "points": [ { "u": 41, "v": 55, "depth_m": 0.95, "xyz": [x, y, z] }, ... ],  // ≤ 16, downsampled
  "camera_pose": { "pos": [..], "quat_wxyz": [..] },   // pose of the SAVED observation's camera
  "step": 12,
  "budgets": { "depth_queries": { "used": 3, "limit": 40 }, ... }
}
```

- Bounded: region ≤ 32×32 px; area ≥ 1; full-frame rejected with actionable feedback.
- An optional `raised_ring` summary gives `center_xy`, `radius_m` and `top_z` in world-frame meters for a raised circular edge around a depression. Treat it as an estimate from the selected window. It does not establish identity or graspability.
- Answers from the **saved** observation's depth frame and camera pose — never advances physics or re-renders.
- `points` are downsampled uniformly within the region (stride chosen to stay ≤ 16).
- Own budget `depth_queries` (default 40); exhausted → `outcome: "rejected"`, reason `depth_query_budget_exhausted`.
- Registered only when the observation profile declares depth; the event `depth_query` (with outcome + region) is recorded in `decisions.jsonl`.

### Briefing (pre-planning knowledge)

- Additive handshake field `briefing` and a `get_briefing()` MCP tool (always registered).
- Content is declared by the environment: robot specs (arm, gripper type, control rate, actuation characteristics), action principle (bounded deltas, steps-per-act, realized rates, hold semantics), scene notes (frame, table height), camera descriptions.
- Advisory only — bounds and budgets remain mechanically enforced.

## Frozen v1 specifics (verified against the mock environment, Phase 0)

- **Protocol version string:** `pai-control-v1`.
- **Bounds defaults (mock profile):** `max_delta_pos_m = [0.05, 0.05, 0.05]` per axis; `max_delta_rot_rad = 0.35`; gripper mode `ratio` with tolerance `0.05`.
- **Default budgets:** 40 model actions, 600 native steps, 600 s wall clock (decision D-015).
- **`delta_quat` omission:** allowed for pure translations (hold orientation) — confirmed v1 decision.
- **Unit-quaternion check:** norm 1 ± 1e-3; out-of-norm actions are rejected, not normalized.
- **Rejection rule:** out-of-bounds/malformed actions are rejected with actionable feedback (includes the limit and received value) and consume no budget.

### `act` feedback schema (v1)

```jsonc
{
  "outcome": "completed" | "partial" | "rejected",
  "reason": null | "actionable string",
  "detail": null | "string",
  "step": 12,
  "arms": { "<arm_id>": { "completed": true, "ee_pos": [..], "ee_quat_wxyz": [..], "gripper_ratio": 0.0 } },
  "observation": { "step": 12, "cameras": {"<cam>": "observations/step_000012_<cam>.png"},
                   "cameras_b64": {..}, "proprio": {..}, "frame": "world" },
  "budgets": { "model_actions": {"used": n, "limit": m},
               "native_steps": {"used": n, "limit": m},
               "wall_seconds": {"elapsed": x, "limit": y} },
  "episode_ended": true   // present when the environment ended during this act
}
```

### Stop reasons (v1)

`finished_by_client` | `model_action_budget_exhausted` | `native_step_budget_exhausted` | `wall_clock_budget_exhausted` | `environment_ended` | `watchdog_timeout`

### Result artifact (v1): `pai-result-v1`

`result.json` contains: `identity`, `success`, `reason`, `stop_reason`, `client_reason`, `budgets`, `counts` (observe / act_accepted / act_rejected / status / finish), `telemetry` (`acts`, `mean_sim_ms`, `total_sim_ms`), `artifacts`, `started_at`, `ended_at`.
Additive observation/act fields (D-056/D-057): `observation_profile.depth_image` (optional bool; when enabled, `observe`/`act` attach `*_depth` RGB images) and `act.sim_ms`.

The optional diagnostic `proprio.contact_parts_during_action` lists robot parts that registered contact at a sensor sample within the last accepted action. An empty list means no sampled contact. Absence means unavailable. It carries no contacted body names and never replaces the endpoint reading `proprio.touching`. A transient finger event can support sliding contact. It cannot establish a sustained press, grasp or release. See D-120.

### Output directory contract (v1)

```
<out_dir>/result.json  decisions.jsonl  handshake.json  observations/step_NNNNNN_<camera>.png
```

Read each frame path from the event's `cameras` entry. The first render keeps the name above. If another observation at the same step produces different PNG bytes, its name is `step_NNNNNN_<camera>.<sha256>.png`. The digest covers the encoded PNG. This preserves earlier frames without changing the MCP message format.

## Open items (Phase 0)

- Exact numeric defaults for bounds per robot profile (Franka Panda first). → **Resolved for the mock profile (above); per-robot profiles arrive with each adapter.**
- Whether `delta_quat` may be omitted for pure translations (recommended: yes). → **Resolved: yes (v1).**
- Feedback schema field names (freeze with v1). → **Resolved (above).**
