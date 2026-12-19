# Architecture (Design)

## Adaptive execution

The opt-in `--policy adaptive` driver accepts either bounded `act` commands or goals tied to a live observation. A position goal names an arm, a world displacement in meters, an optional current image region and a maximum number of actions. The driver checks remaining budget, measured height and motion progress before continuing. Cancellation invalidates the current observation. The next plan requires a fresh view. See [the policy](../src/driver/adaptive.py) and [execution plan](plan.md#persistent-goal).

The robot receives bounded deltas for every accepted action. The additional choices live inside the driver. They do not change the MCP contract.

```mermaid
flowchart LR
    Camera[Live images, depth and arm pose] --> Model[Model selects a goal]
    Model --> Check{Evidence fits the goal?}
    Check -->|yes| Act[One bounded MCP act]
    Act --> Monitor{Fresh measurements}
    Monitor -->|progress| Check
    Monitor -->|slip, shift or completion| Model
    Check -->|conflict| Model
    Check -->|no safe action left| Stop[Stop]
    Act -->|native end| Report[Evaluator records outcome]
```

For a single arm, `inspect_scene` separates the initial pickup strategy (`pick`) from the final placement relation (`place`). The model can request a rim pinch, a label inspection, a solid top grasp or a side approach. It specifies a level destination, an incline, a container or a stack. The optional `under_source` clue describes only the initial support. During `manipulate` a contradiction returns control before contact. If two small objects look alike, a new decision can authorize an explicit stack or change the destination. [D-090](decisions.md#d-090---separate-pickup-geometry-from-final-placement) records the change to the model tools.

For a spatial selection, the driver lists the visible bracketing relations. The model chooses a relation and independently chooses the final destination. A landmark may serve either role. The level placement menu excludes raised rings, slopes and known occlusions. Missing depth is never proof of a viable landing. The normal checks still apply before motion. A malformed adaptive call consumes tokens and issues no movement. The next model request receives a brief error while the original response stays in the recording. See [D-091](decisions.md#d-091---validate-spatial-choices-before-contact).

After a survey the model can switch to direct control. The full editor stays available. If the step, labeled regions and admissible choices still agree, `resume_selection` returns once to the short menu without moving or taking a new measurement. The model must choose the object and destination again. [D-092](decisions.md#d-092---keep-direct-control-consistent-with-the-completed-survey) describes expiry.

The adaptive paired prompt also describes [visible outlines](decisions.md#d-100---describe-outlines-before-drawing-region-labels). It measures the unmarked camera image before any annotation. A shape hint can distinguish landmarks from nearby patches. The instruction and the role of each patch are still interpreted by the model.

For one pick in the two-hand menu, the model [declares the relation before selecting a motion](decisions.md#d-099---separate-a-single-object-rule-from-authorization-to-move). The first call, `select_one`, cannot move either arm. The following request allows a compatible `manipulate` call or a stop. A direct command cannot override the declared rule during confirmation. The driver checks the chosen plan again before any depth probe or motion. A fresh observation ends that temporary commitment. It can select any current overhead letter as a visual reference. The [color check](decisions.md#d-097---check-the-declared-relation-before-moving-one-hand) compares the source with that letter and the destination with the source. It uses only saturated patches in the current camera images. The circular hue distance uses a 256-unit scale. Gaps of at most 10 support a match, gaps of at least 24 support a difference and the interval between them is inconclusive. An inconclusive reading cannot confirm a declared constraint. The model chooses again after a rejection. A wrong or unrestricted declaration can still lead to an incorrect selection.

If an initial two-hand assignment fails a reach or separation check, the planner records [the specific rejection](decisions.md#d-096---return-to-the-current-choices-after-a-reach-rejection). The model can select another plan immediately or inspect the scene first. Returning from inspection requires an unchanged scene, matching region labels, empty hands and no active safety stop. The planner never exchanges the destinations on the model's behalf.

If the first survey finds no graspable rim, [a second edge search](decisions.md#d-093---recover-a-missing-rim-and-recheck-obstructed-transport) can add letters to the same frame. The driver checks each addition with depth. The [rim check](verification-31.md#checking-the-grasp-before-the-destination) removes a resolved flat or low patch from the proposed rim grasp only when its measurement lacks a usable inner wall. The same patch can still be a landmark or destination.

An obstructed carrying route can trigger an empty-hand retreat, which invalidates every previous letter. On a level placement, the focused menu excludes a narrow flat detail touching a substantially wider patch at the same measured elevation. The model can still inspect either patch in direct mode. Proximity and height cannot identify a semantic destination.

The [support tracker](decisions.md#d-098---check-the-visible-footprint-of-a-tracked-support) compares camera, shade, width, height and projected area. A missing or ambiguous match when the load is lifted blocks transport. The controller never resolves a tie by assuming the nearest patch is correct.

When a delivery stops with both hands loaded, [the current wrist views](decisions.md#d-094---separate-wrist-evidence-from-overhead-destinations) show what each hand holds. Only overhead regions carry destination labels. The model can use `place_held` to assign a different current support to each load. The driver validates the entire assignment and both grip readings before it spends depth queries on the new targets. It checks the new routes before carrying either load.

For a side pinch, [nearby raised surfaces](decisions.md#d-095---rotate-side-entry-away-from-a-measured-flank) can change the direction of the wrist tilt before descent. The contact point still comes from the chosen object's measured geometry. A retreat before contact can trigger [a location check](verification-31.md#remembering-the-place-without-reusing-a-command). The previous region can suggest which new label to inspect. It never authorizes a motion in a new observation.

| Component | Responsibility |
|---|---|
| [Dialogue](../src/driver/dialogue.py) | Show current options, let the model select roles and order, and expose direct control on request. A one-hand instruction leaves the other arm idle. |
| [Program](../src/driver/program.py) and [skills](../src/driver/skills.py) | Check which hand holds each item. Using a moved object as a support requires releasing and remeasuring it before the next placement. Two picks before either release allow simultaneous motion. |
| [Planning](../src/driver/planning.py) | Check pose, arm clearance, motion bounds and visible obstacles. For short relative moves, compare direct motion, a lift and local detours. During a transfer, measure the corridor and adjust carry height or stop. |
| [Monitor](../src/driver/monitor.py) | Keep dated evidence about grip, motion, visibility, release and support. Contradicted grip or a moving support can interrupt transport. |
| [Receipts](../src/driver/receipts.py) and [comparison](../src/driver/comparison.py) | Reconcile recorded model calls, accepted movements and evaluator-only results. These modules do not feed identities or scoring data to the model. |

For a side grasp the driver can use two initial depth patches to choose where to move the empty hand. After that movement, the model must select the object and receiving surface on a new frame. For two loaded hands, a displaced destination requires a new model assignment. The driver rechecks grip, reach and separation, then resumes placement without closing again. An uncertain observation is recorded as such.

The program editor currently supports one pick and place per participating arm in a proposal. The model can instead request direct bounded actions. The selection menu is finite, the visual index can miss objects and path checks cover only observed geometry. These are simulator capabilities. They do not certify safe motion on hardware. See the [comparison protocol](verification-31.md).

## Assisted execution

The model infers the requested object's identity from the instruction and camera views. The driver uses measured depth to check the proposed location, select a feasible grasp and monitor motion. A successful lift supports carrying an object. It cannot identify the object. The simulator alone evaluates the native task goal. See [D-069](decisions.md#d-069---observe-the-scene-without-supplying-the-answer).

For one arm, preparation uses a front view. Selection uses an overhead map paired with labeled crops. The driver can add a wrist close-up, check front projections against depth or clear an obstructed view once. Moving the camera expires the previous letters. A narrow neck between silhouettes can split a region into two candidates. Their depth windows stay on opposite sides of the boundary. A change in window size must preserve the original aim.

The driver carries the [operating height](control-contract.md#operating-height) into compact requests with the live images. On a raised support it can compare two centered windows and show magnified context below the source. Depth agreement identifies a shape. The model must still verify the requested support from the image. A blocked selection gets a bounded review. Repeating an unsupported choice stops the episode.

For a top-down transfer into a container, similar package widths or thicknesses can trigger one wrist close-up before selection. The view may show a rival. Its label is associated with a fresh region only if the correspondence is unique. The driver rechecks unusually small container rims at a wider scale before moving toward the source. If contact interrupts approach, a restart must leave room to withdraw. See [D-076](decisions.md#d-076---check-labels-and-partial-container-walls-before-approach).

Repeated texture can supply one additional image region when an outline merges with a nearby edge. A depression can also contain two different rims. For a [recessed rim](control-contract.md#recessed-rims), the driver compares the inner wall in two depth windows and checks room for the open fingers. It retains the outer height for clearance.

If texture matches only after light smoothing, the original patches must also show local agreement. Before selection, a partially obscured raised surface can trigger one inspection away from its visible center when another patch shares its texture. A solitary obstruction waits for the model's choice. The new view replaces all prior letters. Both competitors receive fresh front projections where supported by the new measurements. [Tilted rims](control-contract.md#tilted-rims) need a consistent slope and sufficient finger clearance. For a blocked approach, the driver estimates how many bounded translations it would take to return to the last clear view.

The driver verifies lift through wrist appearance or paired depth readings. The initial lift can use up to three vertical segments. A third segment requires a rim, partial rise evidence and remaining action and depth budgets. Partial evidence alone never authorizes lateral travel. During an already supported carry a change in grip permits one separate vertical recheck. A lost grip stops transport. Shorter carries of low objects require coverage of the projected path. Missing or obstructed samples retain the usual clearance. These are simulation checks and do not certify collision avoidance on hardware.

The LIBERO adapter converts the wrist orientation into the contract's tool frame and normalizes finger separation using the robot's own joint limits. Its [calibration test](testing.md#libero-orientation-calibration) compares commanded world rotations with the physical wrist camera. Reaching the requested wrist pose alone does not end an explicit close command.

For two compatible arms, the model pairs each wrist's source letter with an overhead destination and chooses an arrangement. Independent placements use two measured supports or two separated points on a common support. The [driver](../src/driver/coordinated.py) checks path separation and waits for grip readings to settle. A wrist depth patch must rise with the hand. A stationary pad of the same color fails this check. The driver sends bounded MCP actions and uses a sliding image window. The transcript preserves observations, actions and per-request usage.

With four usable views, the first assisted request offers a paired choice, inspection or finish. The model still decides what to move and where. An inspection refreshes the labels and makes the full control interface available. The driver rejects calls outside the current request's tool list. Few-shot references and minimal control keep their usual interfaces. See [D-083](decisions.md#d-083---ask-for-a-paired-visual-decision-before-manual-localization).

For an [ordered stack](testing.md#step-23-box-on-box-protocol), the model names the base first. The [stacking driver](../src/driver/stacking.py) withdraws the first hand and measures the released base again before closing the second hand. To place the upper object, it estimates the grip offset along the fingers and projects the bottom edge into the planned wrist orientation. A small tilt changes both the lateral aim and the clearance needed to avoid pushing the base. These estimates assume a visible, box-like load and a top-down approach. See [D-081](decisions.md#d-081---verify-a-grasp-by-observing-a-moving-surface) and [D-082](decisions.md#d-082---separate-ordered-stacking-from-parallel-placement).

The [T701-HT sorting evaluator](testing.md#step-20-sorting-protocol) scores both lifts, gripper opening and sustained support on matching pads. During settling, each hold consumes one action. The evaluator keeps object identities, target geometry and contacts private. The driver receives the normal terminal signal. See [D-079](decisions.md#d-079---check-support-after-two-arm-release).

Status: **implemented through contract v1.5** — LIBERO single-arm, custom dual-arm MuJoCo (`t701`), real-time substep `--live` viewer, HTTP sim bridge (`SimBridgeServer`/`RemoteBackend`), and OpenAI Platform driver are shipped. Deviations from the original draft are recorded in `docs/decisions.md`.

## System topology

```mermaid
flowchart TB
    subgraph Clients["MCP clients (model side)"]
        A["Any MCP-capable client<br/>(Claude / Codex / Orca subagent)"]
        B["Built-in driver agent<br/>(wraps any text+image chat API;<br/>local model backends later)"]
    end

    subgraph Harness["Harness core - tool env (conda pai), Windows host"]
        H["MCP Server + Session<br/>observe · act · status · finish · read_reference<br/>versioned handshake · bounded budgets · episode state"]
        C["Bounded delta-EE servo controller<br/>(per-arm, config-driven gripper modes<br/>see docs/control-contract.md)"]
        R["Recording and live events<br/>result.json · episode.mp4 · observations/ · decisions.jsonl"]
        V["Live viewer (--live)<br/>MJPEG video + SSE decision feed + bundled HTML page"]
        I["ICL references<br/>validate · cache · deliver once<br/>(text steps, then video, then trajectories<br/>see docs/icl-protocol.md)"]
        H --> C
        H --> R
        R --> V
        H --> I
    end

    subgraph Sim["Sim side - WSL2 (each simulator its own interpreter)"]
        E["Environment adapters (pluggable backend interface)<br/>LIBERO (single-arm) · T701 custom MuJoCo (dual-arm reBot-Arm-T701-HT)<br/>Mock (Windows unit/e2e) · RemoteBackend (HTTP bridge + /live_frames)"]
    end

    A -->|"MCP"| H
    B -->|"MCP (client)"| H
    C -->|"host-portable HTTP/WS bridge"| E
    E -->|"observations and execution feedback"| H
```

Exposed as: CLI (first) → headless service REST/WS (later).
Runs on: Windows host (tool env, conda) + WSL2 (sim envs) → Docker.

## Process worlds

Following the two-interpreter pattern proven by GPT-GEAR:

| World | Where | Purpose |
|---|---|---|
| **Tool side** | Windows host, conda env `pai` | MCP server, session, controller, CLI/service, driver agent, ICL pipeline |
| **Sim side** | WSL2 (or Windows for plain MuJoCo) | The environment's own interpreter and dependencies; native env stays unmodified |

They communicate over a host-portable channel (localhost HTTP/WS first; Unix sockets ruled out by the Windows boundary). The Session never imports simulator code; adapters declare identity, capabilities, and callbacks.

## MCP tools (model-facing surface)

| Tool | Purpose | Availability |
|---|---|---|
| `observe` | Current observation (camera RGB, proprioception) without advancing simulation | Always |
| `act` | Execute a bounded delta action from the latest observation; returns feedback + new observation | Always |
| `status` | Query session state, budgets, and final results | Always |
| `finish` | End model control; the environment still judges success | Always |
| `read_reference` | One-time in-context delivery of reference material (text steps first; frames/trajectories later) | When references are configured |
| `read_depth` | Bounded-region depth query: back-projected world 3D + stats from the saved observation (v1.4: `rel.*_rel_ee` gripper-relative values + `on_robot`/geom self-observation flags) | Always registered; the Session rejects with `depth_not_available` unless the profile declares depth |
| `get_briefing` | Robot spec + action principle briefing, incl. computed camera parameters (v1.1, D-020; v1.3, D-024) | Always |

Design rules carried over from the reference project, because they are correct for any practical stack:

- The model only ever sees the tool surface; sim state is never exposed except through observations.
- `act` requires a current observation — the model must look before it moves.
- References are delivered once, after a successful first `observe`.
- Every tool call is auditable (parameter digests, timing) for post-episode analysis.
- Malformed or out-of-bounds actions are rejected with actionable feedback, never clamped silently.

## Observability

Every episode is recorded; LLM-driven episodes are additionally watchable live. The full strategy lives in [testing.md](testing.md).

```mermaid
flowchart LR
    H["MCP server / Session<br/>(sees every tool call)"] -->|"one shared code path"| J["decisions.jsonl<br/>tool-call events: params, feedback,<br/>budget, frame link, timing"]
    H --> F["camera frames"]
    F --> O["observations/"]
    F --> MP4["episode.mp4"]
    J --> V["live viewer (--live)<br/>MJPEG + SSE + HTML page"]
    J --> RP["replay UI (Phase 4)<br/>scrub by step index"]
    MP4 --> RP
    J --> WD["watchdog + monitor analyst<br/>see testing.md"]
```

Key properties:

- `decisions.jsonl` is written **by the MCP server**, not by whichever client is driving — recording is identical for the built-in driver, an Orca subagent, or Claude.
- Recording and the live event feed share **one code path**, so live and post-hoc views cannot disagree.
- Live video (`--live`) streams real-time physics substeps directly via `on_live_rgb` (and `GET /live_frames` NDJSON across `SimBridgeServer` ↔ `RemoteBackend`) to `/video/<cam>` (`multipart/x-mixed-replace` with `TCP_NODELAY`), with `/snapshot/<cam>` thumbnails and `/select?cam=` switching.
- The video stays clean (no burned-in overlay); the viewer syncs decisions to frames **by step index**.

## Planned module layout

```
src/
├── server/          # MCP server, tool schemas, capability handshake, delivery
├── session/         # episode state, request scheduling, budgets, results
├── control/         # bounded delta-EE servo controller, per-arm profiles
├── driver/          # built-in agent: chat-API provider adapters → MCP client loop
├── environments/    # backend interface + adapters (mock, libero, t701, remote_backend)
├── references/      # ICL validation, caching, delivery (text → video → trajectory)
├── recording/       # episode video, observations, decision events (decisions.jsonl), live viewer (--live)
└── cli/             # command-line entry points (service wrapper comes later)
configs/              # per-task and per-environment configuration
docs/                # this documentation
```

## Environment adapter interface (draft)

Each adapter must provide, without the Session knowing environment specifics:

- `identity` — benchmark/task/episode identification
- `control_profile` — arms, bounds, gripper mode, budget units (the handshake material)
- `observation_profile` — cameras, modalities, frames, calibration
- `observe()` / `execute()` / `status()` / `ended()` / `result()` — native calls and result conversion
- optional `after_policy_action()` — budget callbacks (e.g., model-action limits)

The installed [T701-HT backend](../src/environments/t701/backend.py) loads the robot assets, camera settings and control limits from [configuration](../configs/environments/t701.yaml). Its task YAML specifies the scene parameters. The backend builds the geometry and evaluates tray placement, matching pads or ordered stacking. The [stack evaluator](../src/environments/t701/stack.py) keeps contact identities and timing private. Early interference with the upper box invalidates the episode even if the final image looks correct.

## Capability handshake

Each session opens with a versioned exchange binding: protocol version, control profile digest, observation profile, reference digest. Mismatches reject the session immediately. The contract itself lives in `docs/control-contract.md`.

## Open design questions

1. ~~Config format~~ — **resolved**: YAML per task/environment (D-001/D-015).
2. Measure the effect of the sliding image window on recovery quality and cost.
3. ~~Default episode budgets~~ — **resolved** (D-015: 40/600/600 mock; 80/1000/900 libero).
4. Whether the sim-side bridge is a thin HTTP shim per adapter or one shared bridge process — deferred to Phase 4 (single-world WSL2 per D-016 in the interim).
5. Observation history depth retained for `observe` callbacks — open (historical retrieval is a GPT-GEAR-inspired future addition).
