# ICL Reference Protocol (Design)

The [22 Luna episodes](rollout-report.md) used no demonstrations. Selected recordings are evaluation evidence only. Keep them out of prompts and holdout selection.

Status: design draft. Text-step delivery ships first; the protocol is designed for all three formats up front.

## What ICL means here

Before/during an episode, the model receives **reference demonstrations in-context** (few-shot), enabling comparison against zero-shot runs on identical tasks. References are optional per run and per task — a configuration toggle.

## Reference formats (in delivery priority order)

1. **Text steps** (v1) — generated or curated textual instructions describing demonstrated actions.
2. **Video frames** (later) — sampled demonstration frames delivered as images.
3. **Trajectories** (later) — complete recorded action trajectories, packaged losslessly with per-environment validators (frame indices, finite vectors, unit quaternions, gripper semantics).

Formats are combinable (e.g., text + trajectory). Each format has a per-environment validator; the delivery mechanism is shared.

## Delivery rules

- References are delivered **once**, through `read_reference`, only after a successful first `observe`.
- Content is validated and **cached** before the episode starts; caches bind to the environment/task identity.
- Original demonstration numbers are never rewritten or re-scaled by the harness.
- `read_reference` availability is declared in the session handshake (reference digest).

## Text steps (v1 scope)

**Input:** demonstration video (offline) or manually written steps.

**Pipeline (offline, pre-episode):**

```
demo video ──(frame sampling)──> keyframes ──(VLM annotation pass, optional)──> text steps ──validate──> cache
                                      or manual curation ────────────────────────────┘
```

- Frame sampling rate is configurable (default 1 FPS), recorded in provenance.
- The optional annotation pass uses a text+image model call; it is read-only and audited.
- Validation: numbered steps, environment-specific camera requirements, image limits.
- Publication is atomic: a cache either exists completely or not at all.

**In v1 the harness validates and delivers; annotation generation is a convenience command, not a requirement.**

## Sources of demonstrations (per environment)

| Environment | Expected source |
|---|---|
| Custom MuJoCo | scripted expert policies or teleoperation (harness provides hooks; generation is out of v1 scope) |
| LIBERO | existing expert demos / released demonstration datasets |
| RoboDojo | bundled expert demonstrations |

## Comparability requirement

Zero-shot vs few-shot comparisons must differ **only** in reference configuration — same task, same seeds/init states, same prompts otherwise. The queue/run config must make this a one-line difference.

## Open items (Phase 1–2)

- Cache format and digest scheme (freeze with first implementation).
- Whether trajectory delivery includes full state history or actions only.
- Annotation prompt ownership: one shared prompt + per-environment addenda, or fully per-environment prompts (GPT-GEAR chose the latter; revisit).
