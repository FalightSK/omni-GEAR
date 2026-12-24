"""Episode session: the state machine between the MCP tools and the backend.

Responsibilities (per docs/architecture.md): request scheduling, budget
accounting, the observe-before-act rule, event emission through one shared
code path, and final result assembly. The session never sees environment
names — only the EpisodeBackend interface.

Frame rendering (numpy -> PNG) is injected at construction (`renderer`), so
the session stays rendering-agnostic while still persisting exactly what the
MCP tools return.
"""

from __future__ import annotations

import threading
import time
from collections.abc import Callable, Mapping
from dataclasses import dataclass
from typing import Any

from control import depthpro
from control.controller import ActionRejected, validate_action
from environments.backend import (
    CONTROL_PROTOCOL_VERSION,
    ArmProfile,
    ConfigError,
    ControlProfile,
    EpisodeBackend,
    Observation,
    ObservationProfile,
)
from recording.artifacts import RESULT_SCHEMA_VERSION, RecordingSink
from recording.events import EventEmitter, utc_now_iso

STOP_FINISHED_BY_CLIENT = "finished_by_client"
STOP_MODEL_ACTIONS = "model_action_budget_exhausted"
STOP_NATIVE_STEPS = "native_step_budget_exhausted"
STOP_WALL_CLOCK = "wall_clock_budget_exhausted"
STOP_ENV_ENDED = "environment_ended"
STOP_WATCHDOG = "watchdog_timeout"

Renderer = Callable[[dict[str, Any]], dict[str, bytes]]

MAX_DEPTH_REGION_AREA = 32 * 32  # v1.1 (D-019): bounded read_depth region cap


@dataclass(frozen=True)
class Budgets:
    model_actions: int
    native_steps: int
    wall_seconds: float
    depth_queries: int = 0

    def to_dict(self) -> dict[str, Any]:
        return {
            "model_actions": self.model_actions,
            "native_steps": self.native_steps,
            "wall_seconds": self.wall_seconds,
            "depth_queries": self.depth_queries,
        }


def profile_to_dict(profile: ControlProfile) -> dict[str, Any]:
    def arm_dict(a: ArmProfile) -> dict[str, Any]:
        return {
            "max_delta_pos_m": list(a.max_delta_pos_m),
            "max_delta_rot_rad": a.max_delta_rot_rad,
            "gripper": {"mode": a.gripper.mode, "tolerance": a.gripper.tolerance},
        }

    return {
        "arms": {a.arm_id: arm_dict(a) for a in profile.arms},
        "gripper_modes": sorted({a.gripper.mode for a in profile.arms}),
    }


def obs_profile_to_dict(profile: ObservationProfile) -> dict[str, Any]:
    return {
        "cameras": [{"name": c.name, "width": c.width, "height": c.height} for c in profile.cameras],
        "frame": profile.frame,
        "depth": profile.depth,
        "depth_image": profile.depth_image,
    }


class Session:
    def __init__(
        self,
        backend: EpisodeBackend,
        budgets: Budgets,
        emitter: EventEmitter,
        sink: RecordingSink | None = None,
        renderer: Renderer | None = None,
        briefing: Mapping[str, Any] | None = None,
        reference: Mapping[str, Any] | None = None,
        on_frames: Callable[[int, dict[str, bytes]], None] | None = None,
        on_live_rgb: Callable[[int, Mapping[str, Any]], None] | None = None,
        rgb_control: bool = False,
    ):
        self.backend = backend
        self.rgb_control = rgb_control
        if rgb_control and (backend.observation_profile.depth or backend.observation_profile.depth_image
                            or reference or briefing):
            raise ValueError("RGB control requires an isolated RGB observation profile")
        self.budgets = budgets
        self.emitter = emitter
        self.sink = sink
        self.renderer = renderer
        self.briefing = dict(briefing) if briefing else None
        if self.briefing is not None:
            # v1.3 (D-024): merge computed camera geometry (never hand-maintained)
            cam_params = backend.camera_parameters()
            if cam_params:
                scene = dict(self.briefing.get("scene") or {})
                scene["camera_parameters"] = cam_params
                self.briefing["scene"] = scene
        self.reference = dict(reference) if reference else None
        self._reference_delivered = False
        self.started_monotonic = time.monotonic()
        self.deadline_monotonic = self.started_monotonic + budgets.wall_seconds
        self.started_at_iso = utc_now_iso()

        self.active = True
        self.stop_reason: str | None = None
        self.last_observation: Observation | None = None
        self._ik_remaining = 24
        self._finish_lock = threading.Lock()
        self._action_lock = threading.Lock()
        self._aborting = threading.Event()
        self._frame_listeners: list[Callable[[int, dict[str, bytes]], None]] = (
            [on_frames] if on_frames is not None else []
        )
        self._live_rgb_cb = on_live_rgb
        if on_live_rgb is not None:
            self.backend.set_live_frame_callback(on_live_rgb)
        self._watchdog: Any = None
        self._sim_ms_samples: list[float] = []

        self.model_actions_used = 0
        self.native_steps_used = 0
        self.depth_queries_used = 0
        self.counts = {
            "observe": 0,
            "act_accepted": 0,
            "act_rejected": 0,
            "status": 0,
            "finish": 0,
            "depth_queries": 0,
        }

        self._emit_session_start()

    # -- handshake ----------------------------------------------------------
    def handshake_payload(self) -> dict[str, Any]:
        return {
            "protocol_version": "pai-control-v2" if self.rgb_control else CONTROL_PROTOCOL_VERSION,
            **({"sensing": {"mode": "L" if depthpro.enabled() else "G",
                            "method": "depthpro2_b" if depthpro.enabled() else "relative_ee_height",
                            "coordinate_frame": self.backend.observation_profile.frame,
                            "max_views": 1}} if self.rgb_control else {}),
            "identity": dict(self.backend.identity),
            "control_profile": profile_to_dict(self.backend.control_profile),
            "observation_profile": obs_profile_to_dict(self.backend.observation_profile),
            "budgets": self.budgets.to_dict(),
            "reference_digest": None,  # ICL arrives in Phase 2
            "briefing": self.briefing,  # v1.1 (D-020): robot spec + action principle
        }

    def _emit_session_start(self) -> None:
        handshake = self.handshake_payload()
        if self.sink is not None:
            self.sink.write_handshake(handshake)
        self.emitter.publish("session_start", {"handshake": handshake})

    # -- budget views --------------------------------------------------------
    def _wall_elapsed(self) -> float:
        return time.monotonic() - self.started_monotonic

    def _native_budget_ok(self) -> bool:
        """The native budget = min(ours, the env's own horizon) (D-047)."""
        if self.native_steps_used >= self.budgets.native_steps:
            return False
        rem = getattr(self.backend, "native_step_remaining", lambda: None)()
        return not (rem is not None and rem <= 0)

    def budgets_snapshot(self) -> dict[str, Any]:
        snap = {
            "model_actions": {"used": self.model_actions_used, "limit": self.budgets.model_actions},
            "native_steps": {"used": self.native_steps_used, "limit": self.budgets.native_steps},
            "wall_seconds": {"elapsed": round(self._wall_elapsed(), 3), "limit": self.budgets.wall_seconds},
            "depth_queries": {"used": self.depth_queries_used, "limit": self.budgets.depth_queries},
        }
        # D-047: the env's own horizon can end the episode before ours does
        env_rem = getattr(self.backend, "native_step_remaining", lambda: None)()
        if env_rem is not None:
            snap["native_steps"]["env_horizon_remaining"] = env_rem
        return snap

    # -- lifecycle / watchdog / live listeners -------------------------------
    def add_frame_listener(self, cb: Callable[[int, dict[str, bytes]], None]) -> None:
        self._frame_listeners.append(cb)

    def attach_watchdog(self, watchdog: Any) -> None:
        self._watchdog = watchdog

    def _touch_watchdog(self) -> None:
        if self._watchdog is not None:
            self._watchdog.touch()

    def abort(self, reason: str = STOP_WATCHDOG, detail: str | None = None) -> None:
        """Fail-closed termination invoked by watchdog or external cancellation."""
        self._aborting.set()
        # Let an already dispatched servo tick publish its receipt before taking
        # the final snapshot. Bound this wait so a hung backend cannot silence the watchdog.
        acquired = self._action_lock.acquire(timeout=2.0)
        try:
            self._finish(reason, client_reason=detail)
        finally:
            if acquired:
                self._action_lock.release()

    # -- observation pipeline ---------------------------------------------------
    def _capture(self, *, view_transform=None) -> tuple[Observation, dict[str, Any], dict[str, bytes]]:
        """Observe from the backend, persist frames, notify live listeners."""
        obs = self.backend.observe()
        if view_transform is not None:
            view_transform(obs)
        pngs: dict[str, bytes] = self.renderer(obs.frames) if self.renderer else {}
        saved: dict[str, dict[str, Any]] | None = None
        if self.sink is not None and pngs:
            saved = self.sink.save_observation(obs, pngs)
        if self._live_rgb_cb is not None and obs.frames:
            self._live_rgb_cb(obs.step, obs.frames)
        live_owner = getattr(self._live_rgb_cb, "__self__", None) if self._live_rgb_cb else None
        if pngs:
            for cb in list(self._frame_listeners):
                if live_owner is not None and getattr(cb, "__self__", None) is live_owner:
                    continue
                cb(obs.step, pngs)
        return obs, saved or {}, pngs

    # -- tools -----------------------------------------------------------------
    def observe(self, *, view_transform=None) -> dict[str, Any]:
        """Capture an observation without advancing simulation."""
        import base64

        self._touch_watchdog()
        obs, saved, pngs = self._capture(view_transform=view_transform)
        self.last_observation = obs
        self.counts["observe"] += 1
        self.emitter.publish(
            "observation",
            {"step": obs.step, "cameras": saved, "proprio": obs.proprio},
        )
        b64 = {name: base64.b64encode(data).decode("ascii") for name, data in pngs.items()} if pngs else {}
        return {
            "step": obs.step,
            "frame": self.backend.observation_profile.frame,
            "proprio": obs.proprio,
            "cameras": {name: info["file"] for name, info in saved.items()},
            "cameras_b64": b64,
        }

    def act(self, action: Mapping[str, Any]) -> dict[str, Any]:
        """Serialize an in-flight command and its receipt with watchdog finalization."""
        with self._action_lock:
            if self._aborting.is_set() and self.active:
                return self._reject("episode_ended", detail="termination pending")
            return self._act(action)

    def _act(self, action: Mapping[str, Any]) -> dict[str, Any]:
        import base64

        self._touch_watchdog()
        if not self.active:
            return self._reject("episode_ended", detail=f"episode already ended ({self.stop_reason})")
        if self.last_observation is None:
            return self._reject(
                "observe_first", detail="call observe before act — the model must look before it moves"
            )
        if time.monotonic() >= self.deadline_monotonic:
            self._finish(STOP_WALL_CLOCK)
            return self._reject(
                STOP_WALL_CLOCK, detail=f"wall-clock budget reached ({self.budgets.wall_seconds}s)"
            )

        profile = self.backend.control_profile
        current = self.last_observation.proprio.get("arms", {})
        try:
            targets = validate_action(action, profile, current)
        except ActionRejected as exc:
            return self._reject(exc.reason)

        if self.model_actions_used >= self.budgets.model_actions:
            self._finish(STOP_MODEL_ACTIONS)
            return self._reject(
                STOP_MODEL_ACTIONS, detail=f"model-action budget reached ({self.budgets.model_actions})"
            )
        if not self._native_budget_ok():
            self._finish(STOP_NATIVE_STEPS)
            return self._reject(
                STOP_NATIVE_STEPS, detail=f"native-step budget reached ({self.budgets.native_steps})"
            )

        t_sim = time.monotonic()
        bounded = getattr(self.backend, "execute_bounded", None)
        if bounded is None:
            result = self.backend.execute(targets)
        else:
            result = bounded(targets, self.budgets.native_steps - self.native_steps_used,
                             self.deadline_monotonic)
        sim_ms = round((time.monotonic() - t_sim) * 1000.0, 2)
        self._sim_ms_samples.append(sim_ms)
        self.model_actions_used += 1
        self.native_steps_used += result.native_steps
        self.counts["act_accepted"] += 1

        stop = self.backend.after_policy_action()
        if stop is not None:
            self._finish(stop)

        obs, saved, pngs = self._capture()
        self.last_observation = obs

        arms_feedback = {
            arm_id: {
                "completed": fb.completed,
                "ee_pos": list(fb.ee_pos),
                "ee_quat_wxyz": list(fb.ee_quat_wxyz),
                "gripper_ratio": fb.gripper_ratio,
            }
            for arm_id, fb in result.arms.items()
        }
        cameras_b64 = (
            {name: base64.b64encode(data).decode("ascii") for name, data in pngs.items()} if pngs else {}
        )

        feedback = {
            "outcome": "completed" if result.completed else "partial",
            "reason": None,
            "step": obs.step,
            "sim_ms": sim_ms,
            "arms": arms_feedback,
            "observation": {
                "step": obs.step,
                "cameras": {name: info["file"] for name, info in saved.items()},
                "proprio": obs.proprio,
                "frame": self.backend.observation_profile.frame,
                "cameras_b64": cameras_b64,
            },
            "budgets": self.budgets_snapshot(),
        }
        self.emitter.publish(
            "act_accepted",
            {
                "step": obs.step,
                "sim_ms": sim_ms,
                "action": {k: dict(v) for k, v in (action.get("arms") or {}).items()},
                "arms": arms_feedback,
                "outcome": feedback["outcome"],
                **({"contact_parts_during_action": obs.proprio["contact_parts_during_action"]}
                   if "contact_parts_during_action" in obs.proprio else {}),
                "cameras": saved,
                "budgets": self.budgets_snapshot(),
            },
        )

        if self.backend.ended():
            self._finish(STOP_ENV_ENDED)
        if not self.active:
            feedback["episode_ended"] = True
        return feedback

    def status(self) -> dict[str, Any]:
        self._touch_watchdog()
        self.counts["status"] += 1
        payload: dict[str, Any] = {
            "active": self.active,
            "stop_reason": self.stop_reason,
            "budgets": self.budgets_snapshot(),
            "handshake": self.handshake_payload(),
            "backend": dict(self.backend.status()),
        }
        if not self.active and self.sink is not None and self.sink.result_written:
            try:
                import json

                payload["result"] = json.loads(
                    (self.sink.out_dir / "result.json").read_text(encoding="utf-8")
                )
            except (OSError, ValueError):
                pass
        self.emitter.publish("status", {"active": self.active, "stop_reason": self.stop_reason})
        return payload

    def check_reachability(self, arm, target_xyz):
        if not self.active or time.monotonic() >= self.deadline_monotonic:
            return {"outcome": "episode_ended"}
        if self.last_observation is None:
            return {"outcome": "observe_first"}
        if (arm not in self.backend.control_profile.arm_ids
                or not isinstance(target_xyz, list) or len(target_xyz) != 3
                or any(type(v) not in (int, float) or not -10 <= v <= 10 for v in target_xyz)):
            return {"outcome": "invalid_target_or_arm"}
        if not self._ik_remaining:
            return {"outcome": "query_limit"}
        self._ik_remaining -= 1
        result = self.backend.check_reachability(arm, target_xyz)
        return {**result, "step": self.last_observation.step, "queries_left": self._ik_remaining}

    def read_depth(self, camera: str, region: Mapping[str, Any]) -> dict[str, Any]:
        """v1.1 (D-019): bounded depth query from the saved observation.

        Generic validation lives here; the environment-specific
        back-projection is the backend's `depth_query`.
        """
        self.counts["depth_queries"] += 1
        reject = self._depth_reject

        if not self.active:
            return reject("episode_ended", detail=f"episode already ended ({self.stop_reason})")
        if self.last_observation is None:
            return reject(
                "observe_first",
                detail="call observe before read_depth — queries answer from the saved observation",
            )
        if not self.backend.observation_profile.depth:
            return reject("depth_not_available", detail="this environment does not declare depth support")
        if not isinstance(camera, str) or camera not in self.backend.observation_profile.camera_names:
            return reject(
                "unknown_camera",
                detail=f"camera {camera!r} not in {list(self.backend.observation_profile.camera_names)}",
            )
        region = region or {}
        if not isinstance(region, Mapping):
            return reject("bad_region", detail="region must be an object with x0,y0,x1,y1 pixel ints")
        frame = next(c for c in self.backend.observation_profile.cameras if c.name == camera)
        keys = ("x0", "y0", "x1", "y1")
        if any(k not in region for k in keys):
            return reject("bad_region", detail=f"region needs int fields {list(keys)}")
        try:
            x0, y0, x1, y1 = (int(region[k]) for k in keys)
        except (TypeError, ValueError):
            return reject("bad_region", detail="region fields must be integers")
        if x1 < x0 or y1 < y0:
            return reject("bad_region", detail="region corners must satisfy x1>=x0 and y1>=y0")
        if x0 < 0 or y0 < 0 or x1 >= frame.width or y1 >= frame.height:
            return reject(
                "bad_region",
                detail=f"region must be inside the {frame.width}x{frame.height} image",
            )
        if (x1 - x0 + 1) * (y1 - y0 + 1) > MAX_DEPTH_REGION_AREA:
            return reject(
                "region_too_large",
                detail=f"region area exceeds the cap ({MAX_DEPTH_REGION_AREA} px); use a smaller window",
            )
        if self.depth_queries_used >= self.budgets.depth_queries:
            return reject(
                "depth_query_budget_exhausted",
                detail=f"depth-query budget reached ({self.budgets.depth_queries})",
            )

        self.depth_queries_used += 1
        try:
            payload = self.backend.depth_query(camera, {"x0": x0, "y0": y0, "x1": x1, "y1": y1})
        except NotImplementedError:
            return reject("depth_not_available", detail="backend lacks a depth_query implementation")
        except ConfigError as exc:
            return reject("depth_backend_error", detail=str(exc))
        payload.setdefault("outcome", "completed")
        payload.setdefault("reason", None)
        payload.setdefault("camera", camera)
        payload.setdefault("region", {"x0": x0, "y0": y0, "x1": x1, "y1": y1})
        # v1.2 (D-021): present the same 3D points relative to the end-effector
        # pose captured in the SAME saved observation — directly usable as act
        # deltas, no world->gripper mental math for the model.
        rel = self._rel_block(payload)
        if rel is not None:
            payload["rel"] = rel
        payload["step"] = self.last_observation.step if self.last_observation else 0
        payload["budgets"] = self.budgets_snapshot()
        self.emitter.publish(
            "depth_query",
            {
                "outcome": "completed",
                "camera": camera,
                "region": {"x0": x0, "y0": y0, "x1": x1, "y1": y1},
                "budgets": self.budgets_snapshot(),
            },
        )
        return payload

    def _rel_block(self, payload: Mapping[str, Any]) -> dict[str, Any] | None:
        """v1.2 (D-021): EE-relative companion values for a depth payload.

        The anchor is the end-effector position from the saved observation the
        depth answers from (frozen-frame semantics — same snapshot as the depth
        buffer and `camera_pose`). `ee_at_snapshot` lets the model detect
        staleness after acting (re-observe first). With one configured arm the
        fields are flat for easy consumption; `per_arm` keeps the shape
        forward-compatible for multi-arm sessions.
        """
        assert self.last_observation is not None  # callers guarantee this
        arms = (self.last_observation.proprio or {}).get("arms") or {}
        ee_arms: dict[str, list[float]] = {}
        for arm_id, p in arms.items():
            pos = (p or {}).get("ee_pos")
            if isinstance(pos, (list, tuple)) and len(pos) == 3:
                ee_arms[arm_id] = [float(v) for v in pos]
        if not ee_arms:
            return None

        def rel_to(ee: list[float], point: Any) -> list[float] | None:
            if not (isinstance(point, (list, tuple)) and len(point) == 3):
                return None
            return [round(float(point[i]) - ee[i], 6) for i in range(3)]

        per_arm = {
            arm_id: {
                "center_3d_rel_ee": rel_to(ee, payload.get("center_3d")),
                "closest_3d_rel_ee": rel_to(ee, payload.get("closest_3d")),
            }
            for arm_id, ee in ee_arms.items()
        }
        rel: dict[str, Any] = {
            "frame": "ee_snapshot",
            "ee_at_snapshot": ee_arms,
            "per_arm": per_arm,
        }
        if len(per_arm) == 1:
            arm_id = next(iter(per_arm))
            rel["arm"] = arm_id
            rel.update(per_arm[arm_id])
        return rel

    def read_reference(self) -> dict[str, Any]:
        """v1.3 (D-025): one-time delivery of the prevalidated reference package.

        Registered only when a reference is configured. The first call
        returns the package; later calls are rejected with
        `reference_already_delivered` and consume no budget.
        """
        if self.reference is None:
            return {
                "outcome": "rejected",
                "reason": "reference_not_configured",
                "detail": "this session was started without a reference package",
                "budgets": self.budgets_snapshot(),
            }
        if self._reference_delivered:
            payload = {
                "outcome": "rejected",
                "reason": "reference_already_delivered",
                "detail": "the reference package was already delivered once",
                "budgets": self.budgets_snapshot(),
            }
            self.emitter.publish("reference_delivered", {"outcome": "rejected"})
            return payload
        self._reference_delivered = True
        self.emitter.publish("reference_delivered", {"outcome": "completed"})
        return {
            "outcome": "completed",
            "reference": self.reference,
            "budgets": self.budgets_snapshot(),
        }

    def finish(self, reason: str | None = None) -> dict[str, Any]:
        self.counts["finish"] += 1
        if self.active:
            self._finish(STOP_FINISHED_BY_CLIENT, client_reason=reason)
        return {
            "ended": True,
            "stop_reason": self.stop_reason,
            "budgets": self.budgets_snapshot(),
        }

    # -- internals ---------------------------------------------------------------
    def _reject(self, reason: str, detail: str | None = None) -> dict[str, Any]:
        self.counts["act_rejected"] += 1
        payload = {
            "outcome": "rejected",
            "reason": reason,
            "detail": detail,
            "budgets": self.budgets_snapshot(),
        }
        self.emitter.publish(
            "act_rejected",
            {"reason": reason, "detail": detail, "budgets": self.budgets_snapshot()},
        )
        return payload

    def _depth_reject(self, reason: str, detail: str | None = None) -> dict[str, Any]:
        """Depth-query rejection: does NOT touch act_rejected counts."""
        payload = {
            "outcome": "rejected",
            "reason": reason,
            "detail": detail,
            "budgets": self.budgets_snapshot(),
        }
        self.emitter.publish(
            "depth_query",
            {"outcome": "rejected", "reason": reason, "detail": detail, "budgets": self.budgets_snapshot()},
        )
        return payload

    def _finish(self, stop_reason: str, client_reason: str | None = None) -> None:
        with self._finish_lock:
            if not self.active:
                return
            if self._watchdog is not None:
                self._watchdog.stop()
            backend_result = dict(self.backend.result())
            mean_sim_ms = (
                round(sum(self._sim_ms_samples) / len(self._sim_ms_samples), 2)
                if self._sim_ms_samples
                else None
            )
            result = {
                "schema_version": RESULT_SCHEMA_VERSION,
                "identity": dict(self.backend.identity),
                "success": bool(backend_result.get("success", False)),
                "reason": backend_result.get("reason", "unknown"),
                "stop_reason": stop_reason,
                "client_reason": client_reason,
                "budgets": self.budgets_snapshot(),
                "counts": dict(self.counts),
                "telemetry": {
                    "acts": len(self._sim_ms_samples),
                    "mean_sim_ms": mean_sim_ms,
                    "total_sim_ms": round(sum(self._sim_ms_samples), 2),
                },
                "started_at": self.started_at_iso,
                "ended_at": utc_now_iso(),
            }
            # the backend's scene diagnostics (scene_gt, NOT model feedback)
            # ride along into the recording
            for key, value in backend_result.items():
                if key not in ("success", "reason"):
                    result[key] = value
            if self.sink is not None:
                result["artifacts"] = self.sink.artifact_names()
                self.sink.write_result(result)
            self.stop_reason = stop_reason
            self.active = False
            self.emitter.publish("result", result)
