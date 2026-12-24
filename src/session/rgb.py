"""Model-facing v2 control. Bounded simulation feedback with optional offline fixtures."""

from __future__ import annotations

import hashlib
import math
import threading
import time
from copy import deepcopy
from dataclasses import dataclass

from control import depthpro
from control.geometry import estimate, image_xy, vertical_gap
from session.session import Session


@dataclass(frozen=True)
class FreeVolume:
    """Validated convex workspace, already eroded for tracking, stopping, tool and payload.

    Never populated by model arguments. The provider must account for other arms
    and invalidate this volume on any scene or calibration change.
    """

    low: tuple[float, float, float]
    high: tuple[float, float, float]
    step: int
    arm: str

    def contains(self, point):
        return len(point) == 3 and all(
            math.isfinite(a) and math.isfinite(b) and a <= x <= b
            for a, x, b in zip(self.low, point, self.high, strict=True)
        )


class ReviewedWorkspace:
    """Offline commissioning of one static, empty corridor from a reviewed RGB snapshot.

    An independent operator supplies the swept-volume margins, never the model.
    A direct action or contact invalidates the review for the rest of the episode.
    """

    def __init__(self, profile):
        self.verified = False
        self.revoked = False
        self.profile = profile
        if set(profile) != {"arm", "camera", "rgb_sha256", "low_m", "high_m", "margin_m"}:
            raise ValueError("Invalid workspace fields")
        margin = profile["margin_m"]
        low, high = profile["low_m"], profile["high_m"]
        if (not isinstance(profile["arm"], str) or not isinstance(profile["camera"], str)
                or type(margin) not in (int, float) or not 0 < margin < 1
                or len(low) != 3 or len(high) != 3
                or any(type(v) not in (int, float) or not -10 <= v <= 10 for v in [*low, *high])
                or any(b - a <= 2 * margin for a, b in zip(low, high, strict=True))):
            raise ValueError("Invalid workspace bounds")
        self.low = tuple(v + margin for v in low)
        self.high = tuple(v - margin for v in high)

    def __call__(self, arm, obs):
        if self.revoked or arm != self.profile["arm"] or "touching" not in obs.proprio:
            return None
        if obs.proprio.get("touching") or obs.proprio.get("contact_parts_during_action"):
            self.revoked = True
            return None
        if not self.verified:
            rgb = obs.frames.get(self.profile["camera"])
            if rgb is None or hashlib.sha256(rgb.tobytes()).hexdigest() != self.profile["rgb_sha256"]:
                self.revoked = True
                return None
            self.verified = True
        return FreeVolume(self.low, self.high, obs.step, arm)


class RGBControl:
    def __init__(self, session: Session, free_volume=None, *, camera_slide=False, wrist_view=False):
        if not session.rgb_control:
            raise ValueError("Requires an RGB-only v2 session")
        self.session = session
        if camera_slide and (free_volume is not None or session.backend.observation_profile.depth
                             or not callable(getattr(session.backend, "render_camera_slide", None))):
            raise ValueError("Camera slide requires an isolated RGB simulator without a workspace")
        self.camera_slide = camera_slide
        if wrist_view and (camera_slide or free_volume is not None):
            raise ValueError("Wrist inspection requires fixed external cameras and no fixture")
        self.wrist_view = wrist_view
        self.capture_step = None
        self.slide_count = 0
        self.free_volume = free_volume
        self.lock = threading.Lock()
        self.frame = None
        self.calibration = {}
        self._at_capture = {}
        self.captured = 0.
        self.session.counts.setdefault("rgb_measurements", 0)

    def _invalid(self, frame):
        if not self.session.active or time.monotonic() >= self.session.deadline_monotonic:
            return "episode_ended"
        if self.frame is None:
            return "observe_first"
        if (type(frame) is not int or frame != self.frame
                or self.session.last_observation.step != self.capture_step):
            return "stale_frame"
        return None

    def _snapshot(self, obs):
        self.capture_step = obs["step"]
        self.frame = (self.frame or 0) + 1 if self.camera_slide else self.capture_step
        self.captured = time.monotonic()
        self.calibration = deepcopy(self.session.backend.camera_parameters() or {})
        self._at_capture = deepcopy(self.calibration)
        proprio = obs["proprio"]
        # Never transmit simulator object names or ground-truth contact coordinates.
        return {"frame": self.frame, "axes": obs["frame"], "arms": proprio["arms"],
                "image_xy": {name: image_xy(self.calibration.get(name))
                             for name in obs.get("cameras_b64", {})},
                **({"wrist_views": {arm: arm + "_eye_in_hand" for arm in proprio["arms"]
                                    if arm + "_eye_in_hand" in self.calibration}} if self.wrist_view else {}),
                **({"view": "home", "simulation_step": self.capture_step} if self.camera_slide else {}),
                "contacts": sorted({c["part"] for c in proprio.get("touching", [])}),
                "during": proprio.get("contact_parts_during_action", []),
                "cameras_b64": obs.get("cameras_b64", {}),
                "budgets": self.session.budgets_snapshot()}

    def observe(self, *, frame=None, camera=None, right_mm=0, up_mm=0):
        with self.lock:
            if self._invalid(self.frame) == "episode_ended":
                return {"reason": "episode_ended"}
            moved = {}
            transform = None
            if camera is not None or right_mm or up_mm:
                if not self.camera_slide:
                    return {"reason": "camera_fixed"}
                reason = self._invalid(frame)
                if reason:
                    return {"reason": reason}
                if (not isinstance(camera, str) or camera not in self.calibration
                        or camera not in ("agentview", "birdview")
                        or any(type(x) is not int or abs(x) > 120 for x in (right_mm, up_mm))
                        or not 10 <= math.hypot(right_mm, up_mm) <= 120):
                    return {"reason": "invalid_camera_slide"}
                if self.slide_count >= 4:
                    return {"reason": "camera_slide_limit"}

                def transform(obs):
                    image, position = self.session.backend.render_camera_slide(camera, right_mm, up_mm)
                    if image.shape != obs.frames[camera].shape or image.dtype != obs.frames[camera].dtype:
                        raise ValueError("invalid_camera_image")
                    obs.frames[camera] = image
                    moved.update(camera=camera, right_mm=right_mm, up_mm=up_mm, pos=position)

            observation = (self.session.observe(view_transform=transform) if transform
                           else self.session.observe())
            out = self._snapshot(observation)
            if moved:
                out["view"] = "shifted"
                self.slide_count += 1
                self.calibration[camera]["pos"] = moved["pos"]
                self._at_capture = deepcopy(self.calibration)
                event = dict(moved, frame=self.frame, step=self.capture_step)
                self.session.emitter.publish("camera_slide", event)
            hs = self.session.handshake_payload()
            out["capabilities"] = {k: hs[k] for k in ("protocol_version", "control_profile", "sensing")}
            out["capabilities"]["views"] = list(self.calibration)
            if self.wrist_view:
                out["capabilities"]["wrist_view"] = True
            if self.camera_slide:
                out["capabilities"]["experimental_camera_slide"] = True
                out["camera_slide"] = dict(offset=moved or None, remaining=4-self.slide_count,
                                           step=self.capture_step, calibration=deepcopy(self.calibration))
            out["capabilities"]["reviewed_workspace"] = isinstance(self.free_volume, ReviewedWorkspace)
            out["capabilities"]["reach_configured"] = not getattr(self.free_volume, "revoked", False)
            return out

    def estimate_height(self, frame, arm, camera, target_height_mm=None, *, pixel=None, surface_pixel=None):
        with self.lock:
            reason = self._invalid(frame)
            used = self.session.counts["rgb_measurements"]
            if reason or used >= 24:
                return {"kind": "unavailable", "reason": reason or "query_limit"}
            if depthpro.enabled():
                request = dict(arm=arm, camera=camera, pixel=pixel, surface_pixel=surface_pixel)
                out = depthpro.sample_gap(self.session.last_observation, self.calibration, **request)
            else:
                request = dict(arm=arm, camera=camera, target_height_mm=target_height_mm)
                out = vertical_gap(self.session.last_observation, **request)
            out.update(frame=frame, remaining=23-used)
            self.session.counts["rgb_measurements"] += 1
            self.session.emitter.publish("rgb_measurement", {"height_query": request, "result": out})
            return out

    def estimate_position(self, frame, points):
        with self.lock:
            reason = self._invalid(frame)
            used = self.session.counts["rgb_measurements"]
            if reason or used >= 24:
                return {"kind": "unavailable", "reason": reason or "query_limit", "xyz": None}
            self.session.counts["rgb_measurements"] += 1
            out = estimate(self.calibration, points)
            if self._drifted():
                out = {"kind": "unavailable", "reason": "calibration_changed",
                       "metric_scale_validated": False, "xyz": None}
            out.update(frame=frame, mode="G", axes=self.session.backend.observation_profile.frame,
                       age_s=round(time.monotonic() - self.captured, 3), remaining=23-used)
            self.session.emitter.publish("rgb_measurement", {"points": points, "result": out})
            return out

    def _drifted(self):
        # Compare the observation's calibration to its capture snapshot, never hidden scene state.
        if self.calibration.keys() != self._at_capture.keys():
            return True
        for key, baseline in self._at_capture.items():
            current = self.calibration[key]
            if any(current.get(k) != baseline.get(k) for k in
                   ("width", "height", "fovy_deg", "image_right_world", "image_up_world")):
                return True
            try:
                if not math.dist(current["pos"], baseline["pos"]) <= .003000001:
                    return True
            except (KeyError, TypeError, ValueError):
                return True
        return False

    def _move(self, arms):
        result = self.session.act({"arms": arms})
        if "observation" not in result:
            return {"reason": result.get("reason", "rejected"), "outcome": "rejected"}
        return {**self._snapshot(result["observation"]), "outcome": result["outcome"],
                "ended": not self.session.active}

    def _wrist_move(self, arms):
        if len(arms) != 1:
            return {"reason": "one_inspection_arm_required"}
        arm, spec = next(iter(arms.items()))
        ids = self.session.backend.control_profile.arm_ids
        if arm not in ids or set(spec) != {"wrist_mm"}:
            return {"reason": "invalid_inspection_request"}
        xy = spec["wrist_mm"]
        if (not isinstance(xy, list) or len(xy) != 2
                or any(type(v) not in (float, int) or not -20 <= v <= 20 for v in xy)
                or not 1 <= math.hypot(*xy) <= 20):
            return {"reason": "invalid_wrist_offset"}
        camera = arm + "_eye_in_hand"
        view = self.calibration.get(camera)
        if not view or self._drifted():
            return {"reason": "wrist_calibration_unavailable"}
        try:
            right, up = view["image_right_world"], view["image_up_world"]
            if (len(right) != 3 or len(up) != 3 or not abs(math.hypot(*right)-1) < .003
                    or not abs(math.hypot(*up)-1) < .003
                    or not abs(sum(x*y for x, y in zip(right, up, strict=True))) < .003):
                raise ValueError
            delta = [(x*xy[0] + y*xy[1])/1000 for x, y in zip(right, up, strict=True)]
        except (KeyError, TypeError, ValueError):
            return {"reason": "wrist_calibration_unavailable"}
        commands = {key: {"delta_pos": delta if key == arm else [0., 0., 0.]} for key in ids}
        result = self._move(commands)
        result["inspection"] = {"camera": camera, "wrist_mm": xy, "requested_world_delta_m": delta}
        return result

    def act(self, frame, arms):
        with self.lock:
            reason = self._invalid(frame)
            if reason:
                return {"reason": reason}
            if self.wrist_view and isinstance(arms, dict) and any(
                    isinstance(v, dict) and "wrist_mm" in v for v in arms.values()):
                return self._wrist_move(arms)
            if isinstance(self.free_volume, ReviewedWorkspace):
                self.free_volume.revoked = True
            return self._move(arms)

    def reach(self, frame, arm, target_xyz, max_actions):
        with self.lock:
            reason = self._invalid(frame)
            if reason:
                return {"reason": reason}
            if (arm not in self.session.backend.control_profile.arm_ids
                    or type(max_actions) is not int or not 1 <= max_actions <= 12
                    or not isinstance(target_xyz, list) or len(target_xyz) != 3
                    or any(type(x) not in (int, float) or not -10 <= x <= 10 for x in target_xyz)):
                return {"reason": "invalid_request"}
            return self._track(arm, target_xyz, max_actions)

    def _track(self, arm, target, limit):
        session = self.session
        profile = session.backend.control_profile
        limits = profile.arm(arm).max_delta_pos_m
        start = session.model_actions_used
        last = {}
        previous = math.inf
        initial_contacts = None
        while True:
            obs = session.last_observation
            pose = obs.proprio["arms"][arm]["ee_pos"]
            residual = [goal - x for goal, x in zip(target, pose, strict=True)]
            distance = math.hypot(*residual)
            # Multiple collision points on the same pad can merge under load.
            # Compare the physical sensors that are active, not contact multiplicity.
            contacts = sorted({c["part"] for c in obs.proprio.get("touching", [])})
            if initial_contacts is None:
                initial_contacts = contacts
            used = session.model_actions_used - start
            if used and (contacts != initial_contacts or set(last["during"]) - set(initial_contacts)):
                reason = "contact_changed"
            elif self._invalid(self.frame):
                reason = self._invalid(self.frame)
            elif self._drifted():
                reason = "calibration_changed"
            elif distance <= .005:
                reason = "arrived"
            elif used >= limit or session.model_actions_used >= session.budgets.model_actions:
                reason = "action_limit"
            elif previous - distance < .0005:
                reason = "insufficient_progress"
            else:
                # Optional offline fixture only. Simulated travel uses measured step feedback.
                if self.free_volume is not None:
                    volume = self.free_volume(arm, obs)
                    if (not isinstance(volume, FreeVolume) or volume.step != obs.step or volume.arm != arm
                            or not volume.contains(pose) or not volume.contains(target)):
                        reason = "clearance_unverified"
                        break
                if session.backend.supports_reachability:
                    ik = session.check_reachability(arm, target)
                    if ik.get("reachable") is not True or ik.get("first_unconfirmed_xyz") is not None:
                        reason = "reachability_unverified"
                        break
                if not all(math.isfinite(cap) and cap > 0 for cap in limits):
                    reason = "unsupported_limits"
                    break
                # One straight segment. Recompute from feedback and preserve all grip commands.
                scale = max(1., *(abs(v) / cap for v, cap in zip(residual, limits, strict=True)))
                delta = [max(-cap, min(cap, v / scale)) for v, cap in zip(residual, limits, strict=True)]
                commands = {key: {"delta_pos": delta if key == arm else [0., 0., 0.]}
                            for key in profile.arm_ids}
                previous = distance
                last = self._move(commands)
                if last.get("outcome") != "rejected":
                    continue
                reason = last["reason"]
            break
        if isinstance(self.free_volume, ReviewedWorkspace) and used:
            self.free_volume.revoked = True
        receipt = {"reason": reason, "arm": arm, "target_xyz": target, "actual_xyz": pose,
                   "residual_xyz": residual, "actions": session.model_actions_used - start,
                   "contacts": contacts, "frame": self.frame}
        session.emitter.publish("reach_result", receipt)
        return {**last, **receipt, "budgets": session.budgets_snapshot()}
