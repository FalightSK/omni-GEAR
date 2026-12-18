"""Mock environment: deterministic, dependency-light stand-in for Phase 0.

Kinematic single-arm scene: the end-effector teleports to composed targets
(the controller already bounds them), a cube can be grasped when the gripper
closes within `grasp_radius_m`, and success is cube-within-tolerance of the
target. Cameras render small synthetic RGB frames (Pillow), so the whole
MCP/session/controller/recording loop is exercisable without a simulator.

This module is the ONLY place mock-specific logic lives; everything above it
talks to the EpisodeBackend interface.
"""

from __future__ import annotations

import hashlib
import random
from collections.abc import Mapping
from dataclasses import dataclass
from typing import Any

import numpy as np
from PIL import Image, ImageDraw

from control.pose import quat_mul, quat_normalize
from environments.backend import (
    CONTROL_PROTOCOL_VERSION,
    ArmFeedback,
    ArmTarget,
    CameraSpec,
    ConfigError,
    ControlProfile,
    EpisodeBackend,
    ExecutionResult,
    Observation,
    ObservationProfile,
)
from recording.frames import depth_to_rgb

# scene extent for the top-down camera projection (meters)
_XY_EXTENT = 0.6
_FLOOR_HALF = 0.6  # half-size of the floor square


@dataclass(frozen=True)
class MockTaskConfig:
    task: str
    ee_init: tuple[float, float, float]
    cube_init: tuple[float, float, float]
    target: tuple[float, float, float]
    tolerance_m: float
    grasp_radius_m: float
    grasp_gripper_at: float
    release_gripper_below: float
    init_jitter_m: float

    @staticmethod
    def from_task_cfg(cfg: Mapping[str, Any]) -> MockTaskConfig:
        def vec(key: str) -> tuple[float, float, float]:
            v = cfg.get(key)
            if not isinstance(v, (list, tuple)) or len(v) != 3:
                raise ConfigError(f"task.{key}: expected a 3-number list, got {v!r}")
            try:
                out = tuple(float(x) for x in v)
            except (TypeError, ValueError) as exc:
                raise ConfigError(f"task.{key}: expected numbers, got {v!r}") from exc
            if not all(np.isfinite(out)):  # type: ignore[arg-type]
                raise ConfigError(f"task.{key}: must be finite")
            return out  # type: ignore[return-value]

        tol = float(cfg.get("tolerance_m", 0.03))
        grasp = float(cfg.get("grasp_radius_m", 0.06))
        if tol <= 0 or grasp <= 0:
            raise ConfigError("task.tolerance_m / grasp_radius_m: must be positive")
        return MockTaskConfig(
            task=str(cfg.get("task", "mock_task")),
            ee_init=vec("ee_init"),
            cube_init=vec("cube_init"),
            target=vec("target"),
            tolerance_m=tol,
            grasp_radius_m=grasp,
            grasp_gripper_at=float(cfg.get("grasp_gripper_at", 0.9)),
            release_gripper_below=float(cfg.get("release_gripper_below", 0.5)),
            init_jitter_m=float(cfg.get("init_jitter_m", 0.0)),
        )


def _project(x: float, y: float, w: int, h: int) -> tuple[int, int]:
    """World XY -> pixel (top-down orthographic)."""
    px = int(round((x + _XY_EXTENT) / (2 * _XY_EXTENT) * (w - 1)))
    py = int(round((_XY_EXTENT - y) / (2 * _XY_EXTENT) * (h - 1)))
    return px, py


def _render_third_person(state: MockState, cam: CameraSpec) -> np.ndarray:
    img = Image.new("RGB", (cam.width, cam.height), (24, 24, 28))
    d = ImageDraw.Draw(img)
    # floor grid every 0.2 m
    for gx in np.arange(-_FLOOR_HALF, _FLOOR_HALF + 1e-9, 0.2):
        d.line([_project(float(gx), -_FLOOR_HALF, cam.width, cam.height),
                _project(float(gx), _FLOOR_HALF, cam.width, cam.height)], fill=(45, 45, 52))
        d.line([_project(-_FLOOR_HALF, float(gx), cam.width, cam.height),
                _project(_FLOOR_HALF, float(gx), cam.width, cam.height)], fill=(45, 45, 52))
    # target pad (green outline)
    r_px = max(3, int(round(state.cfg.tolerance_m / (2 * _XY_EXTENT) * cam.width)))
    tx, ty = _project(*state.target[:2], cam.width, cam.height)
    d.ellipse([tx - r_px * 2, ty - r_px * 2, tx + r_px * 2, ty + r_px * 2], outline=(60, 200, 90), width=2)
    # cube (red square) — cube z shown as brightness
    cx, cy = _project(*state.cube_pos[:2], cam.width, cam.height)
    s = max(3, int(cam.width * 0.03))
    lift = min(1.0, max(0.0, state.cube_pos[2] / 0.3))
    color = (int(200 + 55 * lift), 40, 40)
    d.rectangle([cx - s, cy - s, cx + s, cy + s], fill=color, outline=(120, 20, 20))
    # end-effector (blue cross)
    ex, ey = _project(*state.ee_pos[:2], cam.width, cam.height)
    arm_len = max(4, int(cam.width * 0.04))
    d.line([ex - arm_len, ey, ex + arm_len, ey], fill=(70, 130, 240), width=2)
    d.line([ex, ey - arm_len, ex, ey + arm_len], fill=(70, 130, 240), width=2)
    return np.asarray(img, dtype=np.uint8)


def _render_wrist(state: MockState, cam: CameraSpec) -> np.ndarray:
    """Wrist view: reticle; the cube appears when it is close to the gripper."""
    img = Image.new("RGB", (cam.width, cam.height), (16, 16, 20))
    d = ImageDraw.Draw(img)
    cx, cy = cam.width // 2, cam.height // 2
    d.ellipse([cx - 3, cy - 3, cx + 3, cy + 3], outline=(180, 180, 190))
    dist = float(np.linalg.norm(np.asarray(state.cube_pos[:2]) - np.asarray(state.ee_pos[:2])))
    if dist < 0.15:
        closeness = 1.0 - dist / 0.15
        r = max(4, int(cam.height * 0.4 * closeness))
        d.ellipse([cx - r, cy - r, cx + r, cy + r], outline=(200, 60, 60), width=2)
    # gripper state indicator (bottom bar): open = dark, closed = bright
    bar = int(cam.width * 0.6 * state.gripper_ratio)
    d.rectangle([cx - bar // 2, cam.height - 8, cx + bar // 2, cam.height - 4], fill=(120, 200, 120))
    return np.asarray(img, dtype=np.uint8)


class MockState:
    """Mutable kinematic state of the mock scene."""

    def __init__(self, cfg: MockTaskConfig, seed: int):
        rng = random.Random(seed)
        jit = cfg.init_jitter_m
        self.cfg = cfg
        self.ee_pos = list(cfg.ee_init)
        self.ee_quat = (1.0, 0.0, 0.0, 0.0)  # wxyz identity
        self.gripper_ratio = 0.0
        self.cube_pos = [c + rng.uniform(-jit, jit) for c in cfg.cube_init]
        self.target = list(cfg.target)
        self.attached = False
        self.grasp_offset = (0.0, 0.0, 0.0)
        self.native_steps = 0


class MockBackend(EpisodeBackend):
    """EpisodeBackend implementation for the mock scene."""

    def __init__(
        self,
        cfg: MockTaskConfig,
        control_profile: ControlProfile,
        observation_profile: ObservationProfile,
        seed: int,
    ):
        self.cfg = cfg
        self.control_profile = control_profile
        self.observation_profile = observation_profile
        self.identity = {
            "benchmark": "mock",
            "task": cfg.task,
            "episode": f"{cfg.task}@seed{seed}",
            "seed": seed,
            "protocol_version": CONTROL_PROTOCOL_VERSION,
        }
        self.state = MockState(cfg, seed)

    # -- EpisodeBackend ----------------------------------------------------
    def observe(self) -> Observation:
        st = self.state
        frames: dict[str, np.ndarray] = {}
        for cam in self.observation_profile.cameras:
            if cam.name == "third_person":
                frames[cam.name] = _render_third_person(st, cam)
            elif cam.name == "wrist":
                frames[cam.name] = _render_wrist(st, cam)
            else:  # pragma: no cover - registry restricts cameras
                frames[cam.name] = np.zeros((cam.height, cam.width, 3), dtype=np.uint8)
            if self.observation_profile.wants_depth_image(cam.name):
                if cam.name == "third_person":
                    xs = np.linspace(-_XY_EXTENT, _XY_EXTENT, cam.width)
                    ys = np.linspace(_XY_EXTENT, -_XY_EXTENT, cam.height)
                    gx, gy = np.meshgrid(xs, ys)
                    in_cube = (np.abs(gx - st.cube_pos[0]) <= 0.05) & (
                        np.abs(gy - st.cube_pos[1]) <= 0.05
                    )
                    surface_z = np.where(in_cube, st.cube_pos[2] + 0.05, 0.0)
                    depth_m = 1.0 - surface_z
                else:
                    depth_m = np.full(
                        (cam.height, cam.width), max(0.05, float(st.ee_pos[2])), dtype=np.float64
                    )
                    if (
                        abs(st.cube_pos[0] - st.ee_pos[0]) <= 0.12
                        and abs(st.cube_pos[1] - st.ee_pos[1]) <= 0.12
                    ):
                        cy, cx = cam.height // 2, cam.width // 2
                        r = max(2, min(cam.height, cam.width) // 8)
                        depth_m[cy - r : cy + r, cx - r : cx + r] = max(
                            0.02, float(st.ee_pos[2]) - (float(st.cube_pos[2]) + 0.05)
                        )
                frames[f"{cam.name}_depth"] = depth_to_rgb(depth_m)
        proprio = {
            "arms": {
                "robot0": {
                    "ee_pos": [round(v, 6) for v in st.ee_pos],
                    "ee_quat_wxyz": [round(v, 6) for v in st.ee_quat],
                    "gripper_ratio": round(st.gripper_ratio, 6),
                    "tilt_deg": 0.0,  # mock orientation is identity (vertical by construction)
                }
            },
            # v1.5 (D-036): the analytic mock does not simulate contact —
            # grasp attachment is radius-based
            "touching": [],
        }
        return Observation(step=st.native_steps, frames=frames, proprio=proprio)

    def execute(self, targets: Mapping[str, ArmTarget]) -> ExecutionResult:
        st = self.state
        st.native_steps += 1
        arm_results: dict[str, ArmFeedback] = {}
        for arm_id, t in targets.items():
            if arm_id != "robot0":  # pragma: no cover - single-arm mock
                arm_results[arm_id] = ArmFeedback(
                    arm_id, False, tuple(st.ee_pos), tuple(st.ee_quat), st.gripper_ratio
                )
                continue
            st.ee_pos = [t.pos[0], t.pos[1], t.pos[2]]
            st.ee_quat = quat_normalize(quat_mul(t.quat_wxyz, st.ee_quat)).tolist()
            if t.gripper is not None:
                st.gripper_ratio = float(min(1.0, max(0.0, t.gripper)))
                if st.gripper_ratio >= st.cfg.grasp_gripper_at and not st.attached:
                    gap = float(np.linalg.norm(np.asarray(st.cube_pos) - np.asarray(st.ee_pos)))
                    if gap <= st.cfg.grasp_radius_m:
                        st.attached = True
                        st.grasp_offset = tuple(np.asarray(st.cube_pos) - np.asarray(st.ee_pos))
                if st.attached and st.gripper_ratio < st.cfg.release_gripper_below:
                    st.attached = False
            if st.attached:
                st.cube_pos = list(np.asarray(st.ee_pos) + np.asarray(st.grasp_offset))
            arm_results[arm_id] = ArmFeedback(
                arm_id,
                completed=True,
                ee_pos=(round(st.ee_pos[0], 6), round(st.ee_pos[1], 6), round(st.ee_pos[2], 6)),
                ee_quat_wxyz=tuple(round(v, 6) for v in st.ee_quat),
                gripper_ratio=round(st.gripper_ratio, 6),
            )
        return ExecutionResult(completed=True, arms=arm_results, native_steps=1)

    def status(self) -> Mapping[str, Any]:
        st = self.state
        return {
            "cube_pos": [round(v, 6) for v in st.cube_pos],
            "target": [round(v, 6) for v in st.target],
            "attached": st.attached,
            "gripper_ratio": round(st.gripper_ratio, 6),
            "success": self.ended(),
        }

    def ended(self) -> bool:
        return self._success()

    def result(self) -> Mapping[str, Any]:
        if self._success():
            return {"success": True, "reason": "task_complete"}
        return {"success": False, "reason": "in_progress"}

    # -- v1.1 depth (D-019): analytic, exact by construction ------------------
    def depth_query(self, camera: str, region: dict[str, int]) -> dict[str, Any]:
        """Analytic depth for the mock scene (contract tests; see D-019).

        third_person is an orthographic top-down view: world x maps linearly to
        image columns, world y to rows (inverted). The "camera plane" is at
        height 1.0; the depth reading is 1.0 − surface_z, where the surface is
        the cube top inside the cube footprint and the floor (z=0) elsewhere.
        Back-projection inverts the same mapping exactly.
        """
        if camera not in self.observation_profile.camera_names:
            raise ConfigError(f"camera {camera!r} not available")
        st = self.state
        x0, y0, x1, y1 = region["x0"], region["y0"], region["x1"], region["y1"]

        def uv_to_xy(u: float, v: float) -> tuple[float, float]:
            cam = next(c for c in self.observation_profile.cameras if c.name == "third_person")
            return (u / max(1, cam.width - 1)) * 1.2 - 0.6, 0.6 - (v / max(1, cam.height - 1)) * 1.2

        def surface_z(x: float, y: float) -> float:
            if abs(x - st.cube_pos[0]) <= 0.05 and abs(y - st.cube_pos[1]) <= 0.05:
                return st.cube_pos[2] + 0.05
            return 0.0

        if camera == "third_person":
            xs = np.linspace(x0, x1, min(x1 - x0 + 1, 4))
            ys = np.linspace(y0, y1, min(y1 - y0 + 1, 4))
            points = []
            zvals = []
            for vv in ys:
                for uu in xs:
                    x, y = uv_to_xy(uu, vv)
                    z = surface_z(x, y)
                    depth = 1.0 - z
                    zvals.append(depth)
                    points.append(
                        {
                            "u": int(round(uu)),
                            "v": int(round(vv)),
                            "depth_m": round(depth, 6),
                            "xyz": [round(x, 6), round(y, 6), round(z, 6)],
                        }
                    )
            cx_ = (x0 + x1) / 2.0
            cy_ = (y0 + y1) / 2.0
            x_c, y_c = uv_to_xy(cx_, cy_)
            z_c = surface_z(x_c, y_c)
            # nearest surface in the region = min depth = max surface z
            closest = min(points, key=lambda p: p["depth_m"])
            on_cube = abs(x_c - st.cube_pos[0]) <= 0.05 and abs(y_c - st.cube_pos[1]) <= 0.05
            return {
                "depth_stats": {
                    "min_m": round(min(zvals), 6),
                    "max_m": round(max(zvals), 6),
                    "mean_m": round(float(np.mean(zvals)), 6),
                    "std_m": round(float(np.std(zvals)), 6),
                },
                "center_3d": [round(x_c, 6), round(y_c, 6), round(z_c, 6)],
                "closest_3d": list(closest["xyz"]),
                "center_on_robot": False,
                "center_geom": "cube" if on_cube else "floor",
                "closest_on_robot": False,
                "closest_geom": "cube" if closest["xyz"][2] > 0.0 else "floor",
                "points": points,
                "camera_pose": {
                    "pos": [0.0, 0.0, 1.0],
                    "quat_wxyz": [1.0, 0.0, 0.0, 0.0],
                    "model": "orthographic_analytic",
                },
                "model": "mock_analytic",
            }
        if camera == "wrist":
            depth = round(st.ee_pos[2], 6)
            return {
                "depth_stats": {"min_m": depth, "max_m": depth, "mean_m": depth, "std_m": 0.0},
                "center_3d": [round(st.ee_pos[0], 6), round(st.ee_pos[1], 6), 0.0],
                "closest_3d": [round(st.ee_pos[0], 6), round(st.ee_pos[1], 6), 0.0],
                "center_on_robot": False,
                "center_geom": "floor_below_gripper",
                "closest_on_robot": False,
                "closest_geom": "floor_below_gripper",
                "points": [
                    {
                        "u": 48,
                        "v": 48,
                        "depth_m": depth,
                        "xyz": [round(st.ee_pos[0], 6), round(st.ee_pos[1], 6), 0.0],
                    }
                ],
                "camera_pose": {
                    "pos": list(st.ee_pos),
                    "quat_wxyz": list(st.ee_quat),
                    "model": "analytic_wrist",
                },
                "model": "mock_analytic",
            }
        raise ConfigError(f"camera {camera!r} has no analytic depth model")

    # -- v1.3 (D-024): computed camera geometry for the briefing --------------
    def camera_parameters(self) -> dict[str, Any]:
        st = self.state
        return {
            "third_person": {
                "pos": [0.0, 0.0, 1.0],
                "image_right_world": [1.0, 0.0, 0.0],
                "image_up_world": [0.0, 1.0, 0.0],
                "fovy_deg": None,  # orthographic top-down
                "pose": "static orthographic top-down camera",
            },
            "wrist": {
                "pos": [round(v, 6) for v in st.ee_pos],
                "image_right_world": [1.0, 0.0, 0.0],
                "image_up_world": [0.0, 1.0, 0.0],
                "fovy_deg": None,
                "pose": "moves with the gripper; the position shown is at session start",
            },
        }

    # -- internals ----------------------------------------------------------
    def _success(self) -> bool:
        dist = float(np.linalg.norm(np.asarray(self.state.cube_pos) - np.asarray(self.state.target)))
        return dist <= self.cfg.tolerance_m

    def observation_digest(self) -> str:
        """Stable digest of the current observation (used by tests and audits)."""
        obs = self.observe()
        h = hashlib.sha256()
        for name in sorted(obs.frames):
            h.update(name.encode())
            h.update(obs.frames[name].tobytes())
        h.update(repr(sorted(obs.proprio["arms"]["robot0"].items())).encode())
        return h.hexdigest()
