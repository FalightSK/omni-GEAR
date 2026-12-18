"""Isaac Sim omnitec-bot adapter over ROS 2, implementing EpisodeBackend.

omni-GEAR never imports Isaac Sim. The simulation runs as its own process
(``scripts/omnitec_stack_env.py`` in the GPT-Gear-IsaacSim workspace) and the
two sides exchange only ROS 2 topics under one namespace (default
``/omnitec_bot``):

    to sim     joint_command (JointState position targets), task/reset (Int32 seed)
    from sim   joint_states, clock, {scene_camera,left_arm,right_arm}/{image_raw,camera_info},
               task/object_poses (scoring only), task/scene, task/reset_done

The topic contract, layouts, success geometry, URDF kinematics and the ROS
client are imported from that workspace (``gptgear_isaacsim.layout``,
``.kinematics``, ``.ros_client``) so both harnesses drive the same scene the
same way. Its GPT-GEAR adapter (``native.py``) is not used.

With ``observation.depth`` enabled, the sim must also publish depth (``omnitec_stack_env.py
--depth``): ``<camera>/depth`` 32FC1 metres, back-projected here with each camera's ``camera_info``
intrinsics and its pose at capture time (wrist cameras from forward kinematics).

One ``execute`` is one native step: each moving arm's absolute target is
solved with IK on the URDF and published as joint position targets, then the
backend waits for the joints to settle (simulation time) and captures fresh
camera images. ``rclpy`` must be importable, so this backend runs in the ROS
Python (``/opt/ros/<distro>``), normally behind ``pai sim-serve``.
"""

from __future__ import annotations

import importlib
import math
import os
import sys
import time
from collections.abc import Callable, Mapping
from pathlib import Path
from types import ModuleType
from typing import Any

import numpy as np

from environments.backend import (
    ArmFeedback,
    ArmTarget,
    ConfigError,
    ControlProfile,
    EpisodeBackend,
    ExecutionResult,
    Observation,
    ObservationProfile,
)
from environments.t701.backend import _fg_metrics
from recording.frames import depth_to_rgb

ROOT_ENV = "GPT_GEAR_ISAACSIM_ROOT"

# The USD wrist camera prim sits on <arm>_arm_camera_link, rotated 180 deg about X and 1 mm out
# (scripts/omnitec_stack_env.py); the camera uses the GL convention (-Z forward, +Y up).
_WRIST_MOUNT = np.diag([1.0, -1.0, -1.0, 1.0])
_WRIST_MOUNT[2, 3] = 0.001


def resolve_root(configured: str | os.PathLike[str] | None) -> Path:
    """GPT-Gear-IsaacSim workspace: $GPT_GEAR_ISAACSIM_ROOT, else the configured path."""
    raw = os.environ.get(ROOT_ENV) or configured
    if not raw:
        raise ConfigError(f"isaacsim_root is not configured (set it in the env config or ${ROOT_ENV})")
    root = Path(raw).expanduser().resolve()
    if not (root / "gptgear_isaacsim" / "layout.py").is_file():
        raise ConfigError(f"not a GPT-Gear-IsaacSim workspace (no gptgear_isaacsim/layout.py): {root}")
    return root


def load_adapter_module(root: Path, name: str) -> ModuleType:
    """Import ``gptgear_isaacsim.<name>`` from the workspace (layout, kinematics, ros_client)."""
    if str(root) not in sys.path:
        sys.path.insert(0, str(root))
    module = importlib.import_module(f"gptgear_isaacsim.{name}")
    found = Path(module.__file__ or "").resolve()
    if root not in found.parents:
        raise ConfigError(f"gptgear_isaacsim.{name} was imported from {found}, not from {root}")
    return module


def _quat_from_mat(m: np.ndarray) -> np.ndarray:
    """Rotation matrix -> unit quaternion wxyz with w >= 0."""
    t = float(np.trace(m))
    if t > 0:
        s = 2.0 * math.sqrt(t + 1.0)
        q = np.array([0.25 * s, (m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s])
    else:
        i = int(np.argmax(np.diag(m)))
        j, k = (i + 1) % 3, (i + 2) % 3
        s = 2.0 * math.sqrt(max(1.0 + m[i, i] - m[j, j] - m[k, k], 1e-12))
        q = np.zeros(4)
        q[0] = (m[k, j] - m[j, k]) / s
        q[1 + i] = 0.25 * s
        q[1 + j] = (m[j, i] + m[i, j]) / s
        q[1 + k] = (m[k, i] + m[i, k]) / s
    q /= np.linalg.norm(q)
    return q if q[0] >= 0 else -q


def _mat_from_quat(q: Any) -> np.ndarray:
    w, x, y, z = np.asarray(q, dtype=float) / max(float(np.linalg.norm(q)), 1e-12)
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


def _rot_z(angle: float) -> np.ndarray:
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def _rot_angle(a: np.ndarray, b: np.ndarray) -> float:
    c = (float(np.trace(a @ b.T)) - 1.0) / 2.0
    return float(math.acos(max(-1.0, min(1.0, c))))


def _resize(rgb: np.ndarray, width: int, height: int) -> np.ndarray:
    if rgb.shape[:2] == (height, width):
        return rgb
    from PIL import Image

    return np.asarray(Image.fromarray(rgb).resize((width, height), Image.BILINEAR))


def backproject(
    k: np.ndarray, pose_gl: np.ndarray, depth: np.ndarray, us: np.ndarray, vs: np.ndarray
) -> np.ndarray:
    """Pixels (u right, v down) with image-plane depth -> base-frame xyz; NaN where depth is not finite.

    ``k`` is the pinhole intrinsic matrix for this image size; ``pose_gl`` the camera pose in the GL
    convention (+X right, +Y up, looking along -Z).
    """
    z = depth[vs, us].astype(float)
    z = np.where(np.isfinite(z) & (z > 0), z, np.nan)
    x = (us + 0.5 - k[0, 2]) / k[0, 0] * z
    y = (vs + 0.5 - k[1, 2]) / k[1, 1] * z
    cam = np.stack([x, -y, -z], axis=-1)
    return pose_gl[:3, 3] + cam @ pose_gl[:3, :3].T


def _segment_distance(p: np.ndarray, a: np.ndarray, b: np.ndarray) -> float:
    ab = b - a
    t = float(np.clip(np.dot(p - a, ab) / max(float(np.dot(ab, ab)), 1e-12), 0.0, 1.0))
    return float(np.linalg.norm(p - (a + t * ab)))


def _resize_depth(depth: np.ndarray, width: int, height: int) -> np.ndarray:
    if depth.shape == (height, width):
        return depth
    from PIL import Image

    img = Image.fromarray(depth.astype(np.float32), mode="F")
    return np.asarray(img.resize((width, height), Image.NEAREST))


def _r(values: Any, nd: int = 6) -> list[float]:
    return [round(float(v), nd) for v in values]


class IsaacSimRosBackend(EpisodeBackend):
    """EpisodeBackend for the omnitec-bot Isaac Sim scenes, reached over ROS 2 topics."""

    def __init__(
        self,
        *,
        layout: ModuleType,
        kinematics: Any,
        client: Any,
        control_profile: ControlProfile,
        observation_profile: ObservationProfile,
        task_cfg: Mapping[str, Any],
        seed: int = 0,
        horizon: int = 200,
        settle_timeout_s: float = 1.5,
        success_settle_s: float = 1.0,
        ready_timeout_s: float = 60.0,
        reset_settle_s: float = 0.5,
        position_tolerance_m: float = 0.01,
        ik_position_limit_m: float = 0.008,
        bias_gain: float = 0.8,
        bias_limit_rad: float = 0.06,
        yaw_follows_arm_plane: bool = True,
        relaxed_rot_weight: float | None = 0.02,
        depth_client: Any = None,
        on_robot_radius_m: float = 0.045,
        on_robot_tcp_clearance_m: float = 0.04,
    ) -> None:
        self.L = layout
        self.kin = kinematics
        self.client = client
        self.control_profile = control_profile
        self.observation_profile = observation_profile
        self._horizon = int(horizon)
        self._settle_timeout = float(settle_timeout_s)
        self._success_settle = float(success_settle_s)
        self._pos_tol = float(position_tolerance_m)
        self._ik_limit = float(ik_position_limit_m)
        self._bias_gain = float(bias_gain)
        self._bias_limit = float(bias_limit_rad)
        self._yaw_follows_plane = bool(yaw_follows_arm_plane)
        self._relaxed_rot_weight = None if relaxed_rot_weight is None else float(relaxed_rot_weight)
        self.depth_client = depth_client
        self._on_robot_radius = float(on_robot_radius_m)
        self._tcp_clearance = float(on_robot_tcp_clearance_m)
        self._native_steps = 0
        self._closed = False
        self._live_frame_cb: Callable[[int, Mapping[str, Any]], None] | None = None

        self._arms = tuple(control_profile.arm_ids)
        unknown_arms = [a for a in self._arms if a not in layout.ARMS]
        if unknown_arms:
            raise ConfigError(f"isaacsim arms must be among {list(layout.ARMS)}, got {unknown_arms}")
        unknown_cams = [c for c in observation_profile.camera_names if c not in layout.CAMERAS]
        if unknown_cams:
            raise ConfigError(f"isaacsim cameras must be among {list(layout.CAMERAS)}, got {unknown_cams}")
        if observation_profile.depth and depth_client is None:
            raise ConfigError("observation.depth needs the sim's depth topics (omnitec_stack_env.py --depth)")

        self._layout_task = str(task_cfg.get("layout_task", ""))
        if self._layout_task not in layout.TASKS:
            raise ConfigError(
                f"task layout_task must be one of {sorted(layout.TASKS)}, got {self._layout_task!r}"
            )
        self._task_name = str(task_cfg.get("task", self._layout_task))
        self.scene = layout.TASK_SCENE[self._layout_task]
        self._layout = layout.sample_layout(int(seed), self.scene)
        self.active_arm = str(self._layout["arm"])
        self._instruction = layout.instruction(self._layout_task, self.active_arm)
        self.identity = {
            "benchmark": "isaacsim",
            "task": self._task_name,
            "task_name": self._instruction,
            "episode": f"{self._task_name}@seed{seed}",
            "seed": int(seed),
            "init_state_index": 0,
            "scene": self.scene,
            "ros_namespace": getattr(client, "namespace", None),
        }

        # Commanded gripper closure per arm (0 = open, 1 = closed); every arm starts open.
        self._grip_cmd = {arm: 0.0 for arm in layout.ARMS}
        # Integral correction of steady-state joint error (gravity sag) per arm.
        self._bias = {arm: np.zeros(len(layout.ARM_JOINTS)) for arm in layout.ARMS}
        self._last_ik_failed: dict[str, bool] = {arm: False for arm in self._arms}
        self._last_relaxed: dict[str, bool] = {arm: False for arm in self._arms}
        self._success = False
        self._frames: dict[str, np.ndarray] = {}
        self._joints: dict[str, float] = {}
        self._depth: dict[str, np.ndarray] = {}
        self._cam_meta: dict[str, dict[str, Any]] = {}
        self._robot_chains: list[np.ndarray] | None = None
        self._last_ee_snap: dict[str, list[float]] = {}
        self._last_obs_step = 0

        client.wait_ready(timeout=float(ready_timeout_s))
        if client.scene != self.scene:
            raise ConfigError(
                f"task {self._task_name} needs Isaac Sim scene {self.scene!r}, but the sim on "
                f"{getattr(client, 'namespace', '?')} runs {client.scene!r}; start it with "
                f"scripts/omnitec_stack_env.py --scene {self.scene}"
            )
        client.reset(int(seed))
        self._wait_sim(float(reset_settle_s))
        self._capture(time.monotonic() - 1.0)
        if self._official_success():
            raise ConfigError("initial state already satisfies the task; pick another seed")

    # ------------------------------------------------------------------ helpers
    def _wait_sim(self, seconds: float) -> None:
        """Sleep ``seconds`` of simulation time (wall time before the first clock), capped at 20x wall."""
        if seconds <= 0:
            return
        now = self.client.sim_time if self.client.sim_time() is not None else time.monotonic
        start, wall_cap = now(), time.monotonic() + 20.0 * seconds
        while now() - start < seconds and time.monotonic() < wall_cap:
            time.sleep(0.02)

    def _arm_q(self, arm: str, joints: Mapping[str, float] | None = None) -> np.ndarray:
        joints = self._joints if joints is None else joints
        return np.array([joints[n] for n in self.L.joint_names(arm)], dtype=float)

    def _tcp(self, arm: str) -> np.ndarray:
        return np.asarray(self.kin.tcp_transform(arm, self._arm_q(arm)), dtype=float)

    def _finger_targets(self, arm: str) -> dict[str, float]:
        ratio = self._grip_cmd[arm]
        lf, rf = self.L.finger_names(arm)
        o, c = self.L.GRIPPER_OPEN, self.L.GRIPPER_CLOSED
        return {
            lf: float(o["left_finger"] + ratio * (c["left_finger"] - o["left_finger"])),
            rf: float(o["right_finger"] + ratio * (c["right_finger"] - o["right_finger"])),
        }

    def _measured_closure(self, arm: str) -> float:
        _, rf = self.L.finger_names(arm)
        o, c = self.L.GRIPPER_OPEN["right_finger"], self.L.GRIPPER_CLOSED["right_finger"]
        return float(np.clip((self._joints[rf] - o) / (c - o), 0.0, 1.0))

    def _released(self) -> bool:
        arms = self.L.ARMS if self.scene == "boxinbox" else (self.active_arm,)
        return all(self._grip_cmd[a] < 0.5 for a in arms)

    def _official_success(self) -> bool:
        poses = self.client.object_poses()
        if poses is None:
            raise RuntimeError("object poses unavailable from Isaac Sim")
        return bool(self.L.task_success(self.scene, poses) and self._released())

    def _capture(self, after: float) -> None:
        self._joints = dict(self.client.joint_positions())
        images = self.client.fresh_images(after)
        frames: dict[str, np.ndarray] = {}
        for cam in self.observation_profile.cameras:
            rgb = np.asarray(images[cam.name])
            if rgb.dtype != np.uint8 or rgb.ndim != 3 or rgb.shape[2] != 3:
                raise RuntimeError(f"invalid RGB image from Isaac Sim camera {cam.name}")
            frames[cam.name] = _resize(rgb, cam.width, cam.height)
        if self._live_frame_cb is not None:
            self._live_frame_cb(self._native_steps, dict(frames))
        if self.observation_profile.depth:
            names = list(self.observation_profile.camera_names)
            depths = self.depth_client.fresh(after, names)
            self._depth = {}
            for cam in self.observation_profile.cameras:
                depth = _resize_depth(np.asarray(depths[cam.name], dtype=np.float32), cam.width, cam.height)
                self._depth[cam.name] = depth
                self._cam_meta[cam.name] = {
                    "step": self._native_steps,
                    "pose": self._camera_pose(cam.name),
                    "k": self._intrinsics(cam.name, cam.width, cam.height),
                }
                if self.observation_profile.wants_depth_image(cam.name):
                    frames[f"{cam.name}_depth"] = depth_to_rgb(depth)
            self._robot_chains = self._arm_chains()
        self._frames = frames

    def _camera_pose(self, cam_name: str) -> np.ndarray:
        """Camera pose (GL convention) in the base frame from the current joints."""
        sub, _frame = self.L.CAMERAS[cam_name]
        if cam_name == "scene_camera":
            pose = np.eye(4)
            pose[:3, 3] = self.L.SCENE_CAMERA_EYE
            eye, target = self.L.SCENE_CAMERA_EYE, self.L.SCENE_CAMERA_TARGET
            pose[:3, :3] = _mat_from_quat(self.L.look_at_quat_gl(eye, target))
            return pose
        arm = sub.split("_")[0]
        return np.asarray(self.kin.camera_link_transform(arm, self._arm_q(arm)), dtype=float) @ _WRIST_MOUNT

    def _intrinsics(self, cam_name: str, width: int, height: int) -> np.ndarray:
        info = self.client.camera_info(cam_name)
        if info is None:
            raise RuntimeError(f"camera_info missing for {cam_name}")
        k, (h, w) = info
        k = np.array(k, dtype=float)
        k[0] *= width / w
        k[1] *= height / h
        return k

    def _arm_chains(self) -> list[np.ndarray] | None:
        """Each arm's link origins (shoulder to TCP) for the on-robot check; None without full kinematics."""
        if not all(hasattr(self.kin, n) for n in ("chain", "link_transform", "joints")):
            return None
        chains = []
        for arm in self.L.ARMS:
            q = dict(zip(self.L.joint_names(arm), self._arm_q(arm), strict=True))
            names = self.kin.chain(f"{arm}_arm_Spicilist_Gripper")
            pts = [self.kin.link_transform(self.kin.joints[n].child, q)[:3, 3] for n in names]
            # The gripper segment stops short of the TCP: whatever sits between the fingertips (the object
            # being grasped) must not count as robot.
            tcp, wrist = self._tcp(arm)[:3, 3], pts[-1]
            span = float(np.linalg.norm(tcp - wrist))
            pts.append(wrist + (tcp - wrist) * max(0.0, 1.0 - self._tcp_clearance / max(span, 1e-9)))
            chains.append(np.asarray(pts, dtype=float))
        return chains

    def _on_robot(self, point: np.ndarray) -> bool | None:
        if self._robot_chains is None or not np.all(np.isfinite(point)):
            return None
        for pts in self._robot_chains:
            for a, b in zip(pts[:-1], pts[1:], strict=True):
                if _segment_distance(point, a, b) < self._on_robot_radius:
                    return True
        return False

    def _plane_yaw(self, arm: str, pos: np.ndarray) -> float:
        xs, ys = self.L.SHOULDER_PIVOTS[arm]
        return math.atan2(float(pos[0]) - xs, -(float(pos[1]) - ys))

    def _arm_proprio(self, arm: str) -> dict[str, Any]:
        t = self._tcp(arm)
        pos, rot = t[:3, 3], t[:3, :3]
        approach = -rot[:, 1]  # the gripper approach axis is -Y of the TCP frame
        return {
            "ee_pos": _r(pos),
            "ee_quat_wxyz": _r(_quat_from_mat(rot)),
            "gripper_ratio": round(self._measured_closure(arm), 4),
            "gripper_command": round(self._grip_cmd[arm], 4),
            "ee_z_above_table_m": round(float(pos[2] - self.L.TABLE_Z_BASE), 4),
            "approach_pitch_down_deg": round(math.degrees(math.asin(float(np.clip(-approach[2], -1, 1)))), 2),
            "arm_plane_yaw_rad": round(self._plane_yaw(arm, pos), 4),
            "ik_failed_last_step": self._last_ik_failed.get(arm, False),
            "orientation_relaxed_last_step": self._last_relaxed.get(arm, False),
        }

    # ------------------------------------------------------------------ EpisodeBackend
    def set_live_frame_callback(self, cb: Callable[[int, Mapping[str, Any]], None] | None) -> None:
        self._live_frame_cb = cb

    def observe(self) -> Observation:
        arms = {arm: self._arm_proprio(arm) for arm in self._arms}
        self._last_ee_snap = {arm: list(p["ee_pos"]) for arm, p in arms.items()}
        self._last_obs_step = self._native_steps
        return Observation(step=self._native_steps, frames=dict(self._frames), proprio={"arms": arms})

    def depth_query(self, camera: str, region: dict[str, int]) -> dict[str, Any]:
        if not self.observation_profile.depth or camera not in self._depth:
            raise ConfigError(f"depth unavailable for camera {camera!r}")
        dep = self._depth[camera]
        meta = self._cam_meta[camera]
        k, pose = meta["k"], meta["pose"]
        h, w = dep.shape
        x0, y0 = max(0, min(w - 1, int(region["x0"]))), max(0, min(h - 1, int(region["y0"])))
        x1, y1 = max(x0 + 1, min(w, int(region["x1"]))), max(y0 + 1, min(h, int(region["y1"])))

        def bp(us: np.ndarray, vs: np.ndarray) -> np.ndarray:
            return backproject(k, pose, dep, us, vs)

        uc, vc = (x0 + x1 - 1) // 2, (y0 + y1 - 1) // 2
        ys, xs = np.mgrid[y0:y1, x0:x1]
        pts = bp(xs.ravel(), ys.ravel()).reshape(y1 - y0, x1 - x0, 3)
        zs = dep[y0:y1, x0:x1].astype(float)
        valid = np.isfinite(zs) & (zs > 0)
        out: dict[str, Any] = {
            "camera": camera,
            "region": {"x0": x0, "y0": y0, "x1": x1, "y1": y1},
            "step": meta["step"],
            "frame": "robot_base",
            "valid_fraction": round(float(valid.mean()), 3),
            "on_robot_source": "fk_link_proximity" if self._robot_chains is not None else None,
            "camera_pose": {
                "pos": _r(pose[:3, 3]),
                "image_right_world": _r(pose[:3, 0], 3),
                "image_up_world": _r(pose[:3, 1], 3),
                "fovy_deg": round(math.degrees(2.0 * math.atan(0.5 * h / float(k[1, 1]))), 2),
            },
        }
        if not valid.any():
            out.update(center_3d=None, closest_3d=None, warning="no depth in region (sky or out of range)")
            return out
        c_xyz = bp(np.array([uc]), np.array([vc]))[0]
        flat = np.where(valid, zs, np.inf).ravel()
        i_min = int(np.argmin(flat))
        cl_xyz = pts.reshape(-1, 3)[i_min]
        center = None if not np.all(np.isfinite(c_xyz)) else _r(c_xyz)
        out.update(
            center_3d=center,
            closest_3d=_r(cl_xyz),
            center_on_robot=self._on_robot(c_xyz),
            closest_on_robot=self._on_robot(cl_xyz),
            z_summary={
                "min_m": round(float(zs[valid].min()), 4),
                "median_m": round(float(np.median(zs[valid])), 4),
                "max_m": round(float(zs[valid].max()), 4),
            },
        )
        su = np.linspace(x0, x1 - 1, min(4, x1 - x0), dtype=int)
        sv = np.linspace(y0, y1 - 1, min(4, y1 - y0), dtype=int)
        gu, gv = np.meshgrid(su, sv)
        out["points"] = [
            {"u": int(u), "v": int(v), "xyz": None if not np.all(np.isfinite(p)) else _r(p, 4)}
            for u, v, p in zip(gu.ravel(), gv.ravel(), bp(gu.ravel(), gv.ravel()), strict=True)
        ]
        fg_center, fg_solid, fg_shift = _fg_metrics(pts, w, h, floor_z=float(self.L.TABLE_Z_BASE))
        if fg_center is not None:
            out["fg_center_3d"] = fg_center
            out["fg_is_solid"] = fg_solid
        if fg_shift is not None:
            out["fg_border_shift"] = fg_shift
        if self._last_ee_snap:
            per_arm = {}
            for arm, ee in self._last_ee_snap.items():
                rel: dict[str, Any] = {"closest_3d_rel_ee": _r(np.asarray(cl_xyz) - np.asarray(ee))}
                if center is not None:
                    rel["center_3d_rel_ee"] = _r(np.asarray(c_xyz) - np.asarray(ee))
                per_arm[arm] = rel
            first = next(iter(per_arm))
            out["rel"] = {
                "frame": "ee_snapshot",
                "ee_at_snapshot": dict(self._last_ee_snap),
                "per_arm": per_arm,
                "arm": first,
                **per_arm[first],
            }
        return out

    def native_step_remaining(self) -> int:
        return max(0, self._horizon - self._native_steps)

    def after_policy_action(self) -> str | None:
        stop = super().after_policy_action()
        if stop is None and not self.native_step_remaining():
            return "native_step_budget_exhausted"
        return stop

    def execute(self, targets: Mapping[str, ArmTarget]) -> ExecutionResult:
        if self._closed:
            raise RuntimeError("Isaac Sim backend is closed")
        if not self.native_step_remaining():
            raise RuntimeError("native_step_budget_exhausted")

        command: dict[str, float] = {}
        ik_goals: dict[str, np.ndarray] = {}
        goal_pos: dict[str, np.ndarray] = {}
        failed: set[str] = set()
        relaxed: set[str] = set()
        for arm in self._arms:
            target = targets.get(arm)
            cur = self._tcp(arm)
            if target is None:
                goal_pos[arm] = cur[:3, 3]
                continue
            want = np.eye(4)
            want[:3, 3] = np.asarray(target.pos, dtype=float)
            want[:3, :3] = _mat_from_quat(target.quat_wxyz)
            goal_pos[arm] = want[:3, 3]
            if target.gripper is not None:
                self._grip_cmd[arm] = float(np.clip(float(target.gripper), 0.0, 1.0))
            moving = (
                float(np.linalg.norm(want[:3, 3] - cur[:3, 3])) > 1e-5
                or _rot_angle(want[:3, :3], cur[:3, :3]) > 1e-4
            )
            if not moving:
                continue
            if self._yaw_follows_plane:
                # 5-DoF: the gripper yaw is fixed by the arm plane at each position. Turn the requested
                # orientation with the plane so IK need not trade position for an unreachable yaw.
                turn = self._plane_yaw(arm, want[:3, 3]) - self._plane_yaw(arm, cur[:3, 3])
                want[:3, :3] = _rot_z(turn) @ want[:3, :3]
            q, pos_err, _ = self.kin.ik(arm, want, self._arm_q(arm))
            if pos_err > self._ik_limit and self._relaxed_rot_weight is not None:
                # Near a joint limit (e.g. the wrist at home) the exact orientation can cost centimetres of
                # position. Retry position-first: the pitch eases a few degrees, the measured pose reports it.
                q, pos_err, _ = self.kin.ik(arm, want, self._arm_q(arm), rot_weight=self._relaxed_rot_weight)
                relaxed.add(arm)
            if pos_err > self._ik_limit:
                failed.add(arm)  # outside the workspace: this arm holds its previous targets
                continue
            q = np.asarray(q, dtype=float)
            ik_goals[arm] = q
            lo, hi = self.kin.limits(arm)
            goal = np.clip(q + self._bias[arm], lo, hi)
            command.update(zip(self.L.joint_names(arm), map(float, goal), strict=True))
        for arm in self.L.ARMS:
            command.update(self._finger_targets(arm))
        self._last_ik_failed = {arm: arm in failed for arm in self._arms}
        self._last_relaxed = {arm: arm in relaxed and arm not in failed for arm in self._arms}

        start = time.monotonic()
        self.client.command(command)
        self.client.wait_settled(command, timeout=self._settle_timeout)
        self._native_steps += 1
        poses = self.client.object_poses()
        if poses is not None and self.L.task_success(self.scene, poses) and self._released():
            # a just-released box can still tip off: judge only once objects have come to rest
            self._wait_sim(self._success_settle)
        self._capture(start)
        for arm, q in ik_goals.items():
            err = q - self._arm_q(arm)
            lim = self._bias_limit
            self._bias[arm] = np.clip(self._bias[arm] + self._bias_gain * err, -lim, lim)
        self._success = self._official_success()

        feedback: dict[str, ArmFeedback] = {}
        for arm in self._arms:
            t = self._tcp(arm)
            reached = float(np.linalg.norm(goal_pos[arm] - t[:3, 3])) < self._pos_tol
            feedback[arm] = ArmFeedback(
                arm_id=arm,
                completed=bool(reached and arm not in failed),
                ee_pos=tuple(float(v) for v in t[:3, 3]),  # type: ignore[arg-type]
                ee_quat_wxyz=tuple(float(v) for v in _quat_from_mat(t[:3, :3])),  # type: ignore[arg-type]
                gripper_ratio=round(self._measured_closure(arm), 4),
            )
        return ExecutionResult(
            completed=all(f.completed for f in feedback.values()), arms=feedback, native_steps=1
        )

    def status(self) -> Mapping[str, Any]:
        out: dict[str, Any] = {
            "task_name": self._task_name,
            "success": self._success,
            "language_instruction": self._instruction,
            "scene": self.scene,
            "active_arm": self.active_arm,
            "native_steps": self._native_steps,
            "native_step_remaining": self.native_step_remaining(),
        }
        failed = [a for a, f in self._last_ik_failed.items() if f]
        if failed:
            out["last_error"] = "target_outside_workspace:" + ",".join(failed)
        return out

    def ended(self) -> bool:
        return self._success

    def result(self) -> Mapping[str, Any]:
        poses = None if self._closed else self.client.object_poses()
        geometric = bool(poses is not None and self.L.task_success(self.scene, poses))
        out: dict[str, Any] = (
            {"success": True, "reason": "task_complete"}
            if self._success
            else {"success": False, "reason": "in_progress"}
        )
        gt: dict[str, Any] = {
            "scene": self.scene,
            "active_arm": self.active_arm,
            "geometric_success_now": geometric,
            "released": self._released(),
            "success_settle_s": self._success_settle,
        }
        for key in ("placement", "tray_placement", "far"):
            if key in self._layout:
                gt[key] = self._layout[key]
        for name, pose in (poses or {}).items():
            gt[f"{name}_pose"] = _r(pose, 4)
        out["scene_gt"] = gt
        return out

    def camera_parameters(self) -> dict[str, Any] | None:
        out: dict[str, Any] = {}
        for cam in self.observation_profile.cameras:
            sub, _frame = self.L.CAMERAS[cam.name]
            pose = self._camera_pose(cam.name)
            if cam.name == "scene_camera":
                note = "fixed"
            else:
                arm = sub.split("_")[0]
                note = f"moves with the {arm} wrist; pose given for the episode start"
            entry: dict[str, Any] = {
                "pos": _r(pose[:3, 3]),
                "image_right_world": _r(pose[:3, 0], 3),
                "image_up_world": _r(pose[:3, 1], 3),
                "view_dir_world": _r(-pose[:3, 2], 3),
                "width": cam.width,
                "height": cam.height,
                "note": note,
            }
            info = self.client.camera_info(cam.name)
            if info is not None:
                k, (h, _w) = info
                fy = float(np.asarray(k)[1, 1]) * cam.height / h
                entry["fovy_deg"] = round(math.degrees(2.0 * math.atan(0.5 * cam.height / fy)), 2)
            out[cam.name] = entry
        return out

    def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        for c in (self.depth_client, self.client):
            try:
                if c is not None:
                    c.close()
            except Exception:  # noqa: BLE001 - close must never raise
                pass


def build_isaacsim_backend(
    env_cfg: Mapping[str, Any],
    task_cfg: Mapping[str, Any],
    control_profile: ControlProfile,
    observation_profile: ObservationProfile,
    seed: int,
) -> IsaacSimRosBackend:
    """Import the workspace modules, connect the ROS client, and build the backend."""
    root = resolve_root(env_cfg.get("isaacsim_root"))
    layout = load_adapter_module(root, "layout")
    kin_mod = load_adapter_module(root, "kinematics")
    try:
        ros_mod = load_adapter_module(root, "ros_client")
        client_cls = ros_mod.RosEnvClient
    except ImportError as exc:  # pragma: no cover - surfaced only outside the ROS Python
        raise ConfigError(
            "env 'isaacsim' needs rclpy: run it in the ROS Python (source /opt/ros/jazzy/setup.bash; "
            "scripts/isaacsim_sim_serve.sh)"
        ) from exc
    sim_cfg = env_cfg.get("sim", {}) or {}
    kinematics = kin_mod.OmnitecKinematics(layout.URDF_PATH)
    namespace = layout.normalize_namespace(env_cfg.get("ros_namespace"))
    client = client_cls("omni_gear_isaacsim_client", namespace)
    depth_client = None
    try:
        if observation_profile.depth:
            from environments.isaacsim.depth_client import RosDepthClient

            depth_client = RosDepthClient(
                namespace,
                {c: f"{namespace}/{layout.CAMERAS[c][0]}/depth" for c in observation_profile.camera_names},
            )
        return IsaacSimRosBackend(
            layout=layout,
            kinematics=kinematics,
            client=client,
            control_profile=control_profile,
            observation_profile=observation_profile,
            task_cfg=task_cfg,
            seed=seed,
            horizon=int(sim_cfg.get("horizon", 200)),
            settle_timeout_s=float(sim_cfg.get("settle_timeout_s", 1.5)),
            success_settle_s=float(sim_cfg.get("success_settle_s", 1.0)),
            ready_timeout_s=float(sim_cfg.get("ready_timeout_s", 60.0)),
            position_tolerance_m=float(sim_cfg.get("position_tolerance_m", 0.01)),
            ik_position_limit_m=float(sim_cfg.get("ik_position_limit_m", 0.008)),
            yaw_follows_arm_plane=bool(sim_cfg.get("yaw_follows_arm_plane", True)),
            relaxed_rot_weight=sim_cfg.get("relaxed_rot_weight", 0.02),
            depth_client=depth_client,
            on_robot_radius_m=float(sim_cfg.get("on_robot_radius_m", 0.045)),
            on_robot_tcp_clearance_m=float(sim_cfg.get("on_robot_tcp_clearance_m", 0.04)),
        )
    except BaseException:
        for c in (depth_client, client):
            try:
                if c is not None:
                    c.close()
            except Exception:  # noqa: BLE001
                pass
        raise
