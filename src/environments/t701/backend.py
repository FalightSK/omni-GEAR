"""reBot-Arm-T701-HT dual-arm MuJoCo simulation adapter implementing EpisodeBackend.

Builds a studio-lit MuJoCo 4.x tabletop environment directly from
T701-HT-gripper.urdf and STL meshes, exposes synchronized two-arm control
(robot0 = right arm, robot1 = left arm), four cameras (full-body agentview,
birdview, robot0_eye_in_hand, robot1_eye_in_hand), and real-time MJPEG substep
streaming.
"""

from __future__ import annotations

import math
import time
from collections.abc import Callable, Mapping
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np

from control.pose import (
    quat_angle_rad,
    quat_from_rotmat,
    quat_mul,
    quat_normalize,
    quat_to_rotmat,
)
from environments.backend import (
    ArmFeedback,
    ConfigError,
    ControlProfile,
    EpisodeBackend,
    ExecutionResult,
    Observation,
    ObservationProfile,
)
from environments.t701.buttons import Buttons, SwitchJudge
from environments.t701.disturbance import PadMotion
from environments.t701.signal import Protection, Signal
from environments.t701.stack import StackJudge, StackLayout
from recording.frames import depth_to_rgb

_EPS = 1e-9
_GRIPPER_MAX_OPEN_M = 0.045  # per finger along Y -> 9.0 cm full jaw gap
_PAD_HALF_SIZE_M = 0.045
_REST_SECONDS = 0.060
_SITE_LOCAL_QUAT_WXYZ = (0.70710678, 0.0, -0.70710678, 0.0)


@dataclass(frozen=True)
class _ArmConfig:
    arm_id: str
    joint_names: tuple[str, ...]
    gripper_a: str
    gripper_b: str
    pad_a: str
    pad_b: str
    link_a: str
    link_b: str
    body7: str
    site_name: str
    eye_cam_name: str
    q_home: tuple[float, ...]
    q_pref: tuple[float, ...]


_ARM_CONFIGS: tuple[_ArmConfig, ...] = (
    _ArmConfig(
        arm_id="robot0",
        joint_names=tuple(f"A_r_joint{i}_link" for i in range(1, 8)),
        gripper_a="A_r_gripperA",
        gripper_b="A_r_gripperB",
        pad_a="r_gripperA_pad",
        pad_b="r_gripperB_pad",
        link_a="r_gripperA_link",
        link_b="r_gripperB_link",
        body7="r_joint7_link",
        site_name="ee_pinch_r",
        eye_cam_name="robot0_eye_in_hand",
        q_home=(-0.10, -0.04, 0.0, -1.46, 0.0, 0.0, 3.14),
        q_pref=(-0.15, -0.08, 0.0, -0.95, 0.0, 0.0, 2.67),
    ),
    _ArmConfig(
        arm_id="robot1",
        joint_names=tuple(f"A_l_joint{i}_link" for i in range(1, 8)),
        gripper_a="A_l_gripperA",
        gripper_b="A_l_gripperB",
        pad_a="l_gripperA_pad",
        pad_b="l_gripperB_pad",
        link_a="l_gripperA_link",
        link_b="l_gripperB_link",
        body7="l_joint7_link",
        site_name="ee_pinch_l",
        eye_cam_name="robot1_eye_in_hand",
        q_home=(-0.10, 0.04, 0.0, -1.46, 0.0, 0.0, 3.14),
        q_pref=(-0.15, 0.08, 0.0, -0.95, 0.0, 0.0, 2.67),
    ),
)


@dataclass
class _ArmRuntime:
    cfg: _ArmConfig
    jnt_ids: list[int]
    qpos_adrs: list[int]
    dof_adrs: list[int]
    act_ids: list[int]
    grip_a_adr: int
    grip_b_adr: int
    grip_a_act: int
    grip_b_act: int
    body7_id: int
    site_id: int
    ori_anchor: np.ndarray | None = None
    gripper_cmd_ratio: float = 0.0


def _quat_conj(q_wxyz: np.ndarray) -> np.ndarray:
    return np.array([q_wxyz[0], -q_wxyz[1], -q_wxyz[2], -q_wxyz[3]], dtype=float)


def _rot_err_vec(cur_mat: np.ndarray, target_mat: np.ndarray) -> np.ndarray:
    return 0.5 * (
        np.cross(cur_mat[:, 0], target_mat[:, 0])
        + np.cross(cur_mat[:, 1], target_mat[:, 1])
        + np.cross(cur_mat[:, 2], target_mat[:, 2])
    )


def _tilt_deg(q_wxyz: np.ndarray) -> float:
    w, x, y, z = np.asarray(q_wxyz, dtype=float) / max(np.linalg.norm(q_wxyz), _EPS)
    r22 = 1.0 - 2.0 * (x * x + y * y)
    return round(float(np.degrees(np.arccos(np.clip(r22, -1.0, 1.0)))), 2)


def _tilt_axis_deg(q_wxyz: np.ndarray) -> float | None:
    w, x, y, z = np.asarray(q_wxyz, dtype=float) / max(np.linalg.norm(q_wxyz), _EPS)
    ax = -(2.0 * (x * z + w * y))
    ay = -(2.0 * (y * z - w * x))
    if float(np.hypot(ax, ay)) < 0.05:
        return None
    return round(float(np.degrees(np.arctan2(ay, ax))) % 360.0, 1)


def _pixel_rays_world(
    cam_pos: np.ndarray,
    cam_mat: np.ndarray,
    fovy_deg: float,
    width: int,
    height: int,
    depth_m: np.ndarray,
    us: np.ndarray,
    vs: np.ndarray,
) -> np.ndarray:
    """Back-project MuJoCo pixels (u, v) using linear camera-Z depth_m -> world xyz."""
    f = 0.5 * height / math.tan(math.radians(fovy_deg) * 0.5)
    z = depth_m[vs, us]
    xc = ((us + 0.5) - 0.5 * width) / f * z
    yc = (0.5 * height - (vs + 0.5)) / f * z
    zc = -z
    pts_cam = np.stack([xc, yc, zc], axis=-1)
    return cam_pos[None, :] + pts_cam @ cam_mat.T


def _fg_metrics(
    pts: np.ndarray,
    full_w: int,
    full_h: int,
    floor_z: float,
) -> tuple[list[float] | None, bool | None, list[int] | None]:
    """Full-resolution foreground centroid, solidity, and border-clipping shift."""
    z = pts[..., 2]
    fg = z > (floor_z + 0.008)
    if int(fg.sum()) < 4:
        return None, None, None
    fg_pts = pts[fg]
    fg_center = [round(float(v), 6) for v in np.median(fg_pts, axis=0)]
    rows, cols = np.nonzero(fg)
    r0, r1 = int(rows.min()), int(rows.max())
    c0, c1 = int(cols.min()), int(cols.max())
    bbox_fill = float(fg[r0 : r1 + 1, c0 : c1 + 1].mean())
    fg_is_solid = bool(bbox_fill >= 0.45)

    edge_thresh = 0.40
    top_f, bot_f = float(fg[0, :].mean()), float(fg[-1, :].mean())
    left_f, right_f = float(fg[:, 0].mean()), float(fg[:, -1].mean())
    du, dv = 0, 0
    if top_f >= edge_thresh and top_f > bot_f + 0.10:
        dv = -max(10, full_h // 2)
    elif bot_f >= edge_thresh and bot_f > top_f + 0.10:
        dv = max(10, full_h // 2)
    if left_f >= edge_thresh and left_f > right_f + 0.10:
        du = -max(10, full_w // 2)
    elif right_f >= edge_thresh and right_f > left_f + 0.10:
        du = max(10, full_w // 2)
    border_shift = [du, dv] if (du != 0 or dv != 0) else None
    return fg_center, fg_is_solid, border_shift


def _matching_colors(task_cfg: Mapping[str, Any], index: int) -> np.ndarray | None:
    """A cube and its pad keep the same color when the pair exchanges sides."""
    if "matching_pad_colors_rgb" not in task_cfg:
        return None
    try:
        colors = np.asarray(task_cfg["matching_pad_colors_rgb"], dtype=float)
    except (ValueError, TypeError) as exc:
        raise ConfigError("Expected two RGB colors for the matching pads") from exc
    if (colors.shape != (2, 3) or not np.all((0 <= colors) & (colors <= 1))
            or np.array_equal(colors[0], colors[1])):
        raise ConfigError("Matching pads require two distinct RGB triples in [0, 1]")
    return colors[::-1] if index % 2 else colors


def _parcel_geometry(cfg, index):
    """Return box half-extents and initial rotations in right/left order."""
    try:
        sizes = np.asarray(cfg.get("parcel_dimensions_m", [[0.04]*3]*2), dtype=float)
        yaw = np.asarray(cfg.get("parcel_yaw_deg", [[0, 0]]), dtype=float)
    except (ValueError, TypeError) as exc:
        raise ConfigError("Invalid parcel geometry") from exc
    if (sizes.shape != (2, 3) or not np.isfinite(sizes).all() or np.any(sizes <= 0)
            or yaw.ndim != 2 or yaw.shape[1] != 2 or not len(yaw) or not np.isfinite(yaw).all()):
        raise ConfigError("Expected two positive XYZ dimensions and pairs of yaw angles")
    return sizes / 2, np.deg2rad(yaw[index % len(yaw)])


class T701Backend(EpisodeBackend):
    """EpisodeBackend for dual-arm reBot-Arm-T701-HT cooperative MuJoCo tasks."""

    def __init__(
        self,
        *,
        urdf_path: str,
        mesh_dir: str,
        control_profile: ControlProfile,
        observation_profile: ObservationProfile,
        task_cfg: Mapping[str, Any],
        seed: int = 0,
        horizon: int = 1000,
        steps_per_action: int = 12,
        limit_aware: bool = False,
        closed_loop: bool = False,
        grip_tracking: bool = False,
    ) -> None:
        try:
            import mujoco
        except ImportError as exc:  # pragma: no cover - surfaced only outside sim env
            raise ConfigError("mujoco package is required for env 't701'") from exc

        self._mj = mujoco
        self.limit_aware = limit_aware
        if closed_loop and not limit_aware:
            raise ValueError("Closed-loop tracking requires joint limits")
        self.closed_loop = closed_loop
        self.grip_tracking = grip_tracking
        self.control_profile = control_profile
        self.observation_profile = observation_profile
        self.steps_per_action = max(1, int(steps_per_action))
        self._horizon = int(horizon)
        self._native_steps = 0

        self._task_name = str(task_cfg.get("task", "t701_pick_place"))
        self._description = str(
            task_cfg.get(
                "description",
                "Pick up the red cube with robot0 and the blue cube with robot1, "
                "and place both together on the center green tray.",
            )
        )
        index = int(task_cfg.get("init_state_index", 0))
        self._stack = StackLayout.load(task_cfg["stack"], index) if "stack" in task_cfg else None
        self._signal = Signal.load(task_cfg["signal"], index) if "signal" in task_cfg else None
        self._buttons = Buttons.load(task_cfg["buttons"], index) if "buttons" in task_cfg else None
        if self._buttons:
            if self._stack or self._signal or "matching_pad_colors_rgb" in task_cfg:
                raise ConfigError("Switches require a separate work surface")
            self._description = self._description.format(
                first=self._buttons.order[0], second=self._buttons.order[1]
            )
        if self._signal and ("matching_pad_colors_rgb" not in task_cfg or "pad_motion" in task_cfg
                             or self._stack):
            raise ConfigError("A signal requires separate stationary matching pads")
        scene = self._signal.scene if self._signal else index
        if self._stack:
            if "matching_pad_colors_rgb" in task_cfg:
                raise ConfigError("Stacking and separate matching pads are mutually exclusive")
            # Hold jitter fixed for all three one-factor comparisons. A new
            # seed samples fresh coordinates for the whole factorial design.
            scene = 0
            self._description = self._description.format(
                base=self._stack.names[self._stack.base], top=self._stack.names[1 - self._stack.base]
            )
        # Preserve the original seed stream at state zero for existing recordings.
        rng = np.random.default_rng([int(seed), scene] if scene else int(seed))
        jitter_m = float(task_cfg.get("init_jitter_m", 0.010))
        cr_base = np.asarray(task_cfg.get("cube_right_init", [0.25, -0.22, 0.020]), dtype=float)
        cl_base = np.asarray(task_cfg.get("cube_left_init", [0.25, 0.22, 0.020]), dtype=float)
        jr = rng.uniform(-jitter_m, jitter_m, size=2)
        jl = rng.uniform(-jitter_m, jitter_m, size=2)
        self._cube_r_init = np.array([cr_base[0] + jr[0], cr_base[1] + jr[1], cr_base[2]])
        self._cube_l_init = np.array([cl_base[0] + jl[0], cl_base[1] + jl[1], cl_base[2]])
        self._target_center = np.asarray(task_cfg.get("target", [0.25, 0.0, 0.003]), dtype=float)
        self._target_r = np.asarray(
            task_cfg.get("target_right", [0.25, -0.105, 0.003]), dtype=float
        )
        self._target_l = np.asarray(
            task_cfg.get("target_left", [0.25, 0.105, 0.003]), dtype=float
        )
        self._pad_colors = _matching_colors(task_cfg, scene)
        self._sizes, self._yaw = _parcel_geometry(task_cfg, index)
        if "parcel_dimensions_m" in task_cfg:
            self._cube_r_init[2], self._cube_l_init[2] = self._sizes[:, 2]
        if self._pad_colors is not None:
            for target in (self._target_r, self._target_l):
                if target.shape != (3,) or not np.isfinite(target).all() or target[2] <= 0:
                    raise ConfigError("Each pad requires a finite center and positive surface height")
            if np.max(np.abs(self._target_r[:2] - self._target_l[:2])) < 2 * _PAD_HALF_SIZE_M:
                raise ConfigError("Matching pads must be separate")
            if self._signal:
                self._signal.check_clearance([self._target_r, self._target_l], _PAD_HALF_SIZE_M)
                self._signal.check_clearance([self._cube_r_init, self._cube_l_init],
                                             float(np.max(np.linalg.norm(self._sizes[:, :2], axis=1))))

        self._disturbance = None
        if "pad_motion" in task_cfg:
            if self._pad_colors is None:
                raise ConfigError("Moving supports need two separate pads")
            self._disturbance = PadMotion.load(
                task_cfg["pad_motion"], index, [self._target_r, self._target_l], _PAD_HALF_SIZE_M,
            )
        self.identity = {
            "benchmark": "t701",
            "task": self._task_name,
            "task_name": self._description,
            "episode": f"{self._task_name}@seed{seed}" + (f"/init{index}" if index else ""),
            "seed": seed,
            "init_state_index": index,
        }

        if limit_aware:
            self.identity["joint_tracking"] = "limit_aware_v2" if closed_loop else "limit_aware_v1"
        self._model = self._build_model(Path(urdf_path), Path(mesh_dir))
        self._data = mujoco.MjData(self._model)
        self._ik_data = mujoco.MjData(self._model)
        self._renderer = mujoco.Renderer(
            self._model,
            height=observation_profile.cameras[0].height,
            width=observation_profile.cameras[0].width,
        )

        active_ids = set(control_profile.arm_ids)
        self._arms: dict[str, _ArmRuntime] = {}
        for cfg in _ARM_CONFIGS:
            if cfg.arm_id not in active_ids:
                continue
            jnt_ids = [self._model.joint(n).id for n in cfg.joint_names]
            ga_j = self._model.joint(cfg.gripper_a).id
            gb_j = self._model.joint(cfg.gripper_b).id
            self._arms[cfg.arm_id] = _ArmRuntime(
                cfg=cfg,
                jnt_ids=jnt_ids,
                qpos_adrs=[int(self._model.jnt_qposadr[j]) for j in jnt_ids],
                dof_adrs=[int(self._model.jnt_dofadr[j]) for j in jnt_ids],
                act_ids=[self._model.actuator(f"act_{n}").id for n in cfg.joint_names],
                grip_a_adr=int(self._model.jnt_qposadr[ga_j]),
                grip_b_adr=int(self._model.jnt_qposadr[gb_j]),
                grip_a_act=self._model.actuator(f"act_{cfg.gripper_a}").id,
                grip_b_act=self._model.actuator(f"act_{cfg.gripper_b}").id,
                body7_id=self._model.body(cfg.body7).id,
                site_id=self._model.site(cfg.site_name).id,
            )

        if not self._buttons:
            self._cube_r_body = self._model.body("cube_right").id
            self._cube_l_body = self._model.body("cube_left").id
            self._cube_r_qadr = int(self._model.jnt_qposadr[self._model.joint("cube_right_free").id])
            self._cube_l_qadr = int(self._model.jnt_qposadr[self._model.joint("cube_left_free").id])
        self._pad_pairs = []
        self._pad_audit = None
        self._carriers = []
        if self._pad_colors is not None:
            for side in ("right", "left"):
                if self._disturbance:
                    body = self._model.body(f"support_{side}").id
                    self._carriers.append(int(self._model.body_mocapid[body]))
                self._pad_pairs.append((
                    self._model.geom(f"cube_{side}_geom").id,
                    self._model.geom(f"pad_{side}").id,
                    int(self._model.jnt_dofadr[self._model.joint(f"cube_{side}_free").id]),
                ))
        self._rest_steps = math.ceil(_REST_SECONDS / self._model.opt.timestep)

        robot_bodies = {
            i
            for i in range(self._model.nbody)
            if (mujoco.mj_id2name(self._model, mujoco.mjtObj.mjOBJ_BODY, i) or "")
            not in ("world", "cube_right", "cube_left", "target_tray", "support_right",
                    "support_left", "switch_0", "switch_1")
        }
        self._robot_geom_ids = {
            g for g in range(self._model.ngeom) if int(self._model.geom_bodyid[g]) in robot_bodies
        }
        # The fixed base and torso are attached to the world, not a moving link.
        self._robot_geom_ids.update(self._model.geom(name).id for name in
                                    ("pedestal_mount", "torso_col", "chest_col"))
        self._touching_map: dict[int, str] = {}
        self._action_contacts: set[str] = set()
        for cfg in _ARM_CONFIGS:
            for gname, label in (
                (cfg.pad_a, f"{cfg.arm_id}_fingerA"),
                (cfg.pad_b, f"{cfg.arm_id}_fingerB"),
            ):
                gid = mujoco.mj_name2id(self._model, mujoco.mjtObj.mjOBJ_GEOM, gname)
                if gid >= 0:
                    self._touching_map[gid] = label

        self._reset_state()
        self._last_depth: dict[str, np.ndarray] = {}
        self._last_seg: dict[str, np.ndarray] = {}
        self._last_cam_meta: dict[str, dict[str, Any]] = {}
        self._last_ee_snap: dict[str, list[float]] = {}
        self._last_obs_step = -1
        self._live_frame_cb: Callable[[int, Mapping[str, Any]], None] | None = None
        self._last_live_t = 0.0

    def _build_model(self, urdf_path: Path, mesh_dir: Path) -> Any:
        mj = self._mj
        if not urdf_path.is_file():
            raise ConfigError(f"T701 URDF not found: {urdf_path}")
        if not mesh_dir.is_dir():
            raise ConfigError(f"T701 mesh_dir not found: {mesh_dir}")

        txt = urdf_path.read_text(encoding="utf-8").replace("../meshes/gripper/", "")
        inj = (
            f'<mujoco><compiler meshdir="{mesh_dir}" balanceinertia="true" '
            f'discardvisual="false" strippath="true"/></mujoco>'
        )
        txt = txt.replace('<robot name="T701-HT-gripper">', f'<robot name="T701-HT-gripper">{inj}', 1)
        spec = mj.MjSpec.from_string(txt)
        spec.option.timestep = 0.002
        spec.option.integrator = mj.mjtIntegrator.mjINT_IMPLICITFAST

        # Crisp studio lighting & shadow map quality without specular blowouts
        max_w = max((c.width for c in self.observation_profile.cameras), default=512)
        max_h = max((c.height for c in self.observation_profile.cameras), default=512)
        spec.visual.global_.offwidth = max(int(spec.visual.global_.offwidth), max_w)
        spec.visual.global_.offheight = max(int(spec.visual.global_.offheight), max_h)
        spec.visual.quality.shadowsize = 1024
        spec.visual.headlight.ambient = [0.30, 0.30, 0.32]
        spec.visual.headlight.diffuse = [0.34, 0.34, 0.36]
        spec.visual.headlight.specular = [0.08, 0.08, 0.08]

        tex = spec.add_texture()
        tex.name = "studio_sky"
        tex.type = mj.mjtTexture.mjTEXTURE_SKYBOX
        tex.builtin = mj.mjtBuiltin.mjBUILTIN_GRADIENT
        tex.rgb1 = [0.22, 0.27, 0.35]
        tex.rgb2 = [0.10, 0.12, 0.16]
        tex.width = 256
        tex.height = 256

        # Style URDF bodies uniformly & disable slow STL mesh collisions
        for body in spec.bodies:
            for geom in body.geoms:
                geom.contype = 0
                geom.conaffinity = 0
                if "gripper" in body.name:
                    geom.rgba = [0.24, 0.27, 0.32, 1.0]
                elif any(tag in body.name for tag in ("joint2", "joint4", "joint6")):
                    geom.rgba = [0.42, 0.46, 0.54, 1.0]
                else:
                    geom.rgba = [0.78, 0.81, 0.86, 1.0]

        for jnt in spec.joints:
            if jnt.name.startswith("A_r_joint") or jnt.name.startswith("A_l_joint"):
                jnt.damping[0] = 5.0
            elif "gripper" in jnt.name:
                jnt.damping[0] = 4.0
                if jnt.name.endswith("gripperA"):
                    jnt.range = [0.0, _GRIPPER_MAX_OPEN_M]
                elif jnt.name.endswith("gripperB"):
                    jnt.range = [-_GRIPPER_MAX_OPEN_M, 0.0]

        bodies = {b.name: b for b in spec.bodies}
        fwd = np.array([0.94, 0.0, -0.34])
        fwd /= np.linalg.norm(fwd)
        cam_right = np.array([0.0, 1.0, 0.0])
        cam_z = -fwd
        cam_up = np.cross(cam_z, cam_right)
        cam_up /= np.linalg.norm(cam_up)
        eye_quat = list(quat_from_rotmat(np.column_stack([cam_right, cam_up, cam_z])))

        # Add fast primitive collision proxies (torso vs arms, right arm vs left arm)
        arm_proxies = (
            ("r_", 2, 5),
            ("l_", 4, 3),
        )
        for prefix, ct, ca in arm_proxies:
            for jtag, pos, size in (
                ("joint3_link", [0.0, 0.0, -0.04], [0.040, 0.040, 0.09]),
                ("joint5_link", [0.0, 0.0, -0.02], [0.040, 0.040, 0.08]),
                ("joint7_link", [0.02, 0.0, 0.0], [0.044, 0.086, 0.044]),
            ):
                b = bodies.get(f"{prefix}{jtag}")
                if b is None:
                    continue
                cg = b.add_geom()
                cg.name = f"{prefix}{jtag}_col"
                cg.type = mj.mjtGeom.mjGEOM_BOX
                cg.pos = pos
                cg.size = size
                cg.rgba = [0.0, 0.0, 0.0, 0.0]
                cg.contype = ct
                cg.conaffinity = ca
                cg.solref = [0.008, 1.0]

        for cfg in _ARM_CONFIGS:
            b7 = bodies[cfg.body7]
            site = b7.add_site()
            site.name = cfg.site_name
            site.pos = [0.180, 0.0, 0.0]
            site.quat = list(_SITE_LOCAL_QUAT_WXYZ)
            site.size = [0.004, 0.004, 0.004]
            site.rgba = [0.0, 0.0, 0.0, 0.0]

            eye = b7.add_camera()
            eye.name = cfg.eye_cam_name
            eye.pos = [0.118, 0.0, 0.045]
            eye.quat = eye_quat
            eye.fovy = 70.0

            for link_name, gname, y_off in (
                (cfg.link_a, cfg.pad_a, 0.00285),
                (cfg.link_b, cfg.pad_b, -0.00285),
            ):
                g = bodies[link_name].add_geom()
                g.name = gname
                g.type = mj.mjtGeom.mjGEOM_BOX
                g.pos = [0.062, y_off, 0.0]
                g.size = [0.022, 0.01385, 0.0135]
                g.rgba = [0.24, 0.27, 0.32, 0.0]
                g.contype = 1
                g.conaffinity = 1
                g.friction = [1.8, 0.02, 0.002]
                g.solref = [0.004, 1.0]

        wb = spec.worldbody
        key_l = wb.add_light()
        key_l.pos = [0.95, -0.45, 1.40]
        key_l.dir = [-0.55, 0.25, -0.80]
        key_l.diffuse = [0.55, 0.55, 0.53]
        key_l.specular = [0.14, 0.14, 0.14]
        key_l.castshadow = True

        fill_l = wb.add_light()
        fill_l.pos = [0.85, 0.65, 1.15]
        fill_l.dir = [-0.50, -0.45, -0.70]
        fill_l.diffuse = [0.30, 0.32, 0.36]
        fill_l.specular = [0.05, 0.05, 0.05]
        fill_l.castshadow = False

        # Studio floor, pedestal collar bezel (hides STL foot seam), and front workbench
        floor = wb.add_geom()
        floor.name = "studio_floor"
        floor.type = mj.mjtGeom.mjGEOM_PLANE
        floor.pos = [0.0, 0.0, -0.04]
        floor.size = [3.0, 3.0, 0.1]
        floor.rgba = [0.20, 0.22, 0.26, 1.0]

        ped = wb.add_geom()
        ped.name = "pedestal_mount"
        ped.type = mj.mjtGeom.mjGEOM_BOX
        ped.pos = [0.0, 0.0, -0.014]
        ped.size = [0.115, 0.140, 0.026]
        ped.rgba = [0.14, 0.16, 0.20, 1.0]

        torso_col = wb.add_geom()
        torso_col.name = "torso_col"
        torso_col.type = mj.mjtGeom.mjGEOM_BOX
        torso_col.pos = [0.0, 0.0, 0.175]
        torso_col.size = [0.055, 0.068, 0.175]
        torso_col.rgba = [0.0, 0.0, 0.0, 0.0]
        torso_col.contype = 1
        torso_col.conaffinity = 6
        torso_col.solref = [0.008, 1.0]

        chest_col = wb.add_geom()
        chest_col.name = "chest_col"
        chest_col.type = mj.mjtGeom.mjGEOM_BOX
        chest_col.pos = [0.0, 0.0, 0.455]
        chest_col.size = [0.068, 0.075, 0.100]
        chest_col.rgba = [0.0, 0.0, 0.0, 0.0]
        chest_col.contype = 1
        chest_col.conaffinity = 6
        chest_col.solref = [0.008, 1.0]

        table = wb.add_geom()
        table.name = "table_top"
        table.type = mj.mjtGeom.mjGEOM_BOX
        table.pos = [0.285, 0.0, -0.020]
        table.size = [0.16, 0.38, 0.020]
        table.rgba = [0.70, 0.60, 0.48, 1.0]
        table.friction = [1.0, 0.02, 0.002]

        if self._buttons:
            self._buttons.build(wb, mj)
            colors = None
        elif self._stack:
            colors = self._stack.colors
            x, y, height = self._stack.target
            pad = wb.add_geom()
            pad.name = "stack_target"
            pad.type = mj.mjtGeom.mjGEOM_BOX
            pad.pos = [x, y, height / 2]
            pad.size = [_PAD_HALF_SIZE_M, _PAD_HALF_SIZE_M, height / 2]
            pad.rgba = [0.12, 0.78, 0.25, 1.0]
            pad.friction = [1.2, 0.02, 0.002]
        elif self._pad_colors is None:
            tray_b = wb.add_body()
            tray_b.name = "target_tray"
            tray_b.pos = [float(self._target_center[0]), float(self._target_center[1]), 0.0015]
            tray_g = tray_b.add_geom()
            tray_g.name = "target_tray_geom"
            tray_g.type = mj.mjtGeom.mjGEOM_BOX
            tray_g.size = [0.056, 0.165, 0.0015]
            tray_g.rgba = [0.18, 0.72, 0.32, 1.0]
            tray_g.friction = [1.2, 0.02, 0.002]
            colors = ([0.86, 0.18, 0.18], [0.18, 0.45, 0.88])
        else:
            colors = self._pad_colors
            # Static world geometry stays outside the robot's depth mask.
            for side, xyz, color in zip(("right", "left"), (self._target_r, self._target_l), colors,
                                        strict=True):
                if self._disturbance:
                    support = wb.add_body()
                    support.name = f"support_{side}"
                    support.mocap = True
                    support.pos = [*xyz[:2], 0]
                    pad = support.add_geom()
                else:
                    pad = wb.add_geom()
                pad.name = f"pad_{side}"
                pad.type = mj.mjtGeom.mjGEOM_BOX
                pad.size = [_PAD_HALF_SIZE_M, _PAD_HALF_SIZE_M, xyz[2] / 2]
                pad.pos = [0, 0, xyz[2] / 2] if self._disturbance else [xyz[0], xyz[1], xyz[2] / 2]
                pad.rgba = [*color, 1.0]
                pad.friction = [1.2, 0.02, 0.002]
            if self._signal:
                light = wb.add_geom()
                light.name = "signal"
                light.type = mj.mjtGeom.mjGEOM_CYLINDER
                light.pos = [*self._signal.center, 0.0005]
                light.size = [self._signal.radius, 0.0005, 0]
                light.rgba = [*colors[self._signal.cue], 1.0]
                light.contype = light.conaffinity = 0

        cubes = () if colors is None else zip(self._sizes, (
            ("cube_right", "cube_right_free", "cube_right_geom", self._cube_r_init, colors[0]),
            ("cube_left", "cube_left_free", "cube_left_geom", self._cube_l_init, colors[1]),
        ), strict=True)
        for size, (bname, jname, gname, init_pos, color) in cubes:
            cb = wb.add_body()
            cb.name = bname
            cb.pos = [float(init_pos[0]), float(init_pos[1]), float(init_pos[2])]
            fj = cb.add_freejoint()
            fj.name = jname
            cg = cb.add_geom()
            cg.name = gname
            cg.type = mj.mjtGeom.mjGEOM_BOX
            cg.size = size
            cg.mass = 0.05
            cg.rgba = [*color, 1.0]
            cg.friction = [1.8, 0.02, 0.002]
            cg.solref = [0.004, 1.0]
            cg.solimp = [0.95, 0.99, 0.001, 0.5, 2.0]

        # Full-body front studio view + centered dual-arm top-down birdview
        av = wb.add_camera()
        av.name = "agentview"
        av.pos = [1.06, 0.0, 0.58]
        av_fwd = np.array([0.14 - 1.06, 0.0, 0.25 - 0.58])
        av_fwd /= np.linalg.norm(av_fwd)
        av_r = np.array([0.0, 1.0, 0.0])
        av_u = np.cross(-av_fwd, av_r)
        av_u /= np.linalg.norm(av_u)
        av.quat = list(quat_from_rotmat(np.column_stack([av_r, av_u, -av_fwd])))
        av.fovy = 48.0

        bv = wb.add_camera()
        bv.name = "birdview"
        bv.pos = [0.22, 0.0, 0.98]
        bv_mat = np.column_stack([[0.0, 1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])
        bv.quat = list(quat_from_rotmat(bv_mat))
        bv.fovy = 45.0

        jnt_lim = {j.name: j.range for j in spec.joints}
        for cfg in _ARM_CONFIGS:
            for idx, name in enumerate(cfg.joint_names):
                kp = 380.0 if idx < 4 else 180.0
                act = spec.add_actuator()
                act.name = f"act_{name}"
                act.target = name
                act.trntype = mj.mjtTrn.mjTRN_JOINT
                act.gaintype = mj.mjtGain.mjGAIN_FIXED
                act.biastype = mj.mjtBias.mjBIAS_AFFINE
                act.gainprm[0] = kp
                act.biasprm[1] = -kp
                act.ctrllimited = True
                act.ctrlrange = list(jnt_lim[name])
                act.forcelimited = True
                act.forcerange = [-100.0, 100.0]
            for jname, rng in (
                (cfg.gripper_a, [0.0, _GRIPPER_MAX_OPEN_M]),
                (cfg.gripper_b, [-_GRIPPER_MAX_OPEN_M, 0.0]),
            ):
                act = spec.add_actuator()
                act.name = f"act_{jname}"
                act.target = jname
                act.trntype = mj.mjtTrn.mjTRN_JOINT
                act.gaintype = mj.mjtGain.mjGAIN_FIXED
                act.biastype = mj.mjtBias.mjBIAS_AFFINE
                act.gainprm[0] = 200.0
                act.biasprm[1] = -200.0
                act.ctrllimited = True
                act.ctrlrange = rng
                act.forcelimited = True
                act.forcerange = [-35.0, 35.0]

        return spec.compile()

    def _reset_state(self) -> None:
        self._supported_steps = 0
        self._lifted: set[int] = set()
        mj = self._mj
        m, d = self._model, self._data
        self._judge = StackJudge(
            m, self._stack, (self._cube_r_init, self._cube_l_init), self._robot_geom_ids
        ) if self._stack else None
        self._switch_judge = SwitchJudge(
            m, self._buttons, self._touching_map, self._robot_geom_ids
        ) if self._buttons else None
        mj.mj_resetData(m, d)
        for arm in self._arms.values():
            for adr, val in zip(arm.qpos_adrs, arm.cfg.q_home, strict=True):
                d.qpos[adr] = val
            d.qpos[arm.grip_a_adr] = _GRIPPER_MAX_OPEN_M
            d.qpos[arm.grip_b_adr] = -_GRIPPER_MAX_OPEN_M
        if not self._buttons:
            d.qpos[self._cube_r_qadr : self._cube_r_qadr + 3] = self._cube_r_init
            d.qpos[self._cube_l_qadr : self._cube_l_qadr + 3] = self._cube_l_init
            for adr, angle in zip((self._cube_r_qadr, self._cube_l_qadr), self._yaw, strict=True):
                d.qpos[adr+3:adr+7] = [math.cos(angle/2), 0, 0, math.sin(angle/2)]
        mj.mj_forward(m, d)

        q_goals = {arm.cfg.arm_id: np.asarray(arm.cfg.q_home, dtype=float) for arm in self._arms.values()}
        grip_opens = {arm.cfg.arm_id: _GRIPPER_MAX_OPEN_M for arm in self._arms.values()}
        for _ in range(15):
            self._apply_ctrl_and_bias(q_goals, grip_opens)
            mj.mj_step(m, d)
        self._native_steps = 0
        self._protected = None
        if self._signal:
            mj.mj_forward(m, d)
            geom = self._pad_pairs[1-self._signal.active][0]
            self._protected = Protection(geom, d.geom_xpos[geom].copy())

    def _apply_ctrl_and_bias(
        self, q_goals: Mapping[str, np.ndarray], grip_opens: Mapping[str, float]
    ) -> None:
        d = self._data
        d.qfrc_applied[: self._model.nv] = 0.0
        for arm_id, arm in self._arms.items():
            for dof in arm.dof_adrs:
                d.qfrc_applied[dof] = d.qfrc_bias[dof]
            for aid, val in zip(arm.act_ids, q_goals[arm_id], strict=True):
                d.ctrl[aid] = float(val)
            g = float(np.clip(grip_opens[arm_id], 0.0, _GRIPPER_MAX_OPEN_M))
            d.ctrl[arm.grip_a_act] = g
            d.ctrl[arm.grip_b_act] = -g

    def _track_reference(self, refs, previous) -> None:
        """Convert joint tracking errors to bounded position actuator setpoints."""
        m, d = self._model, self._data
        dt = m.opt.timestep
        acceleration = np.zeros(m.nv)
        torque = np.zeros(m.nv)
        frequency = 60.0  # natural frequency in radians/s
        for key, arm in self._arms.items():
            ids = arm.dof_adrs
            error = refs[key] - d.qpos[arm.qpos_adrs]
            velocity = (refs[key] - previous[key]) / dt
            acceleration[ids] = np.clip(
                frequency**2 * error + 2 * frequency * (.75 * velocity - d.qvel[ids]),
                -420, 420,
            )
        # Bias is already compensated. Account for implicit joint damping at the next tick.
        self._mj.mj_mulM(m, d, torque, acceleration)
        for arm in self._arms.values():
            ids, acts = arm.dof_adrs, arm.act_ids
            damping = m.dof_damping[ids] * (d.qvel[ids] + dt * acceleration[ids])
            command = d.qpos[arm.qpos_adrs] + (torque[ids] + damping) / m.actuator_gainprm[acts, 0]
            d.ctrl[acts] = np.clip(command, *m.actuator_ctrlrange[acts].T)

    def _arm_ee_pose(self, arm: _ArmRuntime) -> tuple[np.ndarray, np.ndarray]:
        pos = np.asarray(self._data.site_xpos[arm.site_id], dtype=float).copy()
        mat = np.asarray(self._data.site_xmat[arm.site_id], dtype=float).reshape(3, 3).copy()
        return pos, mat

    def _arm_gripper_ratio(self, arm: _ArmRuntime) -> float:
        gap = 0.5 * (
            abs(float(self._data.qpos[arm.grip_a_adr]))
            + abs(float(self._data.qpos[arm.grip_b_adr]))
        )
        return float(np.clip(1.0 - gap / _GRIPPER_MAX_OPEN_M, 0.0, 1.0))

    def _solve_ik_step(
        self,
        arm: _ArmRuntime,
        q_seed: np.ndarray,
        target_pos: np.ndarray,
        target_mat: np.ndarray,
        n_iters: int = 24,
    ) -> np.ndarray:
        mj, m, d_ik = self._mj, self._model, self._ik_data
        d_ik.qpos[:] = self._data.qpos[:]
        for adr, val in zip(arm.qpos_adrs, q_seed, strict=True):
            d_ik.qpos[adr] = float(val)
        q_pref = np.asarray(arm.cfg.q_pref, dtype=float)
        jacp = np.zeros((3, m.nv))
        jacr = np.zeros((3, m.nv))

        for _ in range(n_iters):
            mj.mj_forward(m, d_ik)
            pos = np.asarray(d_ik.site_xpos[arm.site_id], dtype=float)
            mat = np.asarray(d_ik.site_xmat[arm.site_id], dtype=float).reshape(3, 3)
            ep = target_pos - pos
            er = _rot_err_vec(mat, target_mat)
            if float(np.linalg.norm(ep)) < 3e-4 and float(np.linalg.norm(er)) < 2e-3:
                break
            err = np.concatenate([ep, 0.7 * er])
            mj.mj_jac(m, d_ik, jacp, jacr, pos, arm.body7_id)
            J = np.vstack([jacp[:, arm.dof_adrs], jacr[:, arm.dof_adrs]])
            Jt = J.T @ np.linalg.inv(J @ J.T + 4e-3 * np.eye(6))
            q_cur = np.array([float(d_ik.qpos[adr]) for adr in arm.qpos_adrs])
            dq = Jt @ err + (np.eye(7) - Jt @ J) @ (0.04 * (q_pref - q_cur))
            if self.limit_aware:
                lo, hi = m.jnt_range[arm.jnt_ids].T
                for _j in arm.jnt_ids:
                    blocked = ((q_cur >= hi - 1e-7) & (dq > 0)) | ((q_cur <= lo + 1e-7) & (dq < 0))
                    if not blocked.any():
                        break
                    J[:, blocked] = 0
                    dq = J.T @ np.linalg.solve(J @ J.T + 4e-3*np.eye(6), err)
            mx = float(np.max(np.abs(dq)))
            if mx > 0.12:
                dq *= 0.12 / mx
            for i, adr in enumerate(arm.qpos_adrs):
                lo, hi = m.jnt_range[arm.jnt_ids[i]]
                d_ik.qpos[adr] = float(np.clip(d_ik.qpos[adr] + dq[i], lo, hi))
        goal = np.array([float(d_ik.qpos[adr]) for adr in arm.qpos_adrs], dtype=float)
        if self.limit_aware:
            # Bound the change in the joint reference across a servo period. Scale the
            # vector together so a near-singular solve does not redirect the approach.
            limit = 4.5 * m.opt.timestep * self.steps_per_action
            delta = goal - q_seed
            largest = np.max(np.abs(delta))
            if largest > limit:
                return q_seed + delta * (limit / largest)
        return goal

    supports_reachability = True

    def check_reachability(self, arm, target_xyz):
        from environments.reachability import probe

        chain = self._arms[arm]
        return probe(self._model, self._data, chain.site_id, chain.jnt_ids, target_xyz)

    def placement_snapshot(self):
        from environments.placement import placement_snapshot

        return placement_snapshot(self._model, self._data, self._robot_geom_ids)

    def _sample_contacts(self):
        """Accumulate robot-side labels only, including transient contacts."""
        for contact in self._data.contact:
            if contact.dist > 0:
                continue
            a, b = int(contact.geom1), int(contact.geom2)
            if a in self._robot_geom_ids and b in self._robot_geom_ids:
                self._action_contacts.add("self_contact")
            elif a in self._robot_geom_ids or b in self._robot_geom_ids:
                robot = a if a in self._robot_geom_ids else b
                self._action_contacts.add(self._touching_map.get(robot, "link"))

    def _touching(self) -> list[dict[str, Any]]:
        out: list[dict[str, Any]] = []
        m, d = self._model, self._data
        # Filter the complete contact list before applying the sensor output limit.
        for i in range(int(d.ncon)):
            con = d.contact[i]
            g1, g2 = int(con.geom1), int(con.geom2)
            p1, p2 = self._touching_map.get(g1), self._touching_map.get(g2)
            if p1 and not p2:
                part, other_g = p1, g2
            elif p2 and not p1:
                part, other_g = p2, g1
            else:
                continue
            body = int(m.geom_bodyid[other_g])
            other = self._mj.mj_id2name(m, self._mj.mjtObj.mjOBJ_BODY, body) or f"geom_{other_g}"
            if other == "world":
                continue
            out.append(
                {
                    "part": part,
                    "other": other,
                    "point": [round(float(v), 4) for v in np.asarray(con.pos, dtype=float)],
                }
            )
            if len(out) >= 8:
                break
        return out

    def set_live_frame_callback(
        self, cb: Callable[[int, Mapping[str, Any]], None] | None
    ) -> None:
        self._live_frame_cb = cb

    def _render_rgb_frames(self, camera_names: tuple[str, ...] | None = None) -> dict[str, np.ndarray]:
        r = self._renderer
        if r is None:
            return {}
        r.disable_depth_rendering()
        r.disable_segmentation_rendering()
        names = set(camera_names) if camera_names is not None else None
        frames: dict[str, np.ndarray] = {}
        for cam in self.observation_profile.cameras:
            if names is not None and cam.name not in names:
                continue
            r.update_scene(self._data, camera=cam.name)
            frames[cam.name] = r.render().copy()
        return frames

    def render_camera_slide(self, camera, right_mm, up_mm):
        from environments.camera_slide import render_slide

        return render_slide(self._data, self._model.camera(camera).id, right_mm, up_mm,
                            lambda: self._render_rgb_frames((camera,))[camera])

    def camera_parameters(self) -> dict[str, Any] | None:
        self._mj.mj_forward(self._model, self._data)
        out: dict[str, Any] = {}
        for cam in self.observation_profile.cameras:
            cid = self._model.camera(cam.name).id
            pos = np.asarray(self._data.cam_xpos[cid], dtype=float)
            mat = np.asarray(self._data.cam_xmat[cid], dtype=float).reshape(3, 3)
            out[cam.name] = {
                "pos": [round(float(v), 6) for v in pos],
                "image_right_world": [round(float(v), 3) for v in mat[:, 0]],
                "image_up_world": [round(float(v), 3) for v in mat[:, 1]],
                "fovy_deg": round(float(self._model.cam_fovy[cid]), 2),
                "width": cam.width,
                "height": cam.height,
            }
        return out

    def _ensure_depth_seg(self, cam_name: str) -> None:
        if (
            cam_name in self._last_depth
            and cam_name in self._last_seg
            and self._last_cam_meta.get(cam_name, {}).get("step") == self._native_steps
        ):
            return
        r = self._renderer
        r.enable_depth_rendering()
        r.update_scene(self._data, camera=cam_name)
        dep = r.render().astype(np.float64).copy()
        r.disable_depth_rendering()

        r.enable_segmentation_rendering()
        r.update_scene(self._data, camera=cam_name)
        seg = r.render()[:, :, 0].copy()
        r.disable_segmentation_rendering()

        cid = self._model.camera(cam_name).id
        self._last_depth[cam_name] = dep
        self._last_seg[cam_name] = seg
        self._last_cam_meta[cam_name] = {
            "step": self._native_steps,
            "pos": np.asarray(self._data.cam_xpos[cid], dtype=float).copy(),
            "mat": np.asarray(self._data.cam_xmat[cid], dtype=float).reshape(3, 3).copy(),
            "fovy_deg": float(self._model.cam_fovy[cid]),
            "width": next(c.width for c in self.observation_profile.cameras if c.name == cam_name),
            "height": next(c.height for c in self.observation_profile.cameras if c.name == cam_name),
        }

    def observe(self) -> Observation:
        self._mj.mj_forward(self._model, self._data)
        frames = self._render_rgb_frames()
        r = self._renderer
        if self.observation_profile.depth:
            for cam in self.observation_profile.cameras:
                if self.observation_profile.wants_depth_image(cam.name):
                    r.enable_depth_rendering()
                    r.update_scene(self._data, camera=cam.name)
                    dep = r.render().astype(np.float64).copy()
                    r.disable_depth_rendering()
                    frames[f"{cam.name}_depth"] = depth_to_rgb(dep)

        arms_prop: dict[str, Any] = {}
        snap_ee: dict[str, list[float]] = {}
        for arm_id, arm in self._arms.items():
            ee_pos, ee_mat = self._arm_ee_pose(arm)
            ee_quat = quat_from_rotmat(ee_mat)
            snap_ee[arm_id] = [round(float(v), 6) for v in ee_pos]
            arms_prop[arm_id] = {
                "ee_pos": snap_ee[arm_id],
                "ee_quat_wxyz": [round(float(v), 6) for v in ee_quat],
                "gripper_ratio": round(self._arm_gripper_ratio(arm), 6),
                "tilt_deg": _tilt_deg(ee_quat),
                "tilt_axis_deg": _tilt_axis_deg(ee_quat),
                "ee_z_above_floor_m": round(float(ee_pos[2]), 4),
            }
        self._last_ee_snap = snap_ee
        self._last_obs_step = self._native_steps
        return Observation(
            step=self._native_steps,
            frames=frames,
            proprio={"arms": arms_prop, "touching": self._touching(),
                     "contact_parts_during_action": sorted(self._action_contacts)},
        )

    def depth_query(self, camera: str, region: dict[str, int]) -> dict[str, Any]:
        if not self.observation_profile.depth or camera not in self.observation_profile.camera_names:
            raise ConfigError(f"depth unavailable for camera {camera!r}")
        self._mj.mj_forward(self._model, self._data)
        self._ensure_depth_seg(camera)
        dep = self._last_depth[camera]
        seg = self._last_seg[camera]
        meta = self._last_cam_meta[camera]
        h, w = dep.shape
        x0, y0, x1, y1 = (
            max(0, min(w - 1, int(region["x0"]))),
            max(0, min(h - 1, int(region["y0"]))),
            max(0, min(w - 1, int(region["x1"]))),
            max(0, min(h - 1, int(region["y1"]))),
        )
        uc = min(w - 1, max(0, (x0 + x1) // 2))
        vc = min(h - 1, max(0, (y0 + y1) // 2))
        cam_pos, cam_mat, fovy = meta["pos"], meta["mat"], meta["fovy_deg"]

        def backproj(u_arr: np.ndarray, v_arr: np.ndarray) -> np.ndarray:
            return _pixel_rays_world(cam_pos, cam_mat, fovy, w, h, dep, u_arr, v_arr)

        c_xyz = backproj(np.array([uc]), np.array([vc]))[0]
        c_on_robot = int(seg[vc, uc]) in self._robot_geom_ids
        ys, xs = np.mgrid[y0:y1+1, x0:x1+1]
        full_pts = backproj(xs.ravel(), ys.ravel()).reshape(y1 - y0 + 1, x1 - x0 + 1, 3)
        full_z = dep[y0:y1+1, x0:x1+1]
        min_idx = int(np.argmin(full_z))
        mv, mu = int(ys.ravel()[min_idx]), int(xs.ravel()[min_idx])
        cl_xyz = full_pts.reshape(-1, 3)[min_idx]
        cl_on_robot = int(seg[mv, mu]) in self._robot_geom_ids

        fg_center, fg_is_solid, fg_border_shift = _fg_metrics(full_pts, w, h, floor_z=0.0)
        su = np.linspace(x0, x1, min(4, x1 - x0 + 1), dtype=int)
        sv = np.linspace(y0, y1, min(4, y1 - y0 + 1), dtype=int)
        gu, gv = np.meshgrid(su, sv)
        s_pts = backproj(gu.ravel(), gv.ravel())
        samples = [
            {"u": int(u), "v": int(v), "xyz": [round(float(val), 4) for val in p]}
            for u, v, p in zip(gu.ravel(), gv.ravel(), s_pts, strict=True)
        ]

        out: dict[str, Any] = {
            "camera": camera,
            "region": {"x0": x0, "y0": y0, "x1": x1, "y1": y1},
            "step": self._last_obs_step,
            "center_3d": [round(float(v), 6) for v in c_xyz],
            "closest_3d": [round(float(v), 6) for v in cl_xyz],
            "center_on_robot": c_on_robot,
            "closest_on_robot": cl_on_robot,
            "z_summary": {
                "min_m": round(float(full_z.min()), 4),
                "median_m": round(float(np.median(full_z)), 4),
                "max_m": round(float(full_z.max()), 4),
            },
            "points": samples,
            "camera_pose": {
                "pos": [round(float(v), 6) for v in cam_pos],
                "image_right_world": [round(float(v), 3) for v in cam_mat[:, 0]],
                "image_up_world": [round(float(v), 3) for v in cam_mat[:, 1]],
                "fovy_deg": round(float(fovy), 2),
            },
        }
        if fg_center is not None:
            out["fg_center_3d"] = fg_center
            out["fg_is_solid"] = fg_is_solid
        if fg_border_shift is not None:
            out["fg_border_shift"] = fg_border_shift
        if self._last_ee_snap:
            per_arm = {}
            for arm_id, ee_snap in self._last_ee_snap.items():
                ee = np.asarray(ee_snap, dtype=float)
                per_arm[arm_id] = {
                    "center_3d_rel_ee": [round(float(c_xyz[k] - ee[k]), 6) for k in range(3)],
                    "closest_3d_rel_ee": [round(float(cl_xyz[k] - ee[k]), 6) for k in range(3)],
                }
            first_id = next(iter(per_arm))
            out["rel"] = {
                "frame": "ee_snapshot",
                "ee_at_snapshot": dict(self._last_ee_snap),
                "per_arm": per_arm,
                "arm": first_id,
                **per_arm[first_id],
            }
        return out

    def native_step_remaining(self) -> int:
        return max(0, self._horizon - self._native_steps)

    def after_policy_action(self) -> str | None:
        stop = super().after_policy_action()
        if stop is None and not self.native_step_remaining():
            return "native_step_budget_exhausted"
        return stop

    def execute(self, targets: Mapping[str, Any]) -> ExecutionResult:
        return self.execute_bounded(targets, self.native_step_remaining(), math.inf)

    def execute_bounded(self, targets, remaining, deadline):
        """Re-solve the original absolute targets only while free-space motion converges."""
        if not self.closed_loop:
            return self._period(targets, self.steps_per_action)
        if remaining <= 0:
            raise RuntimeError("native_step_budget_exhausted")
        self._mj.mj_forward(self._model, self._data)
        errors = {key: np.linalg.norm(np.asarray(targets[key].pos) - self._arm_ee_pose(arm)[0])
                  for key, arm in self._arms.items()}
        total = 0
        for period in range(3):
            result = self._period(targets, remaining-total, deadline, correcting=period > 0)
            total += result.native_steps
            self._sample_contacts()
            if (result.completed or self._action_contacts or total >= remaining
                    or not self.native_step_remaining() or time.monotonic() >= deadline
                    or self.ended()):
                break
            current = {key: np.linalg.norm(np.asarray(targets[key].pos) - feedback.ee_pos)
                       for key, feedback in result.arms.items()}
            if any(error >= .005 and errors[key] - error < .0005 for key, error in current.items()):
                break
            errors = current
        return ExecutionResult(completed=result.completed, arms=result.arms, native_steps=total)

    def _period(self, targets, remaining, deadline=math.inf, *, correcting=False):
        self._mj.mj_forward(self._model, self._data)
        if not self.native_step_remaining():
            raise RuntimeError("native_step_budget_exhausted")
        self._action_contacts.clear()
        pads = {item["part"] for item in self._touching()} if self.grip_tracking else set()
        carrying = {key for key, target in targets.items() if target.gripper is None
                    and {f"{key}_fingerA", f"{key}_fingerB"} <= pads}
        q_starts: dict[str, np.ndarray] = {}
        q_goals: dict[str, np.ndarray] = {}
        grip_opens: dict[str, float] = {}
        target_positions: dict[str, np.ndarray] = {}

        for arm_id, arm in self._arms.items():
            target = targets[arm_id]
            prof = self.control_profile.arm(arm_id)
            cur_pos, cur_mat = self._arm_ee_pose(arm)
            cur_quat = quat_from_rotmat(cur_mat)

            t_pos = np.asarray(target.pos, dtype=float)
            t_quat = quat_normalize(np.asarray(target.quat_wxyz, dtype=float))
            rot_cmd_angle = quat_angle_rad(quat_mul(t_quat, _quat_conj(cur_quat)))
            if arm_id in carrying and rot_cmd_angle < 1e-3:
                # A pure translation must not twist a maintained pinch toward an old anchor.
                t_quat = cur_quat
            elif prof.orientation_anchor and rot_cmd_angle < 1e-3:
                if arm.ori_anchor is None:
                    arm.ori_anchor = cur_quat.copy()
                max_bias = math.radians(prof.orientation_anchor_max_deg)
                anchor_err = quat_angle_rad(quat_mul(arm.ori_anchor, _quat_conj(cur_quat)))
                if anchor_err > 1e-3:
                    t_quat = arm.ori_anchor if anchor_err <= max_bias else t_quat
                    if self.limit_aware and anchor_err > max_bias > 0:
                        diff = quat_mul(arm.ori_anchor, _quat_conj(cur_quat))
                        if diff[0] < 0:
                            diff = -diff
                        axis = diff[1:] / np.linalg.norm(diff[1:])
                        correction = np.r_[math.cos(max_bias/2), axis*math.sin(max_bias/2)]
                        t_quat = quat_mul(correction, cur_quat)
            else:
                arm.ori_anchor = t_quat.copy()

            t_mat = quat_to_rotmat(t_quat)
            if target.gripper is not None:
                arm.gripper_cmd_ratio = float(np.clip(float(target.gripper), 0.0, 1.0))

            q_start = np.array([float(self._data.qpos[a]) for a in arm.qpos_adrs], dtype=float)
            q_starts[arm_id] = q_start
            q_goals[arm_id] = self._solve_ik_step(arm, q_start, t_pos, t_mat, n_iters=28)
            grip_opens[arm_id] = _GRIPPER_MAX_OPEN_M * (1.0 - arm.gripper_cmd_ratio)
            target_positions[arm_id] = t_pos

        taken = 0
        n_sub = self.steps_per_action * (2 if carrying else 1)
        previous = q_starts
        for k in range(1, n_sub + 1):
            if (self._native_steps >= self._horizon or taken >= remaining
                    or time.monotonic() >= deadline or (correcting and self._action_contacts)):
                break
            if carrying and k > 1:
                touch = {item["part"] for item in self._touching()}
                if touch != pads or self._action_contacts - pads:
                    break
            alpha = min(1.0, k / max(1, n_sub - 4))
            if carrying:
                t = min(1., k / max(1, n_sub - 10))
                alpha = t * t * (3 - 2 * t)
            q_refs = {
                aid: (1.0 - alpha) * q_starts[aid] + alpha * q_goals[aid]
                for aid in self._arms
            }
            self._apply_ctrl_and_bias(q_refs, grip_opens)
            if self.limit_aware:
                self._track_reference(q_refs, previous)
                previous = q_refs
            if self._disturbance:
                positions = self._disturbance.xy(self._native_steps+1)
                self._data.mocap_pos[self._carriers, :2] = positions
                self._target_r[:2], self._target_l[:2] = positions
            self._mj.mj_step(self._model, self._data)
            self._sample_contacts()
            if self._pad_audit is not None:
                self._pad_audit.tick()
            if self._judge:
                self._judge.tick(self._data, self._hands_open(), self._native_steps + 1)
            if self._switch_judge:
                self._switch_judge.tick(self._data, self._native_steps + 1)
            if self._pad_pairs:
                if self._protected:
                    # mj_step contacts describe the pre-integration configuration.
                    self._protected.update(self._data, self._robot_geom_ids, self._native_steps)
                for cube, _, _ in self._pad_pairs:
                    if self._data.geom_xpos[cube, 2] >= self._model.geom_size[cube, 2] + 0.025:
                        self._lifted.add(cube)
                self._supported_steps = self._supported_steps + 1 if self._resting_on_pads() else 0
            self._native_steps += 1
            taken += 1
            # Forward dynamics updates solver state. Keep the live cadence
            # during headless replay so rendering cannot change the trajectory.
            if k % 4 == 0 and k < n_sub:
                self._mj.mj_forward(self._model, self._data)
                if self._live_frame_cb is None:
                    continue
                viewer_obj = getattr(self._live_frame_cb, "__self__", None)
                prim = (
                    viewer_obj.primary_camera()
                    if hasattr(viewer_obj, "primary_camera")
                    else None
                )
                default_cam = self.observation_profile.cameras[0].name
                self._live_frame_cb(self._native_steps, self._render_rgb_frames((prim or default_cam,)))
                self._last_live_t = time.monotonic()

        self._mj.mj_forward(self._model, self._data)
        if self._protected:
            self._protected.update(self._data, self._robot_geom_ids, self._native_steps)
        arms_fb: dict[str, ArmFeedback] = {}
        all_ok = True
        for arm_id, arm in self._arms.items():
            new_pos, new_mat = self._arm_ee_pose(arm)
            new_quat = quat_from_rotmat(new_mat)
            done = bool(np.linalg.norm(target_positions[arm_id] - new_pos) < 5e-3)
            all_ok = all_ok and done
            arms_fb[arm_id] = ArmFeedback(
                arm_id=arm_id,
                completed=done,
                ee_pos=(float(new_pos[0]), float(new_pos[1]), float(new_pos[2])),
                ee_quat_wxyz=tuple(float(v) for v in new_quat),
                gripper_ratio=round(self._arm_gripper_ratio(arm), 6),
            )
        return ExecutionResult(
            completed=all_ok,
            arms=arms_fb,
            native_steps=taken,
        )

    def status(self) -> Mapping[str, Any]:
        return {
            "task_name": self._task_name,
            "success": self.ended(),
            "language_instruction": self._description,
        }

    def _hands_open(self) -> bool:
        return all(self._arm_gripper_ratio(arm) <= 0.15 for arm in self._arms.values())

    def _resting_on_pads(self) -> bool:
        """Independent simulator evaluation. No goal positions are sent to the policy."""
        pairs = self._pad_pairs
        if self._signal:
            if self._protected.violation is not None or not self._protected.clear(
                self._data, self._robot_geom_ids
            ):
                return False
            pairs = [self._pad_pairs[self._signal.active]]
        if self._lifted != {cube for cube, _, _ in pairs} or not self._hands_open():
            return False
        m, d = self._model, self._data
        contacts = {tuple(sorted((int(c.geom1), int(c.geom2)))) for c in d.contact if c.dist <= 0}
        for cube, pad, dof in pairs:
            if tuple(sorted((cube, pad))) not in contacts:
                return False
            robot = self._robot_geom_ids if self._signal else self._touching_map
            if any(tuple(sorted((cube, link))) in contacts for link in robot):
                return False
            # Project the rotated box onto the two horizontal pad axes.
            footprint = np.abs(d.geom_xmat[cube].reshape(3, 3)[:2]) @ m.geom_size[cube]
            offset = np.abs(d.geom_xpos[cube, :2] - d.geom_xpos[pad, :2])
            if np.any(offset + footprint > m.geom_size[pad, :2]):
                return False
            if (np.linalg.norm(d.qvel[dof:dof+3]) > 0.03
                    or np.linalg.norm(d.qvel[dof+3:dof+6]) > 1.0):
                return False
        return True

    def ended(self) -> bool:
        self._mj.mj_forward(self._model, self._data)
        if self._switch_judge:
            return self._switch_judge.complete
        if self._judge:
            return (self._judge.stack_steps >= self._judge.stack_required
                    and self._judge.stable(self._data, self._hands_open()))
        if self._pad_pairs:
            if self._disturbance and self._native_steps < self._disturbance.end:
                return False
            return self._supported_steps >= self._rest_steps and self._resting_on_pads()
        cr = np.asarray(self._data.xpos[self._cube_r_body], dtype=float)
        cl = np.asarray(self._data.xpos[self._cube_l_body], dtype=float)
        ok_r = (
            float(abs(cr[0] - self._target_center[0])) <= 0.048
            and float(abs(cr[1])) <= 0.120
            and cr[2] <= 0.036
        )
        ok_l = (
            float(abs(cl[0] - self._target_center[0])) <= 0.048
            and float(abs(cl[1])) <= 0.120
            and cl[2] <= 0.036
        )
        released = all(self._arm_gripper_ratio(arm) < 0.35 for arm in self._arms.values())
        return bool(ok_r and ok_l and released)

    def result(self) -> Mapping[str, Any]:
        out: dict[str, Any] = (
            {"success": True, "reason": "task_complete"}
            if self.ended()
            else {"success": False, "reason": "in_progress"}
        )
        if self._switch_judge:
            out["scene_gt"] = {"switches": self._switch_judge.report()}
            return out
        cr = np.asarray(self._data.xpos[self._cube_r_body], dtype=float)
        cl = np.asarray(self._data.xpos[self._cube_l_body], dtype=float)
        out["scene_gt"] = {
            "cube_right_pos": [round(float(v), 4) for v in cr],
            "cube_left_pos": [round(float(v), 4) for v in cl],
        }
        if self._disturbance:
            out["scene_gt"]["pad_motion"] = self._disturbance.report(self._native_steps)
        if self._signal:
            out["scene_gt"]["selective"] = {
                "cue_side": ["right", "left"][self._signal.cue],
                "required_side": ["right", "left"][self._signal.active],
                "protected": self._protected.report(),
            }
        if self._judge:
            out["scene_gt"].update(self._judge.result())
        elif self._pad_pairs:
            out["scene_gt"].update(
                target_right=self._target_r.tolist(),
                target_left=self._target_l.tolist(),
                cubes_lifted=len(self._lifted),
                supported_steps=self._supported_steps,
                required_steps=self._rest_steps,
            )
        else:
            out["scene_gt"]["target_center"] = [round(float(v), 4) for v in self._target_center]
        return out

    def close(self) -> None:
        if getattr(self, "_renderer", None) is not None:
            try:
                self._renderer.close()
            except Exception:
                pass
            self._renderer = None
