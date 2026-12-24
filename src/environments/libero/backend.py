"""LIBERO environment adapter (Phase 1, single-world under WSL2 — D-016).

Implements the EpisodeBackend interface over LIBERO's OffScreenRenderEnv
(robosuite 1.4.0 + mujoco 2.3.7). All libero/robosuite imports are LOCAL so the
registry can import this module without LIBERO installed (the tool env), and
the WSL `libero` env provides them at runtime.

Verified conventions (probes on 2026-11-29, see scripts/wsl_libero_probe*.sh):
- _pose_obs converts the flange from xyzw to tool wxyz; obs["robot0_gripper_qpos"] is ±symmetric.
- OSC controller input is per-control-block delta in [-1,1], mapped to
  ±0.05 m translation / ±0.5 rad rotation per block; actual EE motion is
  velocity-limited (~0.1-0.15 m/s), so deltas are realized over several
  blocks — hence the local remaining-delta servo below.
- Gripper input: +1 closes, -1 opens (PandaGripper); ratio maps as
  input = 2*ratio - 1 (ratio 1 = closed).
- Object ground-truth obs keys are deliberately NOT exposed (contract).
"""

from __future__ import annotations

import math
from collections.abc import Callable, Mapping
from pathlib import Path
from typing import Any

import numpy as np

from control.pose import quat_from_rotmat, quat_mul, quat_normalize
from environments.backend import (
    ArmFeedback,
    ArmTarget,
    ConfigError,
    ControlProfile,
    ExecutionResult,
    Observation,
    ObservationProfile,
)
from recording.frames import depth_to_rgb

_TRANSLATION_OUTPUT_MAX_M = 0.05  # robosuite OSC output_max for translation
_ROTATION_OUTPUT_MAX_RAD = 0.5  # robosuite OSC output_max for rotation
_EPS = 1e-6


def _raised_ring(points, aim):
    """Fit a horizontal ridge around a measured depression in a bounded depth window."""
    if points.shape[1] < 12 or not np.isfinite(points).all():
        return None
    xy, z = points[:2].T, points[2]
    top = z.max()
    span = top - z.min()
    if not 0.025 <= span <= 0.35:
        return None
    band = min(0.007, span * 0.14)
    high = xy[z >= top - band]
    if len(high) < 8:
        return None
    # Candidate centers must themselves have a low surface measurement.
    low = xy[z < top - 0.45 * span]
    candidates = low[np.argsort(np.linalg.norm(low - aim, axis=1))[:128]]
    best = None
    for center in candidates:
        delta = high - center
        distances = np.linalg.norm(delta, axis=1)
        if distances.min() < 0.015:
            continue
        # A clipped rim must still cover more than a semicircle.
        sectors = ((np.arctan2(delta[:, 1], delta[:, 0]) + np.pi) * (4 / np.pi)).astype(int) % 8
        radii = np.full(8, np.inf)
        np.minimum.at(radii, sectors, distances)
        radius = np.median(radii[np.isfinite(radii)])
        if not 0.025 <= radius <= 0.10 or distances.min() < 0.65 * radius:
            continue
        support = np.abs(radii - radius) <= 0.21 * radius
        if support.sum() < 5 or np.linalg.norm(center - aim) > 1.25 * radius:
            continue
        if np.mean(z[np.linalg.norm(xy - center, axis=1) < 0.5 * radius]) > top - 0.4 * span:
            continue
        score = (support.sum(), -np.std(radii[support]) - 0.05 * np.linalg.norm(center - aim))
        if best is None or score > best[0]:
            best = score, center, radius
    if best is None:
        return None
    _, center, radius = best
    return {"center_xy": center.round(5).tolist(), "radius_m": round(float(radius), 5),
            "top_z": round(float(top), 5)}


def _tilted_ring(points, center):
    """Fit a sloping rim around a depression, preserving world height for clearance."""
    if points.shape[1] < 100 or not np.isfinite(points).all():
        return None
    xy, z = points[:2].T, points[2]
    if center[2] - z.min() < 0.025 or not 0.025 <= z.max() - center[2] < 0.10:
        return None
    offset = xy - center[:2]
    sectors = np.floor(np.arctan2(offset[:, 1], offset[:, 0]) * 6 / np.pi).astype(int) % 12
    # The highest sample in every sector must belong to one sloped ridge.
    if np.unique(sectors).size < 12:
        return None
    peaks = np.array([np.argmax(np.where(sectors == k, z, -np.inf)) for k in range(12)])
    if np.min(z[peaks]) - center[2] < 0.015:
        return None
    design = np.column_stack((offset[peaks], np.ones(12)))
    plane, _, rank, _ = np.linalg.lstsq(design, z[peaks], rcond=None)
    if (rank < 3 or not 0.10 <= np.linalg.norm(plane[:2]) <= 0.50
            or np.max(np.abs(design @ plane - z[peaks])) > 0.006):
        return None
    # Level only the sensor patch for the circularity test. Keep the real
    # ridge height and local bottom in the result.
    local = z >= center[2] - 0.012
    leveled = points[:, local].copy()
    leveled[2] -= offset[local] @ plane[:2]
    ring = _raised_ring(leveled, center[:2])
    if not ring:
        return None
    origin = np.asarray(ring["center_xy"])
    radius = ring["radius_m"]
    radial_error = np.linalg.norm(xy[peaks] - origin, axis=1) - radius
    if (np.max(np.abs(radial_error)) > 0.25 * radius
            or np.linalg.norm(origin - center[:2]) > 0.4 * radius):
        return None
    strip = xy[np.abs(xy[:, 0] - origin[0]) < 0.018, 1] - origin[1]
    return {
        **ring, "base_z": round(float(z[local].min()), 5), "top_z": round(float(z.max()), 5),
        "level_z": round(float(plane[2] + (origin - center[:2]) @ plane[:2]), 5),
        "slope_xy": plane[:2].round(5).tolist(),
        "observed_y_m": [round(float((s * strip).max(initial=0)), 5) for s in (-1, 1)],
    }


def _recessed_ring(points, center):
    """Find the first continuous rim inside a taller, separate boundary.

    A global maximum can belong to the surrounding wall. Follow radial
    profiles from the measured depression to their first outward drops,
    then fit the ridge independently on the corresponding depth band.
    """
    if points.shape[1] < 100 or not np.isfinite(points).all():
        return None
    xy, z = points[:2].T, points[2]
    if z.max() - center[2] < 0.030:
        return None
    offset = xy - center[:2]
    distance = np.linalg.norm(offset, axis=1)
    sectors = np.floor(np.arctan2(offset[:, 1], offset[:, 0]) * 8 / np.pi).astype(int) % 16
    peaks = []
    for sector in range(16):
        idx = np.flatnonzero(sectors == sector)
        idx = idx[np.argsort(distance[idx])]
        heights = z[idx]
        falls = np.flatnonzero(np.maximum.accumulate(heights) - heights >= 0.018)
        if not len(falls):
            continue
        peak = idx[np.argmax(heights[:falls[0]])]
        if 0.02 <= distance[peak] <= 0.10 and 0.022 <= z[peak] - center[2] < 0.09:
            peaks.append(z[peak])
    if len(peaks) < 10:
        return None
    level = np.median(peaks)
    if np.count_nonzero(np.abs(peaks - level) <= 0.004) < 10:
        return None
    local = points[:, (z <= level + 0.003) & (z >= center[2] - 0.020)]
    ring = _raised_ring(local, center[:2])
    if not ring:
        return None
    above = z > ring["top_z"] + 0.004
    x, y = ring["center_xy"]
    if (above.sum() < 6 or abs(level - ring["top_z"]) > 0.004
            or math.dist(center[:2], (x, y)) > ring["radius_m"] * 0.4
            or np.any(above & (np.linalg.norm(xy - [x, y], axis=1) < ring["radius_m"]))):
        return None
    # Distances along both directions of world Y stop at the nearest high
    # neighbor or at the observed edge. Unseen space earns no clearance.
    reach = []
    for sign in (-1, 1):
        along = sign * (xy[:, 1] - y)
        strip = (np.abs(xy[:, 0] - x) <= 0.018) & (along > 0)
        limit = along[strip].max(initial=0.0)
        reach.append(round(float(along[strip & above].min(initial=limit)), 5))
    return {**ring, "base_z": round(float(local[2].min()), 5), "observed_y_m": reach}


def load_init_states(suite: Any, task_index: int):
    """Load LIBERO init states with an explicit torch.load (torch>=2.6 defaults
    weights_only=True and the files contain numpy arrays)."""
    import torch  # local import; provided by the sim env

    task = suite.tasks[task_index]
    from libero.libero import get_libero_path

    path = Path(get_libero_path("init_states")) / task.problem_folder / task.init_states_file
    return torch.load(path, weights_only=False)


def _axis_angle_from_quat(q_wxyz: np.ndarray) -> np.ndarray:
    """Rotation vector (axis * angle) of a wxyz quaternion, angle in [0, pi]."""
    w = float(np.clip(q_wxyz[0], -1.0, 1.0))
    angle = 2.0 * np.arccos(w)
    s = float(np.linalg.norm(q_wxyz[1:]))
    if s < _EPS:
        return np.zeros(3)
    axis = q_wxyz[1:] / s
    return axis * angle


def _quat_from_axis_angle(rotvec: np.ndarray) -> np.ndarray:
    angle = float(np.linalg.norm(rotvec))
    if angle < _EPS:
        return np.array([1.0, 0.0, 0.0, 0.0])
    axis = rotvec / angle
    half = angle / 2.0
    return np.concatenate([[np.cos(half)], np.sin(half) * axis])


def _work_surface_z(workspace) -> float | None:
    """Calibrate Z from fixed workcell geometry, independent of movable objects."""
    arena = getattr(getattr(workspace, "model", None), "mujoco_arena", None)
    floor = getattr(arena, "floor_body", None)
    if floor is not None:
        # The placement initializer can be below the physical support plane.
        # A horizontal plane has zero thickness. Its position is body-relative.
        plane = floor.find("./geom[@type='plane']")
        if plane is None:
            return None
        height = 0.0
        for frame in (floor, plane):
            if any(frame.get(k) is not None for k in ("quat", "euler", "axisangle", "xyaxes", "zaxis")):
                return None  # A tilted surface needs a spatial calibration.
            try:
                _, _, z = map(float, frame.get("pos", "0 0 0").split())
            except ValueError:
                return None
            height += z
        return height if math.isfinite(height) else None
    if getattr(workspace, "floor_offset", None) is not None:
        return None
    # Table arenas provide their calibrated surface in world coordinates.
    for source, key in ((arena, "table_top_abs"), (workspace, "table_offset"),
                        (arena, "table_offset"), (workspace, "workspace_offset")):
        value = getattr(source, key, None)
        if value is not None and len(value) >= 3 and math.isfinite(float(value[2])):
            return float(value[2])
    return None


def _scene_contacts(data, parts):
    """Yield only contacts crossing the robot boundary, including late pairs."""
    for i in range(int(data.ncon)):
        con = data.contact[i]
        g1, g2 = int(con.geom1), int(con.geom2)
        first, second = parts.get(g1), parts.get(g2)
        if first and not second:
            yield first, g2, con
        elif second and not first:
            yield second, g1, con


def _gripper_ratio(qpos: np.ndarray, max_open: float) -> float:
    """Normalize the separation of the two opposed finger slides.

    Under load one finger can move while the other remains stationary.
    """
    left, right = qpos
    return float(np.clip(1.0 - abs(float(left - right)) / (2 * max_open), 0.0, 1.0))


def _tool_quaternion(xyzw) -> np.ndarray:
    """Map the flange sensor to the contract's tool frame (approach along -Z).

    Robosuite serializes the body quaternion as xyzw. On this gripper the
    fingers extend along body +Z, so rotate the *local* frame by pi about X.
    Right multiplication leaves world-frame rotation deltas unchanged.
    """
    x, y, z, w = xyzw
    return quat_normalize([x, -w, -z, y])  # [w,x,y,z] * [0,-1,0,0]


def _gripper_reached(command, ratio, tolerance):
    """An omitted command leaves the previous grip latched without a new goal."""
    return command is None or abs(command - ratio) <= tolerance


def _tilt_deg(q_wxyz: np.ndarray) -> float:
    """v1.5 (D-029): angle (degrees) between the gripper's grasp-approach
    axis and world −Z (straight down).

    In the tool frame returned by _pose_obs, at the settled init
    pose the EE's local z-axis points world +Z (0.998) — the jaws approach
    along local −z — so the tilt is arccos(R[2,2]) of the EE rotation:
    0° = pointing straight down (vertical tabletop grasp), 90° = horizontal.
    """
    w, x, y, z = np.asarray(q_wxyz, dtype=float) / max(np.linalg.norm(q_wxyz), _EPS)
    r22 = 1.0 - 2.0 * (x * x + y * y)
    return round(float(np.degrees(np.arccos(np.clip(r22, -1.0, 1.0)))), 2)


def _tilt_axis_deg(q_wxyz: np.ndarray) -> float | None:
    """v1.5 (D-048): the AZIMUTH of the grasp-approach axis's lean, degrees,
    world frame (+x = 0°, +y = 90°) — WHICH WAY the wrist leaned, the half of
    the orientation state that `tilt_deg` (the magnitude) alone cannot give.
    Undefined when the grasp axis is near vertical (tilt ~0°): returns None.
    """
    w, x, y, z = np.asarray(q_wxyz, dtype=float) / max(np.linalg.norm(q_wxyz), _EPS)
    # the grasp-approach axis (local -z) in world frame:
    ax = -(2.0 * (x * z + w * y))
    ay = -(2.0 * (y * z - w * x))
    if float(np.hypot(ax, ay)) < 0.05:  # within ~3° of vertical: no lean
        return None
    return round(float(np.degrees(np.arctan2(ay, ax))) % 360.0, 1)


class LiberoBackend:
    """EpisodeBackend over one LIBERO task episode.

    Task spec: "<suite>/<task_index>" e.g. "libero_spatial/0".
    """

    def __init__(
        self,
        task_spec: str,
        control_profile: ControlProfile,
        observation_profile: ObservationProfile,
        seed: int,
        init_state_index: int = 0,
        control_freq: int = 20,
        horizon: int = 1000,
        steps_per_action: int = 10,
        camera_heights: int | list[int] = 128,
        camera_widths: int | list[int] = 128,
    ):
        try:
            suite_name, index_str = task_spec.split("/")
            task_index = int(index_str)
        except ValueError as exc:
            raise ConfigError(
                f"libero task spec {task_spec!r} must look like '<suite>/<index>', e.g. 'libero_spatial/0'"
            ) from exc

        from libero.libero import benchmark
        from libero.libero.envs import OffScreenRenderEnv

        self.control_profile = control_profile
        self.observation_profile = observation_profile
        self.steps_per_action = max(1, int(steps_per_action))

        self.suite = benchmark.get_benchmark_dict()[suite_name]()
        if not (0 <= task_index < self.suite.get_num_tasks()):
            raise ConfigError(
                f"task index {task_index} out of range for {suite_name} "
                f"({self.suite.get_num_tasks()} tasks)"
            )
        self.task_name = self.suite.get_task_names()[task_index]
        bddl_file = self.suite.get_task_bddl_file_path(task_index)

        self.identity = {
            "benchmark": "libero",
            "task": task_spec,
            "task_name": self.task_name,
            "episode": f"{task_spec}@seed{seed}/init{init_state_index}",
            "seed": seed,
            "init_state_index": init_state_index,
        }

        self._env = OffScreenRenderEnv(
            bddl_file_name=bddl_file,
            camera_names=[c.name for c in observation_profile.cameras],
            camera_heights=camera_heights,
            camera_widths=camera_widths,
            camera_depths=observation_profile.depth,
            control_freq=control_freq,
            horizon=horizon,
        )
        self._env.seed(seed)
        self._env.reset()
        init_states = load_init_states(self.suite, task_index)
        if init_state_index >= len(init_states):
            raise ConfigError(
                f"init_state_index {init_state_index} out of range ({len(init_states)} available)"
            )
        self._env.set_init_state(init_states[init_state_index])
        self._surface_z = _work_surface_z(getattr(self._env, "env", None))

        # v1.4 (D-027): SETTLE the scene. LIBERO init states place objects at
        # non-resting poses (verified: the bowl hangs ~7 cm above the table and
        # falls as soon as physics advances — grasp-envelope probe
        # wsl_probe_grasp.sh). Without settling, every episode began with the
        # scene in free-fall and object heights drifted between the init
        # declaration and the first observation.
        settle_action = np.zeros(self._env_action_dim(), dtype=np.float64)
        settle_steps = 0
        for _ in range(10):
            self._env.step(settle_action)
            settle_steps += 1
        self._settle_steps = settle_steps

        # D-037: rotation-authority override for the orientation hold. LIBERO's
        # wrapper hardcodes its controller config, so the stock OSC rotation
        # gain cannot be raised at construction; the hold's restoring authority
        # is then too soft to counter contact-induced drift (D-032: per-block
        # restoring response ~ the passive drift rate). Applied AFTER reset()
        # because hard_reset re-creates the controllers. The profile's
        # orientation_kp overrides the rotation channels (kp indices 3:6); kp
        # scales kd (kd = 2*sqrt(kp)*damping_ratio) elementwise, so kd follows
        # via the same per-element ratio. Position gains stay stock. Generic:
        # any arm with orientation_kp set gets the override; the field is
        # simply ignored by backends with no such channel.
        for arm in self.control_profile.arms:
            if arm.orientation_kp is None:
                continue
            ctrl = self._find_osc_controller(arm.arm_id)
            if ctrl is None:
                raise ConfigError(
                    f"orientation_kp set for arm {arm.arm_id!r} but the backend "
                    f"exposes no kp-based controller for it"
                )
            kp = np.asarray(ctrl.kp, dtype=float)
            kd = np.asarray(ctrl.kd, dtype=float)
            new_kp = kp.copy()
            new_kp[3:6] = arm.orientation_kp
            ctrl.kp = new_kp
            ctrl.kd = kd * np.sqrt(new_kp / kp)

        # dynamic gripper limits from the model's joint range
        self._max_open = self._read_gripper_max_open()
        self._native_steps = self._settle_steps
        self._ori_anchor = None  # D-051: the orientation anchor
        self._horizon = horizon

        # v1.1 depth state (D-019), amended by D-028: captured at observe time,
        # answered from the same snapshot. Verified conventions (probes
        # wsl_probe_depth*.sh, wsl_probe_rayverify.sh, wsl_probe_raygrid2.sh):
        #   depth buffer = raw GL window depth -> meters via the render
        #   context's frustum_near/far (GL perspective linearization)
        #   camera axes = cam_xmat COLUMNS; camera looks along -Z_cam;
        #   u = cx + f*(X.rel)/z, v = cy - f*(Y.rel)/z (mj_ray-verified);
        #   frames arrive in raw GL BOTTOM-LEFT origin -> flipped once at
        #   capture (D-028) so buffers and PNGs are top-left image coords.
        self._last_depth: dict[str, np.ndarray] = {}
        self._camera_frames: dict[str, dict[str, Any]] = {}

        # v1.5 (D-036): classify the robot's collision geoms ONCE (robosuite
        # provides the finger/pad/hand breakdown) — `_touching()` reports
        # mujoco contacts between these geoms and the scene, per observe.
        self._touching_map: dict[int, str] = {}
        self._build_touching_map()
        self._action_contacts: set[str] = set()

        # remaining-delta servo state (set by execute())
        self._remaining_pos = np.zeros(3)
        self._remaining_rot = np.zeros(3)
        # Initialize once from the settled aperture, as for an explicit initial ratio.
        # After reset, retain the command even when contact limits measured closure.
        initial = self._pose_obs()["robot0_gripper_qpos"]
        self._last_gripper_input = 2.0 * round(_gripper_ratio(initial, self._max_open), 6) - 1.0
        self._pos_anchor: np.ndarray | None = None  # D-038 position hold anchor
        self._ori_anchor: np.ndarray | None = None  # D-051 orientation hold anchor
        self._live_frame_cb: Callable[[int, Mapping[str, Any]], None] | None = None

    def set_live_frame_callback(
        self, cb: Callable[[int, Mapping[str, Any]], None] | None
    ) -> None:
        self._live_frame_cb = cb

    # -- internals ----------------------------------------------------------
    def _env_action_dim(self) -> int:
        """Action vector length (the adapter's execute() layout is the
        single-arm Panda OSC block: 3 pos + 3 rot + 1 gripper = 7)."""
        env = self._env
        for candidate in (env, getattr(env, "env", None)):
            v = getattr(candidate, "action_dim", None)
            if isinstance(v, int) and v > 0:
                return v
        return 7

    def _build_touching_map(self) -> None:
        """v1.5 (D-036): geom id → part label, from robosuite's blessed sets
        (`important_geoms` gives left/right finger + pads; `contact_geoms`
        adds the hand; arm bodies are the robot0-prefixed ones)."""
        import mujoco

        sim = self._env.sim
        model = sim.model._model if hasattr(sim.model, "_model") else sim.model
        robot = self._env.env.robots[0]
        for part, names in getattr(robot.gripper, "important_geoms", {}).items():
            for name in names:
                gid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, name)
                if gid >= 0:
                    self._touching_map.setdefault(gid, part)
        for name in getattr(robot.gripper, "contact_geoms", []):
            gid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, name)
            if gid >= 0:
                self._touching_map.setdefault(gid, "hand")
        for gid in range(model.ngeom):
            body = int(model.geom_bodyid[gid])
            body_name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, body) or ""
            if body_name.startswith("robot0"):
                self._touching_map.setdefault(gid, "arm")

    def native_step_remaining(self) -> int | None:
        """D-047: the native env's own episode horizon budget, if it has one.

        LIBERO terminates episodes at `horizon` robosuite timesteps (verified:
        an E2E run died at 609 with our budget at 3000) — the session's native
        budget must be min(ours, this).
        """
        env = getattr(self._env, "env", None) or self._env
        horizon = getattr(env, "horizon", None)
        timestep = getattr(env, "timestep", None)
        if horizon is None or timestep is None:
            return None
        return max(0, int(horizon) - int(timestep))

    supports_reachability = True

    def check_reachability(self, arm, target_xyz):
        from environments.reachability import probe

        robot = self._env.env.robots[0]
        sim = self._env.sim
        model = getattr(sim.model, "_model", sim.model)
        joints = [model.joint(name).id for name in robot.robot_model.joints]
        return probe(model, getattr(sim.data, "_data", sim.data), robot.eef_site_id, joints, target_xyz)

    def placement_snapshot(self):
        from environments.placement import placement_snapshot

        sim = self._env.sim
        return placement_snapshot(getattr(sim.model, "_model", sim.model),
                                  getattr(sim.data, "_data", sim.data), self._touching_map)

    def _touching(self) -> list[dict[str, Any]]:
        """v1.5 (D-036): live robot↔scene contact list from mujoco.

        Each entry: part (left_finger/right_finger/left_fingerpad/
        right_fingerpad/hand/arm), other (the other geom's BODY name),
        point (world xyz). GENERIC robot-level sensing — the model uses it
        to tell a real two-jaw pinch from a one-jaw edge push after a close.
        """
        import mujoco

        sim = self._env.sim
        model = sim.model._model if hasattr(sim.model, "_model") else sim.model
        out: list[dict[str, Any]] = []
        # Static scene contacts can precede every finger contact. Cap only the output.
        for part, other_g, con in _scene_contacts(sim.data, self._touching_map):
            body = int(model.geom_bodyid[other_g])
            other = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, body) or f"geom_{other_g}"
            out.append(
                {
                    "part": part,
                    "other": other,
                    "point": [round(float(v), 4) for v in np.asarray(con.pos, dtype=float)],
                }
            )
            if len(out) >= 6:
                break
        return out

    def _pose_obs(self) -> dict[str, Any]:
        obs = self._env.env._get_observations()
        return {**obs, "robot0_eef_quat": _tool_quaternion(obs["robot0_eef_quat"])}

    def _read_gripper_max_open(self) -> float:
        # Calibrate from the robot's two slides only. Articulated furniture
        # can have equally plausible ranges that change between scenes.
        model = self._env.sim.model
        joints = self._env.env.robots[0].gripper_joints
        widths = [float(np.ptp(model.jnt_range[model.joint_name2id(name)])) for name in joints]
        if len(widths) != 2 or min(widths) <= 0:
            raise ConfigError("Expected two opposed finger slides with known travel")
        return sum(widths) / 2

    def _capture_camera_frames(self, obs: Mapping[str, Any]) -> None:
        """Capture depth buffers + camera poses for the CURRENT observation."""
        if not self.observation_profile.depth:
            return
        sim = self._env.sim
        ctx = getattr(sim, "_render_context_offscreen", None)
        scn = getattr(ctx, "scn", None)
        znear = float(scn.camera[0].frustum_near) if scn is not None else 0.01
        zfar = float(scn.camera[0].frustum_far) if scn is not None else 10.0
        self._znear, self._zfar = znear, zfar
        for cam in self.observation_profile.cameras:
            key = f"{cam.name}_depth"
            if key not in obs:
                continue
            camid = sim.model.camera_name2id(cam.name)
            # v1.4 (D-028): robosuite hands camera frames over in raw GL
            # bottom-left origin — VERIFIED by mj_ray-vs-depth grid (median
            # |ray−depth| 0.358 m as-read vs 0.035 m flipped). Flip once at
            # capture so every consumer (PNGs to the model, depth
            # back-projection) works in top-left image coordinates.
            self._last_depth[cam.name] = np.flipud(
                np.asarray(obs[key], dtype=np.float32)[:, :, 0]
            )
            self._camera_frames[cam.name] = {
                "pos": [float(v) for v in np.asarray(sim.data.cam_xpos)[camid]],
                "xmat": [float(v) for v in np.asarray(sim.data.cam_xmat)[camid].reshape(9)],
                "fovy_deg": float(sim.model.cam_fovy[camid]),
                "znear": znear,
                "zfar": zfar,
                "width": cam.width,
                "height": cam.height,
            }

    def _floor_z(self) -> float | None:
        return self._surface_z

    def _proprio(self) -> dict[str, Any]:
        obs = self._pose_obs()
        quat = [float(v) for v in obs["robot0_eef_quat"]]
        ee_pos = [float(v) for v in obs["robot0_eef_pos"]]
        arm: dict[str, Any] = {
            "ee_pos": ee_pos,
            "ee_quat_wxyz": quat,
            "gripper_ratio": round(_gripper_ratio(obs["robot0_gripper_qpos"], self._max_open), 6),
            "tilt_deg": _tilt_deg(np.asarray(quat, dtype=float)),
            "tilt_axis_deg": _tilt_axis_deg(np.asarray(quat, dtype=float)),
        }
        floor_z = self._floor_z()
        if floor_z is not None:
            arm["ee_z_above_floor_m"] = round(ee_pos[2] - floor_z, 4)
        return {"arms": {"robot0": arm}}

    def _frames(self) -> dict[str, np.ndarray]:
        obs = self._pose_obs()
        frames: dict[str, np.ndarray] = {}
        for cam in self.observation_profile.cameras:
            key = f"{cam.name}_image"
            if key not in obs:
                raise ConfigError(
                    f"camera {cam.name!r} is not available in the environment observation "
                    f"(arena may not define it); configured cameras: "
                    f"{[c.name for c in self.observation_profile.cameras]}"
                )
            frames[cam.name] = np.asarray(obs[key], dtype=np.uint8)
        return frames

    # -- EpisodeBackend ------------------------------------------------------
    def observe(self) -> Observation:
        obs = self._pose_obs()
        self._capture_camera_frames(obs)
        frames: dict[str, np.ndarray] = {}
        for cam in self.observation_profile.cameras:
            key = f"{cam.name}_image"
            if key not in obs:
                raise ConfigError(
                    f"camera {cam.name!r} is not available in the environment observation "
                    f"(arena may not define it); configured cameras: "
                    f"{[c.name for c in self.observation_profile.cameras]}"
                )
            # v1.4 (D-028): raw GL bottom-left origin — flip to top-left (see
            # _capture_camera_frames for the verification)
            frames[cam.name] = np.flipud(np.asarray(obs[key], dtype=np.uint8))
            if self.observation_profile.wants_depth_image(cam.name) and cam.name in self._last_depth:
                buf = self._last_depth[cam.name].astype(np.float64)
                meta = self._camera_frames[cam.name]
                zn, zf = meta["znear"], meta["zfar"]
                ndc = 2.0 * buf - 1.0
                denom = zf + zn - ndc * (zf - zn)
                denom = np.where(np.abs(denom) < 1e-9, 1e-9, denom)
                z_m = np.minimum(2.0 * zn * zf / denom, 1e6)
                frames[f"{cam.name}_depth"] = depth_to_rgb(z_m)
        ee_pos = np.asarray(obs["robot0_eef_pos"], dtype=float)
        arm: dict[str, Any] = {
            "ee_pos": [round(v, 6) for v in ee_pos],
            "ee_quat_wxyz": [
                round(v, 6) for v in np.asarray(obs["robot0_eef_quat"], dtype=float)
            ],
            "gripper_ratio": round(
                _gripper_ratio(obs["robot0_gripper_qpos"], self._max_open), 6
            ),
            "jaw_travel_m": round(float(np.ptp(obs["robot0_gripper_qpos"])), 6),
            "tilt_deg": _tilt_deg(np.asarray(obs["robot0_eef_quat"], dtype=float)),
            "tilt_axis_deg": _tilt_axis_deg(np.asarray(obs["robot0_eef_quat"], dtype=float)),
        }
        floor_z = self._floor_z()
        if floor_z is not None:
            arm["ee_z_above_floor_m"] = round(float(ee_pos[2]) - floor_z, 4)
        proprio = {
            "arms": {"robot0": arm},
            # v1.5 (D-036): live robot↔scene contacts (finger1 vs finger2 tells
            # a real pinch from a one-jaw edge push)
            "touching": self._touching(),
            "contact_parts_during_action": sorted(self._action_contacts),
        }
        return Observation(step=self._native_steps, frames=frames, proprio=proprio)

    # -- v1.1 depth (D-019) ---------------------------------------------------
    def depth_query(
        self,
        camera: str,
        region: dict[str, int],
    ) -> dict[str, Any]:
        """Back-project a bounded region from the SAVED depth snapshot.

        Conventions verified empirically (scripts/wsl_probe_depth*.sh,
        wsl_probe_rayverify.sh, wsl_probe_raygrid2.sh): raw GL window depth ->
        meters via the render context's frustum near/far; camera axes =
        cam_xmat COLUMNS; camera looks along -Z_cam; image rows go DOWN while
        mujoco's Y_cam points up, so u = cx + f*(X.rel)/z and v = cy -
        f*(Y.rel)/z; arrays indexed [v, u]. Frames are FLIPPED to top-left
        origin at capture (D-028) — the buffer here is already in image
        coordinates.
        """
        if camera not in self._last_depth or camera not in self._camera_frames:
            raise ConfigError(f"no saved depth snapshot for camera {camera!r}")
        buf = self._last_depth[camera]
        frame = self._camera_frames[camera]
        x0, y0, x1, y1 = region["x0"], region["y0"], region["x1"], region["y1"]
        block = buf[y0 : y1 + 1, x0 : x1 + 1].astype(np.float64)

        zn, zf = frame["znear"], frame["zfar"]
        ndc = 2.0 * block - 1.0
        denom = zf + zn - ndc * (zf - zn)
        denom = np.where(np.abs(denom) < 1e-9, 1e-9, denom)
        z = 2.0 * zn * zf / denom
        z = np.minimum(z, 1e6)  # background hits the far plane

        h, w = frame["height"], frame["width"]
        f = 0.5 * h / np.tan(np.radians(frame["fovy_deg"]) / 2.0)
        cx, cy = (w - 1) / 2.0, (h - 1) / 2.0
        xmat = np.asarray(frame["xmat"], dtype=float).reshape(3, 3)
        X, Y, Z = xmat[:, 0], xmat[:, 1], xmat[:, 2]
        fwd = -Z
        pos = np.asarray(frame["pos"], dtype=float)

        def back_project(us, vs, zs):
            rel = (
                X[:, None] * ((np.asarray(us, dtype=float) - cx) * zs / f)
                - Y[:, None] * ((np.asarray(vs, dtype=float) - cy) * zs / f)
                + fwd[:, None] * zs
            )
            return pos[:, None] + rel

        uc, vc = (x0 + x1) / 2.0, (y0 + y1) / 2.0
        zc = float(z[int(round(vc)) - y0, int(round(uc)) - x0])
        center_3d = [round(float(v), 6) for v in back_project([uc], [vc], np.array([zc]))[:, 0]]

        # nearest-surface point in the region (hollow objects: interior pixels
        # read deeper than the rim; the closest hit is the actionable surface)
        min_idx = np.unravel_index(np.argmin(z), z.shape)
        z_min = float(z[min_idx])
        u_min, v_min = x0 + min_idx[1], y0 + min_idx[0]
        closest_3d = [
            round(float(v), 6)
            for v in back_project([float(u_min)], [float(v_min)], np.array([z_min]))[:, 0]
        ]

        gw = min(4, x1 - x0 + 1)
        gh = min(4, y1 - y0 + 1)
        us = np.linspace(x0, x1, gw)
        vs = np.linspace(y0, y1, gh)
        uu, vv = np.meshgrid(us, vs)
        zz = z[
            np.clip(np.round(vv - y0).astype(int), 0, block.shape[0] - 1),
            np.clip(np.round(uu - x0).astype(int), 0, block.shape[1] - 1),
        ]
        pw = back_project(uu.ravel(), vv.ravel(), zz.ravel())
        points = []
        for i in range(pw.shape[1]):
            points.append(
                {
                    "u": int(round(float(uu.ravel()[i]))),
                    "v": int(round(float(vv.ravel()[i]))),
                    "depth_m": round(float(zz.ravel()[i]), 6),
                    "xyz": [round(float(v), 6) for v in pw[:, i]],
                }
            )

        # v1.4 (D-026): identify the surface geom behind the center/closest
        # points — a depth reading of the robot's own arm is the #1 recurring
        # model failure (attempts 12-17); the harness CAN tell (it knows the
        # sim) and annotates it as on_robot.
        center_hit = self._surface_hit(camera, pos, center_3d)
        closest_hit = self._surface_hit(camera, pos, closest_3d)

        fg_center_3d: list[float] | None = None
        fg_is_solid: bool | None = None
        full_min_z: float | None = None
        fg_border_shift: list[int] | None = None
        if not center_hit[0] and not closest_hit[0]:
            uu_f, vv_f = np.meshgrid(np.arange(x0, x1 + 1), np.arange(y0, y1 + 1))
            pw_f = back_project(uu_f.ravel(), vv_f.ravel(), z.ravel())
            wz = pw_f[2]
            wz_min = float(np.min(wz))
            full_min_z = round(wz_min, 6)
            wspan = float(np.max(wz)) - wz_min
            if 0.012 <= wspan <= 0.35:
                bg_frac = float(np.mean(wz <= wz_min + 0.012))
                fg_mask = wz >= wz_min + 0.45 * wspan
                fg_cnt = int(np.sum(fg_mask))
                if 0.25 <= bg_frac <= 0.96 and fg_cnt >= 2:
                    fg_center_3d = [round(float(v), 6) for v in np.mean(pw_f[:, fg_mask], axis=1)]
                    cu = int(np.clip(round(float(np.mean(uu_f.ravel()[fg_mask]))) - x0, 0, x1 - x0))
                    cv = int(np.clip(round(float(np.mean(vv_f.ravel()[fg_mask]))) - y0, 0, y1 - y0))
                    wz_grid = wz.reshape(y1 - y0 + 1, x1 - x0 + 1)
                    fg_is_solid = bool(float(wz_grid[cv, cu]) >= wz_min + 0.45 * wspan)
                    fg_grid = fg_mask.reshape(y1 - y0 + 1, x1 - x0 + 1)
                    if fg_grid.shape[0] >= 3 and fg_grid.shape[1] >= 3:
                        border_n = int(
                            fg_grid[0, :].sum()
                            + fg_grid[-1, :].sum()
                            + fg_grid[1:-1, 0].sum()
                            + fg_grid[1:-1, -1].sum()
                        )
                        if border_n >= 0.40 * fg_cnt:
                            fg_border_shift = [
                                round((float(np.mean(uu_f.ravel()[fg_mask])) - uc) * 1.5),
                                round((float(np.mean(vv_f.ravel()[fg_mask])) - vc) * 1.5),
                            ]

        result = {
            "depth_stats": {
                "min_m": round(float(np.min(z)), 6),
                "max_m": round(float(np.max(z)), 6),
                "mean_m": round(float(np.mean(z)), 6),
                "std_m": round(float(np.std(z)), 6),
            },
            "center_3d": center_3d,
            "closest_3d": closest_3d,
            "center_on_robot": center_hit[0],
            "center_geom": center_hit[1],
            "closest_on_robot": closest_hit[0],
            "closest_geom": closest_hit[1],
            "points": points,
            "camera_pose": {
                "pos": [round(v, 6) for v in frame["pos"]],
                "quat_wxyz": [round(float(v), 6) for v in quat_from_rotmat(xmat)],
                "fovy_deg": frame["fovy_deg"],
                "znear": frame["znear"],
                "zfar": frame["zfar"],
                "model": "mujoco_pinhole",
            },
            "model": "libero_mujoco_depth",
        }
        if full_min_z is not None and abs(float(fwd[2])) > 0.95:
            ring = _raised_ring(pw_f, center_3d[:2])
            if ring:
                result["raised_ring"] = ring
            elif tilted := _tilted_ring(pw_f, center_3d):
                result["tilted_ring"] = tilted
            if self._surface_z is not None and center_3d[2] - self._surface_z >= 0.06:
                inner = _recessed_ring(pw_f, center_3d)
                if inner:
                    result["recessed_ring"] = inner
        if fg_center_3d is not None:
            result["fg_center_3d"] = fg_center_3d
            result["fg_span_xy_m"] = [round(float(v), 5) for v in np.ptp(pw_f[:2, fg_mask], axis=1)]
        if fg_is_solid is not None:
            result["fg_is_solid"] = fg_is_solid
        if full_min_z is not None:
            result["full_min_z"] = full_min_z
        if fg_border_shift is not None:
            result["fg_border_shift"] = fg_border_shift
        return result

    def _surface_hit(self, camera: str, cam_pos: np.ndarray, point: list[float]) -> tuple[bool, str | None]:
        """Ray-cast from the camera to a back-projected point; return
        (on_robot, geom_name). on_robot=True means the probed surface is part
        of the robot itself (robosuite bodies are named 'robot0/...')."""
        import mujoco

        try:
            sim = self._env.sim
            model = sim.model._model if hasattr(sim.model, "_model") else sim.model
            data = sim.data._data if hasattr(sim.data, "_data") else sim.data
            direction = np.asarray(point, dtype=float) - cam_pos
            norm = float(np.linalg.norm(direction))
            if norm < _EPS:
                return False, None
            direction = direction / norm
            geomid = np.zeros(1, dtype=np.int32)
            group_all = np.ones(6, dtype=np.uint8)
            hit = mujoco.mj_ray(
                model,
                data,
                np.ascontiguousarray(cam_pos, dtype=np.float64),
                np.ascontiguousarray(direction, dtype=np.float64),
                group_all,
                1,
                -1,
                geomid,
            )
            if hit < 0:
                return False, None
            gid = int(geomid[0])
            geom_name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, gid) or f"geom_{gid}"
            body_id = int(model.geom_bodyid[gid])
            body_name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, body_id) or ""
            return body_name.startswith("robot0"), geom_name
        except Exception:
            return False, None

    def render_camera_slide(self, camera, right_mm, up_mm):
        from environments.camera_slide import render_slide

        sim = self._env.sim
        cam = next(c for c in self.observation_profile.cameras if c.name == camera)

        def render():
            return np.flipud(sim.render(width=cam.width, height=cam.height, camera_name=camera))

        return render_slide(sim.data, sim.model.camera_name2id(camera), right_mm, up_mm, render)

    def camera_parameters(self) -> dict[str, Any]:
        """v1.3 (D-024): per-camera geometry computed from the live sim.

        image-RIGHT = X_cam, image-UP = Y_cam (columns of cam_xmat — the same
        convention the 1.8 cm-verified depth back-projection uses).
        """
        sim = self._env.sim
        cameras = {}
        for cam in self.observation_profile.cameras:
            try:
                camid = sim.model.camera_name2id(cam.name)
            except Exception:
                continue
            xmat = np.asarray(sim.data.cam_xmat)[camid].reshape(3, 3)
            cameras[cam.name] = {
                "pos": [round(float(v), 6) for v in np.asarray(sim.data.cam_xpos)[camid]],
                "image_right_world": [round(float(v), 3) for v in xmat[:, 0]],
                "image_up_world": [round(float(v), 3) for v in xmat[:, 1]],
                "fovy_deg": round(float(sim.model.cam_fovy[camid]), 3),
                "width": cam.width,
                "height": cam.height,
                "pose": "captured at session start; cameras that move with the robot "
                "deliver their live pose in every read_depth response",
            }
        return cameras

    def _find_osc_controller(self, arm_id: str):
        """Locate the kp-based controller object for an arm on this sim env.

        robosuite/LIBERO expose it either as ``robot.controllers[arm_id]`` or
        as the single-arm ``robot.controller`` attribute; LIBERO's task env
        itself carries no controllers mapping (D-037 finding).
        """
        for robot in getattr(self._env.env, "robots", ()):
            mapping = getattr(robot, "controllers", None)
            if isinstance(mapping, dict) and arm_id in mapping:
                return mapping[arm_id]
            single = getattr(robot, "controller", None)
            if single is not None and hasattr(single, "kp"):
                return single
        return None

    def execute(self, targets: Mapping[str, ArmTarget]) -> ExecutionResult:
        target = targets["robot0"]
        obs = self._pose_obs()
        cur_pos = np.asarray(obs["robot0_eef_pos"], dtype=float)

        # D-038: persistent position anchor for hold acts. The OSC's per-act
        # goal re-baselines to the CURRENT pose on every zero-delta act, so a
        # sequence of holds is a chain of weak per-act corrections anchored to
        # the sagged pose — a cumulative random walk (measured: 23/-44/+38 mm
        # and tilt 3.2->51.3 deg over 10 hold acts with the arm extended,
        # probe 1.9). Zero-delta acts therefore hold the LAST COMMANDED
        # position instead of re-baselining; every nonzero-delta act re-arms
        # the anchor. The orientation anchor is independent.
        cmd_pos = np.asarray(target.pos, dtype=float)
        if np.linalg.norm(cmd_pos - cur_pos) < 1e-6 and self._pos_anchor is not None:
            target = ArmTarget(
                arm_id=target.arm_id,
                pos=tuple(float(v) for v in self._pos_anchor),
                quat_wxyz=target.quat_wxyz,
                gripper=target.gripper,
            )
        else:
            self._pos_anchor = cmd_pos.copy()

        cur_quat = np.asarray(obs["robot0_eef_quat"], dtype=float)

        # Anchor the initial tool orientation. Explicit rotation commands
        # re-arm the anchor, while rotation-free acts can correct small drift.
        # Direct backend probes with no orientation target remain passive.
        arm_profile = self.control_profile.arm(target.arm_id)
        if self._ori_anchor is None:
            self._ori_anchor = cur_quat.copy()
        explicit_rot = (
            target.quat_wxyz is not None
            and not np.allclose(np.asarray(target.quat_wxyz, dtype=float), cur_quat, atol=1e-6)
        )
        if explicit_rot:
            self._ori_anchor = np.asarray(target.quat_wxyz, dtype=float).copy()

        # remaining delta to realize over this act's native steps; both
        # translation and rotation are tracked per-step (robosuite OSC applies
        # its input per control block, so naive repetition would multiply it)
        remaining_pos = np.asarray(target.pos, dtype=float) - cur_pos
        if target.quat_wxyz is not None:
            q_err = quat_normalize(quat_mul(target.quat_wxyz, _quat_conj(cur_quat)))
            remaining_rot = _axis_angle_from_quat(q_err)
        else:
            remaining_rot = np.zeros(3)

        # D-051: apply the orientation anchor's bounded corrective bias when
        # this act commands no rotation of its own (the session path with the
        # D-030 lock always composes target == cur here).
        if (
            arm_profile.orientation_anchor
            and target.quat_wxyz is not None
            and not explicit_rot
            and float(np.linalg.norm(remaining_rot)) < 1e-9
        ):
            corr = _anchor_corrective_axis_angle(
                self._ori_anchor,
                cur_quat,
                max_rad=math.radians(arm_profile.orientation_anchor_max_deg),
            )
            if corr is not None:
                corr_q = _quat_from_axis_angle(corr)
                biased = quat_normalize(quat_mul(corr_q, cur_quat))
                remaining_rot = _axis_angle_from_quat(
                    quat_normalize(quat_mul(biased, _quat_conj(cur_quat)))
                )

        # gripper target: ratio -> robosuite input (+1 close / -1 open)
        gripper_input = self._last_gripper_input
        if target.gripper is not None:
            gripper_input = float(np.clip(target.gripper * 2.0 - 1.0, -1.0, 1.0))
        self._last_gripper_input = gripper_input

        self._action_contacts.clear()
        taken = 0
        for _ in range(self.steps_per_action):
            if self._native_steps >= self._horizon:
                break
            pos_cmd = np.clip(remaining_pos / _TRANSLATION_OUTPUT_MAX_M, -1.0, 1.0)
            # The OSC applies a world-frame axis-angle on the left. The
            # previous sign inversion compensated only for a misread Y axis.
            rot_cmd = np.clip(remaining_rot / _ROTATION_OUTPUT_MAX_RAD, -1.0, 1.0)
            action = np.concatenate([pos_cmd, rot_cmd, [gripper_input]])
            try:
                self._env.step(action)
            except ValueError as exc:
                if "terminated episode" in str(exc):
                    # the env refuses further steps (its own horizon or a
                    # native done flag): end this act gracefully — the
                    # session's after_policy_action reports the stop reason
                    break
                raise
            self._native_steps += 1
            taken += 1
            # A sliding surface can separate from the fingers before observe().
            # Keep only robot-side tactile events, never the contacted body's identity.
            self._action_contacts.update(
                part for part, _, _ in _scene_contacts(self._env.sim.data, self._touching_map)
            )
            if self._live_frame_cb is not None and (
                taken % 2 == 0 and taken < self.steps_per_action
            ):
                sim = self._env.sim
                live_frames = {
                    cam.name: np.flipud(
                        np.asarray(
                            sim.render(width=cam.width, height=cam.height, camera_name=cam.name),
                            dtype=np.uint8,
                        )
                    )
                    for cam in self.observation_profile.cameras
                }
                self._live_frame_cb(self._native_steps, live_frames)

            new_obs = self._pose_obs()
            new_pos = np.asarray(new_obs["robot0_eef_pos"], dtype=float)
            new_quat = np.asarray(new_obs["robot0_eef_quat"], dtype=float)
            realized_pos = new_pos - cur_pos
            remaining_pos = remaining_pos - realized_pos
            # v1.5 (D-031): measure the realized rotation as a WORLD-frame delta
            # (new ⊗ conj(cur)) — the same frame as remaining_rot (target ⊗
            # conj(cur)). The previous local-frame measurement (conj ⊗ new)
            # made the hold/correction loop subtract local from world, so
            # micro-corrections misapplied and orientation drifted ~50° over
            # seven pure-translation acts (consistency run c1).
            q_step_err = _axis_angle_from_quat(
                quat_normalize(quat_mul(new_quat, _quat_conj(cur_quat)))
            )
            realized_rot = q_step_err
            remaining_rot = remaining_rot - realized_rot
            cur_pos, cur_quat = new_pos, new_quat
            if np.linalg.norm(remaining_pos) < 5e-4 and np.linalg.norm(remaining_rot) < 5e-3:
                # The wrist can already be at its goal while the fingers have
                # barely started moving. Respect the same bounded native horizon.
                ratio = _gripper_ratio(new_obs["robot0_gripper_qpos"], self._max_open)
                if _gripper_reached(target.gripper, ratio, arm_profile.gripper.tolerance):
                    break

        obs = self._pose_obs()
        ratio = _gripper_ratio(obs["robot0_gripper_qpos"], self._max_open)
        fb = ArmFeedback(
            arm_id="robot0",
            completed=bool(
                np.linalg.norm(np.asarray(target.pos) - np.asarray(obs["robot0_eef_pos"])) < 5e-3
                and _gripper_reached(target.gripper, ratio, arm_profile.gripper.tolerance)
            ),
            ee_pos=(
                float(obs["robot0_eef_pos"][0]),
                float(obs["robot0_eef_pos"][1]),
                float(obs["robot0_eef_pos"][2]),
            ),
            ee_quat_wxyz=tuple(float(v) for v in obs["robot0_eef_quat"]),
            gripper_ratio=round(ratio, 6),
        )
        return ExecutionResult(
            completed=fb.completed,
            arms={"robot0": fb},
            native_steps=max(1, taken),
        )

    def status(self) -> Mapping[str, Any]:
        return {
            "task_name": self.task_name,
            "success": self.ended(),
            "language_instruction": self._env.language_instruction,
        }

    def ended(self) -> bool:
        return bool(self._env.check_success())

    def result(self) -> Mapping[str, Any]:
        if self.ended():
            payload: dict[str, Any] = {"success": True, "reason": "task_complete"}
        else:
            payload = {"success": False, "reason": "in_progress"}
        # scene diagnostics for the recording (NOT model feedback): the final
        # GT positions of the task objects, so failed legs state where the
        # objects actually ended up (the wrist-cam readings under the squeeze
        # are gripper-biased and cannot discriminate seated from perched).
        try:
            obs = self._pose_obs()
            scene = {
                k: [round(float(v), 4) for v in obs[k]]
                for k in sorted(obs)
                if k.endswith("_pos") and not k.startswith("robot0")
            }
            if scene:
                payload["scene_gt"] = scene
        except Exception:
            pass  # diagnostics are best-effort, never fail the result
        return payload

    def after_policy_action(self) -> str | None:
        # v1.5 (D-035): detect the NATIVE env end (success predicate) — before
        # this, a natively-terminated episode left stop_reason unset, the
        # model's next act hit the backend's terminated-episode guard, the
        # tool errored, and the driver crashed — recording a SUCCESSFUL run
        # as a crash with no result (g3/g4 evidence).
        if self.ended():
            return "environment_ended"
        if self._native_steps >= self._horizon:
            return "native_step_budget_exhausted"
        return None

    def close(self) -> None:
        try:
            self._env.close()
        except Exception:
            pass


def _quat_conj(q: np.ndarray) -> np.ndarray:
    return np.array([q[0], -q[1], -q[2], -q[3]])


def _anchor_corrective_axis_angle(
    anchor: np.ndarray, cur: np.ndarray, max_rad: float, deadzone_rad: float = 0.025
) -> np.ndarray | None:
    """D-051: the world-frame corrective rotation toward the anchored
    orientation, capped at ``max_rad`` (None when inside the deadzone)."""
    err_q = quat_normalize(
        quat_mul(np.asarray(anchor, dtype=float), _quat_conj(np.asarray(cur, dtype=float)))
    )
    vec = _axis_angle_from_quat(err_q)
    ang = float(np.linalg.norm(vec))
    if ang <= deadzone_rad:
        return None
    scale = min(ang, max_rad) / ang
    return vec * scale
