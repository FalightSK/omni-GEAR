"""In-process MuJoCo simulation of the omnitec-bot table scenes (stack, boxinbox).

`OmnitecMujocoSim` builds the world from the omnitec-bot URDF and the GPT-Gear-IsaacSim layout
module (same table, boxes, tray, cameras and per-seed layouts as the Isaac Sim scene). It answers
the same calls as the Isaac Sim ROS client (`reset`, `joint_positions`, `command`, `wait_settled`,
`fresh_images`, `object_poses`, `camera_info`, ...) and the depth client (`fresh`), so the
omnitec-bot backend logic runs unchanged on top of it. Physics only advances inside those calls.

World frame = the robot's base_link frame (Isaac's base frame): table top at z = TABLE_Z_BASE.
"""

from __future__ import annotations

import math
from collections.abc import Callable, Mapping, Sequence
from pathlib import Path
from typing import Any

import numpy as np

from environments.backend import ConfigError

_ROBOT_PREFIXES = ("base_link", "left_arm", "right_arm")
_TABLE_THICKNESS = 0.04


def _fovy_deg(focal: float, aperture: float) -> float:
    """Vertical field of view of a square USD camera with this focal length and aperture."""
    return math.degrees(2.0 * math.atan(0.5 * aperture / focal))


class OmnitecMujocoSim:
    """MuJoCo world for one omnitec-bot scene; physics advances only when asked to."""

    namespace = "mujoco"

    def __init__(
        self,
        layout: Any,
        scene: str,
        camera_sizes: Mapping[str, tuple[int, int]],
        *,
        timestep: float = 0.002,
        arm_kp: float = 60.0,
        arm_damping: float = 3.0,
        finger_kp: float = 8.0,
        finger_damping: float = 0.3,
        finger_force: float = 2.94,
        box_friction: Sequence[float] = (1.2, 0.01, 0.0005),
        finger_friction: Sequence[float] = (1.5, 0.01, 0.0005),
        reset_settle_s: float = 0.3,
        live_period_s: float = 0.1,
    ) -> None:
        try:
            import mujoco
        except ImportError as exc:  # pragma: no cover - surfaced only outside the MuJoCo env
            raise ConfigError(
                "env 'omnitec_mujoco' needs the mujoco package (conda env mujoco_omnitec)"
            ) from exc
        if scene not in layout.SCENES:
            raise ConfigError(f"unknown omnitec scene {scene!r}; expected one of {sorted(layout.SCENES)}")
        unknown = [c for c in camera_sizes if c not in layout.CAMERAS]
        if unknown:
            raise ConfigError(f"unknown omnitec camera(s) {unknown}; available: {sorted(layout.CAMERAS)}")
        self._mj = mujoco
        self.L = layout
        self.scene = scene
        self.objects = tuple(layout.SCENES[scene])
        self.camera_sizes = {c: (int(w), int(h)) for c, (w, h) in camera_sizes.items()}
        self._reset_settle = float(reset_settle_s)
        self._live_period = float(live_period_s)
        self.frame_listener: Callable[[Mapping[str, np.ndarray]], None] | None = None
        self._closed = False

        self.model = self._build(
            timestep=timestep, arm_kp=arm_kp, arm_damping=arm_damping, finger_kp=finger_kp,
            finger_damping=finger_damping, finger_force=finger_force, box_friction=box_friction,
            finger_friction=finger_friction,
        )
        m = self.model
        self.data = mujoco.MjData(m)
        self._joint_qadr = {}
        self._joint_dadr = {}
        for arm in layout.ARMS:
            for name in [*layout.joint_names(arm), *layout.finger_names(arm)]:
                j = m.joint(name)
                self._joint_qadr[name] = int(m.jnt_qposadr[j.id])
                self._joint_dadr[name] = int(m.jnt_dofadr[j.id])
        self._act = {name: m.actuator(f"act_{name}").id for name in self._joint_qadr}
        self._obj_qadr = {o: int(m.jnt_qposadr[m.joint(f"{o}_free").id]) for o in self.objects}
        self._obj_dadr = {o: int(m.jnt_dofadr[m.joint(f"{o}_free").id]) for o in self.objects}
        self.robot_body_ids = np.array(
            [b for b in range(m.nbody) if (m.body(b).name or "").startswith(_ROBOT_PREFIXES)], dtype=int
        )
        self._renderers: dict[tuple[int, int], Any] = {}
        self.last_segmentation: dict[str, np.ndarray] = {}

    # ------------------------------------------------------------------ scene
    def _build(self, *, timestep, arm_kp, arm_damping, finger_kp, finger_damping, finger_force,
               box_friction, finger_friction) -> Any:
        mj, L = self._mj, self.L
        urdf = Path(L.URDF_PATH)
        if not urdf.is_file():
            raise ConfigError(f"omnitec-bot URDF not found: {urdf}")
        text = urdf.read_text(encoding="utf-8")
        compiler = (
            f'<mujoco><compiler meshdir="{urdf.parent}" balanceinertia="true" discardvisual="false" '
            'strippath="false" fusestatic="false"/></mujoco>'
        )
        head = text.index(">", text.index("<robot")) + 1
        spec = mj.MjSpec.from_string(text[:head] + compiler + text[head:])
        spec.option.timestep = float(timestep)
        spec.option.integrator = mj.mjtIntegrator.mjINT_IMPLICITFAST
        spec.option.cone = mj.mjtCone.mjCONE_ELLIPTIC
        spec.option.impratio = 10.0

        width = max((w for w, _ in self.camera_sizes.values()), default=512)
        height = max((h for _, h in self.camera_sizes.values()), default=512)
        spec.visual.global_.offwidth = max(int(spec.visual.global_.offwidth), width)
        spec.visual.global_.offheight = max(int(spec.visual.global_.offheight), height)
        spec.visual.quality.shadowsize = 2048
        spec.visual.headlight.ambient = [0.35, 0.35, 0.35]
        spec.visual.headlight.diffuse = [0.45, 0.45, 0.45]
        spec.visual.headlight.specular = [0.05, 0.05, 0.05]
        spec.visual.map.znear = 0.005  # wrist cameras see boxes a few cm away

        finger_links = tuple(f"{arm}_arm_{s}_Finger_Actuated" for arm in L.ARMS for s in ("Left", "Right"))
        for body in spec.bodies:
            if not body.name.startswith(_ROBOT_PREFIXES):
                continue
            body.gravcomp = 1.0  # servos hold their own weight, as Isaac's stiff drives do
            for geom in body.geoms:
                if geom.contype or geom.conaffinity:  # URDF <collision> meshes: convex hulls, hidden
                    geom.group = 3
                    geom.rgba = [0, 0, 0, 0]
                    if body.name in finger_links:
                        geom.friction = list(finger_friction)
                        geom.condim = 4
                        geom.solref = [0.004, 1.0]
                        geom.solimp = [0.95, 0.99, 0.001, 0.5, 2.0]
        # Convex collision hulls overlap where the real parts nest: the welded base with each shoulder
        # (MuJoCo does not filter children of world-welded bodies) and the two fingers of one gripper.
        for arm in L.ARMS:
            for a, b in (("base_link", f"{arm}_arm_shoulder_link"),
                         (f"{arm}_arm_Left_Finger_Actuated", f"{arm}_arm_Right_Finger_Actuated")):
                ex = spec.add_exclude()
                ex.bodyname1, ex.bodyname2 = a, b
        for jnt in spec.joints:
            finger = jnt.name.endswith("_finger")
            jnt.damping[0] = finger_damping if finger else arm_damping
            jnt.armature = 0.002 if finger else 0.01

        wb = spec.worldbody
        z0 = float(L.TABLE_Z_BASE)
        tx, ty = float(L.TABLE_SIZE[0]), float(L.TABLE_SIZE[1])
        table_y = -float(L.ROBOT_WORLD_POS[1])  # table centred at world origin; the base sits at +0.2 m y
        self._geom(wb, "table_top", mj.mjtGeom.mjGEOM_BOX, [0, table_y, z0 - _TABLE_THICKNESS / 2],
                   [tx / 2, ty / 2, _TABLE_THICKNESS / 2], [0.55, 0.38, 0.22, 1],
                   friction=[0.8, 0.01, 0.0005])
        leg_h = float(L.TABLE_HEIGHT) - _TABLE_THICKNESS
        leg_z = z0 - _TABLE_THICKNESS - leg_h / 2
        for i, (sx, sy) in enumerate([(1, 1), (1, -1), (-1, 1), (-1, -1)]):
            leg_pos = [sx * (tx / 2 - 0.05), table_y + sy * (ty / 2 - 0.05), leg_z]
            self._geom(wb, f"table_leg{i}", mj.mjtGeom.mjGEOM_BOX, leg_pos,
                       [0.025, 0.025, leg_h / 2], [0.25, 0.25, 0.27, 1], collide=False)
        self._geom(wb, "floor", mj.mjtGeom.mjGEOM_PLANE, [0, 0, z0 - float(L.TABLE_HEIGHT)], [3, 3, 0.1],
                   [0.32, 0.33, 0.35, 1])
        for pos, direction, diffuse, shadow in (
            ([0.8, -1.2, 1.6], [-0.4, 0.6, -0.7], [0.55, 0.55, 0.52], True),
            ([-0.9, -0.6, 1.2], [0.5, 0.3, -0.8], [0.25, 0.26, 0.28], False),
        ):
            light = wb.add_light()
            light.pos, light.dir, light.diffuse, light.castshadow = pos, direction, diffuse, shadow
            light.specular = [0.05, 0.05, 0.05]

        layout0 = L.sample_layout(0, self.scene)
        for name in self.objects:
            body = wb.add_body()
            body.name = name
            body.pos = list(map(float, layout0[name]))
            free = body.add_freejoint()
            free.name = f"{name}_free"
            rgba = [*L.BOX_COLORS[name], 1.0]
            if name == "tray":
                self._tray(body, rgba)
            else:
                h = float(L.BOX_SIZE) / 2
                g = self._geom(body, f"{name}_geom", mj.mjtGeom.mjGEOM_BOX, [0, 0, 0], [h, h, h], rgba,
                               friction=list(box_friction))
                g.mass = float(L.BOX_MASS)
                g.condim = 4
                g.solref = [0.004, 1.0]
                g.solimp = [0.95, 0.99, 0.001, 0.5, 2.0]

        scene_cam = wb.add_camera()
        scene_cam.name = "scene_camera"
        scene_cam.pos = list(map(float, L.SCENE_CAMERA_EYE))
        scene_cam.quat = list(map(float, L.look_at_quat_gl(L.SCENE_CAMERA_EYE, L.SCENE_CAMERA_TARGET)))
        scene_cam.fovy = _fovy_deg(float(L.SCENE_FOCALS.get(self.scene, L.SCENE_FOCAL)), float(L.APERTURE))
        bodies = {b.name: b for b in spec.bodies}
        for cam_name, (_sub, frame) in L.CAMERAS.items():
            if cam_name == "scene_camera":
                continue
            cam = bodies[frame].add_camera()  # lens looks along camera_link +Z, as in the Isaac scene
            cam.name = cam_name
            cam.pos = [0.0, 0.0, 0.001]
            cam.quat = [0.0, 1.0, 0.0, 0.0]
            cam.fovy = _fovy_deg(float(L.WRIST_FOCAL), float(L.APERTURE))

        ranges = {j.name: list(j.range) for j in spec.joints}
        for arm in L.ARMS:
            for name in [*L.joint_names(arm), *L.finger_names(arm)]:
                finger = name.endswith("_finger")
                kp = finger_kp if finger else arm_kp
                act = spec.add_actuator()
                act.name = f"act_{name}"
                act.target = name
                act.trntype = mj.mjtTrn.mjTRN_JOINT
                act.gaintype = mj.mjtGain.mjGAIN_FIXED
                act.biastype = mj.mjtBias.mjBIAS_AFFINE
                act.gainprm[0] = kp
                act.biasprm[1] = -kp
                act.ctrllimited = True
                act.ctrlrange = ranges[name]
                if finger:  # grip force limited to the servo's rated torque
                    act.forcelimited = True
                    act.forcerange = [-finger_force, finger_force]
        return spec.compile()

    def _geom(self, parent, name, gtype, pos, size, rgba, *, friction=None, collide=True):
        g = parent.add_geom()
        g.name, g.type, g.pos, g.size, g.rgba = name, gtype, list(pos), list(size), list(rgba)
        if friction is not None:
            g.friction = list(friction)
        if not collide:
            g.contype = g.conaffinity = 0
        return g

    def _tray(self, body, rgba) -> None:
        """Open-top tray: floor + four walls; body origin = centre of its bottom face (as in Isaac)."""
        L, mj = self.L, self._mj
        o, w, f, h = float(L.TRAY_OUTER), float(L.TRAY_WALL), float(L.TRAY_FLOOR), float(L.TRAY_HEIGHT)
        parts = {
            "floor": ((o, o, f), (0, 0, f / 2)),
            "wall_xp": ((w, o, h), (o / 2 - w / 2, 0, h / 2)),
            "wall_xn": ((w, o, h), (-o / 2 + w / 2, 0, h / 2)),
            "wall_yp": ((o - 2 * w, w, h), (0, o / 2 - w / 2, h / 2)),
            "wall_yn": ((o - 2 * w, w, h), (0, -o / 2 + w / 2, h / 2)),
        }
        mass = float(L.TRAY_MASS) / len(parts)
        static, _dynamic = L.TRAY_FRICTION
        for part, (size, pos) in parts.items():
            g = self._geom(body, f"tray_{part}", mj.mjtGeom.mjGEOM_BOX, pos, [s / 2 for s in size], rgba,
                           friction=[float(static), 0.01, 0.0005])
            g.mass = mass

    # ------------------------------------------------------------------ client interface
    def wait_ready(self, timeout: float = 60.0) -> None:  # noqa: ARG002 - in-process: always ready
        return None

    def sim_time(self) -> float:
        return float(self.data.time)

    def reset(self, seed: int, timeout: float = 0.0) -> None:  # noqa: ARG002
        mj, L, m, d = self._mj, self.L, self.model, self.data
        lay = L.sample_layout(int(seed), self.scene)
        mj.mj_resetData(m, d)
        home = L.home_positions()
        for name, adr in self._joint_qadr.items():
            d.qpos[adr] = home[name]
            d.ctrl[self._act[name]] = home[name]
        for name in self.objects:
            adr = self._obj_qadr[name]
            d.qpos[adr : adr + 3] = lay[name]
            d.qpos[adr + 3 : adr + 7] = (1.0, 0.0, 0.0, 0.0)
        mj.mj_forward(m, d)
        self.step_for(self._reset_settle, live=False)

    def joint_positions(self) -> dict[str, float]:
        return {n: float(self.data.qpos[a]) for n, a in self._joint_qadr.items()}

    def joint_velocities(self) -> dict[str, float]:
        return {n: float(self.data.qvel[a]) for n, a in self._joint_dadr.items()}

    def object_poses(self) -> dict[str, np.ndarray]:
        """Ground truth [x, y, z, qw, qx, qy, qz] in the base frame, for success checks only."""
        return {o: np.array(self.data.qpos[a : a + 7], dtype=float) for o, a in self._obj_qadr.items()}

    def camera_info(self, cam: str) -> tuple[np.ndarray, tuple[int, int]] | None:
        if cam not in self.camera_sizes:
            return None
        w, h = self.camera_sizes[cam]
        f = 0.5 * h / math.tan(math.radians(float(self.model.cam(cam).fovy[0])) / 2)
        return np.array([[f, 0.0, w / 2], [0.0, f, h / 2], [0.0, 0.0, 1.0]]), (h, w)

    def command(self, targets: Mapping[str, float]) -> None:
        for name, value in targets.items():
            if name in self._act:
                self.data.ctrl[self._act[name]] = float(value)

    def wait_settled(self, targets: Mapping[str, float], *, tol: float = 0.01, vel_tol: float = 0.05,
                     timeout: float = 4.0, settle_names: Sequence[str] | None = None) -> bool:
        """Step until the commanded joints reach their targets, stop (blocked), or ``timeout`` sim seconds."""
        names = [n for n in (settle_names or targets) if n in self._joint_qadr]
        start, still_since = self.sim_time(), None
        chunk = max(1, int(round(0.02 / self.model.opt.timestep)))
        while self.sim_time() - start < timeout:
            self._step(chunk)
            q, dq = self.joint_positions(), self.joint_velocities()
            err = max((abs(q[n] - targets[n]) for n in names), default=0.0)
            vel = max((abs(dq[n]) for n in names), default=0.0)
            if err < tol and vel < vel_tol:
                return True
            if vel < vel_tol and self.sim_time() - start > 0.3:
                still_since = still_since if still_since is not None else self.sim_time()
                if self.sim_time() - still_since > 0.3:  # blocked, e.g. fingers on a box
                    return False
            else:
                still_since = None
        return False

    def step_for(self, seconds: float, *, live: bool = True) -> None:
        n = int(round(max(0.0, seconds) / self.model.opt.timestep))
        self._step(n, live=live)

    def _step(self, n: int, *, live: bool = True) -> None:
        mj, m, d = self._mj, self.model, self.data
        for _ in range(n):
            mj.mj_step(m, d)
            if live and self.frame_listener is not None and d.time - self._last_live >= self._live_period:
                self._last_live = float(d.time)
                self.frame_listener(self.render_rgb())

    _last_live = -1.0

    # ------------------------------------------------------------------ rendering
    def _renderer(self, size: tuple[int, int]) -> Any:
        r = self._renderers.get(size)
        if r is None:
            r = self._renderers[size] = self._mj.Renderer(self.model, height=size[1], width=size[0])
        return r

    def render_rgb(self, cameras: Sequence[str] | None = None) -> dict[str, np.ndarray]:
        out = {}
        for cam in cameras or self.camera_sizes:
            r = self._renderer(self.camera_sizes[cam])
            r.update_scene(self.data, camera=cam)
            out[cam] = r.render().copy()
        return out

    def fresh_images(self, after: float = 0.0, timeout: float = 0.0) -> dict[str, np.ndarray]:  # noqa: ARG002
        return self.render_rgb()

    def fresh(self, after: float = 0.0, cameras: Sequence[str] | None = None) -> dict[str, np.ndarray]:  # noqa: ARG002
        """Depth (metres to the image plane; inf where nothing was hit) and robot segmentation per camera."""
        out = {}
        extent_far = float(self.model.stat.extent * self.model.vis.map.zfar)
        for cam in cameras or self.camera_sizes:
            r = self._renderer(self.camera_sizes[cam])
            r.update_scene(self.data, camera=cam)
            r.enable_depth_rendering()
            depth = r.render().astype(np.float32)
            r.disable_depth_rendering()
            r.enable_segmentation_rendering()
            seg = r.render()
            r.disable_segmentation_rendering()
            depth[depth >= 0.999 * extent_far] = np.inf
            out[cam] = depth
            geom_ids = seg[..., 0]
            is_geom = (seg[..., 1] == int(self._mj.mjtObj.mjOBJ_GEOM)) & (geom_ids >= 0)
            body = np.where(is_geom, self.model.geom_bodyid[np.clip(geom_ids, 0, None)], -1)
            self.last_segmentation[cam] = np.isin(body, self.robot_body_ids)
        return out

    def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        for r in self._renderers.values():
            r.close()
        self._renderers.clear()
