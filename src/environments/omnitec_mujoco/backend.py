"""omnitec-bot in MuJoCo: the Isaac Sim omnitec-bot backend running on an in-process MuJoCo world.

The control mapping (IK on the URDF, arm-plane yaw, position-first retry, joint bias, gripper ratio),
task layouts, success rules and `read_depth` are those of `environments.isaacsim.backend`, so both
simulators expose the same robot to the agent. What differs is only the simulator underneath:
`OmnitecMujocoSim` instead of ROS 2 topics. On top of that, MuJoCo gives exact robot segmentation
for `read_depth`'s on_robot flags, and video frames while an arm moves (`--live`).
"""

from __future__ import annotations

from collections.abc import Callable, Mapping
from typing import Any

import numpy as np

from environments.backend import ControlProfile, ObservationProfile
from environments.isaacsim.backend import IsaacSimRosBackend, load_adapter_module, resolve_root
from environments.omnitec_mujoco.sim import OmnitecMujocoSim


class OmnitecMujocoBackend(IsaacSimRosBackend):
    """omnitec-bot backend over `OmnitecMujocoSim` (physics advances only inside backend calls)."""

    benchmark = "omnitec_mujoco"

    def __init__(self, *, sim: OmnitecMujocoSim, **kwargs: Any) -> None:
        self.sim = sim
        depth = kwargs["observation_profile"].depth
        super().__init__(client=sim, depth_client=sim if depth else None, **kwargs)
        self.identity = {
            k: v for k, v in self.identity.items() if k != "ros_namespace"
        } | {"benchmark": self.benchmark, "simulator": "mujoco"}

    def _wait_sim(self, seconds: float) -> None:
        if seconds > 0:
            self.sim.step_for(seconds)

    def set_live_frame_callback(self, cb: Callable[[int, Mapping[str, Any]], None] | None) -> None:
        super().set_live_frame_callback(cb)
        self.sim.frame_listener = None if cb is None else (lambda frames: cb(self._native_steps, frames))

    def _on_robot_pixel(self, camera: str, u: int, v: int) -> bool | None:
        seg = self._seg.get(camera)
        if seg is None or not (0 <= v < seg.shape[0] and 0 <= u < seg.shape[1]):
            return None
        return bool(seg[v, u])

    def _capture(self, after: float) -> None:
        super()._capture(after)
        if self.observation_profile.depth:
            self._seg = {c: m.copy() for c, m in self.sim.last_segmentation.items()}

    _seg: dict[str, np.ndarray] = {}

    def depth_query(self, camera: str, region: dict[str, int]) -> dict[str, Any]:
        out = super().depth_query(camera, region)
        if out.get("center_3d") is None and out.get("closest_3d") is None:
            return out
        r = out["region"]
        x0, y0, x1, y1 = r["x0"], r["y0"], r["x1"], r["y1"]
        zs = self._depth[camera][y0:y1, x0:x1].astype(float)
        flat = np.where(np.isfinite(zs) & (zs > 0), zs, np.inf).ravel()
        vi, ui = divmod(int(np.argmin(flat)), x1 - x0)
        out["center_on_robot"] = self._on_robot_pixel(camera, (x0 + x1 - 1) // 2, (y0 + y1 - 1) // 2)
        out["closest_on_robot"] = self._on_robot_pixel(camera, x0 + ui, y0 + vi)
        out["on_robot_source"] = "segmentation"
        return out


def build_omnitec_mujoco_backend(
    env_cfg: Mapping[str, Any],
    task_cfg: Mapping[str, Any],
    control_profile: ControlProfile,
    observation_profile: ObservationProfile,
    seed: int,
) -> OmnitecMujocoBackend:
    """Import the GPT-Gear-IsaacSim layout and kinematics, build the MuJoCo world and the backend."""
    root = resolve_root(env_cfg.get("isaacsim_root"))
    layout = load_adapter_module(root, "layout")
    kin_mod = load_adapter_module(root, "kinematics")
    layout_task = str(task_cfg.get("layout_task", ""))
    scene = layout.TASK_SCENE.get(layout_task, "")  # an unknown task is reported by the backend
    sim_cfg = dict(env_cfg.get("sim", {}) or {})
    phys = dict(sim_cfg.get("physics", {}) or {})
    sim = OmnitecMujocoSim(
        layout,
        scene or layout.DEFAULT_SCENE,
        {c.name: (c.width, c.height) for c in observation_profile.cameras},
        **phys,
    )
    try:
        return OmnitecMujocoBackend(
            sim=sim,
            layout=layout,
            kinematics=kin_mod.OmnitecKinematics(layout.URDF_PATH),
            control_profile=control_profile,
            observation_profile=observation_profile,
            task_cfg=task_cfg,
            seed=seed,
            horizon=int(sim_cfg.get("horizon", 200)),
            settle_timeout_s=float(sim_cfg.get("settle_timeout_s", 1.5)),
            success_settle_s=float(sim_cfg.get("success_settle_s", 1.0)),
            reset_settle_s=0.0,  # OmnitecMujocoSim.reset already lets the objects settle
            position_tolerance_m=float(sim_cfg.get("position_tolerance_m", 0.01)),
            ik_position_limit_m=float(sim_cfg.get("ik_position_limit_m", 0.008)),
            yaw_follows_arm_plane=bool(sim_cfg.get("yaw_follows_arm_plane", True)),
            relaxed_rot_weight=sim_cfg.get("relaxed_rot_weight", 0.02),
        )
    except BaseException:
        sim.close()
        raise
