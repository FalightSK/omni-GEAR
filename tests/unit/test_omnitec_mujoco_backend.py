"""omnitec-bot MuJoCo backend glue against a fake simulator (no mujoco needed).

The control logic it inherits is covered by test_isaacsim_backend.py; these tests cover what the
MuJoCo subclass changes: identity, physics stepping for waits, live frames, segmentation on_robot,
and the shipped configs.
"""

from __future__ import annotations

from types import SimpleNamespace

import numpy as np
import pytest
from test_isaacsim_backend import FAKE_LAYOUT, FakeClient, FakeKinematics

from control.profiles import control_profile_from_config, observation_profile_from_config
from environments.omnitec_mujoco import backend as omb
from environments.omnitec_mujoco.backend import OmnitecMujocoBackend
from environments.registry import load_episode

pytestmark = pytest.mark.unit

CAMS = ("scene_camera", "left_wrist_camera", "right_wrist_camera")


class FakeSim(FakeClient):
    """FakeClient plus the in-process calls OmnitecMujocoSim adds."""

    def __init__(self):
        super().__init__()
        self.stepped: list[float] = []
        self.frame_listener = None
        self.last_segmentation: dict[str, np.ndarray] = {}

    def step_for(self, seconds, live=True):
        self.stepped.append(seconds)
        if live and self.frame_listener is not None:
            self.frame_listener({"scene_camera": np.zeros((4, 4, 3), np.uint8)})

    def fresh(self, after, cameras):
        out = {}
        for c in cameras:
            out[c] = np.full((32, 32), 0.5, np.float32)
            seg = np.zeros((32, 32), bool)
            seg[:, :16] = True  # left half of every image is robot
            self.last_segmentation[c] = seg
        return out


def _backend(depth=True):
    arm = {"max_delta_pos_m": [0.03] * 3, "gripper": {"mode": "ratio", "tolerance": 0.1}}
    cp = control_profile_from_config({"arms": {"left": arm, "right": arm}})
    op = observation_profile_from_config(
        {"cameras": [{"name": c, "width": 32, "height": 32} for c in CAMS], "depth": depth}
    )
    sim = FakeSim()
    b = OmnitecMujocoBackend(
        sim=sim, layout=FAKE_LAYOUT, kinematics=FakeKinematics(), control_profile=cp, observation_profile=op,
        task_cfg={"task": "omnitec_mujoco_stackbox", "layout_task": "gptgear_stackbox"}, seed=2,
        success_settle_s=0.5, reset_settle_s=0.0,
    )
    return b, sim


def test_identity_names_the_simulator():
    b, sim = _backend()
    assert b.identity["benchmark"] == "omnitec_mujoco" and b.identity["simulator"] == "mujoco"
    assert "ros_namespace" not in b.identity
    assert sim.resets == [2]


def test_waits_step_the_physics():
    b, sim = _backend()
    b._wait_sim(0.5)
    b._wait_sim(0.0)
    assert sim.stepped == [0.5]


def test_live_frames_flow_while_the_sim_steps():
    b, sim = _backend()
    seen = []
    b.set_live_frame_callback(lambda step, frames: seen.append((step, sorted(frames))))
    sim.step_for(0.1)
    assert seen == [(0, ["scene_camera"])]
    b.set_live_frame_callback(None)
    assert sim.frame_listener is None


def test_on_robot_comes_from_segmentation():
    b, _ = _backend()
    b.observe()
    robot = b.depth_query("scene_camera", {"x0": 4, "y0": 4, "x1": 8, "y1": 8})
    table = b.depth_query("scene_camera", {"x0": 20, "y0": 4, "x1": 24, "y1": 8})
    assert robot["on_robot_source"] == "segmentation"
    assert robot["center_on_robot"] is True and robot["closest_on_robot"] is True
    assert table["center_on_robot"] is False and table["closest_on_robot"] is False


def test_without_depth_there_is_no_segmentation():
    b, _ = _backend(depth=False)
    b.observe()
    assert b._seg == {}


@pytest.mark.parametrize("task, layout_task", [
    ("omnitec_mujoco_stackbox", "gptgear_stackbox"),
    ("omnitec_mujoco_boxinbox", "gptgear_boxinbox"),
])
def test_shipped_configs_load(monkeypatch, task, layout_task):
    seen = {}

    def fake_build(env_cfg, task_cfg, cp, op, seed):
        seen.update(env=env_cfg, task_cfg=task_cfg, cams=list(op.camera_names), arms=cp.arm_ids)
        seen["depth"] = op.depth
        return SimpleNamespace(identity={}, control_profile=cp, observation_profile=op)

    monkeypatch.setattr(omb, "build_omnitec_mujoco_backend", fake_build)
    bundle = load_episode("omnitec_mujoco", task, seed=0)
    assert seen["cams"] == list(CAMS) and seen["arms"] == ("left", "right") and seen["depth"] is True
    assert seen["task_cfg"]["layout_task"] == layout_task
    assert set(seen["env"]["sim"]["physics"]) <= {
        "timestep", "arm_kp", "arm_damping", "finger_kp", "finger_damping", "finger_force",
        "box_friction", "finger_friction", "reset_settle_s", "live_period_s",
    }
    assert bundle.budgets["depth_queries"] > 0
    assert "segmentation" in bundle.briefing["depth"]
