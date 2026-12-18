"""Mock environment: determinism, grasp physics, success predicate, rendering."""

from __future__ import annotations

from pathlib import Path

import numpy as np
import pytest

from control.controller import validate_action
from environments.mock.env import MockTaskConfig

pytestmark = pytest.mark.unit

CONFIG_ROOT = Path(__file__).resolve().parents[2] / "configs"
MAX_STEP = 0.045  # 0.9 * the configured per-axis bound (0.05)


def _make_backend(bundle_seed: int):
    from environments.registry import load_episode

    bundle = load_episode("mock", "mock_pick_place", seed=bundle_seed, config_root=CONFIG_ROOT)
    return bundle.backend


def _drive(backend):
    """Returns a move() that iterates bounded steps until the goal is reached."""
    obs = backend.observe()
    current = obs.proprio["arms"]

    def move(goal: list[float], gripper: float | None = None, max_acts: int = 40) -> None:
        nonlocal obs, current
        for _ in range(max_acts):
            arm = obs.proprio["arms"]["robot0"]
            ee = arm["ee_pos"]
            delta = [max(-MAX_STEP, min(MAX_STEP, g - e)) for e, g in zip(ee, goal, strict=False)]
            converged = all(abs(d) < 1e-9 for d in delta) and (
                gripper is None or abs(arm["gripper_ratio"] - gripper) < 1e-9
            )
            if converged:
                return
            spec: dict = {"delta_pos": [round(d, 6) for d in delta]}
            if gripper is not None:
                spec["gripper"] = gripper
            targets = validate_action({"arms": {"robot0": spec}}, backend.control_profile, current)
            backend.execute(targets)
            obs = backend.observe()
            current = obs.proprio["arms"]
        raise AssertionError(f"move did not converge to {goal} within {max_acts} actions")

    return move


def test_observation_digest_is_deterministic_per_seed():
    b1, b2, b3 = _make_backend(7), _make_backend(7), _make_backend(8)
    assert b1.observation_digest() == b2.observation_digest()
    assert b1.observation_digest() != b3.observation_digest()


def test_frames_match_camera_specs():
    b = _make_backend(0)
    obs = b.observe()
    for cam in b.observation_profile.cameras:
        arr = obs.frames[cam.name]
        assert arr.shape == (cam.height, cam.width, 3)
        assert arr.dtype == np.uint8


def test_grasp_and_place_reaches_success():
    b = _make_backend(0)
    move = _drive(b)
    cube = b.status()["cube_pos"]
    target = b.status()["target"]

    move([cube[0], cube[1], cube[2] + 0.05], gripper=0.0)  # hover
    move(cube, gripper=0.0)  # descend, gripper open (no attach while open)
    move(cube, gripper=1.0)  # close at the cube -> attach with ~zero offset
    assert b.status()["attached"] is True

    move([target[0], target[1], target[2] + 0.05], gripper=1.0)  # carry above
    move(target, gripper=1.0)  # place
    assert b.status()["success"] is True
    assert b.ended() is True
    assert b.result()["success"] is True


def test_release_drops_cube_in_place():
    b = _make_backend(1)
    move = _drive(b)
    cube = b.status()["cube_pos"]

    move([cube[0], cube[1], cube[2] + 0.05], gripper=0.0)
    move(cube, gripper=0.0)
    move(cube, gripper=1.0)
    assert b.status()["attached"] is True
    cube_at_grasp = b.status()["cube_pos"]

    carried = [cube_at_grasp[0] + 0.05, cube_at_grasp[1], cube_at_grasp[2]]
    move(carried, gripper=1.0)
    assert b.status()["cube_pos"] != cube_at_grasp  # cube followed the EE
    move(carried, gripper=0.0)  # release
    assert b.status()["attached"] is False
    assert b.status()["cube_pos"] != cube_at_grasp  # cube stays where dropped


def test_task_config_parses():
    cfg = MockTaskConfig.from_task_cfg(
        {
            "task": "t",
            "ee_init": [0, 0, 0.3],
            "cube_init": [0.25, 0.05, 0.05],
            "target": [-0.15, 0.15, 0.05],
            "tolerance_m": 0.03,
            "grasp_radius_m": 0.06,
        }
    )
    assert cfg.tolerance_m == 0.03
