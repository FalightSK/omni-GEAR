"""Orientation lock (v1.5, D-030): delta_quat rejected, pure translation accepted."""

from __future__ import annotations

import numpy as np
import pytest

from control.controller import ActionRejected, validate_action
from environments.backend import ArmProfile, ControlProfile, GripperSpec

pytestmark = pytest.mark.unit


def _profile(locked: bool) -> ControlProfile:
    return ControlProfile(
        arms=(
            ArmProfile(
                arm_id="robot0",
                max_delta_pos_m=(0.05, 0.05, 0.05),
                max_delta_rot_rad=0.35,
                gripper=GripperSpec(mode="ratio", tolerance=0.05),
                orientation_lock=locked,
            ),
        )
    )


def _current() -> dict:
    return {
        "robot0": {
            "ee_pos": [0.0, 0.0, 1.0],
            "ee_quat_wxyz": [1.0, 0.0, 0.0, 0.0],
            "gripper_ratio": 0.0,
        }
    }


def test_locked_profile_rejects_delta_quat():
    action = {"arms": {"robot0": {"delta_pos": [0.0, 0.0, -0.02], "delta_quat": [1.0, 0, 0, 0]}}}
    with pytest.raises(ActionRejected, match="orientation is LOCKED"):
        validate_action(action, _profile(locked=True), _current())


def test_locked_profile_rejects_even_identity_quat():
    action = {"arms": {"robot0": {"delta_pos": [0.0, 0.0, 0.0], "delta_quat": [1.0, 0, 0, 0]}}}
    with pytest.raises(ActionRejected, match="orientation is LOCKED"):
        validate_action(action, _profile(locked=True), _current())


def test_locked_profile_accepts_pure_translation_and_holds_orientation():
    action = {"arms": {"robot0": {"delta_pos": [0.02, 0.0, -0.03]}}}
    targets = validate_action(action, _profile(locked=True), _current())
    # orientation held: the composed target keeps the current quat
    assert np.allclose(targets["robot0"].quat_wxyz, [1.0, 0.0, 0.0, 0.0])
    assert np.allclose(targets["robot0"].pos, [0.02, 0.0, 0.97])


def test_unlocked_profile_still_accepts_delta_quat():
    # 15° rotation about world z
    action = {
        "arms": {
            "robot0": {
                "delta_pos": [0.0, 0.0, 0.0],
                "delta_quat": [float(np.cos(np.pi / 24)), 0.0, 0.0, float(np.sin(np.pi / 24))],
            }
        }
    }
    targets = validate_action(action, _profile(locked=False), _current())
    assert targets["robot0"].quat_wxyz is not None
