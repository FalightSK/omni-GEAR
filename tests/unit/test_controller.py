"""Controller validation and composition (control-contract v1)."""

from __future__ import annotations

import math

import pytest

from control.controller import ActionRejected, validate_action
from control.pose import quat_mul, quat_normalize

pytestmark = pytest.mark.unit


def test_libero_sensor_conversion_preserves_world_rotations_and_downward_tool_frame():
    from environments.libero.backend import _tilt_deg, _tool_quaternion

    assert _tool_quaternion([1, 0, 0, 0]) == pytest.approx([1, 0, 0, 0])
    flange = quat_normalize([0.2, 0.9, 0.1, -0.15])
    tool = _tool_quaternion(flange[[1, 2, 3, 0]])
    delta = quat_normalize([0.9, 0.1, 0.2, -0.1])
    moved = quat_mul(delta, flange)
    assert _tool_quaternion(moved[[1, 2, 3, 0]]) == pytest.approx(quat_mul(delta, tool))
    for axis in (1, 2, 3):
        rotation = [math.cos(0.1), 0, 0, 0]
        rotation[axis] = math.sin(0.1)
        q = quat_mul(rotation, [0, 1, 0, 0])
        tilt = _tilt_deg(_tool_quaternion(q[[1, 2, 3, 0]]))
        assert tilt == pytest.approx(0 if axis == 3 else math.degrees(0.2), abs=0.01)


def test_loaded_gripper_measures_the_gap_between_both_fingers():
    from environments.libero.backend import _gripper_ratio

    for fingers in ([0.02, -0.02], [0.01, -0.03], [0.035, -0.005]):
        assert _gripper_ratio(fingers, 0.04) == pytest.approx(0.5)
    assert _gripper_ratio([0, 0], 0.04) == 1
    assert _gripper_ratio([0.041, -0.041], 0.04) == 0


def test_gripper_calibration_does_not_use_scene_joints():
    from types import SimpleNamespace

    from environments.libero.backend import LiberoBackend

    model = SimpleNamespace(jnt_range=[(0, 0.18), (0, 0.04), (-0.04, 0)],
                            joint_name2id={"left": 1, "right": 2}.__getitem__)
    robot = SimpleNamespace(gripper_joints=["left", "right"])
    backend = object.__new__(LiberoBackend)
    backend._env = SimpleNamespace(sim=SimpleNamespace(model=model), env=SimpleNamespace(robots=[robot]))
    assert backend._read_gripper_max_open() == 0.04


CURRENT = {
    "robot0": {"ee_pos": [0.0, 0.0, 0.30], "ee_quat_wxyz": [1.0, 0.0, 0.0, 0.0], "gripper_ratio": 0.0},
}


def z_rotation(deg: float) -> list[float]:
    a = math.radians(deg) / 2.0
    return [math.cos(a), 0.0, 0.0, math.sin(a)]


def test_hold_action(bundle):
    targets = validate_action({"arms": {"robot0": {}}}, bundle.control_profile, CURRENT)
    t = targets["robot0"]
    assert t.pos == (0.0, 0.0, 0.30)
    assert t.quat_wxyz == (1.0, 0.0, 0.0, 0.0)
    assert t.gripper is None  # None holds the backend's last gripper command


def test_translation_composes(bundle):
    targets = validate_action(
        {"arms": {"robot0": {"delta_pos": [0.04, -0.01, 0.02]}}}, bundle.control_profile, CURRENT
    )
    assert targets["robot0"].pos == pytest.approx((0.04, -0.01, 0.32))


def test_rotation_left_multiplied(bundle):
    cur = z_rotation(90)
    current = {"robot0": {"ee_pos": [0, 0, 0], "ee_quat_wxyz": cur, "gripper_ratio": 0.0}}
    delta = z_rotation(5)
    targets = validate_action(
        {"arms": {"robot0": {"delta_quat": delta}}}, bundle.control_profile, current
    )
    expected = quat_normalize(quat_mul(delta, cur))
    assert targets["robot0"].quat_wxyz == pytest.approx(tuple(expected), abs=1e-9)


def test_out_of_bounds_rejected_with_actionable_reason(bundle):
    with pytest.raises(ActionRejected) as exc:
        validate_action({"arms": {"robot0": {"delta_pos": [0.5, 0.0, 0.0]}}}, bundle.control_profile, CURRENT)
    assert "bound" in exc.value.reason
    assert "0.0500" in exc.value.reason  # states the limit


def test_rotation_over_bound_rejected(bundle):
    delta = z_rotation(45)  # 45 deg = 0.785 rad > 0.35 rad bound
    with pytest.raises(ActionRejected) as exc:
        validate_action({"arms": {"robot0": {"delta_quat": delta}}}, bundle.control_profile, CURRENT)
    assert "rad" in exc.value.reason


def test_non_unit_quat_rejected(bundle):
    with pytest.raises(ActionRejected) as exc:
        validate_action(
            {"arms": {"robot0": {"delta_quat": [0.9, 0.0, 0.0, 0.0]}}}, bundle.control_profile, CURRENT
        )
    assert "unit quaternion" in exc.value.reason


def test_unknown_field_rejected(bundle):
    with pytest.raises(ActionRejected) as exc:
        validate_action({"arms": {"robot0": {"teleport": True}}}, bundle.control_profile, CURRENT)
    assert "unknown field" in exc.value.reason


def test_operating_z_uses_fixed_support_not_object_initialization_offset():
    from types import SimpleNamespace
    from xml.etree import ElementTree

    import numpy as np

    from environments.libero.backend import _work_surface_z

    arena = SimpleNamespace()
    env = SimpleNamespace(model=SimpleNamespace(mujoco_arena=arena), workspace_offset=(0, 0, -0.035))
    arena.table_top_abs = np.array([0, 0, 0.91])
    assert _work_surface_z(env) == 0.91
    del arena.table_top_abs
    env.floor_offset = env.workspace_offset
    assert _work_surface_z(env) is None
    arena.floor_body = ElementTree.fromstring(
        '<body pos="0 0 0.09"><geom type="plane" pos="0 0 -0.01"/></body>'
    )
    assert _work_surface_z(env) == pytest.approx(0.08)
    arena.floor_body.set("pos", "0 0 0.01")
    assert _work_surface_z(env) == 0
    arena.floor_body.set("euler", "1 0 0")
    assert _work_surface_z(env) is None


def test_explicit_gripper_goal_must_converge_even_when_wrist_is_stationary():
    from environments.libero.backend import _gripper_reached

    assert _gripper_reached(None, 0.4, 0.05)
    assert not _gripper_reached(1.0, 0.15, 0.05)
    assert _gripper_reached(1.0, 0.97, 0.05)
    assert not _gripper_reached(0.0, 0.23, 0.05)
    assert _gripper_reached(0.5, 0.54, 0.05)
    assert not _gripper_reached(0.5, 0.54, 0.01)


def test_gripper_ratio_bounds(bundle):
    with pytest.raises(ActionRejected):
        validate_action({"arms": {"robot0": {"gripper": 1.5}}}, bundle.control_profile, CURRENT)
    with pytest.raises(ActionRejected):
        validate_action({"arms": {"robot0": {"gripper": True}}}, bundle.control_profile, CURRENT)
    targets = validate_action({"arms": {"robot0": {"gripper": 1.0}}}, bundle.control_profile, CURRENT)
    assert targets["robot0"].gripper == 1.0


def test_every_configured_arm_must_appear(bundle):
    with pytest.raises(ActionRejected) as exc:
        validate_action({"arms": {}}, bundle.control_profile, CURRENT)
    assert "must appear" in exc.value.reason


def test_unknown_arm_rejected(bundle):
    with pytest.raises(ActionRejected) as exc:
        validate_action(
            {"arms": {"robot0": {}, "left": {}}}, bundle.control_profile, CURRENT
        )
    assert "unknown arm id" in exc.value.reason


def test_act_without_current_state_rejected(bundle):
    with pytest.raises(ActionRejected) as exc:
        validate_action({"arms": {"robot0": {}}}, bundle.control_profile, {})
    assert "observe first" in exc.value.reason
