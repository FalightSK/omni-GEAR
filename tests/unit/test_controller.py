"""Controller validation and composition (control-contract v1)."""

from __future__ import annotations

import math

import pytest

from control.controller import ActionRejected, validate_action
from control.pose import quat_mul, quat_normalize

pytestmark = pytest.mark.unit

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
