"""Task-independent recovery tests. A deferred helper must not actuate."""

import json

import pytest

from driver import llm_agent as driver
from driver.recovery import Recovery

pytestmark = pytest.mark.unit


def context():
    return driver._DriverContext(None, [], lambda _: None, current_ee_pos=[0, 0, 0.3])


async def test_repeat_close_and_low_budget():
    ctx = context()
    ctx.recovery.failed_close(ctx.current_ee_pos, [1, 0, 0, 0])
    await driver._handle_grasp_and_verify(ctx, "a", {})
    assert json.loads(ctx.messages[-1]["content"])["reason"] == "repeat"
    ctx.current_ee_pos[0] += 0.02
    ctx.recovery.update({"model_actions": {"used": 7, "limit": 10}})
    await driver._handle_grasp_and_verify(ctx, "b", {})
    assert json.loads(ctx.messages[-1]["content"])["reason"] == "low_budget"
    assert not ctx.actions


async def test_conflicting_source_defers_carry():
    ctx = context()
    ctx.holding_likely = True
    ctx.effect.mark("source_stationary")
    await driver._handle_servo_to(ctx, "c", {"x": 1, "y": 0, "z": 0})
    assert json.loads(ctx.messages[-1]["content"])["reason"] == "source_stationary"


def test_change_orientation_or_position_and_handle_missing_depth():
    rec = Recovery(depth_left=0)
    rec.failed_close([0, 0, 0], [1, 0, 0, 0])
    assert rec.repeated([0, 0, 0], [-1, 0, 0, 0])
    assert not rec.repeated([0, 0, 0], [0, 1, 0, 0])
    assert "RGB" in rec.advice("occluded")["next"]
    assert rec.advice("motion_supported") is None


async def test_push_does_not_trigger_gripper_macros():
    ctx = context()
    ctx.effect.intent = "push"
    await driver._handle_grasp_and_verify(ctx, "x", {})
    assert json.loads(ctx.messages[-1]["content"])["reason"] == "direct_contact_motion"
    assert ctx.actions == 0


async def test_lateral_carry_requires_support_for_labeled_source():
    ctx = context()
    ctx.holding_likely = True
    ctx.effect.intent = "transport"
    ctx.effect.mark("awaiting_observation")
    await driver._handle_servo_to(ctx, "carry", {"x": 0.2, "y": 0, "z": 0.3})
    assert json.loads(ctx.messages[-1]["content"])["reason"] == "uncertain"
    assert not ctx.actions
