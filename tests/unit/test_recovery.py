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


def test_budget_and_duplicate_queries_are_step_scoped():
    r = Recovery(remaining=9)
    assert not r.fits("side", True)
    assert not r.duplicate(10, "observe", {})
    assert r.duplicate(10, "observe", {})
    assert not r.duplicate(11, "observe", {})
    assert not r.duplicate(11, "read_depth", {"candidate": "A"})
    assert r.duplicate(11, "read_depth", {"candidate": "A", "label": "new"})
    assert not r.duplicate(11, "read_depth", {"candidate": "B"})
    r.remaining = 30
    assert r.fits("side", True)
    r.transfer_cost = 32
    assert not r.fits("side", True)


async def test_ambiguous_transfer_can_inspect_once_but_never_close_without_cue():
    ctx = context()
    ctx.grasp_plan = "side"
    ctx.visual_regions = {"A": {}, "B": {}, "C": {}}
    ctx.measured_candidates = {k: {"shape": "tall"} for k in "AB"}
    args = {"source": "A", "destination": "C"}
    assert not await driver._handle_transfer(ctx, "first", args)
    assert ctx.recovery.refresh_used and not ctx.actions
    assert await driver._handle_transfer(ctx, "second", args)
    assert ctx.recovery.stop_reason == "unresolved_selection" and not ctx.actions
    args.update(cue="red lid", alternative="B", contrast="red lid")
    assert driver._identity_issue(ctx, "A", "C", args)
    args["contrast"] = "blue lid"
    assert not driver._identity_issue(ctx, "A", "C", args)
    ctx.visibility = {"A": "depth_conflict"}
    assert driver._identity_issue(ctx, "A", "C", args)


async def test_unconfirmed_finish_cannot_claim_success(monkeypatch):
    calls = []

    async def call(name, args):
        calls.append((name, args))
        return {"active": True, "backend": {"success": False}}

    from types import SimpleNamespace

    ctx = context()
    ctx.assisted = True
    ctx.session = SimpleNamespace(call_tool=call)
    ctx.grasp_plan = "side"
    monkeypatch.setattr(driver, "json_text", lambda value: value)
    assert await driver._handle_finish(ctx, "id", {"reason": "task completed"})
    assert calls == [("status", {}), ("finish", {"reason": "native_goal_unconfirmed"})]


def test_selection_evidence_follows_competitors_after_relabelling():
    ctx = context()
    ctx.grasp_plan = "top"
    ctx.measured_candidates = {k: {"shape": "low", "height": h}
                               for k, h in (("Y", 0.03), ("D", 0.031))}
    args = dict(cue="round edge", alternative="D", contrast="square edge")
    assert not driver._identity_issue(ctx, "Y", "C", args)
    for value in ("ROUND  EDGE.", "unknown?", None):
        assert driver._identity_issue(ctx, "Y", "C", dict(args, contrast=value))
    assert driver._identity_issue(ctx, "D", "C", args)
    assert driver._identity_issue(ctx, "Y", "C", dict(args, uncertain=True))
    ctx.requires_between = True
    assert not driver._identity_issue(ctx, "Y", "C", {})
