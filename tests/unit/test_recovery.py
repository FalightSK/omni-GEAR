"""Task-independent recovery tests. A deferred helper must not actuate."""

import json

import pytest

from driver import llm_agent as driver
from driver.recovery import Recovery, grasp_scores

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


def test_alternative_may_be_a_current_unmeasured_region_or_a_hollow_object():
    ctx = context()
    ctx.grasp_plan = "top"
    ctx.visual_regions = {tag: {} for tag in "ABCDE"}
    ctx.measured_candidates = {"A": {"shape": "low"}, "B": {"shape": "raised ring"},
                               "C": {"shape": "flat"}, "D": {"shape": "occluded"}}
    assert driver._competitors(ctx, "A", "C") == ["B"]
    args = dict(cue="beside the cup", contrast="near the front edge")
    for alt in "BE":
        assert not driver._identity_issue(ctx, "A", "C", dict(args, alternative=alt))
    for alt in "ACDX":
        assert driver._identity_issue(ctx, "A", "C", dict(args, alternative=alt))


def test_occlusion_survey_is_one_empty_hand_move_with_budget_for_transfer():
    ctx = context()
    ctx.grasp_plan, ctx.current_ee_pos = "top", [0, 0, 0.4]
    ctx.recovery.remaining, ctx.recovery.depth_left = 37, 6
    assert driver._can_clear_view(ctx)
    for attr in ("holding_likely", "actions", "surveyed", "direct_control"):
        setattr(ctx, attr, True)
        assert not driver._can_clear_view(ctx)
        setattr(ctx, attr, False)
    ctx.recovery.remaining = 36
    assert not driver._can_clear_view(ctx)
    ctx.recovery.remaining, ctx.recovery.depth_left = 40, 5
    assert not driver._can_clear_view(ctx)
    ctx.recovery.depth_left, ctx.recovery.refresh_used = 20, True
    assert not driver._can_clear_view(ctx)


def test_longer_top_carry_requires_stable_centered_support():
    ctx = context()
    ctx.effect.lift_ratio = ctx.current_gripper_ratio = 0.5
    assert driver._top_carry_step(ctx, {}) == 0.035
    ctx.effect.mark("lift_supported")
    assert driver._top_carry_step(ctx, {}) == 0.035
    ctx.grasped_target_id = "one"
    assert driver._top_carry_step(ctx, {}) == 0.045
    assert driver._top_carry_step(ctx, {"concave_rim": True}) == 0.035
    ctx.held_center_offset_xy = [0.01, -0.02]
    assert driver._top_carry_step(ctx, {}) == 0.035
    ctx.held_center_offset_xy = None
    ctx.current_gripper_ratio = 0.55
    assert driver._top_carry_step(ctx, {}) == 0.035
    ctx.effect.lift_ratio = ctx.current_gripper_ratio = 0.9
    assert driver._top_carry_step(ctx, {}) == 0.035


def test_grasp_scoring_uses_width_clearance_and_jaw_travel():
    hint = dict(height_span_m=0.0797, pinch_z=0.06, mid_z=0.045, span_y_m=0.052)
    scores = grasp_scores(hint, 0.08, [])
    assert scores["top"] > scores["side"]
    for height in (0.099, 0.101):
        narrow = dict(hint, height_span_m=height, span_y_m=0.035)
        scores = grasp_scores(narrow, 0.08, [])
        assert scores["side"] > scores["top"]
        assert set(grasp_scores(narrow, 0.08, [(-0.05, 0, 0.12)])) == {"top"}
        assert not grasp_scores(narrow, 0.03, [])
    assert not grasp_scores({}, None, [])
    assert set(grasp_scores(dict(hint, height_span_m=0.02), None, [])) == {"top"}


def test_wider_probe_cannot_redirect_to_a_neighbor():
    original = {"center_3d": [0, 0, 0]}
    wider = {"outcome": "completed", "surface": {"state": "measured"},
             "raised_ring": {"center_xy": [0.01, 0], "radius_m": 0.05}}
    assert driver._same_container(original, wider)
    assert not driver._same_container(original, dict(wider, warning="occluded"))
    wider["raised_ring"]["center_xy"][0] = 0.08
    assert not driver._same_container(original, wider)


async def test_missing_rim_gets_one_concentric_check_then_stops(monkeypatch):
    import base64
    import io

    from PIL import Image

    ctx = context()
    ctx.grasp_plan = "top"
    ctx.requires_container = True
    ctx.recovery.depth_left = 6
    ctx.visual_regions = {"A": {}, "B": dict(x0=20, y0=21, x1=28, y1=29)}
    buf = io.BytesIO()
    Image.new("RGB", (64, 64)).save(buf, format="PNG")
    ctx.grounding.images["birdview"] = base64.b64encode(buf.getvalue()).decode()
    calls = []

    async def read(ctx, call_id, args):
        calls.append(args)
        data = {"outcome": "completed", "surface": {"state": "measured"}, "center_3d": [0, 0, 0]}
        ctx.messages.append({"role": "tool", "content": json.dumps(data)})
        return False

    monkeypatch.setattr(driver, "_handle_read_depth", read)
    assert await driver._handle_transfer(ctx, "attempt", {"source": "A", "destination": "B"})
    assert len(calls) == 3 and calls[-1]["region"] == dict(x0=9, x1=39, y0=10, y1=40)
    assert ctx.recovery.stop_reason == "unverified_container" and not ctx.actions


async def test_unmeasured_selection_preserves_depth_reserve_and_abstains():
    ctx = context()
    ctx.grasp_plan = "top"
    ctx.requires_container = True
    ctx.visual_regions = {"Q": {}, "X": {}}
    ctx.visibility = {"V": "visible"}
    ctx.recovery.depth_left = 4
    request = dict(source="Q", destination="X")
    assert not await driver._handle_transfer(ctx, "inspect", request)
    evidence = json.loads(ctx.messages[-1]["content"])
    assert "Q" in evidence["unmeasured"] and ctx.recovery.depth_left == 4
    assert await driver._handle_transfer(ctx, "again", request)
    assert ctx.recovery.stop_reason == "unresolved_selection"
    assert not ctx.actions and not ctx.holding_likely
