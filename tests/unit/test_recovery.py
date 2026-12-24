"""Task-independent recovery tests. A deferred helper must not actuate."""

import json

import pytest

from driver import llm_agent as driver
from driver.recovery import Recovery, grasp_limit, grasp_scores

pytestmark = pytest.mark.unit


@pytest.mark.parametrize("extra,reason", [
    ({"height_span_m": .0009}, "boundary"),
    ({"height_span_m": .25}, "mixed depths"),
    ({"span_y_m": .041}, "current jaw gap"),
    ({"concave_rim": True}, "wall contact"),
    ({"height_span_m": .012, "span_y_m": .04}, None),
    ({"concave_rim": True, "contact_xyz": [0, 0, .03], "span_y_m": .12}, None),
])
def test_grasp_feedback_matches_admission(extra, reason):
    hint = {"pinch_z": .02, "height_span_m": .05, **extra}
    message = grasp_limit(hint, .041)
    assert (reason in message) if reason else message is None
    assert bool(grasp_scores(hint, .041, [])) == (reason is None)


def context():
    return driver._DriverContext(None, [], lambda _: None, current_ee_pos=[0, 0, 0.3])


def test_restart_reserves_return_to_clear_view_at_per_axis_limits():
    origin = (0.1, 0.2, 0.3)
    now = (-0.11, 0.085, 0.23)
    assert Recovery.retreat_cost(None, now, None) == 1
    assert Recovery.retreat_cost(now, now, None) == 1
    assert Recovery.retreat_cost(origin, now, None) == 5
    assert Recovery.retreat_cost(origin, now, [0.03, 0.01, 0.03]) == 12
    assert Recovery.retreat_cost(origin, now, [0.03, 0, 0.03]) == float("inf")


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


@pytest.mark.parametrize("depth", [None, 0, 5])
async def test_lateral_carry_requires_support_for_labeled_source(depth):
    ctx = context()
    ctx.recovery.depth_left = depth
    ctx.holding_likely = True
    ctx.effect.intent = "transport"
    ctx.effect.mark("awaiting_observation")
    await driver._handle_servo_to(ctx, "carry", {"x": 0.2, "y": 0, "z": 0.3})
    assert json.loads(ctx.messages[-1]["content"])["reason"] == "uncertain"
    assert not ctx.actions


@pytest.mark.parametrize("adaptive", [False, True])
@pytest.mark.parametrize("limit,step,expected", [(1, 0.04, 1), (2, 0.04, 1), (3, 0.04, 3), (4, 0.02, 1)])
async def test_recheck_fits_the_servo_action_and_step_limits(monkeypatch, limit, step, expected, adaptive):
    from driver.adaptive import State

    ctx = context()
    ctx.holding_likely = True
    ctx.assisted = not adaptive
    ctx.adaptive = State(float("inf")) if adaptive else None
    ctx.effect.intent = "transport"
    ctx.effect.mark("lift_supported")
    ctx.grasped_target_id = "rim"
    ctx.saved_targets = [{"id": "rim", "concave_rim": True}]
    actions = []

    async def act(ctx, args):
        delta = args["arms"]["robot0"]["delta_pos"]
        actions.append(delta)
        ctx.current_ee_pos = [x+y for x, y in zip(ctx.current_ee_pos, delta, strict=True)]
        if len(actions) == 1:
            ctx.effect.mark("uncertain")
        return {"outcome": "partial"}, False

    async def recheck(ctx):
        assert not ctx.effect.carry_supported
        actions.append([0, 0, 0.03])
        ctx.current_ee_pos[2] += 0.03
        ctx.effect.mark("lift_supported")
        return {"outcome": "partial"}, False

    monkeypatch.setattr(driver, "_step_mcp_act", act)
    monkeypatch.setattr(driver, "_recheck_carry", recheck)
    await driver._handle_servo_to(ctx, "test", dict(x=0.2, y=0, z=0.3, max_acts=limit, step_limit_m=step))
    assert json.loads(ctx.messages[-1]["content"])["acts_used"] == len(actions) == expected
    assert max(abs(x) for dp in actions for x in dp) <= step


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


async def test_agent_finish_keeps_question_separate_from_verdict(monkeypatch, tmp_path):
    from types import SimpleNamespace

    from recording.progress import Progress, recent

    calls = []

    async def call(name, args):
        calls.append((name, args))
        return {"success": False}

    ctx = context()
    ctx.session = SimpleNamespace(call_tool=call)
    ctx.adaptive = SimpleNamespace(agent_led=True)
    path = tmp_path / "progress.jsonl"
    ctx.log = Progress(path, console=False).record
    monkeypatch.setattr(driver, "json_text", lambda value: value)
    assert await driver._handle_finish(ctx, "id", {"reason": "Which object?"})
    assert calls == [("finish", {"reason": "unverified_model_stop"})]
    report, stop = recent(path, 0)
    assert report["type"] == "unverified_report"
    assert report["detail"] == "Model response (unverified) · Which object?"
    assert stop["detail"] == "unverified_model_stop"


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


def test_ungaspable_stack_can_be_a_visual_rival_but_does_not_authorize_motion():
    ctx = context()
    ctx.grasp_plan = "top"
    ctx.visual_regions = dict.fromkeys("WXYZ", {})
    ctx.measured_candidates = {
        "W": {"shape": "raised ring"}, "X": {"shape": "inclined surface"},
        "Y": {"shape": "low"}, "Z": {"shape": "flat"},
    }
    args = dict(cue="item above the narrow base", contrast="on a larger base", alternative="X")
    assert driver._competitors(ctx, "W", "Z") == ["Y"]
    assert not driver._identity_issue(ctx, "W", "Z", args)
    del ctx.visual_regions["X"]
    assert driver._identity_issue(ctx, "W", "Z", args)
    assert not ctx.actions


async def test_stationary_transfer_rejections_allow_one_correction_per_frame():
    ctx = context()
    ctx.grasp_plan = "top"
    ctx.grounding.step = 47
    ctx.visual_regions = {"K": {}}
    request = dict(source="K", destination="K")
    assert not await driver._handle_transfer(ctx, "bad", request)
    assert await driver._handle_transfer(ctx, "repeat", dict(request, destination="L"))
    assert ctx.recovery.stop_reason == "unresolved_selection" and not ctx.actions
    recovery = Recovery()
    assert not recovery.reject_transfer(47)
    assert not recovery.reject_transfer(48)
    assert recovery.reject_transfer(48)


def test_stack_inspection_needs_new_visual_evidence():
    args = dict(cue="raised rim", contrast="lower rim")
    for support in (None, "", 4, "uNSure", "Unknown.", "Raised   rim.", "lower rim"):
        assert not driver._support_evidence(dict(args, support_cue=support))
    assert driver._support_evidence(dict(args, support_cue="top surface with knobs below"))


@pytest.mark.parametrize("floor", [0, -0.03, 0.9])
def test_angled_lift_uses_a_single_operating_plane(floor):
    ctx = context()
    ctx.current_floor_z = floor
    ctx.saved_targets = [{"id": "target", "world_xyz": [0, 0, floor + 0.14]}]
    assert driver._carry_z(ctx, floor + 0.092, floor + 0.14, 0.15, angled=True) == pytest.approx(floor+0.34)
    assert driver._carry_z(ctx, floor + 0.092, floor + 0.14, 0.15, angled=False) == pytest.approx(floor+0.29)
    assert driver._carry_z(ctx, floor + 0.29, floor + 0.14, 0.15, angled=True) == pytest.approx(floor+0.44)


async def test_failed_source_explains_which_role_is_unsafe_and_never_picks_an_alternative(monkeypatch):
    ctx = context()
    ctx.grasp_plan, ctx.visual_regions = "top", {"X": {}, "Y": {}}
    ctx.measured_candidates["X"] = {"shape": "inclined surface"}

    async def unsafe(ctx, call_id, args):
        ctx.messages.append({"role": "tool", "content": json.dumps({
            "outcome": "completed", "warning": "uneven_or_slanted_surface: recheck destination"
        })})
        return False

    monkeypatch.setattr(driver, "_handle_read_depth", unsafe)
    request = dict(source="X", destination="Y")
    assert not await driver._handle_transfer(ctx, "blocked", request)
    issue = json.loads(ctx.messages[-1]["content"])["previous_issue"]
    assert "source X" in issue and "recheck destination" not in issue
    assert await driver._handle_transfer(ctx, "repeat", request)
    assert ctx.recovery.stop_reason == "unresolved_selection" and not ctx.actions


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


def test_carry_stride_requires_evidence_and_an_achievable_budget():
    from types import SimpleNamespace

    path = [(0, 0, .36), (0, .34, .36), (0, .34, .35)]
    ctx = SimpleNamespace(current_ee_pos=(0, 0, .1), current_gripper_ratio=.84,
                          effect=SimpleNamespace(carry_supported=True, lift_ratio=.84),
                          recovery=SimpleNamespace(remaining=19))
    assert driver._carry_stride(ctx, path) == .05
    for n in (14, 20):
        ctx.recovery.remaining = n
        assert driver._carry_stride(ctx, path) is None
    ctx.recovery.remaining = 19
    ctx.current_gripper_ratio = .89
    assert driver._carry_stride(ctx, path) is None
    ctx.current_gripper_ratio = .84
    ctx.effect.carry_supported = False
    assert driver._carry_stride(ctx, path) is None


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
    assert driver._top_carry_step(ctx, {"concave_rim": True}, descent=0.32) == 0.045
    assert driver._top_carry_step(ctx, {"concave_rim": True}, descent=0.32, lateral=0.04) == 0.035
    assert driver._top_carry_step(ctx, {"concave_rim": True}, lateral=0.48) == 0.04
    assert driver._top_carry_step(ctx, {"concave_rim": True}, descent=0.15) == 0.035
    ctx.current_gripper_ratio = 0.94
    assert driver._top_carry_step(ctx, {"concave_rim": True}, descent=0.32) == 0.035
    ctx.action_history = [dict(gripper=1, gripper_ratio=r, outcome="partial") for r in (0.938, 0.941, 0.94)]
    assert driver._top_carry_step(ctx, {"concave_rim": True}, lateral=0.48) == 0.04
    ctx.action_history[0]["gripper_ratio"] = 0.91
    assert driver._top_carry_step(ctx, {"concave_rim": True}, lateral=0.48) == 0.035
    ctx.action_history[0]["gripper_ratio"], ctx.effect.lift_ratio = 0.94, 0.84
    assert driver._top_carry_step(ctx, {"concave_rim": True}, lateral=0.48) == 0.035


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


def test_small_rim_at_a_wall_needs_an_overlapping_enclosing_fit_for_release():
    inner = {"center_xy": [0.06, 0], "radius_m": 0.031, "top_z": 0.142}
    original = {"center_3d": [0.05, 0.03, 0.06], "raised_ring": inner}
    ring = {"center_xy": [0, 0], "radius_m": 0.075, "top_z": 0.14}
    wider = {"outcome": "completed", "surface": {"state": "measured"}, "raised_ring": ring}
    assert not driver._same_container(original, wider)
    assert driver._same_container(original, wider, fragment=True)
    for example in (
        dict(original, center_3d=[0.07, 0, 0.06]), dict(original, center_3d=[0.06, 0, 0.14]),
        dict(original, raised_ring=dict(inner, top_z=0.12)),
        dict(original, raised_ring=dict(inner, center_xy=[0.04, 0])),
        dict(original, raised_ring=dict(inner, center_xy=[0.12, 0])),
        dict(original, raised_ring=dict(inner, radius_m=0.07)),
        dict(original, raised_ring=None),
    ):
        assert not driver._same_container(example, wider, fragment=True)
    assert not driver._same_container(original, dict(wider, warning="conflict"), fragment=True)


def test_pitch_guard_allows_reducing_a_tilt_in_either_direction():
    for sign in (-1, 1):
        current = [0.955, 0, sign*0.296, 0]
        assert driver._increases_tilt(current, [0.987, 0, sign*0.16, 0])
        assert not driver._increases_tilt(current, [0.987, 0, -sign*0.16, 0])


def test_top_entry_stays_in_middle_third_only_on_broad_thin_surfaces():
    hint = dict(height_span_m=0.019, span_x_m=0.06, span_y_m=0.04)
    assert driver._top_entry_x(0.05, 0, hint) == pytest.approx(0.04)
    assert driver._top_entry_x(0.05, 0.3, hint) == pytest.approx(0.06)
    assert driver._top_entry_x(0.05, 0.052, hint) == pytest.approx(0.052)
    assert driver._top_entry_x(0.05, 0, dict(hint, span_x_m=0.18)) == pytest.approx(0.038)
    for other in ({}, dict(hint, span_x_m=0.04), dict(hint, height_span_m=0.06),
                  dict(hint, concave_rim=True)):
        assert driver._top_entry_x(0.05, 0, other) == 0.05


def test_side_entry_preserves_clearance_for_the_measured_body():
    assert driver._entry_clearance({}) == 0.04
    assert driver._entry_clearance({"span_x_m": 0.016}) == 0.03
    assert driver._entry_clearance({"span_x_m": 0.060}) == pytest.approx(0.042)


def test_inner_support_check_cannot_shift_the_aim_or_accept_an_exposed_floor():
    original = dict(center_3d=[0.02, 0, 0.006], full_min_z=0,
                    geom_hint={"height_span_m": 0.018}, surface={"state": "measured"})
    box = dict(x0=14, x1=28, y0=10, y1=24)
    inner = dict(original, outcome="completed", geom_hint={"height_span_m": 0.002})
    assert driver._support_window(box, original) == dict(x0=18, x1=24, y0=14, y1=20)
    assert driver._same_support(original, inner)
    for bad in (dict(original, geom_hint={"height_span_m": 0.05}), dict(original, center_on_robot=True),
                dict(original, closest_on_robot=True), dict(original, surface={"state": "sparse"})):
        assert driver._support_window(box, bad) is None
    for bad in (dict(inner, warning="occluded"), dict(inner, center_3d=[0.03, 0, 0.006]),
                dict(inner, geom_hint={"height_span_m": 0.006}), dict(inner, outcome="rejected"),
                dict(inner, surface={"state": "sparse"})):
        assert not driver._same_support(original, bad)
    assert not driver._same_support(dict(original, full_min_z=0.006), inner)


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
