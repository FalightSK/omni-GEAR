"""Adaptive goals must expire and stop before another MCP motion."""
from __future__ import annotations

import time
from types import SimpleNamespace

import pytest

from cli.main import build_parser
from driver import adaptive
from driver.grounding import Grounding

pytestmark = pytest.mark.unit


@pytest.mark.parametrize("failure", [None, "stale", "slope", "robot", "budget", "unstable_outline"])
async def test_mixed_support_requires_repeatable_outline_and_level_depth(ctx, monkeypatch, failure):
    ctx.grounding.images = {"birdview": "photo"}
    ctx.adaptive.place = "on_surface"
    ctx.visual_regions = {"A": dict(x0=0, y0=0, x1=30, y1=30)}
    ctx.measured_candidates = {"A": {"shape": "inclined surface", "height_m": 0.5}}
    ctx.recovery = SimpleNamespace(depth_left=8 if failure == "budget" else 12)

    def index(image, threshold, limit):
        start = 13 if threshold == 35 and failure == "unstable_outline" else 10
        return {"C": dict(x0=start, y0=0, x1=40, y1=30)}, ""

    monkeypatch.setattr(adaptive, "visual_index", index)
    calls = []

    async def read(ctx, camera, region):
        calls.append(region)
        points = [{"xyz": [x, y, 0.02*x if failure == "slope" else 1]} for x in range(4) for y in range(4)]
        return dict(step=16 if failure == "stale" else 17, outcome="completed", center_on_robot=False,
                    closest_on_robot=failure == "robot", points=points)

    result = await adaptive.split_supports(ctx, read)
    assert len(calls) == int(failure not in ("budget", "unstable_outline"))
    assert result == ([] if failure else [dict(x0=18, y0=8, x1=32, y1=22)])


@pytest.mark.parametrize("change", [
    {}, {"camera": "agentview"}, {"step": 8}, {"outcome": "rejected"}, {"warning": "clipped_edge_box"},
    {"surface": {"state": "occluded"}}, {"surface": {"state": "measured", "agreement": "conflict"}},
    {"center_on_robot": True}, {"closest_on_robot": True}, {"geom_hint": {}},
    {"geom_hint": {"height_span_m": 0.02, "concave_rim": True}},
    {"raised_ring": {"radius_m": 0.04}}, {"tilted_ring": {"radius_m": 0.04}},
])
def test_rim_rejection_needs_complete_current_observation(change):
    measured = dict(step=10, camera="birdview", outcome="completed", surface={"state": "measured"},
                    geom_hint={"height_span_m": 0.02})
    assert adaptive.unsupported_rim({**measured, **change}, 10) == (not change)


@pytest.mark.parametrize("condition", ["steady", "drift", "outdated", "same", "occluded", "camera",
                                       "duplicate", "absent", "ambiguous", "unmeasured"])
def test_recheck_is_a_new_observation_of_the_old_location(condition):
    import json

    from driver.llm_agent import _rechecked_roles, _surface_anchor

    source = dict(x0=6, x1=20, y0=6, y1=20)
    goal = dict(x0=21, x1=40, y0=4, y1=23)
    key = "birdview", json.dumps(goal, sort_keys=True)
    sample = dict(step=10, camera_pose={"fovy_deg": 45}, outcome="completed", closest_3d=[1, 2, 3])
    ground = SimpleNamespace(step=10, cache={key: sample})
    anchor = _surface_anchor(ground, goal)
    prior = [(source, None), (goal, anchor)]
    ground.step = 10 if condition == "same" else 20
    fresh = dict(sample, step=ground.step, closest_3d=[1, 2.004, 3])
    ground.cache[key] = fresh
    regions = {"G": goal}
    if condition == "drift":
        fresh["closest_3d"][1] = 2.02
    if condition == "outdated":
        fresh["step"] = 10
    if condition == "occluded":
        fresh["closest_on_robot"] = True
    if condition == "camera":
        fresh["camera_pose"] = {"fovy_deg": 50}
    if condition == "duplicate":
        prior[0] = prior[1]
    if condition == "absent":
        ground.cache.clear()
    if condition == "ambiguous":
        regions["H"] = dict(goal, x0=20)
    ctx = SimpleNamespace(visual_regions=regions, grounding=ground,
                          measured_candidates={} if condition == "unmeasured" else {"G": {}})
    assert _rechecked_roles(ctx, prior) == ({"destination": "G"} if condition == "steady" else {})


@pytest.fixture
def ctx():
    ground = Grounding(limits={k: {"max_delta_pos_m": [0.04]*3} for k in ("a", "b")})
    ground.snapshot({"step": 17, "proprio": {"arms": {
        "a": {"ee_pos": [0, 0, 1.1], "ee_z_above_floor_m": 0.1},
        "b": {"ee_pos": [0, 0.5, 1.1], "ee_z_above_floor_m": 0.1},
    }}}, {})
    state = adaptive.State(time.monotonic()+50)
    state.refresh(ground)
    return SimpleNamespace(adaptive=state, grounding=ground, actions=0,
                           recovery=SimpleNamespace(remaining=7), tool_names=("read_depth",),
                           paired_regions={}, visual_regions={"X": {"x0": 2}})


def goal(**kw):
    return {"arm": "a", "offset": [0, 0, 0.07], "frame": 1, "max_actions": 4, **kw}


def test_only_current_snapshot_and_whole_exchanges_are_offered():
    log = [{"role": "system", "content": "task"}]
    for i in range(6):
        log.extend([
            {"role": "user", "content": [{"text": f"Current frame {i}."}, {"type": "image_url"}]},
            {"role": "assistant", "tool_calls": [{"id": i}]},
            {"role": "tool", "tool_call_id": i, "content": "done"},
        ])
    short = adaptive.history(log)
    assert [m for m in short if m["role"] == "user"] == [log[-3]]
    assert [m["tool_call_id"] for m in short if m["role"] == "tool"] == [3, 4, 5]
    assert [m["tool_calls"][0]["id"] for m in short if m["role"] == "assistant"] == [3, 4, 5]


@pytest.mark.parametrize("cmd,option", [("bench", "--out-root"), ("drive", "--out-dir")])
def test_policy_opt_in(cmd, option):
    parser = build_parser()
    args = [cmd, option, "result", "--env", "mock", "--task", "mock_pick_place"]
    assert parser.parse_args(args).policy == "assisted"
    assert parser.parse_args([*args, "--policy", "adaptive"]).policy == "adaptive"


@pytest.mark.parametrize("kw", [
    {"offset": [0, True, 0]}, {"offset": [0, float("nan"), 0]}, {"offset": [1, 2]},
    {"offset": [0, 0, -0.2]}, {"arm": "c"}, {"region": "?"}, {"max_actions": 8},
    {"max_actions": True}, {"frame": 0}, {"frame": True}, {"extra": 1},
])
async def test_invalid_before_motion(ctx, kw):
    with pytest.raises(adaptive.Interrupted):
        await adaptive.position(ctx, goal(**kw), None, None)


async def test_motion_uses_current_error_and_leaves_other_arm_still(ctx):
    commands = []

    async def act(c, cmd, phase):
        assert phase == "position"
        assert cmd["arms"]["b"] == {}
        _, _, dz = cmd["arms"]["a"]["delta_pos"]
        commands.append(dz)
        c.grounding.positions["a"][2] += 0.035
        c.actions += 1
        return {"outcome": "completed"}, False

    assert await adaptive.position(ctx, goal(), act, None) == ("reached", False)
    assert commands == pytest.approx([0.04, 0.035])


@pytest.mark.parametrize("event", ["cancel", "expiry", "stall", "timeout"])
async def test_interrupt_before_second_action(ctx, event):
    async def act(c, cmd, phase):
        c.actions += 1
        if event != "stall":
            c.grounding.positions["a"][2] += 0.02
        if event == "cancel":
            c.adaptive.cancel()
        if event == "timeout":
            c.adaptive.deadline = 0
        return {"outcome": "completed"}, False

    with pytest.raises(adaptive.Interrupted):
        await adaptive.position(ctx, goal(offset=[0, 0, 0.04], max_actions=1 if event == "expiry" else 3),
                                act, None)
    assert ctx.actions == 1


async def test_expired_letter_and_stale_depth(ctx):
    async def sample(c, camera, patch):
        assert patch == {"x0": 2}
        return {"outcome": "completed", "step": 16, "center_3d": [0, 0, 1.02]}

    with pytest.raises(adaptive.Interrupted, match="depth"):
        await adaptive.position(ctx, goal(region="X"), None, sample)
    ctx.grounding.generation += 1
    with pytest.raises(adaptive.Interrupted, match="Expired frame"):
        await adaptive.position(ctx, goal(region="X"), None, None)


def compile_plan(ctx, order):
    from driver.program import Program

    ctx.paired_regions = {
        key: SimpleNamespace(camera=cam) for key, cam in
        [("A", "birdview"), ("B", "a_eye_in_hand"), ("C", "b_eye_in_hand"), ("D", "birdview")]
    }
    return Program.parse(ctx, {"steps": [{"op": op, "arm": arm, "region": tag} for op, arm, tag in order]})


def test_moved_region_is_a_dependency_only_after_authorized_release(ctx):
    first = [("pick", "a", "B"), ("place", "a", "A")]
    second = [("pick", "b", "C"), ("place", "b", "B")]
    linked = compile_plan(ctx, first+second)
    assert linked.dependency and not linked.simultaneous
    assert linked.schedule() == (("pick", ("a",)), ("place", ("a",)),
                                  ("pick", ("b",)), ("place", ("b",)))
    assert linked.pairs(ctx.paired_regions)["b"][1] == ctx.paired_regions["A"]
    parallel = compile_plan(ctx, [first[0], second[0], first[1], ("place", "b", "D")])
    assert not parallel.dependency and parallel.simultaneous
    assert parallel.schedule() == (("pick", ("a", "b")), ("place", ("a", "b")))
    with pytest.raises(adaptive.Interrupted):
        compile_plan(ctx, [first[0], second[0], first[1], second[1]])


@pytest.mark.parametrize("order", [
    [("pick", "a", "C"), ("place", "a", "D")],
    [("pick", "a", "B"), ("place", "b", "A")],
    [("pick", "a", "B"), ("place", "a", "C")],
    [("pick", "a", "B"), ("place", "a", "B")],
    [("place", "a", "A"), ("pick", "a", "B")],
    [("pick", "a", "B"), ("pick", "b", "C")],
    [("pick", "a", "B"), ("place", "a", "X")],
])
def test_reject_invalid_dependencies_before_act(ctx, order):
    with pytest.raises(adaptive.Interrupted):
        compile_plan(ctx, order)


async def test_unverified_lift_prevents_transport_and_release(ctx):
    from driver.skills import Halt, Skills

    seen = []

    def stage(name):
        async def run(group):
            seen.append((name, group))
            if name == "lift":
                raise Halt("slip")
        return run

    skills = Skills(*(stage(name) for name in
                      ("approach", "close", "lift", "carry", "lower", "release", "withdraw")))
    plan = compile_plan(ctx, [("pick", "a", "B"), ("place", "a", "D")])
    with pytest.raises(Halt, match="slip"):
        await skills.perform(plan.schedule())
    assert seen == [("approach", ("a",)), ("close", ("a",)), ("lift", ("a",))]


def test_program_audit_separates_proposal_from_accepted_steps():
    import json

    from driver.evaluation import selection_audit

    steps = [{"op": "pick", "arm": "x", "region": "F"}, {"op": "place", "arm": "x", "region": "A"}]
    call = {"name": "manipulate", "arguments": json.dumps({"frame": 1, "steps": steps})}
    events = [{"type": "assistant", "turn": i, "tool_calls": [call], "usage": {"total_tokens": 39}}
              for i in (1, 2)]
    events.append({"type": "program", "turn": 2, "steps": steps, "dependency": False,
                   "schedule": [["pick", ["x"]], ["place", ["x"]]]})
    result = selection_audit(events, False)
    blocked, executed = result["attempts"]
    assert not blocked["validated"] and blocked["source"] is None
    assert executed["validated"] and executed["source"] == "F" and executed["destination"] == "A"
    assert result["tokens_through_request"] == result["tokens_after_request"] == 39


async def test_unreachable_before_expiry_abstains(ctx):
    with pytest.raises(adaptive.Interrupted, match="out of reach before expiry"):
        await adaptive.position(ctx, goal(max_actions=1), None, None)
    assert ctx.actions == 0


async def test_moved_support_interrupts_before_following_stale_letter(ctx):
    async def sample(c, camera, patch):
        point = [0, 0.025*c.actions, 1.1]
        return {"outcome": "completed", "step": c.grounding.step,
                "center_3d": point, "points": [{"xyz": point}]*4}

    async def act(c, cmd, phase):
        c.actions += 1
        c.grounding.step += 1
        c.grounding.positions["a"][2] += 0.035
        return {"outcome": "completed"}, False

    with pytest.raises(adaptive.Interrupted, match="Support moved"):
        await adaptive.position(ctx, goal(region="X"), act, sample)
    assert ctx.actions == 1


@pytest.mark.parametrize("change", ["still", "expired", "moved", "stale", "occluded", "off-axis"])
async def test_two_hands_share_reads_and_only_reuse_search_pixels(ctx, monkeypatch, change):
    from driver import coordinated, planning

    ground = ctx.grounding
    ctx.log = lambda event: None
    monitor = ctx.adaptive.monitor
    pairs, views, proposals, reads = {}, {}, {}, []
    for arm, pos in ground.positions.items():
        pairs[arm] = (coordinated.Region(arm, (20, 40, 40, 40), 43), None)
        views[arm] = ([0.02, pos[1], 1.0], 0.04, [0.025]*2)
        monitor.mark(ctx, arm, "release", "confirmed")
    monkeypatch.setattr(coordinated, "wrist_patch", lambda _, source: source)
    monkeypatch.setattr(planning, "projected", lambda g, cam, aim, _: {"aim": aim})

    async def sample(_, camera, region):
        reads.append(camera)
        ctx.recovery.depth_left -= 1
        if "aim" not in region:
            return {}
        point = region["aim"].copy()
        assert point[0] == 0
        if len(reads) > 4 and change == "off-axis":
            point[0] += 0.02
        step = ground.step - int(len(reads) > 4 and change == "stale")
        return {"outcome": "completed", "points": [{"xyz": point}]*4, "step": step, "center_3d": point}

    async def observe(budget):
        ctx.recovery.depth_left = budget
        await adaptive.check_tops(ctx, pairs, pairs, views, sample, proposals)

    await observe(3)
    await observe(6)
    assert not reads
    ground.generation += 1
    ground.step += 1
    await observe(4)
    assert reads == ["a", "a", "b", "b"]
    ground.generation += 2 if change == "expired" else 1
    ground.step += 1
    if change == "moved":
        ground.positions["b"][0] += 0.02
    if change == "occluded":
        monkeypatch.setattr(coordinated, "wrist_patch", lambda *_: None)
    await observe(2)
    for arm in pairs:
        assert (monitor.latest[arm, "persistence"].state == "confirmed") == (change == "still")
    assert reads[4:] == ([] if change in ("expired", "moved", "occluded") else ["a", "b"])


def test_new_comparison_supersedes_only_prior_front_crops():
    def panel(label):
        return [{"type": "text", "text": label}, {"type": "image_url", "image_url": {"url": label}}]

    crops = panel("Front crops by current letter. Read labels first.")
    scene, wrist = panel("Current frame 3."), panel("Wrist detail")
    log = [{"role": "system", "content": "task"},
           {"role": "user", "content": scene + wrist + crops},
           {"role": "assistant", "tool_calls": [{"id": "a"}]},
           {"role": "tool", "tool_call_id": "a", "content": "comparison ready"}]
    comparison = panel("All current letters. Left: overhead.")
    assert adaptive.history(log) == log
    incomplete = log + [{"role": "user", "content": comparison[:1]}]
    assert adaptive.history(incomplete) == incomplete
    fresh = log + [{"role": "user", "content": comparison}]
    assert adaptive.history(fresh) == [log[0], {"role": "user", "content": scene + wrist}, *fresh[2:]]
    assert log[1]["content"] == scene + wrist + crops


def test_half_closed_hand_triggers_a_new_view_only_with_current_width(ctx):
    ctx.current_ee_pos = [0.0, 0.0, 1.1]
    ctx.current_gripper_ratio = 0.5
    ctx.jaw_travel = 0.04
    sample = {"outcome": "completed", "step": 17, "camera": "birdview",
              "center_3d": [0.05, 0.01, 1.03], "geom_hint": {"height_span_m": 0.045, "span_y_m": 0.05}}
    assert adaptive.jaw_survey(ctx, sample) == "-Y"
    assert adaptive.jaw_survey(ctx, {**sample, "center_3d": [0.05, -0.01, 1.03]}) == "+Y"
    for change in ({"step": 16}, {"camera": "other"}, {"center_on_robot": True},
                   {"raised_ring": {"radius_m": 0.055}}, {"geom_hint": {}},
                   {"geom_hint": {"height_span_m": 0.04, "span_y_m": 0.13}},
                   {"geom_hint": {"height_span_m": 0.2, "span_y_m": 0.10}}):
        assert adaptive.jaw_survey(ctx, {**sample, **change}) is None
    ctx.jaw_travel = 0.06
    assert adaptive.jaw_survey(ctx, sample) is None
    ctx.current_gripper_ratio, ctx.jaw_travel = 0.02, 0.04
    assert adaptive.jaw_survey(ctx, sample) is None


@pytest.mark.parametrize("change", [
    "clear", "unrelated", "thin", "visible", "sparse", "budget", "between", "container", "missing",
])
def test_rim_view_needs_local_occlusion_and_no_compatible_surface(change):
    shapes = ["occluded"] * 3 + ["low"] * 5
    if change == "visible":
        shapes[-1] = "raised ring"
    if change == "sparse":
        shapes[2] = "low"
    if change == "clear":
        shapes = ["low"] * 3
    ctx = SimpleNamespace(
        adaptive=SimpleNamespace(pick="top_label" if change == "thin" else "top_rim"),
        requires_between=change == "between", requires_container=change == "container",
        recovery=SimpleNamespace(depth_left=15 if change == "budget" else 16),
        measured_candidates={k: {"shape": s} for k, s in enumerate(shapes)},
    )
    blocked = set() if change == "unrelated" else {(0, 0, 1.2)}
    assert adaptive.needs_rim_view(ctx, blocked) is (change == "missing")


def test_partial_edge_needs_a_distinct_local_occlusion(ctx):
    hit = {"outcome": "completed", "step": 17, "camera": "birdview",
           "center_3d": [0, 0.20, 0.94], "closest_on_robot": True, "closest_3d": [0, 0.12, 1.4]}
    blocked = set()
    detect = adaptive.obscured
    assert not detect(ctx.grounding, hit, blocked, 1, protect_edge=True)
    assert not blocked
    assert not detect(ctx.grounding, {**hit, "closest_3d": [0, 0.025, 1.4]}, blocked, 1)
    assert not detect(ctx.grounding, hit, blocked, 2)
    for change in ({"center_on_robot": True}, {"step": 11}, {"center_3d": None}):
        assert not detect(ctx.grounding, {**hit, **change}, blocked, 3, protect_edge=True)
    assert len(blocked) == 1
    assert detect(ctx.grounding, hit, blocked, 3, protect_edge=True)
    assert len(blocked) == 2


def test_view_blockage_needs_distinct_current_robot_hits(ctx):
    sample = {"outcome": "completed", "step": 17, "camera": "birdview",
              "center_3d": [0, 0, 1.2], "center_on_robot": True}
    blocked = set()
    assert not adaptive.obscured(ctx.grounding, sample, blocked, 1)
    assert not adaptive.obscured(ctx.grounding, sample, blocked, 2)
    other = {**sample, "center_3d": [0, 0.02, 1.1]}
    for change in ({"step": 16}, {"camera": "wrist"}, {"outcome": "rejected"}, {"center_on_robot": False}):
        assert not adaptive.obscured(ctx.grounding, {**other, **change}, blocked, 3)
    assert adaptive.obscured(ctx.grounding, other, blocked, 3)
    assert not adaptive.obscured(ctx.grounding, other, blocked, 5)
    distant = {**sample, "center_3d": [0.1, 0.11, 1.2]}
    assert not adaptive.obscured(ctx.grounding, distant, blocked, 3)
    assert len(blocked) == 2
    blocked.clear()
    for row in (sample, other):
        hit = {**row, "closest_on_robot": True, "closest_3d": [0.05, 0.05, 1.3]}
        assert not adaptive.obscured(ctx.grounding, hit, blocked, 2)
    assert len(blocked) == 1


@pytest.mark.parametrize("failure", [None, "arm", "stale", "no_wall", "already_known",
                                    "budget", "wrong_grasp"])
async def test_secondary_rim_windows_require_current_independent_evidence(ctx, monkeypatch, failure):
    def box(n):
        return dict(x0=n, y0=n, x1=n+10, y1=n+10)

    ctx.grounding.images = {"birdview": "photo"}
    ctx.adaptive.pick = "top_label" if failure == "wrong_grasp" else "top_rim"
    ctx.visual_regions = {"A": box(0)}
    ctx.measured_candidates = {"A": {"shape": "raised ring" if failure == "already_known" else "low"}}
    ctx.recovery = SimpleNamespace(depth_left=8 if failure == "budget" else 19)

    def index(image, threshold, limit):
        assert image == "photo"
        # The first overlaps A. The next appears at only one threshold.
        return {i: box(v) for i, v in enumerate([1, threshold*5, 20, 40, 60, 80])}, ""

    monkeypatch.setattr(adaptive, "visual_index", index)
    probes = []

    async def read(ctx, camera, region):
        assert camera == "birdview"
        probes.append(region)
        return dict(outcome="completed", step=16 if failure == "stale" else 17,
                    closest_on_robot=failure == "arm", raised_ring=failure != "no_wall")

    result = await adaptive.recover_rims(ctx, read)
    candidates = [box(20), box(40), box(60)]
    assert probes == ([] if failure in {"already_known", "budget", "wrong_grasp"} else candidates)
    assert result == (candidates if failure is None else [])
    ctx.adaptive.additional = candidates.copy()
    ctx.grounding.generation += 1
    ctx.adaptive.refresh(ctx.grounding)
    assert not ctx.adaptive.additional


async def test_control_mode_changes_do_not_reset_a_failed_selection(ctx):
    from driver.llm_agent import _adaptive_call

    state = ctx.adaptive
    ctx.holding_likely = False
    ctx.measured_candidates = {"X": {"shape": "low"}}
    state.survey = (state.generation, ctx.visual_regions.copy())
    state.failures = 2
    ctx.messages, ctx.turns, ctx.log = [], 1, lambda event: None
    assert not await _adaptive_call(ctx, "take_control", "1", {})
    assert not await _adaptive_call(ctx, "resume_selection", "2", {"frame": state.frame})
    assert state.failures == 2 and not state.manual and state.survey is None
    assert not await _adaptive_call(ctx, "take_control", "3", {})
    assert not state.can_resume(ctx)
