import base64
import io
import math
from types import SimpleNamespace

import pytest
from PIL import Image

from driver import adaptive, agent, planning
from driver.grounding import Grounding

pytestmark = pytest.mark.unit


@pytest.mark.parametrize("length", [1, 32, 33, 64, 82, 128, 257])
def test_balanced_tiles_preserve_coverage_and_cost(length):
    tiles = planning._tiles([7, 6+length])
    assert len(tiles) == math.ceil(length/32)
    assert all(0 <= hi-lo < 32 for lo, hi in tiles)
    assert [x for lo, hi in tiles for x in range(lo, hi+1)] == list(range(7, 7+length))


def test_tilted_depth_bound_covers_every_pixel_and_falls_back_at_horizon():
    pose = dict(pos=[0, 0, 1], quat_wxyz=[math.cos(.3), math.sin(.3), 0, 0], fovy_deg=90)
    box = dict(x0=12, x1=41, y0=66, y1=96)
    bound = planning._tile_limit((100, 100), pose, .1, box, 2.)
    for y in range(66, 97):
        assert .9/(math.cos(.6)-math.sin(.6)*(49.5-y)/50) <= bound < 2.
    pose["quat_wxyz"] = [math.cos(.75), math.sin(.75), 0, 0]
    assert planning._tile_limit((100, 100), pose, .1, dict(box, y0=0), 2.) == 2.
    assert planning._tile_limit((100, 100), pose, 1.1, box, 2.) == 2.


async def test_projection_guess_never_reuses_old_depth_or_accepts_changed_pose(ground):
    image = io.BytesIO()
    Image.new("RGB", (128, 128)).save(image, "PNG")
    ground.images = {"birdview": base64.b64encode(image.getvalue())}
    ctx = SimpleNamespace(grounding=ground, tool_names=["read_depth"], recovery=SimpleNamespace(depth_left=8))
    camera = dict(pos=[0, 0, 1], quat_wxyz=[1, 0, 0, 0], fovy_deg=60)
    hints, reads = {}, []

    async def sample(ctx, name, patch):
        reads.append(patch)
        return dict(outcome="completed", step=ground.step, camera_pose=dict(camera),
                    closest_3d=[0, 0, ground.step*.01])

    async def measure():
        return await planning.survey(ctx, sample, [0, 0, .1], [.02, 0, .1],
                                     radius=.012, plane=0, hints=hints)

    assert (await measure()).peak == .01 and len(reads) == 2
    ground.step += 1
    assert (await measure()).peak == .02 and len(reads) == 3
    camera["pos"] = [0, .1, 1]
    ground.step += 1
    assert (await measure()).peak is None and not hints
    assert (await measure()).peak == .03 and len(reads) == 6


@pytest.mark.parametrize("reason", ["occluded path", "missing or stale depth", ""])
async def test_optional_camera_only_resolves_robot_occlusion(monkeypatch, ground, reason):
    ground.images = {"side": "rgb"}
    policy = SimpleNamespace(agent_led=True, begin=lambda *_: None, check=lambda *_: None)
    ctx = SimpleNamespace(grounding=ground, adaptive=policy, tool_names=["read_depth"],
                          actions=0, turns=1, log=lambda _: None)
    args = dict(arm="a", offset=[.032, 0, 0], frame=1, max_actions=1, fallback_camera="side")
    queried = []

    async def survey(*a, **kw):
        return planning.Survey(None if reason else .15, 1, reason)

    async def alternate(*a, **kw):
        queried.append(kw["name"])
        return planning.Survey(.02, 1)

    async def act(ctx, command, phase):
        assert reason == "occluded path"
        ground.positions["a"][0] += command["arms"]["a"]["delta_pos"][0]
        return {"outcome": "completed"}, False

    monkeypatch.setattr(planning, "survey", survey)
    monkeypatch.setattr(planning, "alternate_view", alternate)
    if reason == "occluded path":
        assert await adaptive.position(ctx, args, act, None) == ("reached", False)
        assert queried == ["side"]
    else:
        with pytest.raises(adaptive.Interrupted, match="No clear route"):
            await adaptive.position(ctx, args, act, None)
        assert not queried
    with pytest.raises(adaptive.Interrupted, match="camera"):
        adaptive.Position.parse(ctx, dict(args, fallback_camera="absent"))


@pytest.fixture
def ground():
    area = Grounding(limits={"a": {"max_delta_pos_m": [0.04]*3}})
    area.snapshot({"step": 1, "proprio": {"arms": {"a": {
        "ee_pos": [0, 0, 0.08], "ee_z_above_floor_m": 0.08, "gripper_ratio": 0,
    }}}}, {})
    return area


def test_second_view_requires_model_choice_and_ik_support(ground):
    base = [{"function": {"name": name}} for name in ("act", "read_depth", "check_reachability")]

    def fields(tools):
        schema = next(s["function"] for s in agent.tools(tools, ground.limits)
                      if s["function"]["name"] == "position")
        return schema["parameters"]

    assert "second_camera" in fields(base)["properties"]
    assert "second_camera" not in fields(base)["required"]
    assert "second_camera" not in fields(base[:-1])["properties"]
    ground.images = {"front": "rgb", "wrist": "rgb"}
    ctx = SimpleNamespace(grounding=ground, adaptive=SimpleNamespace(agent_led=True),
                          tool_names=["read_depth", "check_reachability"])
    args = dict(frame=1, arm="a", offset=[0, .02, 0], max_actions=2, second_camera="wrist")
    for bad in (args, dict(args, fallback_camera="wrist"), dict(args, fallback_camera="absent")):
        with pytest.raises(adaptive.Interrupted):
            adaptive.Position.parse(ctx, bad)


@pytest.mark.parametrize("axis", [0, 1])
@pytest.mark.parametrize("peak", [None, .075, 0.])
async def test_direct_only_preserves_clearance_checks(ground, axis, peak):
    calls = []
    target = [0., 0., .08]
    target[axis] = .06

    async def check(start, end):
        calls.append(end)
        return planning.Survey(peak, 1, "missing or stale depth" if peak is None else "")

    move, report = await planning.steer(ground, "a", target, 4, check, [], carrying=False,
                                        direct_only=True)
    assert len(calls) == 1
    if peak == 0:
        assert move[axis] == pytest.approx(.04)
        return
    assert move is None and list(report["rejected"]) == ["direct"]
    step = report["blocked_steps"]["direct"]
    assert step["delta_xyz_m"][axis] == .04
    assert "optical_shortfall_m" not in step
    if peak is not None:
        assert step["vertical_margin_m"] == pytest.approx(-.007)


def test_direct_only_is_an_explicit_agent_choice(ground):
    ctx = SimpleNamespace(grounding=ground, adaptive=SimpleNamespace(agent_led=True))
    args = dict(frame=1, arm="a", offset=[.02, 0, 0], max_actions=1)
    assert not adaptive.Position.parse(ctx, args).direct_only
    for value in (1, None, "true"):
        with pytest.raises(adaptive.Interrupted):
            adaptive.Position.parse(ctx, dict(args, direct_only=value))
    ctx.adaptive.agent_led = False
    with pytest.raises(adaptive.Interrupted):
        adaptive.Position.parse(ctx, dict(args, direct_only=True))


def _observe_pinch(ground, step, x, issue=None):
    points = [dict(part="left_finger", point=[x, -.02, .08]),
              dict(part="right_finger", point=[x, .02, .08])]
    parts = [p["part"] for p in points]
    if issue == "shift":
        points[0]["point"][0] += .008
    if issue == "new":
        points.append(dict(part="left_finger", point=[x, -.02, .1]))
    if issue == "wrist":
        parts.append("wrist")
    if issue == "loss":
        points.pop()
    if issue == "missing":
        points = None
    arms = {"a": dict(ee_pos=[x, 0, .08], ee_quat_wxyz=[1, 0, 0, 0],
                      gripper_ratio=.44 if issue == "slip" else .4, ee_z_above_floor_m=.08)}
    if issue == "ambiguous":
        arms["b"] = arms["a"]
    ground.snapshot(dict(step=step, proprio=dict(arms=arms, touching=points,
                                                contact_parts_during_action=parts)),
                    ground.images, moved=True)


@pytest.mark.parametrize("issue", ["shift", "new", "wrist", "loss", "missing", "slip", "ambiguous",
                                   "stale_sample", "stationary"])
def test_pinch_needs_two_consistent_moving_samples(ground, issue):
    _observe_pinch(ground, 2, 0)
    assert not ground.moving_pinch
    _observe_pinch(ground, 2 if issue == "stale_sample" else 3,
                   0 if issue == "stationary" else .015, issue)
    assert not ground.moving_pinch


@pytest.mark.parametrize("issue", ["pinch", "shift", "loss", "blocked", "stale", "obstacle", "hidden",
                                   "joint", "angle", "unconfirmed", "stale_ik", "missing_ik",
                                   "contact", "clear"])
async def test_paired_reach_stops_on_unconfirmed_motion(monkeypatch, ground, issue):
    ground.images = {"front": "rgb", "wrist": "rgb"}
    loaded = issue in {"pinch", "shift", "loss"}
    if loaded:
        _observe_pinch(ground, 2, -.02)
        _observe_pinch(ground, 3, 0)
        assert ground.moving_pinch
    views, actions = [], []

    async def overhead(*args, **kwargs):
        if issue == "obstacle":
            return planning.Survey(.10, 1)
        return planning.Survey(None, 1, "occluded path")

    async def camera(*args, name, **kwargs):
        views.append(name)
        if issue == "blocked":
            return planning.Survey(None, 1, "insufficient visible free space")
        if issue == "stale":
            return planning.Survey(None, 1, "missing or stale alternate depth")
        if name == "front" or issue == "hidden":
            return planning.Survey(None, 1, "alternate view occluded by robot")
        return planning.Survey(.01, 1)

    async def query(name, args):
        assert name == "check_reachability"
        target = args["target_xyz"]
        ik = dict(outcome="completed", reachable=True, step=0 if issue == "stale_ik" else ground.step,
                  start_xyz=ground.positions["a"], solved_xyz=target, near_joint_limit=issue == "joint",
                  orientation_error_rad=.06 if issue == "angle" else .001,
                  first_unconfirmed_xyz=target if issue == "unconfirmed" else None)
        return SimpleNamespace(content=[], structuredContent={} if issue == "missing_ik" else ik)

    async def act(ctx, command, phase):
        actions.append(command)
        ground.positions["a"] = [.032, 0, .08]
        ground.contacts = ["hand"] if issue == "contact" else []
        if loaded:
            _observe_pinch(ground, 4, .032, issue)
        return {"outcome": "completed"}, False

    monkeypatch.setattr(planning, "survey", overhead)
    monkeypatch.setattr(planning, "alternate_view", camera)
    policy = SimpleNamespace(agent_led=True, begin=lambda *_: None, check=lambda *_: None)
    ctx = SimpleNamespace(grounding=ground, adaptive=policy, session=SimpleNamespace(call_tool=query),
                          tool_names=["read_depth", "check_reachability"], actions=0, turns=1,
                          log=lambda _: None)
    args = dict(arm="a", offset=[.032, 0, 0], frame=1, max_actions=1,
                fallback_camera="front", second_camera="wrist")
    if issue in {"clear", "pinch"}:
        assert await adaptive.position(ctx, args, act, None) == ("reached", False)
    else:
        with pytest.raises(adaptive.Interrupted):
            await adaptive.position(ctx, args, act, None)
    assert len(actions) == int(loaded or issue in {"clear", "contact"})
    assert views == ([] if issue == "obstacle" else ["front"] if issue in {"stale", "blocked"}
                     else ["front", "wrist"])


@pytest.mark.parametrize("sign", [-1, 1])
def test_tilted_entry_biases_away_from_the_raised_flank(ground, sign):
    sample = dict(step=1, outcome="completed", center_3d=[-0.07, sign * 0.1, 0.13])
    ground.cache["birdview", "one"] = sample
    target = (0, 0, 0.1)
    stage = planning.side_entry(ground, target, 0.03, 0.08, 0.04)
    angle = planning.entry_yaw(stage, target)
    assert angle == pytest.approx(sign*math.radians(30))
    assert stage[1]*sign < 0 and math.dist(stage, target) == pytest.approx(0.038)
    assert stage[0] + 0.038*math.cos(angle) == pytest.approx(target[0])
    assert stage[1] + 0.038*math.sin(angle) == pytest.approx(target[1])
    ground.cache["birdview", "two"] = {**sample, "center_3d": [-0.07, -sign * 0.1, 0.13]}
    assert planning.side_entry(ground, target, 0.03, 0.08, 0.04) == (-0.055, 0, 0.1)


@pytest.mark.parametrize("case", ["old", "camera", "robot", "low", "far", "front", "gap", "unknown"])
def test_side_entry_ignores_unavailable_or_unrelated_evidence(ground, case):
    data = dict(step=1, outcome="completed", closest_3d=[-0.07, 0.1, 0.12])
    if case == "old":
        data["step"] = 0
    if case == "robot":
        data["center_on_robot"] = True
    if case == "low":
        data["closest_3d"][2] = 0.08
    if case == "far":
        data["closest_3d"][1] = 0.3
    if case == "front":
        data["closest_3d"][0] = 0.08
    ground.cache["agentview" if case == "camera" else "birdview", "wall"] = data
    width = {"gap": 0.07, "unknown": None}.get(case, 0.032)
    assert planning.side_entry(ground, (0, 0, 0.10), 0.03, 0.08, width) == (-0.055, 0, 0.10)


@pytest.mark.parametrize("case", ["open", "loaded", "lateral", "large", "unknown", "last"])
async def test_vertical_drift_never_allows_an_unseen_sideways_correction(ground, case):
    async def hidden(start, end):
        return planning.Survey(None, 1, "unknown" if case == "unknown" else "occluded path")

    x = .035 if case == "large" else .011
    start = [0 if case == "lateral" else x, 0, .05]
    move, report = await planning.steer(ground, "a", [x, 0, .11], 1 if case == "last" else 2,
                                        hidden, [start], carrying=case == "loaded")
    if case in ("open", "last"):
        assert move == pytest.approx([0, 0, .03])
        assert report["selected"] == "vertical"
    else:
        assert move is None


@pytest.mark.parametrize("condition", ["clear", "left", "right", "climb", "unknown", "blocked"])
async def test_choose_detour_or_abstain(ground, condition):
    async def check(p, q):
        if condition == "unknown":
            return planning.Survey(None, 0, "unmeasured")
        free = condition == "clear" or condition == "left" and q[1] > 0 or condition == "right" and q[1] < 0
        return planning.Survey(0 if free else 0.10, 1)

    budget = 2 if condition == "blocked" else 6
    move, reason = await planning.steer(ground, "a", [0.08, 0, 0.08], budget, check, [], carrying=False)
    if condition in {"blocked", "unknown"}:
        assert not move and reason["rejected"]
    else:
        assert max(map(abs, move)) <= 0.04
        assert reason["selected"] == ("direct" if condition == "clear" else condition)
        if condition != "clear":
            assert reason["rejected"]["direct"] == "obstruction"


def test_two_interpolated_paths_must_stay_separate(ground):
    ground.positions["b"] = [0.18, 0, 0.08]
    ground.heights["b"] = ground.heights["a"]
    ground.limits["b"] = ground.limits["a"]
    assert planning.conflict(ground, {"a": {"delta_pos": [0.04, 0, 0]},
                                      "b": {"delta_pos": [-0.04, 0, 0]}}) == "arm separation"
    assert planning.conflict(ground, {"a": {"delta_pos": [1, 0, 0]}}) == "translation bound"
    ground.positions["a"][2] = 0.01
    assert planning.conflict(ground, {"a": {"delta_pos": [0, 0, -0.02]}}) == "below floor"


@pytest.mark.parametrize("axes", [True, False])
def test_project_calibrated_depth_tiles(axes):
    pose = {"pos": [0, 0, 1], "fovy_deg": 45}
    pose.update({"image_right_world": [1, 0, 0], "image_up_world": [0, 1, 0]}
                if axes else {"quat_wxyz": [1, 0, 0, 0]})
    boxes = planning.windows((512, 512), pose, [0, 0], [0, 0.15], 0.015, 0)
    assert len(boxes) == 4
    assert all(max(p["x1"]-p["x0"], p["y1"]-p["y0"]) < 32 for p in boxes)
    assert not planning.windows((512, 512), pose, [0, 0], [0, 1], 0.012, 0)


def test_height_increases_only_for_measured_blockage(ground):
    def plan(peak):
        return planning.height(ground, [0, 0, 0.04], [0.1, 0, 0.04], 0.10, peak, 0.02, 12, 0.04)
    assert plan(0.04)[0] == 0.1
    assert plan(0.12)[0] == pytest.approx(0.148)
    assert plan(2)[0] is None
    assert plan(None)[0] is None


async def test_detour_uses_new_position_before_each_action(ground):
    poses = []

    async def scan(p, q):
        # A narrow obstacle blocks only the straight segment.
        poses.append(tuple(p))
        return planning.Survey(0.09 if q[0] >= 0.035 and abs(p[1])+abs(q[1]) < 0.015 else 0, 1)

    target = [0.08, 0.0, 0.08]
    history = []
    for left in reversed(range(1, 7)):
        current = ground.positions["a"]
        delta, report = await planning.steer(ground, "a", target, left, scan, history, carrying=False)
        assert delta, report
        history.append(tuple(current))
        ground.positions["a"] = [x+d for x, d in zip(current, delta, strict=True)]
        if math.dist(ground.positions["a"], target) < 0.001:
            break
    assert len(set(poses)) >= 3 and abs(ground.positions["a"][0]-target[0]) < 1e-8


@pytest.mark.parametrize("value", [[0, 1, 0, 0], [1, 1, 0, 0], [True, 0, 0, 0], [1, 0]])
def test_bounds_and_orientation_lock(ground, value):
    ground.limits["a"]["max_delta_rot_rad"] = 0.3
    assert planning.conflict(ground, {"a": {"delta_quat": value}}) == "rotation bound"
    ground.limits["a"]["orientation_lock"] = True
    assert planning.conflict(ground, {"a": {"delta_quat": [1, 0, 0, 0]}}) == "rotation bound"
    assert planning.conflict(ground, {"a": {"gripper": 1.1}}) == "gripper bound"


def test_swing_clearance_accounts_for_an_off_center_pinch():
    ring = {"center_xy": [0.01, 0.2], "radius_m": 0.05, "top_z": 0.85}
    hint = {"concave_rim": True, "height_span_m": 0.05, "contact_xyz": [0.01, 0.23, 0.82]}
    assert planning.rim_reach(ring, hint) == pytest.approx(math.hypot(0.08, 0.03))
    for change in ({"contact_xyz": [0.01, 0.3, 0.82]}, {"contact_xyz": [0.01, 0.2, 0.72]},
                   {"height_span_m": 0}, {"concave_rim": False}):
        assert planning.rim_reach(ring, {**hint, **change}) is None
    for change in ({"center_xy": [0]}, {"radius_m": float("nan")}, {"top_z": None}):
        assert planning.rim_reach({**ring, **change}, hint) is None
