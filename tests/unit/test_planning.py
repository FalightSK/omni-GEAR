import math

import pytest

from driver import planning
from driver.grounding import Grounding

pytestmark = pytest.mark.unit


@pytest.fixture
def ground():
    area = Grounding(limits={"a": {"max_delta_pos_m": [0.04]*3}})
    area.snapshot({"step": 1, "proprio": {"arms": {"a": {
        "ee_pos": [0, 0, 0.08], "ee_z_above_floor_m": 0.08, "gripper_ratio": 0,
    }}}}, {})
    return area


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
