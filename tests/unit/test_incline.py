"""Sensor-only fit and guarded transport on varied inclined supports."""

import math
from types import SimpleNamespace

import pytest

from driver import incline

pytestmark = pytest.mark.unit


def surface(angle=0, grade=0.5):
    points = []
    for a in (-0.1, -0.04, 0.04, 0.1):
        for b in (-0.08, -0.03, 0.03, 0.08):
            x = a*math.cos(angle) - b*math.sin(angle)
            y = a*math.sin(angle) + b*math.cos(angle)
            points.append({"xyz": [x, y, 1-grade*b if b < 0.08 else 0.72]})
    return dict(camera="birdview", step=10, center_3d=[0, 0, 1], center_on_robot=False,
                closest_on_robot=False, outcome="completed", points=points)


@pytest.mark.parametrize("yaw", [0, math.pi/2, math.pi, -0.4])
def test_laydown_follows_contour_and_ignores_lower_shelf(yaw):
    result = incline.plan(surface(yaw), 10, 0.16, 0.03, yaw)
    assert result.slope_deg == pytest.approx(math.degrees(math.atan(0.5)))
    assert result.along == pytest.approx((math.cos(yaw), math.sin(yaw)))
    assert result.target[2] == pytest.approx(1.06)
    assert 0 < result.unload_m <= 0.02


@pytest.mark.parametrize("problem", ["missing", "stale", "robot", "flat", "steep", "width", "short", "skew"])
def test_uncertain_laydown_does_not_authorize_motion(problem):
    reading = surface(grade={"flat": 0, "steep": 1.35}.get(problem, 0.5))
    if problem == "missing":
        reading["points"] = []
    reading["center_on_robot"] = problem == "robot"
    assert incline.plan(reading, 9 if problem == "stale" else 10, 0.24 if problem == "short" else 0.16,
                        0.07 if problem == "width" else 0.03, 1.2 if problem == "skew" else 0) is None


@pytest.mark.parametrize("sign", [-1, 1])
def test_oblique_entry_preserves_lateral_clearance_and_must_still_fit_support(sign):
    stage = (-0.033, sign*0.019, 0.1)
    pinch = (0, 0, 0.1)
    new, release = incline.plan_entry(surface(), 10, 0.16, 0.03, stage, pinch)
    assert release and -0.055 <= new[0] < stage[0] and new[1:] == stage[1:]
    assert abs(math.atan2(new[1], -new[0])) < incline.MAX_ENTRY_SKEW
    for bad in (surface(grade=0), surface(angle=math.pi/2)):
        assert incline.plan_entry(bad, 10, 0.16, 0.03, stage, pinch) == (stage, None)


@pytest.mark.parametrize("problem", [None, "slip", "blocked", "budget", "rotation", "native"])
async def test_guarded_carry_tracks_feedback_and_never_opens(problem):
    plan = incline.plan(surface(), 10, 0.16, 0.03, 0)
    ctx = SimpleNamespace(
        grounding=SimpleNamespace(limits={"arm": {"max_delta_rot_rad": 0.35, "max_delta_pos_m": [0.05]*3}}),
        current_ee_pos=[-0.25, 0, 1.16], current_quat=[1, 0, 0, 0], holding_likely=True,
        effect=SimpleNamespace(carry_supported=True), precondition_warning=None,
        recovery=SimpleNamespace(remaining=1 if problem == "budget" else 14),
    )
    calls = []

    async def act(ctx, args, phase):
        calls.append(phase)
        cmd = args["arms"]["arm"]
        assert cmd["gripper"] == 1 and max(map(abs, cmd["delta_pos"])) <= 0.05
        if phase == "lower":
            assert max(map(abs, cmd["delta_pos"][:2])) <= 0.012
        if len(calls) in (3, 4, 5):
            assert abs(cmd["delta_pos"][0]) <= 0.012
        ctx.current_ee_pos = [x+d for x, d in zip(ctx.current_ee_pos, cmd["delta_pos"], strict=True)]
        if problem != "rotation":
            ctx.current_quat = [math.sqrt(0.5), 0, math.sqrt(0.5), 0]
        ctx.effect.carry_supported = problem != "slip"
        return {"collision_or_blocked": problem == "blocked"}, problem == "native"

    reason, done = await incline.carry(ctx, plan, 1.16, act)
    assert done == (problem == "native")
    assert (reason is None) == (problem is None)
    if problem in ("slip", "blocked", "native", "budget"):
        assert len(calls) == int(problem != "budget")
    else:
        assert calls[-1] == "lower"
