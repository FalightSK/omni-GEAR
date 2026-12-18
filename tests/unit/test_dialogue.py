from types import SimpleNamespace

import pytest

from driver.adaptive import Interrupted, State
from driver.coordinated import Region
from driver.dialogue import expand, menus, one_attempt, redirect
from driver.monitor import Load
from driver.program import Program

pytestmark = pytest.mark.unit


@pytest.fixture
def ctx():
    limits = {"x": {}, "y": {}}
    state = State(1e12, frame=2)
    index = {k: Region(cam, (3, 3, 30, 30), 11)
             for k, cam in zip("ABCD", ["birdview", "birdview", "x_eye_in_hand", "y_eye_in_hand"],
                               strict=True)}
    state.menu = menus(tuple(limits), index)
    return SimpleNamespace(adaptive=state, paired_regions=index,
                           grounding=SimpleNamespace(limits=limits, generation=1))


def test_image_menu_preserves_both_orders_and_both_assignments(ctx):
    assert len(ctx.adaptive.menu) == 6
    for plan in ctx.adaptive.menu:
        expanded = expand(ctx, {"frame": 2, "plan": plan})
        goal = Program.parse(ctx, expanded)
        assert goal.dependency == plan.startswith("first")
        assert goal.simultaneous == plan.startswith("together")
    # Color is an observation for the model, never a dispatcher.
    recolored = {k: Region(region.camera, region.box, i*41)
                 for i, (k, region) in enumerate(ctx.paired_regions.items())}
    assert menus(("x", "y"), recolored) == ctx.adaptive.menu


def test_menu_never_authorizes_hidden_or_partial_steps(ctx):
    name = next(iter(ctx.adaptive.menu))
    with pytest.raises(Interrupted):
        expand(ctx, {"frame": 2, "plan": name, "steps": []})
    with pytest.raises(Interrupted):
        expand(ctx, {"frame": 2, "plan": "wrong"})
    ctx.adaptive.manual = True
    assert expand(ctx, {"steps": []}) == {"steps": []}


def test_same_proposal_needs_new_evidence(ctx):
    one_attempt(ctx, "manipulate", {"frame": 2, "plan": "first"})
    with pytest.raises(Interrupted, match="Unchanged proposal"):
        one_attempt(ctx, "manipulate", {"frame": 3, "plan": "first"})
    one_attempt(ctx, "manipulate", {"frame": 3, "plan": "second"})
    ctx.grounding.generation += 1
    one_attempt(ctx, "manipulate", {"frame": 4, "plan": "first"})


async def test_no_resume_on_missing_hand_or_slip(ctx):
    guard = ctx.adaptive.monitor
    guard.blocked = "destination moved"
    guard.loads = {"x": Load(ctx.paired_regions["C"], ctx.paired_regions["A"], 0.55, 0.04, {})}
    with pytest.raises(Interrupted):
        await redirect(ctx, {"frame": 2, "destinations": {}}, None)
    ctx.grounding.positions = {"x": [0, 0, 0.12]}
    ctx.grounding.grip = {"x": 0.99}
    with pytest.raises(Interrupted, match="Grip"):
        await redirect(ctx, {"frame": 2, "destinations": {"x": "B"}}, None)
    assert guard.blocked == "destination moved"
