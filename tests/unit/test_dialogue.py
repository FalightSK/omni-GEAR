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
    assert len(ctx.adaptive.menu) == 10
    for plan in ctx.adaptive.menu:
        expanded = expand(ctx, {"frame": 2, "plan": plan})
        goal = Program.parse(ctx, expanded)
        assert goal.dependency == plan.startswith("first")
        assert goal.simultaneous == plan.startswith("together")
        assert (len(goal.links) == 1) == plan.startswith("only")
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


def test_only_requested_relations_and_revised_approaches_can_change_the_plan(ctx):
    ctx.grounding.limits.pop("y")
    ctx.adaptive.menu.clear()
    ctx.grasp_plan = "top"
    ctx.requires_between = False
    args = {"frame": 2, "source": "B", "destination": "A"}
    assert expand(ctx, args)["steps"][0]["region"] == "B"
    for extra in ({"between": ["A", "B"]}, {"grasp": "side"}, {"uncertain": True}):
        with pytest.raises(Interrupted):
            expand(ctx, {**args, **extra})
    ctx.requires_between = True
    ctx.adaptive.relations = {"B between A and C": ("B", ["A", "C"])}
    with pytest.raises(Interrupted, match="source relation"):
        expand(ctx, args)
    choice = {**args, "source": "B between A and C"}
    assert expand(ctx, choice)["between"] == ["A", "C"]
    ctx.adaptive.alternatives = {"B": ["side"]}
    with pytest.raises(Interrupted):
        expand(ctx, {**choice, "grasp": "top"})
    assert expand(ctx, {**choice, "grasp": "side"})["grasp"] == "side"
    ctx.adaptive.slope = "C"
    with pytest.raises(Interrupted, match="incline"):
        expand(ctx, {**choice, "grasp": "side", "inclined": True})


@pytest.mark.parametrize("support", ["surface", "container", "incline"])
def test_lateral_survey_is_independent_of_support_prior(ctx, support):
    from driver.program import inspection

    ctx.holding_likely = False
    ctx.grasp_plan = ""
    ctx.actions = 0
    ctx.grounding.limits.pop("y")
    ctx.adaptive.menu.clear()
    setup = inspection(ctx, {"frame": 2, "grasp": "side", "support": support})
    assert setup["grasp"] == "side" and not setup["inclined"] and not ctx.requires_container
    ctx.grasp_plan = "side"
    args = {"frame": 2, "source": "A", "destination": "B"}
    with pytest.raises(Interrupted, match="Confirm"):
        expand(ctx, args)
    updated = expand(ctx, {**args, "support": support})
    assert updated["inclined"] == (support == "incline")
    assert ctx.requires_container == (support == "container")
    assert "support" not in updated


@pytest.mark.parametrize("prior,shape,retreat", [
    ("container", "inclined surface", False), ("incline", "raised ring", True),
    ("surface", "occluded", False), ("container", "occluded", True),
])
async def test_survey_depth_may_change_view_without_identifying_a_source(prior, shape, retreat):
    from driver.dialogue import survey_rims

    events = []
    ctx = SimpleNamespace(visual_regions={k: dict(x0=0, y0=0, x1=w, y1=w)
                                        for k, w in (("A", 7), ("B", 30), ("C", 22))},
                          recovery=SimpleNamespace(depth_left=24), measured_candidates={}, log=events.append)

    async def measure(state, key, centers, thin):
        state.measured_candidates[key] = {"shape": shape if key == "C" else "occluded"}
        state.recovery.depth_left -= 1

    assert await survey_rims(ctx, prior, measure) is retreat
    assert list(ctx.measured_candidates) == ["B", "C"] and len(events) == 1
    assert "source" not in events[0]
    ctx.recovery.depth_left = 20
    ctx.measured_candidates.clear()
    assert await survey_rims(ctx, prior, measure) is (prior == "container")
    assert not ctx.measured_candidates
