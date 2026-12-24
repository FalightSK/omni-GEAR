from types import SimpleNamespace

import pytest

from driver.adaptive import Interrupted, State
from driver.coordinated import Region
from driver.dialogue import check_color_constraints, expand, menus, one_attempt, redirect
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
    return SimpleNamespace(adaptive=state, paired_regions=index, measured_candidates={},
                           grounding=SimpleNamespace(limits=limits, generation=1))


def test_image_menu_preserves_both_orders_and_both_assignments(ctx):
    assert len(ctx.adaptive.menu) == 10
    for plan in ctx.adaptive.menu:
        ctx.adaptive.single_rule = ({"source_color": "unrestricted", "placement_color": "unrestricted"}
                                    if plan.startswith("only") else None)
        expanded = expand(ctx, {"frame": 2, "plan": plan})
        goal = Program.parse(ctx, expanded)
        assert goal.dependency == plan.startswith("first")
        assert goal.simultaneous == plan.startswith("together")
        assert (len(goal.links) == 1) == plan.startswith("only")
    # Color is an observation for the model, never a dispatcher.
    recolored = {k: Region(region.camera, region.box, i*41)
                 for i, (k, region) in enumerate(ctx.paired_regions.items())}
    assert menus(("x", "y"), recolored) == ctx.adaptive.menu


def test_only_a_completed_comparison_can_replace_the_history():
    from driver.dialogue import comparison_view

    call = {"id": "a", "function": {"name": "compare"}}
    parts = [{"type": "text", "text": "All current letters."}]
    messages = [
        {"role": "system", "content": "Pick"},
        {"role": "assistant", "tool_calls": [call]},
        {"role": "tool", "tool_call_id": "a", "content": "measurements"},
        {"role": "user", "content": parts},
    ]
    brief = comparison_view(messages)
    assert [m["role"] for m in brief] == ["system", "user"]
    assert len(parts) == 1 and brief[-1]["content"][0] == parts[0]
    assert "measurements" in brief[-1]["content"][-1]["text"]
    assert comparison_view(messages[:-1]) == messages[:-1]
    messages[2]["tool_call_id"] = "b"
    assert comparison_view(messages) == messages
    messages[2]["tool_call_id"] = "a"
    call["function"]["name"] = "manipulate"
    assert comparison_view(messages) == messages


def test_menu_never_authorizes_hidden_or_partial_steps(ctx):
    name = next(iter(ctx.adaptive.menu))
    with pytest.raises(Interrupted):
        expand(ctx, {"frame": 2, "plan": name, "steps": []})
    with pytest.raises(Interrupted):
        expand(ctx, {"frame": 2, "plan": "wrong"})
    ctx.adaptive.manual = True
    assert expand(ctx, {"steps": []}) == {"steps": []}


def test_single_rejected_assignment_expires_with_the_image(ctx):
    from driver.dialogue import decision
    from driver.program import plan_tools

    ctx.holding_likely = False
    ctx.grounding.heights = {}
    ctx.recovery = SimpleNamespace(remaining=40, depth_left=20)
    state = ctx.adaptive
    state.generation = ctx.grounding.generation
    state.paired_retry = (state.generation, ctx.paired_regions.copy())
    blocked = "together C to A, D to B"
    state.blocked_plans.add(blocked)
    all_plans = {k for k in state.menu if not k.startswith("only")}
    tools = plan_tools(ctx.grounding.limits)

    def available():
        _, choices = decision(ctx, "Transfer both items", [{"role": "system", "content": ""}], tools)
        return {c["function"]["name"]: c["function"]["parameters"] for c in choices}

    options = available()["manipulate"]["properties"]["plan"]["enum"]
    assert set(options) == all_plans - {blocked}
    with pytest.raises(Interrupted):
        expand(ctx, {"frame": 2, "plan": blocked})
    state.manual = True
    assert "resume_selection" in available()
    ctx.holding_likely = True
    assert "resume_selection" not in available()
    ctx.holding_likely = False
    a = ctx.paired_regions.pop("A")
    assert "resume_selection" not in available()
    ctx.paired_regions["A"] = a
    ctx.grounding.generation += 1
    assert "resume_selection" not in available()
    state.refresh(ctx.grounding)
    state.manual = False
    assert not state.paired_retry and not state.blocked_plans
    assert set(available()["manipulate"]["properties"]["plan"]["enum"]) == all_plans


def test_relabeling_does_not_erase_a_rejected_physical_proposal(ctx):
    ctx.adaptive.agent_led = True
    region = Region("camera", (0, 1, 2, 3), 50)
    ctx.paired_regions = {"A": region}
    args = {"frame": 1, "steps": [{"arm": "arm", "op": "pick", "region": "A"}]}
    one_attempt(ctx, "manipulate", args)
    assert args["steps"][0]["region"] == "A"
    ctx.paired_regions = {"B": region}
    args["steps"][0]["region"] = "B"
    with pytest.raises(Interrupted, match="Unchanged proposal"):
        one_attempt(ctx, "manipulate", args)
    ctx.paired_regions["B"] = Region("camera", (4, 1, 2, 3), 50)
    one_attempt(ctx, "manipulate", args)


def test_same_proposal_needs_new_evidence(ctx):
    one_attempt(ctx, "manipulate", {"frame": 2, "plan": "first"})
    with pytest.raises(Interrupted, match="Unchanged proposal"):
        one_attempt(ctx, "manipulate", {"frame": 3, "plan": "first"})
    one_attempt(ctx, "manipulate", {"frame": 3, "plan": "second"})
    ctx.grounding.generation += 1
    one_attempt(ctx, "manipulate", {"frame": 4, "plan": "first"})


@pytest.mark.parametrize("gap,height,width,shape,edge", [
    (2, 0.101, 18, "flat", True),
    (0, 0.10, 21, "low", True),
    (3, 0.10, 24, "flat", False),
    (1, 0.11, 20, "low", False),
    (1, 0.10, 17, "low", False),
    (1, 0.10, 20, "occluded", False),
    (1, None, 20, "low", False),
])
def test_landing_detail_checks_contact_resolution_and_height(ctx, gap, height, width, shape, edge):
    from driver.dialogue import decision, landing_edges
    from driver.program import plan_tools

    ctx.grounding.limits.pop("x")
    ctx.grounding.heights = {}
    ctx.recovery = SimpleNamespace(remaining=40, depth_left=18, refresh_used=False)
    ctx.actions = 0
    ctx.holding_likely = False
    ctx.grasp_plan = "top"
    ctx.adaptive.place = "on_surface"
    ctx.adaptive.pick = "top"
    ctx.requires_between = ctx.requires_container = False
    ctx.context_pixels = {}
    ctx.visual_regions = {
        "Q": dict(x0=1, x1=9, y0=3, y1=11),
        "W": dict(x0=9+gap, x1=8+gap+width, y0=2, y1=1+width),
        "Z": dict(x0=45, x1=60, y0=25, y1=40),
    }
    ctx.measured_candidates = {
        "Q": dict(shape="flat", ee_z_above_top_m=0.10),
        "W": dict(shape=shape, ee_z_above_top_m=height),
    }
    assert landing_edges(ctx) == ({"Q": ["W"]} if edge else {})
    messages = [{"role": "system", "content": "Select a landing"}]
    _, offered = decision(ctx, "Move the item", messages, plan_tools(ctx.grounding.limits))
    params = offered[0]["function"]["parameters"]["properties"]
    assert "Q" in params["source"]["enum"]
    assert ("Q" not in params["destination"]["enum"]) == edge
    proposal = {"frame": 2, "source": "Z", "destination": "Q"}
    if edge:
        with pytest.raises(Interrupted, match="Narrow edge"):
            expand(ctx, proposal)
    else:
        assert expand(ctx, proposal)["steps"][-1]["region"] == "Q"
    ctx.adaptive.place = "onto_object"
    assert landing_edges(ctx) == {}
    assert expand(ctx, proposal)["steps"][-1]["region"] == "Q"


@pytest.mark.parametrize("second", ["C", "L", "B", [], None, "A"])
async def test_recovery_checks_both_hands_before_single_depth_read(ctx, second):
    from driver.monitor import Reading

    guard = ctx.adaptive.monitor
    guard.blocked = "destination moved"
    ctx.grounding.positions = dict.fromkeys(("x", "y"), [0, 0, 0.12])
    ctx.grounding.grip = dict.fromkeys(("x", "y"), 0.55)
    for arm in ("x", "y"):
        guard.loads[arm] = Load(ctx.paired_regions["C"], ctx.paired_regions["A"], 0.55, 0.04, {})
    guard.latest["x", "grip"] = Reading("confirmed", 1, {})
    guard.latest["y", "grip"] = Reading("confirmed", 0, {})

    async def unexpected_read(*args):
        pytest.fail("Rejected second placement consumed a depth query")

    proposal = {"frame": 2, "destinations": {"x": "B", "y": second}}
    with pytest.raises(Interrupted, match="Grip" if second == "A" else "distinct overhead"):
        await redirect(ctx, proposal, unexpected_read)
    assert guard.blocked == "destination moved"


def test_held_recovery_advertises_only_feasible_region_roles(ctx):
    from driver.dialogue import decision
    from driver.program import plan_tools

    guard = ctx.adaptive.monitor
    guard.blocked = "destination visibility lost"
    guard.loads = {arm: Load(ctx.paired_regions["C"], ctx.paired_regions["A"], 0.55, 0.04, {})
                   for arm in ("x", "y")}
    ctx.grounding.heights = {}
    ctx.recovery = SimpleNamespace(remaining=20, depth_left=12)
    history = [{"role": "system", "content": "Policy"}]
    tools = plan_tools(ctx.grounding.limits)
    ctx.paired_regions["Q"] = ctx.paired_regions.pop("A")
    brief, choices = decision(ctx, "Move the objects", history, tools)
    assert "['B', 'Q']" in brief[0]["content"]
    update = choices[0]["function"]
    assert update["name"] == "place_held"
    schema = update["parameters"]["properties"]["destinations"]
    for arm in ("x", "y"):
        assert schema["properties"][arm]["enum"] == ["B", "Q"]
    ctx.paired_regions.pop("B")
    brief, choices = decision(ctx, "Move the objects", history, tools)
    assert "place_held" not in brief[0]["content"]
    assert all(t["function"]["name"] != "place_held" for t in choices)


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
        expand(ctx, {**choice, "destination": "C", "grasp": "side", "place": "on_surface"})


@pytest.mark.parametrize("support", ["on_surface", "inside_container", "on_incline"])
def test_lateral_survey_is_independent_of_support_prior(ctx, support):
    from driver.program import inspection

    ctx.holding_likely = False
    ctx.grasp_plan = ""
    ctx.actions = 0
    ctx.grounding.limits.pop("y")
    ctx.adaptive.menu.clear()
    setup = inspection(ctx, {"frame": 2, "pick": "side", "place": support, "between": False})
    assert setup["grasp"] == "side" and not setup["inclined"] and not ctx.requires_container
    ctx.grasp_plan = "side"
    args = {"frame": 2, "source": "A", "destination": "B"}
    with pytest.raises(Interrupted, match="Confirm"):
        expand(ctx, args)
    updated = expand(ctx, {**args, "place": support, "under_source": "countertop"})
    assert updated["inclined"] == (support == "on_incline")
    assert ctx.requires_container == (support == "inside_container")
    assert "place" not in updated and updated["support_cue"] == "countertop"


def test_focused_attempts_preserve_semantics_but_rewording_cannot_override_depth(ctx):
    ctx.adaptive.slope = "H"
    args = dict(frame=2, source="G", destination="H", place="on_surface", cue="upright")
    one_attempt(ctx, "manipulate", args)
    with pytest.raises(Interrupted, match="Unchanged"):
        one_attempt(ctx, "manipulate", {**args, "cue": "tall", "under_source": "counter"})
    one_attempt(ctx, "manipulate", {**args, "place": "on_incline"})
    ctx.adaptive.small_receiver = "J"
    ctx.adaptive.alternatives["H"] = ["side"]
    ctx.adaptive.relations["G"] = ("H", ["A", "B"])
    ctx.adaptive.refresh(ctx.grounding)
    assert ctx.adaptive.slope is None and ctx.adaptive.small_receiver is None
    assert not ctx.adaptive.menu and not ctx.adaptive.relations and not ctx.adaptive.alternatives


@pytest.mark.parametrize("pick,detail", [("top_rim", False), ("top", False), ("top_label", True)])
def test_pick_strategy_cannot_change_destination_type(ctx, pick, detail):
    from driver.program import inspection

    ctx.holding_likely = ctx.actions = ctx.grasp_plan = False
    fields = {"frame": 2, "pick": pick, "place": "inside_container", "between": False}
    for bad in ({"pick": "unknown"}, {"place": None}, {"between": 1}, {"support": "surface"}):
        with pytest.raises(Interrupted):
            inspection(ctx, {**fields, **bad})
    setup = inspection(ctx, fields)
    assert setup == {"grasp": "top", "inclined": False, "inspect_thin": detail}
    assert ctx.requires_container and ctx.adaptive.pick == pick


def test_compact_receiver_requires_distinct_intent_and_allows_stacking(ctx):
    from driver.dialogue import compact_receiver

    ctx.grounding.limits.pop("y")
    ctx.adaptive.menu.clear()
    ctx.requires_between = ctx.requires_container = False
    ctx.grasp_plan = "top"
    ctx.adaptive.place = "on_surface"
    ctx.measured_candidates = {k: {"shape": "low", "height_m": 0.018, "window_px": 9} for k in "FI"}
    ctx.measured_candidates["T"] = dict(ctx.measured_candidates["I"], window_px=27)
    ctx.visual_regions = dict.fromkeys(ctx.measured_candidates, {})
    assert compact_receiver(ctx, "F", "I")
    assert not compact_receiver(ctx, "F", "T")
    assert not compact_receiver(ctx, "F", "A")
    ctx.adaptive.small_receiver = "I"
    args = {"frame": 2, "source": "F", "destination": "I"}
    with pytest.raises(Interrupted, match="movable"):
        expand(ctx, {**args, "place": "on_surface"})
    assert expand(ctx, {**args, "place": "onto_object"})["steps"][1]["region"] == "I"
    assert not compact_receiver(ctx, "F", "I")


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


def test_focused_tools_never_assign_roles_from_the_instruction(ctx):
    from driver.dialogue import decision
    from driver.program import plan_tools

    ctx.grounding.limits.pop("y")
    ctx.grounding.heights = {}
    ctx.recovery = SimpleNamespace(remaining=40, depth_left=24, refresh_used=False)
    ctx.actions = 0
    ctx.grasp_plan = None
    ctx.holding_likely = ctx.requires_container = ctx.requires_between = False
    ctx.visual_regions = {"A": {}, "B": {}, "C": {}}
    ctx.measured_candidates = {"A": {"shape": "raised ring"}, "B": {"shape": "low"}}
    ctx.context_pixels = {}
    tools = plan_tools(tuple(ctx.grounding.limits)) + [{"function": {"name": "finish", "parameters": {}}}]
    history = [{"role": "system", "content": "replaced"}]

    def offered(task):
        messages, choices = decision(ctx, task, history, tools)
        assert task in messages[0]["content"]
        return {x["function"]["name"]: x["function"]["parameters"] for x in choices}

    first = offered("Put the part on a shelf")
    assert first == offered("Place the vessel inside a bag")
    assert set(first["inspect_scene"]["required"]) == {"frame", "pick", "place", "between"}
    ctx.grasp_plan = "side"
    fields = offered("Lift an item")["manipulate"]
    assert "place" in fields["required"] and "under_source" in fields["properties"]
    assert "support" not in fields["properties"] and "support_cue" not in fields["properties"]
    assert "take_control" in first and "finish" in first
    ctx.adaptive.manual = True
    manual = offered("Direct motion")
    assert "manipulate" in manual and "steps" in manual["manipulate"]["required"]
    assert "inspect_scene" not in manual and "resume_selection" not in manual
    ctx.grasp_plan = None
    assert decision(ctx, "Direct motion", history, tools) == (history, tools)


@pytest.mark.parametrize("change", ["cancel", "motion", "letters", "load", "block", "empty",
                                    "alternatives", "small_receiver", "slope"])
def test_resume_requires_unchanged_survey_and_no_new_constraints(ctx, change):
    state = ctx.adaptive
    ctx.visual_regions = {"A": {"x0": 3}}
    ctx.measured_candidates = {"A": dict(shape="low")}
    ctx.holding_likely = False
    state.manual = True
    state.generation = ctx.grounding.generation
    state.survey = (state.generation, ctx.visual_regions.copy())
    assert state.can_resume(ctx)
    state.refresh(ctx.grounding)
    assert state.can_resume(ctx)
    if change == "cancel":
        state.cancel()
        state.refresh(ctx.grounding)
    elif change == "motion":
        ctx.grounding.generation += 1
        state.refresh(ctx.grounding)
    elif change == "letters":
        ctx.visual_regions["A"] = {"x0": 13}
    elif change == "load":
        ctx.holding_likely = True
    elif change == "block":
        state.monitor.blocked = "slip"
    elif change == "empty":
        ctx.measured_candidates.clear()
    else:
        setattr(state, change, {"A": ["top"]} if change == "alternatives" else "A")
        assert not state.can_resume(ctx)
        state.refresh(ctx.grounding)
    assert not state.can_resume(ctx)


def test_rim_fragments_require_containment_and_agreeing_heights(ctx):
    from driver.dialogue import comparisons, rim_fragments

    ctx.requires_between = False
    ctx.adaptive.pick = "top_rim"
    ctx.visual_regions = {
        "A": dict(x0=10, y0=10, x1=30, y1=30),
        "B": dict(x0=13, y0=17, x1=19, y1=23),
        "C": dict(x0=29, y0=20, x1=35, y1=26),
        "D": dict(x0=14, y0=13, x1=21, y1=20),
        "E": dict(x0=40, y0=10, x1=48, y1=18),
    }
    ctx.measured_candidates = {
        "A": {"shape": "raised ring", "height_m": 0.051},
        "B": {"shape": "low", "height_m": 0.050},
        "C": {"shape": "low", "height_m": 0.051},
        "D": {"shape": "low", "height_m": 0.035},
        "E": {"shape": "occluded"},
    }
    fragments = rim_fragments(ctx)
    assert fragments == {"B": "A"}
    assert comparisons(ctx, fragments) == ["A", "C", "D"]
    ctx.grounding.limits.pop("y")
    ctx.adaptive.menu.clear()
    ctx.grasp_plan = "top"
    choice = {"frame": 2, "source": "A", "alternative": "C", "destination": "D"}
    with pytest.raises(Interrupted, match="inside a measured rim"):
        expand(ctx, {**choice, "source": "B"})
    for alt in ("B", "E"):
        with pytest.raises(Interrupted, match="visible comparison"):
            expand(ctx, {**choice, "alternative": alt})
    assert expand(ctx, choice)["steps"][0]["region"] == "A"
    ctx.measured_candidates["D"] = ctx.measured_candidates["A"]
    ctx.visual_regions["D"] = ctx.visual_regions["A"]
    assert not rim_fragments(ctx)
    ctx.adaptive.pick = "top"
    assert not rim_fragments(ctx)


def test_spatial_decision_offers_only_relevant_fields_and_compatible_landings(ctx):
    from driver.dialogue import decision
    from driver.program import plan_tools

    ctx.grounding.limits.pop("y")
    ctx.grounding.heights = {}
    ctx.recovery = SimpleNamespace(remaining=40, depth_left=24, refresh_used=False)
    ctx.actions = 0
    ctx.grasp_plan = "top"
    ctx.adaptive.place = "on_surface"
    ctx.adaptive.pick = "top_rim"
    ctx.holding_likely = ctx.requires_container = False
    ctx.requires_between = True
    ctx.visual_regions = {k: dict(x0=10*i, x1=10*i+6, y0=2, y1=8) for i, k in enumerate("ABCDE")}
    ctx.measured_candidates = {
        "A": dict(shape="raised ring", height_m=0.044, window_px=17),
        "B": dict(shape="raised ring", height_m=0.055, window_px=21),
        "C": dict(shape="low", height_m=0.020, window_px=23),
        "D": dict(shape="inclined surface"),
    }
    ctx.context_pixels = {"A": {}}
    messages = [{"role": "system", "content": "replaced"}]
    tools = plan_tools(tuple(ctx.grounding.limits))

    def request():
        history, offered = decision(ctx, "Move the middle item", messages, tools)
        choices = {t["function"]["name"]: t["function"]["parameters"] for t in offered}
        assert "take_control" in choices and "compare" in choices
        return history[0]["content"], choices

    prompt, menu = request()
    fields = menu["manipulate"]["properties"]
    assert set(fields) == set(menu["manipulate"]["required"]) == {"frame", "source", "destination"}
    assert "under_source" not in prompt and "44, 17" in prompt
    assert "B between A and C" in fields["source"]["enum"]
    assert fields["destination"]["enum"] == ["C", "E"]
    proposal = dict(frame=2, source="B between A and C", destination="C")
    assert expand(ctx, proposal)["steps"][-1]["region"] == "C"
    ctx.adaptive.rejected_rims.add("B")
    assert proposal["source"] not in request()[1]["manipulate"]["properties"]["source"]["enum"]
    assert "B" in request()[1]["compare"]["properties"]["source"]["enum"]
    ctx.adaptive.generation = ctx.grounding.generation
    ctx.adaptive.refresh(ctx.grounding)
    assert ctx.adaptive.rejected_rims == {"B"}
    ctx.grounding.generation += 1
    ctx.adaptive.refresh(ctx.grounding)
    assert proposal["source"] in request()[1]["manipulate"]["properties"]["source"]["enum"]
    for dest in ("A", "D"):
        with pytest.raises(Interrupted, match="level landing"):
            expand(ctx, {**proposal, "destination": dest})
    with pytest.raises(Interrupted, match="active decision fields"):
        expand(ctx, {**proposal, "contrast": "irrelevant"})
    ctx.adaptive.place = "inside_container"
    assert "A" in request()[1]["manipulate"]["properties"]["destination"]["enum"]
    ctx.adaptive.place = "on_surface"
    for k in ("C", "E"):
        ctx.measured_candidates[k] = {"shape": "occluded"}
    assert "manipulate" not in request()[1]


@pytest.mark.parametrize("a,b,relation", [
    (254, 3, "same"), (0, 10, "same"), (20, 31, "uncertain"), (255, 22, "uncertain"),
    (230, 254, "different"), (125, 253, "different"),
])
def test_observed_color_is_circular_and_has_an_uncertainty_band(a, b, relation):
    from driver.dialogue import shade_relation

    x, y = (Region("any", (0, 0, 20, 20), h) for h in (a, b))
    assert shade_relation(x, y) == shade_relation(y, x) == relation


def test_model_declares_the_relation_and_keeps_its_choice(ctx):
    from dataclasses import replace

    from driver.dialogue import color_evidence

    # Rotate the colors and exchange the wrists. The geometry and allowed plans do not change.
    original = ctx.adaptive.menu.copy()
    for offset in (0, 66, 230):
        for flip in (False, True):
            hues = [20, 132, *([130, 18] if flip else [18, 130])]
            for key, hue in zip("ABCD", hues, strict=True):
                ctx.paired_regions[key] = replace(ctx.paired_regions[key], hue=(hue + offset) % 256)
            assert menus(("x", "y"), ctx.paired_regions) == original
            for key in "CD":
                same = (key == "C") != flip
                assert f"{key}: {'same' if same else 'different'} A" in color_evidence(ctx.paired_regions)
                dest = "A" if same else "B"
                plan = f"only {key} to {dest}"
                args = {"frame": 2, "plan": plan, "placement_color": "same",
                        "source_color": "same as A" if same else "different from A"}
                ctx.adaptive.single_rule = {"source_color": args["source_color"], "placement_color": "same"}
                choice = {"frame": 2, "plan": plan}
                assert expand(ctx, choice)["steps"] == original[plan]
                ctx.adaptive.single_rule["placement_color"] = "different"
                with pytest.raises(Interrupted, match="Color check"):
                    expand(ctx, choice)
                ctx.adaptive.single_rule = {"source_color": "different from A" if same else "same as A",
                                            "placement_color": "same"}
                with pytest.raises(Interrupted, match="Color check"):
                    expand(ctx, choice)


@pytest.mark.parametrize("rule", [None, {}, [], "same as C", "different from absent", "same as Z", 0])
def test_one_object_requires_a_current_overhead_reference_or_explicit_opt_out(ctx, rule):
    with pytest.raises(Interrupted, match="source_color"):
        check_color_constraints(ctx.paired_regions, ctx.adaptive.menu["only C to B"],
                                {"source_color": rule, "placement_color": "same"})
    with pytest.raises(Interrupted, match="placement_color"):
        check_color_constraints(ctx.paired_regions, ctx.adaptive.menu["only C to B"],
                                {"source_color": "unrestricted"})


def test_uncertain_evidence_cannot_confirm_either_relation(ctx):
    ctx.paired_regions["A"] = Region("birdview", (4, 4, 30, 30), 25)
    for rule in ("same as A", "different from A"):
        with pytest.raises(Interrupted, match="uncertain"):
            check_color_constraints(ctx.paired_regions, ctx.adaptive.menu["only C to B"],
                                    {"source_color": rule, "placement_color": "unrestricted"})
    with pytest.raises(Interrupted, match="one object"):
        check_color_constraints(ctx.paired_regions, ctx.adaptive.menu["together C to A, D to B"],
                                {"source_color": "same as A", "placement_color": "same"})


def test_select_one_locks_the_model_rule_until_the_decision_ends(ctx):
    from driver.dialogue import decision, select_one
    from driver.program import plan_tools

    state = ctx.adaptive
    ctx.holding_likely = False
    ctx.grounding.heights = {}
    ctx.recovery = SimpleNamespace(remaining=40, depth_left=24)
    ctx.paired_regions["B"] = Region("birdview", (5, 4, 35, 30), 70)
    ctx.paired_regions["D"] = Region("y_eye_in_hand", (4, 4, 30, 30), 71)
    tools = plan_tools(ctx.grounding.limits)

    def offered():
        _, choices = decision(ctx, "Move one item", [{"role": "system", "content": ""}], tools)
        return {t["function"]["name"]: t["function"]["parameters"] for t in choices}

    assert "select_one" in offered()
    with pytest.raises(Interrupted):
        expand(ctx, {"frame": 2, "plan": "only C to A"})
    args = {"frame": 2, "reference": "A", "instruction": "protect matching color",
            "placement_color": "same"}
    for bad in ({"reference": "C"}, {"reference": "none"}, {"instruction": "move"}, {"plan": "only D to B"}):
        with pytest.raises(Interrupted):
            select_one(ctx, {**args, **bad})
    select_one(ctx, args)
    for _ in range(2):
        choices = offered()
        assert choices.keys() <= {"manipulate", "finish"}
        assert choices["manipulate"]["properties"]["plan"]["enum"] == ["only D to B"]
        with pytest.raises(Interrupted):
            select_one(ctx, {**args, "instruction": "move matching color"})
        with pytest.raises(Interrupted):
            expand(ctx, {"frame": 2, "steps": [{"op": "pick", "arm": "x", "region": "C"}]})
        with pytest.raises(Interrupted):
            expand(ctx, {"frame": 2, "plan": "only C to A"})
    assert expand(ctx, {"frame": 2, "plan": "only D to B"})["steps"][0]["arm"] == "y"
    state.refresh(ctx.grounding)
    assert state.single_rule is None and not state.menu
    assert "select_one" in offered()


@pytest.mark.parametrize("color", ["red", "blue", "lime"])
@pytest.mark.parametrize("kind,w,h,expected", [
    ("ellipse", 38, 40, "round"), ("ellipse", 64, 36, "oval"),
    ("rectangle", 39, 40, "square"), ("rectangle", 60, 32, "rectangular"),
    ("ellipse", 9, 9, "uncertain"), ("triangle", 43, 42, "uncertain"),
])
def test_silhouettes_describe_geometry_without_assigning_roles(color, kind, w, h, expected):
    from PIL import Image, ImageDraw

    from driver.dialogue import patch_outline

    image = Image.new("RGB", (96, 72), "gray")
    draw = ImageDraw.Draw(image)
    if kind == "triangle":
        draw.polygon([(12, 10), (12+w, 10), (12+w, 10+h)], fill=color)
    else:
        getattr(draw, kind)((12, 10, 12+w-1, 10+h-1), fill=color)
    hue = Image.new("RGB", (1, 1), color).convert("HSV").getpixel((0, 0))[0]
    region = Region("any", (9, 7, w+6, h+6), hue)
    assert patch_outline(image, region) == expected
    assert patch_outline(Image.new("RGB", image.size, "gray"), region) == "uncertain"
