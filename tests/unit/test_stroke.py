"""The model binds visible targets. Sensors govern motion and interruption."""
import asyncio
import base64
import io
from types import SimpleNamespace as NS

import numpy as np
import pytest
from PIL import Image, ImageDraw

from driver import contact_view, stroke
from driver.adaptive import Interrupted, State
from driver.coordinated import Region
from driver.model_planned import HYBRID, route
from environments.libero.backend import LiberoBackend
from environments.t701.backend import T701Backend

pytestmark = pytest.mark.unit


@pytest.mark.parametrize("adapter", [LiberoBackend, T701Backend])
def test_busy_scene_does_not_hide_late_finger_contact(monkeypatch, adapter):
    import sys

    mj = NS(mjtObj=NS(mjOBJ_BODY=1), mj_id2name=lambda *_: "fixture")
    monkeypatch.setitem(sys.modules, "mujoco", mj)
    contacts = [NS(geom1=0, geom2=1)]*87 + [NS(geom1=1, geom2=2, pos=[0, 0, 0.1])]*12
    sim = NS(model=NS(geom_bodyid=[0, 1, 2]), data=NS(ncon=len(contacts), contact=contacts))
    backend = NS(_env=NS(sim=sim), _mj=mj, _model=sim.model, _data=sim.data, _touching_map={2: "finger"})
    touches = adapter._touching(backend)
    assert len(touches) == (6 if adapter is LiberoBackend else 8)
    assert all(c["part"] == "finger" for c in touches)


def test_normal_from_oblique_line_and_sign_choice():
    pts = [[0.2, 0.1, 0.15], [0.17, 0.09, 0.15], [0.23, 0.11, 0.15]]
    _, left = stroke.line_motion(pts, "left")
    _, right = stroke.line_motion([pts[0], pts[2], pts[1]], "right")
    assert left[1] < -0.9 and np.allclose(left, -right)
    with pytest.raises(Interrupted, match="along"):
        stroke.line_motion(pts, "up")


@pytest.mark.parametrize("other", [[0, 0, 0.02], [0.5, 0, 0.05], [0.1, 0.2, 0.3]])
def test_inconsistent_line_does_not_authorize_motion(other):
    with pytest.raises(Interrupted):
        stroke.line_motion([[0, 0, 0.05], [0.01, 0, 0.05], other], "right")


def ctx_for_stroke():
    arm = "a"
    ground = NS(limits={arm: {"max_delta_pos_m": [0.03]*3}}, positions={arm: [0, 0, 0.12]},
                heights={arm: {"floor_z_world_m": 0}}, grip={arm: 0}, step=0, generation=1, images={})
    state = State(float("inf"))
    state.generation = 1
    state.frame = 3
    state.contacts = {"A": Region("a_eye_in_hand", (15, 25, 50, 50), 0)}
    return NS(adaptive=state, grounding=ground, direct_control=False, holding_likely=False,
              tool_names={"read_depth"},
              log=lambda _: None, recovery=NS(depth_left=4, remaining=40), measured_candidates={})


def test_aligns_palm_to_line_only_with_valid_wrist_feedback():
    ctx = ctx_for_stroke()
    ground = ctx.grounding
    ground.orientations = {"a": [1, 0, 0, 0]}
    ground.limits["a"]["max_delta_rot_rad"] = 0.2
    motor = stroke.Stroke(ctx, None, "a", np.zeros(3))
    normal = np.array([0.0, -1.0, 0.0])
    assert motor.align(normal) == pytest.approx([np.cos(0.1), 0, 0, -np.sin(0.1)])
    assert motor.align(np.array([-1, 0, 0])) == pytest.approx([1, 0, 0, 0])
    ground.limits["a"]["orientation_lock"] = True
    with pytest.raises(Interrupted):
        motor.align(normal)
    ground.limits["a"]["orientation_lock"] = False
    ground.orientations = {}
    with pytest.raises(Interrupted):
        motor.align(normal)


@pytest.mark.parametrize("peaks,margin,angle", [
    ([0, 0.05], 0.065, 0),
    ([0.05, 0, 0.14], 0.045, 25),
    ([0.05, 0.048, 0, 0.20], 0.030, 25),
])
def test_staging_measures_entry_and_overhang_independently(monkeypatch, peaks, margin, angle):
    ctx = ctx_for_stroke()
    point = np.array([0., 0., 0.055])
    direction = np.array([0., -1., 0.])
    queries = []

    async def survey(ctx, read, start, end, **kw):
        queries.append((start, end, kw))
        return stroke.planning.Survey(peaks[len(queries)-1], 1)

    monkeypatch.setattr(stroke.planning, "survey", survey)
    start, tilt = asyncio.run(stroke.staging(ctx, None, "a", point, direction))
    assert start == pytest.approx(point - margin * direction)
    assert tilt == pytest.approx(np.radians(angle))
    assert len(queries) == len(peaks)
    assert all(q[1][1] == pytest.approx(0.03) and q[2]["reserve"] == 1 for q in queries[:-1])
    assert queries[-1][1][1] == pytest.approx(-0.21)


@pytest.mark.parametrize("peaks", [[None], [0, None], [0.05]*3])
def test_no_push_when_approach_is_blocked_or_unmeasured(monkeypatch, peaks):
    async def survey(*args, **kwargs):
        return stroke.planning.Survey(peaks.pop(0), 1, "occluded")

    monkeypatch.setattr(stroke.planning, "survey", survey)
    motor = stroke.Stroke(ctx_for_stroke(), None, "a", np.array([0., 0., 0.055]))
    with pytest.raises(Interrupted, match="approach|clearance"):
        asyncio.run(motor.push(np.array([1., 0., 0.]), None))
    assert not peaks


@pytest.mark.parametrize("sign", [-1, 1])
def test_wrist_leans_away_from_obstruction_whichever_finger_leads(sign):
    ctx = ctx_for_stroke()
    ctx.grounding.orientations = {"a": [1, 0, 0, 0]}
    ctx.grounding.limits["a"]["max_delta_rot_rad"] = 0.22
    motor = stroke.Stroke(ctx, None, "a", np.zeros(3), lean=np.radians(25))
    normal = np.array([float(sign), 0., 0.])
    delta = motor.align(normal)
    assert delta[0] == pytest.approx(np.cos(0.11))
    assert stroke.quat_to_rotmat(delta)[:, 2] @ normal < 0


def test_transient_touch_counts_for_slide_only_and_palm_stops_motion():
    ctx = ctx_for_stroke()
    parts = ["left_finger"]

    async def act(ctx, args, phase):
        return {"proprio": {"touching": [], "contact_parts_during_action": parts}}, False

    motor = stroke.Stroke(ctx, act, "a", np.zeros(3))
    assert asyncio.run(motor.step([0]*3, "operating", allow=True, sliding=True)) == (False, True)
    assert asyncio.run(motor.step([0]*3, "operating", allow=True)) == (False, False)
    with pytest.raises(Interrupted):
        asyncio.run(motor.step([0]*3, "reaching"))
    parts.append("hand")
    with pytest.raises(Interrupted):
        asyncio.run(motor.step([0]*3, "operating", allow=True, sliding=True))


def test_image_bound_offer_and_hybrid_selection():
    ctx = ctx_for_stroke()
    view = Image.new("RGB", (256, 256), "gray")
    ImageDraw.Draw(view).line((65, 140, 125, 182), fill="white", width=7)
    buf = io.BytesIO()
    view.save(buf, "PNG")
    ctx.grounding.images = {"agentview": base64.b64encode(buf.getvalue()).decode()}
    assert not contact_view.offer(ctx, "Move the red thing close to the other.", {}, [])
    hits = []

    async def depth(ctx, camera, region):
        hits.append(region)
        u = (region["x0"] + region["x1"]) / 2
        v = (region["y0"] + region["y1"]) / 2
        return {"outcome": "completed", "step": 0, "center_3d": [u/1000, 0, 0.10],
                "points": [{"xyz": [(u+x)/1000, y/1000, 0.10], "u": round(u+x), "v": round(v+y)}
                           for x in (-8, -4, 4, 8) for y in (-2, 2)]}

    ctx.recovery.depth_left = 24
    for _ in range(2):
        asyncio.run(contact_view.survey(ctx, "Slide the lever to the right", depth))
    assert len(hits) == 3
    prompt, tools = contact_view.offer(ctx, "Slide the lever to the right", {}, [])
    assert tools[0]["function"]["name"] == "push_line"
    assert "Current frame 3." in prompt[1]["content"][-1]["text"]
    assert any(np.linalg.norm(np.subtract(e.center, [95, 161])) < 3
               for e in ctx.adaptive.contacts.values())
    assert route(HYBRID, ctx, [])[1] == "selection"
    ctx.grounding.generation += 1
    ctx.adaptive.refresh(ctx.grounding)
    assert not ctx.adaptive.contacts and ctx.adaptive.surveyed_edges is None


def test_partly_hidden_bar_rejects_background_and_gaps_in_world_space():
    edge = contact_view.Edge("front", (100, 100), (20, 0))

    def samples(distances, z):
        return {"center_3d": [0, 0, z], "points": [
            {"u": 100+x, "v": 100+y, "xyz": [x/1000, y/1000, z]}
            for x in distances for y in (-2, 2)
        ]}

    middle = samples([-15, -5, 5, 15], 0.2)
    side = samples([-45, -35, -25], 0.201)
    background = samples([18, 26, 34, 42], 0.05)
    bar = contact_view.fit_edge(edge, [middle, side, background], 1)
    assert bar and bar.center[0] < 100 and bar.anchors[0][2] == pytest.approx(0.2)
    assert not contact_view.fit_edge(edge, [middle, background], 1)
    assert not contact_view.fit_edge(edge, [middle, samples([60, 70, 80], 0.2)], 1)


@pytest.mark.parametrize("polarity", (-1, 1))
@pytest.mark.parametrize("horizontal", (False, True))
def test_parallel_ridge_must_have_two_flanks_and_visible_ends(polarity, horizontal):
    image = np.full((256, 256), 125.0)
    image[61:190, 122:126] = 220
    edge = (contact_view.Edge("front", (130, 124), (35, 0)) if horizontal
            else contact_view.Edge("front", (124, 130), (0, 35)))
    assert contact_view.parallel_bar(image.T if horizontal else image, edge) is None
    image[103:154, 135:142] = 125 + polarity*105
    found = contact_view.parallel_bar(image.T if horizontal else image, edge)
    assert found and np.linalg.norm(np.subtract(found.center, (130, 138) if horizontal else (138, 130))) < 3
    image[:, 135:142] = 125 + polarity*105
    assert contact_view.parallel_bar(image.T if horizontal else image, edge) is None


async def read(ctx, camera, patch):
    point = [0.003, 0.002, 0.05]
    return {"outcome": "completed", "step": 0, "points": [{"xyz": point}]*9, "center_3d": point}


def test_compression_dwell_and_release_using_only_contact_feedback():
    ctx = ctx_for_stroke()
    record = []

    async def act(ctx, args, phase):
        g = ctx.grounding
        delta = args["arms"]["a"]["delta_pos"]
        assert max(map(abs, delta)) <= 0.03
        g.positions["a"] = pos = np.add(g.positions["a"], delta).tolist()
        g.grip["a"] = 0.99
        touches = [{"part": "finger"}] if pos[2] < 0.067 else []
        record.append((phase, pos[2], bool(touches)))
        return {"proprio": {"touching": touches}}, False

    _, done = asyncio.run(stroke.execute(ctx, "press", {"frame": 3, "order": ["A"]}, act, read))
    assert not done and not ctx.direct_control and record[0][0] == "reaching"
    assert sum(h < 0.061 and touch for _, h, touch in record) >= 4
    assert record[-1][1] > 0.102 and not record[-1][2]


@pytest.mark.parametrize("reason", ["stale", "robot", "height", "load", "wrong letter"])
def test_unverified_contacts_never_move(reason):
    ctx = ctx_for_stroke()
    if reason == "load":
        ctx.holding_likely = True

    async def bad(ctx, camera, patch):
        r = await read(ctx, camera, patch)
        if reason == "stale":
            r["step"] = 2
        if reason == "robot":
            r["closest_on_robot"] = True
        if reason == "height":
            r["center_3d"][2] = 0.01
        return r

    args = {"frame": 3, "order": ["Z" if reason == "wrong letter" else "A"]}
    with pytest.raises(Interrupted):
        asyncio.run(stroke.execute(ctx, "press", args, None, bad))
    assert not ctx.direct_control


def test_missing_contact_withdraws_without_starting_another_press():
    ctx = ctx_for_stroke()
    heights = []

    async def act(ctx, args, phase):
        hand = ctx.grounding.positions["a"]
        hand[2] += args["arms"]["a"]["delta_pos"][2]
        heights.append(hand[2])
        ctx.grounding.grip["a"] = 1.0
        return {"proprio": {"touching": []}}, False

    with pytest.raises(Interrupted, match="No contact"):
        asyncio.run(stroke.execute(ctx, "press", {"frame": 3, "order": ["A"]}, act, read))
    assert heights[-1] - min(heights) >= 0.04 and not ctx.direct_control
