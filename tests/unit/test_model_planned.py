import asyncio
import base64
import io
import json
from types import SimpleNamespace
from unittest.mock import AsyncMock

import pytest
from PIL import Image

from driver import adaptive, model_planned, planning

pytestmark = pytest.mark.unit


@pytest.mark.parametrize(
    "mode,changes",
    [
        ("returning", {}),
        ("reaching", {"arm": "a", "offset": [0, 0, 0], "max_actions": 1}),
        ("operating", {"step": True}),
        ("operating", {"step": 0}),
        ("operating", {"expected": " "}),
        ("operating", {"arms": {}}),
        ("operating", {"arms": {"a": {"gripper": 2}}}),
        ("operating", {"arms": {"a": {"delta_pos": [0, 0, -0.02]}}}),
        ("operating", {"arms": {"a": {"delta_pos": [0.5, 0, 0]}}}),
        ("operating", {"arms": {"a": {"delta_quat": [1, 0, 0, 0]}}}),
    ],
)
def test_invalid_proposal_is_motionless(mode, changes):
    ground = SimpleNamespace(
        step=1,
        generation=1,
        positions={"a": [0, 0, 0.01]},
        heights={"a": {"floor_z_world_m": 0}},
        limits={"a": {"max_delta_pos_m": [0.05] * 3, "orientation_lock": True}},
    )
    ctx = SimpleNamespace(grounding=ground, actions=0, recovery=SimpleNamespace(remaining=4))
    args = {"step": 1, "expected": "close", "arms": {"a": {"gripper": 1}}} | changes
    act = AsyncMock()
    with pytest.raises(adaptive.Interrupted):
        asyncio.run(model_planned.execute(ctx, model_planned.Mode(mode), args, act, None, float("inf")))
    act.assert_not_called()


def test_measure_wall_options_and_reject_occlusion():
    data = dict(
        center_3d=[0.1, 0, 0.01],
        closest_3d=[0.1, 0.04, 0.05],
        full_min_z=0,
        raised_ring=dict(center_xy=[0.1, 0], radius_m=0.04, top_z=0.05),
    )
    refs = model_planned.measure(data)
    assert refs["wall_minus_y"] == [0.1, -0.0248, 0.02]
    assert refs["wall_plus_y"] == [0.1, 0.0248, 0.02]
    assert "error" in model_planned.measure(dict(data, center_on_robot=True))


def test_operating_step_respects_axis_sign_and_limits():
    ground = SimpleNamespace(
        positions={"a": [0, 0, 0.08]}, grip={"a": 0}, limits={"a": dict(max_delta_pos_m=[0.01, 0.05, 0.05])}
    )
    cmd = dict(toward_xyz=[0.1, -0.004, 0.01], gripper=0)
    assert model_planned.toward(ground, "a", cmd) == dict(delta_pos=[0.01, -0.004, -0.035], gripper=0)
    with pytest.raises(adaptive.Interrupted):
        model_planned.toward(ground, "a", dict(cmd, delta_pos=[0, 0, 0]))


def test_repeated_precision_goal_damps_only_observed_tracking_error():
    pos = [0.01, 0.0, 0.08]
    ground = SimpleNamespace(
        positions={"a": pos}, generation=4, limits={"a": dict(max_delta_pos_m=[0.05] * 3)}
    )
    target = [0, 0, 0.02]
    start = [0, 0, 0.10]
    cmd = dict(toward_xyz=target, gripper=0)
    previous = (4, target, start, [0, 0, -0.035])
    assert model_planned.toward(ground, "a", cmd, previous)["delta_pos"] == [-0.014, 0, -0.035]
    assert model_planned.toward(ground, "a", cmd, previous, paired=True)["delta_pos"] == [-0.018, 0, -0.020]
    plain = model_planned.toward(ground, "a", cmd)
    for other in [(3, *previous[1:]), (4, [0, 0, 0.03], *previous[2:]), (4, target, start, [0.01, 0, -0.02])]:
        assert model_planned.toward(ground, "a", cmd, other) == plain
    explicit = dict(delta_pos=[0, 0, 0.005])
    assert model_planned.toward(ground, "a", explicit, previous) == explicit


def test_two_arm_previews_keep_native_depth_coordinates():
    from driver.llm_agent import _observe_user_content, _prompt_reserve

    buf = io.BytesIO()
    Image.new("RGB", (512, 512)).save(buf, format="PNG")
    images = {f"{arm}_eye_in_hand": base64.b64encode(buf.getvalue()).decode() for arm in ("a", "b")}
    ground = SimpleNamespace(limits={"a": {}, "b": {}}, images=images)
    ctx = SimpleNamespace(grounding=ground, actions=0)
    reserves = []
    for actions, size in [(0, 512), (1, 256)]:
        ctx.actions = actions
        blocks = model_planned.observation(ctx, {}, images, _observe_user_content)
        reserves.append(_prompt_reserve([dict(role="user", content=blocks)], [], "gpt-6-luna"))
        pictures = [b["image_url"]["url"] for b in blocks if b["type"] == "image_url"]
        assert len(pictures) == 2
        for url in pictures:
            with Image.open(io.BytesIO(base64.b64decode(url.split(",")[1]))) as im:
                assert im.size == (size, size)
        assert not model_planned.depth_issue(ground, "a_eye_in_hand", dict(x0=441, y0=390, x1=450, y1=403))
    assert reserves[0] - reserves[1] == 2 * (16384 - 1024)


def camera_image():
    buf = io.BytesIO()
    Image.new("RGB", (256, 256)).save(buf, format="PNG")
    return base64.b64encode(buf.getvalue())


@pytest.mark.parametrize("bad", ["pose", "step", "near", "self", "missing", "none"])
@pytest.mark.parametrize("name", ["agentview", "a_eye_in_hand"])
def test_alternate_view_rechecks_each_window(bad, name):
    ground = SimpleNamespace(step=3, cache={}, images={name: camera_image()})
    ctx = SimpleNamespace(
        grounding=ground, recovery=SimpleNamespace(depth_left=10), tool_names=("read_depth",)
    )
    pose = dict(pos=[0, 0, 1], quat_wxyz=[1, 0, 0, 0], fovy_deg=45)
    fields = dict(camera_pose=pose, step=3, outcome="completed", depth_stats={"min_m": 1.2})
    fields.update(
        {
            "pose": dict(camera_pose={}),
            "step": dict(step=1),
            "near": dict(depth_stats={"min_m": 0.1}),
            "self": dict(closest_on_robot=True),
            "missing": dict(depth_stats={}),
            "none": {},
        }[bad]
    )
    # A clear first tile cannot excuse bad evidence in the next one.
    good = dict(camera_pose=pose, step=3, outcome="completed", depth_stats={"min_m": 1.2})
    sample = AsyncMock(side_effect=[good, fields])
    result = asyncio.run(
        planning.alternate_view(
            ctx,
            sample,
            [0, 0, 0.3],
            [0, 0.08, 0.25],
            radius=0.012,
            margin=0.02,
            name=name,
            calibration={name: pose},
        )
    )
    assert (result.peak is not None) == (bad == "none")
    assert sample.await_count == 2


@pytest.mark.parametrize("value", [[1, 0, 0], [0, 2, 0], [0, 0, 0], [0, float("nan"), 0]])
def test_projection_rejects_degenerate_camera_axes(value):
    pose = dict(pos=[0, 0, 1], fovy_deg=45, image_right_world=[1, 0, 0], image_up_world=value)
    assert planning.projection_pose(pose) is None
    assert planning.projection_pose(dict(pose, image_up_world=[0, 1, 0]))["quat_wxyz"] == [1, 0, 0, 0]
    assert planning.projection_pose(dict(pose, quat_wxyz=["bad"] * 4)) is None


def test_latest_sensor_snapshot_survives_tool_correction():
    system = {"role": "system", "content": "task"}
    previous = {"role": "user", "content": ["old"]}
    current = {"role": "user", "content": ["new"]}
    pair = [{"role": "assistant", "tool_calls": [{"id": "a"}]}, {"role": "tool", "tool_call_id": "a"}]
    ending = [current, {"role": "assistant", "content": "text"}, {"role": "user", "content": "retry"}]
    assert model_planned.history([system, previous, *pair, *pair, *ending]) == [system, *pair, *ending]


def test_reference_selection_preserves_grasp_offset_and_manual_authority():
    first = dict(surface=[0.1, 0, 0], center_xy=[0.1, 0], wall_minus_y=[0.1, -0.03, 0.025])
    dest = dict(surface=[0.21, 0.02, 0.01])
    assert not model_planned.waypoints(first, dest, "wall_plus_y")
    points = model_planned.waypoints(first, dest, "wall_minus_y")
    assert points["near_support"] == [0.21, -0.01, 0.05]
    ctx = SimpleNamespace(
        points=points,
        motion=model_planned.MotionEvidence(),
        grounding=SimpleNamespace(limits={"hand": {}}, step=1, positions={"hand": [0, 0, 0]}),
    )
    cmd = model_planned.expand(
        ctx,
        model_planned.Mode.OPERATING,
        dict(step=1, point="custom", custom_xyz=[0, -0.1, 0], gripper="open"),
    )
    assert cmd["arms"] == {"hand": {"gripper": 0.0, "toward_xyz": [0, -0.1, 0]}}
    with pytest.raises(adaptive.Interrupted):
        model_planned.expand(ctx, model_planned.Mode.OPERATING, dict(step=1, point="hold"))


def test_feedback_distinguishes_unfinished_and_stalled():
    pts = {"contact": [0, 0, 0]}
    last = ["operating", "contact", "open", 19]
    assert "Unfinished" in model_planned.feedback(pts, [0, 0, 0.019], 0, [last])
    assert "Stalled" in model_planned.feedback(pts, [0, 0, 0.019], 0, [last] * 3)
    assert "unknown" in model_planned.feedback(pts, [0, 0, 0], None, [])
    assert "hold closed" in model_planned.feedback(pts, [0, 0, 0], 0, [])


def test_relation_tones_follow_observed_pixels():
    import base64
    import io

    from PIL import Image

    image = Image.new("RGB", (36, 12), "white")
    image.paste("gray", (12, 0, 24, 12))
    buf = io.BytesIO()
    image.save(buf, "PNG")
    boxes = {k: dict(x0=i * 12, x1=i * 12 + 12, y0=0, y1=12) for i, k in enumerate("XYZ")}
    choices = model_planned.sources(boxes, base64.b64encode(buf.getvalue()))
    assert choices["Y (gray) between X (light) and Z (light)"] == "Y"

    survey = {"Y": dict(surface=[0, 0, 0], diameter=0.08), "Z": dict(surface=[0, 0, 0], peak_z=0.01)}
    assert model_planned.sources(boxes, survey=survey) == {
        "Y (hollow 80mm) between X (unmeasured) and Z (low profile)": "Y"
    }


def test_shared_landmark_validates_both_geometry_and_contact():
    assert model_planned.shared_landmark("Move X between the blue pad and Y and set it on the blue pad.")
    assert not model_planned.shared_landmark("Move X between the blue pad and Y and set it on a shelf.")
    assert not model_planned.shared_landmark("Between A and B")
    boxes = {k: dict(x0=i * 12, x1=i * 12 + 12, y0=0, y1=12) for i, k in enumerate("XYZ")}
    survey = {"Y": dict(surface=[0, 0, 0], peak_z=0.01), "Z": dict(surface=[0, 0, 0], peak_z=0.01)}
    ctx = SimpleNamespace(visual_regions=boxes, grounding=SimpleNamespace(images={}), relation_depth=survey)
    assert not model_planned.compatible(ctx, "Z", "surface")
    survey["X"] = dict(surface=[0, 0, 0], peak_z=0.01)
    assert list(model_planned.compatible(ctx, "Z", "surface").values()) == ["Y"]
    assert not model_planned.compatible(ctx, "Y", "surface")
    assert not model_planned.compatible(ctx, "Z", "wall_plus_y")


def test_grasp_span_uses_open_capacity_not_current_gap():
    assert model_planned.fits_center({"diameter": 0.07}, 0.04, 0.5)
    assert not model_planned.fits_center({"diameter": 0.10}, 0.04, 0.5)
    assert model_planned.fits_center({"diameter": 0.10}, None, None)
    assert model_planned.fits_center({}, 0.04, 0.5)


def test_progress_guard_blocks_reversal_but_allows_recovery():
    motion = model_planned.MotionEvidence()
    motion.update("contact", [0, 0, 0], [0, 0, 0.062], [0, 0, 0.028], "open", (0, 0), (None, None))
    assert motion.gain_mm == 34
    motion.check([0, 0, 0.028], [0, 0, 0], None)
    with pytest.raises(adaptive.Interrupted, match="Reversal"):
        motion.check([0, 0, 0.028], [0, 0, 0.13], None)
    motion.check([0, 0, 0.028], [0, 0, 0.13], "target shifted")
    motion.update("contact", [0, 0, 0], [0, 0, 0.028], [0, 0, 0.027], "open", (0, 0), (None, None))
    assert motion.blocked
    motion.check([0, 0, 0.027], [0, 0, 0.13], None)
    with pytest.raises(adaptive.Interrupted, match="contact"):
        motion.check([0, 0, 0.027], [0, 0, 0], None)


def test_lift_cue_needs_relative_motion_and_expires(monkeypatch):
    motion = model_planned.MotionEvidence()
    origin, raised = [0, 0, 0.02], [0, 0, 0.055]
    motion.update("lift", raised, origin, raised, "closed", (0.85, 0.86), (None, None))
    assert not motion.lift_match
    monkeypatch.setattr(model_planned, "wrist_motion_match", lambda a, b: True)
    motion.update("lift", raised, origin, raised, "closed", (0.85, 0.86), (None, None))
    assert motion.lift_match
    with pytest.raises(adaptive.Interrupted, match="Reversal"):
        motion.check(raised, origin, None)
    motion.update("hold", None, raised, raised, "maintain", (0.86, 0.99), (None, None))
    assert not motion.lift_match
    motion.update("hold", None, raised, raised, "open", (0.99, 0.1), (None, None))
    assert not motion.closed


def test_measured_carry_checks_height_and_payload_offset():
    source = dict(surface=[0, 0, 0.01], center_xy=[0, 0], diameter=0.08)
    ctx = SimpleNamespace(
        points={
            "contact": [0, 0.03, 0.02],
            "clear_source": [0, 0.03, 0.12],
            "near_support": [0.20, 0.03, 0.05],
        },
        grounding=SimpleNamespace(
            heights={"arm": {"floor_z_world_m": 0}}, positions={"arm": [0, 0.03, 0.07]}
        ),
        landmarks={"a": source},
        motion=model_planned.MotionEvidence(closed=True),
        relation_depth={"b": dict(surface=[0.05, -0.05, 0.15], peak_z=0.15)},
    )
    cmd = dict(delta_pos=[0.035, 0, 0])
    with pytest.raises(adaptive.Interrupted, match="Low lateral"):
        model_planned.check_carry(ctx, "arm", cmd)
    ctx.grounding.positions["arm"][2] = 0.12
    with pytest.raises(adaptive.Interrupted, match="obstacle"):
        model_planned.check_carry(ctx, "arm", cmd)
    model_planned.check_carry(ctx, "arm", dict(delta_pos=[0, 0, 0.035]))
    ctx.grounding.positions["arm"][2] = 0.20
    model_planned.check_carry(ctx, "arm", cmd)


def test_preflight_rejects_oversize_depth_probe():
    ground = SimpleNamespace(images={"cam": camera_image()})
    bad = dict(x0=80, y0=92, x1=120, y1=130)
    assert "1024" in model_planned.depth_issue(ground, "cam", bad)
    assert not model_planned.depth_issue(ground, "cam", dict(bad, x1=111, y1=123))
    assert model_planned.depth_issue(ground, "cam", dict(bad, x0=-1))
    assert model_planned.depth_issue(ground, "cam", dict(bad, x0=False))


def probe_context():
    ground = SimpleNamespace(step=7, cache={}, images={"cam": camera_image()})
    return SimpleNamespace(
        grounding=ground, recovery=SimpleNamespace(depth_left=4), turns=2, log=lambda e: None
    )


def probe(x):
    return dict(camera="cam", region=dict(x0=x, x1=x + 15, y0=5, y1=20))


@pytest.mark.parametrize(
    "requests",
    [
        [probe(1), None],
        [probe(1), probe(1)],
        [probe(1), probe(250)],
        [probe(1), dict(probe(2), candidate="F")],
        [probe(x) for x in range(5)],
        [probe(1), dict(probe(2), region=dict(probe(2)["region"], x1=100))],
    ],
)
def test_depth_decision_preflights_entire_batch(requests):
    sample = AsyncMock()
    with pytest.raises(adaptive.Interrupted):
        asyncio.run(model_planned.read_regions(probe_context(), requests, sample))
    sample.assert_not_awaited()


def test_depth_decision_uses_cache_and_preflights_remaining_budget():
    ctx = probe_context()
    ctx.recovery.depth_left = 1
    sample = AsyncMock(
        return_value=dict(
            probe(1), step=7, outcome="completed", center_3d=[1, 2, 3], closest_on_robot=True, points=[{}]
        )
    )
    requests = [probe(1), probe(2)]
    with pytest.raises(adaptive.Interrupted, match="budget"):
        asyncio.run(model_planned.read_regions(ctx, requests, sample))
    sample.assert_not_awaited()
    ctx.grounding.cache["cam", json.dumps(probe(2)["region"], sort_keys=True)] = {
        **probe(2),
        "step": 7,
        "outcome": "completed",
        "center_3d": [4, 5, 6],
        "center_geom": "hidden",
    }
    replies = asyncio.run(model_planned.read_regions(ctx, requests, sample))
    sample.assert_awaited_once_with(ctx, "cam", probe(1)["region"])
    assert [r["cached"] for r in replies] == [False, True]
    assert [r["center_3d"] for r in replies] == [[1, 2, 3], [4, 5, 6]]
    assert "points" not in replies[0] and "center_geom" not in replies[1]
    assert "different camera" in replies[0]["caution"] and "caution" not in replies[1]


@pytest.mark.parametrize(
    "bad",
    [
        {"step": 6},
        {"outcome": "rejected"},
        {"center_3d": None},
        {"camera": "other"},
        {"region": probe(3)["region"]},
    ],
)
def test_depth_decision_discards_partial_results(bad):
    good = dict(step=7, outcome="completed", center_3d=[0, 0, 0.02])
    sample = AsyncMock(side_effect=[good | probe(0), good | probe(1) | bad])
    with pytest.raises(adaptive.Interrupted, match="Discard"):
        asyncio.run(model_planned.read_regions(probe_context(), [probe(i) for i in range(3)], sample))
    assert sample.await_count == 2


def test_only_fresh_depth_decisions_extend_idle_guard_and_extension_is_bounded():
    events = [{"type": "depth_decision", "turn": 2, "new": 0}]
    assert model_planned.inactive(events, 5)
    events.append({"type": "depth_decision", "turn": 4, "new": 2})
    assert not model_planned.inactive(events, 5)
    assert model_planned.inactive(events, 8)
    events.append({"type": "act_result", "turn": 8, "outcome": "completed"})
    assert not model_planned.inactive(events, 10)
    assert model_planned.inactive(events, 13)


@pytest.mark.parametrize("floor", [0.0, 0.9, -0.1])
def test_transit_clears_measured_rim_in_any_world_frame(floor):
    source = dict(surface=[0, 0, floor + 0.018], height_mm=18)
    dest = dict(surface=[0.2, 0, floor + 0.010], peak_z=floor + 0.142)
    points = model_planned.waypoints(source, dest, "surface")
    assert points["clear_source"][2] == points["clear_destination"][2]
    assert points["clear_source"][2] - 0.018 - 0.012 > dest["peak_z"] + 0.012
    assert points["near_support"][2] == pytest.approx(floor + 0.05)
    dest["peak_z"] = floor + 0.012
    assert model_planned.waypoints(source, dest, "surface")["clear_source"][2] == pytest.approx(floor + 0.118)


def test_loaded_hold_preserves_transport_and_blocks_idle_wait():
    motion = model_planned.MotionEvidence()
    p = [0, 0, 0.15]
    points = dict(clear_destination=[0.12, 0, 0.15], near_support=[0.12, 0, 0.05], clear_source=p)
    history = []
    for name, jaw, grip in [
        ("hold", "closed", (0, 0.84)),
        ("hold", "closed", (0.84, 0.86)),
        ("custom", None, (0.86, 0.88)),
        ("hold", "maintain", (0.88, 0.881)),
    ]:
        assert not motion.idle(name, jaw)
        motion.update(name, None, p, p, jaw, grip, (None, None))
        history.append(["operating", name, motion.effective_jaw(jaw), 0])
    assert "clear_destination" in model_planned.feedback(points, p, 0.88, history)
    assert motion.idle("hold", "maintain")
    assert motion.idle("hold", "closed")
    assert not motion.idle("hold", "open")
    ctx = SimpleNamespace(points=points, motion=motion, grounding=SimpleNamespace(limits={"a": {}}))
    request = dict(step=1, point="hold", gripper="maintain")
    with pytest.raises(adaptive.Interrupted, match="settled"):
        model_planned.expand(ctx, model_planned.Mode.OPERATING, request)
    request["correction_reason"] = "visible oscillation"
    assert model_planned.expand(ctx, model_planned.Mode.OPERATING, request)["arms"] == {"a": {}}
    assert "near_support" in model_planned.feedback(points, points["clear_destination"], 0.88, history)
    assert "hold open" in model_planned.feedback(points, points["near_support"], 0.88, history)


def test_below_plane_depth_cannot_anchor_a_relation():
    ground = SimpleNamespace(heights={"a": {"floor_z_world_m": 0.9}}, images={})
    data = dict(center_3d=[0.91, -0.25, -0.0001], closest_3d=[0.9, -0.25, 0.8999])
    bad = model_planned.measured_reference(ground, data)
    assert bad["below_floor"] and "surface" not in bad
    good = model_planned.measured_reference(
        ground, dict(center_3d=[0.06, 0.20, 0.907], closest_3d=[0.06, 0.20, 0.914])
    )
    assert good["height_mm"] == 7
    boxes = {k: dict(x0=i * 12, x1=i * 12 + 12, y0=0, y1=12) for i, k in enumerate("xyz")}
    ctx = SimpleNamespace(
        visual_regions=boxes,
        grounding=ground,
        jaw_travel=0.08,
        current_gripper_ratio=0.0,
        relation_depth={"x": good, "y": good, "z": bad},
    )
    assert not model_planned.selection_fields(ctx)
    ctx.relation_depth["z"] = {"error": "occluded"}
    assert not model_planned.selection_fields(ctx)
    ctx.relation_depth["z"] = good
    assert set(model_planned.selection_fields(ctx)) == {"x", "z"}


def test_low_grasp_allows_local_rising_alignment_only():
    ctx = SimpleNamespace(
        points={"clear_source": [0, 0, 0.12], "near_support": [0.15, 0, 0.04]},
        grounding=SimpleNamespace(positions={"arm": [0.004, 0.005, 0.02]}),
        motion=model_planned.MotionEvidence(closed=True),
    )
    model_planned.check_carry(ctx, "arm", dict(delta_pos=[-0.004, -0.005, 0.035]))
    for dz in (0.0, -0.035, 0.003):
        with pytest.raises(adaptive.Interrupted, match="Low lateral"):
            model_planned.check_carry(ctx, "arm", dict(delta_pos=[-0.004, -0.005, dz]))
    with pytest.raises(adaptive.Interrupted, match="Low lateral"):
        model_planned.check_carry(ctx, "arm", dict(delta_pos=[0.004, 0.005, 0.035]))


def test_revise_before_motion_only():
    from driver.llm_agent import _DriverContext, _revise_selection

    ctx = _DriverContext(
        None, [], lambda e: None, binding="A", points={"point": [1, 2, 3]}, relation_depth={"A": {}}
    )
    ctx.grounding.step = 1
    for actions, step in [(1, 1), (0, 0), (0, 1)]:
        ctx.actions = actions
        asyncio.run(_revise_selection(ctx, "id", {"step": step}))
        assert bool(ctx.binding and ctx.points) == bool(actions or not step)
        assert ctx.relation_depth == {"A": {}}


def test_view_survey_rejects_self_and_stale_samples():
    from driver.llm_agent import _DriverContext

    frame = Image.new("RGB", (128, 128))
    frame.paste("red", (32, 32, 64, 64))
    buf = io.BytesIO()
    frame.save(buf, "PNG")
    ctx = _DriverContext(None, [], lambda e: None)
    g = ctx.grounding
    g.step = 3
    g.limits = {"a": {}, "b": {}}
    g.images = dict.fromkeys(["a_eye_in_hand", "b_eye_in_hand", "birdview"], base64.b64encode(buf.getvalue()))
    ctx.recovery.depth_left = 24

    async def sample(ctx, camera, patch):
        return dict(
            camera=camera,
            step=2 if camera == "birdview" else 3,
            outcome="completed",
            center_on_robot=camera.startswith("a"),
            center_3d=[1, 2, 3],
        )

    read = AsyncMock(side_effect=sample)
    for _ in range(2):
        asyncio.run(model_planned.survey_views(ctx, read))
    assert read.await_count == 3
    assert ctx.wrist_references == [["b_eye_in_hand", [255, 0, 0], [1, 2, 3]]]


def test_retry_partial_occlusion_only():
    from driver.llm_agent import _DriverContext

    ctx = _DriverContext(None, [], lambda e: None)
    ctx.visual_regions = dict.fromkeys("AB", dict(x0=1, y0=1, x1=11, y1=11))
    ctx.recovery.depth_left = 12
    data = dict(center_3d=[0, 0, 1], closest_3d=[0, 0, 1])
    read = AsyncMock(
        side_effect=[
            dict(data, closest_on_robot=True, center_on_robot=True),
            dict(data, closest_on_robot=True),
            data,
        ]
    )
    asyncio.run(model_planned.survey_relations(ctx, "between two objects", read))
    assert read.await_count == 3
    assert read.await_args.args[-1] == dict(x0=4, y0=4, x1=8, y1=8)
    assert "surface" not in ctx.relation_depth["A"]
    assert "surface" in ctx.relation_depth["B"]


def test_hybrid_handoff_and_one_bounded_rescue():
    route = model_planned.route
    ctx = SimpleNamespace(turns=0, actions=0, points={})
    assert route("other", ctx, []) == ("other", "fixed")
    for ctx.turns in (0, 1):
        assert route("sol-luna", ctx, []) == ("gpt-6.1-sol", "selection")
    ctx.points = {"contact": [1, 2, 3]}
    assert route("sol-luna", ctx, []) == ("gpt-6-luna", "control")
    ctx.points = {}
    ctx.turns = 2
    assert route("sol-luna", ctx, [])[1] == "control"
    ctx.turns = 5
    assert route("sol-luna", ctx, [dict(type="act_result", turn=3)])[1] == "control"
    assert route("sol-luna", ctx, [dict(type="act_result", turn=3, outcome="rejected")])[1] == "recovery"
    assert route("sol-luna", ctx, [dict(type="assistant", route="recovery")])[1] == "control"


def test_paired_points_atomic_static_and_independent_jaws():
    ctx = SimpleNamespace(
        actions=0, turns=1, points={}, grounding=SimpleNamespace(step=4, limits={"a": {}, "b": {}})
    )
    row = dict(name="near", a=[0, 0, 0.1], b=[0, 0, 0.2])
    model_planned.map_points(ctx, dict(step=4, points=[row]))
    assert model_planned.route("sol-luna", ctx, [])[1] == "control"
    for bad in (
        [row, row],
        [dict(row, name="hold")],
        [dict(row, b=[True, 0, 0])],
        [dict(row, a=[0, 0, float("nan")])],
    ):
        with pytest.raises(adaptive.Interrupted):
            model_planned.map_points(ctx, dict(step=4, points=bad))
    cmd = dict(step=4, goal="near", a=0, b=1)
    assert model_planned.nudge(ctx, cmd)["arms"]["b"] == dict(gripper=1, toward_xyz=row["b"])
    assert model_planned.nudge(ctx, dict(cmd, goal="hold"))["arms"]["a"] == dict(gripper=0)
    for invalid in (dict(cmd, a=True), dict(cmd, goal="missing"), dict(cmd, b=2)):
        with pytest.raises(adaptive.Interrupted):
            model_planned.nudge(ctx, invalid)
    ctx.actions = 1
    with pytest.raises(adaptive.Interrupted):
        model_planned.map_points(ctx, dict(step=4, points=[row]))


def test_face_patch_excludes_darker_side_and_falls_back_on_fragment():
    from driver.coordinated import Region

    frame = Image.new("RGB", (100, 100), "black")
    frame.paste((220, 40, 240), (10, 10, 90, 70))
    frame.paste((110, 20, 120), (10, 70, 90, 90))
    region = Region("wrist", (10, 10, 80, 80), 0)
    assert model_planned.face_patch(frame, region) == dict(x0=47, y0=37, x1=53, y1=43)
    frame.paste("black", (42, 10, 45, 90))
    frame.paste("black", (54, 10, 57, 90))
    assert model_planned.face_patch(frame, region) == region.patch()


def test_hold_preserves_carry_progress_and_prevents_moving_release():
    from driver.llm_agent import _DriverContext

    ctx = _DriverContext(None, [], lambda e: None)
    start = {"a": [0, 0, 0.02], "b": [0, 0, 0.04]}
    ctx.grounding.positions = {"a": [0, 0, 0.12], "b": [0, 0, 0.04]}
    model_planned.remember_motion(ctx, {"a": dict(gripper=1, toward_xyz=[0.1, 0, 0.12])}, start, "transport")
    for _ in range(2):
        model_planned.remember_motion(ctx, {"a": dict(gripper=1)}, ctx.grounding.positions, "hold")
    assert ctx.repeat_count == 2
    assert model_planned.carry_status(ctx)["a"] == dict(closed_rise_mm=100, last="transport", error_mm=100)
    with pytest.raises(adaptive.Interrupted, match="through travel"):
        model_planned.check_release(ctx, {"a": dict(gripper=0, delta_pos=[0.01, 0, 0])}, "shelf")
    with pytest.raises(adaptive.Interrupted, match="release_reason"):
        model_planned.check_release(ctx, {"a": dict(gripper=0)}, None)
    model_planned.check_release(ctx, {"a": dict(gripper=0)}, "at shelf height")
    model_planned.check_release(ctx, {"b": dict(gripper=0)}, None)
    ctx.grounding.positions["a"][2] = 0.033
    model_planned.check_release(ctx, {"a": dict(gripper=0)}, None)
    model_planned.remember_motion(ctx, {"a": dict(gripper=0)}, start, "hold")
    assert not ctx.closed_at


def test_hybrid_adaptive_escalates_blocked_load_despite_recent_motion():
    from driver.llm_agent import _DriverContext

    ctx = _DriverContext(None, [], lambda e: None)
    ctx.adaptive = adaptive.State(float("inf"))
    assert model_planned.route("sol-luna", ctx, []) == ("gpt-6-luna", "control")
    ctx.adaptive.menu = {"alternative": []}
    assert model_planned.route("sol-luna", ctx, []) == ("gpt-6.1-sol", "selection")
    ctx.adaptive.monitor.blocked = "destination moved"
    events = [dict(type="act_result", turn=1, outcome="completed")]
    assert model_planned.route("sol-luna", ctx, events) == ("gpt-6.1-sol", "recovery")
    assert model_planned.route("sol-luna", ctx, [dict(route="recovery")] * 2)[0] == "gpt-6-luna"


def test_empty_close_above_visible_surface_releases_only_with_fresh_evidence():
    from driver.llm_agent import _DriverContext

    ctx = _DriverContext(None, [], lambda e: None)
    ctx.wrist_references = [["a_eye_in_hand", [255, 10, 0], [0, 0, 0.04]]]
    ctx.grounding.positions = {"a": [0, 0, 0.11]}
    ctx.grounding.grip = {"a": 0.99}
    model_planned.remember_motion(ctx, {"a": dict(gripper=1)}, ctx.grounding.positions, "hold")
    assert ctx.empty_hands == {"a"}
    release = {"a": dict(gripper=0, delta_pos=[0.008, 0, 0])}
    model_planned.check_release(ctx, release, None)
    ctx.grounding.grip["a"] = 0.55
    with pytest.raises(adaptive.Interrupted):
        model_planned.check_release(ctx, release, None)
    ctx.grounding.grip["a"] = 0.99
    ctx.grounding.positions["a"][2] += 0.06
    assert not model_planned.empty_closure(ctx, "a")
