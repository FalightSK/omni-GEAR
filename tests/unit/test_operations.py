import time
from types import SimpleNamespace

import pytest

from driver import adaptive, operations, planning
from driver.grounding import Grounding

pytestmark = pytest.mark.unit


async def test_window_batch_validates_before_read_and_never_mixes_frames(monkeypatch):
    monkeypatch.setattr(operations.coordinated, "_rgb", lambda _: SimpleNamespace(size=(64, 64)))
    ground = Grounding(images={"a": "rgb", "b": "rgb"}, step=2)
    ctx = SimpleNamespace(grounding=ground, recovery=SimpleNamespace(depth_left=2))
    args = dict(frame=1, windows=[dict(camera="a", window=[0, 0, 3, 3]),
                                  dict(camera="b", window=[1, 1, 33, 2])])
    reads = []

    async def read(ctx, camera, patch):
        reads.append(camera)
        return dict(step=2, outcome="completed", center_3d=[1, 2, 3], center_on_robot=camera == "b")

    with pytest.raises(adaptive.Interrupted):
        await operations.measure_windows(ctx, args, read)
    args["windows"][1]["window"][2] = 32
    ctx.recovery.depth_left = 1
    with pytest.raises(adaptive.Interrupted):
        await operations.measure_windows(ctx, args, read)
    assert reads == []
    ctx.recovery.depth_left = 2
    result = await operations.measure_windows(ctx, args, read)
    assert reads == ["a", "b"] and result["centers_m"] == [[1, 2, 3], None]
    assert [e["visibility"] for e in result["evidence"]] == ["sparse", "robot_occlusion"]
    assert result["depth_left"] == 2

    async def stale(*params):
        ground.step += 1
        return await read(*params)

    with pytest.raises(adaptive.Interrupted, match="matching depth"):
        await operations.measure_windows(ctx, args, stale)
    assert reads == ["a", "b", "a"]


def test_spatial_evidence_tracks_only_current_depth_and_sensors():
    ground = Grounding()
    arm = dict(ee_pos=[.1, .2, 1.2], ee_z_above_floor_m=.3, gripper_ratio=.2, jaw_travel_m=.04)
    proprio = dict(arms={"hand": arm}, contact_parts_during_action=["finger"])
    ground.snapshot(dict(step=7, proprio=proprio), {})
    data = dict(step=7, outcome="completed", center_3d=[0, .2, 1],
                points=[{"xyz": [x/100, .2+y/100, 1]} for x in range(-2, 3) for y in range(-2, 3)])
    evidence = operations.spatial_evidence(ground, data)
    hand = evidence["hands"]["hand"]
    assert hand["delta_to_center_m"] == [-.1, 0, -.2] and hand["above_floor_m"] == .3
    assert hand["jaw_minus_local_xy_m"][0] == pytest.approx(.04-evidence["local_span_m"][0])
    assert evidence["last_contact_parts"] == ["finger"] and hand["closure"] == .2
    ground.snapshot(dict(step=8, proprio=dict(arms={"hand": {"ee_pos": [0, 0, 0]}})), {})
    assert operations.spatial_evidence(ground, data) == {"visibility": "unknown"}
    assert not ground.openings and ground.contacts is None


async def test_uncertain_pixels_cannot_authorize_motion():
    ground = Grounding(positions={"arm": [0, 0, .1]}, limits={"arm": {"max_delta_pos_m": [.05]*3}})
    ground.heights["arm"] = {"floor_z_world_m": 0}

    async def hidden(start, end):
        return planning.unseen("eye", dict(x0=2, y0=3, x1=6, y1=9), 1, "occluded path")

    move, report = await planning.steer(ground, "arm", [.1, 0, .1], 5, hidden, [], carrying=True)
    assert move is None and report["uncertain_roi"]["direct"] == ("eye", 2, 3, 6, 9)


def test_geometry_reports_only_measured_surfaces():
    pts = [dict(xyz=[x/100, y/100, 0.1], geom="private") for x in range(3) for y in range(3)]
    data = dict(points=pts, outcome="completed", center_3d=[0.01, 0.01, 0.1])
    result = operations.geometry(data, {"hand": [0.01, 0.01, 0.16]})
    assert result["normal_world"] == [0, 0, 1] and result["distance_m"]["hand"] == .06
    assert "private" not in str(result)
    pts[0]["xyz"][2] += .03
    assert "normal_world" not in operations.geometry(data, {})
    with pytest.raises(adaptive.Interrupted):
        operations.geometry(dict(data, center_on_robot=True), {})


def setup_hand():
    ground = SimpleNamespace(limits={"a": {"max_delta_pos_m": [.05]*3, "max_delta_rot_rad": .12}},
                             positions={"a": [0, 0, .1]}, orientations={"a": [1, 0, 0, 0]},
                             generation=1, grip={"a": .4})
    state = adaptive.State(time.monotonic()+10, agent_led=True, generation=1, frame=1)
    return SimpleNamespace(grounding=ground, adaptive=state, actions=0,
                           recovery=SimpleNamespace(remaining=5))


@pytest.mark.parametrize("case", ["ok", "stall", "grip", "rotation", "invalid", "overspend", "terminal"])
async def test_waypoints_preflight_and_stop_on_feedback(case):
    ctx = setup_hand()
    g = ctx.grounding
    g.heights = {"a": {"floor_z_world_m": 0}}
    args = dict(frame=1, segments=[dict(ticks=1, targets={"a": dict(xyz=[x, 0, .1])})
                                   for x in (.04, .08)])
    if case == "rotation":
        args["segments"][0]["targets"]["a"]["quat_wxyz"] = [0, 1, 0, 0]
    if case == "invalid":
        args["segments"][1]["targets"]["a"]["gripper"] = 1
    if case == "overspend":
        ctx.recovery.remaining = 1
    calls = []

    async def act(ctx, command, phase):
        calls.append(command)
        assert "gripper" not in command["arms"]["a"]
        if case != "stall":
            g.positions["a"][0] += .04
        if case == "grip":
            g.grip["a"] += .12
        ctx.last_act_observation = {"proprio": {"touching": []}}
        return {"outcome": "completed"}, case == "terminal"

    if case in {"ok", "terminal"}:
        result, done = await operations.servo_path(ctx, args, act)
        assert done == (case == "terminal")
        assert len(calls) == (1 if done else 2)
    else:
        with pytest.raises(adaptive.Interrupted):
            await operations.servo_path(ctx, args, act)
        assert len(calls) == (0 if case in {"invalid", "overspend"} else 1)


@pytest.mark.asyncio
async def test_synchronized_pose_tracks_measured_error_and_stops_on_contact():
    ctx = setup_hand()
    g = ctx.grounding
    g.heights = {"a": {"floor_z_world_m": 0}}
    g.limits["b"] = g.limits["a"]
    g.heights["b"] = g.heights["a"]
    g.positions["b"], g.grip["b"] = [.25, 0, .1], .1
    args = dict(frame=1, ticks=2, targets={"a": {"xyz": [.08, 0, .1], "quat_wxyz": [1,0,0,0]}})
    seen = []

    async def act(ctx, command, phase):
        assert command["arms"]["b"] == {}
        seen.append(command["arms"]["a"]["delta_pos"][0])
        g.positions["a"][0] += .04
        ctx.last_act_observation = {"proprio": {"touching": []}}
        return {"outcome": "completed"}, False

    result, done = await operations.servo_pose(ctx, args, act)
    assert not done and result["position_error_m"]["a"] == 0 and seen == [.05, .04]
    with pytest.raises(adaptive.Interrupted, match="separation"):
        operations.pose_commands(g, {"a": {"xyz": [.13, 0, .1]}}, 1)
    with pytest.raises(adaptive.Interrupted):
        operations.pose_commands(g, {"a": {"xyz": [0, 0, -.01]}}, 5)
    with pytest.raises(adaptive.Interrupted):
        operations.pose_commands(g, {"a": {"xyz": [.1, 0, .1], "quat_wxyz": [2,0,0,0]}}, 2)

    async def contact(ctx, command, phase):
        ctx.last_act_observation = {"proprio": {"touching": [{"part": "arm"}]}}
        return {"outcome": "completed"}, False

    with pytest.raises(adaptive.Interrupted, match="contact"):
        await operations.servo_pose(ctx, args, contact)


@pytest.mark.asyncio
@pytest.mark.parametrize("mode,delta", [
    ("align", [.01, 0, 0]), ("lift", [0, 0, .02]), ("push", [.02, 0, 0]),
    ("pull", [-.02, 0, 0]), ("rotate", [0, 0, .3]), ("close", [0]*3), ("release", [0]*3)
])
async def test_bounded_operations(mode, delta):
    ctx = setup_hand()
    calls = []

    async def act(ctx, args, phase):
        cmd = args["arms"]["a"]
        calls.append(cmd)
        assert phase == mode
        if mode == "rotate":
            assert operations.quat_angle_rad(cmd["delta_quat"]) <= .120001
        elif mode in ("release", "close"):
            ctx.grounding.grip["a"] = cmd["gripper"]
        else:
            assert max(map(abs, cmd["delta_pos"])) <= .012
            ctx.grounding.grip["a"] += .2
        return {"outcome": "completed", "proprio": {"contact_parts_during_action": ["wrist"]}}, False

    args = dict(frame=1, mode=mode, arm="a", delta=delta, max_actions=4)
    result, done = await operations.operate(ctx, args, act)
    assert not done and len(calls) == 1 and result["stop"] == "non-finger contact"
    for change in (dict(frame=0), dict(max_actions=6), dict(delta=[True, 0, 0]), dict(delta=[0, 1, 0])):
        with pytest.raises(adaptive.Interrupted):
            await operations.operate(ctx, dict(args, **change), act)
    assert len(calls) == 1


@pytest.mark.asyncio
async def test_operating_grip_slip_interrupts_before_next_command():
    ctx = setup_hand()

    async def act(ctx, args, phase):
        ctx.grounding.grip["a"] = 0.99
        return {"outcome": "partial"}, False

    args = dict(frame=1, mode="lift", arm="a", delta=[0, 0, .04], max_actions=4)
    result, done = await operations.operate(ctx, args, act)
    assert not done and result["stop"] == "grip changed"
    assert result["initial_closure"] == .4 and result["closure"] == .99
    assert result["contact_parts"] is None and not result["contact_history_complete"]


@pytest.mark.parametrize("case", ["ok", "busy", "unknown", "closed", "sideways", "short",
                                  "drift", "contact", "lost", "rejected", "sag", "moving"])
async def test_withdraw_requires_observed_clearance_and_two_still_samples(case):
    ctx = setup_hand()
    g = ctx.grounding
    g.contacts = {"unknown": None, "busy": ["finger"]}.get(case, [])
    g.grip["a"] = .4 if case == "closed" else 0
    args = dict(frame=1, arm="a", mode="withdraw", delta=[.01 if case == "sideways" else 0, 0, .09],
                max_actions=3 if case == "short" else 5)
    calls = []

    async def act(ctx, args, phase):
        cmd = args["arms"]["a"]
        calls.append(cmd)
        dx, dy, dz = cmd.get("delta_pos", [0]*3)
        assert dx == dy == 0 and 0 <= dz <= .05 and "gripper" not in cmd
        g.positions["a"][2] += dz
        if case == "drift":
            g.positions["a"][0] += .051
        if not cmd and case == "sag":
            g.positions["a"][2] -= .01
        if not cmd and case == "moving":
            g.positions["a"][0] += .005
        parts = {"lost": None, "contact": ["left_finger"]}.get(case, [])
        return dict(outcome="rejected" if case == "rejected" else "completed",
                    proprio=dict(contact_parts_during_action=parts)), False

    if case in ("busy", "unknown", "closed", "sideways"):
        with pytest.raises(adaptive.Interrupted):
            await operations.operate(ctx, args, act)
        assert not calls
        return
    result, _ = await operations.operate(ctx, args, act)
    assert (result["stop"] == "hand settled") == (case == "ok")
    assert result["ticks"] == len(calls) == {"ok": 4, "short": 3, "sag": 3, "moving": 5}.get(case, 1)
    if case == "ok":
        assert result["travel_m"] == [0, 0, .09] and result["settled_samples"] == 2
    if case == "contact":
        assert result["contacts_seen"] == ["left_finger"]


@pytest.mark.parametrize("mode", ["push", "pull", "rotate", "close", "release", "lift"])
async def test_operation_preserves_transient_finger_contact(mode):
    ctx = setup_hand()
    samples = iter([["finger"], []])

    async def act(ctx, args, phase):
        return dict(proprio=dict(contact_parts_during_action=next(samples))), False

    args = dict(frame=1, arm="a", mode=mode, max_actions=2,
                delta=[0, 0, 0 if mode in ("close", "release") else .03])
    result, _ = await operations.operate(ctx, args, act)
    assert result["contact_parts"] == [] and result["contacts_seen"] == ["finger"]
    assert result["contact_history_complete"] and result["travel_m"] == [0]*3


def test_xyz_feedback_uses_per_arm_floor_and_rejects_unreliable_centers():
    ground = Grounding(step=8, positions={"left": [.2, .3, .9], "right": [.1, .2, 1.]},
                       heights={"left": {"floor_z_world_m": .7}})
    data = dict(step=8, outcome="completed", center_3d=[.2, .1, .8], closest_3d=[1, 2, 3],
                center_geom="private", fg_center_3d=[.25, .2, .91])
    reading = operations.depth_reading(ground, data)
    assert reading["world_xyz_m"] == [.2, .1, .8]
    assert reading["hands"]["left"]["point_above_floor_m"] == .1
    assert reading["hands"]["left"]["delta_to_center_m"] == [0, -.2, -.1]
    assert reading["hands"]["right"]["delta_to_center_m"] == [.1, -.1, -.2]
    assert "point_above_floor_m" not in reading["hands"]["right"]
    assert "private" not in str(reading)
    for bad in (dict(step=7), dict(center_on_robot=True), dict(closest_on_robot=True),
                dict(outcome="rejected"), dict(center_3d=None), dict(center_3d=[True, 0, 0]),
                dict(center_3d=[1, float("nan"), 0])):
        result = operations.depth_reading(ground, {**data, **bad})
        assert result["world_xyz_m"] is None and "hands" not in result
