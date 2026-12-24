"""Two-arm assistance uses observed regions and never assumes a robot or a task."""

import base64
import io
import math
from dataclasses import replace
from types import SimpleNamespace

import pytest
from PIL import Image, ImageDraw

from control.pose import quat_angle_rad, quat_mul
from driver import coordinated as pair
from driver import stacking

pytestmark = pytest.mark.unit
ARMS = ("west", "east")


def image(color, box=(85, 70, 170, 162)):
    frame = Image.new("RGB", (256, 256), "gray")
    ImageDraw.Draw(frame).rectangle(box, fill=color)
    png = io.BytesIO()
    frame.save(png, format="PNG")
    return base64.b64encode(png.getvalue()).decode()


def scene():
    images = {
        "west_eye_in_hand": image("purple"),
        "east_eye_in_hand": image("yellow"),
        "birdview": image("cyan", (30, 90, 220, 160)),
    }
    regions, blocks = pair.index_views(images, ARMS)
    assert len(blocks) == 6
    tags = {v.camera: tag for tag, v in regions.items()}
    moves = [dict(arm=a, source=tags[a + "_eye_in_hand"], destination=tags["birdview"]) for a in ARMS]
    return images, regions, moves


def test_held_recovery_keeps_wrist_images_without_pick_labels():
    images, original, _ = scene()
    regions, panels = pair.index_views(images, ARMS, supports_only=True)
    assert regions == {k: v for k, v in original.items() if v.camera == "birdview"}
    assert regions and len(panels) == 6
    for arm, offset in zip(ARMS, (2, 4), strict=True):
        camera = f"{arm}_eye_in_hand"
        assert panels[offset]["text"].endswith(camera)
        raw = panels[offset + 1]["image_url"]["url"].split(",")[1]
        assert pair._rgb(raw).tobytes() == pair._rgb(images[camera]).tobytes()


def test_assignments_bind_to_arm_and_current_view():
    images, regions, moves = scene()
    picks = pair.assignment(moves[::-1], ARMS, regions)
    assert picks["east"][0].camera == "east_eye_in_hand"
    assert pair.assignment(moves, ARMS, {}) is None
    assert pair.assignment([moves[0]] * 2, ARMS, regions) is None
    assert pair.assignment([dict(moves[0], arm="east"), dict(moves[1], arm="west")], ARMS, regions) is None
    assert pair.assignment([dict(moves[0], arm=[]), moves[1]], ARMS, regions) is None
    images.pop("birdview")
    assert pair.index_views(images, ARMS) == ({}, [])


def test_sensor_checks_reject_mismatch_stale_and_occluded_geometry():
    images, regions, moves = scene()
    src, _ = pair.assignment(moves, ARMS, regions)["west"]
    assert pair.wrist_patch(images[src.camera], src)
    assert not pair.wrist_patch(images["east_eye_in_hand"], src)
    assert not pair.wrist_patch(image("purple", (0, 0, 72, 72)), src)
    point = [0.4, 0.3, 0.02]
    depth = dict(step=4, outcome="completed", center_3d=point, points=[{"xyz": point}] * 8)
    assert pair.measured_point(depth, 4) == point
    assert pair.measured_point(depth, 3) is None
    assert pair.measured_point(dict(depth, closest_on_robot=True), 4) is None
    assert pair.measured_point(dict(depth, center_3d=[0.4, 0.3, 0.07]), 4) is None


def test_wrist_uses_the_region_color_and_accepts_a_partial_view():
    # One tinted corner must not define the shade of the entire object.
    frame = Image.new("HSV", (128, 128), (0, 0, 100))
    ImageDraw.Draw(frame).rectangle((45, 30, 85, 75), fill=(195, 255, 255))
    frame.putpixel((45, 30), (207, 255, 255))
    src, = pair.regions("wrist", frame.convert("RGB"))
    assert pair._hue_gap(src.hue, 195) <= 1
    partial = image((60, 0, 255), (100, 0, 155, 104))
    patch = pair.wrist_patch(partial, src)
    assert patch and patch.camera == "wrist"
    assert patch.patch()["y1"] < 104


def test_tinted_edge_and_shadow_produce_one_label_per_connected_object():
    frame = Image.new("HSV", (128, 128), (0, 0, 100))
    draw = ImageDraw.Draw(frame)
    draw.rectangle((30, 25, 70, 70), fill=(199, 255, 255))
    draw.rectangle((30, 25, 70, 25), fill=(211, 255, 230))
    draw.rectangle((49, 26, 68, 45), fill=(193, 255, 155))
    draw.rectangle((84, 26, 103, 45), fill=(193, 255, 155))
    objects = pair.regions("wrist", frame.convert("RGB"))
    assert [r.box for r in objects] == [(30, 25, 41, 46), (84, 26, 20, 20)]


def test_nested_same_color_is_still_selectable_across_a_gap():
    frame = Image.new("RGB", (128, 128), "gray")
    draw = ImageDraw.Draw(frame)
    draw.rectangle((20, 20, 99, 99), fill="purple")
    draw.rectangle((40, 40, 79, 79), fill="gray")
    draw.rectangle((50, 50, 69, 69), fill="purple")
    assert [r.box for r in pair.regions("wrist", frame)] == [(20, 20, 80, 80), (50, 50, 20, 20)]


@pytest.mark.parametrize("after,ok", [
    ([0, 0, 0.100], True), ([0, 0, 0.040], False),  # stationary pad
    ([0, 0, 0.080], False),  # rising more slowly than the hand
    ([0.03, 0, 0.100], False),  # slipping sideways
    (None, False),
])
def test_only_a_surface_moving_with_the_fingers_passes(after, ok):
    assert pair.supported_lift([0, 0, 0.040], after, [0, 0, 0.020], [0, 0, 0.080]) is ok


def test_each_arm_has_independent_limits_and_intersecting_paths_are_detected():
    targets = {"west": [0.8, -0.5, 1.0], "east": [0.1, 0.2, -0.6]}
    limits = {"west": {"max_delta_pos_m": [0.03]*3}, "east": {"max_delta_pos_m": [0.01]*3}}
    changes = pair.bounded_commands(dict.fromkeys(ARMS, [0]*3), targets, limits, 1, 0.02)["arms"]
    assert changes["west"]["delta_pos"] == [0.02, -0.02, 0.02]
    assert changes["east"]["delta_pos"] == [0.01, 0.01, -0.01]
    assert pair.separate(([0, -1], [0, 1]), ([0, 1], [0, -1])) == 0


def test_vertical_relief_requires_a_stall_and_a_large_horizontal_error():
    pos, goal = [0.2, 0, 0.023], [0.22, 0, 0.020]
    assert pair.stalled_approach(pos, goal, [0.198, 0, 0.022], 0.008)
    assert not pair.stalled_approach(pos, goal, [0.199, 0, 0.035], 0.008)
    assert not pair.stalled_approach(pos, pos, pos, 0.008)
    assert not pair.stalled_approach(pos, [0.22, 0, 0.006], pos, 0.008)


@pytest.mark.parametrize("direction", [-1, 1])
def test_wrist_turn_is_bounded_and_uses_measured_orientation(direction):
    pose = [-1, 0, 0, 0]  # Same rotation as +1. Always take the shorter arc.
    for _ in range(12):
        delta = stacking.face_travel(pose, [2, 1], [1, 1 + direction], 0.25)
        assert math.isclose(math.hypot(*delta), 1)
        assert quat_angle_rad(delta) <= 0.25 + 1e-8
        pose = quat_mul(delta, pose)
    assert quat_angle_rad(-pose) == pytest.approx(3 * math.pi / 4)
    assert pose[0] * pose[3] * direction > 0


@pytest.mark.parametrize("side", [-1, 1])
def test_release_compensates_for_yaw_and_lowest_corner_across_midline(side):
    start, opposite = [0.3, -0.2*side], [0.3, 0.2*side]
    same = stacking.travel_frame(start, [0.3, -0.03*side], opposite)
    level = stacking.contact_offset(0.02, same, -0.005, 0.032)
    assert level == pytest.approx([0, -0.005*side, -0.02])
    across = stacking.travel_frame(start, [0.3, 0.03*side], opposite)
    tilted = stacking.contact_offset(0.02, across, -0.005, 0.032)
    lean = math.atan2(0.03, 0.23)
    assert tilted == pytest.approx([
        0, side * (0.02*math.sin(lean) - 0.005*math.cos(lean)),
        -0.02*math.cos(lean) - 0.037*math.sin(lean),
    ])
    assert tilted[2] < level[2]
    high_grip = stacking.contact_offset(0.023, across, -0.005, 0.032)
    assert high_grip - tilted == pytest.approx([
        0, side * 0.003*math.sin(lean), -0.003*math.cos(lean),
    ])


def test_stacking_waits_for_the_upper_hand_to_slow_before_release():
    goal = [0.3, -0.02, 0.07]
    passing = [0.3, -0.013, 0.08]
    steady = [0.301, -0.02, 0.071]
    assert not stacking.arrived(goal, goal, passing, 0.004, True)
    assert not stacking.arrived(goal, goal, None, 0.004, True)
    assert not stacking.arrived(goal, passing, passing, 0.004, True)
    lateral = [0.303, -0.02, 0.07]
    assert not stacking.arrived(goal, lateral, lateral, 0.004, True)
    assert stacking.arrived(goal, [0.3, -0.02, 0.073], goal, 0.004, True)
    assert stacking.arrived(goal, goal, steady, 0.004, True)
    assert stacking.arrived(goal, goal, passing, 0.004, False)


async def test_ordered_plan_keeps_model_order_and_checks_both_paths():
    _, regions, moves = scene()
    pairs = pair.assignment(moves[::-1], ARMS, regions)
    arms = {k: dict(ee_pos=[0.2, y, 0.1], tilt_deg=0, gripper_ratio=0, ee_z_above_floor_m=0.1)
            for k, y in zip(ARMS, [-0.2, 0.2], strict=True)}
    marker = [0.2, 0, 0.003]

    async def read(region, part):
        assert part == 0.5
        if region.camera == "birdview":
            return marker
        return [0.2, -0.2 if region.camera.startswith("west") else 0.2, 0.04]

    plan, issue = await stacking.plan(pairs, arms, read)
    assert not issue and list(plan.picks) == ["east", "west"]
    marker[1] = 0.05
    assert (await stacking.plan(pairs, arms, read))[0] is not None
    marker[1] = -0.07
    assert (await stacking.plan(pairs, arms, read))[0] is None
    src, dest = pairs["west"]
    pairs["west"] = src, replace(dest, box=(9, 9, 50, 50))
    assert (await stacking.plan(pairs, arms, read))[1] == "stack needs one shared destination"


async def test_reacquire_support_requires_new_color_location_and_height():
    images, regions, moves = scene()
    src, _ = pair.assignment(moves, ARMS, regions)["west"]
    state = SimpleNamespace(images=images)
    current = [0.3, 0, 0.043]

    async def read(region, part):
        assert region.camera == "birdview"
        return current

    async def check():
        return await stacking.locate_support(src, [0.3, 0, 0.003], 0.04, state, read)

    assert await check() is None  # Empty marker.
    images["birdview"] = image("purple")
    assert await check() == current
    current[2] = 0.003
    assert await check() is None  # Same color at table height.
    current[:] = [0.3, 0.05, 0.043]
    assert await check() is None  # Moved outside the target.


async def test_small_support_retains_odd_pixel_center_in_full_overhead_view():
    frame = Image.new("RGB", (512, 512), "gray")
    ImageDraw.Draw(frame).rectangle((217, 244, 243, 270), fill="purple")
    buf = io.BytesIO()
    frame.save(buf, "PNG")
    state = SimpleNamespace(images={"birdview": base64.b64encode(buf.getvalue()).decode()})
    src = pair.Region("wrist", (0, 0, 45, 45), 212)

    async def read(region, part):
        patch = region.patch(part)
        assert (patch["y0"] + patch["y1"]) / 2 == 257
        return [0.21, 0.04, 0.043]

    support = await stacking.locate_support(src, [0.21, 0.04, 0.003], 0.04, state, read)
    assert support == [0.21, 0.04, 0.043]


async def test_depth_edges_and_in_hand_projection_measure_grasp_shift():
    images, regions, moves = scene()
    src, _ = pair.assignment(moves, ARMS, regions)["west"]
    pick = pair.Pick([0.25, 0, 0.10], [0.25, 0, 0.022], 0, 0.04)
    samples = iter(([0.234, 0, 0.04], [0.270, 0, 0.023], [0.25, 0.016, 0.10]))
    probes = []

    async def read(region, part):
        probes.append(region.patch(part))
        return next(samples)

    span = await stacking.measure_half_span(src, pick, read)
    assert span == pytest.approx(0.020)
    assert probes[1]["x1"] - probes[1]["x0"] == 2
    # After 90 degrees of yaw the gripper's longitudinal axis is world Y.
    s = math.sqrt(0.5)
    offset = await stacking.grasp_offset(src, images[src.camera], read, pick.start, [s, 0, 0, s], span)
    assert offset == pytest.approx(-0.004)
    assert await stacking.grasp_offset(src, None, read, pick.start, None, span) is None


async def test_stack_rejects_missing_rotation_capability_and_stale_pose():
    images, regions, moves = scene()
    pairs = pair.assignment(moves, ARMS, regions)
    limits = {arm: {"max_delta_pos_m": [0.05]*3} for arm in pairs}
    picks = {arm: pair.Pick([0.2, y, 0.10], [0.2, y, 0.022], 0, 0.04)
             for arm, y in zip(ARMS, (-0.2, 0.2), strict=True)}
    plan = stacking.Plan(picks, [0.2, 0, 0.003], None)
    state = SimpleNamespace(positions={k: p.start for k, p in picks.items()}, images=images, limits=limits)
    calls = []

    async def act(command, phase):
        calls.append(phase)
        return {"outcome": "completed", "arms": {}}, False

    assert await stacking.execute(pairs, plan, state, act, None, None) == (
        "stack requires bounded wrist rotation"
    )
    assert not calls
    for limit in limits.values():
        limit["max_delta_rot_rad"] = 0.35
    assert await stacking.execute(pairs, plan, state, act, None, None) == "missing wrist orientation"
    assert calls == ["descend"]


@pytest.mark.parametrize("failure", ["stationary", "occluded", "no_depth", "missing_grip",
                                     "moving_grip", "slip", "late_close"])
async def test_unsupported_lift_stops_both_hands_before_carry(failure):
    images, regions, moves = scene()
    picks = pair.assignment(moves, ARMS, regions)
    positions = {"west": [0.1, -0.2, 0.12], "east": [0.1, 0.2, 0.12]}
    proprio = {arm: dict(ee_pos=p, tilt_deg=0, gripper_ratio=0, ee_z_above_floor_m=p[2])
               for arm, p in positions.items()}

    async def depth(region, fraction):
        if region.camera == "birdview":
            return [0.1, 0.12 if fraction < 0.5 else -0.12, 0.003]
        if region.box[2] == 1:
            if failure == "no_depth":
                return None
            if failure != "stationary" or region.camera.startswith("west"):
                return state.positions[region.camera.split("_")[0]]
        return [0.1, -0.2 if region.camera.startswith("west") else 0.2, 0.04]

    plan, err = await pair.plan(picks, proprio, depth)
    assert not err
    assert plan["lower"]["west"][1] == -0.12
    limits = {k: {"max_delta_pos_m": [0.05]*3} for k in ARMS}
    state = SimpleNamespace(positions=positions, images=images, limits=limits)
    phases = []

    async def act(command, phase):
        phases.append(phase)
        state.positions = {k: [x+d for x, d in zip(p, command["arms"][k].get("delta_pos", [0]*3),
                                                   strict=True)] for k, p in state.positions.items()}
        feedback = {k: {"gripper_ratio": 0.5} for k in ARMS}
        if phase == "close":
            if failure == "missing_grip":
                feedback.pop("east")
            if failure == "moving_grip":
                feedback["east"]["gripper_ratio"] = 0.2 + 0.04 * phases.count("close")
            if failure == "late_close":
                feedback["east"]["gripper_ratio"] = min(0.5, 0.15 + 0.07 * phases.count("close"))
        if phase == "lift":
            if failure == "slip":
                feedback["east"]["gripper_ratio"] = 0.75
            if failure in ("late_close", "occluded"):
                images["east_eye_in_hand"] = image("gray")
        return {"outcome": "completed", "arms": feedback}, False

    expected = {
        "missing_grip": "empty or blocked grasp", "moving_grip": "grip did not settle",
        "no_depth": "grasp unconfirmed", "slip": "lift: unstable grip",
    }.get(failure, "lift unconfirmed")
    assert await pair.execute(picks, plan, state, act, lambda _: None, depth) == expected
    assert ("lift" in phases) == expected.startswith("lift")
    assert phases.count("close") == {"late_close": 6, "moving_grip": 9}.get(failure, 3)
    assert "transport" not in phases and "release" not in phases


@pytest.mark.parametrize("terminal_after,reading,expected", [
    (0, 0.08, "hands opened"), (2, 0.08, "hands opened"), (None, 0.08, "placement unconfirmed"),
    (1, None, "release unconfirmed"), (1, float("nan"), "release unconfirmed"),
    (1, 0.25, "release unconfirmed"),
])
async def test_release_settling_is_bounded_and_stops_at_termination(terminal_after, reading, expected):
    images, regions, moves = scene()
    picks = pair.assignment(moves, ARMS, regions)
    start = {arm: [0.0, y, 0.02] for arm, y in zip(ARMS, (-0.2, 0.2), strict=True)}
    lift = {arm: [*xyz[:2], 0.06] for arm, xyz in start.items()}
    # Even without a previous stall, arriving inside the target while
    # moving sideways must be followed by a brake before the hand opens.
    landing = {arm: [0.012, p[1], p[2]] for arm, p in start.items()}
    waypoints = {"align": start, "descend": start, "lift": lift, "transport": lift, "lower": landing}
    limits = {k: {"max_delta_pos_m": [0.05] * 3} for k in ARMS}
    state = SimpleNamespace(positions=start, images=images, limits=limits)
    phases = []
    stopped = False

    async def act(command, phase):
        nonlocal stopped
        assert not stopped
        phases.append(phase)
        if phase in waypoints:
            state.positions = waypoints[phase]
        if phase == "settle":
            assert command == {"arms": {arm: {} for arm in ARMS}}
        opened = phase in ("release", "settle")
        stopped = opened and phases.count("settle") == terminal_after
        arms = {arm: {"gripper_ratio": 0.08 if opened else 0.5} for arm in ARMS}
        if phase == "settle":
            arms["west"]["gripper_ratio"] = reading
        return {"outcome": "completed", "arms": arms}, stopped

    async def depth(region, fraction):
        return state.positions[region.camera.split("_")[0]]

    assert await pair.execute(picks, waypoints, state, act, lambda _: None, depth) == expected
    assert phases.count("lower") == 2
    assert phases.count("release") == 1
    assert phases.count("settle") == (4 if terminal_after is None else terminal_after)


@pytest.mark.parametrize("arrives", [True, False])
async def test_carry_checks_last_pose_without_extra_motion(arrives):
    arm = "west"
    goal = {arm: [0.1, 0.0, 0.08]}
    state = SimpleNamespace(positions={arm: [0.0, 0.0, 0.08]},
                            limits={arm: {"max_delta_pos_m": [0.05] * 3}})
    phases = []

    async def act(command, phase):
        phases.append(phase)
        if arrives and len(phases) == 13:
            state.positions = goal
        return {"outcome": "partial", "arms": {arm: {"gripper_ratio": 0.5}}}, phase == "lower"

    result = await pair.execute({arm: (None, None)}, {"transport": goal, "lower": {
        arm: [0.1, 0.0, 0.03]}}, state, act, None, None,
        schedule=(("place", (arm,)),), carrying={arm: 0.5})
    assert phases == ["transport"] * 13 + (["lower"] if arrives else [])
    if not arrives:
        assert "Remaining world XYZ offsets (m) {'west': [0.1, 0.0, 0.0]}" in result


def test_empty_wrist_keeps_one_arm_choices_without_synthesizing_a_source():
    from driver.dialogue import menus

    images, _, _ = scene()
    images["west_eye_in_hand"] = image("gray")
    assert pair.index_views(images, ARMS) == ({}, [])
    regions, blocks = pair.index_views(images, ARMS, allow_empty_wrist=True)
    assert len(blocks) == 6
    assert menus(ARMS, regions) == {
        "only B to A": [{"op": "pick", "arm": "east", "region": "B"},
                        {"op": "place", "arm": "east", "region": "A"}],
    }
