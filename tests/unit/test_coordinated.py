"""Two-arm assistance uses observed regions and never assumes a robot or a task."""

import base64
import io
from types import SimpleNamespace

import pytest
from PIL import Image, ImageDraw

from driver import coordinated as pair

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
    assert pair.supported_lift(images[src.camera], src.hue)
    assert not pair.supported_lift(images["east_eye_in_hand"], src.hue)
    point = [0.4, 0.3, 0.02]
    depth = dict(step=4, outcome="completed", center_3d=point, points=[{"xyz": point}] * 8)
    assert pair.measured_point(depth, 4) == point
    assert pair.measured_point(depth, 3) is None
    assert pair.measured_point(dict(depth, closest_on_robot=True), 4) is None
    assert pair.measured_point(dict(depth, center_3d=[0.4, 0.3, 0.07]), 4) is None


def test_each_arm_has_independent_limits_and_intersecting_paths_are_detected():
    targets = {"west": [0.8, -0.5, 1.0], "east": [0.1, 0.2, -0.6]}
    limits = {"west": {"max_delta_pos_m": [0.03]*3}, "east": {"max_delta_pos_m": [0.01]*3}}
    changes = pair.bounded_commands(dict.fromkeys(ARMS, [0]*3), targets, limits, 1, 0.02)["arms"]
    assert changes["west"]["delta_pos"] == [0.02, -0.02, 0.02]
    assert changes["east"]["delta_pos"] == [0.01, 0.01, -0.01]
    assert pair.separate(([0, -1], [0, 1]), ([0, 1], [0, -1])) == 0


async def test_unsupported_lift_stops_both_hands_before_carry():
    images, regions, moves = scene()
    picks = pair.assignment(moves, ARMS, regions)
    positions = {"west": [0.1, -0.2, 0.12], "east": [0.1, 0.2, 0.12]}
    proprio = {arm: dict(ee_pos=p, tilt_deg=0, gripper_ratio=0, ee_z_above_floor_m=p[2])
               for arm, p in positions.items()}

    async def depth(region, fraction):
        if region.camera == "birdview":
            return [0.1, 0.12 if fraction < 0.5 else -0.12, 0.003]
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
        return {"outcome": "completed", "arms": {k: {"gripper_ratio": 0.5} for k in ARMS}}, False

    images["east_eye_in_hand"] = image("gray")
    assert await pair.execute(picks, plan, state, act, lambda _: None) == "lift unconfirmed"
    assert "lift" in phases and "transport" not in phases and "release" not in phases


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
    waypoints = {"align": start, "descend": start, "lift": lift, "transport": lift, "lower": start}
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

    assert await pair.execute(picks, waypoints, state, act, lambda _: None) == expected
    assert phases.count("release") == 1
    assert phases.count("settle") == (4 if terminal_after is None else terminal_after)
