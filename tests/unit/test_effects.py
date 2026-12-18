"""Counterfactual effect checks using only arm telemetry and measured patches."""

import pytest

from driver.effects import EffectCheck
from driver.grounding import Grounding

pytestmark = pytest.mark.unit


def point(z, label="target", agreement="overlap"):
    return {"xyz": [0, 0, z], "radius_m": 0.003, "agreement": agreement, "hypothesis": label}


def start(intent="transport"):
    check = EffectCheck()
    ground = Grounding(positions={"right": [0, 0, 0.3], "left": [0.4, 0, 0.4]})
    check.select(intent, "right", point(0.28), ground)
    return check


def move(check, ratio=0.4, grip=1, dz=0.03):
    cmd = {"delta_pos": [0, 0, dz]}
    if grip is not None:
        cmd["gripper"] = grip
    feedback = {"arms": {"right": {"ee_pos": [0, 0, 0.3 + dz], "gripper_ratio": ratio}}}
    check.motion({"right": cmd}, {"right": [0, 0, 0.3]}, feedback)


def test_contact_needs_new_cross_view_evidence():
    check = start()
    move(check)
    assert check.check(point(0.31), 0) == "awaiting_observation"
    assert check.check(point(0.31, "distractor"), 1) == "awaiting_observation"
    assert check.check(point(0.31, agreement="single_view"), 1) == "uncertain"
    assert check.check(point(0.31), 1) == "motion_supported"
    move(check, grip=0)
    assert check.state == "released_unverified" and not check.held


def test_accidental_contact_and_ambiguous_motion():
    check = start()
    move(check)
    assert check.check(point(0.28), 1) == "source_stationary"
    assert check.check(point(0.31, agreement="conflict"), 1) == "uncertain"
    assert check.check(point(0.25), 1) == "uncertain"
    move(check, ratio=1)
    assert check.state == "slipped"
    assert check.check(point(0.31), 2) == "slipped"


def test_empty_closure():
    check = start()
    move(check, ratio=0.99)
    assert check.state == "empty" and not check.held


def test_other_arm_release_preserves_verified_hold():
    check = start()
    move(check)
    assert check.check(point(0.31), 1) == "motion_supported"
    check.motion(
        {"left": {"gripper": 0, "delta_pos": [0.02, 0, 0]}},
        {"right": [0, 0, 0.33], "left": [0.4, 0, 0.4]},
        {
            "arms": {
                "right": {"ee_pos": [0, 0, 0.33], "gripper_ratio": 0.4},
                "left": {"ee_pos": [0.42, 0, 0.4], "gripper_ratio": 0.0},
            }
        },
    )
    assert check.arm == "right" and check.held and check.verified
    assert check.state == "motion_supported"


@pytest.mark.parametrize("intent", ["push", "pull"])
def test_contact_motion_does_not_require_lifting(intent):
    check = start(intent)
    check.motion(
        {"right": {"delta_pos": [0.04, 0, 0]}},
        {"right": [0, 0, 0.3]},
        {"arms": {"right": {"ee_pos": [0.04, 0, 0.3]}}},
    )
    assert check.check({**point(0.28), "xyz": [0.02, 0, 0.28]}, 1) == "source_displaced"
    assert not check.held


def wrist_frame(background, texture=1):
    import base64
    import io

    import numpy as np
    from PIL import Image

    image = np.full((128, 128), background, dtype=np.uint8)
    image[48:96, 48:96] = np.random.default_rng(texture).integers(0, 256, (48, 48), dtype=np.uint8)
    buf = io.BytesIO()
    Image.fromarray(image).save(buf, format="PNG")
    return base64.b64encode(buf.getvalue()).decode()


def wrist_lift(image, ratio=0.52, dz=0.03):
    check = start()
    for offset, aperture, frame in [(0, 0.5, wrist_frame(10)), (dz, ratio, image)]:
        check.motion(
            {"right": {"gripper": 1, "delta_pos": [0, 0, offset]}},
            {"right": [0, 0, 0.3]},
            {
                "arms": {"right": {"ee_pos": [0, 0, 0.3 + offset], "gripper_ratio": aperture}},
                "observation": {"cameras_b64": {"right_eye_in_hand": frame}},
            },
        )
    return check


def test_wrist_evidence_supports_carry_until_contradicted():
    check = wrist_lift(wrist_frame(100))
    assert check.carry_supported and not check.verified
    assert check.check(point(0.28), 1) == "source_stationary"
    assert not check.carry_supported
    check = wrist_lift(wrist_frame(100))
    move(check, ratio=1)
    assert check.state == "slipped" and not check.carry_supported
    check = wrist_lift(wrist_frame(100))
    move(check, ratio=0.7)
    assert check.state == "uncertain" and not check.carry_supported
    check = wrist_lift(wrist_frame(100))
    move(check, grip=0)
    assert check.state == "released_unverified" and not check.carry_supported


def test_lift_needs_motion_stable_aperture_and_relative_image_evidence():
    assert not wrist_lift(wrist_frame(10)).carry_supported
    assert not wrist_lift(wrist_frame(100, texture=2)).carry_supported
    assert not wrist_lift(wrist_frame(100), ratio=0.7).carry_supported
    assert not wrist_lift(wrist_frame(100), dz=0.003).carry_supported
    assert not wrist_lift(None).carry_supported
    assert not wrist_lift("invalid").carry_supported


def test_lift_allows_small_texture_rotation_but_rejects_large_slip():
    import numpy as np

    from driver.effects import _wrist_supports_lift

    before = np.zeros((128, 128))
    before[48:96, 32:96] = np.random.default_rng(11).uniform(0, 255, (48, 64))
    after = np.full_like(before, 100)
    for y in (48, 64, 80):
        shift = (y - 64) // 8
        after[y : y + 16, 32 + shift : 96 + shift] = before[y : y + 16, 32:96]
    assert _wrist_supports_lift(before, after)
    assert not _wrist_supports_lift(before, np.roll(after, 12, axis=1))


def test_silhouette_needs_relative_motion_and_color_agreement():
    import numpy as np

    from driver.effects import _stable_silhouette

    before = np.zeros((128, 128, 3))
    before[70:94, 52:76, 1] = 150
    after = before.copy()
    after[:60, :20] = 100
    assert _stable_silhouette(before, after)
    assert not _stable_silhouette(before, before)
    assert not _stable_silhouette(before, np.roll(after, 6, axis=1))
    assert not _stable_silhouette(before, after[:, :, [1, 0, 2]])


def test_low_texture_background_requires_metric_evidence_of_lift():
    from driver.effects import wrist_probe

    region = wrist_probe(wrist_frame(10))
    assert region is not None and wrist_probe("broken") is None

    def reading(z, step):
        p = [0, 0, z]
        return dict(camera="right_eye_in_hand", step=step, region=region, center_3d=p,
                    points=[{"xyz": [dx * 0.001, dy * 0.001, z]} for dx in range(3) for dy in range(3)])

    before, after = reading(0.28, 2), reading(0.31, 3)
    for contrary in (reading(0.28, 3), reading(0.35, 3), reading(0.31, 2),
                     dict(after, center_on_robot=True), dict(after, closest_on_robot=True),
                     dict(after, camera="left_eye_in_hand"), dict(after, region={}), dict(after, points=[]),
                     dict(after, points=[after["points"][0]] * 8), dict(after, points=None)):
        check = wrist_lift(wrist_frame(10))
        assert not check.check_lift_depth(before, contrary, 0.52)
        assert not check.carry_supported
    check = wrist_lift(wrist_frame(10))
    assert check.can_resample_lift(0.61, after)
    assert not check.can_resample_lift(0.42, after)
    assert check.can_resample_lift(0.42, after, partial_rise=True)
    assert not check.can_resample_lift(0.32, after, partial_rise=True)
    assert not check.can_resample_lift(0.42, dict(after, center_on_robot=True), partial_rise=True)
    assert not check.carry_supported
    for ratio, surface in ((0.50, after), (0.69, after), (0.61, dict(after, center_on_robot=True)),
                           (0.61, dict(after, camera="left_eye_in_hand")), (0.61, reading(0.18, 3))):
        assert not check.can_resample_lift(ratio, surface)
    assert not check.carry_supported
    assert not check.check_lift_depth(before, after, 0.8)
    assert not check.check_lift_depth(before, after, 0.39)
    assert not check.check_lift_depth(before, reading(0.28, 3), 0.61)
    assert not check.check_lift_depth(before, reading(0.36, 3), 0.61)
    assert not check.check_lift_depth(before, after, 0.42)
    assert not check.check_lift_depth(before, after, 0.38, settling_rim=True)
    assert not check.check_lift_depth(before, reading(0.28, 3), 0.42, settling_rim=True)
    assert check.check_lift_depth(before, reading(0.295, 3), 0.42, settling_rim=True) == "partial"
    assert not check.carry_supported
    assert check.check_lift_depth(before, after, 0.61) == "partial"
    assert not check.carry_supported
    assert check.check_lift_depth(before, reading(0.294, 3), 0.52) == "partial"
    assert not check.carry_supported
    assert check.check_lift_depth(before, after, 0.52) == "lift_supported"
    assert check.carry_supported and not check.verified
    move(check, ratio=1)
    assert not check.carry_supported


@pytest.mark.parametrize("adaptive", [False, True])
@pytest.mark.parametrize("result", ["moving", "stationary", "lost", "on_gripper", "low_budget"])
async def test_carry_recheck_is_one_vertical_motion_and_needs_new_depth(monkeypatch, result, adaptive):
    from driver import llm_agent as driver
    from driver.adaptive import State

    check = wrist_lift(wrist_frame(100))
    assert check.carry_supported
    move(check, ratio=0.64)
    assert check.state == "uncertain"
    ctx = driver._DriverContext(None, [], lambda _: None, effect=check, current_ee_pos=[0, 0, 0.33])
    ctx.adaptive = State(float("inf")) if adaptive else None
    ctx.assisted = not adaptive
    ctx.recovery.depth_left, ctx.recovery.remaining = 2, (4 if result == "low_budget" else 6)
    ctx.holding_likely, ctx.current_gripper_ratio = True, 0.64
    ctx.grounding.images["right_eye_in_hand"] = wrist_frame(100)
    actions = []

    async def depth(ctx, camera, patch):
        z = 0.31 if not actions or result == "stationary" else 0.34
        return dict(camera=camera, step=3+len(actions), region=patch, center_3d=[0, 0, z],
                    closest_on_robot=result == "on_gripper",
                    points=[{"xyz": [0.001*i, 0, z]} for i in range(7)])

    async def act(ctx, args):
        actions.append(args["arms"]["right"]["delta_pos"])
        ctx.current_gripper_ratio = 1 if result == "lost" else 0.65
        move(check, ratio=ctx.current_gripper_ratio, dz=0.06)
        return {"outcome": "partial"}, False

    monkeypatch.setattr(driver, "_depth_sample", depth)
    monkeypatch.setattr(driver, "_step_mcp_act", act)
    for _ in range(2):
        _, done = await driver._recheck_carry(ctx)
        assert not done
    assert check.carry_supported == (result == "moving")
    if adaptive:
        assert (("right", "grip") in ctx.adaptive.monitor.latest) == (result == "moving")
    assert not check.verified
    assert actions == ([] if result in ("low_budget", "on_gripper") else [[0, 0, 0.03]])
