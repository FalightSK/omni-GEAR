"""Depth-free simulator smoke with reviewed RGB correspondences and empty approach corridors."""

import json
import math
import time
from pathlib import Path

import numpy as np
import pytest

from environments.registry import load_episode
from recording.events import EventEmitter
from session.rgb import ReviewedWorkspace, RGBControl
from session.session import Budgets, Session

pytestmark = pytest.mark.sim
CASES = json.loads((Path(__file__).resolve().parents[2] / "docs/evidence/rgb-m0/empty.json").read_bytes())


@pytest.mark.parametrize("env", ["libero", "t701"])
def test_virtual_camera_slide(env):
    case = SENSING[env]
    dual = env == "t701"
    b = load_episode(env, case["task"], case["seed"], init_state_index=case["state"],
                     rgb_only=True, limit_aware=dual, closed_loop=dual).backend
    try:
        s = Session(b, Budgets(8, 1000, 180), EventEmitter(), rgb_control=True)
        c = RGBControl(s, camera_slide=True)
        home = c.observe()
        original = {k: v.copy() for k, v in s.last_observation.frames.items()}
        baseline = home["camera_slide"]["calibration"]
        for camera, right, up in [("agentview", 80, 0), ("birdview", 0, -60)]:
            previous = c.frame
            shifted = c.observe(frame=previous, camera=camera, right_mm=right, up_mm=up)
            assert shifted["frame"] != previous and not s.model_actions_used
            assert shifted["camera_slide"]["step"] == home["camera_slide"]["step"]
            assert c.estimate_position(previous, [])["reason"] == "stale_frame"
            assert c.act(previous, {})["reason"] == "stale_frame"
            measurement = c.estimate_position(c.frame, [{"camera": camera, "pixel": [80, 80]}])
            assert measurement["kind"] == "relative"
            assert measurement["origin"] == pytest.approx(shifted["camera_slide"]["offset"]["pos"])
            old = baseline[camera]
            expected = (np.array(old["pos"]) + .001 * (right*np.array(old["image_right_world"])
                                                       + up*np.array(old["image_up_world"])))
            assert c.calibration[camera]["pos"] == pytest.approx(expected, abs=.0001)
            assert b.camera_parameters() == baseline
            for name, frame in s.last_observation.frames.items():
                changed = np.mean(np.any(frame != original[name], axis=2))
                print("SLIDE", env, camera, name, changed)
                assert changed > .02 if name == camera else changed == 0
            assert not b._last_depth
            assert c.observe()["camera_slide"]["offset"] is None
            assert np.array_equal(original[camera], s.last_observation.frames[camera])
    finally:
        b.close()


@pytest.mark.parametrize("case", range(10))
@pytest.mark.parametrize("env,task,state,front,top", [
    ("libero", "libero_goal/8", 24, [244, 357], [125, 163]),
    ("t701", "t701_sort_pads", 33, [321, 426], [322, 287]),
])
def test_rgb_views_and_empty_transfer(monkeypatch, env, task, state, front, top, case):
    offset = [mm/1000 for mm in CASES[env][case]]
    dual = env == "t701"
    b = load_episode(env, task, int(dual), init_state_index=state, rgb_only=True,
                     limit_aware=dual, closed_loop=dual)
    try:
        def forbidden(*a, **kw):
            pytest.fail("RGB control read hidden geometry or depth")

        for method in ("depth_query", "_ensure_depth_seg", "placement_snapshot"):
            if hasattr(b.backend, method):
                monkeypatch.setattr(b.backend, method, forbidden)
        session = Session(b.backend, Budgets(8, 1000, 180), EventEmitter(), rgb_control=True)
        control = RGBControl(session)
        data = control.observe()
        assert not b.observation_profile.depth
        assert not b.backend._last_depth
        points = [{"camera": "agentview", "pixel": front}, {"camera": "birdview", "pixel": top}]
        assert control.estimate_position(data["frame"], points[:1])["kind"] == "relative"
        m = control.estimate_position(data["frame"], points)
        assert m["kind"] == "metric"
        # Reviewed pad or plate center. Strictly offline, no measured point drives the motion.
        assert math.dist(m["xyz"], [.27, .105, .003] if dual else [.04, -.017, .91]) < .02
        start = data["arms"]["robot0"]["ee_pos"]
        goal = [float(a+b) for a, b in zip(start, offset, strict=True)]
        if dual and case == 1:
            # The elevated diagonal misses its IK target by 15.6 mm. No motion is authorized.
            elevated = [*goal[:2], goal[2] + .025]
            block = control.reach(data["frame"], "robot0", elevated, 6)
            assert block["reason"] == "reachability_unverified"
            assert session.model_actions_used == 0
        r = control.reach(data["frame"], "robot0", goal, 6)
        initial_q = data["arms"]["robot0"]["ee_quat_wxyz"]
        final_q = session.last_observation.proprio["arms"]["robot0"]["ee_quat_wxyz"]
        dot = abs(sum(a*b for a, b in zip(initial_q, final_q, strict=True)))
        angle = math.degrees(2*math.acos(min(1., dot / (math.hypot(*initial_q)*math.hypot(*final_q)))))
        error_mm = math.hypot(*r["residual_xyz"])*1000
        print("EMPTY", env, case, r["reason"], r["actions"], round(error_mm, 3), round(angle, 3),
              flush=True)
        assert r["reason"] == "arrived", r
        assert error_mm <= CASES["translation_mm"] and angle <= CASES["angle_deg"]
        assert 2 <= r["actions"] <= CASES["max_increments"]
        assert not r["contacts"]
        assert not b.backend._last_depth
    finally:
        b.backend.close()


def empty_volume(dual):
    # Offline fixture only. Independent of the requested endpoint. Restrict to the reviewed reset.
    low, high = (([.16, -.29, .035], [.32, -.05, .21]) if dual else
                 ([-.31, -.09, 1.04], [-.035, .11, 1.29]))
    return ReviewedWorkspace({
        "arm": "robot0", "camera": "agentview",
        "rgb_sha256": ("85e2bc209ecb34b52e1c2518d5928c0c02351637862927401cdd101695cc9835" if dual else
                       "70797ee7c2a011af701986b5d67df71f897dc4cbab29309a90a566d0f663a40a"),
        "low_m": low, "high_m": high, "margin_m": .06,
    })


SENSING = json.loads((Path(__file__).resolve().parents[2] / "docs/evidence/rgb-m0/sensing.json").read_bytes())


@pytest.mark.parametrize("env", ["libero", "t701"])
@pytest.mark.parametrize("condition", SENSING["conditions"])
@pytest.mark.parametrize("index", range(SENSING["samples"]))
def test_sensed_approach(env, condition, index, tmp_path):
    case = SENSING[env]
    dual = env == "t701"
    b = load_episode(env, case["task"], case["seed"], init_state_index=case["state"],
                     rgb_only=True, limit_aware=dual, closed_loop=dual).backend
    try:
        s = Session(b, Budgets(8, 1000, 180), EventEmitter(), rgb_control=True)
        c = RGBControl(s)
        frame = c.observe()["frame"]
        rng = np.random.default_rng(SENSING["seed"] + index)
        points = []
        for camera, xy in zip(("agentview", "birdview"), case["pixels"], strict=True):
            pixel = np.array(xy)
            if condition == "pixel":
                pixel += rng.integers(-1, 2, 2)
            elif condition == "calibration":
                shift = rng.normal(size=3)
                view = c.calibration[camera]
                view["pos"] = (view["pos"] + .003 * shift / np.linalg.norm(shift)).tolist()
            points.append({"camera": camera, "pixel": pixel.tolist()})
        if condition == "time":
            time.sleep((index + 1)*.005)
        m = c.estimate_position(frame, points)
        offset = (np.array(case["offset_mm"]) + index * np.array(case["step_mm"])) / 1000
        row = dict(env=env, case=index, condition=condition, outcome=m.get("reason"), views=len(points),
                   age_s=m["age_s"], success=False, increments=0)
        if m["kind"] == "metric":
            goal = (m["xyz"] + offset).tolist()
            receipt = c.reach(frame, "robot0", goal, 6)
            # Independent reference enters evaluation only, after execution.
            error = math.dist(receipt["actual_xyz"], case["reference_m"] + offset) * 1000
            row.update(outcome=receipt["reason"], increments=receipt["actions"],
                       localization_mm=round(math.dist(m["xyz"], case["reference_m"])*1000, 3),
                       tracking_mm=round(math.hypot(*receipt["residual_xyz"])*1000, 3),
                       approach_mm=round(error, 3),
                       success=receipt["reason"] == "arrived" and error <= SENSING["success_mm"])
            assert not receipt["contacts"]
        (tmp_path / "approach.json").write_text(json.dumps(row))
        print("APPROACH", json.dumps(row), flush=True)
        assert not b._last_depth
        assert row["success"], row
    finally:
        b.close()


@pytest.mark.parametrize("env", ["libero", "t701"])
def test_rgb_negative_matrix(env):
    """Offline fault injection on a real reset. Require specific denials and no accepted motions."""
    case = SENSING[env]
    dual = env == "t701"
    b = load_episode(env, case["task"], case["seed"], init_state_index=case["state"],
                     rgb_only=True, limit_aware=dual, closed_loop=dual).backend
    try:
        s = Session(b, Budgets(8, 1000, 180), EventEmitter(), rgb_control=True)
        c = RGBControl(s, empty_volume(dual))
        meta = c.observe()
        frame = meta["frame"]
        points = [dict(camera=k, pixel=v) for k, v in
                  zip(("agentview", "birdview"), case["pixels"], strict=True)]
        start = meta["arms"]["robot0"]["ee_pos"]
        target = [float(v) for v in start]
        target[0] += .01
        assert c.estimate_position(frame, points)["kind"] == "metric"
        assert c.free_volume("robot0", s.last_observation).contains(target)

        def check(label, result, reason):
            assert result.get("reason") == reason, result
            assert result.get("xyz") is None
            assert s.model_actions_used == 0 and not s.native_steps_used
            print("NEGATIVE", env, label, reason, s.model_actions_used)

        check("stale", c.reach(frame-1, "robot0", target, 2), "stale_frame")
        check("weak_parallax", c.estimate_position(frame, [points[0]] * 2), "weak_parallax")
        check("unknown_height", c.estimate_position(frame, points[:1]), "single_ray")
        invalid = c.estimate_position(frame, [dict(camera="missing", pixel=[0, 0])])
        check("missing", invalid, "invalid_camera_or_point")
        c.calibration["agentview"]["fovy_deg"] *= 1.2
        check("scale_bias", c.estimate_position(frame, points), "calibration_changed")
        c.observe()
        for label in ("moving", "occluded"):
            obs = s.last_observation
            pixels = obs.frames["agentview"]
            obs.frames["agentview"] = np.roll(pixels, 10, axis=0) if label == "moving" else pixels*0
            c.free_volume = empty_volume(dual)
            check(label, c.reach(frame, "robot0", target, 2), "clearance_unverified")
            obs.frames["agentview"] = pixels
        c.free_volume = empty_volume(dual)
        blocked = list(target)
        blocked[2] -= .15
        check("blocked", c.reach(frame, "robot0", blocked, 2), "clearance_unverified")
        far = [2., 2., 2.]
        assert s.check_reachability("robot0", far).get("reachable") is not True
        check("unreachable", c.reach(frame, "robot0", far, 2), "clearance_unverified")
        s.deadline_monotonic = 0
        check("expired", c.reach(frame, "robot0", target, 2), "episode_ended")
    finally:
        b.close()
