import asyncio
import hashlib
import math
from types import SimpleNamespace

import numpy as np
import pytest

from control.geometry import estimate
from environments.backend import ConfigError
from environments.camera_slide import render_slide
from environments.registry import load_episode
from recording.events import EventEmitter
from server.mcp_server import build_mcp
from server.rgb_mcp import build_rgb_mcp
from session.rgb import FreeVolume, ReviewedWorkspace, RGBControl
from session.session import Budgets, Session

pytestmark = pytest.mark.unit

CAM = dict(pos=[0, 0, 1], image_right_world=[1, 0, 0], image_up_world=[0, 1, 0],
           width=201, height=201, fovy_deg=90)
VIEWS = {"left": CAM, "right": dict(CAM, pos=[.4, 0, 1])}
PAIR = [{"camera": "left", "pixel": [100, 100]}, {"camera": "right", "pixel": [60, 100]}]


def volume(arm, obs):
    return FreeVolume((-1., -1., .06), (1., 1., 1.), obs.step, arm)


def make(limit=6):
    bundle = load_episode("mock", "mock_pick_place", 0, rgb_only=True)
    backend = bundle.backend
    backend.camera_parameters = lambda: VIEWS
    backend.depth_query = lambda *a, **kw: pytest.fail("unexpected depth access")
    session = Session(backend, Budgets(limit, 80, 60), EventEmitter(), rgb_control=True)
    return RGBControl(session, volume)


def test_rgb_only_registry():
    with pytest.raises(ConfigError):
        load_episode("mock", "mock_pick_place", 0, rgb_only=True, depth_images=True)
    b = load_episode("mock", "mock_pick_place", 0)
    with pytest.raises(ValueError):
        Session(b.backend, Budgets(5, 80, 60), EventEmitter(), rgb_control=True)


def test_wrist_adjustment_uses_current_rotation_and_charges_one_action():
    s = make().session
    camera = dict(CAM, image_right_world=[0, 1, 0], image_up_world=[-1, 0, 0])
    s.backend.camera_parameters = lambda: {"robot0_eye_in_hand": camera}
    c = RGBControl(s, wrist_view=True)
    obs = c.observe()
    cmd = {"robot0": {"wrist_mm": [12, -5]}}
    out = c.act(obs["frame"], cmd)
    assert out["inspection"]["requested_world_delta_m"] == pytest.approx([.005, .012, 0])
    assert c.act(obs["frame"], cmd)["reason"] == "stale_frame"
    assert s.model_actions_used == 1
    tools = asyncio.run(build_rgb_mcp(s, wrist_view=True).list_tools())
    assert "wrist_mm" in next(t.description for t in tools if t.name == "act")


def test_wrist_no_motion_on_bad_request_or_missing_sensor():
    s = make().session
    c = RGBControl(s, wrist_view=True)
    frame = c.observe()["frame"]
    for xy in ([21, 0], [20, 1], [0, 0], [None, 2], [float("nan"), 4], [1]):
        assert c.act(frame, {"robot0": {"wrist_mm": xy}})["reason"] == "invalid_wrist_offset"
    assert c.act(frame, {"robot0": {"wrist_mm": [5, 0]}})["reason"] == "wrist_calibration_unavailable"
    reply = c.act(frame, {"robot0": {"wrist_mm": [5, 0], "gripper": 0}})
    assert reply["reason"] == "invalid_inspection_request"
    assert s.model_actions_used == 0


def test_slide_restores_camera_on_render_error():
    data = SimpleNamespace(cam_xpos=np.zeros((1, 3)), cam_xmat=np.eye(3).reshape(1, 9))

    def fail():
        assert data.cam_xpos[0] == pytest.approx([.08, -.02, 0])
        raise RuntimeError("render failed")

    with pytest.raises(RuntimeError):
        render_slide(data, 0, 80, -20, fail)
    assert not data.cam_xpos.any()


def test_slide_opt_in_limits_and_mcp_schema():
    fixed = make()
    assert fixed.observe(camera="agentview", right_mm=10)["reason"] == "camera_fixed"
    s = fixed.session
    s.backend.render_camera_slide = lambda *args: pytest.fail("invalid slide reached renderer")
    s.backend.camera_parameters = lambda: {"agentview": CAM}
    with pytest.raises(ValueError):
        RGBControl(s, volume, camera_slide=True)
    c = RGBControl(s, camera_slide=True)
    frame = c.observe()["frame"]
    for camera, right, up in [("agentview", 90, 90), ("agentview", 5, 0), ("other", 50, 0)]:
        reply = c.observe(frame=frame, camera=camera, right_mm=right, up_mm=up)
        assert reply["reason"] == "invalid_camera_slide"
    c.slide_count = 4
    assert c.observe(frame=frame, camera="agentview", up_mm=20)["reason"] == "camera_slide_limit"
    for enabled in (True, False):
        tools = asyncio.run(build_rgb_mcp(s, camera_slide=enabled).list_tools())
        schema = next(t.inputSchema for t in tools if t.name == "observe")
        assert ("right_mm" in schema["properties"]) == enabled
        assert len(tools) == 5


def test_allowlist():
    c = make()
    server = build_mcp(c.session)
    assert {t.name for t in asyncio.run(server.list_tools())} == {
        "act", "observe", "reach", "estimate_position", "finish"}
    data = c.observe()
    assert data["capabilities"]["protocol_version"] == "pai-control-v2"
    assert c.session.handshake_payload()["observation_profile"]["depth"] is False
    assert c.estimate_position(data["frame"], PAIR)["xyz"] == pytest.approx([0, 0, -.005])
    assert c.estimate_position(data["frame"], PAIR[:1])["kind"] == "relative"
    assert c.estimate_position(data["frame"]+1, PAIR)["reason"] == "stale_frame"


def test_direct_condition_has_no_reach():
    server = build_rgb_mcp(make().session, direct_only=True)
    assert {t.name for t in asyncio.run(server.list_tools())} == {
        "act", "observe", "estimate_position", "finish"}
    with pytest.raises(ValueError):
        build_rgb_mcp(make().session, volume, direct_only=True)


def test_camera_change_invalidates_both_depth_free_geometry_and_reach():
    c = make()
    args = target(c)
    c.calibration = {**VIEWS, "right": dict(VIEWS["right"], pos=[.41, 0, 1])}
    assert c.estimate_position(args[0], PAIR)["kind"] == "unavailable"
    assert c.reach(*args)["reason"] == "calibration_changed"
    assert c.session.model_actions_used == 0


@pytest.mark.parametrize("pixel", [[-1, 50], [100, 100], [60, 80], [140, 100], [None, 0], [True, 0]])
def test_ambiguous_or_invalid(pixel):
    result = estimate(VIEWS, [PAIR[0], {"camera": "right", "pixel": pixel}])
    assert result["kind"] != "metric" and result["xyz"] is None


def target(c):
    obs = c.observe()
    xyz = list(obs["arms"]["robot0"]["ee_pos"])
    xyz[0] += .12
    return obs["frame"], "robot0", xyz, 4


def test_reach_and_stale():
    c = make()
    c.free_volume = None
    args = target(c)
    result = c.reach(*args)
    assert result["reason"] == "arrived" and result["actions"] == 3
    assert c.session.model_actions_used == 3
    assert result["arms"]["robot0"]["gripper_ratio"] == 0
    assert c.reach(*args)["reason"] == "stale_frame"
    assert c.act(args[0], {})["reason"] == "stale_frame"


def test_reach_without_clearance_and_ik():
    c = make()
    args = target(c)
    c.free_volume = None
    c.session.backend.supports_reachability = True
    c.session.backend.check_reachability = lambda *_: {"reachable": None}
    assert c.reach(*args)["reason"] == "reachability_unverified"
    assert c.session.model_actions_used == 0


@pytest.mark.parametrize("stop", ["contact_changed", "insufficient_progress", "action_limit",
                                  "clearance_unverified"])
def test_interruption(stop):
    c = make(limit=1 if stop == "action_limit" else 6)
    args = target(c)
    initial = c.session.last_observation
    move = c._move

    def interrupt(arms):
        result = move(arms)
        if stop == "contact_changed":
            result["during"] = ["finger"]
        if stop == "insufficient_progress":
            c.session.last_observation.proprio["arms"] = initial.proprio["arms"]
        if stop == "clearance_unverified":
            c.free_volume = lambda arm, obs: volume(arm, initial)
        return result
    c._move = interrupt
    assert c.reach(*args)["reason"] == stop
    assert c.session.model_actions_used == 1


def test_nonfinite_rejected_and_expiry():
    c = make()
    args = target(c)
    args[2][0] = math.nan
    assert c.reach(*args)["reason"] == "invalid_request"
    c.session.deadline_monotonic = 0
    assert c.reach(*args)["reason"] == "episode_ended"
    assert not c.session.model_actions_used


@pytest.mark.parametrize("change", ["wrong_image", "arm", "contact", "missing", "direct", "outside"])
def test_reviewed_volume_rejections(change):
    c = make()
    args = target(c)
    obs = c.session.last_observation
    digest = hashlib.sha256(obs.frames["third_person"].tobytes()).hexdigest()
    c.free_volume = ReviewedWorkspace({
        "arm": "robot1" if change == "arm" else "robot0", "camera": "third_person",
        "rgb_sha256": "0"*64 if change == "wrong_image" else digest,
        "low_m": [-.2, -.2, .2], "high_m": [.2, .2, .4], "margin_m": .05,
    })
    if change == "contact":
        obs.proprio["touching"] = [{"part": "finger"}]
    elif change == "missing":
        del obs.proprio["touching"]
    elif change == "direct":
        c.act(args[0], {"robot0": {"delta_pos": [0., 0., 0.]}})
        args = target(c)
    elif change == "outside":
        args[2][0] = .16
    assert c.reach(*args)["reason"] == "clearance_unverified"
    assert c.session.model_actions_used == int(change == "direct")


def test_output_hides_contact_identity_and_coordinates():
    c = make()
    meta = c._snapshot({"step": 1, "frame": "world", "proprio": {
        "arms": {}, "touching": [{"part": "finger", "other": "secret", "point": [1, 2, 3]}]}})
    assert meta["contacts"] == ["finger"]
    assert "secret" not in str(meta) and "point" not in str(meta)


@pytest.mark.parametrize("loss", [False, True])
def test_loaded_reach_tracks_sensors_not_point_counts(loss):
    c = make()
    args = target(c)
    pads = [{"part": "left"}, {"part": "right"}]
    c.session.last_observation.proprio["touching"] = pads + pads
    move = c._move

    def change(arms):
        result = move(arms)
        c.session.last_observation.proprio["touching"] = pads[:1] if loss else pads
        return result

    c._move = change
    result = c.reach(*args)
    assert result["reason"] == ("contact_changed" if loss else "arrived")
    assert result["actions"] == (1 if loss else 3)


def test_vertical_gap_preserves_uncertainty_and_rejects_stale_queries():
    c = make()
    frame = c.observe()["frame"]
    arm = c.session.last_observation.proprio["arms"]["robot0"]
    arm["ee_z_above_floor_m"] = .106
    def query(height):
        return c.estimate_height(frame, "robot0", "wrist", height)

    assert query([25, 45])["gap_mm"] == [61, 81]
    assert query([100, 125])["gap_mm"] == [-19, 6]
    assert query([120, 145])["gap_mm"] == [-39, -14]
    assert query(None)["gap_mm"] is None
    for invalid in ([10], [25, 10], [0, float("nan")]):
        assert query(invalid)["kind"] == "unavailable"
    assert c.estimate_height(frame, "robot0", "agentview")["kind"] == "unavailable"
    assert c.estimate_height(frame+1, "robot0", "wrist")["reason"] == "stale_frame"
    arm.pop("ee_z_above_floor_m")
    assert query([0, 10])["reason"] == "missing_surface_reference"
    assert c.session.model_actions_used == 0
    c.session.counts["rgb_measurements"] = 24
    assert query(None)["reason"] == "query_limit"


def test_camera_xy_tracks_rotation_and_rejects_ambiguous_directions():
    from control.geometry import image_xy

    assert image_xy(CAM) == "+X right -X left, +Y up -Y down"
    rotated = dict(CAM, image_right_world=[0, 1, 0], image_up_world=[-1, 0, 0])
    assert image_xy(rotated) == "+X down -X up, +Y right -Y left"
    assert image_xy(dict(CAM, image_up_world=[0, 0, 1])) == "+X right -X left, ±Y unclear"
    assert image_xy(dict(CAM, image_up_world=[1, 0, 0])) == "unknown"
    assert image_xy(None) == "unknown"
    control = make()
    name = "wrist"
    original = control.session.observe
    control.session.observe = lambda: {**original(), "cameras_b64": {name: "mock"}}
    control.session.backend.camera_parameters = lambda: {name: CAM}
    assert control.observe()["image_xy"][name] == image_xy(CAM)
    control.session.backend.camera_parameters = lambda: {name: rotated}
    assert control.observe()["image_xy"][name] == image_xy(rotated)
