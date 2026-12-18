"""Isaac Sim (ROS 2) backend logic against a fake ROS client, fake kinematics and a fake layout.

No rclpy, Isaac Sim or GPT-Gear-IsaacSim checkout is needed; one contract test checks the real
layout module when that workspace is present.
"""

from __future__ import annotations

import math
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from environments.backend import ArmTarget, ConfigError
from environments.isaacsim import backend as isb
from environments.isaacsim.backend import IsaacSimRosBackend
from environments.registry import _task_cameras, load_episode

pytestmark = pytest.mark.unit

ARMS = ("left", "right")
ARM_JOINTS = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll")
CAMERAS = {
    "scene_camera": ("scene_camera", "scene_camera"),
    "left_wrist_camera": ("left_arm", "left_arm_camera_link"),
    "right_wrist_camera": ("right_arm", "right_arm_camera_link"),
}
OPEN = {"left_finger": -0.25, "right_finger": 0.25}
CLOSED = {"left_finger": 0.17, "right_finger": -0.17}


def _joint_names(arm):
    return [f"{arm}_arm_{n}" for n in ARM_JOINTS]


def _finger_names(arm):
    return [f"{arm}_arm_left_finger", f"{arm}_arm_right_finger"]


def _stacked(poses):
    red, blue = poses["red"], poses["blue"]
    near = abs(red[0] - blue[0]) < 0.02 and abs(red[1] - blue[1]) < 0.02
    return near and abs(red[2] - blue[2] - 0.04) < 0.012


FAKE_LAYOUT = SimpleNamespace(
    ARMS=ARMS,
    ARM_JOINTS=ARM_JOINTS,
    CAMERAS=CAMERAS,
    TASKS={"gptgear_stackbox": "Stack red on blue ({arm}).", "gptgear_boxinbox": "Boxes into tray ({arm})."},
    TASK_SCENE={"gptgear_stackbox": "stack", "gptgear_boxinbox": "boxinbox"},
    sample_layout=lambda seed, scene: {"arm": "right", "placement": "front"},
    instruction=lambda task, arm: f"{task} with {arm}",
    joint_names=_joint_names,
    finger_names=_finger_names,
    GRIPPER_OPEN=OPEN,
    GRIPPER_CLOSED=CLOSED,
    TABLE_Z_BASE=-0.01,
    SHOULDER_PIVOTS={"left": (0.175, -0.02), "right": (-0.175, -0.02)},
    task_success=lambda scene, poses: _stacked(poses),
    SCENE_CAMERA_EYE=(0.0, -0.8, 0.38),
    SCENE_CAMERA_TARGET=(0.0, -0.3, 0.0),
    look_at_quat_gl=lambda eye, target: (1.0, 0.0, 0.0, 0.0),
)


class FakeKinematics:
    """TCP position = the first three arm joints; identity orientation; reach limited to |p| < 1."""

    def tcp_transform(self, arm, q):
        t = np.eye(4)
        t[:3, 3] = np.asarray(q, float)[:3]
        return t

    def camera_link_transform(self, arm, q):
        return self.tcp_transform(arm, q)

    def ik(self, arm, target, q0, rot_weight=0.3):
        q = np.array(q0, float)
        q[:3] = target[:3, 3]
        err = 0.0 if np.linalg.norm(q[:3]) < 1.0 else 0.5
        if rot_weight < 0.1 and np.linalg.norm(q[:3]) < 1.5:
            err = 0.0  # position-first solves reach a little farther
        return q, err, 0.0

    def limits(self, arm):
        return np.full(5, -10.0), np.full(5, 10.0)


class FakeClient:
    namespace = "/omnitec_bot"

    def __init__(self, scene="stack"):
        self.scene = scene
        self.resets: list[int] = []
        self.commands: list[dict[str, float]] = []
        self.closed = 0
        self.joints = {}
        for arm, x in (("left", 0.1), ("right", -0.1)):
            self.joints.update(zip(_joint_names(arm), (x, -0.3, 0.1, 0.0, 0.0), strict=True))
            lf, rf = _finger_names(arm)
            self.joints[lf], self.joints[rf] = OPEN["left_finger"], OPEN["right_finger"]
        self.poses = {
            "red": np.array([0.0, -0.35, 0.01, 1, 0, 0, 0.0]),
            "blue": np.array([0.0, -0.42, 0.01, 1, 0, 0, 0.0]),
        }

    def wait_ready(self, timeout):
        pass

    def reset(self, seed):
        self.resets.append(seed)

    def sim_time(self):
        return None

    def joint_positions(self):
        return dict(self.joints)

    def fresh_images(self, after):
        return {c: np.full((64, 64, 3), 7, np.uint8) for c in CAMERAS}

    def object_poses(self):
        return {k: v.copy() for k, v in self.poses.items()}

    def camera_info(self, cam):
        return np.array([[50.0, 0, 32], [0, 50.0, 32], [0, 0, 1]]), (64, 64)

    def command(self, targets):
        self.commands.append(dict(targets))
        self.joints.update(targets)

    def wait_settled(self, targets, timeout):
        return True

    def close(self):
        self.closed += 1


def _profiles(cameras=("scene_camera", "left_wrist_camera", "right_wrist_camera")):
    from control.profiles import control_profile_from_config, observation_profile_from_config

    arm = {"max_delta_pos_m": [0.03] * 3, "gripper": {"mode": "ratio", "tolerance": 0.1}}
    cp = control_profile_from_config({"arms": {"left": arm, "right": arm}})
    op = observation_profile_from_config(
        {"cameras": [{"name": c, "width": 32, "height": 32} for c in cameras], "frame": "robot_base"}
    )
    return cp, op


def _backend(client=None, task="gptgear_stackbox", horizon=10, **kw):
    cp, op = _profiles(**kw)
    return IsaacSimRosBackend(
        layout=FAKE_LAYOUT,
        kinematics=FakeKinematics(),
        client=client or FakeClient(),
        control_profile=cp,
        observation_profile=op,
        task_cfg={"task": "isaacsim_stackbox", "layout_task": task},
        seed=3,
        horizon=horizon,
        success_settle_s=0.0,
        reset_settle_s=0.0,
    )


def _target(backend, arm, dpos=(0.0, 0.0, 0.0), gripper=None):
    p = backend.observe().proprio["arms"][arm]
    return ArmTarget(arm, tuple(np.add(p["ee_pos"], dpos)), tuple(p["ee_quat_wxyz"]), gripper)


def test_init_resets_with_seed_and_identity():
    client = FakeClient()
    b = _backend(client)
    assert client.resets == [3]
    assert b.identity["task"] == "isaacsim_stackbox"
    assert b.identity["task_name"] == "gptgear_stackbox with right"
    assert b.status()["active_arm"] == "right"


def test_wrong_scene_rejected():
    with pytest.raises(ConfigError, match="--scene stack"):
        _backend(FakeClient(scene="boxinbox"))


def test_unknown_layout_task_rejected():
    with pytest.raises(ConfigError, match="layout_task"):
        _backend(task="nope")


def test_observe_frames_resized_and_proprio():
    b = _backend()
    obs = b.observe()
    assert set(obs.frames) == {"scene_camera", "left_wrist_camera", "right_wrist_camera"}
    assert obs.frames["scene_camera"].shape == (32, 32, 3)
    left = obs.proprio["arms"]["left"]
    assert left["ee_pos"] == [0.1, -0.3, 0.1]
    assert left["gripper_ratio"] == 0.0
    assert left["ee_z_above_table_m"] == pytest.approx(0.11)


def test_moving_arm_publishes_its_joints_and_holding_arm_does_not():
    client = FakeClient()
    b = _backend(client)
    targets = {"left": _target(b, "left", (0.02, 0, 0)), "right": _target(b, "right")}
    res = b.execute(targets)
    cmd = client.commands[-1]
    assert cmd["left_arm_shoulder_pan"] == pytest.approx(0.12)
    assert not any(k.startswith("right_arm_shoulder") for k in cmd)
    assert all(n in cmd for arm in ARMS for n in _finger_names(arm))
    assert res.completed and res.native_steps == 1
    assert res.arms["left"].ee_pos[0] == pytest.approx(0.12)


def test_gripper_ratio_maps_to_finger_targets():
    client = FakeClient()
    b = _backend(client)
    b.execute({"left": _target(b, "left"), "right": _target(b, "right", gripper=1.0)})
    cmd = client.commands[-1]
    assert cmd["right_arm_left_finger"] == pytest.approx(CLOSED["left_finger"])
    assert cmd["right_arm_right_finger"] == pytest.approx(CLOSED["right_finger"])
    assert cmd["left_arm_right_finger"] == pytest.approx(OPEN["right_finger"])
    assert b.observe().proprio["arms"]["right"]["gripper_ratio"] == 1.0
    b.execute({"left": _target(b, "left"), "right": _target(b, "right", gripper=0.5)})
    assert client.commands[-1]["right_arm_right_finger"] == pytest.approx(0.04)


def test_unreachable_target_holds_arm_and_reports():
    client = FakeClient()
    b = _backend(client)
    far = ArmTarget("left", (2.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0), None)
    res = b.execute({"left": far, "right": _target(b, "right")})
    assert not any(k.startswith("left_arm_shoulder") for k in client.commands[-1])
    assert res.arms["left"].completed is False and res.completed is False
    assert b.status()["last_error"] == "target_outside_workspace:left"
    assert b.observe().proprio["arms"]["left"]["ik_failed_last_step"] is True


def test_success_requires_geometry_and_open_working_gripper():
    client = FakeClient()
    b = _backend(client)
    client.poses["red"] = np.array([0.0, -0.42, 0.05, 1, 0, 0, 0.0])
    b.execute({"left": _target(b, "left"), "right": _target(b, "right", gripper=1.0)})
    assert not b.ended()
    b.execute({"left": _target(b, "left"), "right": _target(b, "right", gripper=0.0)})
    assert b.ended() and b.after_policy_action() == "environment_ended"
    res = b.result()
    assert res["success"] is True and res["scene_gt"]["red_pose"][2] == 0.05


def test_initial_success_rejected():
    client = FakeClient()
    client.poses["red"] = np.array([0.0, -0.42, 0.05, 1, 0, 0, 0.0])
    with pytest.raises(ConfigError, match="already satisfies"):
        _backend(client)


def test_native_step_budget():
    b = _backend(horizon=1)
    b.execute({"left": _target(b, "left"), "right": _target(b, "right")})
    assert b.after_policy_action() == "native_step_budget_exhausted"
    with pytest.raises(RuntimeError, match="native_step_budget_exhausted"):
        b.execute({"left": _target(b, "left"), "right": _target(b, "right")})


def test_camera_parameters_and_close():
    client = FakeClient()
    b = _backend(client)
    params = b.camera_parameters()
    assert params["scene_camera"]["pos"] == [0.0, -0.8, 0.38]
    assert params["scene_camera"]["fovy_deg"] == pytest.approx(math.degrees(2 * math.atan(32 / 50)), abs=0.01)
    assert "wrist" in params["left_wrist_camera"]["note"]
    b.close()
    b.close()
    assert client.closed == 1


def test_depth_profile_rejected():
    from control.profiles import observation_profile_from_config

    cp, _ = _profiles()
    op = observation_profile_from_config({"cameras": [{"name": "scene_camera"}], "depth": True})
    with pytest.raises(ConfigError, match="--depth"):
        IsaacSimRosBackend(
            layout=FAKE_LAYOUT, kinematics=FakeKinematics(), client=FakeClient(),
            control_profile=cp, observation_profile=op,
            task_cfg={"layout_task": "gptgear_stackbox"},
        )


def test_task_cameras_filter():
    obs = {"cameras": [{"name": "a"}, {"name": "b"}, {"name": "c"}]}
    assert _task_cameras(obs, {}) is obs
    assert [c["name"] for c in _task_cameras(obs, {"cameras": ["c", "a"]})["cameras"]] == ["c", "a"]
    with pytest.raises(ConfigError, match="unknown camera"):
        _task_cameras(obs, {"cameras": ["z"]})


@pytest.mark.parametrize(
    "task, cams",
    [
        ("isaacsim_stackbox", ["scene_camera", "left_wrist_camera", "right_wrist_camera"]),
        ("isaacsim_stackbox_twohand", ["scene_camera", "left_wrist_camera", "right_wrist_camera"]),
        ("isaacsim_stackbox_wristcam", ["left_wrist_camera", "right_wrist_camera"]),
        ("isaacsim_boxinbox", ["scene_camera", "left_wrist_camera", "right_wrist_camera"]),
    ],
)
@pytest.mark.parametrize("env, depth", [("isaacsim", True), ("isaacsim_rgb", False)])
def test_shipped_configs_load(monkeypatch, task, cams, env, depth):
    seen = {}

    def fake_build(env_cfg, task_cfg, cp, op, seed):
        seen.update(task_cfg=task_cfg, cams=list(op.camera_names), arms=cp.arm_ids, depth=op.depth)
        return SimpleNamespace(identity={}, control_profile=cp, observation_profile=op)

    monkeypatch.setattr(isb, "build_isaacsim_backend", fake_build)
    bundle = load_episode(env, task, seed=0)
    assert seen["cams"] == cams
    assert seen["arms"] == ("left", "right")
    assert seen["depth"] is depth
    assert seen["task_cfg"]["layout_task"].startswith("gptgear_")
    assert bundle.briefing and "robot" in bundle.briefing
    assert (bundle.budgets["depth_queries"] > 0) is depth
    if not depth:
        with pytest.raises(ConfigError, match="no depth"):
            load_episode(env, task, seed=0, depth_images=True)


def test_resolve_root_errors(tmp_path, monkeypatch):
    monkeypatch.delenv(isb.ROOT_ENV, raising=False)
    with pytest.raises(ConfigError, match="not configured"):
        isb.resolve_root(None)
    with pytest.raises(ConfigError, match="not a GPT-Gear-IsaacSim workspace"):
        isb.resolve_root(tmp_path)


REAL_ROOT = Path("~/omnitech_ws/GPT-Gear-IsaacSim").expanduser()


@pytest.mark.skipif(not (REAL_ROOT / "gptgear_isaacsim" / "layout.py").is_file(), reason="workspace absent")
def test_real_layout_provides_backend_contract():
    layout = isb.load_adapter_module(isb.resolve_root(REAL_ROOT), "layout")
    for name in vars(FAKE_LAYOUT):
        assert hasattr(layout, name), name
    import yaml

    for task in ("isaacsim_stackbox", "isaacsim_stackbox_twohand", "isaacsim_stackbox_wristcam",
                 "isaacsim_boxinbox"):
        cfg = yaml.safe_load((Path(__file__).parents[2] / "configs" / "tasks" / f"{task}.yaml").read_text())
        assert cfg["layout_task"] in layout.TASKS
        for cam in cfg.get("cameras", []):
            assert cam in layout.CAMERAS


def test_target_yaw_turns_with_arm_plane():
    seen = []

    class RecordingKin(FakeKinematics):
        def ik(self, arm, target, q0, rot_weight=0.3):
            seen.append(target.copy())
            return super().ik(arm, target, q0, rot_weight)

    cp, op = _profiles()
    b = IsaacSimRosBackend(
        layout=FAKE_LAYOUT, kinematics=RecordingKin(), client=FakeClient(),
        control_profile=cp, observation_profile=op,
        task_cfg={"layout_task": "gptgear_stackbox"}, success_settle_s=0.0, reset_settle_s=0.0,
    )
    b.execute({"left": _target(b, "left", (0.03, 0, 0)), "right": _target(b, "right")})
    xs, ys = FAKE_LAYOUT.SHOULDER_PIVOTS["left"]
    turn = math.atan2(0.13 - xs, -(-0.3 - ys)) - math.atan2(0.1 - xs, -(-0.3 - ys))
    rot = seen[-1][:3, :3]
    assert math.atan2(rot[1, 0], rot[0, 0]) == pytest.approx(turn)
    assert rot[2, 2] == pytest.approx(1.0)


def test_http_bridge_round_trip():
    from environments.remote_backend import RemoteBackend, SimBridgeServer

    client = FakeClient()
    bridge = SimBridgeServer(_backend(client), briefing={"robot": {}}, budgets={"model_actions": 5}, port=0)
    bridge.start()
    try:
        remote = RemoteBackend(bridge.url)
        assert remote.control_profile.arm_ids == ("left", "right")
        assert remote.identity["task"] == "isaacsim_stackbox"
        assert "scene_camera" in remote.camera_parameters()
        obs = remote.observe()
        assert obs.frames["left_wrist_camera"].shape == (32, 32, 3)
        p = obs.proprio["arms"]["left"]
        tgt = ArmTarget("left", (p["ee_pos"][0] + 0.02, *p["ee_pos"][1:]), tuple(p["ee_quat_wxyz"]), 1.0)
        res = remote.execute({"left": tgt})
        assert res.arms["left"].ee_pos[0] == pytest.approx(0.12)
        assert client.commands[-1]["left_arm_right_finger"] == pytest.approx(CLOSED["right_finger"])
        assert remote.status()["active_arm"] == "right"
        assert remote.result()["success"] is False
    finally:
        bridge.stop()


def test_http_bridge_resets_sim_for_each_client():
    from environments.remote_backend import RemoteBackend, SimBridgeServer

    clients: list[FakeClient] = []

    def _fresh():
        clients.append(FakeClient())
        return _backend(clients[-1])

    bridge = SimBridgeServer(_fresh(), budgets={"model_actions": 5}, port=0, factory=_fresh)
    bridge.start()
    try:
        first = RemoteBackend(bridge.url)
        assert len(clients) == 2 and clients[1].resets == clients[0].resets
        p = first.observe().proprio["arms"]["left"]
        tgt = ArmTarget("left", (p["ee_pos"][0] + 0.02, *p["ee_pos"][1:]), tuple(p["ee_quat_wxyz"]), 1.0)
        first.execute({"left": tgt})
        first.close()
        second = RemoteBackend(bridge.url)  # a later `pai drive` starts from a reset sim
        assert len(clients) == 3 and clients[2].resets == clients[0].resets
        assert second.observe().proprio["arms"]["left"]["ee_pos"][0] == pytest.approx(0.1)
        assert RemoteBackend(bridge.url, reset=False) and len(clients) == 3
    finally:
        bridge.stop()


def test_position_first_retry_when_orientation_blocks_reach():
    client = FakeClient()
    b = _backend(client)
    near = ArmTarget("left", (1.2, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0), None)
    res = b.execute({"left": near, "right": _target(b, "right")})
    assert client.commands[-1]["left_arm_shoulder_pan"] == pytest.approx(1.2)
    assert res.arms["left"].completed
    left = b.observe().proprio["arms"]["left"]
    assert left["orientation_relaxed_last_step"] is True and left["ik_failed_last_step"] is False


class FakeDepthClient:
    def __init__(self, value=0.5):
        self.value = value
        self.closed = 0

    def fresh(self, after, cameras):
        out = {}
        for c in cameras:
            d = np.full((64, 64), self.value, np.float32)
            d[:8, :8] = np.inf  # no geometry in this corner
            out[c] = d
        return out

    def close(self):
        self.closed += 1


def _depth_backend(include_image=False):
    from control.profiles import observation_profile_from_config

    cp, _ = _profiles()
    op = observation_profile_from_config({
        "cameras": [{"name": c, "width": 32, "height": 32} for c in CAMERAS],
        "depth": {"enabled": True, "include_image": include_image, "image_cameras": ["left_wrist_camera"]},
    })
    dc = FakeDepthClient()
    b = IsaacSimRosBackend(
        layout=FAKE_LAYOUT, kinematics=FakeKinematics(), client=FakeClient(), control_profile=cp,
        observation_profile=op, task_cfg={"layout_task": "gptgear_stackbox"}, depth_client=dc,
        success_settle_s=0.0, reset_settle_s=0.0,
    )
    return b, dc


def test_backproject_round_trip_through_a_rotated_camera():
    k = np.array([[40.0, 0, 16], [0, 40.0, 16], [0, 0, 1]])
    pose = np.eye(4)
    pose[:3, :3] = isb._rot_z(0.4) @ isb._mat_from_quat((0.92, 0.38, 0.0, 0.0))
    pose[:3, 3] = (0.1, -0.5, 0.4)
    depth = np.full((32, 32), 0.7)
    us, vs = np.array([3, 16, 30]), np.array([5, 16, 28])
    world = isb.backproject(k, pose, depth, us, vs)
    cam = (world - pose[:3, 3]) @ pose[:3, :3]  # GL camera frame: +x right, +y up, -z forward
    assert np.allclose(-cam[:, 2], 0.7)
    assert np.allclose(k[0, 0] * cam[:, 0] / -cam[:, 2] + k[0, 2] - 0.5, us)
    assert np.allclose(k[1, 1] * -cam[:, 1] / -cam[:, 2] + k[1, 2] - 0.5, vs)


def test_depth_query_scene_camera():
    b, _ = _depth_backend()
    b.observe()
    out = b.depth_query("scene_camera", {"x0": 14, "y0": 14, "x1": 18, "y1": 18})
    # fake scene camera: identity rotation at (0, -0.8, 0.38) looking along -z; depth 0.5 m.
    # Region centre pixel (15, 15) sits half a pixel left of and above the axis (cx = cy = 16, fx = 25):
    # 0.5 * 0.5 / 25 = 0.01 m left (-x) and up (+y).
    assert out["center_3d"] == pytest.approx([-0.01, -0.79, 0.38 - 0.5])
    assert out["z_summary"]["median_m"] == pytest.approx(0.5)
    assert out["valid_fraction"] == 1.0
    assert out["center_on_robot"] is None and out["on_robot_source"] is None
    rel = out["rel"]["per_arm"]["left"]["center_3d_rel_ee"]
    assert rel == pytest.approx(list(np.subtract(out["center_3d"], [0.1, -0.3, 0.1])), abs=1e-5)
    assert len(out["points"]) == 16


def test_depth_query_without_geometry_and_unknown_camera():
    b, _ = _depth_backend()
    b.observe()
    out = b.depth_query("scene_camera", {"x0": 0, "y0": 0, "x1": 4, "y1": 4})
    assert out["center_3d"] is None and "warning" in out and out["valid_fraction"] == 0.0
    with pytest.raises(ConfigError):
        b.depth_query("nope", {"x0": 0, "y0": 0, "x1": 4, "y1": 4})


def test_depth_images_attached_and_client_closed():
    b, dc = _depth_backend(include_image=True)
    frames = b.observe().frames
    assert "left_wrist_camera_depth" in frames and "scene_camera_depth" not in frames
    b.close()
    assert dc.closed == 1


def test_on_robot_from_arm_links():
    b, _ = _depth_backend()
    b._robot_chains = [np.array([[0.0, 0.0, 0.0], [0.0, -0.3, 0.0]])]
    assert b._on_robot(np.array([0.02, -0.15, 0.0])) is True
    assert b._on_robot(np.array([0.10, -0.15, 0.0])) is False
    assert b._on_robot(np.array([np.nan, 0.0, 0.0])) is None


def test_decode_depth_encodings():
    from environments.isaacsim.depth_client import decode_depth

    f = np.arange(6, dtype=np.float32).reshape(2, 3)
    assert np.array_equal(decode_depth("32FC1", 2, 3, 12, f.tobytes()), f)
    mm = np.array([[1000, 2500]], dtype=np.uint16)
    assert np.allclose(decode_depth("16UC1", 1, 2, 4, mm.tobytes()), [[1.0, 2.5]])
    assert decode_depth("rgb8", 1, 1, 3, b"abc") is None


def test_on_robot_spares_the_space_between_the_fingertips():
    class ChainKin(FakeKinematics):
        """One link above the TCP: links l1 (0.3 m up) and l2 (the wrist, 0.15 m behind the TCP)."""

        joints = {"j1": SimpleNamespace(child="l1"), "j2": SimpleNamespace(child="l2")}

        def chain(self, link):
            return ["j1", "j2"]

        def link_transform(self, link, q):
            x = next(v for k, v in q.items() if k.endswith("shoulder_pan"))
            t = np.eye(4)
            t[:3, 3] = (x, 0.0, 0.3) if link == "l1" else (x, -0.15, 0.1)
            return t

    cp, op = _profiles()
    b = IsaacSimRosBackend(
        layout=FAKE_LAYOUT, kinematics=ChainKin(), client=FakeClient(), control_profile=cp,
        observation_profile=op, task_cfg={"layout_task": "gptgear_stackbox"},
        success_settle_s=0.0, reset_settle_s=0.0,
    )
    b._robot_chains = b._arm_chains()
    tcp = np.array([0.1, -0.3, 0.1])  # left TCP of FakeClient (its first three joints)
    assert b._on_robot(np.array([0.1, -0.2, 0.1])) is True  # on the gripper body
    assert b._on_robot(tcp + [0.0, -0.01, 0.0]) is False  # a box between the fingertips
