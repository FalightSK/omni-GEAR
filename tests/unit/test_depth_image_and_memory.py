"""Step 2 tests: dense depth image rendering, sliding image window, and driver memory."""

from __future__ import annotations

import asyncio
import base64
import io
import json
from types import SimpleNamespace

import numpy as np
import pytest
from PIL import Image

from control.profiles import observation_profile_from_config
from driver.llm_agent import (
    _SKILL_CARDS,
    _annotate_rgb_b64,
    _DriverContext,
    _handle_act,
    _handle_grasp_and_verify,
    _handle_read_depth,
    _handle_servo_to,
    _handle_status,
    _is_blocked,
    prune_image_history,
)
from environments.backend import ConfigError
from environments.registry import load_episode
from recording.artifacts import RecordingSink
from recording.events import EventEmitter
from recording.frames import depth_to_rgb, frames_to_png
from session.session import Budgets, Session

pytestmark = pytest.mark.unit


def test_depth_to_rgb_renders_annotated_uint8():
    depth = np.linspace(0.5, 2.0, 64 * 96, dtype=np.float64).reshape(64, 96)
    depth[0, 0] = np.nan
    depth[0, 1] = 1e6  # far plane
    rgb = depth_to_rgb(depth, annotate=True)
    assert rgb.shape == (64, 96, 3)
    assert rgb.dtype == np.uint8
    # near pixels (top) should be brighter/warmer than far pixels (bottom above bar)
    assert int(rgb[10, 48].sum()) > int(rgb[45, 48].sum())


def test_depth_to_rgb_constant_array_safe():
    const = np.full((40, 80), 1.25, dtype=np.float64)
    rgb = depth_to_rgb(const, annotate=False)
    assert rgb.shape == (40, 80, 3) and rgb.dtype == np.uint8


def test_observation_profile_depth_image_validation():
    prof = observation_profile_from_config(
        {
            "cameras": [{"name": "c1", "width": 64, "height": 64}],
            "depth": {"enabled": True, "include_image": True, "image_cameras": ["c1"]},
        }
    )
    assert prof.depth_image is True
    assert prof.wants_depth_image("c1") is True
    assert prof.wants_depth_image("c2") is False

    with pytest.raises(ConfigError, match="unknown camera"):
        observation_profile_from_config(
            {
                "cameras": [{"name": "c1", "width": 64, "height": 64}],
                "depth": {"enabled": True, "include_image": True, "image_cameras": ["nope"]},
            }
        )


def test_mock_session_with_depth_images(tmp_path):
    bundle = load_episode("mock", "mock_pick_place", seed=0, depth_images=True)
    emitter = EventEmitter()
    sink = RecordingSink(tmp_path / "out")
    emitter.subscribe(sink.on_event)
    s = Session(
        backend=bundle.backend,
        budgets=Budgets(model_actions=10, native_steps=100, wall_seconds=60, depth_queries=5),
        emitter=emitter,
        sink=sink,
        renderer=frames_to_png,
        briefing=bundle.briefing,
    )
    obs = s.observe()
    assert "third_person_depth" in obs["cameras"]
    assert "wrist_depth" in obs["cameras"]
    assert "third_person_depth" in obs["cameras_b64"]
    assert (tmp_path / "out" / obs["cameras"]["third_person_depth"]).exists()


def _vis_msg(step: int) -> dict:
    return {
        "role": "user",
        "content": [
            {"type": "text", "text": f"observation: {{\"step\": {step}}}"},
            {"type": "text", "text": "camera: cam0"},
            {"type": "image_url", "image_url": {"url": f"data:image/png;base64,STEP{step}"}},
        ],
    }


def test_prune_image_history_keeps_bootstrap_and_recent_k():
    msgs = [{"role": "system", "content": "sys"}]
    for step in range(6):
        msgs.append(_vis_msg(step))
        msgs.append({"role": "assistant", "content": f"ok {step}"})

    pruned = prune_image_history(msgs, max_recent_obs=2)
    # original list is untouched
    assert len(msgs[1]["content"]) == 3

    vis_after = [m for m in pruned if m["role"] == "user"]
    # kept: step 0 (bootstrap), step 4, step 5
    for idx in (0, 4, 5):
        assert any(b.get("type") == "image_url" for b in vis_after[idx]["content"])
    # stripped: steps 1, 2, 3 (proprio text retained, image_url removed)
    for idx in (1, 2, 3):
        blocks = vis_after[idx]["content"]
        assert not any(b.get("type") == "image_url" for b in blocks)
        assert any("observation:" in b.get("text", "") for b in blocks)
        assert any("omitted" in b.get("text", "") for b in blocks)


def test_read_depth_completed_and_status_driver_memory():
    depth_payload = {
        "outcome": "completed",
        "center_3d": [0.1, 0.2, 0.9],
        "closest_3d": [0.1, 0.2, 0.95],
        "center_on_robot": False,
        "closest_on_robot": True,
        "rel": {"center_3d_rel_ee": [0.02, 0.01, -0.05]},
    }
    status_payload = {"active": True, "budgets": {}}

    class _FakeSession:
        async def call_tool(self, name, args):
            if name == "read_depth":
                return SimpleNamespace(
                    content=[SimpleNamespace(type="text", text=json.dumps(depth_payload))]
                )
            if name == "status":
                return SimpleNamespace(
                    content=[SimpleNamespace(type="text", text=json.dumps(status_payload))]
                )
            return SimpleNamespace(
                content=[
                    SimpleNamespace(
                        type="text",
                        text=json.dumps(
                            {
                                "outcome": "completed",
                                "arms": {"robot0": {"ee_pos": [0.0, 0.0, 1.0], "gripper_ratio": 0.0}},
                            }
                        ),
                    )
                ]
            )

    ctx = _DriverContext(session=_FakeSession(), messages=[], log=lambda _e: None)

    async def run():
        ctx.turns = 1
        await _handle_read_depth(
            ctx, "c1", {"camera": "birdview", "region": {"x0": 0, "y0": 0, "x1": 4, "y1": 4}}
        )
        ctx.turns = 2
        await _handle_act(
            ctx, "c2", {"arms": {"robot0": {"delta_pos": [0.01, 0.0, 0.0], "gripper": 0.0}}}
        )
        ctx.turns = 3
        await _handle_status(ctx, "c3", {})

    asyncio.run(run())
    assert ctx.depth_history[0]["on_robot"]["closest_on_robot"] is True
    assert ctx.depth_history[0]["rel_ee"]["center_3d_rel_ee"] == [0.02, 0.01, -0.05]
    st_msg = json.loads(ctx.messages[-1]["content"])
    assert "driver_memory" in st_msg
    assert st_msg["driver_memory"]["recent_actions"][0]["delta_pos"] == [0.01, 0.0, 0.0]


def test_prune_image_history_compacts_old_tool_messages():
    msgs = [{"role": "system", "content": "sys"}]
    for turn in range(8):
        act_payload = {
            "outcome": "completed",
            "step": turn * 10,
            "arms": {
                "robot0": {
                    "ee_pos": [0.1, 0.2, 0.9],
                    "ee_quat_wxyz": [1.0, 0.0, 0.0, 0.0],
                    "gripper_ratio": 0.0,
                }
            },
            "observation": {
                "step": turn * 10,
                "proprio": {"touching": [], "arms": {"robot0": {"ee_pos": [0.1, 0.2, 0.9]}}},
            },
            "budgets": {"model_actions": {"used": turn + 1, "limit": 40}},
            "state_notes": {"recent_actions": [{"turn": turn, "outcome": "completed"}]},
        }
        msgs.append({"role": "tool", "tool_call_id": f"c{turn}", "content": json.dumps(act_payload)})
    depth_payload = {
        "outcome": "completed",
        "camera": "birdview",
        "center_3d": [0.1, 0.2, 0.9],
        "points": [{"u": i, "v": i, "depth_m": 0.9, "xyz": [0.1, 0.2, 0.9]} for i in range(16)],
        "budgets": {"depth_queries": {"used": 1, "limit": 60}},
    }
    msgs.insert(1, {"role": "tool", "tool_call_id": "d0", "content": json.dumps(depth_payload)})

    pruned = prune_image_history(msgs, max_recent_obs=2, max_recent_tools=3)
    # old depth tool dropped points/budgets, kept center_3d
    old_depth = json.loads(pruned[1]["content"])
    assert "points" not in old_depth and old_depth["center_3d"] == [0.1, 0.2, 0.9]
    # old act tool dropped state_notes/observation/budgets, kept ee_pos/gripper_ratio
    old_act = json.loads(pruned[2]["content"])
    assert "state_notes" not in old_act and "observation" not in old_act
    assert old_act["arms"]["robot0"]["ee_pos"] == [0.1, 0.2, 0.9]
    # recent tool kept in full
    recent_act = json.loads(pruned[-1]["content"])
    assert "state_notes" in recent_act and "budgets" in recent_act
    # total serialized size shrunk substantially
    assert len(json.dumps(pruned)) < 0.55 * len(json.dumps(msgs))


def test_annotate_rgb_b64_draws_grid_and_crosshair_and_skips_depth():
    blank = Image.new("RGB", (256, 256), (40, 40, 40))
    buf = io.BytesIO()
    blank.save(buf, format="PNG")
    b64 = base64.b64encode(buf.getvalue()).decode("ascii")

    assert _annotate_rgb_b64("birdview_depth", b64) == b64

    bird_b64 = _annotate_rgb_b64("birdview", b64)
    bird_img = Image.open(io.BytesIO(base64.b64decode(bird_b64)))
    assert bird_img.size == (256, 256)
    assert bird_img.getpixel((64, 100)) != (40, 40, 40)
    assert bird_img.getpixel((128, 120)) == (40, 40, 40) or bird_img.getpixel((128, 120)) != (
        0,
        255,
        160,
    )

    wrist_b64 = _annotate_rgb_b64("robot0_eye_in_hand", b64)
    wrist_img = Image.open(io.BytesIO(base64.b64decode(wrist_b64)))
    assert wrist_img.size == (256, 256)
    px = wrist_img.getpixel((120, 128))
    assert px[1] > px[0] and px[1] > px[2]


def test_note_action_records_ee_z_above_floor():
    ctx = _DriverContext(session=None, messages=[], log=lambda _e: None)
    ctx.note_action(
        1,
        {"arms": {"robot0": {"delta_pos": [0.0, 0.0, -0.02]}}},
        {
            "outcome": "completed",
            "arms": {"robot0": {"ee_pos": [0.0, 0.0, 0.93], "gripper_ratio": 0.0}},
            "observation": {
                "proprio": {"arms": {"robot0": {"ee_z_above_floor_m": 0.03}}}
            },
        },
    )
    assert ctx.action_history[-1]["ee_z_above_floor_m"] == 0.03


def test_compact_act_and_read_depth_strip_bloat():
    act_fb = {
        "outcome": "completed",
        "step": 10,
        "arms": {"robot0": {"ee_pos": [0.1, 0.2, 0.93], "gripper_ratio": 0.5}},
        "observation": {
            "step": 10,
            "frame": "world",
            "cameras": {"birdview": "observations/step_10.png"},
            "proprio": {
                "arms": {"robot0": {"ee_pos": [0.1, 0.2, 0.93], "ee_z_above_floor_m": 0.03, "tilt_deg": 2.0}},
                "touching": ["bowl"],
            },
        },
        "budgets": {"model_actions": {"used": 1, "limit": 40}, "native_steps": {"used": 10, "limit": 2000}},
    }
    depth_fb = {
        "outcome": "completed",
        "camera": "birdview",
        "center_3d": [0.1, 0.2, 0.9],
        "camera_pose": {"pos": [0, 0, 1.5]},
        "points": [
            {"u": 10, "v": 10, "xyz": [0.1, 0.2, 0.90]},
            {"u": 11, "v": 10, "xyz": [0.1, 0.2, 0.92]},
            {"u": 12, "v": 10, "xyz": [0.1, 0.2, 0.94]},
        ],
    }

    class _FakeSession:
        async def call_tool(self, name, args):
            payload = act_fb if name == "act" else depth_fb
            return SimpleNamespace(content=[SimpleNamespace(type="text", text=json.dumps(payload))])

    ctx = _DriverContext(session=_FakeSession(), messages=[], log=lambda _e: None)

    async def run():
        await _handle_read_depth(
            ctx, "d1", {"camera": "birdview", "region": {"x0": 0, "y0": 0, "x1": 8, "y1": 8}}
        )
        await _handle_act(ctx, "a1", {"arms": {"robot0": {"delta_pos": [0, 0, 0]}}})

    asyncio.run(run())
    d_out = json.loads(ctx.messages[0]["content"])
    assert "points" not in d_out and "camera_pose" not in d_out
    assert d_out["z_summary"] == {"min_z": 0.9, "median_z": 0.92, "max_z": 0.94, "n": 3}
    a_out = json.loads(ctx.messages[1]["content"])
    assert "observation" not in a_out
    assert a_out["arms"]["robot0"]["ee_z_above_floor_m"] == 0.03
    assert a_out["touching"] == ["bowl"]
    assert list(a_out["budgets"].keys()) == ["model_actions"]


def test_prune_image_history_trims_bootstrap_to_birdview_only():
    def _multi_vis(step: int) -> dict:
        return {
            "role": "user",
            "content": [
                {"type": "text", "text": f"observation: {{\"step\": {step}}}"},
                {"type": "text", "text": "camera: agentview"},
                {"type": "image_url", "image_url": {"url": f"data:image/png;base64,A{step}"}},
                {"type": "text", "text": "camera: birdview"},
                {"type": "image_url", "image_url": {"url": f"data:image/png;base64,B{step}"}},
            ],
        }

    msgs = [_multi_vis(0), {"role": "assistant", "content": "ok"}, _multi_vis(1)]
    pruned = prune_image_history(msgs, max_recent_obs=1)
    boot_cams = [b["text"] for b in pruned[0]["content"] if b.get("type") == "text"]
    assert "camera: birdview" in boot_cams
    assert "camera: agentview" not in boot_cams
    latest_cams = [b["text"] for b in pruned[2]["content"] if b.get("type") == "text"]
    assert "camera: agentview" in latest_cams and "camera: birdview" in latest_cams


def test_act_strips_images_and_updates_saved_targets_rel_ee():
    blank = Image.new("RGB", (64, 64), (10, 20, 30))
    buf = io.BytesIO()
    blank.save(buf, format="PNG")
    b64 = base64.b64encode(buf.getvalue()).decode("ascii")
    depth_fb = {
        "outcome": "completed",
        "camera": "birdview",
        "center_3d": [0.1, 0.2, 0.9],
        "closest_3d": [0.1, 0.2, 0.92],
        "center_on_robot": False,
        "closest_on_robot": False,
        "rel": {"closest_3d_rel_ee": [0.2, 0.1, -0.2]},
    }
    act_fb = {
        "outcome": "completed",
        "step": 20,
        "arms": {"robot0": {"ee_pos": [0.05, 0.15, 1.0], "gripper_ratio": 0.0}},
        "observation": {
            "step": 20,
            "cameras_b64": {"robot0_eye_in_hand": b64},
            "proprio": {"arms": {"robot0": {"ee_z_above_floor_m": 0.1}}},
        },
    }

    class _FakeSession:
        async def call_tool(self, name, args):
            payload = depth_fb if name == "read_depth" else act_fb
            return SimpleNamespace(content=[SimpleNamespace(type="text", text=json.dumps(payload))])

    ctx = _DriverContext(session=_FakeSession(), messages=[], log=lambda _e: None)

    async def run():
        await _handle_read_depth(
            ctx, "d1", {"camera": "birdview", "region": {"x0": 0, "y0": 0, "x1": 8, "y1": 8}}
        )
        await _handle_act(ctx, "a1", {"arms": {"robot0": {"delta_pos": [0.05, 0.05, -0.1]}}})

    asyncio.run(run())
    assert ctx.messages[-1]["role"] == "tool"
    a_out = json.loads(ctx.messages[-1]["content"])
    saved = a_out["state_notes"]["saved_targets"]
    assert len(saved) == 1
    assert saved[0]["world_xyz"] == [0.1, 0.2, 0.92]
    assert saved[0]["rel_ee"] == [0.05, 0.05, -0.08]


def test_prune_compacts_c5_c6_tools_status_and_old_assistant_reasoning():
    msgs = [{"role": "system", "content": "sys"}]
    for turn in range(6):
        msgs.append(
            {
                "role": "assistant",
                "content": f"Long reasoning turn {turn} " + ("x" * 200),
                "tool_calls": [{"id": f"a{turn}", "type": "function", "function": {"name": "act"}}],
            }
        )
        # C5-style act payload (no "observation" key)
        act_c5 = {
            "outcome": "completed",
            "step": turn * 10,
            "arms": {
                "robot0": {
                    "ee_pos": [0.1, 0.2, 0.93],
                    "ee_quat_wxyz": [1.0, 0.0, 0.0, 0.0],
                    "ee_z_above_floor_m": 0.03,
                    "gripper_ratio": 0.5,
                }
            },
            "budgets": {"model_actions": {"used": turn + 1, "limit": 40}},
            "state_notes": {"saved_targets": [{"id": "t1", "world_xyz": [0.1, 0.2, 0.9]}]},
        }
        msgs.append({"role": "tool", "tool_call_id": f"a{turn}", "content": json.dumps(act_c5)})
    # C6-style depth payload (no "points" key)
    depth_c6 = {
        "outcome": "completed",
        "camera": "birdview",
        "region": {"x0": 10, "y0": 10, "x1": 30, "y1": 30},
        "center_3d": [0.1, 0.2, 0.9],
        "closest_3d": [0.1, 0.2, 0.92],
        "z_summary": {"min_z": 0.9, "median_z": 0.91, "max_z": 0.92, "n": 9},
        "budgets": {"depth_queries": {"used": 1, "limit": 60}},
    }
    msgs.insert(1, {"role": "tool", "tool_call_id": "d0", "content": json.dumps(depth_c6)})

    pruned = prune_image_history(msgs, max_recent_obs=1, max_recent_tools=2, max_recent_assistant=2)
    old_depth = json.loads(pruned[1]["content"])
    assert "budgets" not in old_depth and "z_summary" not in old_depth
    assert old_depth["closest_3d"] == [0.1, 0.2, 0.92]
    old_act = json.loads(pruned[3]["content"])
    assert "state_notes" not in old_act and "budgets" not in old_act
    assert old_act["arms"]["robot0"]["ee_z_above_floor_m"] == 0.03
    # Old assistant reasoning trimmed while preserving tool_calls; recent kept in full
    assert len(pruned[2]["content"]) <= 125 and pruned[2]["tool_calls"]
    assert len(pruned[-2]["content"]) > 200

    # _handle_status strips handshake
    class _StSession:
        async def call_tool(self, name, args):
            return SimpleNamespace(
                content=[
                    SimpleNamespace(
                        type="text",
                        text=json.dumps({"active": True, "handshake": {"big": "blob"}, "budgets": {}}),
                    )
                ]
            )

    ctx = _DriverContext(session=_StSession(), messages=[], log=lambda _e: None)
    asyncio.run(_handle_status(ctx, "s1", {}))
    st_out = json.loads(ctx.messages[-1]["content"])
    assert "handshake" not in st_out and st_out["active"] is True


def test_consecutive_read_depth_adds_loop_breaker_hint():
    class _DSession:
        async def call_tool(self, name, args):
            payload = (
                {"outcome": "completed", "arms": {}}
                if name == "act"
                else {"outcome": "completed", "camera": "birdview"}
            )
            return SimpleNamespace(
                content=[SimpleNamespace(type="text", text=json.dumps(payload))]
            )

    ctx = _DriverContext(session=_DSession(), messages=[], log=lambda _e: None)
    reg = {"x0": 0, "y0": 0, "x1": 8, "y1": 8}

    async def run():
        for i in range(4):
            await _handle_read_depth(ctx, f"d{i}", {"camera": "birdview", "region": reg})
        fourth = json.loads(ctx.messages[-1]["content"])
        assert "hint" in fourth
        await _handle_act(ctx, "a1", {"arms": {"robot0": {"delta_pos": [0, 0, 0]}}})
        await _handle_read_depth(ctx, "d4", {"camera": "birdview", "region": reg})
        after_act = json.loads(ctx.messages[-1]["content"])
        assert "hint" not in after_act

    asyncio.run(run())


def test_geom_hint_failed_closes_and_collision_detection():
    depth_fb = {
        "outcome": "completed",
        "camera": "birdview",
        "center_3d": [0.1, 0.2, 0.9],
        "closest_3d": [0.1, 0.2, 0.945],
        "points": [
            {"u": 1, "v": 1, "xyz": [0.1, 0.2, 0.90]},
            {"u": 2, "v": 2, "xyz": [0.1, 0.2, 0.945]},
        ],
    }
    act_missed = {
        "outcome": "completed",
        "step": 20,
        "arms": {"robot0": {"ee_pos": [0.05, 0.15, 0.95], "gripper_ratio": 0.97}},
        "observation": {
            "step": 20,
            "proprio": {
                "arms": {"robot0": {"ee_z_above_floor_m": 0.05}},
                "touching": [],
            },
        },
    }
    act_blocked = {
        "outcome": "completed",
        "step": 30,
        "arms": {"robot0": {"ee_pos": [0.07, 0.15, 0.95], "gripper_ratio": 0.0}},
        "observation": {
            "step": 30,
            "proprio": {"arms": {"robot0": {"ee_z_above_floor_m": 0.05}}},
        },
    }

    class _Session:
        def __init__(self):
            self.calls = 0

        async def call_tool(self, name, args):
            if name == "read_depth":
                return SimpleNamespace(
                    content=[SimpleNamespace(type="text", text=json.dumps(depth_fb))]
                )
            self.calls += 1
            fb = act_missed if self.calls == 1 else act_blocked
            return SimpleNamespace(content=[SimpleNamespace(type="text", text=json.dumps(fb))])

    ctx = _DriverContext(session=_Session(), messages=[], log=lambda _e: None)

    async def run():
        await _handle_read_depth(
            ctx, "d1", {"camera": "birdview", "region": {"x0": 0, "y0": 0, "x1": 8, "y1": 8}}
        )
        d_out = json.loads(ctx.messages[-1]["content"])
        assert d_out["geom_hint"] == {"height_span_m": 0.045, "pinch_z": 0.925, "mid_z": 0.925}
        await _handle_act(ctx, "a1", {"arms": {"robot0": {"delta_pos": [0, 0, 0], "gripper": 1.0}}})
        a1_out = json.loads(ctx.messages[-1]["content"])
        assert a1_out["state_notes"]["failed_closes"][0]["ee_z_above_floor_m"] == 0.05
        assert a1_out["state_notes"]["saved_targets"][0]["dist_xy_m"] > 0.05
        await _handle_act(ctx, "a2", {"arms": {"robot0": {"delta_pos": [0, 0, -0.04]}}})
        a2_out = json.loads(ctx.messages[-1]["content"])
        assert a2_out.get("collision_or_blocked") is True

    asyncio.run(run())


def test_servo_to_grasp_and_verify_and_applicable_skills():
    class _SimSession:
        def __init__(self):
            self.pos = [0.0, 0.0, 1.1]

        async def call_tool(self, name, args):
            if name == "read_depth":
                return SimpleNamespace(
                    content=[
                        SimpleNamespace(
                            type="text",
                            text=json.dumps(
                                {
                                    "outcome": "completed",
                                    "camera": "birdview",
                                    "center_3d": [0.1, 0.0, 0.98],
                                    "closest_3d": [0.1, 0.0, 1.08],
                                    "points": [
                                        {"u": 1, "v": 1, "xyz": [0.1, 0.0, 0.90]},
                                        {"u": 2, "v": 2, "xyz": [0.1, 0.0, 1.08]},
                                    ],
                                }
                            ),
                        )
                    ]
                )
            cmd = args["arms"]["robot0"]
            dp = cmd.get("delta_pos") or [0.0, 0.0, 0.0]
            self.pos = [round(self.pos[i] + dp[i], 4) for i in range(3)]
            ratio = 0.81 if cmd.get("gripper") == 1.0 else 0.0
            return SimpleNamespace(
                content=[
                    SimpleNamespace(
                        type="text",
                        text=json.dumps(
                            {
                                "outcome": "completed",
                                "step": 10,
                                "arms": {"robot0": {"ee_pos": list(self.pos), "gripper_ratio": ratio}},
                                "observation": {
                                    "step": 10,
                                    "proprio": {
                                        "arms": {
                                            "robot0": {
                                                "ee_z_above_floor_m": round(self.pos[2] - 0.9, 4),
                                                "tilt_deg": 40.0,
                                            }
                                        }
                                    },
                                },
                            }
                        ),
                    )
                ]
            )

    ctx = _DriverContext(
        session=_SimSession(),
        messages=[],
        log=lambda _e: None,
        current_ee_pos=[0.0, 0.0, 1.1],
    )

    async def run():
        await _handle_read_depth(
            ctx, "d1", {"camera": "birdview", "region": {"x0": 0, "y0": 0, "x1": 8, "y1": 8}}
        )
        d_out = json.loads(ctx.messages[-1]["content"])
        assert d_out["applicable_skill"]["skill"] == "tall_side_grasp"

        await _handle_servo_to(ctx, "s1", {"x": 0.1, "y": 0.0, "z": 1.0, "max_acts": 6})
        s_out = json.loads(ctx.messages[-1]["content"])
        assert s_out["reached"] is True and s_out["acts_used"] == 3

        await _handle_grasp_and_verify(ctx, "g1", {"close_acts": 3, "lift_m": 0.03})
        g_out = json.loads(ctx.messages[-1]["content"])
        assert g_out["grasp_result"] == "held" and g_out["acts_used"] == 3
        assert g_out["state_notes"]["holding_likely"] is True

        await _handle_servo_to(
            ctx, "s2", {"x": 0.2, "y": 0.0, "z": 1.03, "max_acts": 2, "step_limit_m": 0.03, "gripper": 1.0}
        )
        warn_out = json.loads(ctx.messages[-1]["content"])
        assert "insufficient_clearance" in warn_out["state_notes"]["precondition_warning"]
        assert warn_out["stop_reason"] == "insufficient_clearance" and warn_out["acts_used"] == 1

    asyncio.run(run())


def test_servo_to_stops_early_on_small_stall_or_empty_close():
    class _StallSession:
        def __init__(self, ratio: float, move: bool = False):
            self.ratio = ratio
            self.move = move
            self.pos = [0.0, 0.0, 0.95]

        async def call_tool(self, name, args):
            if self.move:
                dp = args["arms"]["robot0"]["delta_pos"]
                self.pos = [round(self.pos[i] + dp[i], 4) for i in range(3)]
            return SimpleNamespace(
                content=[
                    SimpleNamespace(
                        type="text",
                        text=json.dumps(
                            {
                                "outcome": "completed",
                                "step": 10,
                                "arms": {"robot0": {"ee_pos": list(self.pos), "gripper_ratio": self.ratio}},
                                "observation": {"step": 10, "proprio": {"touching": []}},
                            }
                        ),
                    )
                ]
            )

    ctx_stall = _DriverContext(
        session=_StallSession(0.0, move=False),
        messages=[],
        log=lambda _e: None,
        current_ee_pos=[0.0, 0.0, 0.95],
    )
    asyncio.run(_handle_servo_to(ctx_stall, "s1", {"x": 0.0, "y": 0.0, "z": 0.93, "max_acts": 5}))
    out_stall = json.loads(ctx_stall.messages[-1]["content"])
    assert out_stall["acts_used"] == 1 and out_stall["stop_reason"] == "collision_or_blocked"

    ctx_empty = _DriverContext(
        session=_StallSession(0.97, move=True),
        messages=[],
        log=lambda _e: None,
        current_ee_pos=[0.0, 0.0, 0.95],
        holding_likely=True,
    )
    asyncio.run(_handle_servo_to(ctx_empty, "s2", {"x": 0.0, "y": 0.0, "z": 1.20, "max_acts": 5}))
    out_empty = json.loads(ctx_empty.messages[-1]["content"])
    assert out_empty["acts_used"] == 1 and out_empty["stop_reason"] == "empty_close"

    ctx_rim_hold = _DriverContext(
        session=_StallSession(0.955, move=True),
        messages=[],
        log=lambda _e: None,
        current_ee_pos=[0.0, 0.0, 0.95],
        holding_likely=True,
    )
    asyncio.run(_handle_servo_to(ctx_rim_hold, "s3", {"x": 0.0, "y": 0.0, "z": 1.05, "max_acts": 4}))
    out_hold = json.loads(ctx_rim_hold.messages[-1]["content"])
    assert ctx_rim_hold.holding_likely is True and out_hold["stop_reason"] != "empty_close"


def test_concave_rim_detection_anchor_and_recovery_hint():
    depth_fb = {
        "outcome": "completed",
        "camera": "birdview",
        "center_3d": [-0.05, 0.20, 0.905],
        "closest_3d": [-0.09, 0.24, 0.950],
        "points": [
            {"u": 1, "v": 1, "xyz": [-0.05, 0.20, 0.905]},
            {"u": 2, "v": 2, "xyz": [-0.09, 0.24, 0.950]},
        ],
    }

    class _RimSession:
        async def call_tool(self, name, args):
            if name == "read_depth":
                fb = depth_fb
            else:
                fb = {
                    "outcome": "completed",
                    "step": 20,
                    "arms": {"robot0": {"ee_pos": [-0.05, 0.20, 0.953], "gripper_ratio": 0.0}},
                    "observation": {
                        "step": 20,
                        "proprio": {"arms": {"robot0": {"ee_z_above_floor_m": 0.053}}},
                    },
                }
            return SimpleNamespace(content=[SimpleNamespace(type="text", text=json.dumps(fb))])

    ctx = _DriverContext(
        session=_RimSession(),
        messages=[],
        log=lambda _e: None,
        current_ee_pos=[-0.05, 0.20, 0.953],
    )

    async def run():
        await _handle_read_depth(
            ctx, "d1", {"camera": "birdview", "region": {"x0": 0, "y0": 0, "x1": 10, "y1": 10}}
        )
        d_out = json.loads(ctx.messages[-1]["content"])
        assert d_out["geom_hint"]["concave_rim"] is True
        assert ctx.saved_targets[0]["world_xyz"][:2] == [-0.05, 0.2]
        assert ctx.saved_targets[0].get("concave_rim") is True
        await _handle_servo_to(ctx, "s1", {"x": -0.05, "y": 0.20, "z": 0.92, "max_acts": 4})
        s_out = json.loads(ctx.messages[-1]["content"])
        assert "blocked_while_descending" in s_out.get("recovery_hint", "")
        ctx.holding_likely = True
        ctx.current_ee_pos = [-0.05, 0.20, 1.15]
        await _handle_read_depth(
            ctx, "d2", {"camera": "robot0_eye_in_hand", "region": {"x0": 0, "y0": 0, "x1": 10, "y1": 10}}
        )
        d_hold = json.loads(ctx.messages[-1]["content"])
        assert "applicable_skill" not in d_hold
        assert "phase_note" in d_hold

        # Test off-center rim grasp offset compensation for placement target
        ctx.holding_likely = False
        ctx.saved_targets.append(
            {"id": "t2", "turn": 1, "camera": "birdview", "world_xyz": [0.06, 0.21, 0.907]}
        )
        ctx.holding_likely = True
        ctx.update_held_offset([-0.05, 0.25, 0.93])
        assert ctx.held_center_offset_xy == [0.0, -0.035]
        ctx.current_ee_pos = [0.05, 0.22, 1.08]
        notes = ctx.state_notes()
        assert notes["saved_targets"][1]["place_ee_xy"] == [0.06, 0.245]
        assert "place_ee_xy" not in notes["saved_targets"][0]

    asyncio.run(run())
    assert "target_x - 0.055" in _SKILL_CARDS["tall_side"]["steps"][1]

    # Verify side-tilted grasps skip XY place_ee offset, and broad furniture birdview reads anchor center
    ctx_side = _DriverContext(session=None, messages=[], log=lambda _e: None)
    ctx_side.note_depth(1, "eye", [-0.194, -0.038, 1.0], [-0.194, -0.038, 1.05], None)
    ctx_side.holding_likely = True
    ctx_side.update_held_offset([-0.196, -0.01, 1.01], tilt_deg=34.0)
    assert ctx_side.held_center_offset_xy is None

    async def run_broad():
        class _BroadSession:
            async def call_tool(self, name, args):
                return SimpleNamespace(
                    content=[
                        SimpleNamespace(
                            type="text",
                            text=json.dumps(
                                {
                                    "outcome": "completed",
                                    "camera": "birdview",
                                    "center_3d": [-0.08, -0.26, 0.91],
                                    "closest_3d": [-0.18, -0.30, 1.21],
                                    "points": [
                                        {"u": 1, "v": 1, "xyz": [-0.08, -0.26, 0.91]},
                                        {"u": 2, "v": 2, "xyz": [-0.18, -0.30, 1.21]},
                                    ],
                                }
                            ),
                        )
                    ]
                )

        c2 = _DriverContext(session=_BroadSession(), messages=[], log=lambda _e: None, holding_likely=True)
        await _handle_read_depth(
            c2, "b1", {"camera": "birdview", "region": {"x0": 0, "y0": 0, "x1": 10, "y1": 10}}
        )
        out_b = json.loads(c2.messages[-1]["content"])
        assert out_b["surface_center_xy"] == [-0.08, -0.26]
        assert c2.saved_targets[0]["world_xyz"][:2] == [-0.08, -0.26]

        # Reading held object/arm near/above ee_z on either eye_in_hand or birdview emits warning
        c2.current_ee_pos = [0.06, 0.24, 1.10]
        await _handle_read_depth(
            c2, "e1", {"camera": "robot0_eye_in_hand", "region": {"x0": 0, "y0": 0, "x1": 10, "y1": 10}}
        )
        out_h = json.loads(c2.messages[-1]["content"])
        assert "hit_held_object_or_gripper" in out_h.get("warning", "")
        assert len(c2.saved_targets) == 1
        c2.current_ee_pos = [-0.05, -0.25, 1.25]
        await _handle_read_depth(
            c2, "b2", {"camera": "birdview", "region": {"x0": 0, "y0": 0, "x1": 10, "y1": 10}}
        )
        out_b2 = json.loads(c2.messages[-1]["content"])
        assert "hit_held_object_or_gripper" in out_b2.get("warning", "")
        assert len(c2.saved_targets) == 1

        # Reject grasp_and_verify in 0 actions when too high above saved target
        c2.current_ee_pos = [-0.08, -0.26, 1.40]
        await _handle_grasp_and_verify(c2, "g_hi", {"close_acts": 3})
        out_ghi = json.loads(c2.messages[-1]["content"])
        assert out_ghi["outcome"] == "rejected" and out_ghi["acts_used"] == 0

    asyncio.run(run_broad())

    # Off-center birdview box straddling table + shallow dish snaps saved_targets to fg_center_xy
    class _DishSession:
        async def call_tool(self, name, args):
            pts = [{"u": i, "v": 0, "xyz": [0.09, 0.27, 0.900]} for i in range(11)]
            pts += [
                {"u": 11, "v": 0, "xyz": [0.05, 0.20, 0.907]},
                {"u": 12, "v": 0, "xyz": [0.06, 0.21, 0.908]},
                {"u": 13, "v": 0, "xyz": [0.07, 0.21, 0.908]},
                {"u": 14, "v": 0, "xyz": [0.06, 0.22, 0.909]},
                {"u": 15, "v": 0, "xyz": [0.00, 0.23, 0.950]},
            ]
            return SimpleNamespace(
                content=[
                    SimpleNamespace(
                        type="text",
                        text=json.dumps(
                            {
                                "outcome": "completed",
                                "camera": "birdview",
                                "center_3d": [0.073, 0.266, 0.917],
                                "closest_3d": [0.00, 0.23, 0.950],
                                "points": pts,
                            }
                        ),
                    )
                ]
            )

    c_dish = _DriverContext(session=_DishSession(), messages=[], log=lambda _e: None)
    asyncio.run(
        _handle_read_depth(
            c_dish, "fd1", {"camera": "birdview", "region": {"x0": 0, "y0": 0, "x1": 16, "y1": 16}}
        )
    )
    out_d = json.loads(c_dish.messages[-1]["content"])
    assert out_d["fg_center_xy"] == [0.06, 0.21]

    # Reject grasp_and_verify in 0 actions when tilted (>20 deg) and still at side pre-approach (>3.2 cm away)
    async def run_preapproach_guard():
        c_pre = _DriverContext(session=_DishSession(), messages=[], log=lambda _e: None)
        c_pre.saved_targets = [{"id": "d_side", "world_xyz": [-0.194, -0.039, 1.007]}]
        c_pre.current_ee_pos = [-0.246, -0.039, 1.007]
        c_pre.current_tilt_deg = 32.0
        await _handle_grasp_and_verify(c_pre, "g_pre", {"close_acts": 3})
        out_pre = json.loads(c_pre.messages[-1]["content"])
        assert out_pre["outcome"] == "rejected" and out_pre["acts_used"] == 0
        assert "still_at_side_preapproach" in out_pre["reason"]

        # Unrelated neighbor (>2cm in Y or tall=False) must NOT block grasp_and_verify on target
        c_nbr = _DriverContext(session=_DishSession(), messages=[], log=lambda _e: None)
        c_nbr.saved_targets = [
            {"id": "d_other", "camera": "birdview", "world_xyz": [-0.169, -0.010, 0.99], "tall": False}
        ]
        c_nbr.current_ee_pos = [-0.216, -0.035, 0.99]
        c_nbr.current_tilt_deg = 32.0
        await _handle_grasp_and_verify(c_nbr, "g_nbr", {"close_acts": 1})
        out_nbr = json.loads(c_nbr.messages[-1]["content"])
        assert out_nbr.get("outcome") != "rejected"

    asyncio.run(run_preapproach_guard())

    # Floor-elevation scene (floor_z ~ -0.035): depth targets below 0.50m are preserved,
    # tall birdview straddling floor anchors to fg_tall, and required_tall_clearance scales.
    class _TallFloorSession:
        async def call_tool(self, name, args):
            pts = [{"u": i, "v": 0, "xyz": [-0.19, -0.34, 0.00]} for i in range(6)]
            pts += [
                {"u": 6, "v": 0, "xyz": [-0.12, -0.24, 0.12]},
                {"u": 7, "v": 0, "xyz": [-0.11, -0.25, 0.132]},
                {"u": 8, "v": 0, "xyz": [-0.115, -0.245, 0.13]},
            ]
            return SimpleNamespace(
                content=[
                    SimpleNamespace(
                        type="text",
                        text=json.dumps(
                            {
                                "outcome": "completed",
                                "camera": "birdview",
                                "center_3d": [-0.19, -0.34, 0.00],
                                "closest_3d": [-0.11, -0.25, 0.132],
                                "points": pts,
                            }
                        ),
                    )
                ]
            )

    c_floor = _DriverContext(session=_TallFloorSession(), messages=[], log=lambda _e: None)
    c_floor.current_ee_pos = [-0.15, 0.0, 0.255]
    c_floor.current_floor_z = -0.035
    asyncio.run(
        _handle_read_depth(
            c_floor, "ft1", {"camera": "birdview", "region": {"x0": 84, "y0": 120, "x1": 100, "y1": 136}}
        )
    )
    assert len(c_floor.saved_targets) == 1
    assert c_floor.saved_targets[0]["world_xyz"][:2] == [-0.115, -0.245]
    c_floor.saved_targets.append({"id": "t2", "world_xyz": [0.01, 0.27, 0.10]})
    c_floor.grasped_target_id = "t1"
    assert c_floor.required_tall_clearance() == 0.34
    c_floor.saved_targets[1]["world_xyz"] = [0.01, 0.27, 0.38]
    assert c_floor.required_tall_clearance() == 0.46

    # Minor OSC Z-sag during dominant lateral carry must NOT trigger _is_blocked
    assert _is_blocked([0.0, 0.0, 0.47], [0.024, 0.019, 0.468], [0.03, 0.03, 0.016]) is False
    assert _is_blocked([0.0, 0.0, 0.47], [0.0, 0.0, 0.47], [0.0, 0.0, -0.03]) is True

    # Elevated birdview tall top (center[2] >= zs[0] + 0.50*span) anchors center XY rather than edge closest
    class _TallTopSession:
        async def call_tool(self, name, args):
            return SimpleNamespace(
                content=[
                    SimpleNamespace(
                        type="text",
                        text=json.dumps(
                            {
                                "outcome": "completed",
                                "camera": "birdview",
                                "center_3d": [-0.1258, -0.2366, 0.1331],
                                "closest_3d": [-0.1212, -0.2180, 0.1339],
                                "points": [
                                    {"u": 0, "v": 0, "xyz": [-0.13, -0.24, 0.0]},
                                    {"u": 1, "v": 1, "xyz": [-0.1258, -0.2366, 0.1331]},
                                    {"u": 2, "v": 2, "xyz": [-0.1212, -0.2180, 0.1339]},
                                ],
                            }
                        ),
                    )
                ]
            )

    c_top = _DriverContext(session=_TallTopSession(), messages=[], log=lambda _e: None)
    asyncio.run(
        _handle_read_depth(
            c_top, "ft2", {"camera": "birdview", "region": {"x0": 94, "y0": 128, "x1": 110, "y1": 143}}
        )
    )
    assert c_top.saved_targets[0]["world_xyz"][:2] == [-0.1258, -0.2366]

    # Backend full-res fg_center_3d overrides noisy shifted box center/closest on birdview
    class _FullResFgSession:
        async def call_tool(self, name, args):
            return SimpleNamespace(
                content=[
                    SimpleNamespace(
                        type="text",
                        text=json.dumps(
                            {
                                "outcome": "completed",
                                "camera": "birdview",
                                "center_3d": [-0.102, -0.215, 0.116],
                                "closest_3d": [-0.121, -0.218, 0.134],
                                "fg_center_3d": [-0.1209, -0.2421, 0.1227],
                                "points": [
                                    {"u": 0, "v": 0, "xyz": [-0.15, -0.25, 0.0]},
                                    {"u": 1, "v": 1, "xyz": [-0.102, -0.215, 0.134]},
                                ],
                            }
                        ),
                    )
                ]
            )

    c_fg3 = _DriverContext(session=_FullResFgSession(), messages=[], log=lambda _e: None)
    asyncio.run(
        _handle_read_depth(
            c_fg3, "fg3", {"camera": "birdview", "region": {"x0": 96, "y0": 130, "x1": 113, "y1": 146}}
        )
    )
    assert c_fg3.saved_targets[0]["world_xyz"][:2] == [-0.1209, -0.2421]
    # Forearm edge in birdview (> current_ee_pos[2] + 0.08) must not pollute saved_targets
    c_fg3.current_ee_pos = [-0.15, 0.0, 0.256]
    c_fg3.note_depth(2, "birdview", [-0.098, -0.189, 0.0], [-0.17, -0.098, 0.354], None)
    assert len(c_fg3.saved_targets) == 1

    # Hollow deep container (span>=0.08, rim_xy>=0.045, deep center) prefers center_3d over edge fg_center_3d
    class _HollowDeepSession:
        async def call_tool(self, name, args):
            return SimpleNamespace(
                content=[
                    SimpleNamespace(
                        type="text",
                        text=json.dumps(
                            {
                                "outcome": "completed",
                                "camera": "birdview",
                                "center_3d": [0.008, 0.295, 0.011],
                                "closest_3d": [0.073, 0.347, 0.142],
                                "fg_center_3d": [0.049, 0.304, 0.118],
                                "points": [
                                    {"u": 0, "v": 0, "xyz": [0.008, 0.295, 0.011]},
                                    {"u": 1, "v": 1, "xyz": [0.073, 0.347, 0.142]},
                                ],
                            }
                        ),
                    )
                ]
            )

    c_deep = _DriverContext(session=_HollowDeepSession(), messages=[], log=lambda _e: None)
    asyncio.run(
        _handle_read_depth(
            c_deep, "hd1", {"camera": "birdview", "region": {"x0": 151, "y0": 141, "x1": 165, "y1": 157}}
        )
    )
    assert c_deep.saved_targets[0]["world_xyz"][:2] == [0.008, 0.295]

    # Pre-grasp agentview read_depth warns about oblique +X face bias
    class _AgentViewSession:
        async def call_tool(self, name, args):
            return SimpleNamespace(
                content=[
                    SimpleNamespace(
                        type="text",
                        text=json.dumps(
                            {
                                "outcome": "completed",
                                "camera": "agentview",
                                "center_3d": [-0.091, -0.241, 0.069],
                                "closest_3d": [-0.093, -0.267, 0.113],
                                "points": [
                                    {"u": 0, "v": 0, "xyz": [-0.091, -0.241, 0.001]},
                                    {"u": 1, "v": 1, "xyz": [-0.093, -0.267, 0.113]},
                                ],
                            }
                        ),
                    )
                ]
            )

    c_av = _DriverContext(session=_AgentViewSession(), messages=[], log=lambda _e: None)
    asyncio.run(
        _handle_read_depth(
            c_av, "av1", {"camera": "agentview", "region": {"x0": 53, "y0": 98, "x1": 72, "y1": 141}}
        )
    )
    av_out = json.loads(c_av.messages[-1]["content"])
    assert "oblique_front_view" in av_out.get("warning", "")
    assert "applicable_skill" not in av_out and c_av.saved_targets == []

    # servo_to enforces gripper=1.0 while holding_likely even if stale partial gripper arg is supplied
    sent_grippers = []

    class _GripTrackSession:
        async def call_tool(self, name, args):
            sent_grippers.append(args["arms"]["robot0"].get("gripper"))
            return SimpleNamespace(
                content=[
                    SimpleNamespace(
                        type="text",
                        text=json.dumps(
                            {
                                "outcome": "completed",
                                "step": 10,
                                "arms": {"robot0": {"ee_pos": [0.0, 0.0, 0.35], "gripper_ratio": 0.34}},
                                "observation": {
                                    "step": 10,
                                    "proprio": {
                                        "arms": {"robot0": {"ee_z_above_floor_m": 0.38, "tilt_deg": 32.0}},
                                        "touching": [{"part": "left_finger", "other": "milk"}],
                                    },
                                },
                            }
                        ),
                    )
                ]
            )

    c_gt = _DriverContext(
        session=_GripTrackSession(),
        messages=[],
        log=lambda _e: None,
        current_ee_pos=[0.0, 0.0, 0.15],
        holding_likely=True,
    )
    asyncio.run(
        _handle_servo_to(c_gt, "sg1", {"x": 0.0, "y": 0.0, "z": 0.35, "max_acts": 1, "gripper": 0.19})
    )
    assert sent_grippers == [1.0]

    assert c_dish.saved_targets[0]["world_xyz"][:2] == [0.06, 0.21]


def test_servo_to_carry_z_sag_compensation_and_carry_notes():
    import asyncio
    from types import SimpleNamespace

    from driver.llm_agent import _DriverContext, _handle_servo_to

    cmd_dz_log: list[float] = []

    class _SagSession:
        def __init__(self):
            self.pos = [0.0, -0.25, 0.335]

        async def call_tool(self, name, args):
            dp = args["arms"]["robot0"]["delta_pos"]
            cmd_dz_log.append(dp[2])
            # Simulate steady -0.008 m OSC gravity sag during lateral carry
            sag = -0.008 if (abs(dp[0]) > 0.01 or abs(dp[1]) > 0.01) else 0.0
            self.pos = [self.pos[0] + dp[0], self.pos[1] + dp[1], self.pos[2] + dp[2] + sag]
            return SimpleNamespace(
                content=[
                    SimpleNamespace(
                        type="text",
                        text=json.dumps(
                            {
                                "outcome": "completed",
                                "step": 10,
                                "arms": {"robot0": {"ee_pos": list(self.pos), "gripper_ratio": 0.34}},
                                "observation": {
                                    "step": 10,
                                    "proprio": {
                                        "arms": {
                                            "robot0": {
                                                "ee_z_above_floor_m": self.pos[2] + 0.035,
                                                "tilt_deg": 35.0,
                                            }
                                        },
                                        "touching": [{"part": "left_finger", "other": "milk"}],
                                    },
                                },
                            }
                        ),
                    )
                ]
            )

    ctx = _DriverContext(
        session=_SagSession(),
        messages=[],
        log=lambda _e: None,
        current_ee_pos=[0.0, -0.25, 0.335],
        current_floor_z=-0.035,
        current_tilt_deg=35.0,
        current_gripper_ratio=0.34,
        holding_likely=True,
        grasped_target_id="t1",
        saved_targets=[{"id": "t2", "camera": "birdview", "world_xyz": [0.0, 0.25, 0.12]}],
    )
    notes = ctx.state_notes()
    assert notes["carry_step_limit_m"] == 0.05
    assert notes["carry_world_z"] == round(-0.035 + ctx.required_tall_clearance() + 0.035, 3)

    asyncio.run(
        _handle_servo_to(ctx, "sag1", {"x": 0.0, "y": 0.25, "z": 0.34, "max_acts": 12, "step_limit_m": 0.05})
    )
    out = json.loads(ctx.messages[-1]["content"])
    assert out["acts_used"] == 10
    assert out["reached"] is True
    assert ctx.current_ee_pos[2] >= 0.335
    assert max(cmd_dz_log) > 0.010

    # Descent ignores z_trim; once overhead dest (dist_xy_m <= 0.045), min_carry_z_above_floor_m clears
    assert "min_carry_z_above_floor_m" not in ctx.state_notes()
    cmd_dz_log.clear()
    asyncio.run(
        _handle_servo_to(ctx, "desc1", {"x": 0.0, "y": 0.25, "z": 0.24, "max_acts": 3, "step_limit_m": 0.05})
    )
    assert len(cmd_dz_log) == 2 and all(dz < -0.04 for dz in cmd_dz_log)
    out_desc = json.loads(ctx.messages[-1]["content"])
    assert out_desc["reached"] is True and "placement_ready" in out_desc


def test_read_depth_rejects_clipped_edge_box():
    import asyncio
    from types import SimpleNamespace

    from driver.llm_agent import _DriverContext, _handle_read_depth

    class _ClippedSession:
        async def call_tool(self, name, args):
            return SimpleNamespace(
                content=[
                    SimpleNamespace(
                        type="text",
                        text=json.dumps(
                            {
                                "outcome": "completed",
                                "camera": "birdview",
                                "center_3d": [-0.117, 0.248, 0.0],
                                "closest_3d": [-0.084, 0.199, 0.142],
                                "points": [
                                    {"u": 145, "v": 128, "xyz": [-0.15, 0.20, 0.0]},
                                    {"u": 161, "v": 128, "xyz": [-0.15, 0.29, 0.0]},
                                    {"u": 153, "v": 136, "xyz": [-0.117, 0.248, 0.0]},
                                    {"u": 148, "v": 143, "xyz": [-0.084, 0.199, 0.142]},
                                    {"u": 158, "v": 143, "xyz": [-0.084, 0.270, 0.135]},
                                ],
                            }
                        ),
                    )
                ]
            )

    c_clip = _DriverContext(session=_ClippedSession(), messages=[], log=lambda _e: None)
    asyncio.run(
        _handle_read_depth(
            c_clip, "cl1", {"camera": "birdview", "region": {"x0": 145, "y0": 128, "x1": 161, "y1": 144}}
        )
    )
    out = json.loads(c_clip.messages[-1]["content"])
    assert "clipped_edge_box" in out.get("warning", "")
    assert "dv=+" in out["warning"]
    assert c_clip.saved_targets == []

    # Solid off-center tall object (fg_is_solid=True) is NOT suppressed by hollow_deep
    class _SolidOffCenterSession:
        async def call_tool(self, name, args):
            return SimpleNamespace(
                content=[
                    SimpleNamespace(
                        type="text",
                        text=json.dumps(
                            {
                                "outcome": "completed",
                                "camera": "birdview",
                                "center_3d": [-0.156, -0.267, 0.0],
                                "closest_3d": [-0.121, -0.218, 0.130],
                                "fg_center_3d": [-0.125, -0.242, 0.122],
                                "fg_is_solid": True,
                                "points": [
                                    {"u": 88, "v": 120, "xyz": [-0.19, -0.30, 0.0]},
                                    {"u": 100, "v": 132, "xyz": [-0.156, -0.267, 0.0]},
                                    {"u": 106, "v": 138, "xyz": [-0.121, -0.218, 0.130]},
                                    {"u": 110, "v": 140, "xyz": [-0.124, -0.240, 0.128]},
                                ],
                            }
                        ),
                    )
                ]
            )

    c_solid = _DriverContext(session=_SolidOffCenterSession(), messages=[], log=lambda _e: None)
    asyncio.run(
        _handle_read_depth(
            c_solid, "so1", {"camera": "birdview", "region": {"x0": 88, "y0": 120, "x1": 112, "y1": 144}}
        )
    )
    assert c_solid.saved_targets[0]["world_xyz"][:2] == [-0.125, -0.242]

    # Holding-phase rim-clipped container (center on rim wall z=0.135) warns clipped_edge_box;
    # centered container saves pit center_3d as surface_center_xy
    class _RimClippedCarrySession:
        def __init__(self, shifted: bool):
            self.shifted = shifted

        async def call_tool(self, name, args):
            pts = (
                [
                    {"u": 146, "v": 127, "xyz": [-0.19, 0.20, 0.0]},
                    {"u": 154, "v": 127, "xyz": [-0.19, 0.25, 0.0]},
                    {"u": 146, "v": 143, "xyz": [-0.09, 0.20, 0.138]},
                    {"u": 161, "v": 151, "xyz": [-0.03, 0.30, 0.059]},
                ]
                if self.shifted
                else [
                    {"u": 145, "v": 137, "xyz": [-0.12, 0.20, 0.0]},
                    {"u": 153, "v": 145, "xyz": [-0.01, 0.26, 0.011]},
                    {"u": 161, "v": 145, "xyz": [-0.01, 0.30, 0.078]},
                    {"u": 153, "v": 153, "xyz": [0.05, 0.26, 0.095]},
                    {"u": 161, "v": 161, "xyz": [0.10, 0.30, 0.0]},
                ]
            )
            return SimpleNamespace(
                content=[
                    SimpleNamespace(
                        type="text",
                        text=json.dumps(
                            {
                                "outcome": "completed",
                                "camera": "birdview",
                                "center_3d": (
                                    [-0.093, 0.278, 0.135] if self.shifted else [0.008, 0.286, 0.008]
                                ),
                                "closest_3d": [-0.084, 0.180, 0.142],
                                "fg_center_3d": (
                                    [-0.050, 0.259, 0.125] if self.shifted else [-0.007, 0.258, 0.123]
                                ),
                                "fg_is_solid": False,
                                "points": pts,
                            }
                        ),
                    )
                ]
            )

    c_rc = _DriverContext(
        session=_RimClippedCarrySession(shifted=True),
        messages=[],
        log=lambda _e: None,
        current_ee_pos=[-0.13, -0.23, 0.335],
        holding_likely=True,
    )
    asyncio.run(
        _handle_read_depth(
            c_rc, "rc1", {"camera": "birdview", "region": {"x0": 145, "y0": 127, "x1": 169, "y1": 151}}
        )
    )
    out_rc = json.loads(c_rc.messages[-1]["content"])
    assert "clipped_edge_box" in out_rc.get("warning", "") and "surface_center_xy" not in out_rc
    assert c_rc.saved_targets == []

    c_ok = _DriverContext(
        session=_RimClippedCarrySession(shifted=False),
        messages=[],
        log=lambda _e: None,
        current_ee_pos=[-0.13, -0.23, 0.335],
        current_floor_z=-0.035,
        current_tilt_deg=35.0,
        current_gripper_ratio=0.34,
        holding_likely=True,
    )
    asyncio.run(
        _handle_read_depth(
            c_ok, "rc2", {"camera": "birdview", "region": {"x0": 145, "y0": 137, "x1": 169, "y1": 161}}
        )
    )
    out_ok = json.loads(c_ok.messages[-1]["content"])
    assert "warning" not in out_ok and out_ok["surface_center_xy"] == [0.008, 0.286]
    assert out_ok["carry_step_limit_m"] == 0.05 and "carry_world_z" in out_ok
    assert c_ok.saved_targets[0]["world_xyz"][:2] == [0.008, 0.286]

    # Tight tall-object crop (pts misses floor, zs[0] >= floor_z + 0.06) uses floor_z -> tall_side
    # and subsequent robot0_eye_in_hand close-up preserves tall_side instead of downgrading.
    class _TightTallSession:
        async def call_tool(self, name, args):
            cam = args["camera"]
            if cam == "birdview":
                fb = {
                    "outcome": "completed",
                    "camera": "birdview",
                    "center_3d": [-0.20, -0.038, 0.994],
                    "closest_3d": [-0.197, -0.041, 1.057],
                    "full_min_z": 0.900,
                    "points": [
                        {"u": 120, "v": 124, "xyz": [-0.20, -0.038, 0.994]},
                        {"u": 124, "v": 128, "xyz": [-0.197, -0.041, 1.057]},
                    ],
                }
            else:
                fb = {
                    "outcome": "completed",
                    "camera": "robot0_eye_in_hand",
                    "center_3d": [-0.195, -0.035, 0.900],
                    "closest_3d": [-0.197, -0.040, 0.985],
                    "points": [
                        {"u": 115, "v": 125, "xyz": [-0.195, -0.035, 0.900]},
                        {"u": 125, "v": 135, "xyz": [-0.197, -0.040, 0.985]},
                    ],
                }
            return SimpleNamespace(content=[SimpleNamespace(type="text", text=json.dumps(fb))])

    c_tt = _DriverContext(session=_TightTallSession(), messages=[], log=lambda _e: None)
    c_tt.current_floor_z = 0.900
    asyncio.run(
        _handle_read_depth(
            c_tt, "tt1", {"camera": "birdview", "region": {"x0": 116, "y0": 120, "x1": 128, "y1": 132}}
        )
    )
    out_tt = json.loads(c_tt.messages[-1]["content"])
    assert out_tt["applicable_skill"]["skill"] == "tall_side_grasp"
    assert out_tt["geom_hint"]["height_span_m"] >= 0.15
    assert c_tt.saved_targets[0].get("tall") is True

    asyncio.run(
        _handle_read_depth(
            c_tt,
            "tt2",
            {"camera": "robot0_eye_in_hand", "region": {"x0": 111, "y0": 120, "x1": 137, "y1": 146}},
        )
    )
    out_eye = json.loads(c_tt.messages[-1]["content"])
    assert out_eye["applicable_skill"]["skill"] == "tall_side_grasp"

    # Tall fixture (>0.25m, e.g. cabinet/drawer top) marks is_tall_fixture and omits tall_side_grasp/mid_z
    class _FixtureSession:
        async def call_tool(self, name, args):
            return SimpleNamespace(
                content=[
                    SimpleNamespace(
                        type="text",
                        text=json.dumps(
                            {
                                "outcome": "completed",
                                "camera": "birdview",
                                "center_3d": [0.009, -0.264, 1.126],
                                "closest_3d": [-0.064, -0.336, 1.127],
                                "points": [
                                    {"u": 72, "v": 150, "xyz": [-0.064, -0.336, 1.127]},
                                    {"u": 96, "v": 174, "xyz": [0.050, -0.210, 0.860]},
                                ],
                            }
                        ),
                    )
                ]
            )

    c_fix = _DriverContext(session=_FixtureSession(), messages=[], log=lambda _e: None)
    asyncio.run(
        _handle_read_depth(
            c_fix, "fx1", {"camera": "birdview", "region": {"x0": 72, "y0": 150, "x1": 96, "y1": 174}}
        )
    )
    out_fx = json.loads(c_fix.messages[-1]["content"])
    assert out_fx["geom_hint"]["is_tall_fixture"] is True
    assert "applicable_skill" not in out_fx and "mid_z" not in out_fx["geom_hint"]
    assert out_fx["surface_center_xy"] == [0.009, -0.264]
    assert c_fix.saved_targets[0]["world_xyz"] == [0.009, -0.264, 1.127]

    # Broad elevated plateau (0.16..0.25m, e.g. 0.227m cabinet top) -> is_tall_fixture;
    # straddling gap between raised fixtures (floor center, span > 0.20) -> clipped_edge_box, not saved
    class _PlateauAndGapSession:
        def __init__(self, gap: bool):
            self.gap = gap

        async def call_tool(self, name, args):
            if self.gap:
                fb = {
                    "outcome": "completed",
                    "camera": "birdview",
                    "center_3d": [-0.1015, -0.3296, 0.8999],
                    "closest_3d": [-0.1855, -0.3155, 1.2109],
                    "fg_center_3d": [-0.1106, -0.2736, 1.1518],
                    "fg_is_solid": False,
                    "points": [
                        {"u": 66, "v": 130, "xyz": [-0.185, -0.315, 1.205]},
                        {"u": 79, "v": 132, "xyz": [-0.175, -0.300, 1.180]},
                        {"u": 79, "v": 142, "xyz": [-0.1015, -0.3296, 0.8999]},
                        {"u": 79, "v": 152, "xyz": [-0.020, -0.310, 1.1266]},
                    ],
                }
            else:
                fb = {
                    "outcome": "completed",
                    "camera": "birdview",
                    "center_3d": [-0.0151, -0.2880, 1.1264],
                    "closest_3d": [-0.0878, -0.3425, 1.1266],
                    "points": [
                        {"u": 70, "v": 148, "xyz": [-0.08, -0.34, 1.1266]},
                        {"u": 80, "v": 154, "xyz": [-0.02, -0.30, 1.1265]},
                        {"u": 80, "v": 160, "xyz": [-0.015, -0.288, 1.1264]},
                        {"u": 88, "v": 160, "xyz": [0.02, -0.26, 1.1264]},
                        {"u": 88, "v": 168, "xyz": [0.05, -0.23, 0.8999]},
                    ],
                }
            return SimpleNamespace(content=[SimpleNamespace(type="text", text=json.dumps(fb))])

    c_plat = _DriverContext(session=_PlateauAndGapSession(gap=False), messages=[], log=lambda _e: None)
    asyncio.run(
        _handle_read_depth(
            c_plat, "pl1", {"camera": "birdview", "region": {"x0": 68, "y0": 146, "x1": 92, "y1": 170}}
        )
    )
    out_pl = json.loads(c_plat.messages[-1]["content"])
    assert out_pl["geom_hint"]["is_tall_fixture"] is True
    assert out_pl["surface_center_xy"] == [-0.0151, -0.288]
    assert out_pl["surface_top_z"] == 1.1266

    c_gap = _DriverContext(session=_PlateauAndGapSession(gap=True), messages=[], log=lambda _e: None)
    asyncio.run(
        _handle_read_depth(
            c_gap, "gp1", {"camera": "birdview", "region": {"x0": 66, "y0": 130, "x1": 92, "y1": 154}}
        )
    )
    out_gp = json.loads(c_gap.messages[-1]["content"])
    assert "clipped_edge_box" in out_gp.get("warning", "")
    assert "surface_center_xy" not in out_gp and "is_tall_fixture" not in out_gp["geom_hint"]
    assert c_gap.saved_targets == []

    from driver.llm_agent import SYSTEM_PROMPT

    assert "pick cup" in SYSTEM_PROMPT.format(task="pick cup")

    # Reject premature gripper=0.0 release in 0 actions when still holding far from destination
    class _NoReleaseSession:
        def __init__(self):
            self.calls = 0

        async def call_tool(self, name, args):
            self.calls += 1
            return SimpleNamespace(
                content=[
                    SimpleNamespace(
                        type="text",
                        text=json.dumps(
                            {
                                "outcome": "completed",
                                "step": 20,
                                "arms": {"robot0": {"ee_pos": [-0.01, 0.28, 0.20], "gripper_ratio": 0.0}},
                                "observation": {
                                    "step": 20,
                                    "proprio": {"arms": {"robot0": {"ee_z_above_floor_m": 0.20}}},
                                },
                            }
                        ),
                    )
                ]
            )

    rel_sess = _NoReleaseSession()
    c_rel = _DriverContext(
        session=rel_sess,
        messages=[],
        log=lambda _e: None,
        current_ee_pos=[0.15, 0.02, 0.33],
        holding_likely=True,
        grasped_target_id="t1",
        saved_targets=[
            {"id": "t1", "turn": 2, "camera": "birdview", "world_xyz": [-0.13, -0.21, 0.06]},
            {"id": "t2", "turn": 3, "camera": "birdview", "world_xyz": [0.12, 0.07, 0.0]},
            {"id": "t3", "turn": 19, "camera": "birdview", "world_xyz": [-0.01, 0.28, 0.01]},
        ],
        action_history=[{"turn": 18, "outcome": "completed"}],
    )
    asyncio.run(
        _handle_act(c_rel, "rel_bad", {"arms": {"robot0": {"delta_pos": [0, 0, 0], "gripper": 0.0}}})
    )
    out_rel = json.loads(c_rel.messages[-1]["content"])
    assert out_rel["outcome"] == "rejected" and out_rel["acts_used"] == 0
    assert "premature_midair_release" in out_rel["reason"] and rel_sess.calls == 0

    c_rel.current_ee_pos = [-0.01, 0.28, 0.20]
    asyncio.run(
        _handle_act(c_rel, "rel_ok", {"arms": {"robot0": {"delta_pos": [0, 0, 0], "gripper": 0.0}}})
    )
    assert rel_sess.calls == 1 and c_rel.holding_likely is False

    # Border-clipped solid corner (fg_is_solid=True but fg touches box border) -> clipped_edge_box
    class _BorderClippedSolidSession:
        async def call_tool(self, name, args):
            return SimpleNamespace(
                content=[
                    SimpleNamespace(
                        type="text",
                        text=json.dumps(
                            {
                                "outcome": "completed",
                                "camera": "birdview",
                                "center_3d": [-0.0204, -0.1602, -0.0001],
                                "closest_3d": [-0.1114, -0.2378, 0.1179],
                                "fg_center_3d": [-0.1075, -0.2308, 0.1126],
                                "fg_is_solid": True,
                                "points": [
                                    {"u": 102, "v": 137, "xyz": [-0.1114, -0.2378, 0.1179]},
                                    {"u": 108, "v": 137, "xyz": [-0.1078, -0.1893, -0.0001]},
                                    {"u": 102, "v": 143, "xyz": [-0.0495, -0.2476, -0.0001]},
                                    {"u": 114, "v": 149, "xyz": [0.0087, -0.1311, -0.0001]},
                                ],
                            }
                        ),
                    )
                ]
            )

    c_bc = _DriverContext(session=_BorderClippedSolidSession(), messages=[], log=lambda _e: None)
    asyncio.run(
        _handle_read_depth(
            c_bc, "bc1", {"camera": "birdview", "region": {"x0": 102, "y0": 137, "x1": 120, "y1": 155}}
        )
    )
    out_bc = json.loads(c_bc.messages[-1]["content"])
    assert "clipped_edge_box" in out_bc.get("warning", "") and c_bc.saved_targets == []

    # Reject additional +Y pitch delta_quat in 0 actions when already at side-grasp tilt (>=29 deg)
    c_bc.current_tilt_deg = 34.5
    asyncio.run(
        _handle_act(
            c_bc,
            "tilt_dup",
            {"arms": {"robot0": {"delta_pos": [0, 0, 0], "delta_quat": [0.987, 0, 0.16, 0], "gripper": 0.0}}},
        )
    )
    out_td = json.loads(c_bc.messages[-1]["content"])
    assert out_td["outcome"] == "rejected" and out_td["acts_used"] == 0
    assert "already_tilted" in out_td["reason"]

    # Precision grasp servo (not holding_likely, step_limit_m <= 0.045) converges within 0.008m
    class _PrecisionApproachSession:
        def __init__(self):
            self.pos = [-0.266, -0.035, 0.991]

        async def call_tool(self, name, args):
            dp = args["arms"]["robot0"]["delta_pos"]
            self.pos = [self.pos[k] + dp[k] for k in range(3)]
            return SimpleNamespace(
                content=[
                    SimpleNamespace(
                        type="text",
                        text=json.dumps(
                            {
                                "outcome": "completed",
                                "step": 10,
                                "arms": {"robot0": {"ee_pos": list(self.pos), "gripper_ratio": 0.0}},
                                "observation": {
                                    "step": 10,
                                    "proprio": {"arms": {"robot0": {"ee_z_above_floor_m": 0.091}}},
                                },
                            }
                        ),
                    )
                ]
            )

    c_prec = _DriverContext(
        session=_PrecisionApproachSession(),
        messages=[],
        log=lambda _e: None,
        current_ee_pos=[-0.266, -0.035, 0.991],
    )
    asyncio.run(
        _handle_servo_to(
            c_prec, "pr1", {"x": -0.215, "y": -0.035, "z": 0.991, "max_acts": 6, "step_limit_m": 0.04}
        )
    )
    out_pr = json.loads(c_prec.messages[-1]["content"])
    assert out_pr["reached"] is True and out_pr["acts_used"] == 2
    assert abs(c_prec.current_ee_pos[0] - (-0.215)) < 0.008

    # Lower skirt pixel on border (< 50% height span) must NOT trigger border_clipped when fg_is_solid=True
    class _SkirtBorderSolidSession:
        async def call_tool(self, name, args):
            return SimpleNamespace(
                content=[
                    SimpleNamespace(
                        type="text",
                        text=json.dumps(
                            {
                                "outcome": "completed",
                                "camera": "birdview",
                                "center_3d": [-0.2102, -0.0782, 0.8999],
                                "closest_3d": [-0.2157, -0.0346, 1.0576],
                                "fg_center_3d": [-0.2156, -0.0350, 1.0023],
                                "fg_is_solid": True,
                                "full_min_z": 0.8999,
                                "points": [
                                    {"u": 108, "v": 118, "xyz": [-0.265, -0.132, 0.8999]},
                                    {"u": 124, "v": 123, "xyz": [-0.227, -0.023, 0.9730]},
                                    {"u": 113, "v": 129, "xyz": [-0.192, -0.096, 0.8999]},
                                    {"u": 124, "v": 134, "xyz": [-0.156, -0.024, 0.8999]},
                                ],
                            }
                        ),
                    )
                ]
            )

    c_sk = _DriverContext(session=_SkirtBorderSolidSession(), messages=[], log=lambda _e: None)
    asyncio.run(
        _handle_read_depth(
            c_sk, "sk1", {"camera": "birdview", "region": {"x0": 108, "y0": 118, "x1": 124, "y1": 134}}
        )
    )
    out_sk = json.loads(c_sk.messages[-1]["content"])
    assert "warning" not in out_sk
    assert out_sk["applicable_skill"]["skill"] == "tall_side_grasp"
    assert c_sk.saved_targets[0]["world_xyz"][:2] == [-0.2156, -0.035]

    # Slanted/uneven fixture (top_z - center_z >= 0.022, not flat plateau) -> warns and skips saved_targets
    class _SlantedFixtureSession:
        async def call_tool(self, name, args):
            return SimpleNamespace(
                content=[
                    SimpleNamespace(
                        type="text",
                        text=json.dumps(
                            {
                                "outcome": "completed",
                                "camera": "birdview",
                                "center_3d": [-0.2088, -0.2678, 1.1811],
                                "closest_3d": [-0.2768, -0.3100, 1.2425],
                                "points": [
                                    {"u": 70, "v": 114, "xyz": [-0.2768, -0.3100, 1.2425]},
                                    {"u": 82, "v": 122, "xyz": [-0.2200, -0.2700, 1.1900]},
                                    {"u": 82, "v": 126, "xyz": [-0.2088, -0.2678, 1.1811]},
                                    {"u": 94, "v": 138, "xyz": [-0.1500, -0.2200, 0.8999]},
                                ],
                            }
                        ),
                    )
                ]
            )

    c_sl = _DriverContext(session=_SlantedFixtureSession(), messages=[], log=lambda _e: None)
    asyncio.run(
        _handle_read_depth(
            c_sl, "sl1", {"camera": "birdview", "region": {"x0": 70, "y0": 114, "x1": 94, "y1": 138}}
        )
    )
    out_sl = json.loads(c_sl.messages[-1]["content"])
    assert "uneven_or_slanted_surface" in out_sl.get("warning", "")
    assert "surface_center_xy" not in out_sl and c_sl.saved_targets == []

    # Full-resolution fg_border_shift triggers clipped_edge_box even if 4x4 sparse points missed border
    class _FullResBorderClipSession:
        async def call_tool(self, name, args):
            return SimpleNamespace(
                content=[
                    SimpleNamespace(
                        type="text",
                        text=json.dumps(
                            {
                                "outcome": "completed",
                                "camera": "birdview",
                                "center_3d": [0.0087, -0.2476, -0.0001],
                                "closest_3d": [-0.1114, -0.2565, 0.1183],
                                "fg_center_3d": [-0.1071, -0.2404, 0.1121],
                                "fg_is_solid": True,
                                "fg_border_shift": [-4, -18],
                                "points": [
                                    {"u": 98, "v": 145, "xyz": [-0.08, -0.25, 0.05]},
                                    {"u": 106, "v": 145, "xyz": [-0.01, -0.18, -0.0001]},
                                    {"u": 98, "v": 153, "xyz": [0.02, -0.24, -0.0001]},
                                    {"u": 106, "v": 153, "xyz": [0.03, -0.18, -0.0001]},
                                ],
                            }
                        ),
                    )
                ]
            )

    c_fbc = _DriverContext(session=_FullResBorderClipSession(), messages=[], log=lambda _e: None)
    asyncio.run(
        _handle_read_depth(
            c_fbc, "fbc1", {"camera": "birdview", "region": {"x0": 91, "y0": 137, "x1": 113, "y1": 161}}
        )
    )
    out_fbc = json.loads(c_fbc.messages[-1]["content"])
    assert "clipped_edge_box" in out_fbc.get("warning", "") and "dv=-18" in out_fbc["warning"]
    assert c_fbc.saved_targets == []


def test_grasp_and_verify_completes_active_close_and_rejects_midlift_snap():
    class _RampSession:
        def __init__(self, ratios: list[float], touch_at_end: bool = False):
            self.ratios = list(ratios)
            self.touch_at_end = touch_at_end
            self.idx = 0

        async def call_tool(self, name, args):
            r = self.ratios[min(self.idx, len(self.ratios) - 1)]
            dz = args["arms"]["robot0"]["delta_pos"][2]
            is_lift = dz > 0.0
            touch = ["obj"] if (self.touch_at_end and is_lift) else []
            self.idx += 1
            return SimpleNamespace(
                content=[
                    SimpleNamespace(
                        type="text",
                        text=json.dumps(
                            {
                                "outcome": "completed",
                                "arms": {"robot0": {"ee_pos": [0.0, 0.2, 0.95 + dz], "gripper_ratio": r}},
                                "touching": touch,
                            }
                        ),
                    )
                ]
            )

    # Active close 0.0 -> 0.13 -> 0.24 -> 0.41 must NOT break early at idx=1 (0.24)
    c_ok = _DriverContext(
        session=_RampSession([0.133, 0.240, 0.410, 0.412, 0.412], touch_at_end=False),
        messages=[],
        log=lambda _e: None,
        current_gripper_ratio=0.001,
    )
    asyncio.run(_handle_grasp_and_verify(c_ok, "g_ok", {"close_acts": 3, "lift_m": 0.03}))
    out_ok = json.loads(c_ok.messages[-1]["content"])
    assert out_ok["grasp_result"] == "held" and out_ok["acts_used"] >= 4

    # Empty ramp reaching 0.97 on 4th settle close must catch missed_empty without lifting
    c_emp = _DriverContext(
        session=_RampSession([0.133, 0.240, 0.650, 0.975]),
        messages=[],
        log=lambda _e: None,
        current_gripper_ratio=0.001,
    )
    asyncio.run(_handle_grasp_and_verify(c_emp, "g_emp", {"close_acts": 3, "lift_m": 0.03}))
    out_emp = json.loads(c_emp.messages[-1]["content"])
    assert out_emp["grasp_result"] == "missed_empty" and c_emp.holding_likely is False

    # If pre_lift is still closing (0.24) and snaps -> 0.90 during lift with no contact, reject as empty
    c_snap = _DriverContext(
        session=_RampSession([0.130, 0.240, 0.904], touch_at_end=False),
        messages=[],
        log=lambda _e: None,
        current_gripper_ratio=0.001,
    )
    asyncio.run(_handle_grasp_and_verify(c_snap, "g_snap", {"close_acts": 2, "lift_m": 0.03}))
    out_snap = json.loads(c_snap.messages[-1]["content"])
    assert out_snap["grasp_result"] == "missed_empty" and c_snap.holding_likely is False

    # Carry-phase depth reads must never overwrite pre-grasp birdview saved_targets
    c_hold = _DriverContext(session=_RampSession([0.41]), messages=[], log=lambda _e: None)
    c_hold.note_depth(2, "birdview", [0.068, 0.216, 0.907], [0.068, 0.216, 0.915], {})
    c_hold.note_depth(3, "birdview", [-0.086, 0.210, 0.907], [-0.086, 0.210, 0.920], {})
    c_hold.holding_likely = True
    c_hold.grasped_target_id = "t2"
    c_hold.note_depth(18, "robot0_eye_in_hand", [0.109, 0.214, 0.908], [0.109, 0.214, 0.916], {})
    c_hold.note_depth(18, "birdview", [0.105, 0.215, 0.908], [0.105, 0.215, 0.916], {})
    assert len(c_hold.saved_targets) == 2
    assert c_hold.saved_targets[0]["world_xyz"] == [0.068, 0.216, 0.915]
