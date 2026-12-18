"""Sim-tier offline test for dual-arm reBot-Arm-T701-HT MuJoCo backend via Session."""

from __future__ import annotations

import asyncio
import json
import sys
import urllib.request

import pytest
import yaml

from environments.registry import DEFAULT_CONFIG_ROOT, load_episode, t701_asset_paths
from recording.artifacts import RecordingSink
from recording.events import EventEmitter
from recording.frames import frames_to_png
from recording.live_viewer import LiveViewerServer
from session.session import Budgets, Session

pytestmark = pytest.mark.sim

_CONFIG = DEFAULT_CONFIG_ROOT / "environments" / "t701.yaml"
_URDF_PATH, _MESH_DIR = t701_asset_paths(yaml.safe_load(_CONFIG.read_text(encoding="utf-8")))


def _move_dual(
    session: Session,
    tgt_r: list[float],
    tgt_l: list[float],
    grip_r: float,
    grip_l: float,
    step_m: float = 0.04,
) -> dict:
    obs = session.observe()
    cur_r = obs["proprio"]["arms"]["robot0"]["ee_pos"]
    cur_l = obs["proprio"]["arms"]["robot1"]["ee_pos"]
    out = {}
    for _ in range(14):
        dr = [tgt_r[k] - cur_r[k] for k in range(3)]
        dl = [tgt_l[k] - cur_l[k] for k in range(3)]
        if max(*(abs(v) for v in dr), *(abs(v) for v in dl)) < 0.008:
            break
        delta_r = [max(-step_m, min(step_m, v)) for v in dr]
        delta_l = [max(-step_m, min(step_m, v)) for v in dl]
        out = session.act(
            {
                "arms": {
                    "robot0": {"delta_pos": delta_r, "gripper": grip_r},
                    "robot1": {"delta_pos": delta_l, "gripper": grip_l},
                }
            }
        )
        assert out["outcome"] in ("completed", "partial"), out
        cur_r = out["arms"]["robot0"]["ee_pos"]
        cur_l = out["arms"]["robot1"]["ee_pos"]
    return out


@pytest.mark.parametrize("short_horizon", [False, True], ids=["pick_place", "horizon"])
def test_t701_scripted_pick_place_via_session(tmp_path, short_horizon):
    mj = pytest.importorskip("mujoco")
    if not hasattr(mj, "MjSpec"):
        pytest.skip("T701 backend requires MuJoCo >= 3.2 (MjSpec); run in mujoco_t701 env")
    if not _URDF_PATH.is_file() or not _MESH_DIR.is_dir():
        pytest.skip("T701 URDF/meshes not available")

    bundle = load_episode("t701", "t701_pick_place", seed=0, depth_images=True)
    assert bundle.control_profile.arm_ids == ("robot0", "robot1")

    viewer = LiveViewerServer(port=0)
    viewer_url = viewer.start()
    emitter = EventEmitter()
    out_dir = tmp_path / "t701_out"
    sink = RecordingSink(out_dir)
    emitter.subscribe(sink.on_event)
    emitter.subscribe(viewer.on_event)
    session = Session(
        backend=bundle.backend,
        budgets=Budgets(
            model_actions=int(bundle.budgets["model_actions"]),
            native_steps=int(bundle.budgets["native_steps"]),
            wall_seconds=float(bundle.budgets["wall_seconds"]),
            depth_queries=int(bundle.budgets.get("depth_queries", 24)),
        ),
        emitter=emitter,
        sink=sink,
        renderer=frames_to_png,
        briefing=bundle.briefing,
        on_frames=viewer.on_frames,
        on_live_rgb=viewer.on_rgb_frames,
    )
    try:
        obs0 = session.observe()
        if short_horizon:
            backend = session.backend
            backend._horizon = 3
            action = {"arms": {"robot0": {}, "robot1": {}}}
            assert session.act(action)["step"] == 3
            assert backend.native_step_remaining() == 0
            assert session.native_steps_used == 3
            assert session.stop_reason == "native_step_budget_exhausted"
            assert session.act(action)["reason"] == "episode_ended"
            assert session.native_steps_used == 3
            return
        assert set(obs0["cameras"].keys()) == {
            "agentview",
            "birdview",
            "robot0_eye_in_hand",
            "robot0_eye_in_hand_depth",
            "robot1_eye_in_hand",
            "robot1_eye_in_hand_depth",
        }
        for aid in ("robot0", "robot1"):
            assert obs0["proprio"]["arms"][aid]["tilt_deg"] < 5.0

        dq = session.read_depth("birdview", {"x0": 80, "y0": 120, "x1": 105, "y1": 145})
        assert dq["outcome"] == "completed"
        assert "per_arm" in dq["rel"] and {"robot0", "robot1"} <= set(dq["rel"]["per_arm"])

        cr = [float(v) for v in session.backend._cube_r_init]  # noqa: SLF001
        cl = [float(v) for v in session.backend._cube_l_init]  # noqa: SLF001
        tr = [float(v) for v in session.backend._target_r]  # noqa: SLF001
        tl = [float(v) for v in session.backend._target_l]  # noqa: SLF001

        _move_dual(session, [cr[0], cr[1], 0.11], [cl[0], cl[1], 0.11], 0.0, 0.0)
        _move_dual(session, [cr[0], cr[1], 0.022], [cl[0], cl[1], 0.022], 0.0, 0.0, step_m=0.03)
        res_c = {}
        for _ in range(3):
            res_c = session.act(
                {
                    "arms": {
                        "robot0": {"delta_pos": [0.0, 0.0, 0.0], "gripper": 1.0},
                        "robot1": {"delta_pos": [0.0, 0.0, 0.0], "gripper": 1.0},
                    }
                }
            )
        for aid in ("robot0", "robot1"):
            assert 0.35 < res_c["arms"][aid]["gripper_ratio"] < 0.78, (aid, res_c)

        _move_dual(session, [cr[0], cr[1], 0.11], [cl[0], cl[1], 0.11], 1.0, 1.0)
        _move_dual(session, [tr[0], tr[1], 0.11], [tl[0], tl[1], 0.11], 1.0, 1.0, step_m=0.04)
        _move_dual(session, [tr[0], tr[1], 0.030], [tl[0], tl[1], 0.030], 1.0, 1.0, step_m=0.03)
        for _ in range(2):
            session.act(
                {
                    "arms": {
                        "robot0": {"delta_pos": [0.0, 0.0, 0.0], "gripper": 0.0},
                        "robot1": {"delta_pos": [0.0, 0.0, 0.0], "gripper": 0.0},
                    }
                }
            )

        st = session.status()
        assert st["handshake"]["identity"]["benchmark"] == "t701"
        assert session.backend.ended() is True, (st, session.backend.result())
        assert st["active"] is False and st["stop_reason"] == "environment_ended"

        with urllib.request.urlopen(f"{viewer_url}/health", timeout=5.0) as resp:
            health = json.loads(resp.read().decode("utf-8"))
        assert health["frame_seq"] >= 45, health

        res_disk = json.loads((out_dir / "result.json").read_text(encoding="utf-8"))
        assert res_disk["success"] is True, res_disk
    finally:
        bundle.backend.close()
        viewer.stop()


def test_t701_driver_through_stdio(tmp_path, monkeypatch):
    from driver import llm_agent
    from driver.trajectory import replay_recording

    mj = pytest.importorskip("mujoco")
    if not hasattr(mj, "MjSpec") or not _URDF_PATH.is_file() or not _MESH_DIR.is_dir():
        pytest.skip("T701 simulator or assets unavailable")

    async def chat(client, url, model, key, messages, tools, **kwargs):
        names = {tool["function"]["name"] for tool in tools}
        assert names.isdisjoint({"servo_to", "grasp_and_verify"})
        if messages[-1]["role"] == "user":
            name = "act"
            args = {"arms": {"robot0": {}, "robot1": {"delta_pos": [0, 0, 0.01]}}}
        else:
            feedback = json.loads(messages[-1]["content"])
            assert feedback["step"] == 20
            assert set(feedback["arms"]) == {"robot0", "robot1"}
            name, args = "finish", {}
        call = {"id": name, "function": {"name": name, "arguments": json.dumps(args)}}
        return {"usage": {"total_tokens": 1500}, "choices": [{"message": {"tool_calls": [call]}}]}

    monkeypatch.setattr(llm_agent, "_chat", chat)
    monkeypatch.setenv("PAI_LLM_EPISODE_TOKENS", "500000")
    server = [
        sys.executable, "-m", "cli.main", "mcp", "--env", "t701", "--task", "t701_pick_place",
        "--transport", "stdio", "--out-dir", str(tmp_path / "drive"),
    ]
    out = tmp_path / "drive"
    result = asyncio.run(llm_agent.run_llm_episode(
        server, "", "offline", "", max_turns=2, transcript_path=str(out / "transcript.json")
    ))
    metrics = json.loads((out / "driver_metrics.json").read_text())
    assert metrics["model"] == "offline" and len(metrics["system_prompt_sha256"]) == 64
    runtime = json.loads((out / "runtime.json").read_text())
    assert "mujoco" in runtime["packages"]
    replay = replay_recording(out)
    assert replay["config_match"] and replay["matched"] and replay["replayed_actions"] == 1
    assert result["model_actions_used"] == 1 and result["turns"] == 2


@pytest.mark.parametrize("state", [0, 1, 2])
def test_assisted_wrist_pick_place(tmp_path, monkeypatch, state):
    """Exercise the full assisted path without passing any task geometry to the driver."""
    from driver import llm_agent

    mj = pytest.importorskip("mujoco")
    if not hasattr(mj, "MjSpec") or not _URDF_PATH.is_file() or not _MESH_DIR.is_dir():
        pytest.skip("T701 simulator or assets unavailable")
    out = tmp_path / "paired"

    async def chat(client, url, model, key, messages, tools, **kwargs):
        assert "coordinated_transfer" in {tool["function"]["name"] for tool in tools}
        assert "scene_gt" not in json.dumps(messages)
        obs = next(p["text"] for m in messages if isinstance(m.get("content"), list)
                   for p in m["content"] if p.get("text", "").startswith("observation: "))
        arms = json.loads(obs.removeprefix("observation: "))["proprio"]["arms"]
        for name in ("robot0", "robot1"):
            assert arms[name]["ee_z_above_floor_m"] == pytest.approx(arms[name]["ee_pos"][2], abs=0.0001)
        assert llm_agent._prompt_reserve(messages, tools, model) + 4096 <= 75000
        transcript = json.loads((out / "transcript.json").read_text())
        view = next(e for e in transcript if e["type"] == "paired_view")
        tags = {item["camera"]: tag for tag, item in view["regions"].items()}
        assert len(tags) == len(view["regions"]) == 3, view
        moves = [{"arm": arm, "source": tags[arm+"_eye_in_hand"], "destination": tags["birdview"]}
                 for arm in ("robot0", "robot1")]
        fn = {"name": "coordinated_transfer", "arguments": json.dumps({"moves": moves})}
        return {"usage": {"total_tokens": 1500}, "choices": [{"message": {"tool_calls": [
            {"id": "pair", "type": "function", "function": fn},
        ]}}]}

    monkeypatch.setattr(llm_agent, "_chat", chat)
    server = [
        sys.executable, "-m", "cli.main", "mcp", "--env", "t701", "--task", "t701_pick_place",
        "--seed", "0", "--init-state-index", str(state), "--max-model-actions", "40",
        "--max-wall-seconds", "180",
        "--transport", "stdio", "--out-dir", str(out),
    ]
    result = asyncio.run(llm_agent.run_llm_episode(
        server, "", "gpt-6-luna", "", max_turns=1, episode_tokens=75000,
        transcript_path=str(out / "transcript.json"),
    ))
    events = json.loads((out / "transcript.json").read_text())
    assert result["success"], [(e["type"], e.get("stage"), e.get("checks")) for e in events[-4:]]
    native = json.loads((out / "result.json").read_text())
    assert native["identity"]["init_state_index"] == state and native["identity"]["seed"] == 0
    assert result["model_actions_used"] <= 40
    assert result["selection"]["release_actions"] >= 1
    assert all(c["wrist_match"] for c in result["selection"]["attempts"][0]["lift"].values())
