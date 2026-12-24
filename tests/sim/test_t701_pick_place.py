"""Sim-tier offline test for dual-arm reBot-Arm-T701-HT MuJoCo backend via Session."""

from __future__ import annotations

import asyncio
import base64
import hashlib
import json
import os
import sys
import urllib.request

import pytest
import yaml

from environments.registry import DEFAULT_CONFIG_ROOT, load_episode, t701_asset_paths
from recorded_data import ROOT, campaigns
from recorded_data import recorded as read_case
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

        point = session.read_depth("birdview", {"x0": 80, "y0": 120, "x1": 80, "y1": 120})
        assert point["outcome"] == "completed" and len(point["points"]) == 1
        assert point["center_3d"] == point["closest_3d"]
        assert (dq["points"][-1]["u"], dq["points"][-1]["v"]) == (105, 145)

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


@pytest.mark.parametrize("first", ["observe", "act"])
def test_t701_driver_through_stdio(tmp_path, monkeypatch, first):
    from driver import llm_agent
    from driver.trajectory import replay_recording

    mj = pytest.importorskip("mujoco")
    if not hasattr(mj, "MjSpec") or not _URDF_PATH.is_file() or not _MESH_DIR.is_dir():
        pytest.skip("T701 simulator or assets unavailable")

    turns = []

    async def chat(client, url, model, key, messages, tools, **kwargs):
        names = {tool["function"]["name"] for tool in tools}
        assert names.isdisjoint({"servo_to", "grasp_and_verify"})
        motion = {"arms": {"robot0": {}, "robot1": {"delta_pos": [0, 0, 0.01]}}}
        if not turns:
            assert names == {"coordinated_transfer", "observe", "finish"}
            name, args = first, {} if first == "observe" else motion
        elif len(turns) == 1:
            assert {"act", "status", "read_depth"} <= names
            if first == "act":
                assert "unknown tool" in messages[-1]["content"]
            else:
                assert messages[-1]["role"] == "user"
                assert "1024" in messages[0]["content"]
                views = llm_agent.request_profile(messages, tools, 0)["views"]
                assert views.count("birdview") == 1
            name, args = "act", motion
        else:
            feedback = json.loads(messages[-1]["content"])
            assert feedback["step"] == 20
            assert set(feedback["arms"]) == {"robot0", "robot1"}
            name, args = "finish", {}
        turns.append(name)
        call = {"id": str(len(turns)), "function": {"name": name, "arguments": json.dumps(args)}}
        return {"usage": {"total_tokens": 1500}, "choices": [{"message": {"tool_calls": [call]}}]}

    monkeypatch.setattr(llm_agent, "_chat", chat)
    monkeypatch.setenv("PAI_LLM_EPISODE_TOKENS", "500000")
    server = [
        sys.executable, "-m", "cli.main", "mcp", "--env", "t701", "--task", "t701_pick_place",
        "--transport", "stdio", "--out-dir", str(tmp_path / "drive"),
    ]
    out = tmp_path / "drive"
    result = asyncio.run(llm_agent.run_llm_episode(
        server, "", "gpt-6-luna", "", max_turns=3, episode_tokens=57000,
        transcript_path=str(out / "transcript.json")
    ))
    metrics = json.loads((out / "driver_metrics.json").read_text())
    assert metrics["model"] == "gpt-6-luna" and len(metrics["system_prompt_sha256"]) == 64
    runtime = json.loads((out / "runtime.json").read_text())
    assert "mujoco" in runtime["packages"]
    replay = replay_recording(out)
    assert replay["config_match"] and replay["matched"] and replay["replayed_actions"] == 1
    assert result["model_actions_used"] == 1 and result["turns"] == 3


@pytest.mark.parametrize("task", [
    "t701_pick_place", "t701_sort_pads", "t701_pack_parcels", "regression/changed_grasp_dimensions",
])
@pytest.mark.parametrize("state", [0, 1, 2])
def test_assisted_wrist_pick_place(tmp_path, monkeypatch, task, state):
    """Exercise the full assisted path without passing any task geometry to the driver."""
    from driver import coordinated, llm_agent

    mj = pytest.importorskip("mujoco")
    if not hasattr(mj, "MjSpec") or not _URDF_PATH.is_file() or not _MESH_DIR.is_dir():
        pytest.skip("T701 simulator or assets unavailable")
    out = tmp_path / "paired"

    async def chat(client, url, model, key, messages, tools, **kwargs):
        assert {"coordinated_transfer", "observe", "finish"} == {
            tool["function"]["name"] for tool in tools
        }
        assert not any(k in json.dumps(messages) for k in (
            "scene_gt", "target_right", "target_left", "cube_right_init", "matching_pad_colors_rgb",
            "parcel_dimensions_m", "parcel_yaw_deg",
        ))
        obs = next(p["text"] for m in messages if isinstance(m.get("content"), list)
                   for p in m["content"] if p.get("text", "").startswith("observation: "))
        arms = json.loads(obs.removeprefix("observation: "))["proprio"]["arms"]
        for name in ("robot0", "robot1"):
            assert arms[name]["ee_z_above_floor_m"] == pytest.approx(arms[name]["ee_pos"][2], abs=0.0001)
        assert llm_agent._prompt_reserve(messages, tools, model) + 4096 <= 75000
        transcript = json.loads((out / "transcript.json").read_text())
        view = next(e for e in transcript if e["type"] == "paired_view")
        # Script only the choice of labels, using the same camera image as the driver.
        images = {
            cam: base64.b64encode(
                (out / "observations" / f"step_{view['step']:06d}_{cam}.png").read_bytes()
            ).decode()
            for cam in ("birdview", "robot0_eye_in_hand", "robot1_eye_in_hand")
        }
        regions, _ = coordinated.index_views(images, arms)
        assert {tag: r.camera for tag, r in regions.items()} == {
            tag: r["camera"] for tag, r in view["regions"].items()
        }
        pads = [tag for tag, region in regions.items() if region.camera == "birdview"]
        assert len(pads) == (1 if task == "t701_pick_place" else 2), view
        moves = []
        for arm in arms:
            (src,) = [tag for tag, r in regions.items() if r.camera == f"{arm}_eye_in_hand"]
            goal = min(pads, key=lambda tag: coordinated._hue_gap(regions[src].hue, regions[tag].hue))
            moves.append({"arm": arm, "source": src, "destination": goal})
        assert {m["destination"] for m in moves} == set(pads)
        fn = {"name": "coordinated_transfer", "arguments": json.dumps({"moves": moves})}
        return {"usage": {"total_tokens": 1500}, "choices": [{"message": {"tool_calls": [
            {"id": "pair", "type": "function", "function": fn},
        ]}}]}

    _check_assisted_transfer(monkeypatch, out, task, state, chat, 1)


def _run_assisted(monkeypatch, out, task, state, chat, max_turns, *, seed=0, actions=40, tokens=75000,
                  model="gpt-6-luna"):
    from driver import llm_agent

    monkeypatch.setattr(llm_agent, "_chat", chat)
    server = [
        sys.executable, "-m", "cli.main", "mcp", "--env", "t701", "--task", task,
        "--seed", str(seed), "--init-state-index", str(state), "--max-model-actions", str(actions),
        "--max-wall-seconds", "180",
        "--transport", "stdio", "--out-dir", str(out),
    ]
    result = asyncio.run(llm_agent.run_llm_episode(
        server, "", model, "", max_turns=max_turns, episode_tokens=tokens, max_image_obs=1,
        transcript_path=str(out / "transcript.json"),
    ))
    events = json.loads((out / "transcript.json").read_text())
    native = json.loads((out / "result.json").read_text())
    assert native["identity"]["init_state_index"] == state and native["identity"]["seed"] == seed
    assert result["model_actions_used"] <= actions
    return result, events, native


def _check_assisted_transfer(monkeypatch, out, task, state, chat, max_turns, **limits):
    result, events, native = _run_assisted(monkeypatch, out, task, state, chat, max_turns, **limits)
    assert result["success"], [(e["type"], e.get("stage"), e.get("checks")) for e in events[-4:]]
    assert result["selection"]["release_actions"] >= 1
    checks = result["selection"]["attempts"][0]["lift"]
    assert len(checks) == 2
    assert all(c["wrist_match"] and c["surface_lift_m"] >= 0.025 for c in checks.values())
    assert not result["rejected_actions"]
    if task != "t701_pick_place":
        gt = native["scene_gt"]
        assert gt["cubes_lifted"] == 2
        assert gt["supported_steps"] >= gt["required_steps"] > 0
        assert result["phase_actions"]["settle"] >= 1
    return result, events


@pytest.mark.parametrize("state,seed", [
    # Exercise all label combinations once, then each physical path under
    # four more position samples. Recoloring every path again would duplicate it.
    (i, seed) for seed, count in ((0, 8), (17, 4), (29, 4), (41, 4), (53, 4)) for i in range(count)
])
def test_box_on_box(tmp_path, monkeypatch, state, seed):
    _stack_trial(tmp_path, monkeypatch, "t701_box_on_box", state, seed)


@pytest.mark.parametrize("state", [0, 1, 2])
def test_stack_height_transfer(tmp_path, monkeypatch, state):
    """Same footprints, marker and placements as seed zero with different box heights."""
    _stack_trial(tmp_path, monkeypatch, "regression/changed_stack_heights", state, 0)


def _stack_trial(tmp_path, monkeypatch, task, state, seed):
    """Substitute only image-label choices. All poses must come from fresh MCP observations."""
    from driver import coordinated

    mj = pytest.importorskip("mujoco")
    if not hasattr(mj, "MjSpec") or not _URDF_PATH.is_file() or not _MESH_DIR.is_dir():
        pytest.skip("T701 simulator or assets unavailable")
    out = tmp_path / "paired"

    async def chat(client, url, model, key, messages, tools, **kwargs):
        assert {"coordinated_transfer", "observe", "finish"} == {
            tool["function"]["name"] for tool in tools
        }
        assert not any(k in json.dumps(messages) for k in (
            "scene_gt", "base_ready_at", "wrong_order", "stack_target", "right_color", "cube_left",
            "parcel_dimensions_m", "changed_stack_heights",
        ))
        text = messages[0]["content"]
        color = text.split("First move the ")[1].split()[0]
        hues = {"orange": 20, "purple": 195, "green": 90}
        index = next(e for e in json.loads((out / "transcript.json").read_text())
                     if e["type"] == "paired_view")
        arms = ("robot0", "robot1")
        images = {
            cam: base64.b64encode(
                (out / "observations" / f"step_{index['step']:06d}_{cam}.png").read_bytes()
            ).decode()
            for cam in ("birdview", "robot0_eye_in_hand", "robot1_eye_in_hand")
        }
        regions, _ = coordinated.index_views(images, arms)

        def select(camera, name):
            matches = [tag for tag, r in regions.items() if r.camera == camera and
                       coordinated._hue_gap(r.hue, hues[name]) <= 18]
            assert len(matches) == 1, regions
            return matches[0]

        goal = select("birdview", "green")
        moves = []
        for name in (color, "purple" if color == "orange" else "orange"):
            src, = [r for r in regions.values() if r.camera.endswith("_eye_in_hand")
                    and coordinated._hue_gap(r.hue, hues[name]) <= 18]
            moves.append(dict(arm=src.camera.removesuffix("_eye_in_hand"),
                              source=select(src.camera, name), destination=goal))
        args = {"arrangement": "stack", "moves": moves}
        fn = {"name": "coordinated_transfer", "arguments": json.dumps(args)}
        return {"usage": {"total_tokens": 1500}, "choices": [{"message": {"tool_calls": [
            {"id": "stack", "type": "function", "function": fn},
        ]}}]}

    result, _ = _check_assisted_transfer(
        monkeypatch, out, task, state, chat, 1, seed=seed, actions=50, tokens=57000
    )
    request, = result["selection"]["requests"]
    assert request["views"] == ["agentview", "birdview", "robot0_eye_in_hand", "robot1_eye_in_hand"]
    assert request["reserve"] + 4096 <= 57000
    gt = json.loads((out / "result.json").read_text())["scene_gt"]
    assert gt["base_ready_at"] < gt["top_lifted_at"] and not gt["wrong_order"]
    assert gt["base_required_steps"] == 30 and gt["required_steps"] == 60
    assert result["selection"]["release_actions"] >= 2
    attempt, = result["selection"]["attempts"]
    assert attempt["arrangement"] == "stack"
    first = "robot0" if gt["right_color"] == gt["base_color"] else "robot1"
    assert attempt["moves"][0]["arm"] == first
    assert attempt["lift"][attempt["moves"][1]["arm"]]["measured_offset_m"] is not None


@pytest.mark.parametrize("campaign,state", [
    ("20", 0), ("20", 1), ("20", 2), ("23", 0), ("23", 1), ("25", 0), ("25/sol", 0),
])
def test_replay_t701_model_choices(tmp_path, monkeypatch, campaign, state):
    """Re-run Luna's tool calls including extra observations and rejected depth patches."""
    from driver import llm_agent

    mj = pytest.importorskip("mujoco")
    if not hasattr(mj, "MjSpec") or not _URDF_PATH.is_file() or not _MESH_DIR.is_dir():
        pytest.skip("T701 simulator or assets unavailable")
    evidence = ROOT / campaign
    case = read_case(evidence / "recorded-choices.json")[state]
    report = read_case(evidence / "bench_summary.json")
    leg = report["legs_detail"][state]
    limits = dict(actions=report["max_model_actions"], tokens=report["episode_tokens"],
                  model=report["model"])
    assert case["state"] == state == leg["init_state_index"]
    strict = os.environ.get("PAI_EXACT_REPLAY") == "1"
    calls = []
    if campaign in ("20", "23"):
        # Those recordings predate the compact first decision. Present the
        # full direct prompt and tools they received, then check their hashes.
        monkeypatch.setattr(llm_agent, "_paired_selection", lambda ctx, task, msgs, tools: (msgs, tools))

    async def recorded(client, url, model, key, messages, tools, *, max_tokens):
        turn = len(calls)
        request = leg["selection"]["requests"][turn]
        reserve = llm_agent._prompt_reserve(messages, tools, model)
        profile = llm_agent.request_profile(messages, tools, reserve)
        assert "scene_gt" not in json.dumps(messages)
        assert 0 < max_tokens == min(4096, limits["tokens"] - sum(calls) - reserve)
        if strict:
            for field in ("views", "tools", "prompt_sha256"):
                assert profile[field] == request[field]
        calls.append(request["total_tokens"])
        reply = []
        for i, call in enumerate(case["turns"][turn]):
            assert call["name"] in profile["tools"]
            fn = {"name": call["name"], "arguments": json.dumps(call["arguments"])}
            reply.append({"id": f"{turn}-{i}", "type": "function", "function": fn})
        return {"usage": {"total_tokens": calls[-1]},
                "choices": [{"message": {"tool_calls": reply}}]}

    monkeypatch.setenv("PAI_LLM_MAX_TOKENS", "4096")
    out = tmp_path / "replay"
    args = (monkeypatch, out, leg["task"], state, recorded)
    if leg["stop_reason"] == "token_budget_exhausted":
        # Let the guard evaluate one further request without calling the model.
        run, events, native = _run_assisted(*args, len(case["turns"]) + 1, **limits)
        assert native["client_reason"] == "token_budget_exhausted"
        assert not run["success"] and not run["model_actions_used"]
        budget = [e for e in events if e["type"] == "request_budget"][-1]
        assert budget["reserve"] >= budget["remaining"] == limits["tokens"] - leg["total_tokens"]
        assert run["selection"]["attempts"] == leg["selection"]["attempts"]
    else:
        run, events = _check_assisted_transfer(*args, len(case["turns"]), **limits)
    assert sum(calls) == leg["total_tokens"]
    depth = [e for e in events if e["type"] == "depth_result"]
    assert sum(e.get("reason") == "region_too_large" for e in depth) == case["depth_rejected_too_large"]
    assert sum(bool(e.get("cached")) for e in depth) == case["depth_cached"]
    decisions = list(map(json.loads, (out / "decisions.jsonl").read_bytes().splitlines()))
    for event in decisions:
        for frame in event["payload"].get("cameras", {}).values():
            assert hashlib.sha256((out / frame["file"]).read_bytes()).hexdigest() == frame["sha256"]
    if strict:
        assert run["phase_actions"] == leg["phase_actions"]
        actions = [e["payload"]["action"] for e in decisions if e["type"] == "act_accepted"]
        encoded = json.dumps(actions, sort_keys=True, separators=(",", ":")).encode()
        assert hashlib.sha256(encoded).hexdigest() == case["actions_sha256"]


@pytest.mark.parametrize("state", [0, 2, 4, 5], ids=["reference", "order", "target", "colors"])
def test_fixed_stack_controls(tmp_path, state):
    """Replay Luna's first stack verbatim when just one aspect of the task changes."""
    mj = pytest.importorskip("mujoco")
    if not hasattr(mj, "MjSpec") or not _URDF_PATH.is_file() or not _MESH_DIR.is_dir():
        pytest.skip("T701 simulator or assets unavailable")
    evidence = ROOT
    actions = read_case(evidence / "24/state-0-actions.json")
    bundle = load_episode("t701", "t701_box_on_box", seed=0, init_state_index=state)
    try:
        limits = Budgets(model_actions=50, native_steps=bundle.budgets["native_steps"], wall_seconds=180)
        session = Session(bundle.backend, limits, EventEmitter())
        session.observe()
        for arms in actions:
            assert session.act({"arms": arms})["outcome"] in ("completed", "partial")
        verdict = bundle.backend.result()
        scene = verdict["scene_gt"]
        assert session.model_actions_used == len(actions) == 45
        assert verdict["success"] == (state == 0), verdict
        # Only the marker change leaves the correct base in the first hand.
        assert scene["base_lifted"] == (state in (0, 4))
        assert scene["wrong_order"] == (state != 0)
        assert (scene["base_ready_at"] is not None) == (state == 0)
        (tmp_path / "verdict.json").write_text(json.dumps(verdict, indent=2), encoding="utf-8")
    finally:
        bundle.backend.close()


@pytest.mark.parametrize("state", [0, 1, 2])
def test_agent_stack_persists_after_terminal_release(state):
    """Continue disposable physics with the final controls held, outside the scored Session."""
    mj = pytest.importorskip("mujoco")
    if not hasattr(mj, "MjSpec") or not _URDF_PATH.is_file() or not _MESH_DIR.is_dir():
        pytest.skip("T701 simulator or assets unavailable")
    from driver.receipts import digest

    evidence = campaigns() / "61/box_sol"
    actions = json.loads((evidence / "audit.json").read_bytes())[state]["commands"]
    record = json.loads((evidence / "choices.json").read_bytes())["records"][state]
    assert record["state"] == state and digest(actions) == record["actions_sha256"]
    bundle = load_episode("t701", record["task"], seed=0, init_state_index=state)
    sim = bundle.backend
    try:
        limits = Budgets(model_actions=50, native_steps=bundle.budgets["native_steps"], wall_seconds=180)
        session = Session(sim, limits, EventEmitter())
        session.observe()
        for arms in actions:
            assert session.act({"arms": arms})["outcome"] in ("completed", "partial")
        assert sim.result()["success"] and sim._hands_open()
        judge = sim._judge
        start = judge.stack_steps
        steps = round(1.2 / sim._model.opt.timestep)
        for i in range(1, steps+1):
            mj.mj_step(sim._model, sim._data)
            judge.tick(sim._data, sim._hands_open(), sim._native_steps+i)
            assert judge.stack_steps == start+i
    finally:
        sim.close()


def test_stack_evaluator_requires_order_support_and_release():
    """A correct final picture is insufficient if the top moved before the base."""
    mj = pytest.importorskip("mujoco")
    if not hasattr(mj, "MjSpec") or not _URDF_PATH.is_file() or not _MESH_DIR.is_dir():
        pytest.skip("T701 simulator or assets unavailable")
    sim = load_episode("t701", "t701_box_on_box", seed=0).backend
    try:
        m, d = sim._model, sim._data
        base, top = sim._cube_r_qadr, sim._cube_l_qadr
        d.qpos[top+2] += 0.04
        mj.mj_forward(m, d)
        sim._judge.tick(d, True, 1)
        assert sim._judge.wrong_order and not sim.ended()
        sim._reset_state()
        judge = sim._judge
        target = sim._stack.target

        def move(adr, z):
            d.qpos[adr:adr+3] = target + [0, 0, z]
            d.qpos[adr+3:adr+7] = [1, 0, 0, 0]
            d.qvel[:] = 0
            mj.mj_forward(m, d)

        move(base, 0.01999)
        judge.tick(d, True, 1)
        assert judge.base_steps == 0  # Pushed in without lifting.
        move(base, 0.08)
        judge.tick(d, False, 2)
        move(base, 0.01999)
        judge.tick(d, False, 3)
        assert judge.base_steps == 0
        for t in range(judge.base_required):
            judge.tick(d, True, 4+t)
        assert judge.base_ready_at == 3 + judge.base_required
        move(top, 0.080)
        judge.tick(d, True, 100)
        assert judge.top_lifted_at == 100 and judge.stack_steps == 0  # Hover.
        move(top, 0.05998)
        for t in range(judge.stack_required - 1):
            judge.tick(d, True, 101+t)
        assert not sim.ended() and not sim.status()["success"]
        assert judge.stack_steps == judge.stack_required - 1
        judge.tick(d, True, 100+judge.stack_required)
        assert sim.ended()
        d.qpos[top] += 0.014
        assert not sim.ended()  # Edge-balanced stack.
        move(top, 0.05998)
        d.qvel[judge.dofs[judge.top]] = 0.1
        assert not sim.ended()  # Sliding.
        d.qvel[:] = 0
        arm = sim._arms["robot0"]
        d.qpos[arm.grip_a_adr] = d.qpos[arm.grip_b_adr] = 0
        assert not sim.ended()
        judge.tick(d, False, 300)
        assert judge.stack_steps == 0
    finally:
        sim.close()


def test_pad_evaluator_requires_lift_contact_containment_and_release():
    """Set up counterexamples in the simulator evaluator only, without a policy."""
    mj = pytest.importorskip("mujoco")
    if not hasattr(mj, "MjSpec") or not _URDF_PATH.is_file() or not _MESH_DIR.is_dir():
        pytest.skip("T701 simulator or assets unavailable")
    sim = load_episode("t701", "t701_sort_pads", seed=0).backend
    try:
        m, d = sim._model, sim._data
        right, left = sim._cube_r_qadr, sim._cube_l_qadr
        for adr, target in ((right, sim._target_r), (left, sim._target_l)):
            d.qpos[adr:adr+3] = target + [0, 0, 0.01999]
            d.qpos[adr+3:adr+7] = [1, 0, 0, 0]
        d.qvel[:] = 0
        sim._supported_steps = sim._rest_steps
        assert not sim.ended()  # A cube pushed into place never lifted.
        sim._lifted = {cube for cube, _, _ in sim._pad_pairs}
        sim._supported_steps = 0
        assert not sim.ended() and sim._supported_steps == 0  # Status reads cannot advance time.
        sim._supported_steps = sim._rest_steps
        assert sim.ended()
        d.qpos[right+2] += 0.01
        assert not sim.ended()  # Suspended over its own pad.
        d.qpos[right+2] -= 0.01
        d.qpos[right] += 0.03
        assert not sim.ended()  # Overhang with the center still inside.
        d.qpos[right] -= 0.03
        positions = d.qpos.copy()
        d.qpos[right:right+3] = positions[left:left+3]
        d.qpos[left:left+3] = positions[right:right+3]
        assert not sim.ended()  # Swapped pads.
        d.qpos[:] = positions
        dof = int(m.jnt_dofadr[m.joint("cube_right_free").id])
        d.qvel[dof] = 0.2
        assert not sim.ended()  # Sliding.
        d.qvel[:] = 0
        assert sim.ended()
        arm = sim._arms["robot0"]
        d.qpos[arm.grip_a_adr] = d.qpos[arm.grip_b_adr] = 0
        assert not sim.ended()
    finally:
        sim.close()


@pytest.mark.parametrize("state", [0, 1, 2])
@pytest.mark.parametrize("shift", [False, True], ids=["fixed", "disturbed"])
def test_fixed_sort_controls(tmp_path, state, shift):
    """An open-loop replay must fail after the same preregistered disturbance."""
    mj = pytest.importorskip("mujoco")
    if not hasattr(mj, "MjSpec") or not _URDF_PATH.is_file() or not _MESH_DIR.is_dir():
        pytest.skip("T701 simulator or assets unavailable")
    from driver.receipts import digest

    evidence = ROOT
    commands = read_case(evidence / "29/nominal-commands.json")[state]
    expected = next(row for row in read_case(evidence / "28/offline.json")["runs"]
                    if row["task"] == "t701_sort_pads" and row["state"] == state)
    assert digest(commands) == expected["digest"]
    task = "regression/shifted_pads" if shift else "t701_sort_pads"
    bundle = load_episode("t701", task, seed=0, init_state_index=state)
    try:
        limits = Budgets(model_actions=40, native_steps=bundle.budgets["native_steps"], wall_seconds=180)
        session = Session(bundle.backend, limits, EventEmitter())
        session.observe()
        for arms in commands:
            assert session.act({"arms": arms})["outcome"] in ("completed", "partial")
        verdict = bundle.backend.result()
        scene = verdict["scene_gt"]
        assert session.model_actions_used == len(commands)
        assert verdict["success"] == (not shift), verdict
        assert scene["cubes_lifted"] == 2
        if shift:
            assert scene["pad_motion"]["finished"]
        (tmp_path / "verdict.json").write_text(json.dumps(verdict, indent=2), encoding="utf-8")
    finally:
        bundle.backend.close()


@pytest.mark.parametrize("side", [0, 1])
def test_t701_selective_evaluator_rejects_restored_disturbance(tmp_path, side):
    """No driver. Counterexamples exercise both sides without opening a test instruction."""
    mj = pytest.importorskip("mujoco")
    if not hasattr(mj, "MjSpec") or not _URDF_PATH.is_file() or not _MESH_DIR.is_dir():
        pytest.skip("T701 simulator or assets unavailable")
    (tmp_path / "environments").mkdir()
    (tmp_path / "tasks").mkdir()
    (tmp_path / "environments/t701.yaml").write_bytes(_CONFIG.read_bytes())
    config = yaml.safe_load((DEFAULT_CONFIG_ROOT / "tasks/t701_sort_pads.yaml").read_bytes())
    config.update(task="test", description="Scorer fixture", signal={
        "layouts": [[0, 0], [0, 1]], "center_xy": [0.36, 0], "radius_m": 0.021, "match": True,
    })
    (tmp_path / "tasks/test.yaml").write_text(yaml.safe_dump(config))
    sim = load_episode("t701", "test", seed=47, init_state_index=side, config_root=tmp_path).backend
    try:
        m, d = sim._model, sim._data
        assert m.geom("signal").rgba[:3] == pytest.approx(sim._pad_colors[side])
        assert not sim.ended() and "selective" not in sim.status()
        target = (sim._target_r, sim._target_l)[side]
        adr, idle = (sim._cube_r_qadr, sim._cube_l_qadr)[::1 if side == 0 else -1]
        d.qpos[adr:adr+3] = target + [0, 0, 0.01999]
        d.qpos[adr+3:adr+7] = [1, 0, 0, 0]
        d.qvel[:] = 0
        sim._supported_steps = sim._rest_steps
        assert not sim.ended()
        sim._lifted = {sim._pad_pairs[side][0]}
        assert sim.ended()
        sim._lifted.add(sim._pad_pairs[1-side][0])
        assert not sim.ended()
        sim._lifted = {sim._pad_pairs[side][0]}
        before = sim.result()["scene_gt"]["selective"]["protected"]
        assert sim.ended() and sim.result()["scene_gt"]["selective"]["protected"] == before
        d.qpos[idle] += 0.01
        assert not sim.ended() and sim._protected.violation is None
        sim._protected.update(d, sim._robot_geom_ids, 750)
        d.qpos[idle] -= 0.01
        assert not sim.ended()
        assert sim.result()["scene_gt"]["selective"]["protected"]["first_violation_step"] == 750
    finally:
        sim.close()


def test_t701_viewer_preserves_physics():
    pytest.importorskip("mujoco")
    if not _URDF_PATH.is_file() or not _MESH_DIR.is_dir():
        pytest.skip("T701 URDF/meshes not available")

    def motion(live):
        bundle = load_episode("t701", "t701_box_on_box", seed=0, init_state_index=1)
        frames = []
        try:
            session = Session(bundle.backend, Budgets(**bundle.budgets), EventEmitter())
            session.observe()
            if live:
                bundle.backend.set_live_frame_callback(lambda step, rgb: frames.append(step))
            result = session.act({"arms": {
                "robot0": {"delta_pos": [0.0395, 0.00035, -0.04]},
                "robot1": {"delta_pos": [0.03365, -0.00805, -0.04]},
            }})
            assert result["outcome"] in ("completed", "partial")
            assert bool(frames) == live
            return session.last_observation.proprio["arms"]
        finally:
            bundle.backend.close()

    assert motion(False) == motion(True)
