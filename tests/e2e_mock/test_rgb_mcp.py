"""Exercise the opt-in v2 process, including replay without model traffic."""

import asyncio
import hashlib
import json
import sys

import pytest
from mcp import ClientSession
from mcp.client.stdio import stdio_client

from driver.replay import json_text, server_parameters
from driver.trajectory import replay_recording
from environments.registry import load_episode

pytestmark = pytest.mark.e2e_mock


async def run_case(root, motion, workspace=None):
    args = [sys.executable, "-m", "cli.main", "mcp", "--env", "mock", "--task", "mock_pick_place",
            "--rgb-control", "--out-dir", str(root)]
    if workspace:
        args.extend(["--reviewed-workspace", str(workspace)])
    async with stdio_client(server_parameters(args)) as pipes, ClientSession(*pipes) as client:
        await client.initialize()
        tools = await client.list_tools()
        assert {t.name for t in tools.tools} == {"estimate_position", "observe", "act", "reach", "finish"}
        assert (await client.call_tool("read_depth", {})).isError
        observation = await client.call_tool("observe", {})
        meta = json_text(observation)
        assert len(meta["camera_order"]) == 2
        assert "identity" not in meta and "briefing" not in meta
        frame = meta["frame"]
        reply = await client.call_tool("estimate_position", {
            "frame": frame, "arm": "robot0", "camera": "unknown"})
        assert json_text(reply)["kind"] == "unavailable"
        denied = await client.call_tool("reach", {
            "frame": frame, "arm": "robot0", "max_actions": 0, "target_xyz": [.2, .1, .2]})
        assert json_text(denied)["reason"] == "invalid_request"
        if workspace:
            move = {"frame": frame, "arm": "robot0", "max_actions": 3, "target_xyz": [.12, 0., .3]}
            receipt = json_text(await client.call_tool("reach", move))
            assert receipt["reason"] == "arrived" and receipt["actions"] == 3
            frame = receipt["frame"]
            move.update(frame=frame, target_xyz=[.02, 0., .3])
            assert json_text(await client.call_tool("reach", move))["reason"] == "clearance_unverified"
        if motion:
            action = {"frame": frame, "arms": {"robot0": {"delta_pos": [.01, 0, 0]}}}
            reply = json_text(await client.call_tool("act", action))
            assert reply["frame"] != frame
            stale = await client.call_tool("act", action)
            assert json_text(stale)["reason"] == "stale_frame"
        await client.call_tool("finish", {"reason": "offline test"})


@pytest.mark.parametrize("motion", [True, False])
def test_rgb_stdio_and_replay(tmp_path, motion):
    root = tmp_path / "v2"
    asyncio.run(run_case(root, motion))
    report = replay_recording(root)
    assert report["matched"] and report["config_match"] and report["rgb_checks"] == 1
    path = root / "decisions.jsonl"
    events = [json.loads(line) for line in path.read_bytes().splitlines()]
    recorded = next(e for e in events if e["type"] == "rgb_measurement")
    recorded["payload"]["result"]["kind"] = "metric"
    path.write_text("".join(json.dumps(e) + "\n" for e in events), encoding="utf-8")
    assert not replay_recording(root)["matched"]


def test_reviewed_workspace_is_one_shot(tmp_path):
    b = load_episode("mock", "mock_pick_place", 0, rgb_only=True)
    image = b.backend.observe().frames["third_person"]
    workspace = tmp_path / "workspace.json"
    workspace.write_text(json.dumps({
        "arm": "robot0", "camera": "third_person", "rgb_sha256": hashlib.sha256(image.tobytes()).hexdigest(),
        "low_m": [-.2, -.2, .2], "high_m": [.2, .2, .45], "margin_m": .055,
    }))
    root = tmp_path / "reviewed"
    asyncio.run(run_case(root, True, workspace))
    report = replay_recording(root)
    assert report["matched"] and report["replayed_actions"] == 4
