"""True MCP transport, stubbed inference and actual spend accounting."""

import asyncio
import hashlib
import json
import sys

import pytest

from driver import llm_agent
from driver.rgb_agent import _run_episode, run_rgb_episode
from driver.trajectory import replay_recording
from environments.registry import load_episode

pytestmark = pytest.mark.e2e_mock


@pytest.mark.parametrize("variant", ["repair", "direct", "reach", "unknown", "missing", "budget",
                                     "reviewed", "unconfigured"])
def test_rgb_driver(tmp_path, monkeypatch, variant):
    monkeypatch.delenv("PAI_LLM_PROVIDER_PREFIX", raising=False)
    out = tmp_path / "record"
    args = [sys.executable, "-m", "cli.main", "mcp", "--env", "mock", "--task", "mock_pick_place",
            "--rgb-control", "--out-dir", str(out)]
    reach = variant in ("reach", "reviewed", "unconfigured")
    if reach and variant != "unconfigured":
        b = load_episode("mock", "mock_pick_place", 0, rgb_only=True)
        image = b.backend.observe().frames["third_person"]
        profile = tmp_path / "profile.json"
        profile.write_text(json.dumps({
            "arm": "robot0", "camera": "third_person",
            "rgb_sha256": hashlib.sha256(image.tobytes()).hexdigest(),
            "low_m": [-.2, -.2, .2], "high_m": [.2, .2, .45], "margin_m": .055,
        }))
        args.extend(["--reviewed-workspace", str(profile)])
    elif not reach:
        args.append("--rgb-direct")
    replies = []

    async def chat(client, base, model, key, messages, schemas, max_tokens):
        assert 0 < max_tokens <= 4096
        assert len(messages) == 2
        blocks = messages[-1]["content"]
        assert len(blocks) == 2 and blocks[1]["type"] == "image_url"
        info = json.loads(blocks[0]["text"])
        assert "identity" not in info["current"]
        frame = info["current"]["frame"]
        assert ("reach" in [s["function"]["name"] for s in schemas]) == reach
        if variant == "repair":
            tools = {s["function"]["name"]: s["function"] for s in schemas}
            props = tools["estimate_position"]["parameters"]["properties"]
            assert "points" not in props
            assert props["camera"]["enum"] == ["wrist"]
            assert props["target_height_mm"]["maxItems"] == 2
            if replies:
                assert info["model_note"] == "check motion"
            assert ("observe" in tools) == (len(replies) in (0, 4))
            if not replies:
                name, params = "observe", {"note": "check motion"}
            elif len(replies) == 1:
                name, params = "estimate_position", dict(frame=frame, arm="robot0", camera="third_person")
            elif len(replies) == 2:
                assert info["recent"][-1]["feedback"]["reason"] == "use_visible_wrist_or_birdview"
                name, params = "estimate_position", dict(frame=frame, arm="robot0", camera="wrist",
                                                         target_height_mm=[20, 40])
            elif len(replies) == 3:
                assert "xyz" not in info["recent"][-1]["feedback"]
                name, params = "act", dict(frame=frame, arms={"robot0": {"delta_pos": [.01, 0, 0]}})
            else:
                assert info["current"]["measured_delta_m"]["robot0"][0] > 0
                name, params = "finish", {"reason": "checked displacement"}
        elif replies:
            name, params = "finish", {"reason": "observed displacement"}
        elif reach:
            name, params = "reach", dict(arm="robot0", frame=frame, target_xyz=[.12, 0, .3], max_actions=4)
        else:
            name = "read_depth" if variant == "unknown" else "act"
            params = dict(frame=frame, arms={"robot0": {"delta_pos": [.01, 0, 0]}})
        replies.append(name)
        call = {"function": {"name": name, "arguments": json.dumps(params)}}
        usage = {"prompt_tokens": 250, "completion_tokens": 50, "total_tokens": 300,
                 "prompt_tokens_details": {"cached_tokens": 100}}
        return {"choices": [{"message": {"tool_calls": [call]}}],
                "usage": usage if variant != "missing" else {}}

    monkeypatch.setattr(llm_agent, "_chat", chat)
    if variant == "reviewed":
        expected = "fixture-free"
        with pytest.raises(Exception) as exc:
            asyncio.run(run_rgb_episode(
                args, base_url="unused", api_key="mock", model="gpt-6-luna",
                task_instruction="Move right", previous_request=None, policy="rgb_reach",
                episode_tokens=100000, transcript_path=str(out / "transcript.json")))
        error = exc.value
        while hasattr(error, "exceptions"):
            error, = error.exceptions
        assert isinstance(error, ValueError) and expected in str(error)
        assert not replies
        return
    metrics = asyncio.run(_run_episode(
        args, offline_chat=chat if variant == "reach" else None,
        base_url="unused", api_key="mock", model="gpt-6-luna",
        task_instruction="Move right", previous_request=None, policy="rgb_reach" if reach else "rgb_direct",
        episode_tokens=10 if variant == "budget" else 100000, transcript_path=str(out / "transcript.json")))
    if variant == "repair":
        assert metrics["total_tokens"] == 1500
        assert metrics["model_actions_used"] == 1
        assert replay_recording(out)["matched"]
    elif variant in ("direct", "reach", "unconfigured"):
        assert metrics["model_actions_used"] == (3 if reach else 1)
        assert metrics["total_tokens"] == 600 and metrics["cached_tokens"] == 200
        assert replay_recording(out)["matched"]
    else:
        assert metrics["model_actions_used"] == 0
        assert metrics["driver_stop_reason"] == {
            "budget": "token_budget_exhausted", "missing": "incomplete_usage", "unknown": "invalid_model_call"
        }[variant]
        assert metrics["usage_complete"] == (variant != "missing")
