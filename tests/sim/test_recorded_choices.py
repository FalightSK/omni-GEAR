"""Replay recorded model choices through fresh observations and the real MCP driver."""

import hashlib
import json
import os
import sys
from pathlib import Path

import pytest

from driver import llm_agent

pytestmark = pytest.mark.sim
EVIDENCE = Path(__file__).resolve().parents[2] / "docs" / "evidence" / "19i"
CHOICES = json.loads((EVIDENCE / "recorded-choices.json").read_bytes())


@pytest.mark.parametrize("case", CHOICES, ids=lambda c: f"{c['task']}-{c['state']}")
async def test_recorded_choices(case, monkeypatch, tmp_path):
    """Only the two high-level tool replies are fixed. The driver replans every action."""
    gate = json.loads((EVIDENCE / "luna-and-check.json").read_bytes())
    leg = gate["legs_detail"][case["leg"] - 1]
    expected = leg["selection"]
    assert (leg["task"], leg["init_state_index"]) == (case["task"], case["state"])
    out = tmp_path / "episode"
    calls = []
    strict = os.environ.get("PAI_EXACT_REPLAY") == "1"

    async def recorded(client, url, model, key, messages, tools, *, max_tokens):
        turn = len(calls)
        name = ("prepare_transfer", "transfer")[turn]
        request = expected["requests"][turn]
        reserve = llm_agent._prompt_reserve(messages, tools, model)
        profile = llm_agent.request_profile(messages, tools, reserve)
        assert name in profile["tools"]
        assert "scene_gt" not in json.dumps(messages)
        assert max_tokens == 4096 and sum(calls) + profile["reserve"] + max_tokens <= 75000
        assert profile["height_reference"]["robot0"] == pytest.approx(
            request["height_reference"]["robot0"], abs=0.0002
        )
        if strict:
            for field in ("views", "tools", "prompt_sha256"):
                assert profile[field] == request[field]
        calls.append(request["total_tokens"])
        fn = {"name": name, "arguments": json.dumps(case[name])}
        msg = {"tool_calls": [{"id": str(turn), "type": "function", "function": fn}]}
        return {"usage": {"total_tokens": calls[-1]}, "choices": [{"message": msg}]}

    monkeypatch.setattr(llm_agent, "_chat", recorded)
    monkeypatch.setenv("PAI_LLM_MAX_TOKENS", "4096")
    server = [
        sys.executable, "-m", "cli.main", "mcp", "--transport", "stdio",
        "--env", "libero", "--task", case["task"], "--seed", "0",
        "--init-state-index", str(case["state"]), "--max-model-actions", "40",
        "--max-wall-seconds", "180", "--depth-images", "--out-dir", str(out),
    ]
    run = await llm_agent.run_llm_episode(
        server, "", "gpt-6-luna", "", policy="assisted", max_turns=2, max_image_obs=1,
        episode_tokens=75000, transcript_path=str(out / "transcript.json"),
    )
    assert run["native_success"] and run["turns"] == len(calls) == 2
    assert run["rejected_actions"] == 0 and run["model_actions_used"] <= 40
    assert run["selection"]["release_actions"] >= expected["release_actions"]
    if strict:
        events = map(json.loads, (out / "decisions.jsonl").read_bytes().splitlines())
        actions = [e["payload"]["action"] for e in events if e["type"] == "act_accepted"]
        assert len(actions) == leg["model_actions"]
        encoded = json.dumps(actions, sort_keys=True, separators=(",", ":")).encode()
        assert hashlib.sha256(encoded).hexdigest() == case["actions_sha256"]
        assert run["phase_actions"] == leg["phase_actions"]
