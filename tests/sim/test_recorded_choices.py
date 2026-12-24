"""Replay recorded model choices through fresh observations and the real MCP driver."""

import hashlib
import json
import os
import re
import sys

import pytest

from driver import llm_agent
from recorded_data import ROOT
from recorded_data import recorded as read_case

pytestmark = pytest.mark.sim
EVIDENCE = ROOT / "19i"
CHOICES = read_case(EVIDENCE / "recorded-choices.json")

# Reviewed overhead pixels for the archived source, support and contrast.
# The same contacts can acquire different letters in a fresh RGB sheet.
# Keep this test input separate from the original calls and all policy code.
REVIEWED = {
    "libero_object/7": [
        ((102, 136), (157, 151), (117, 153)),
        ((102, 136), (157, 148), (117, 153)),
        ((102, 136), (155, 148), (108, 158)),
    ],
    "libero_object/1": [
        ((117, 153), (156, 148), (130, 164)),
        ((117, 154), (156, 149), (131, 163)),
        ((117, 154), (155, 150), (107, 159)),
    ],
    "libero_90/27": [
        ((137, 135), (85, 146), (122, 160)),
        ((135, 132), (85, 146), (122, 163)),
        ((132, 135), (85, 146), (116, 160)),
    ],
}


def reviewed_call(case, regions):
    args = dict(case["transfer"])
    aliases = {}
    roles = ("source", "destination", "alternative")
    for role, (x, y) in zip(roles, REVIEWED[case["task"]][case["state"]], strict=True):
        matches = [tag for tag, box in regions.items()
                   if abs(box["x0"]+box["x1"]-2*x) + abs(box["y0"]+box["y1"]-2*y) <= 4]
        assert len(matches) == 1, (role, x, y, regions)
        aliases[args[role]] = matches[0]
    assert len(set(aliases.values())) == 3
    for key, value in args.items():
        if isinstance(value, str):
            args[key] = re.sub(r"\b[A-Z]\b", lambda m: aliases.get(m[0], m[0]), value)
    return args


@pytest.mark.parametrize("case", CHOICES, ids=lambda c: f"{c['task']}-{c['state']}")
async def test_recorded_choices(case, monkeypatch, tmp_path):
    """Only the two high-level tool replies are fixed. The driver replans every action."""
    gate = read_case(EVIDENCE / "luna-and-check.json")
    leg = gate["legs_detail"][case["leg"] - 1]
    expected = leg["selection"]
    assert (leg["task"], leg["init_state_index"]) == (case["task"], case["state"])
    out = tmp_path / "episode"
    calls = []
    strict = os.environ.get("PAI_EXACT_REPLAY") == "1"
    regions = {}
    observe = llm_agent._indexed_observation

    def capture(ctx, *args):
        result = observe(ctx, *args)
        regions.clear()
        regions.update(ctx.visual_regions)
        return result

    if not strict:
        monkeypatch.setattr(llm_agent, "_indexed_observation", capture)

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
        args = case[name]
        if not strict and name == "transfer" and case["task"] in REVIEWED:
            args = reviewed_call(case, regions)
        fn = {"name": name, "arguments": json.dumps(args)}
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
