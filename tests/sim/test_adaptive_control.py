"""Real simulator and MCP. Stand in only for model replies."""
import asyncio
import json
import sys

import pytest

from driver import llm_agent

pytestmark = pytest.mark.sim


def run_offline(monkeypatch, out, env, task, state, script, *, limit=40, turns=6, seed=0):
    args = [
        sys.executable, "-m", "cli.main", "mcp", "--transport", "stdio", "--env", env,
        "--task", task, "--seed", str(seed), "--init-state-index", str(state), "--out-dir", str(out),
        "--max-model-actions", str(limit), "--max-wall-seconds", "180",
    ]
    if env == "libero":
        args.append("--depth-images")
    seen = []

    async def chat(client, url, model, key, messages, tools, *, max_tokens):
        assert max_tokens == 4096
        assert not any(k in json.dumps(messages) for k in (
            "scene_gt", "center_geom", "closest_geom", "target_center", "cube_right", "task_name",
            "init_state_index", "base_ready_at", "matching_pad_colors_rgb", "native_success",
        ))
        available = {t["function"]["name"] for t in tools}
        assert available.isdisjoint({"coordinated_transfer", "transfer", "prepare_transfer"})
        name, args = script(len(seen), messages, available)
        assert name in available
        seen.append(name)
        reply = {"id": str(len(seen)), "type": "function",
                 "function": {"name": name, "arguments": json.dumps(args)}}
        return {"usage": {"total_tokens": 1500}, "choices": [{"message": {"tool_calls": [reply]}}]}

    monkeypatch.setattr(llm_agent, "_chat", chat)
    monkeypatch.setenv("PAI_LLM_MAX_TOKENS", "4096")
    path = out / "transcript.json"
    run = asyncio.run(llm_agent.run_llm_episode(
        args, "", "gpt-6-luna", "", policy="adaptive", episode_tokens=75000, max_image_obs=1,
        max_turns=turns, transcript_path=str(path),
    ))
    assert run["model_actions_used"] <= limit and run["rejected_actions"] == 0
    return run, json.loads(path.read_bytes()), json.loads((out / "result.json").read_bytes())


@pytest.mark.parametrize("env,task", [("t701", "t701_sort_pads"), ("libero", "libero_spatial/0")])
def test_position_interrupt(monkeypatch, tmp_path, env, task):
    goal = dict(frame=1, arm="robot0", offset=[0, 0, 0.015], max_actions=2)

    def script(i, messages, tools):
        assert {"position", "act", "observe", "read_depth", "cancel", "finish"} <= tools
        return [("position", goal), ("position", goal), ("cancel", {}),
                ("position", {**goal, "frame": 2}), ("finish", {})][i]

    run, events, _ = run_offline(monkeypatch, tmp_path / "trial", env, task, 0, script)
    decisions = [e for e in events if e["type"] == "adaptive_event"]
    assert 0 < run["model_actions_used"] == decisions[0]["actions"] <= 2
    assert [e["actions"] for e in decisions[1:]] == [0, 0, 0]
    assert "Expired" in decisions[1]["stage"] and "Expired" in decisions[-1]["stage"]
    assert decisions[2]["stage"] == "cancelled"
