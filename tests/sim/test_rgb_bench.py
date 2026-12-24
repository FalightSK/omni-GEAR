"""Real simulator and MCP launch with a stub model, no paid calls."""
import json

import pytest

from cli.main import main
from control import depthpro
from driver import llm_agent
from driver.trajectory import replay_recording

pytestmark = pytest.mark.sim


@pytest.mark.parametrize("env", ["t701", "libero"])
def test_rgb_bench_replay(monkeypatch, tmp_path, env):
    dual = env == "t701"
    root = tmp_path / "bench"
    monkeypatch.setenv("PAI_LLM_API_KEY", "mock")
    monkeypatch.setenv("PAI_LLM_BASE_URL", "http://127.0.0.1:1")
    turns = []

    async def chat(client, base, model, key, messages, schemas, max_tokens):
        state = json.loads(messages[-1]["content"][0]["text"])["current"]
        assert state["image_xy"]["birdview"] != "unknown"
        if dual:
            assert state["image_xy"]["birdview"] == "+X down -X up, +Y right -Y left"
        pose = state["arms"]["robot0"]["ee_pos"]
        if not turns:
            name, params = "estimate_position", dict(frame=state["frame"], arm="robot0",
                                                     camera="birdview", target_height_mm=[20, 40])
            if depthpro.enabled():
                params.pop("target_height_mm")
                params.update(pixel=[180, 180], surface_pixel=[220, 200])
        elif len(turns) == 2:
            name, params = "finish", {"reason": "diagnostic"}
        else:
            feedback = json.loads(messages[-1]["content"][0]["text"])["recent"][-1]["feedback"]
            z = state["arms"]["robot0"]["ee_z_above_floor_m"] * 1000
            if depthpro.enabled():
                assert feedback.get("target_source") == "depthpro2_b" or feedback.get("reason") in {
                    "unstable_depth", "surface_depth_mismatch", "check_surface_reference"}
                print("DepthPro2-B diagnostic", env, feedback)
            else:
                assert feedback["gap_mm"] == pytest.approx([z-40, z-20])
            name = "reach"
            params = dict(arm="robot0", frame=state["frame"], max_actions=3,
                          target_xyz=[pose[0]+.015, pose[1], pose[2]])
        turns.append(name)
        return {"choices": [{"message": {"tool_calls": [{"function": {
            "name": name, "arguments": json.dumps(params)}}]}}],
            "usage": {"prompt_tokens": 800, "completion_tokens": 50, "total_tokens": 850,
                      "prompt_tokens_details": {"cached_tokens": 0}}}

    monkeypatch.setattr(llm_agent, "_chat", chat)
    main(["bench", "--env", env, "--task", "t701_sort_pads" if dual else "libero_goal/8",
          "--seed", str(int(dual)), "--init-state-index", "33" if dual else "24", "--legs", "1",
          "--instruction", "Move slightly along X.", "--policy", "rgb_reach", "--model", "gpt-6-luna",
          "--max-model-actions", "40", "--max-wall-seconds", "180", "--out-root", str(root),
          *(["--limit-aware"] if dual else [])])
    assert turns == ["estimate_position", "reach", "finish"]
    assert (root / "bench_summary.json").is_file()
    replay = replay_recording(root / "leg_01", **({"probe_pads": "left:left"} if dual else
                                                 {"probe_placement": True}))
    assert replay["matched"] and replay["config_match"] and replay["recorded_actions"] > 0
