"""Real simulator and MCP. Stand in only for model replies."""
import asyncio
import base64
import hashlib
import json
import math
import sys

import pytest

from driver import llm_agent
from recorded_data import ROOT, campaigns
from recorded_data import recorded as read_case

pytestmark = pytest.mark.sim


def run_offline(monkeypatch, out, env, task, state, script, *, limit=40, turns=6, seed=0,
                policy="adaptive", model_name="gpt-6-luna", instruction=None, limit_aware=False,
                unavailable_probe=None, depth_images=True):
    args = [
        sys.executable, "-m", "cli.main", "mcp", "--transport", "stdio", "--env", env,
        "--task", task, "--seed", str(seed), "--init-state-index", str(state), "--out-dir", str(out),
        "--max-model-actions", str(limit), "--max-wall-seconds", "180",
    ]
    if env == "libero" and depth_images:
        args.append("--depth-images")
    if limit_aware:
        args.append("--limit-aware")
        if policy == "gear":
            args.append("--closed-loop")
    seen = []

    async def chat(client, url, model, key, messages, tools, *, max_tokens, planning=False):
        remaining = 75000 - 1500 * len(seen)
        assert 0 < max_tokens == min(4096, remaining - llm_agent._prompt_reserve(messages, tools, model))
        assert not any(k in json.dumps(messages) for k in (
            "scene_gt", "center_geom", "closest_geom", "target_center", "cube_right", "task_name",
            "init_state_index", "base_ready_at", "matching_pad_colors_rgb", "native_success",
            "pad_motion", "first_step", "offsets_xy_m", "shifted_pads",
            "cue_side", "required_side", "first_violation_step", "wrong_order",
            "signal_select", "matching_signal",
        ))
        available = {t["function"]["name"] for t in tools}
        assert available.isdisjoint({"coordinated_transfer", "transfer", "prepare_transfer"})
        if planning:
            assert not seen and model == "gpt-6-luna" and not tools
            assert all(isinstance(m["content"], str) for m in messages)
            seen.append([])
            return {"usage": {"total_tokens": 1500}, "choices": [{"message": {"content": "Check pose."}}]}
        if policy == "gear":
            assert model == "gpt-6.1-sol"
            assert ("Advisory plan:" in str(messages)) == (model_name == "luna-sol")
            assert available == {"act", "observe", "read_depth", "finish"}
        decision = script(len(seen), messages, available)
        batch = decision if isinstance(decision, list) else [decision]
        replies = []
        for j, (name, params) in enumerate(batch):
            assert name in available or (name == unavailable_probe and name not in available)
            replies.append({"id": f"{len(seen)}-{j}", "type": "function",
                            "function": {"name": name, "arguments": (
                                params if isinstance(params, str) else json.dumps(params))}})
        seen.append(batch)
        return {"usage": {"total_tokens": 1500}, "choices": [{"message": {"tool_calls": replies}}]}

    monkeypatch.setattr(llm_agent, "_chat", chat)
    monkeypatch.setenv("PAI_LLM_MAX_TOKENS", "4096")
    path = out / "transcript.json"
    run = asyncio.run(llm_agent.run_llm_episode(
        args, "", model_name, "", task_instruction=instruction,
        policy=policy, episode_tokens=75000, max_image_obs=1,
        max_turns=turns, transcript_path=str(path),
    ))
    assert run["model_actions_used"] <= limit and run["rejected_actions"] == 0
    return run, json.loads(path.read_bytes()), json.loads((out / "result.json").read_bytes())


@pytest.mark.parametrize("name,turn", [("clutter", 5), ("clutter", 4), ("scene", 2)])
@pytest.mark.parametrize("original_guard", [True, False])
def test_guarded_carry_from_recorded_grasp(monkeypatch, tmp_path, name, turn, original_guard):
    """Freeze the choices through the blocked carry. Do not replay stale later decisions."""
    from pathlib import Path

    from driver.grounding import Grounding
    from driver.receipts import commands, read

    if original_guard:
        # Ablate only contact continuity. The original guard stops on any contact.
        monkeypatch.setattr(Grounding, "_pinch", lambda *_: None)

    root = Path("docs/evidence/87") / name
    record, = read(root / "choices.json")["records"]
    original, = read(root / "audit.json")

    def script(i, messages, tools):
        call, = record["turns"][i]["tool_calls"]
        if i == turn - 1 and turn != 5:
            return "position", dict(frame=turn, arm="robot0",
                                    offset=[0, 0, .09], max_actions=3, fallback_camera="agentview",
                                    second_camera="robot0_eye_in_hand")
        return call["name"], call["arguments"]

    out = tmp_path / "carry"
    _, trace, result = run_offline(monkeypatch, out, "libero", record["task"], record["state"],
                              script, turns=turn, policy="agent", model_name="gpt-6.1-sol")
    moves, _ = commands(out, verify=False)
    event = [e for e in trace if e["type"] == "adaptive_event"][-1]
    prefix = len(original["commands"]) - int(turn == 4)
    assert moves[:prefix] == original["commands"][:prefix]
    item = "cream_cheese_1" if name == "clutter" else "white_bowl_1"
    gap = result["scene_gt"][item + "_to_robot0_eef_pos"]
    assert math.dist(gap, [0, 0, 0]) < .04
    if original_guard:
        assert event["actions"] == 1 and "Contact detected" in event["stage"]
        assert not event["reach"]["within_tolerance"]
        return
    if turn == 5:
        assert "insufficient visible free space" in event["stage"]
    else:
        assert event["reach"]["within_tolerance"]
        assert math.hypot(*event["reach"]["residual_xyz_m"]) < .004
        assert event["actions"] == 2
    assert event["actions"] == event["reach"]["co_moving_finger_steps"]


@pytest.mark.parametrize("direct", [False, True])
def test_loaded_route_search_budget(monkeypatch, tmp_path, direct):
    from pathlib import Path

    from driver.receipts import commands, read

    root = Path("docs/evidence/88/clutter")
    record, = read(root / "choices.json")["records"]
    original, = read(root / "audit.json")

    def script(i, messages, tools):
        call, = record["turns"][i]["tool_calls"]
        args = call["arguments"]
        if i == 5 and direct:
            args = dict(json.loads(args), direct_only=True)
        return call["name"], args

    out = tmp_path / "route"
    _, trace, _ = run_offline(monkeypatch, out, "libero", record["task"], record["state"],
                              script, turns=6, policy="agent", model_name="gpt-6.1-sol")
    moves, _ = commands(out, verify=False)
    assert moves == original["commands"]
    event = [e for e in trace if e["type"] == "adaptive_event"][-1]
    reach = event["reach"]
    assert not reach["within_tolerance"]
    assert reach["blocked_steps"]["direct"]["optical_shortfall_m"] > 0
    assert "hand_z_minus_sample_m" in reach["blocked_steps"]["direct"]
    assert ("left" in reach["rejected"]) != direct
    assert reach["depth_left"] > 5 if direct else reach["depth_left"] == 5


def test_foreground_world_height_preserves_stop(monkeypatch, tmp_path):
    from pathlib import Path

    from driver.receipts import commands, read

    root = Path("docs/evidence/91/scene")
    record, = read(root / "choices.json")["records"]
    original, = read(root / "audit.json")

    def script(i, messages, tools):
        call, = record["turns"][i]["tool_calls"]
        return call["name"], call["arguments"]

    out = tmp_path / "height"
    _, trace, _ = run_offline(monkeypatch, out, "libero", record["task"], record["state"],
                              script, turns=3, policy="agent", model_name="gpt-6.1-sol")
    assert commands(out, verify=False)[0] == original["commands"]
    event = [e for e in trace if e["type"] == "adaptive_event"][-1]
    assert event["actions"] == 0 and not event["reach"]["within_tolerance"]
    step = event["reach"]["blocked_steps"]["direct"]
    assert step["hand_z_minus_sample_m"] == pytest.approx(.04474, abs=.0002)
    assert step["optical_shortfall_m"] == pytest.approx(.02933, abs=.0002)


@pytest.mark.parametrize("case,turn,reason", [
    ("clutter", 7, "Measured Z span 0.0009"),
    ("object-anchor", 1, "Measured Y span 0.08637"),
])
def test_grasp_limit_from_recorded_windows(monkeypatch, tmp_path, case, turn, reason):
    from pathlib import Path

    from driver.receipts import commands, read

    root = Path("docs/evidence/93") / case
    record, = read(root / "choices.json")["records"]
    original, = read(root / "audit.json")

    def script(i, messages, tools):
        return _reviewed_window_call(record, i, case == "clutter", messages)

    out = tmp_path / "grasp"
    _, trace, _ = run_offline(monkeypatch, out, "libero", record["task"], record["state"],
                              script, turns=turn + int(case == "clutter"), policy="agent",
                              model_name="gpt-6.1-sol")
    assert commands(out, verify=False)[0] == original["commands"]
    event = [e for e in trace if e["type"] == "adaptive_event"][-1]
    assert event["actions"] == 0 and reason in str(event["stage"])


@pytest.mark.parametrize("case,turn", [("object-anchor-1", 1), ("identity-1", 4)])
def test_interruption_evidence_without_extra_motion(monkeypatch, tmp_path, case, turn):
    from pathlib import Path

    from driver.receipts import commands, read

    root = Path("docs/evidence/95") / case
    record, = read(root / "choices.json")["records"]
    original, = read(root / "audit.json")

    def script(i, messages, tools):
        call, = record["turns"][i]["tool_calls"]
        return call["name"], call["arguments"]

    out = tmp_path / "evidence"
    _, trace, _ = run_offline(monkeypatch, out, "libero", record["task"], record["state"],
                              script, turns=turn, policy="agent", model_name="gpt-6.1-sol")
    assert commands(out, verify=False)[0] == original["commands"]
    event = [e for e in trace if e["type"] == "adaptive_event"][-1]
    info = json.loads(event["stage"])["interruption"]
    if turn == 1:
        points = info["pixel_xy_world_z_m"]
        assert len(points) == 16
        assert all(106 <= x <= 121 and 148 <= y <= 163 for x, y, _ in points)
    else:
        assert info["stop"] == "collision_or_blocked"
        assert info["waypoint_xyz_m"] != info["planned_contact_xyz_m"]
        assert info["waypoint_residual_m"] == pytest.approx([-.01, .018, -.0138], abs=.0002)


def _reviewed_window_call(record, i, review, messages):
    # The original wrong source was corrected after moving the camera. Explicitly
    # confirm the new region only after the model receives the continuity warning.
    call, = record["turns"][i - int(review and i >= 5)]["tool_calls"]
    if review and i == 5:
        assert "Source changed" in str(messages)
        return call["name"], dict(json.loads(call["arguments"]), confirm_change=True)
    return call["name"], call["arguments"]


def test_empty_hand_stationary_open(monkeypatch, tmp_path):
    from pathlib import Path

    from driver.receipts import commands, read

    root = Path("docs/evidence/97/object-anchor-2")
    record, = read(root / "choices.json")["records"]
    original, = read(root / "audit.json")

    def script(i, messages, tools):
        call, = record["turns"][i]["tool_calls"]
        return call["name"], call["arguments"]

    out = tmp_path / "empty"
    _, trace, _ = run_offline(monkeypatch, out, "libero", record["task"], record["state"],
                              script, turns=2, policy="agent", model_name="gpt-6.1-sol")
    moves, _ = commands(out, verify=False)
    assert moves[:-1] == original["commands"]
    assert moves[-1]["robot0"]["gripper"] == 0
    assert [e["type"] for e in trace if e["type"] in ("safety_stop", "empty_hand_reset")] == [
        "safety_stop", "empty_hand_reset"]


def test_fresh_patch_interrupts_rejection_count_once(monkeypatch, tmp_path):
    from pathlib import Path

    from driver.receipts import read

    record, = read(Path("docs/evidence/98/object-anchor-1/choices.json"))["records"]

    def script(i, messages, tools):
        if i == 5:
            return "finish", {"reason": "No motion. Unable to confirm selection."}
        call, = record["turns"][i]["tool_calls"]
        return call["name"], call["arguments"]

    run, trace, _ = run_offline(monkeypatch, tmp_path / "inspect", "libero", record["task"],
                                 record["state"], script, turns=6, policy="agent", model_name="gpt-6.1-sol")
    assert run["model_actions_used"] == 0
    assert [e["turn"] for e in trace if e["type"] == "measurement_progress"] == [3]
    assert len([e for e in trace if e["type"] == "assistant"]) == 6


@pytest.mark.parametrize("step,case,turn,role", [
    (98, "object-anchor-1", 2, "source"), (99, "object-anchor-0", 6, "destination"),
    (93, "clutter", 5, "destination"),
])
def test_mixed_window_feedback(monkeypatch, tmp_path, step, case, turn, role):
    from pathlib import Path

    from driver.receipts import commands, read

    root = Path("docs/evidence") / str(step) / case
    record, = read(root / "choices.json")["records"]
    original, = read(root / "audit.json")

    def script(i, messages, tools):
        return _reviewed_window_call(record, i, step == 93, messages)

    out = tmp_path / "mixed"
    _, trace, _ = run_offline(monkeypatch, out, "libero", record["task"], record["state"],
                              script, turns=turn + int(step == 93), policy="agent", model_name="gpt-6.1-sol")
    assert commands(out, verify=False)[0] == original["commands"]
    event = [e for e in trace if e["type"] == "adaptive_event"][-1]
    result = json.loads(event["stage"])
    assert event["turn"] == turn + int(step == 93) and event["actions"] == 0
    assert f"Check {role} window" in result["stage"]
    x0, y0, x1, y1 = json.loads(script(turn-1, [], [])[1])[role]
    points = result["interruption"]["pixel_xy_world_z_m"]
    assert points and all(x0 <= x <= x1 and y0 <= y <= y1 for x, y, _ in points)


def test_disjoint_source_pauses_before_recorded_wrong_grasp(monkeypatch, tmp_path):
    from pathlib import Path

    from driver.receipts import commands, read

    root = Path("docs/evidence/100/object-anchor-3")
    record, = read(root / "choices.json")["records"]
    original, = read(root / "audit.json")

    def script(i, messages, tools):
        call, = record["turns"][i]["tool_calls"]
        return call["name"], call["arguments"]

    out = tmp_path / "guard"
    _, trace, _ = run_offline(monkeypatch, out, "libero", record["task"], record["state"],
                              script, turns=7, policy="agent", model_name="gpt-6.1-sol")
    event = [e for e in trace if e["type"] == "adaptive_event"][-1]
    assert event["turn"] == 7 and event["actions"] == 0 and "Source changed" in event["stage"]
    moves, _ = commands(out, verify=False)
    assert moves and moves == original["commands"][:len(moves)]
    assert all(m["robot0"].get("gripper", 0) != 1 for m in moves)


@pytest.mark.parametrize("case,turn,prefix", [("mug-0", 5, 11), ("identity-1", 1, 7)])
def test_tracking_error_separates_command_and_response(monkeypatch, tmp_path, case, turn, prefix):
    from pathlib import Path

    from driver.receipts import commands, read

    root = Path("docs/evidence/102") / case
    record, = read(root / "choices.json")["records"]
    original, = read(root / "audit.json")

    def script(i, messages, tools):
        call, = record["turns"][i]["tool_calls"]
        return call["name"], call["arguments"]

    out = tmp_path / "tracking"
    _, trace, _ = run_offline(monkeypatch, out, "libero", record["task"], record["state"],
                              script, turns=turn, policy="agent", model_name="gpt-6.1-sol")
    moves, _ = commands(out, verify=False)
    assert moves == original["commands"][:prefix]
    event = [e for e in trace if e["type"] == "adaptive_event"][-1]
    info = json.loads(event["stage"])["interruption"]["tracking"]
    assert info["requested_xyz_m"] == moves[-1]["robot0"]["delta_pos"]
    assert info["rotation_limits_rad"]["robot0"] == .35
    assert info["contact_parts"] == []
    assert math.dist(info["requested_xyz_m"], info["measured_xyz_m"]) > .01


def test_t701_withdraw_after_release(monkeypatch, tmp_path):
    from pathlib import Path

    from driver.receipts import commands, read
    from driver.trajectory import replay_recording

    root = Path("docs/evidence/86/side")
    record, = read(root / "choices.json")["records"]
    original, = read(root / "audit.json")

    def script(i, messages, tools):
        if i < 2:
            call, = record["turns"][i]["tool_calls"]
            return call["name"], call["arguments"]
        if i == 2:
            return "operate", dict(frame=2, arm="robot1", mode="withdraw",
                                   delta=[0, 0, .09], max_actions=6)
        assert any("hand settled" in m["content"] for m in messages if m["role"] == "tool")
        return "finish", {}

    out = tmp_path / "withdraw"
    run_offline(monkeypatch, out, "t701", "t701_sort_pads", 25, script, seed=1, policy="agent",
                model_name="gpt-6.1-sol", limit_aware=True)
    moves, _ = commands(out, verify=False)
    assert moves[:-6] == original["commands"][:-3]
    replay = replay_recording(out, probe_pads="left:left")
    assert replay["matched"] and replay["pads"]["passed"]


@pytest.mark.parametrize("camera", [None, "agentview", "robot0_eye_in_hand", "paired"])
@pytest.mark.parametrize("task_id,turn", [(6,3), (8,4), (43,4), (55,5), (57,4), (60,5),
                                          (66,4), (19,7), (37,2)])
def test_exposed_position_blockers(monkeypatch, tmp_path, task_id, turn, camera):
    """Hold every reply fixed through the first rejection except the optional camera."""
    folder = campaigns() / "71" / f"t{task_id:02d}_sol"
    if task_id == 37:
        # Step 77's faster carry consumes the entire episode before the
        # recorded position request. Restore the Step 71 stride for this
        # camera comparison only, and verify the physical prefix below.
        monkeypatch.setattr(llm_agent, "_carry_stride", lambda ctx, waypoints: None)
    state = int(task_id == 19)
    record = json.loads((folder / "choices.json").read_bytes())["records"][state]
    assert record["state"] == state
    turns = record["turns"][:turn]
    call, = turns[-1]["tool_calls"]
    assert call["name"] == "position"
    witness = {}
    if camera == "paired":
        call["arguments"] = dict(json.loads(call["arguments"]), fallback_camera="agentview",
                                 second_camera="robot0_eye_in_hand")
        # A read-only endpoint measurement, independent of the planner. Never pass
        # the result to the policy or replace the requested target with its solution.
        original_call = llm_agent._adaptive_call

        async def measure(ctx, name, call_id, args):
            if ctx.turns == turn and name == "position":
                arm = args["arm"]
                here = ctx.grounding.positions[arm]
                target = [p+d for p, d in zip(here, args["offset"], strict=True)]
                result = llm_agent.json_text(await ctx.session.call_tool(
                    "check_reachability", {"arm": arm, "target_xyz": target}))
                assert result["step"] == ctx.grounding.step and not result["collision_checked"]
                witness.update(result)
            return await original_call(ctx, name, call_id, args)

        monkeypatch.setattr(llm_agent, "_adaptive_call", measure)
    elif camera:
        call["arguments"] = dict(json.loads(call["arguments"]), fallback_camera=camera)

    def script(i, messages, tools):
        return [(c["name"], c["arguments"]) for c in turns[i]["tool_calls"]]

    out = tmp_path / "blocked"
    _, events, _ = run_offline(monkeypatch, out, "libero", record["task"], state, script,
                               turns=len(turns), policy="agent", model_name="gpt-6.1-sol")
    final = [e for e in events if e["type"] == "adaptive_event"][-1]
    assert final["skill"] == "position" and final["turn"] == turn
    probes = [e for e in events if e["type"] == "alternate_view" and e["turn"] == turn]
    if camera:
        allowed = {"agentview", "robot0_eye_in_hand"} if camera == "paired" else {camera}
        assert probes and all(e["camera"] in allowed for e in probes), final
        if final["actions"]:
            assert any(e["peak"] is not None and e["windows"] > 0 for e in probes)
    else:
        assert not probes and not final["actions"] and "occluded path" in final["stage"]
    moves = [e["payload"] for e in map(json.loads, (out / "decisions.jsonl").read_bytes().splitlines())
             if e["type"] == "act_accepted"]
    n = final["actions"]
    start = len(moves)-n
    if task_id == 37:
        original = json.loads((folder / "audit.json").read_bytes())[state]
        assert start == original["accepted_phases"].index("direct")
        assert [m["action"] for m in moves[:start]] == original["commands"][:start]
    prior = (moves[start-1]["arms"] if start else
             next(e["meta"]["proprio"]["arms"] for e in events if e["type"] == "observe_result"))
    args = call["arguments"] if camera else json.loads(call["arguments"])
    origin = prior[args["arm"]]["ee_pos"]
    target = [p+d for p, d in zip(origin, args["offset"], strict=True)]
    progress = math.dist(target, origin) - math.dist(target, final["positions"][args["arm"]])
    contacts = [m["contact_parts_during_action"] for m in moves[start:]]
    if n:
        assert progress > .001
    if camera == "paired":
        original = json.loads((folder / "audit.json").read_bytes())[state]
        with (out / "decisions.jsonl").open("rb") as stream:
            initial = next(e["payload"] for e in map(json.loads, stream) if e["type"] == "observation")
        assert {k: v["sha256"] for k, v in initial["cameras"].items()} == original["initial_cameras"]
        assert witness and [m["action"] for m in moves[:start]] == original["commands"][:start]
        reach = final["reach"]
        assert reach["residual_xyz_m"] == pytest.approx(
            [t-p for t, p in zip(target, final["positions"][args["arm"]], strict=True)], abs=1e-5)
        assert reach["within_tolerance"] == (math.dist(target, final["positions"][args["arm"]]) < .004)
        assert reach["actions_left"] == 40-len(moves)
        prior_contacts = moves[start-1]["contact_parts_during_action"] if start else []
        assert all(set(parts) <= set(prior_contacts) for parts in contacts), contacts
        if task_id in {6, 8, 43, 55, 57, 60}:
            assert n and not any(contacts) and progress > .001
        result = dict(task=record["task"], state=state, turn=turn, origin=origin, target=target,
                      endpoint_ik=witness, progress_m=progress, contacts=contacts, prefix=start,
                      prior_contacts=prior_contacts,
                      actions=n, feedback=reach, probes=probes, stage=final["stage"])
        (tmp_path / "route.json").write_text(json.dumps(result, indent=2))
    print(record["task"], camera, n, round(progress, 4), contacts, final["stage"][:36])


def test_wrist_clearance_preserves_decision_after_partial_reach(monkeypatch, tmp_path):
    root = campaigns() / "82/p18"
    record, = json.loads((root / "choices.json").read_bytes())["records"]
    config = json.loads((root / "bench_summary.json").read_bytes())
    calls = record["turns"]

    def script(i, messages, tools):
        if i == len(calls):
            assert "No contact reported" in str(messages)
            return "finish", {"reason": "Stop at the last measured pose."}
        call, = calls[i]["tool_calls"]
        return call["name"], call["arguments"]

    run, events, _ = run_offline(monkeypatch, tmp_path / "wrist", "t701", record["task"],
                                 record["state"], script, turns=len(calls)+1, seed=config["seed"],
                                 limit_aware=True, policy="agent", instruction=config["instruction"])
    assert run["model_actions_used"] == 1
    views = [event for event in events if event["type"] == "alternate_view"]
    assert views[0]["peak"] is not None and views[-1]["reason"] == "insufficient depth budget"
    assert any(event["type"] == "unverified_report" for event in events)


def test_partial_reach_returns_control_to_model(monkeypatch, tmp_path):
    archive = campaigns() / "77/t43_sol/choices.json"
    record, = json.loads(archive.read_bytes())["records"]
    turns = record["turns"]

    def script(i, messages, tools):
        if i == len(turns):
            assert "2 remaining" in str(messages[-1])
            return "finish", {}
        call, = turns[i]["tool_calls"]
        return call["name"], call["arguments"]

    run, events, result = run_offline(monkeypatch, tmp_path / "partial", "libero", record["task"],
                                      record["state"], script, turns=len(turns)+1,
                                      policy="agent", model_name="gpt-6.1-sol")
    moves = [e for e in events if e["type"] == "adaptive_event" and e["skill"] == "position"]
    assert "Advanced" in moves[0]["stage"] and "occluded" in moves[1]["stage"]
    assert run["model_actions_used"] == 1 and result["stop_reason"] == "finished_by_client"
    assert run["driver_stop_reason"] is None


def test_elevated_placement_from_frozen_requests(monkeypatch, tmp_path):
    """Stop at the first changed physical outcome. Later recorded decisions are stale."""
    from driver.trajectory import replay_recording

    archive = campaigns() / "76/t43_sol/choices.json"
    record, = json.loads(archive.read_bytes())["records"]
    calls = record["turns"][:5]
    assert calls[-1]["tool_calls"][0]["name"] == "relocate"

    def script(i, messages, tools):
        call, = calls[i]["tool_calls"]
        return call["name"], call["arguments"]

    out = tmp_path / "placement"
    run, events, native = run_offline(monkeypatch, out, "libero", record["task"], record["state"],
                                      script, turns=len(calls), policy="agent", model_name="gpt-6.1-sol")
    assert native["success"] and run["model_actions_used"] <= 40
    assert any(e["type"] == "alternate_view" and e["peak"] is not None for e in events)
    assert native["budgets"]["depth_queries"]["used"] <= 24
    audit = replay_recording(out, probe_placement=True)
    assert audit["matched"] and audit["placement"]["passed"], audit["placement"]


def test_custom_cross_workspace_recovery(monkeypatch, tmp_path):
    def script(i, messages, tools):
        if i == 0:
            return "track_patches", dict(frame=1, cameras=["robot0_eye_in_hand", "robot1_eye_in_hand",
                                                          "birdview"], hue_ranges=[[110, 140], [335, 359]],
                                         area_px=[400, 50000])
        if i == 1:
            steps = [dict(op=op, arm=f"robot{arm}", region=region)
                     for op, arm, region in (("pick", 0, "A"), ("pick", 1, "B"),
                                             ("place", 0, "C"), ("place", 1, "D"))]
            return "manipulate", dict(frame=1, steps=steps)
        if i == 2:
            assert "destination outside local transfer workspace" in str(messages[-1])
            assert "0.250" in str(messages[-1]) and "2 remaining" in str(messages[-1])
            return "operate", dict(arm="robot0", frame=1, mode="align", delta=[0, 0, .01], max_actions=1)
        return "finish", {}

    run, events, _ = run_offline(monkeypatch, tmp_path / "cross", "t701", "t701_cue_transfer",
                                 2, script, policy="agent", seed=2122636095,
                                 instruction="Place the cube on a different color pad.")
    assert run["model_actions_used"] == 1
    assert any(e["type"] == "adaptive_event" and e["skill"] == "manipulate"
               and not e["actions"] for e in events)


@pytest.mark.parametrize("env,task", [("t701", "t701_sort_pads"), ("libero", "libero_spatial/0")])
def test_reach_floor_and_free_space(monkeypatch, tmp_path, env, task):
    """Probe the floor guard and T701 joint margin before a short free-space step."""
    offsets = [-.5, .015] if env == "libero" else [-.5, .015, -.015]

    def script(i, messages, tools):
        if i == len(offsets):
            assert "residual_xyz_m" in str(messages) and "actions_left" in str(messages)
            return "finish", {"reason": "End reach check."}
        return "position", dict(frame=1, arm="robot0", max_actions=2, offset=[0, 0, offsets[i]],
                                fallback_camera="agentview", second_camera="robot0_eye_in_hand")

    _, events, _ = run_offline(monkeypatch, tmp_path / "clear", env, task, 0, script, turns=len(offsets)+1,
                               policy="agent", model_name="gpt-6.1-sol", limit_aware=env == "t701")
    blocked, *limits, clear = [e for e in events
                               if e["type"] == "adaptive_event" and e["skill"] == "position"]
    assert not blocked["actions"] and "floor" in blocked["stage"]
    assert blocked["reach"]["actions_left"] == 40 and not blocked["reach"]["within_tolerance"]
    if env == "t701":
        limit, = limits
        assert not limit["actions"] and "Joint margin" in limit["stage"]
    assert clear["actions"] and clear["reach"]["contact_parts"] == [], clear
    assert clear["reach"]["within_tolerance"], clear


@pytest.mark.parametrize("env,task", [("t701", "t701_sort_pads"), ("libero", "libero_spatial/0")])
def test_position_interrupt(monkeypatch, tmp_path, env, task):
    goal = dict(frame=1, arm="robot0", offset=[0, 0, 0.015], max_actions=2)

    def script(i, messages, tools):
        if not i:
            return "take_control", {}
        assert {"position", "act", "observe", "read_depth", "cancel", "finish"} <= tools
        return [("position", goal), ("position", goal), ("cancel", {}),
                ("position", {**goal, "frame": 2}), ("finish", {})][i-1]

    run, events, _ = run_offline(monkeypatch, tmp_path / "trial", env, task, 0, script)
    decisions = [e for e in events if e["type"] == "adaptive_event" and e["skill"] != "take_control"]
    assert 0 < run["model_actions_used"] == decisions[0]["actions"] <= 2
    assert [e["actions"] for e in decisions[1:]] == [0, 0, 0]
    assert "Expired" in decisions[1]["stage"] and "Expired" in decisions[-1]["stage"]
    assert decisions[2]["stage"] == "cancelled"


@pytest.mark.parametrize("state,point", [(0, [220, 263]), (1, [223, 250])])
def test_agent_selects_unlisted_point(monkeypatch, tmp_path, state, point):
    def script(i, messages, tools):
        assert "act" in tools and "push_at" in tools and "push_line" not in tools
        if i:
            return "finish", {}
        return "push_at", dict(frame=_frame(messages), arm="robot0", camera="agentview",
                               pixel=point, along=[0, 14], toward="left")

    run, events, _ = run_offline(monkeypatch, tmp_path / "agent", "libero", "libero_90/0",
                                 state, script, policy="agent")
    assert not any(e["type"] in ("contact_survey", "adaptive_view") for e in events)
    assert run["native_success"], [e["stage"] for e in events if e["type"] == "adaptive_event"]


def test_agent_revises_contact_camera(monkeypatch, tmp_path):
    # Recorded rejected overhead selection, then an independent model-selected view.
    def script(i, messages, tools):
        if i > 1:
            return "finish", {}
        if i:
            assert "Other RGB cameras" in messages[-1]["content"]
        return "push_at", dict(frame=_frame(messages), arm="robot0", toward="left",
                               camera=["birdview", "agentview"][i],
                               pixel=[[117, 158], [225, 248]][i], along=[0, [12, 14][i]])

    run, events, _ = run_offline(monkeypatch, tmp_path / "agent", "libero", "libero_90/0",
                                 0, script, policy="agent")
    assert run["native_success"]
    assert next(e for e in events if e["type"] == "adaptive_event")["actions"] == 0


@pytest.mark.parametrize("env,task", [("libero", "libero_spatial/0"), ("t701", "t701_sort_pads")])
def test_agent_optional_operations(monkeypatch, tmp_path, env, task):
    def script(i, messages, tools):
        assert {"inspect_patch", "measure_windows", "operate", "act", "position"} <= tools
        window = [185, 253, 195, 263] if env == "t701" else [40, 40, 51, 51]
        if not i:
            return "measure_windows", dict(frame=1, windows=[
                dict(camera="birdview", window=window), dict(camera="agentview", window=[1, 1, 5, 5])])
        if i == 1:
            assert "centers_m" in messages[-1]["content"]
            return "inspect_patch", dict(frame=1, camera="birdview", window=window,
                                         project_to="agentview")
        if i == 2:
            assert "samples_m" in messages[-1]["content"]
            return "operate", dict(frame=1, arm="robot0", mode="lift", delta=[0, 0, .012], max_actions=2)
        assert _frame(messages) == 2
        return "finish", {}

    _, events, _ = run_offline(monkeypatch, tmp_path / "operations", env, task, 0, script, policy="agent")
    batch, inspect, move = [e for e in events if e["type"] == "adaptive_event"]
    assert batch["actions"] == 0 and len(batch["stage"]["centers_m"]) == 2
    assert batch["stage"]["centers_m"][0] == inspect["stage"]["center_m"]
    assert inspect["actions"] == 0 and "projection" in inspect["stage"]
    assert 1 <= move["actions"] <= 2
    assert move["stage"]["end_m"][2] > move["stage"]["start_m"][2]


@pytest.mark.parametrize("env,task", [("libero", "libero_90/13"), ("t701", "t701_cue_transfer")])
def test_agent_readonly_feasibility(monkeypatch, tmp_path, env, task):
    def script(i, messages, tools):
        assert {"check_reachability", "plan_motion"} <= tools
        if i == 0:
            return "check_reachability", dict(frame=1, arm="robot0", target_xyz=[4, 0, .1])
        result = json.loads(messages[-1]["content"])
        assert result["actions"] == 0
        if i == 1:
            assert result["stage"]["reachable"] is None
            target = result["stage"]["start_xyz"]
            target[2] += .012
            return "plan_motion", dict(frame=1, arm="robot0", target_xyz=target)
        assert result["stage"]["reachable"]
        assert result["stage"]["segment"]["min_actions"] == 1
        assert result["stage"]["queries_left"] == 22
        return "finish", {}

    run, _, _ = run_offline(monkeypatch, tmp_path / "ik", env, task, 2, script,
                            policy="agent", seed=2122636095)
    assert run["model_actions_used"] == 0


def test_agent_separate_press_decisions(monkeypatch, tmp_path):
    # Centers from the two recorded Step 47 wrist patches, without color filtering.
    def script(i, messages, tools):
        assert "act" in tools and "press_at" in tools and "press" not in tools
        if i > 1:
            return "finish", {}
        arm = f"robot{i}"
        return "press_at", dict(frame=_frame(messages), arm=arm, camera=arm+"_eye_in_hand",
                                pixel=[[224, 278], [314, 300]][i])

    run, events, _ = run_offline(monkeypatch, tmp_path / "agent", "t701", "t701_button_sequence",
                                 0, script, policy="agent")
    assert run["native_success"], [e["stage"] for e in events if e["type"] == "adaptive_event"]
    assert [e["frame"] for e in events if e["type"] == "adaptive_event"] == [1, 2]


@pytest.mark.parametrize("task", ["t701_sort_pads", "t701_box_on_box", "regression/shifted_pads"])
def test_agent_optional_tracking(monkeypatch, tmp_path, task):
    stack = task == "t701_box_on_box"

    def script(i, messages, tools):
        frame = _frame(messages)
        if i in (0, 2):
            cams = ["birdview"] if i else ["birdview", "robot0_eye_in_hand", "robot1_eye_in_hand"]
            return "track_patches", dict(frame=frame, cameras=cams, hue_ranges=[[0, 359]],
                                         area_px=[256, 200000])
        if i == 3:
            return "place_held", dict(frame=frame, destinations={"robot0": "A", "robot1": "B"})
        assert i == 1
        order = [(0, "B"), (0, "A"), (1, "C"), (1, "B")] if stack else [
            (0, "C"), (1, "D"), (0, "A"), (1, "B")]
        return "manipulate", dict(frame=frame, steps=[
            dict(arm=f"robot{arm}", region=key, op="pick" if (j % 2 == 0 if stack else j < 2) else "place")
            for j, (arm, key) in enumerate(order)])

    run, events, native = run_offline(monkeypatch, tmp_path / "agent", "t701", task, 0, script,
                                      limit=50 if stack else 40, turns=4, policy="agent")
    assert run["native_success"], [e["stage"] for e in events if e["type"] == "adaptive_event"]
    assert native["scene_gt"]["supported_steps"] >= native["scene_gt"]["required_steps"]
    if task == "regression/shifted_pads":
        assert any(e["type"] == "revised_goal" for e in events)


def test_t701_cue_transfer_guard_and_layouts():
    from environments.registry import load_episode

    for state in range(3):
        bundle = load_episode("t701", "t701_cue_transfer", seed=0, init_state_index=state)
        try:
            verdict = bundle.backend.result()
            selection = verdict["scene_gt"]["selective"]
            assert selection["required_side"] != selection["cue_side"]
            assert selection["protected"]["first_violation_step"] is None
            assert not verdict["success"]
        finally:
            bundle.backend.close()


def test_agent_relocate_rim(monkeypatch, tmp_path):
    # Step 39 exposed windows, supplied directly without the indexed menu.
    def script(i, messages, tools):
        if i > 1:
            return "finish", {}
        if i:
            assert "occludes SOURCE" in messages[-1]["content"]
        return "relocate", dict(frame=_frame(messages),
                                source=[147, 138, 171, 162] if i else [121, 126, 129, 134],
                                destination=[146, 157, 170, 181], grasp="rim", support="surface")

    run, events, _ = run_offline(monkeypatch, tmp_path / "agent", "libero", "libero_spatial/0",
                                 0, script, policy="agent")
    assert not any(e["type"] in ("contact_survey", "adaptive_view") for e in events)
    assert run["native_success"], [e["stage"] for e in events if e["type"] == "adaptive_event"]


@pytest.mark.parametrize("case,steps,source,destination,grasp,support", [
    ("wine", 4, [133, 131, 141, 139], [70, 131, 100, 161], "side", "incline"),
    ("cheese", 7, [113, 149, 121, 157], [145, 137, 167, 159], "top", "container"),
    ("hold", 4, [117, 133, 137, 153], [114, 154, 138, 178], "rim", "surface"),
])
def test_agent_relocate_after_view_change(monkeypatch, tmp_path, case, steps, source, destination,
                                          grasp, support):
    root = campaigns() / "39" / f"gate39_{case}"
    record = json.loads((root / "audit.json").read_bytes())[0]

    def script(i, messages, tools):
        if i < steps:
            return "act", {"arms": record["commands"][i]}
        if i == steps:
            return "relocate", dict(frame=_frame(messages), source=source, destination=destination,
                                    grasp=grasp, support=support)
        return "finish", {}

    run, events, _ = run_offline(monkeypatch, tmp_path / "agent", "libero", record["identity"]["task"],
                                 0, script, policy="agent", turns=steps+2)
    assert run["native_success"], [e["stage"] for e in events if e["type"] == "adaptive_event"]


@pytest.mark.parametrize("task,source,destination,grasp,support", [
    ("libero_90/27", [133, 131, 141, 139], [70, 131, 100, 161], "side", "incline"),
    ("libero_goal/8", [117, 133, 137, 153], [114, 154, 138, 178], "rim", "surface"),
    ("libero_spatial/0", [147, 138, 171, 162], [146, 157, 170, 181], "rim", "surface"),
])
def test_agent_revise_after_measurement(monkeypatch, tmp_path, task, source, destination, grasp, support):
    def script(i, messages, tools):
        if i == 0:
            if task == "libero_spatial/0":
                return "relocate", dict(frame=1, source=[150, 140, 167, 158],
                                        destination=[149, 158, 169, 176], grasp="rim", support="container")
            return "clear_view", dict(frame=1, direction="+Y")
        if i == 1:
            if task == "libero_spatial/0":
                assert "enclosing rim" in messages[-1]["content"]
            else:
                assert _frame(messages) == 2
            return "relocate", dict(frame=_frame(messages), source=source, destination=destination,
                                    grasp=grasp, support=support)
        return "finish", {}

    run, events, _ = run_offline(monkeypatch, tmp_path / "agent", "libero", task,
                                 0, script, policy="agent")
    assert run["native_success"], [e["stage"] for e in events if e["type"] == "adaptive_event"]


def test_agent_can_reselect_after_infeasible_grasp(monkeypatch, tmp_path):
    def script(i, messages, tools):
        if i > 1:
            return "finish", {}
        if i:
            assert "No feasible grasp" in messages[-1]["content"]
        return "relocate", dict(frame=_frame(messages), grasp="top", support="container",
                                source=[[108, 145, 123, 159], [111, 146, 123, 161]][i],
                                destination=[147, 139, 169, 158])

    run, events, _ = run_offline(monkeypatch, tmp_path / "agent", "libero", "libero_object/1",
                                 0, script, policy="agent")
    assert run["native_success"], [e["stage"] for e in events if e["type"] == "transfer_result"]
    assert next(e for e in events if e["type"] == "transfer_result")["actions"] == 0


@pytest.mark.parametrize("case,state", [
    ("t13", 0), ("t57", 0), ("t57", 1), ("t59", 0), ("bowl", 0), ("hold", 0),
])
def test_agent_release_before_terminal_contact(monkeypatch, tmp_path, case, state):
    from driver.trajectory import replay_recording

    step = 67 if case.startswith("t") else 66
    root = campaigns() / f"{step}/{case}_sol"
    record = json.loads((root / "choices.json").read_bytes())["records"][state]
    turns = record["turns"]

    def script(i, messages, tools):
        if i >= len(turns):
            return "finish", {}
        fn, = turns[i]["tool_calls"]
        return fn["name"], json.loads(fn["arguments"])

    out = tmp_path / "placement"
    run, events, _ = run_offline(monkeypatch, out, "libero", record["task"], state, script,
                                 policy="agent", turns=len(turns)+1)
    assert run["native_success"], [e["stage"] for e in events if e["type"] == "transfer_result"]
    assert any(e["type"] == "act_result" and e["phase"] == "release" for e in events)
    result = replay_recording(out, probe_placement=True)
    assert result["matched"] and result["placement"]["passed"], result["placement"].get("checks")


def test_agent_mixed_depth_side_window(monkeypatch, tmp_path):
    def script(i, messages, tools):
        if not i:
            return "clear_view", {"frame": 1, "direction": "+Y"}
        if i == 1:
            return "relocate", dict(frame=2, source=[132, 128, 145, 144],
                                    destination=[70, 130, 94, 160], grasp="side", support="incline")
        return "finish", {}

    run, events, _ = run_offline(monkeypatch, tmp_path / "agent", "libero", "libero_90/27",
                                 0, script, policy="agent")
    assert any(e["type"] == "center_check" and e["consistent"] for e in events)
    assert [e["phase"] for e in events if e["type"] == "act_result"][-2:] == ["release", "settle"]
    assert run["native_success"], [e["stage"] for e in events if e["type"] == "adaptive_event"]


@pytest.mark.parametrize("step,check", [
    (59, "support_extent"), (58, "wrist_resample"), (57, "support_extent")
])
def test_agent_checks_support_span(monkeypatch, tmp_path, step, check):
    root = campaigns() / f"{step}/wine_sol"
    turns = json.loads((root / "choices.json").read_bytes())["records"][0]["turns"]

    def script(i, messages, tools):
        if i >= 2:
            return "finish", {}
        fn, = turns[i]["tool_calls"]
        return fn["name"], json.loads(fn["arguments"])

    run, events, _ = run_offline(monkeypatch, tmp_path / "agent", "libero", "libero_90/27",
                                 0, script, policy="agent")
    assert any(e["type"] == check and e.get("accepted", True) for e in events)
    assert run["native_success"], [e["stage"] for e in events if e["type"] == "adaptive_event"]


def _frame(messages):
    labels = [b["text"] for m in messages if isinstance(m.get("content"), list)
              for b in m["content"] if b.get("text", "").startswith("Current frame ")]
    return int(labels[-1].split()[2].rstrip("."))


@pytest.mark.parametrize("env", ["libero", "t701"])
def test_contact_hard_stop(monkeypatch, tmp_path, env):
    """Negative controls on exposed pick scenes. A rigid stop cannot certify a stroke."""
    horizontal = env == "libero"
    instruction = "Push the upper horizontal handle to the left" if horizontal else "Press the orange cube"
    task = "libero_spatial/0" if horizontal else "t701_sort_pads"

    def script(i, messages, tools):
        if i:
            return "finish", {}
        if horizontal:
            return "push_line", {"frame": _frame(messages), "target": "C", "toward": "left"}
        return "press", {"frame": _frame(messages), "order": ["A"]}

    run, events, result = run_offline(monkeypatch, tmp_path / "stroke", env, task, 0, script,
                                      instruction=instruction)
    steps = [e for e in events if e["type"] == "stroke_feedback"]
    assert not result["success"] and 1 < len(steps) < 26
    assert any(e["phase"] == "operating" and e["touches"] for e in steps)
    assert not any(e["type"] == "tool_error" for e in events)
    assert not run["rejected_actions"]
    assert not steps[-1]["touches"]


def _reviewed_slide(monkeypatch, out, task, state):
    """Use a reviewed choice only if both labelled images still match the evidence."""
    root = campaigns() / "47"
    reviews = json.loads((root / "followup.json").read_bytes())["step50"]["attempts"]
    review, = (r for r in reviews if (r["task"], r["layout"]) == (task, state))

    def script(i, messages, tools):
        if i:
            return "finish", {}
        frames = [base64.b64decode(b["image_url"]["url"].split(",", 1)[1])
                  for b in messages[-1]["content"] if b["type"] == "image_url"]
        assert [hashlib.sha256(im).hexdigest() for im in frames] == review["labelled_frames_sha256"]
        assert _frame(messages) == review["choice"]["frame"] and "push_line" in tools
        return "push_line", review["choice"].copy()

    run, events, result = run_offline(monkeypatch, out, "libero", task, state, script)
    steps = [e for e in events if e["type"] == "stroke_feedback"]
    assert all(not e["action_parts"] for e in steps if e["phase"] == "reaching")
    assert any(e["action_parts"] for e in steps)
    assert all("finger" in part for e in steps for part in e["action_parts"])
    assert run["native_success"] and result["success"]
    assert 0 < run["model_actions_used"] < 40
    return events


def test_libero_slide_under_partial_occlusion(monkeypatch, tmp_path):
    """Replay the initial SOL decision from Step 47 on its original exposed layout."""
    events = _reviewed_slide(monkeypatch, tmp_path / "slide", "libero_90/0", 0)
    survey = next(e for e in events if e["type"] == "contact_survey")
    assert "A" not in survey["eligible"] and "C" in survey["eligible"]
    steps = [e for e in events if e["type"] == "stroke_feedback"]
    assert any(e["action_parts"] and not e["touches"] for e in steps)


def test_libero_slide_below_overhang(monkeypatch, tmp_path):
    """Reproduce the reviewed choice that hit a neighboring rim at the old standoff."""
    events = _reviewed_slide(monkeypatch, tmp_path / "lower", "libero_90/22", 0)
    staging = next(e for e in events if e["type"] == "stroke_staging")
    assert staging["standoff_m"] < 0.065
    assert staging["wrist_lean_deg"] > 0


@pytest.mark.parametrize("task,state", [
    ("libero_90/22", 1), ("libero_90/22", 2),
    ("libero_90/28", 0), ("libero_90/28", 1), ("libero_90/28", 2),
    ("libero_90/0", 3), ("libero_90/0", 4),
])
def test_libero_slide_reviewed_layouts(monkeypatch, tmp_path, task, state):
    _reviewed_slide(monkeypatch, tmp_path / "slide", task, state)


@pytest.mark.parametrize("state", [0, 1, 2])
def test_t701_ordered_press_recorded_choice(tmp_path, state):
    """Use the recorded Luna order on both side assignments and the reversal."""
    from driver.receipts import read, reproduce

    root = campaigns() / "47/buttons_luna"
    record = read(root / "choices.json")["records"][state]
    assert record["state"] == state
    result = asyncio.run(reproduce(record, read(root / "bench_summary.json"), tmp_path / "press"))
    assert result["success"] and not result["exhausted"] and result["turns"] == 1


@pytest.mark.parametrize("state", [0, 1, 2])
def test_libero_hidden_bowl_rechecks_view_before_selection(tmp_path, state):
    """The recorded decision needs a new observation with the arm clear of the rim."""
    from driver.receipts import read, reproduce

    root = campaigns() / "39/gate39_hold"
    record = read(root / "choices.json")["records"][state]
    assert record["state"] == state
    trial = tmp_path / "bowl"
    check = asyncio.run(reproduce(record, read(root / "bench_summary.json"), trial))
    events = read(trial / "transcript.json")
    views = [e for e in events if e["type"] == "adaptive_view"]
    assert len(views) >= 2 and views[1]["step"] > views[0]["step"]
    assert any(e["type"] == "missing_rim_recheck" for e in events)
    assert check["success"] and not check["exhausted"] and check["turns"] == 2


def _selection(move):
    choice = {k: v for k, v in move.items() if k not in ("grasp", "inclined", "between", "uncertain")}
    if "support_cue" in choice:
        choice["under_source"] = choice.pop("support_cue")
    if move.get("between"):
        a, b = move["between"]
        return {"source": f"{move['source']} between {a} and {b}", "destination": move["destination"]}
    return choice


@pytest.mark.parametrize("task,state", [
    *(("t701_sort_pads", state) for state in (0, 1, 2)),
    *(("t701_box_on_box", state) for state in (0, 1, 2, 4)),
])
def test_t701_plan(tmp_path, monkeypatch, task, state):
    """The model stand-in controls only letter assignments and the order of operations."""
    stack = task == "t701_box_on_box"

    def script(i, messages, tools):
        assert i == 0
        if stack:
            # State 4 changes the location of A with the same first hand as state 0.
            first, second = ("C", "B") if state in (1, 2) else ("B", "C")
            choice = f"first {first} to A, then {second} on {first}"
            return "manipulate", {"frame": _frame(messages), "plan": choice}
        return sorting_program(messages, state)

    run, events, native = run_offline(monkeypatch, tmp_path / "plan", "t701", task, state, script,
                                      limit=50 if stack else 40, turns=1, model_name="sol-luna")
    assert [e["route"] for e in events if e["type"] == "assistant"] == ["selection"]
    assert run["native_success"] and native["success"], events[-2:]
    assert next(e for e in events if e["type"] == "program")["dependency"] == stack
    assert native["scene_gt"]["supported_steps"] >= native["scene_gt"]["required_steps"]
    evidence = [e for e in events if e["type"] == "adaptive_event"][-1]["effects"]
    assert len(evidence) == 2
    for arm in evidence.values():
        assert arm["lift"]["state"] == arm["release"]["state"] == "confirmed"
        if not stack:
            assert arm["persistence"]["state"] == "confirmed"


@pytest.mark.parametrize("task", ["libero_spatial/0", "libero_object/1", "libero_90/27", "libero_object/7"])
@pytest.mark.parametrize("state", [0, 1, 2])
def test_libero_plan(tmp_path, monkeypatch, task, state, reviewed_patch):
    """Translate the reviewed 19I visual choices into explicit pick and release instructions."""

    root = ROOT / "19i"
    choices = read_case(root / "recorded-choices.json")
    case = next(c for c in choices if c["task"] == task and c["state"] == state)
    old = case["prepare_transfer"]
    move = case["transfer"].copy()

    # Replay reviewed image patches, not stale letter names after a resurvey.
    # Test-only matching uses the same visible windows as the labelled sheet.
    windows = {}
    current = None
    render = llm_agent.adaptive.observation

    def capture(ctx, *args, **kwargs):
        blocks = render(ctx, *args, **kwargs)
        windows.clear()
        windows.update(ctx.visual_regions)
        nonlocal current
        current = ctx
        return blocks

    monkeypatch.setattr(llm_agent.adaptive, "observation", capture)

    def script(i, messages, tools):
        if not i:
            pick = "side" if old["grasp"] == "side" else ("top_rim" if move.get("between") else "top_label")
            return "inspect_scene", {"frame": _frame(messages), "pick": pick,
                                     "place": ("on_incline" if move.get("inclined") else
                                               "inside_container" if "object" in task else "on_surface"),
                                     "between": bool(move.get("between"))}
        assert i == 1
        support = {}
        if task == "libero_object/7":
            # The basket and the low blue package exchange letters after a resurvey.
            # These are reviewed overhead pixels in the exposed milk regression only.
            move["source"] = reviewed_patch(102, 136)
            move["destination"] = reviewed_patch(*[(157, 151), (157, 148), (155, 148)][state])
            move["alternative"] = reviewed_patch(*[(117, 153), (117, 153), (108, 158)][state])
        if task in ("libero_object/1", "libero_90/27"):
            from driver.dialogue import comparisons, rim_fragments
            occluded = set(windows) - set(comparisons(current, rim_fragments(current)))
            tag = "cheese" if task == "libero_object/1" else "wine"
            fixture = root.parent / "31o" / f"gate31o_a_{tag}"
            audit = read_case(fixture/"audit.json")[state]
            record = read_case(fixture/"choices.json")["records"][state]
            selection = json.loads(record["turns"][1]["tool_calls"][0]["arguments"])
            view = next(e for e in reversed(audit["events"]) if e["type"]=="adaptive_view")
            for key in ("source", "destination", "alternative"):
                patch = view["regions"][selection[key]]
                matches = [k for k, v in windows.items()
                           if all(abs(v[a+"0"] + v[a+"1"] - patch[a+"0"] - patch[a+"1"]) <= 4
                                  for a in "xy")]
                if matches and not (key == "alternative" and matches[0] in occluded):
                    move[key], = matches
                elif key != "alternative":
                    raise AssertionError((key, patch, windows))
                else:
                    move[key] = min(
                        (k for k in windows if k not in occluded | {move["source"], move["destination"]}),
                        key=lambda k: sum((windows[k][a] - patch[a])**2 for a in patch),
                    )
        if old["grasp"] == "side":
            support["place"] = "on_incline" if move.get("inclined") else "inside_container"
        return "manipulate", {"frame": _frame(messages), **_selection(move), **support}

    run, events, native = run_offline(monkeypatch, tmp_path / "plan", "libero", task, state,
                                      script, turns=2, model_name="sol-luna")
    assert [e["route"] for e in events if e["type"] == "assistant"] == ["control", "selection"]
    assert run["native_success"] and native["success"], events[-2:]
    assert any(e["type"] == "program" for e in events)
    assert any(e["type"] == "grasp_choice" and e["selected"] == old["grasp"] for e in events)
    effects = [e for e in events if e["type"] == "adaptive_event"][-1]["effects"]["robot0"]
    assert effects["lift"]["state"] == "confirmed"
    if task == "libero_90/27":
        assert any(e["type"] == "inclined_placement" for e in events)
        assert effects["release"]["state"] == "confirmed"
        assert effects["persistence"]["state"] == "uncertain"


def sorting_program(messages, state):
    a, b = "BA" if state == 1 else "AB"
    return "manipulate", {"frame": _frame(messages), "plan": f"together C to {a}, D to {b}"}


@pytest.mark.parametrize("state", [0, 1, 2])
def test_t701_moved_destination_interrupts_before_transport(tmp_path, monkeypatch, state):
    def script(i, messages, tools):
        assert i == 0
        return sorting_program(messages, state)

    run, events, native = run_offline(monkeypatch, tmp_path / "shift", "t701",
                                      "regression/shifted_pads", state, script, turns=1)
    assert not run["native_success"]
    assert native["scene_gt"]["pad_motion"]["finished"]
    assert all(e["phase"] != "transport" for e in events if e["type"] == "act_result")
    stop, = [e for e in events if e["type"] == "safety_stop"]
    assert 320 <= stop["step"] and stop["reason"] == "destination moved"
    changed = {e["arm"] for e in events if e["type"] == "effect_observation"
               and e["effect"] == "destination" and e["state"] == "contradicted"}
    assert changed == [{"robot0"}, {"robot1"}, {"robot0", "robot1"}][state]


@pytest.mark.parametrize("direct", [False, True])
def test_t701_repair_unreachable_assignment(tmp_path, monkeypatch, direct):
    """Repeat the rejected 31L assignment, optionally inspecting again before the revision."""

    path = ROOT / "31l/gate31l_a_drift/choices.json"
    original = read_case(path)["records"][1]["turns"]
    corrected = 4 if direct else 1

    def script(i, messages, tools):
        if i < corrected - 1 or i == 0:
            previous, = original[i]["tool_calls"]
            return previous["name"], previous["arguments"]
        if i < corrected:
            assert "resume_selection" in tools and "act" in tools
            return "resume_selection", {"frame": _frame(messages)}
        if i == corrected:
            assert "previous assignment" in messages[0]["content"]
            return sorting_program(messages, 1)
        assert "place_held" in tools
        return "place_held", {"frame": _frame(messages), "destinations": {"robot0": "B", "robot1": "A"}}

    run, events, native = run_offline(monkeypatch, tmp_path / "revised", "t701",
                                      "regression/shifted_pads", 1, script, turns=corrected + 2)
    assert native["success"] and run["native_success"], events[-2:]
    rejected, = [e for e in events if e["type"] == "assignment_rejected"]
    assert rejected["turn"] == 1 and rejected["plan"] == "together C to A, D to B"
    assert all(e["turn"] > corrected for e in events if e["type"] == "act_result")
    assert sum(not e["cached"] for e in events if e["type"] == "depth_result") <= 24


@pytest.mark.parametrize("state", [0, 1, 2])
def test_t701_resume_loaded_hands(tmp_path, monkeypatch, state):
    def script(i, messages, tools):
        if i == 0:
            return sorting_program(messages, state)
        assert i == 1 and "place_held" in tools and "manipulate" not in tools
        assert "destination moved" in messages[0]["content"]
        # In the two-pad disturbance the refreshed birdview swaps A and B.
        a, b = ("B", "A") if state in (1, 2) else ("A", "B")
        return "place_held", {"frame": _frame(messages), "destinations": {"robot0": a, "robot1": b}}

    run, events, native = run_offline(monkeypatch, tmp_path / "resume", "t701",
                                      "regression/shifted_pads", state, script, turns=2,
                                      model_name="sol-luna")
    assert [e["route"] for e in events if e["type"] == "assistant"] == ["selection", "recovery"]
    assert run["native_success"] and native["scene_gt"]["pad_motion"]["finished"], events[-2:]
    stop, = [e for e in events if e["type"] == "safety_stop"]
    assert stop["reason"] == "destination moved"
    decisions = [e for e in events if e["type"] == "revised_goal"]
    assert len(decisions) == 2 and all(e["turn"] == 2 for e in decisions)
    assert any(abs(e["new"][0]-e["old"][0]) > 0.035 for e in decisions)
    actions = [e for e in events if e["type"] == "act_result"]
    assert all(e["phase"] not in ("close", "lift") for e in actions if e["turn"] == 2)
    assert all(e["turn"] == 2 for e in actions if e["phase"] in ("release", "transport"))
    reads = [e for e in events if e["type"] == "depth_result"]
    assert 0 < sum(not e.get("cached") for e in reads) <= 24
    assert not any(e["outcome"] == "rejected" for e in reads)
    last = [e for e in events if e["type"] == "adaptive_event"][-1]
    for arm in ("robot0", "robot1"):
        assert last["effects"][arm]["persistence"]["state"] == "confirmed"


def test_t701_invalid_last_destination_leaves_full_release_budget(tmp_path, monkeypatch):
    """Reproduce the wrist letter in 31J and offer a corrected decision without a new grasp."""

    root = ROOT / "31j/gate31j_a_drift"
    turns = read_case(root / "choices.json")["records"][2]["turns"]

    def script(i, messages, tools):
        if i < 2:
            call, = turns[i]["tool_calls"]
            return call["name"], call["arguments"]
        assert "distinct overhead destinations" in messages[0]["content"]
        return "place_held", {"frame": _frame(messages),
                              "destinations": {"robot0": "B", "robot1": "A"}}

    run, events, native = run_offline(monkeypatch, tmp_path / "redirect", "t701",
                                      "regression/shifted_pads", 2, script, turns=3)
    assert run["native_success"] and native["success"]
    view = next(e for e in events if e["type"] == "adaptive_view" and e["frame"] == 2)
    assert set(view["regions"]) == {"A", "B"}
    assert not any(e["type"] in {"act_result", "depth_result"} and e["turn"] == 2 for e in events)
    assert len([e for e in events if e["type"] == "revised_goal" and e["turn"] == 3]) == 2
    reads = [e for e in events if e["type"] == "depth_result"]
    assert sum(not e["cached"] for e in reads) == 24
    assert not any(e["outcome"] == "rejected" for e in reads)
    effects = [e for e in events if e["type"] == "adaptive_event"][-1]["effects"]
    assert all(effects[arm]["persistence"]["state"] == "confirmed" for arm in ("robot0", "robot1"))


def test_libero_reconsider_impossible_relation(tmp_path, monkeypatch):
    """Replay the failed Step 27 selection, then let the stand-in reconsider it."""

    root = ROOT
    old = read_case(root / "27/dev27_bowl/choices.json")["records"][0]
    bad = json.loads(old["turns"][3]["tool_calls"][0]["arguments"])
    steps = bad.pop("steps")
    choices = read_case(root / "19i/recorded-choices.json")
    corrected = next(c["transfer"] for c in choices if c["task"] == "libero_spatial/0" and c["state"] == 0)

    def script(i, messages, tools):
        if i == 0:
            return "inspect_scene", {"frame": _frame(messages), "pick": "top_rim",
                                     "place": "on_surface", "between": True}
        if i == 1:
            wrong = {**bad, "source": steps[0]["region"], "destination": steps[1]["region"]}
            return "manipulate", {**_selection(wrong), "frame": _frame(messages)}
        assert i == 2 and "check source relation" in str(messages)
        assert "inspect_scene" not in tools
        return "manipulate", {"frame": _frame(messages), **_selection(corrected)}

    run, events, _ = run_offline(monkeypatch, tmp_path / "corrected", "libero",
                                 "libero_spatial/0", 0, script, turns=3)
    assert run["native_success"]
    assert [e["actions"] for e in events if e["type"] == "adaptive_event"][:2] == [0, 0]
    assert all(e["turn"] == 3 for e in events if e["type"] == "act_result")


def test_libero_spatial_decision_rejects_corruption_and_wrong_surface(tmp_path, monkeypatch):
    """Keep the raw 31G reply for audit. Neither failure authorizes contact."""

    root = ROOT

    def reply(freeze, turn):
        path = root / freeze / f"gate{freeze}_a_bowl/choices.json"
        record = read_case(path)["records"][0]
        return record["turns"][turn]["tool_calls"][0]["arguments"]

    malformed = reply("31g", 1)
    assert len(malformed) > 8000

    def script(i, messages, tools):
        if not i:
            return "inspect_scene", json.loads(reply("31g", 0))
        assert _frame(messages) == 2
        if i == 1:
            return "manipulate", malformed
        assert malformed not in str(messages) and "NOT_FINISH_REASON" not in str(messages)
        if i == 2:
            assert "Invalid JSON" in str(messages)
            choice = json.loads(reply("31g", 2))
        else:
            assert i == 3 and "level landing" in str(messages)
            choice = json.loads(reply("31f", 1))
        return "manipulate", {k: choice[k] for k in ("frame", "source", "destination")}

    run, events, native = run_offline(monkeypatch, tmp_path / "corrected", "libero",
                                      "libero_spatial/0", 0, script, turns=4)
    assert run["native_success"] and native["success"]
    assert [e for e in events if e["type"] == "assistant"][1]["tool_calls"][0]["arguments"] == malformed
    assert all(e["turn"] == 4 for e in events if e["type"] == "act_result")
    assert any(e["type"] == "adaptive_event" and "level landing" in e["stage"] for e in events)


def test_libero_return_from_direct_control_after_survey(tmp_path, monkeypatch):
    """Reproduce the 31H switch and observation, then return to the measured menu."""

    root = ROOT
    original = read_case(root / "31h/gate31h_a_bowl/choices.json")["records"][0]
    corrected = read_case(root / "31f/gate31f_a_bowl/choices.json")["records"][0]

    def script(i, messages, tools):
        if i in (2, 3):
            assert {"resume_selection", "act", "manipulate", "observe"} <= tools
            assert "inspect_scene" not in tools
            assert "inspection is complete" in messages[0]["content"]
        if i < 3:
            prior, = original["turns"][i]["tool_calls"]
            return prior["name"], json.loads(prior["arguments"])
        if i == 3:
            assert _frame(messages) == 3
            return "resume_selection", {"frame": _frame(messages)}
        assert i == 4 and "take_control" in tools and "resume_selection" not in tools
        plan = json.loads(corrected["turns"][1]["tool_calls"][0]["arguments"])
        return "manipulate", {"frame": _frame(messages), **{k: plan[k] for k in ("source", "destination")}}

    run, events, _ = run_offline(monkeypatch, tmp_path / "restored", "libero",
                                 "libero_spatial/0", 0, script, turns=5)
    assert run["native_success"]
    assert {e["turn"] for e in events if e["type"] == "depth_result"} == {1, 5}
    assert {e["turn"] for e in events if e["type"] == "act_result"} == {5}


def test_libero_support_correction_after_lateral_survey(tmp_path, monkeypatch, reviewed_patch):
    """Reproduce the first erroneous support hypothesis and revise it from live geometry."""

    root = ROOT / "30d/dev30d_wine"
    decision = read_case(root / "choices.json")["records"][0]["turns"][0]
    prior = json.loads(decision["tool_calls"][0]["arguments"])
    assert prior["grasp"] == "side" and prior["support"] == "container"

    def script(i, messages, tools):
        if not i:
            return "inspect_scene", {"frame": _frame(messages), "pick": prior["grasp"],
                                     "place": "inside_container", "between": False}
        assert i == 1
        source, support = reviewed_patch(137, 135), reviewed_patch(85, 146)
        assert f"'{source}': 'tall'" in messages[0]["content"]
        assert f"'{support}': 'inclined surface'" in messages[0]["content"]
        return "manipulate", {"frame": _frame(messages), "source": source, "destination": support,
                              "cue": "dark green bottle with tan cork", "under_source": "countertop",
                              "alternative": reviewed_patch(119, 164), "contrast": "flat round plate",
                              "place": "on_incline"}

    run, events, native = run_offline(monkeypatch, tmp_path / "slope", "libero",
                                      "libero_90/27", 0, script, turns=2)
    assert native["success"] and run["native_success"], events[-2:]
    assert any(e["type"] == "inclined_placement" for e in events)


@pytest.mark.parametrize("arm,choice", [("robot0", "only C to A"), ("robot1", "only D to B")])
def test_t701_one_pair_leaves_other_hand_idle(monkeypatch, tmp_path, arm, choice):
    """Partial progress in a two-object task must remain a native failure."""
    from driver.receipts import commands

    def script(i, messages, tools):
        if not i:
            return "select_one", {"frame": _frame(messages), "reference": "none",
                                  "instruction": "unrestricted", "placement_color": "same"}
        assert tools <= {"manipulate", "finish"}
        return "manipulate", {"frame": _frame(messages), "plan": choice}

    out = tmp_path / "partial"
    run, events, native = run_offline(monkeypatch, out, "t701", "t701_sort_pads", 0, script, turns=2)
    assert not native["success"] and not run["native_success"]
    assert native["scene_gt"]["cubes_lifted"] == 1
    idle = "robot1" if arm == "robot0" else "robot0"
    actions, _ = commands(out)
    assert len(actions) > 0 and all(act[idle] == {} for act in actions)
    last = next(e for e in reversed(events) if e["type"] == "adaptive_event")
    assert last["effects"][arm]["release"]["state"] == "confirmed"
    assert last["effects"][arm]["persistence"]["state"] == "confirmed"


@pytest.mark.parametrize("match", [False, True])
@pytest.mark.parametrize("state", [0, 1, 2])
def test_t701_signal_select_with_scripted_selection(monkeypatch, tmp_path, state, match):
    """Isolate physical execution after the live cue-selection failure on exposed layouts."""
    from driver.receipts import commands

    if match:
        task, rule = "regression/matching_signal", "move matching color"
        choice = ["only D to A", "only E to B", "only D to B"][state]
    else:
        task, rule = "t701_signal_select", "protect matching color"
        choice = ["only E to B", "only D to A", "only E to A"][state]
    arm = "robot0" if choice.startswith("only D") else "robot1"

    def script(i, messages, tools):
        assert "A looks square, B looks square, C looks round" in messages[0]["content"]
        if not i:
            return "select_one", {"frame": _frame(messages), "reference": "C",
                                  "instruction": rule, "placement_color": "same"}
        assert tools <= {"manipulate", "finish"}
        return "manipulate", {"frame": _frame(messages), "plan": choice}

    out = tmp_path / "select"
    run, events, native = run_offline(monkeypatch, out, "t701", task, state, script, turns=2)
    assert native["success"] and run["native_success"], events[-2:]
    scene = native["scene_gt"]
    assert scene["cubes_lifted"] == 1 and scene["supported_steps"] >= scene["required_steps"]
    protected = scene["selective"]["protected"]
    assert protected["first_violation_step"] is None and not protected["robot_contact"]
    assert protected["max_displacement_m"] <= 0.005
    idle = "robot1" if arm == "robot0" else "robot0"
    actions, _ = commands(out)
    assert 0 < len(actions) <= 40 and all(act[idle] == {} for act in actions)
    last = next(e for e in reversed(events) if e["type"] == "adaptive_event")
    for effect in ("lift", "release", "persistence"):
        assert last["effects"][arm][effect]["state"] == "confirmed"


@pytest.mark.parametrize("state", [0, 1, 2])
def test_libero_comparison_keeps_room_for_a_decision(tmp_path, monkeypatch, state, reviewed_patch):
    """Exercise the Step 31C stop, including the front and wrist close-ups."""
    import base64
    import io

    from PIL import Image

    root = ROOT
    choices = read_case(root / "19i/recorded-choices.json")
    previous = next(c for c in choices if c["task"] == "libero_object/1" and c["state"] == state)
    move = _selection(previous["transfer"])
    recorded = read_case(root / "31m/gate31m_a_cheese/choices.json")["records"][2]
    first = read_case(root / "31c/gate31c_a_cheese/choices.json")["records"][0]
    first_calls = [turn["tool_calls"][0] for turn in first["turns"]]

    def current_selection():
        # Preserve the reviewed package, basket and distractor across relabelling.
        # The original comparisons also refer to letters in their descriptions.
        current = dict(move)
        for role, xy in (
            ("source", [(117, 153), (117, 154), (117, 154)][state]),
            ("destination", [(156, 148), (156, 149), (155, 150)][state]),
            ("alternative", [(130, 164), (131, 163), (107, 159)][state]),
        ):
            current[role] = reviewed_patch(*xy)
        for text, role in (("contrast", "alternative"), ("under_source", "destination")):
            if current[text].startswith(move[role] + " "):
                current[text] = current[role] + current[text][1:]
        return current

    def script(i, messages, tools):
        if i < 2 and state == 2:
            call, = recorded["turns"][i]["tool_calls"]
            return call["name"], call["arguments"]
        if not i:
            return "inspect_scene", {"frame": _frame(messages), "pick": "top_label",
                                     "place": "inside_container", "between": False}
        if i == 1 and state == 0:
            call = first_calls[i]
            return call["name"], {**json.loads(call["arguments"]), "source": current_selection()["source"]}
        if i == 1:
            return "compare", {"frame": _frame(messages), "source": current_selection()["source"]}
        assert i == 2 and "compare" not in tools
        view = json.dumps(messages)
        assert "All current letters." in view and "Front crops by current letter." not in view
        assert "Wrist detail" in view
        if state:
            assert [m["role"] for m in messages] == ["system", "user"]
            assert "Requested comparison" in view and "current_candidates" in view
            for part in messages[-1]["content"]:
                if part["type"] == "image_url":
                    data = part["image_url"]["url"].split(",", 1)[1]
                    with Image.open(io.BytesIO(base64.b64decode(data, validate=True))) as image:
                        image.verify()
        return "manipulate", {"frame": _frame(messages), **current_selection()}

    run, events, native = run_offline(monkeypatch, tmp_path / "review", "libero",
                                      "libero_object/1", state, script, turns=3)
    assert native["success"] and run["native_success"]
    budget = [e for e in events if e["type"] == "request_budget"]
    assert len(budget) == 3 and budget[-1]["reserve"] + 4096 <= budget[-1]["remaining"]


@pytest.mark.parametrize("state", [0, 1, 2])
def test_libero_high_support(tmp_path, monkeypatch, state, reviewed_patch):
    """Development fixture after exposure. No online credit or simulator coordinates."""
    def script(i, messages, tools):
        if not i:
            return "inspect_scene", {"frame": _frame(messages), "pick": "top_rim", "place": "on_surface",
                                     "between": False}
        if i == 1:
            # The rim can have an extra interior label. Resolve the outline, the
            # support and the blue distractor from the current overhead image.
            source = reviewed_patch(*[(129, 143), (129, 143), (124, 149)][state])
            support = reviewed_patch(90, 166)
            other = reviewed_patch(*[(146, 148), (144, 152), (147, 149)][state])
            return "manipulate", {"frame": _frame(messages), "source": source, "destination": support,
                                  "alternative": other, "cue": "speckled round open bowl",
                                  "contrast": "small blue rectangular package",
                                  "under_source": "bare tabletop"}
        return "finish", {}

    run, events, native = run_offline(monkeypatch, tmp_path / "high", "libero",
                                      "libero_goal/4", state, script, turns=3)
    survey, = [e for e in events if e["type"] in ("jaw_survey", "blocked_view")]
    first, refreshed, *_ = [e for e in events if e["type"] == "adaptive_view"]
    assert first["step"] == survey["step"] < refreshed["step"]
    assert refreshed["frame"] > first["frame"]
    path, = [e for e in events if e["type"] == "path_choice"]
    assert path["height_m"] - path["peak"] >= path["load_depth_m"] + 0.0079
    if survey["type"] == "jaw_survey":
        assert survey["width_m"] > survey["opening_m"]
    else:
        assert survey["blocked"] >= 2
    if state == 0:
        check, = [e for e in events if e["type"] == "carry_check"]
        assert check["evidence"] == "lift_supported"
        grip = [e["state"] for e in events if e.get("effect") == "grip"]
        assert grip[-2:] == ["uncertain", "confirmed"]
    assert native["success"] and run["native_success"]


@pytest.mark.parametrize("state", [0, 1, 2])
@pytest.mark.parametrize("task", ["libero_spatial/4", "libero_spatial/5"])
def test_libero_recessed_support(tmp_path, monkeypatch, task, state):
    """Reuse reviewed 19F and 19G overhead selections on the adaptive sensor path."""
    from driver import adaptive

    regions = {}
    original = adaptive.visual_index

    def index(*args, **kwargs):
        result = original(*args, **kwargs)
        # The scripted chooser sees only the displayed sheet, never the
        # intermediate edge passes used to propose additional windows.
        if kwargs.get("threshold", 23) == 23:
            regions.clear()
            if result:
                regions.update(result[0])
        return result

    def letter(x, y):
        def distance(key):
            r = regions[key]
            return abs(r["x0"] + r["x1"] - 2*x) + abs(r["y0"] + r["y1"] - 2*y)
        return min(regions, key=distance)

    monkeypatch.setattr(adaptive, "visual_index", index)
    tilted = task.endswith("/5")

    def script(i, messages, tools):
        if not i:
            return "inspect_scene", {"frame": _frame(messages), "pick": "top_rim", "place": "on_surface",
                                     "between": False}
        if i == 1:
            source, dest, other = ([(159, 128), (155, 168), (134, 167)] if tilted else
                                   [(106, 174), (159, 165), (81, 165)])
            return "manipulate", {
                "frame": _frame(messages), "source": letter(*source), "destination": letter(*dest),
                "alternative": letter(*other), "cue": "rear bowl" if tilted else "bowl in compartment",
                "contrast": "front bowl" if tilted else "object on top",
                "under_source": "ribbed dish" if tilted else "dark drawer walls surround the bowl",
            }
        return "finish", {}

    run, events, native = run_offline(monkeypatch, tmp_path / "cavity", "libero",
                                      task, state, script, turns=3)
    checks = [e for e in events if e["type"] == "recess_check"]
    assert len(checks) == 1 and checks[0]["contact"]
    assert checks[0]["kind"] == ("tilted_ring" if tilted else "recessed_ring")
    assert run["native_success"] and native["success"]


@pytest.fixture
def reviewed_patch(monkeypatch):
    """Bind reviewed pixels to this observation. Never replay an old letter as a physical choice."""
    regions = {}
    observe = llm_agent.adaptive.observation

    def capture(ctx, *args, **kwargs):
        result = observe(ctx, *args, **kwargs)
        regions.clear()
        regions.update(ctx.visual_regions)
        return result

    monkeypatch.setattr(llm_agent.adaptive, "observation", capture)

    def resolve(x, y, tolerance=2):
        distances = {k: abs(r["x0"] + r["x1"] - 2*x) + abs(r["y0"] + r["y1"] - 2*y)
                     for k, r in regions.items()}
        nearest = min(distances, key=distances.get)
        assert distances[nearest] <= 2*tolerance, (x, y, regions)
        return nearest

    return resolve


@pytest.mark.parametrize("case", ["cheese", "wine", "cabinet"])
def test_libero_role_conflict(tmp_path, monkeypatch, case, reviewed_patch):
    """Replay the wrong physical hypotheses of 31E through the revised dialogue."""

    exposed = {
        "cheese": ("gate31e_a_cheese", "top", "small raised patches"),
        "wine": ("gate31e_a_wine", "side", "slanted surface"),
        "cabinet": ("regression31e_a_cabinet", "top_rim", "inner wall"),
    }
    run, pick, reason = exposed[case]
    p = ROOT / "31e" / run
    record = read_case(p / "choices.json")["records"][0]
    first = _selection(json.loads(record["turns"][1]["tool_calls"][0]["arguments"]))
    first.pop("support", None)

    def script(i, messages, tools):
        if i == 0:
            return "inspect_scene", {"frame": _frame(messages), "pick": pick, "place": "on_surface",
                                     "between": False}
        if i == 1:
            # Repeat the physical mistake after relabelling. The arm has already moved.
            pick_xy, put_xy, rival_xy = {
                "cheese": ((117, 153), (130, 164), (107, 159)),
                "wine": ((137, 135), (85, 146), (119, 164)),
                "cabinet": ((146, 148), (90, 166), (132, 148)),
            }[case]
            first.update(source=reviewed_patch(*pick_xy), destination=reviewed_patch(*put_xy),
                         alternative=reviewed_patch(*rival_xy))
            if case == "wine":
                first["place"] = "on_surface"
            return "manipulate", {**first, "frame": _frame(messages)}
        if case == "cabinet" and i == 2:
            # Keep the false source and correct only the rival before testing the rim guard.
            assert "visible comparison" in str(messages)
            return "manipulate", {**first, "frame": _frame(messages),
                                  "alternative": reviewed_patch(125, 166), "contrast": "red-rimmed plate"}
        assert i == (3 if case == "cabinet" else 2) and reason in str(messages)
        if case == "cheese":
            return "finish", {}
        if case == "wine":
            return "manipulate", {**first, "frame": _frame(messages), "place": "on_incline"}
        return "manipulate", {"frame": _frame(messages), "source": reviewed_patch(129, 143),
                              "destination": reviewed_patch(90, 166),
                              "alternative": reviewed_patch(146, 148), "cue": "speckled gray round bowl",
                              "contrast": "small blue rectangular package",
                              "under_source": "bare tabletop"}

    result, events, native = run_offline(monkeypatch, tmp_path / "roles", "libero",
                                         record["task"], 0, script, turns=4 if case == "cabinet" else 3)
    stop_turn = 3 if case == "cabinet" else 2
    rejected = next(e for e in events if e["type"] == "adaptive_event" and e["turn"] == stop_turn)
    assert rejected["actions"] == 0 and reason in rejected["stage"]
    assert not any(e["type"] == "act_result" and 2 <= e["turn"] <= stop_turn for e in events)
    assert result["native_success"] == native["success"] == (case != "cheese")
    if case == "cheese":
        assert result["model_actions_used"] == 4
        assert not any(e["type"] == "grasp_choice" for e in events)


def test_libero_occluded_comparison(tmp_path, monkeypatch, reviewed_patch):
    """Keep the intended rim and destination while revising only an occluded comparison."""

    root = ROOT / "31f/regression31f_a_cabinet"
    turns = read_case(root / "choices.json")["records"][0]["turns"]
    old = [json.loads(turn["tool_calls"][0]["arguments"]) for turn in turns]

    def script(i, messages, tools):
        if not i:
            return "inspect_scene", old[0]
        if i == 1:
            assert "inside larger measured rims" in messages[0]["content"]
            return "manipulate", {**old[1], "frame": _frame(messages), "source": reviewed_patch(132, 148),
                                  "destination": reviewed_patch(90, 166),
                                  "alternative": reviewed_patch(164, 70)}
        selection = {**old[2], "frame": _frame(messages), "source": reviewed_patch(129, 143),
                     "destination": reviewed_patch(90, 166)}
        if i == 2:
            assert "inside a measured rim" in str(messages)
            return "manipulate", {**selection, "alternative": reviewed_patch(164, 70)}
        assert i == 3 and "visible comparison" in str(messages)
        return "manipulate", {**selection, "alternative": reviewed_patch(146, 148),
                              "contrast": "small blue rectangular package"}

    run, events, native = run_offline(monkeypatch, tmp_path / "contrast", "libero",
                                      "libero_goal/4", 0, script, turns=4)
    assert run["native_success"] and native["success"]
    assert [e["actions"] for e in events if e["type"] == "adaptive_event"][:3] == [4, 0, 0]
    assert not any(e["turn"] in (2, 3) for e in events if e["type"] == "act_result")


@pytest.mark.parametrize("state", [1, 0])
def test_libero_restricted_side_entry(tmp_path, monkeypatch, state):
    """Original 31K replies on the two bottle layouts, including the hand obstruction."""

    root = ROOT / "31k/gate31k_a_hold"
    turns = read_case(root / "choices.json")["records"][state]["turns"]

    def script(i, messages, tools):
        call, = turns[i]["tool_calls"]
        return call["name"], call["arguments"]

    run, events, native = run_offline(monkeypatch, tmp_path / "flank", "libero",
                                      "libero_goal/9", state, script, turns=2)
    entry, = [e for e in events if e["type"] == "side_entry"]
    if state == 1:
        assert entry["staging"][1] > entry["pinch"][1]
    assert not [e for e in events if e["type"] == "approach_stop"]
    assert run["native_success"] and native["success"], events[-2:]
    assert any(e.get("effect") == "lift" and e.get("state") == "confirmed" for e in events)
    assert any(e["type"] == "inclined_placement" for e in events)
    assert any(e["type"] == "act_result" and e["phase"] == "release" for e in events)


@pytest.mark.parametrize("wrong_source", [False, True])
def test_libero_narrow_landing_detail(tmp_path, monkeypatch, wrong_source, reviewed_patch):
    """A narrow co-height detail cannot silently replace a broad level landing."""

    # The updated detector merges the fine edge with its broad support. Add
    # a distractor crop from the actual rim, using real sensor values and
    # the normal survey budget. The natural index is tested in missing_rim.
    index = llm_agent.adaptive.visual_index

    def with_edge(image, **kwargs):
        if kwargs.get("additional"):
            rim = dict(x0=165, y0=118, x1=169, y1=122)
            kwargs["additional"] = [*kwargs["additional"], rim]
        return index(image, **kwargs)

    monkeypatch.setattr(llm_agent.adaptive, "visual_index", with_edge)
    revision = 3 if wrong_source else 2

    def script(i, messages, tools):
        if not i:
            return "inspect_scene", dict(frame=_frame(messages), pick="top_rim",
                                         place="on_surface", between=False)
        if i == 2:
            assert "Narrow edge" in messages[0]["content"]
        plate = reviewed_patch(124, 165)
        bowl = reviewed_patch(128, 143, tolerance=5)
        if i == revision and wrong_source:
            assert "No graspable inner wall" in str(messages)
            assert "two small raised patches" not in str(messages)
        source, alternative = (plate, bowl) if wrong_source and i < revision else (bowl, plate)
        destination = reviewed_patch(167, 120) if i == 1 else reviewed_patch(157, 120, tolerance=6)
        return "manipulate", dict(frame=_frame(messages), source=source, destination=destination,
                                  alternative=alternative, under_source="countertop",
                                  cue="white red-rimmed plate" if source == plate else "metal bowl",
                                  contrast="metal bowl" if source == plate else "red-ringed plate")

    run, events, native = run_offline(monkeypatch, tmp_path / "landing", "libero",
                                      "libero_goal/1", 0, script, turns=revision + 2)
    assert run["native_success"] and native["success"], events[-2:]
    assert not any(e["type"] in {"act_result", "depth_result"} and 2 <= e["turn"] <= revision
                   for e in events)
    assert sum(not e["cached"] for e in events if e["type"] == "depth_result") <= 24
    rejected = [e for e in events if e["type"] == "adaptive_event" and 2 <= e["turn"] <= revision]
    assert len(rejected) == revision - 1 and "Narrow edge" in rejected[0]["stage"]
    if wrong_source:
        assert "No graspable inner wall" in rejected[1]["stage"]
    # The support now appears on the same measured frame. Require the
    # correction on that frame, without a redundant motion or resurvey.
    extension, = [e for e in events if e["type"] == "index_extension"]
    selections = [json.loads(e["tool_calls"][0]["arguments"])
                  for e in events if e["type"] == "assistant" and e["turn"] > 1]
    assert len(selections) == revision and all(s["frame"] == extension["frame"] for s in selections)
    assert selections[-1]["source"] == reviewed_patch(128, 143, tolerance=5)
    assert selections[-1]["destination"] == reviewed_patch(157, 120, tolerance=6)
    assert all(e["turn"] == revision + 1 for e in events if e["type"] == "act_result"
               and e["phase"] in {"close", "lift", "transport"})


@pytest.mark.parametrize("state", [0, 1, 2])
def test_libero_missing_rim(tmp_path, monkeypatch, state, reviewed_patch):
    """Only the scripted model knows the visual layout of the exposed stove fixture."""
    def script(i, messages, tools):
        if not i:
            return "inspect_scene", dict(frame=_frame(messages), pick="top_rim",
                                         place="on_surface", between=False)
        if i > 1 and "arm blocked" not in str(messages):
            return "finish", {}

        def letter(x, y):
            return reviewed_patch(x, y, tolerance=10)
        return "manipulate", dict(frame=_frame(messages), source=letter(128, 145),
                                  destination=letter(158, 126), alternative=letter(124, 165),
                                  cue="round speckled open bowl", contrast="white plate with red rings",
                                  under_source="table")

    result, events, native = run_offline(monkeypatch, tmp_path / "rim", "libero",
                                        "libero_goal/1", state, script, turns=3)
    if state == 0:
        extension, = [e for e in events if e["type"] == "index_extension"]
        first, second = [e for e in events if e["type"] == "adaptive_view"
                         and e["step"] == extension["step"]]
        assert first["step"] == second["step"] == extension["step"]
        assert first["regions"].items() <= second["regions"].items()
        assert set(extension["added"]) == second["regions"].keys() - first["regions"].keys()
        assert second["frame"] == extension["frame"] > first["frame"]
    assert result["native_success"] and native["success"], events[-2:]
    last = max(e["turn"] for e in events if e["type"] == "program")
    assert all(e["turn"] == last for e in events if e["type"] == "act_result"
               and e["phase"] in {"close", "lift", "transport", "release"})
    assert sum(not e["cached"] for e in events if e["type"] == "depth_result") <= 24


@pytest.mark.parametrize("state,wrong,correct", [
    (0, "only D to A", "only E to B"), (2, "only D to B", "only E to A"),
])
def test_t701_signal_select_rejects_conflicting_choice_before_contact(
        monkeypatch, tmp_path, state, wrong, correct):
    """Replay the wrong selections, then let a scripted model revise them on the same image."""
    def script(i, messages, tools):
        assert _frame(messages) == 1
        if not i:
            return "select_one", {"frame": 1, "reference": "C",
                                  "instruction": "protect matching color", "placement_color": "same"}
        assert tools <= {"manipulate", "finish"}
        return "manipulate", {"frame": 1, "plan": wrong if i == 1 else correct}

    out = tmp_path / "revised"
    run, events, native = run_offline(monkeypatch, out, "t701", "t701_signal_select", state, script, turns=3)
    assert native["success"] and run["native_success"], events[-2:]
    first, blocked, _ = [e for e in events if e["type"] == "adaptive_event"]
    assert first["actions"] == blocked["actions"] == 0 and "without changing" in blocked["stage"]
    program, = [e for e in events if e["type"] == "program"]
    assert program["turn"] == 3 and program["steps"][0]["arm"] == "robot1"
    assert native["scene_gt"]["selective"]["protected"]["first_violation_step"] is None


@pytest.mark.parametrize("env,task", [("t701", "t701_sort_pads"), ("libero", "libero_spatial/0")])
def test_model_planned_feedback(monkeypatch, tmp_path, env, task):
    def script(i, messages, tools):
        assert {"reaching", "operating", "read_depth", "finish"} <= tools
        if i:
            assert tools.isdisjoint({"observe", "measure"})
        obs = [json.loads(b["text"].removeprefix("observation: "))
               for m in messages if isinstance(m.get("content"), list)
               for b in m["content"] if b.get("text", "").startswith("observation: ")][-1]
        step = obs["step"]
        if i == 0:
            return "reaching", dict(step=step, expected="rise", arm="robot0",
                                    offset=[0, 0, 0.015], max_actions=6)
        if i <= 3:
            commands = {arm: {} for arm in obs["proprio"]["arms"]}
            commands["robot0"] = {"gripper": 1.0}
            return "operating", dict(step=step if i != 2 else -1, expected="jaw motion", arms=commands)
        return "finish", {}

    run, events, _ = run_offline(monkeypatch, tmp_path / "trial", env, task, 0, script,
                                  policy="model_planned")
    modes = [e for e in events if e["type"] == "mode_result"]
    assert 1 <= modes[0]["actions"] <= 6, modes
    assert [e["actions"] for e in modes[1:]] == [1, 0, 1], modes
    assert "Expired" in modes[2]["result"]["interrupted"]
    assert run["phase_actions"] == {"reaching": modes[0]["actions"], "operating": 2}
    poses = [e["meta"]["proprio"]["arms"]["robot0"] for e in events if e["type"] == "observe_result"]
    assert len(poses) == 4
    assert poses[1]["ee_pos"][2] > poses[0]["ee_pos"][2] + 0.005
    assert poses[-1]["gripper_ratio"] > poses[1]["gripper_ratio"] + 0.1
    assert run["phase_tokens"]["operating"] == 4500


def recorded_turns(receipt):
    path = ROOT / receipt / "choices.json"
    turns = read_case(path)["records"][0]["turns"]
    return [[(c["name"], c["arguments"]) for c in turn["tool_calls"]] for turn in turns]


def transfer_targets(refs, source, destination, feature):
    from driver.model_planned import waypoints

    points = waypoints(refs[source], refs[destination], feature)
    sequence = [("contact", "open"), ("hold", "closed"), ("hold", "closed"),
                ("clear_source", "closed"), ("clear_destination", "closed"), ("near_support", "closed"),
                ("hold", "open"), ("hold", "open"), ("hold", "open")]
    return [(name, grip, points.get(name)) for name, grip in sequence]


def precision_reply(targets, step, pos, *, maintain=False):
    """Shared scripted continuation for both measured wall and surface grasps."""
    while targets:
        name, grip, point = targets[0]
        tolerance = 0.012 if name in ("near_support", "clear_destination") else 0.005
        if point is None:
            targets.pop(0)
        elif math.dist(pos, point) <= tolerance:
            targets.pop(0)
            continue
        if maintain and name in ("clear_destination", "near_support"):
            grip = "maintain"
        return "operating", dict(step=step, point=name, gripper=grip)
    return "finish", {}


def test_libero_model_planned_blocked_approach(monkeypatch, tmp_path):
    """Replay 32K through its blocked reach, then script precision decisions from live feedback."""
    turns = recorded_turns("32k/gate32k_cheese")
    targets = []

    def script(i, messages, tools):
        if i == 1:
            refs = json.loads(messages[-2]["content"])
            targets.extend(transfer_targets(refs, "F", "E", "surface"))
        if i < 3:
            return turns[i]
        obs = [json.loads(b["text"].removeprefix("observation: "))
               for m in messages if isinstance(m.get("content"), list)
               for b in m["content"] if b.get("text", "").startswith("observation: ")][-1]
        return precision_reply(targets, obs["step"], obs["proprio"]["arms"]["robot0"]["ee_pos"])

    run, events, result = run_offline(monkeypatch, tmp_path / "trial", "libero", "libero_object/1",
                                      0, script, turns=40, policy="model_planned")
    reach = next(e for e in events if e["type"] == "mode_result" and e["mode"] == "reaching")
    views = [e for e in events if e["type"] == "alternate_view"]
    assert views[0]["reason"] == "alternate view occluded by robot"
    assert views[1]["camera"] == "robot0_eye_in_hand" and views[1]["peak"] is not None
    assert 0 < reach["actions"] <= 8, [e for e in events if e["type"] in ("alternate_view", "path_choice")]
    assert reach["result"] == "reached", reach
    assert reach["evidence"]["remaining_mm"] <= 4
    assert run["phase_actions"]["reaching"] == reach["actions"]
    assert result["success"], [e for e in events if e["type"] == "mode_result"][-3:]


def test_t701_model_planned_depth_decisions(monkeypatch, tmp_path):
    """32L's six replies, followed by a mixed decision and an independent bounded motion."""
    turns = recorded_turns("32l/gate32l_sort")
    move = ("reaching", dict(step=0, expected="rise", arm="robot0", offset=[0, 0, 0.015], max_actions=6))

    def script(i, messages, tools):
        if i in (2, 6):
            batch = zip(turns[i-1], messages[-5]["tool_calls"], messages[-4:], strict=True)
            for request, call, reply in batch:
                reading = json.loads(reply["content"])
                assert reply["tool_call_id"] == call["id"]
                assert reading["step"] == 0 and reading["outcome"] == "completed"
                assert reading["region"] == json.loads(request[1])["region"]
                assert len(reading["center_3d"]) == 3
        if i == 5:
            assert "1024" in messages[-1]["content"]
        if i < 6:
            return turns[i]
        if i == 6:
            return [move, turns[1][0]]
        if i == 7:
            assert all("No actions taken" in reply["content"] for reply in messages[-2:])
            return move
        return "finish", {}

    run, events, _ = run_offline(monkeypatch, tmp_path / "trial", "t701", "t701_sort_pads",
                                 0, script, turns=9, policy="model_planned")
    surveys = [e["references"] for e in events if e["type"] == "view_survey"]
    assert len(surveys) == 1
    assert sorted(c for c, _, _ in surveys[0]) == [
        "birdview", "birdview", "robot0_eye_in_hand", "robot1_eye_in_hand"
    ]
    assert len([e for e in events if e["type"] == "depth_result" and e["turn"] == 0]) == 4
    assert [(e["turn"], e["new"]) for e in events if e["type"] == "depth_decision"] == [(2, 4), (6, 4)]
    assert [e["turn"] for e in events if e["type"] == "depth_result" and 0 < e["turn"] < 8] == [2]*4 + [6]*4
    assert not any(e.get("reason") == "missing calibration" for e in events)
    assert {e["turn"] for e in events if e["type"] == "act_result"} == {8}
    assert run["phase_actions"]["reaching"] >= 1
    assert next(e["result"] for e in events if e["type"] == "mode_result") == "reached"


@pytest.mark.parametrize("hybrid", [False, True])
def test_t701_model_planned_wrist_recovery(monkeypatch, tmp_path, hybrid):
    """After the original overhead probes, use scripted wrist clicks and synchronized control."""
    turns = recorded_turns("32l/gate32l_sort")
    # Fixture clicks from the initial RGB views, in source and support order.
    clicks = {"robot0": [(201, 294), (427, 274)], "robot1": [(270, 262), (59, 341)]}
    targets = {key: {} for key in ("above", "pinch", "carry", "place")}
    stages = [("above", 0), ("pinch", 0), ("close", 1), ("close", 1), ("close", 1),
              ("above", 1), ("carry", 1), ("place", 1), ("open", 0), ("open", 0),
              ("settle", 0), ("settle", 0), ("settle", 0), ("settle", 0)]
    errors = []
    challenged = []

    def script(i, messages, tools):
        if not hybrid and i < 2:
            return turns[i]
        if not hybrid and i == 2:
            front = [json.loads(m["content"]) for m in messages[-4:]]
            assert any(r["center_on_robot"] or r["closest_on_robot"] for r in front)
            return [("read_depth", dict(camera=f"{arm}_eye_in_hand",
                                        region=dict(x0=u-10, y0=v-10, x1=u+10, y1=v+10)))
                    for arm, pair in clicks.items() for u, v in pair]
        obs = [json.loads(b["text"].removeprefix("observation: "))
               for m in messages if isinstance(m.get("content"), list)
               for b in m["content"] if b.get("text", "").startswith("observation: ")][-1]
        arms = obs["proprio"]["arms"]
        if hybrid and not i:
            assert "observe" not in tools and "map_points" in tools
            import ast

            refs = ast.literal_eval(messages[0]["content"].split("metres] ")[1].split(". Match")[0]
                                    .split(". Use map_points")[0])
            for arm in arms:
                _, rgb, (x,y,z) = next(r for r in refs if r[0] == arm+"_eye_in_hand")
                _, _, (u,v,w) = min((r for r in refs if r[0] == "birdview"),
                                    key=lambda r: math.dist(rgb,r[1]))
                floor = arms[arm]["ee_pos"][2] - arms[arm]["ee_z_above_floor_m"]
                pinch = 0.55*(z-floor)
                targets["above"][arm] = [x,y,z+0.07]
                targets["pinch"][arm] = [x,y,floor+pinch]
                targets["carry"][arm] = [u,v,z+0.07]
                targets["place"][arm] = [u,v,w+pinch+0.009]
            return "map_points", dict(step=obs["step"], points=[dict(name=k,**v) for k,v in targets.items()])
        if not hybrid and i == 3:
            readings = [json.loads(m["content"]) for m in messages[-4:]]
            for arm in clicks:
                box, support = [r for r in readings if r["camera"] == f"{arm}_eye_in_hand"]
                assert not any(r["center_on_robot"] or r["closest_on_robot"] for r in (box, support))
                x, y, z = box["center_3d"]
                u, v, w = support["center_3d"]
                assert z > w + 0.015
                floor = arms[arm]["ee_pos"][2] - arms[arm]["ee_z_above_floor_m"]
                pinch = 0.55*(z-floor)
                targets["above"][arm] = [x, y, z + 0.07]
                targets["pinch"][arm] = [x, y, floor + pinch]
                targets["carry"][arm] = [u, v, z + 0.07]
                targets["place"][arm] = [u, v, w + pinch + 0.009]
        while stages:
            name, jaw = stages[0]
            cmds = {a: {"gripper": jaw} for a in arms}
            if name in targets:
                error = {a: math.dist(arms[a]["ee_pos"], p) for a, p in targets[name].items()}
                if name == "above" and jaw == 0:
                    errors.append(error)
                if max(error.values()) < 0.008:
                    stages.pop(0)
                    continue
                for a in arms:
                    cmds[a]["toward_xyz"] = targets[name][a]
            else:
                stages.pop(0)
            if hybrid:
                if name == "carry" and not challenged:
                    assert "closed_rise_mm" in messages[0]["content"]
                    challenged.append(obs["step"])
                    return "nudge", dict(step=obs["step"], goal="carry", **dict.fromkeys(arms,0))
                return "nudge", dict(step=obs["step"], goal=name if name in targets else "hold",
                                     **dict.fromkeys(arms,jaw))
            return "operating", dict(step=obs["step"], expected=name, arms=cmds)
        return "finish", {}

    run, events, result = run_offline(monkeypatch, tmp_path / "trial", "t701", "t701_sort_pads",
                                      0, script, turns=43, policy="model_planned",
                                      model_name="sol-luna" if hybrid else "gpt-6-luna")
    if hybrid:
        assert challenged and any(e["type"]=="mode_result" and not e["actions"]
                                  and "keep closed" in str(e["result"]) for e in events)
        assert [e["model"] for e in events if e["type"]=="assistant"][:2] == ["gpt-6.1-sol","gpt-6-luna"]
    assert all(errors[-1][arm] < min(0.008, errors[0][arm]) for arm in clicks), errors
    assert result["success"], (run["driver_stop_reason"], [e["expected"] for e in events
                                                          if e["type"] == "mode_result"])


@pytest.mark.parametrize("state,source,goal", [(0,"E","H"),(1,"E","H"),(2,"D","G")])
def test_planned_transfer(monkeypatch, tmp_path, state, source, goal):
    """Fixed model choices from the development views. Never supply world coordinates."""
    targets = []
    poses = []

    def script(i, messages, tools):
        obs = [json.loads(b["text"].removeprefix("observation: "))
               for m in messages if isinstance(m.get("content"), list)
               for b in m["content"] if b.get("text", "").startswith("observation: ")][-1]
        step = obs["step"]
        hand = obs["proprio"]["arms"]["robot0"]
        pos = hand["ee_pos"]
        poses.append((step,pos,hand["gripper_ratio"]))
        if not i:
            assert f"'{goal}': 'low profile" in messages[0]["content"]
            assert f"{source} hollow" in messages[0]["content"]
            return "measure", dict(step=step, destination=goal)
        if i == 1:
            import ast

            catalog = ast.literal_eval(messages[0]["content"].split("Candidates: ")[1].split(". Confirm")[0])
            assert not any(c.startswith(source+" (") and c.endswith("surface") for c in catalog)
            choice = next(c for c in catalog if c.startswith(source+" (") and c.endswith("wall_plus_y"))
            assert choice and "hollow" in choice and goal+" (" in choice, catalog
            return "measure", dict(step=step, source=choice)
        i -= 1
        assert "measure" not in tools
        if i == 1:
            refs = json.loads(messages[-2]["content"])
            assert "wall_plus_y" in refs[source], refs
            targets.extend(transfer_targets(refs, source, goal, "wall_plus_y"))
            return "operating", dict(step=step, point="hold", gripper="open")
        if i == 2:
            return "reaching", dict(step=step, point="above_contact")
        if i == 3:
            assert abs(pos[1]-targets[0][2][1]) < 0.01, poses
        return precision_reply(targets, step, pos, maintain=state == 1)

    run, events, result = run_offline(monkeypatch, tmp_path / "trial", "libero", "libero_spatial/0",
                                     state, script, turns=32, policy="model_planned",
                                     model_name="sol-luna" if state == 2 else "gpt-6-luna")
    if state == 2:
        models = [e["model"] for e in events if e["type"] == "assistant"]
        assert models[:2] == ["gpt-6.1-sol"] * 2 and set(models[2:]) == {"gpt-6-luna"}
    modes = [e for e in events if e["type"] == "mode_result"]
    assert result["success"], (run["driver_stop_reason"], poses, modes[-3:])
    assert all(m["actions"] >= 1 for m in modes)
    assert any(m["evidence"]["progress_mm"] >= 20 for m in modes)
    assert not any(m["evidence"]["possible_contact"] for m in modes if m["expected"] == "contact")

@pytest.mark.parametrize("policy", ["raw", "principles"])
@pytest.mark.parametrize("env,task", [("libero", "libero_goal/8"), ("t701", "t701_sort_pads")])
def test_atomic_decision_boundary(monkeypatch, tmp_path, policy, env, task):
    def script(i, messages, tools):
        assert {"act", "position", "operate", "finish"} <= tools
        assert not tools.intersection({"relocate", "clear_view", "manipulate", "press_at", "push_at"})
        assert ("Choose your own strategy" in messages[0]["content"]) == (policy == "principles")
        if not i and env == "libero":
            return "act", {"arms": {"robot0": {"delta_pos": [0, 0, .005], "gripper": 0}}}
        return "finish", {"reason": "End of probe."}

    run, _, _ = run_offline(monkeypatch, tmp_path / policy, env, task, 0, script, turns=2,
                            policy=policy, model_name="gpt-6.1-sol", limit_aware=env == "t701")
    assert run["model_actions_used"] == int(env == "libero")


@pytest.mark.parametrize("policy", ["raw", "principles"])
def test_atomic_rejects_unadvertised_sequence(monkeypatch, tmp_path, policy):
    def script(i, messages, tools):
        assert "clear_view" not in tools
        if not i:
            return "clear_view", {"frame": 1, "direction": "-X"}
        assert "Unavailable tool. No action taken." in str(messages)
        return "finish", {"reason": "End of negative control."}

    run, events, _ = run_offline(monkeypatch, tmp_path / policy, "libero", "libero_goal/8", 0,
                                script, turns=2, policy=policy, model_name="gpt-6.1-sol",
                                unavailable_probe="clear_view")
    assert run["model_actions_used"] == 0
    assert sum(e["type"] == "assistant" for e in events) == 2


@pytest.mark.parametrize("env,task,pixel,depth_images", [
    ("libero", "libero_goal/8", 96, False),
    ("libero", "libero_goal/8", 96, True),
    ("t701", "t701_sort_pads", 220, False),
])
def test_rgb_only_numeric_depth(monkeypatch, tmp_path, env, task, pixel, depth_images):
    def script(i, messages, tools):
        assert "read_depth" in tools
        assert "max_delta_pos_m" in messages[0]["content"]
        views = [part for msg in messages if isinstance(msg.get("content"), list)
                 for part in msg["content"] if part["type"] == "image_url"]
        assert len(views) == (2 if env == "libero" else 3)
        assert "birdview_depth" not in str(messages)
        if not i:
            return "read_depth", {"camera": "birdview", "reference": "point-a",
                                  "region": dict(x0=pixel, x1=pixel, y0=pixel, y1=pixel)}
        reading = json.loads(next(m["content"] for m in messages if m["role"] == "tool"))
        assert len(reading["world_xyz_m"]) == 3
        facts = json.loads(messages[-1]["content"].removeprefix("Controller data "))
        assert facts["measured_points"]["point-a"]["world_xyz_m"] == reading["world_xyz_m"]
        assert facts["seconds_left"] > 0 and facts["tokens_left"] == 73500
        assert len(reading["hands"]) == (1 if env == "libero" else 2)
        for hand in reading["hands"].values():
            assert hand["point_above_floor_m"] == pytest.approx(
                hand["above_floor_m"] + hand["delta_to_center_m"][2], abs=.0002)
        assert not {"camera_pose", "points", "geom_hint", "z_summary"} & reading.keys()
        return "finish", {"reason": "Measurement only."}

    run, events, _ = run_offline(monkeypatch, tmp_path / env, env, task, 0, script, turns=2,
                                policy="principles", model_name="gpt-6.1-sol", depth_images=depth_images)
    assert run["model_actions_used"] == 0
    assert sum(e["type"] == "assistant" for e in events) == 2


@pytest.mark.parametrize("policy", ["raw", "principles"])
def test_atomic_point_after_motion(monkeypatch, tmp_path, policy):
    def script(i, messages, tools):
        facts = json.loads(messages[-1]["content"].removeprefix("Controller data "))
        if not i:
            return "read_depth", {"camera": "birdview", "reference": "patch",
                                  "region": dict(x0=96, x1=96, y0=96, y1=96)}
        point = facts["measured_points"]["patch"]
        assert point["frame"] == 1
        if i == 1:
            assert not point["stale"]
            return "act", {"arms": {"robot0": {"delta_pos": [0, 0, .005], "gripper": 0}}}
        assert point["stale"]
        if i == 2:
            return "act", {"arms": {"robot0": {"delta_pos": [.1, 0, 0], "gripper": 0}}}
        assert "translation bound" in str(messages)
        return "finish", {"reason": "Boundary verified."}

    run, events, _ = run_offline(monkeypatch, tmp_path / policy, "libero", "libero_goal/8", 0,
                                script, turns=4, policy=policy, model_name="gpt-6.1-sol",
                                depth_images=False)
    assert run["model_actions_used"] == 1
    assert sum(e["type"] == "assistant" for e in events) == 4


@pytest.mark.parametrize("env,task", [("libero", "libero_goal/8"), ("t701", "t701_sort_pads")])
@pytest.mark.parametrize("model", ["luna-sol", "gpt-6.1-sol"])
def test_gear_roles(monkeypatch, tmp_path, env, task, model):
    plans = int(model == "luna-sol")
    def script(i, messages, tools):
        assert "image_url" in str(messages) and "birdview_depth" not in str(messages)
        if i == plans and env == "libero":
            return "act", {"arms": {"robot0": {"delta_pos": [0, 0, .005], "gripper": 0}}}
        return "finish", {"reason": "End of probe."}

    run, events, _ = run_offline(monkeypatch, tmp_path / env, env, task, 0, script, turns=3,
                                policy="gear", model_name=model, limit_aware=env == "t701",
                                depth_images=False)
    replies = [e for e in events if e["type"] == "assistant"]
    if plans:
        assert replies[0]["reasoning_effort"] == "xhigh" and replies[0]["route"] == "plan"
    assert len(replies) > plans
    assert all(e["reasoning_effort"] == "low" and e["route"] == "vision_control"
               for e in replies[plans:])
    assert run["total_tokens"] == 1500 * len(replies)
    assert run["model_actions_used"] == int(env == "libero")


@pytest.mark.parametrize("env,task", [("libero", "libero_goal/8"), ("t701", "t701_sort_pads")])
def test_gear_batch(monkeypatch, tmp_path, env, task):
    def script(i, messages, tools):
        if i == 0:
            return [("read_depth", {"camera": "birdview", "reference": str(x),
                                    "region": dict(x0=x, y0=100, x1=x+2, y1=102)}) for x in (100, 120)]
        assert "sensing_turns_since_act" in str(messages)
        assert len([m for m in messages if m["role"] == "tool"]) == 2
        return "finish", {"reason": "Probe complete."}

    run, events, _ = run_offline(monkeypatch, tmp_path / env, env, task, 0, script, turns=2,
                                policy="gear", model_name="gpt-6.1-sol", limit_aware=env == "t701",
                                depth_images=False)
    assert sum(e["type"] == "depth_result" for e in events) == 2
    assert run["model_actions_used"] == 0
