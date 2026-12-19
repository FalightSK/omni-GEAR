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
            "pad_motion", "first_step", "offsets_xy_m", "shifted_pads",
            "cue_side", "required_side", "first_violation_step", "wrong_order",
            "signal_select", "matching_signal",
        ))
        available = {t["function"]["name"] for t in tools}
        assert available.isdisjoint({"coordinated_transfer", "transfer", "prepare_transfer"})
        name, args = script(len(seen), messages, available)
        assert name in available
        seen.append(name)
        reply = {"id": str(len(seen)), "type": "function",
                 "function": {"name": name, "arguments": args if isinstance(args, str) else json.dumps(args)}}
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


def _frame(messages):
    labels = [b["text"] for m in messages if isinstance(m.get("content"), list)
              for b in m["content"] if b.get("text", "").startswith("Current frame ")]
    return int(labels[-1].split()[2].rstrip("."))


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
                                      limit=50 if stack else 40, turns=1)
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
def test_libero_plan(tmp_path, monkeypatch, task, state):
    """Translate the reviewed 19I visual choices into explicit pick and release instructions."""
    from pathlib import Path

    root = Path(__file__).resolve().parents[2] / "docs/evidence/19i"
    choices = json.loads((root / "recorded-choices.json").read_bytes())
    case = next(c for c in choices if c["task"] == task and c["state"] == state)
    old = case["prepare_transfer"]
    move = case["transfer"].copy()

    def script(i, messages, tools):
        if not i:
            pick = "side" if old["grasp"] == "side" else ("top_rim" if move.get("between") else "top_label")
            return "inspect_scene", {"frame": _frame(messages), "pick": pick,
                                     "place": ("on_incline" if move.get("inclined") else
                                               "inside_container" if "object" in task else "on_surface"),
                                     "between": bool(move.get("between"))}
        assert i == 1
        support = {}
        if old["grasp"] == "side":
            support["place"] = "on_incline" if move.get("inclined") else "inside_container"
        return "manipulate", {"frame": _frame(messages), **_selection(move), **support}

    run, events, native = run_offline(monkeypatch, tmp_path / "plan", "libero", task, state, script, turns=2)
    assert run["native_success"] and native["success"], events[-2:]
    assert any(e["type"] == "program" for e in events)
    assert any(e["type"] == "grasp_choice" and e["selected"] == old["grasp"] for e in events)
    effects = [e for e in events if e["type"] == "adaptive_event"][-1]["effects"]["robot0"]
    assert effects["lift"]["state"] == "confirmed"
    if task == "libero_90/27":
        assert effects["release"]["state"] == effects["persistence"]["state"] == "uncertain"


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
    from pathlib import Path

    path = Path(__file__).resolve().parents[2] / "docs/evidence/31l/gate31l_a_drift/choices.json"
    original = json.loads(path.read_bytes())["records"][1]["turns"]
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
                                      "regression/shifted_pads", state, script, turns=2)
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
    from pathlib import Path

    root = Path(__file__).resolve().parents[2] / "docs/evidence/31j/gate31j_a_drift"
    turns = json.loads((root / "choices.json").read_bytes())["records"][2]["turns"]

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
    from pathlib import Path

    root = Path(__file__).resolve().parents[2] / "docs/evidence"
    old = json.loads((root / "27/dev27_bowl/choices.json").read_bytes())["records"][0]
    bad = json.loads(old["turns"][3]["tool_calls"][0]["arguments"])
    steps = bad.pop("steps")
    choices = json.loads((root / "19i/recorded-choices.json").read_bytes())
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
    from pathlib import Path

    root = Path(__file__).resolve().parents[2] / "docs/evidence"

    def reply(freeze, turn):
        path = root / freeze / f"gate{freeze}_a_bowl/choices.json"
        record = json.loads(path.read_bytes())["records"][0]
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
    from pathlib import Path

    root = Path(__file__).resolve().parents[2] / "docs/evidence"
    original = json.loads((root / "31h/gate31h_a_bowl/choices.json").read_bytes())["records"][0]
    corrected = json.loads((root / "31f/gate31f_a_bowl/choices.json").read_bytes())["records"][0]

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


def test_libero_support_correction_after_lateral_survey(tmp_path, monkeypatch):
    """Reproduce the first erroneous support hypothesis and revise it from live geometry."""
    from pathlib import Path

    root = Path(__file__).resolve().parents[2] / "docs/evidence/30d/dev30d_wine"
    decision = json.loads((root / "choices.json").read_bytes())["records"][0]["turns"][0]
    prior = json.loads(decision["tool_calls"][0]["arguments"])
    assert prior["grasp"] == "side" and prior["support"] == "container"

    def script(i, messages, tools):
        if not i:
            return "inspect_scene", {"frame": _frame(messages), "pick": prior["grasp"],
                                     "place": "inside_container", "between": False}
        assert i == 1
        assert "'G': 'tall'" in messages[0]["content"] and "'H': 'inclined surface'" in messages[0]["content"]
        return "manipulate", {"frame": _frame(messages), "source": "G", "destination": "H",
                              "place": "on_incline"}

    run, events, native = run_offline(monkeypatch, tmp_path / "slope", "libero",
                                      "libero_90/27", 0, script, turns=2)
    assert native["success"] and run["native_success"], events[-2:]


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
def test_libero_comparison_keeps_room_for_a_decision(tmp_path, monkeypatch, state):
    """Exercise the Step 31C stop, including the front and wrist close-ups."""
    import base64
    import io
    from pathlib import Path

    from PIL import Image

    root = Path(__file__).resolve().parents[2] / "docs/evidence"
    choices = json.loads((root / "19i/recorded-choices.json").read_bytes())
    previous = next(c for c in choices if c["task"] == "libero_object/1" and c["state"] == state)
    move = _selection(previous["transfer"])
    recorded = json.loads((root / "31m/gate31m_a_cheese/choices.json").read_bytes())["records"][2]
    first = json.loads((root / "31c/gate31c_a_cheese/choices.json").read_bytes())["records"][0]
    first_calls = [turn["tool_calls"][0] for turn in first["turns"]]

    def script(i, messages, tools):
        if i < 2 and state == 2:
            call, = recorded["turns"][i]["tool_calls"]
            return call["name"], call["arguments"]
        if not i:
            return "inspect_scene", {"frame": _frame(messages), "pick": "top_label",
                                     "place": "inside_container", "between": False}
        if i == 1 and state == 0:
            call = first_calls[i]
            return call["name"], json.loads(call["arguments"])
        if i == 1:
            return "compare", {"frame": _frame(messages), "source": move["source"]}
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
        return "manipulate", {"frame": _frame(messages), **move}

    run, events, native = run_offline(monkeypatch, tmp_path / "review", "libero",
                                      "libero_object/1", state, script, turns=3)
    assert native["success"] and run["native_success"]
    budget = [e for e in events if e["type"] == "request_budget"]
    assert len(budget) == 3 and budget[-1]["reserve"] + 4096 <= budget[-1]["remaining"]


@pytest.mark.parametrize("state", [0, 1, 2])
def test_libero_high_support(tmp_path, monkeypatch, state):
    """Development fixture after exposure. No online credit or simulator coordinates."""
    def script(i, messages, tools):
        if not i:
            return "inspect_scene", {"frame": _frame(messages), "pick": "top_rim", "place": "on_surface",
                                     "between": False}
        if i == 1:
            # In state 1 the unobstructed survey now retreats behind the work area.
            source, support, other = ("HKJ", "ILK", "GIH")[state]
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
    if state == 0:
        assert survey["width_m"] > survey["opening_m"]
        check, = [e for e in events if e["type"] == "carry_check"]
        assert check["evidence"] == "lift_supported"
        grip = [e["state"] for e in events if e.get("effect") == "grip"]
        assert grip[-2:] == ["uncertain", "confirmed"]
    else:
        assert survey["blocked"] >= 2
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


@pytest.mark.parametrize("case", ["cheese", "wine", "cabinet"])
def test_libero_role_conflict(tmp_path, monkeypatch, case):
    """Replay the wrong physical hypotheses of 31E through the revised dialogue."""
    from pathlib import Path

    exposed = {
        "cheese": ("gate31e_a_cheese", "top", "small raised patches"),
        "wine": ("gate31e_a_wine", "side", "slanted surface"),
        "cabinet": ("regression31e_a_cabinet", "top_rim", "inner wall"),
    }
    run, pick, reason = exposed[case]
    p = Path(__file__).resolve().parents[2] / "docs/evidence/31e" / run
    record = json.loads((p / "choices.json").read_bytes())["records"][0]
    first = _selection(json.loads(record["turns"][1]["tool_calls"][0]["arguments"]))
    first.pop("support", None)

    def script(i, messages, tools):
        if i == 0:
            return "inspect_scene", {"frame": _frame(messages), "pick": pick, "place": "on_surface",
                                     "between": False}
        if i == 1:
            if case == "wine":
                first["place"] = "on_surface"
            return "manipulate", {**first, "frame": _frame(messages)}
        if case == "cabinet" and i == 2:
            # I is a fragment inside H. Keep the original false source E
            # and correct only the rival before testing the rim guard.
            assert "visible comparison" in str(messages)
            return "manipulate", {**first, "frame": _frame(messages), "alternative": "J",
                                  "contrast": "small blue rectangular package"}
        assert i == (3 if case == "cabinet" else 2) and reason in str(messages)
        if case == "cheese":
            return "finish", {}
        if case == "wine":
            return "manipulate", {**first, "frame": _frame(messages), "place": "on_incline"}
        return "manipulate", {"frame": _frame(messages), "source": "H", "destination": "K",
                              "alternative": "J", "cue": "speckled gray round bowl",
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


def test_libero_occluded_comparison(tmp_path, monkeypatch):
    """Keep the intended rim and destination while revising only an occluded comparison."""
    from pathlib import Path

    root = Path(__file__).resolve().parents[2] / "docs/evidence/31f/regression31f_a_cabinet"
    turns = json.loads((root / "choices.json").read_bytes())["records"][0]["turns"]
    old = [json.loads(turn["tool_calls"][0]["arguments"]) for turn in turns]

    def script(i, messages, tools):
        if not i:
            return "inspect_scene", old[0]
        if i == 1:
            assert "inside larger measured rims" in messages[0]["content"]
            return "manipulate", old[1]
        if i == 2:
            assert "inside a measured rim" in str(messages)
            return "manipulate", old[2]
        assert i == 3 and "visible comparison" in str(messages)
        return "manipulate", {**old[2], "alternative": "J", "contrast": "small blue rectangular package"}

    run, events, native = run_offline(monkeypatch, tmp_path / "contrast", "libero",
                                      "libero_goal/4", 0, script, turns=4)
    assert run["native_success"] and native["success"]
    assert [e["actions"] for e in events if e["type"] == "adaptive_event"][:3] == [4, 0, 0]
    assert not any(e["turn"] in (2, 3) for e in events if e["type"] == "act_result")


@pytest.mark.parametrize("state", [1, 0])
def test_libero_restricted_side_entry(tmp_path, monkeypatch, state):
    """Original 31K replies on the two bottle layouts, including the hand obstruction."""
    from pathlib import Path

    root = Path(__file__).resolve().parents[2] / "docs/evidence/31k/gate31k_a_hold"
    turns = json.loads((root / "choices.json").read_bytes())["records"][state]["turns"]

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


@pytest.mark.parametrize("wrong_source", [False, True])
def test_libero_narrow_landing_detail(tmp_path, monkeypatch, wrong_source):
    """A narrow co-height detail cannot silently replace a broad level landing."""
    from pathlib import Path

    root = Path(__file__).resolve().parents[2] / "docs/evidence/31j/regression31j_a_stove"
    first = json.loads((root / "choices.json").read_bytes())["records"][0]["turns"]
    wrong = root.parents[1] / "31m/regression31m_a_stove/choices.json"
    prior = json.loads(wrong.read_bytes())["records"][0]["turns"] if wrong_source else first
    revision = 3 if wrong_source else 2

    def script(i, messages, tools):
        if i == 2:
            assert "Narrow edge" in messages[0]["content"]
        if i < revision:
            call, = prior[i]["tool_calls"]
            return call["name"], call["arguments"]
        if i == revision and wrong_source:
            assert "No graspable inner wall at F" in str(messages)
            assert "two small raised patches" not in str(messages)
        previous = first[1 if i == revision else 2]["tool_calls"][0]
        return "manipulate", {**json.loads(previous["arguments"]), "frame": _frame(messages),
                              "destination": "D"}

    run, events, native = run_offline(monkeypatch, tmp_path / "landing", "libero",
                                      "libero_goal/1", 0, script, turns=revision + 2)
    assert run["native_success"] and native["success"], events[-2:]
    assert not any(e["type"] in {"act_result", "depth_result"} and 2 <= e["turn"] <= revision
                   for e in events)
    assert sum(not e["cached"] for e in events if e["type"] == "depth_result") <= 24
    match, = [e for e in events if e["type"] == "location_recheck"]
    assert match["matches"] == {"source": "F", "destination": "D"}
    assert match["turn"] == revision + 1
    assert all(e["turn"] > match["turn"] for e in events if e["type"] == "act_result"
               and e["phase"] in {"close", "lift", "transport"})


@pytest.mark.parametrize("state", [0, 1, 2])
def test_libero_missing_rim(tmp_path, monkeypatch, state):
    """Only the scripted model knows the visual layout of the exposed stove fixture."""
    from driver import adaptive

    regions = {}
    original = adaptive.visual_index

    def index(*args, **kwargs):
        result = original(*args, **kwargs)
        if result and kwargs.get("threshold", 23) == 23:
            regions.clear()
            regions.update(result[0])
        return result

    monkeypatch.setattr(adaptive, "visual_index", index)

    def script(i, messages, tools):
        if not i:
            return "inspect_scene", dict(frame=_frame(messages), pick="top_rim",
                                         place="on_surface", between=False)
        if i > 1 and "arm blocked" not in str(messages):
            return "finish", {}

        def letter(x, y):
            return min(regions, key=lambda k: abs(regions[k]["x0"]+regions[k]["x1"]-2*x)
                       + abs(regions[k]["y0"]+regions[k]["y1"]-2*y))
        return "manipulate", dict(frame=_frame(messages), source=letter(128, 145),
                                  destination=letter(158, 126), alternative=letter(124, 165),
                                  cue="round speckled open bowl", contrast="white plate with red rings",
                                  under_source="table")

    result, events, native = run_offline(monkeypatch, tmp_path / "rim", "libero",
                                        "libero_goal/1", state, script, turns=3)
    if state == 0:
        extension, = [e for e in events if e["type"] == "index_extension"]
        first, second, *_ = [e for e in events if e["type"] == "adaptive_view"]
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
