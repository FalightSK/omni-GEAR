"""Exercise the driver loop without a model endpoint or simulator."""

import asyncio
import base64
import io
import json
from contextlib import asynccontextmanager
from types import SimpleNamespace

import pytest
from PIL import Image

from driver import llm_agent as driver

pytestmark = pytest.mark.unit


@pytest.fixture
def episode(monkeypatch):
    calls = []
    terminal = {}
    wall = {"limit": 600, "elapsed": 0}
    arms = {"robot0": {}, "robot1": {}}
    capabilities = ["act", "finish"]

    class Session:
        async def initialize(self):
            pass

        async def list_tools(self):
            return SimpleNamespace(tools=[SimpleNamespace(name=n, description=n) for n in capabilities])

        async def call_tool(self, name, args):
            calls.append((name, args))
            return {
                "status": {
                    "budgets": {"model_actions": {"limit": 3, "used": 0}, "wall_seconds": wall},
                    "handshake": {"control_profile": {"arms": arms}},
                },
                "get_briefing": {},
                "observe": {"step": 0, "frame": "world", "proprio": {"arms": arms}},
                "act": {
                    **terminal,
                    "outcome": "completed",
                    "arms": arms,
                    "observation": {"cameras_b64": {"x": "big"}},
                },
                "finish": {},
                "read_depth": {"outcome": "completed"},
            }[name]

    @asynccontextmanager
    async def transport(*args):
        yield (None, None)

    @asynccontextmanager
    async def session(*args):
        yield Session()

    monkeypatch.setattr(driver, "stdio_client", transport)
    monkeypatch.setattr(driver, "ClientSession", session)
    monkeypatch.setattr(driver, "json_text", lambda data: data)
    monkeypatch.setenv("PAI_LLM_MAX_TOKENS", "4096")

    def run(chat, limit=500000, single=False, policy="assisted", seconds=600, ended=False, extra=()):
        capabilities.extend(extra)
        terminal["episode_ended"] = ended
        wall["limit"] = seconds
        if single:
            arms.pop("robot1")
        if policy == "adaptive":
            for i, arm in enumerate(arms.values()):
                arm.update(ee_pos=[0, 0.25*i, 0.1], ee_z_above_floor_m=0.1,
                           max_delta_pos_m=[0.05]*3, gripper_ratio=0.0)
        monkeypatch.setattr(driver, "_chat", chat)
        monkeypatch.setenv("PAI_LLM_EPISODE_TOKENS", str(limit))
        return asyncio.run(driver.run_llm_episode(["fake"], "", "", "", "move", max_turns=3, policy=policy))

    return run, calls


def test_dual_arm_driver_dispatch(episode):
    run, calls = episode
    arms = {"robot0": {}, "robot1": {"delta_pos": [0, 0, 0.01]}}
    steps = iter([("servo_to", {"x": 0, "y": 0, "z": 0}), ("act", {"arms": arms}), ("finish", {})])

    async def chat(client, url, model, key, messages, tools, **kwargs):
        assert [t["function"]["name"] for t in tools] == ["act", "finish"]
        assert "servo_to" not in messages[0]["content"]
        name, args = next(steps)
        if name == "act":
            assert "unknown tool" in messages[-1]["content"]
        if name == "finish":
            feedback = json.loads(messages[-1]["content"])
            assert "robot1" in feedback["arms"] and "observation" not in feedback
        call = {"id": name, "function": {"name": name, "arguments": json.dumps(args)}}
        return {"usage": {"total_tokens": 10}, "choices": [{"message": {"tool_calls": [call]}}]}

    assert run(chat)["total_tokens"] == 30
    assert [args for name, args in calls if name == "act"] == [{"arms": arms}]


@pytest.mark.parametrize("single", [True, False])
def test_adaptive_dispatch_keeps_act_and_rejects_batched_motion(episode, single):
    run, calls = episode
    arms = {"robot0": {"delta_pos": [0, 0, 0.01]}}
    if not single:
        arms["robot1"] = {}
    batches = iter([["act", "act"], ["act"], ["finish"]])

    async def chat(client, url, model, key, messages, tools, **kwargs):
        assert {t["function"]["name"] for t in tools} == {"act", "position", "cancel", "finish"}
        names = next(batches)
        batch = [{"id": str(i), "function": {"name": name, "arguments": json.dumps({"arms": arms})}}
                 for i, name in enumerate(names)]
        return {"usage": {"total_tokens": 20}, "choices": [{"message": {"tool_calls": batch}}]}

    assert run(chat, single=single, policy="adaptive")["total_tokens"] == 60
    assert [args for name, args in calls if name == "act"] == [{"arms": arms}]


def test_registered_but_unoffered_tool_cannot_bypass_selection(episode, monkeypatch):
    run, calls = episode

    def selection(ctx, task, history, tools):
        return history, [tool for tool in tools if tool["function"]["name"] == "finish"]

    monkeypatch.setattr(driver, "_selection_context", selection)
    steps = iter(["act", "finish"])

    async def chat(client, url, model, key, messages, tools, **kwargs):
        name = next(steps)
        if name == "finish":
            assert "unknown tool" in messages[-1]["content"]
            assert "Available tools: finish." in messages[-1]["content"]
        call = {"id": name, "function": {"name": name, "arguments": "{}"}}
        return {"usage": {"total_tokens": 10}, "choices": [{"message": {"tool_calls": [call]}}]}

    run(chat)
    assert not any(name == "act" for name, _ in calls)


@pytest.mark.parametrize(
    "usage,reason",
    [
        ({"total_tokens": 3500}, "token_budget_exhausted"),
        ({}, "token_usage_unavailable"),
    ],
)
def test_token_guard(episode, usage, reason):
    run, calls = episode
    limits = []

    async def chat(*args, max_tokens):
        limits.append(max_tokens)
        return {"usage": usage, "choices": [{"message": {"content": "thinking"}}]}

    result = run(chat, 4000)
    assert len(limits) == 1 and 0 < limits[0] < 4000
    assert result["stop_reason"] == reason
    assert ("finish", {"reason": reason}) in calls


def test_no_request_when_prompt_exceeds_budget(episode):
    run, _ = episode
    assert run(None, 1)["turns"] == 0


@pytest.mark.parametrize("policy", ["minimal", "assisted"])
def test_single_arm_policy(episode, policy):
    run, _ = episode

    async def chat(client, url, model, key, messages, tools, **kwargs):
        names = {t["function"]["name"] for t in tools}
        for helper in ("servo_to", "grasp_and_verify"):
            assert (helper in names) == (policy == "assisted")
            assert (helper in messages[0]["content"]) == (policy == "assisted")
        return {}

    assert run(chat, single=True, policy=policy)["policy"] == policy


def test_model_request_cancelled_at_episode_deadline(episode):
    run, calls = episode

    async def stalled(*args, **kwargs):
        await asyncio.sleep(5)
        pytest.fail("model call exceeded wall budget")

    result = run(stalled, seconds=0.05)
    assert result["stop_reason"] == "wall_clock_budget_exhausted"
    assert ("finish", {"reason": result["stop_reason"]}) in calls


def test_observation_images_follow_all_batched_replies(episode):
    run, _ = episode
    seen = []

    async def chat(client, url, model, key, messages, tools, **kwargs):
        seen.append(messages)
        if len(seen) > 1:
            return {}
        calls = [
            {"id": "a", "function": {"name": "observe", "arguments": "{}"}},
            {
                "id": "b",
                "function": {
                    "name": "read_depth",
                    "arguments": json.dumps(
                        {"camera": "birdview", "region": {"x0": 1, "y0": 1, "x1": 5, "y1": 5}}
                    ),
                },
            },
        ]
        return {"usage": {"total_tokens": 10}, "choices": [{"message": {"tool_calls": calls}}]}

    run(chat, extra=("observe", "read_depth"))
    replies = seen[1][-3:]
    assert [m["role"] for m in replies] == ["tool", "tool", "user"]
    assert [m["tool_call_id"] for m in replies[:2]] == ["a", "b"]


def test_luna_small_camera_reserve_and_verification():
    buf = io.BytesIO()
    Image.new("RGB", (256, 256)).save(buf, format="PNG")
    png = base64.b64encode(buf.getvalue()).decode()
    ctx = driver._DriverContext(session=None, messages=[], log=lambda _: None)
    ctx.last_act_observation = {"step": 10, "cameras_b64": {"birdview": png}}
    driver._show_grasp_check(ctx, "release")
    content = ctx.messages[-1]["content"]
    assert "release" in content[0]["text"]
    assert driver._image_reserve(content[-1], "gpt-6-luna") == 1024
    assert driver._image_reserve(content[-1], "gpt-6.1-sol") == 4096
    assert driver._image_reserve(content[-1], "other") == 16384
    assert driver._image_reserve({"image_url": {"url": "unknown"}}, "gpt-6-luna") == 16384


def test_http_error_retains_episode_usage(episode):
    run, _ = episode
    turns = iter([True, False])

    async def chat(*args, **kwargs):
        if next(turns):
            return {"usage": {"total_tokens": 123}, "choices": [{"message": {"content": "ready"}}]}
        raise RuntimeError("chat failed (status 400): failed request")

    summary = run(chat)
    assert summary["driver_stop_reason"] == "chat_http_400" and summary["total_tokens"] == 123


@pytest.mark.parametrize("invalid", [True, False])
async def test_provider_error_drops_free_text_and_unknown_fields(invalid):
    import httpx

    secret = "do-not-log"
    error = {"type": "invalid_request_error", "message": secret,
             "param": "messages[3].content[1].image_url.url", "code": "invalid_image"}
    if invalid:
        error.update(code=secret, param="input." + secret, type=[secret])
    transport = httpx.MockTransport(lambda _: httpx.Response(400, json={"error": error}))
    async with httpx.AsyncClient(transport=transport) as client:
        with pytest.raises(driver.ChatRejected) as info:
            await driver._chat(client, "https://example.com/v1", "gpt-6-luna", "", [], [], 256)
    assert secret not in str(info.value)
    assert info.value.details == ({} if invalid else {k: error[k] for k in ("code", "type", "param")})
    assert driver.ChatRejected(httpx.Response(400, text=secret)).details == {}


@pytest.mark.parametrize("single", [False, True])
def test_native_end_interrupts_batch_and_next_turn(episode, single):
    run, calls = episode

    async def chat(*args, **kwargs):
        batch = [{"id": str(i), "function": {"name": "act", "arguments": "{}"}} for i in range(2)]
        return {"usage": {"total_tokens": 123}, "choices": [{"message": {"tool_calls": batch}}]}

    result = run(chat, single=single, ended=True)
    assert result["turns"] == 1
    assert len([name for name, _ in calls if name == "act"]) == 1
    assert sum(result["phase_tokens"].values()) == result["total_tokens"] == 123
    assert sum(result["phase_actions"].values()) == 1


def test_assisted_history_bounds_exchanges_and_keeps_memory():
    messages = [{"role": "system", "content": "task"}]
    ctx = driver._DriverContext(None, messages, lambda _: None)
    ctx.saved_targets = [{"world_xyz": [1, 2, 3], "camera": "side", "id": "destination"}]
    for turn in range(25):
        ids = [f"{turn}-{k}" for k in range(2)]
        messages.append({"role": "assistant", "tool_calls": [{"id": k} for k in ids]})
        for key in ids:
            messages.append({"role": "tool", "tool_call_id": key,
                             "content": json.dumps({"data": "x" * 200, "state_notes": {"old": 1}})})
        if turn == 2:
            messages.append({"role": "user", "content": [{"type": "image_url", "image_url": {}}]})
    out = driver._assisted_history(messages, ctx, 1)
    calls = [c["id"] for m in out for c in m.get("tool_calls", [])]
    assert len(calls) == 8
    assert calls == [m["tool_call_id"] for m in out if m["role"] == "tool"]
    assert "destination" in out[-1]["content"] and "image_url" in json.dumps(out)
    assert "old" not in json.dumps(out) and "old" in json.dumps(messages)
    assert len(json.dumps(out)) < len(json.dumps(messages)) / 4


def test_bounded_memory_keeps_distinct_labels_and_unique_ids():
    ctx = driver._DriverContext(None, [], lambda _: None)
    for n in range(9):
        ctx.note_depth(n, "side", [n * 0.01, 0, 0.5], None, None, label=f"item {n}")
    targets = ctx.state_notes()["saved_targets"]
    assert [t["label"] for t in targets] == [f"item {n}" for n in range(3, 9)]
    assert len({t["id"] for t in targets}) == 6


def test_short_selection_prompt_is_temporary_and_keeps_latest_view():
    ctx = driver._DriverContext(None, [], lambda _: None, tool_names=("transfer","survey"))
    ctx.visual_regions = {"A": {}}
    messages = [{"role":"system", "content":"full control instructions"},
                {"role":"user","content":"original view"}]
    first, _ = driver._selection_context(ctx,"move item",messages,[])
    assert "survey" in first[0]["content"] and "move item" in first[0]["content"]
    ctx.surveyed = True
    messages.extend([{"role":"assistant","tool_calls":[{"id":"1"}]},
                     {"role":"tool","tool_call_id":"1","content":"survey"},
                     {"role":"user","content":"fresh view"}])
    refreshed, _ = driver._selection_context(ctx,"move item",messages,[])
    assert "original view" not in str(refreshed) and "fresh view" in str(refreshed)
    assert "Survey complete" in refreshed[0]["content"]
    ctx.visual_regions.clear()
    assert driver._selection_context(ctx,"move item",messages,[])[0] == messages


def test_two_arm_initial_decision_preserves_the_live_views_and_allows_inspection():
    names = ("observe", "finish", "act", "read_depth", "coordinated_transfer", "get_briefing")
    tools = [{"function": {"name": n}} for n in names]
    ctx = driver._DriverContext(None, [], lambda _: None, tool_names=names, direct_control=True)
    ctx.paired_regions = {"A": object()}
    ctx.grounding.images = {"agentview": "live"}
    system = {"role": "system", "content": "full controls"}
    initial = {"role": "user", "content": [
        {"type": "text", "text": "camera: birdview"}, {"type": "image_url", "data": "initial"},
    ]}
    messages = [system, initial]
    choice, allowed = driver._selection_context(ctx, "put these together", messages, tools)
    assert [s["function"]["name"] for s in allowed] == ["observe", "finish", "coordinated_transfer"]
    assert "put these together" in choice[0]["content"] and choice[1] == initial
    assert system["content"] == "full controls" and len(tools) == 6
    ctx.turns = 1
    reply = [{"role": "assistant", "tool_calls": [{"id": "1"}]},
             {"role": "tool", "tool_call_id": "1", "content": "new observation"}]
    fresh = {"role": "user", "content": [{"type": "text", "text": "camera: birdview"}]}
    full, allowed = driver._selection_context(ctx, "inspect", [*messages, *reply, fresh], tools)
    assert full[1:] == [*reply, fresh] and allowed == tools
    assert "full controls" in full[0]["content"] and "1024" in full[0]["content"]
    assert system["content"] == "full controls"


@pytest.mark.parametrize("reason", ["minimal", "unlabeled", "moved", "reference", "no_front"])
def test_two_arm_selection_keeps_existing_controls_when_not_applicable(reason):
    names = ("observe", "finish", "act", "read_depth", "coordinated_transfer")
    if reason == "reference":
        names += ("read_reference",)
    tools = [{"function": {"name": n}} for n in names]
    ctx = driver._DriverContext(None, [], lambda _: None, tool_names=names, direct_control=True)
    ctx.paired_regions = {} if reason == "unlabeled" else {"A": object()}
    ctx.grounding.images = {} if reason == "no_front" else {"agentview": "live"}
    ctx.actions = int(reason == "moved")
    ctx.assisted = reason != "minimal"
    messages = [{"role": "system", "content": "controls"}, {"role": "user", "content": []}]
    assert driver._selection_context(ctx, "place", messages, tools) == (messages, tools)


async def test_preparation_checks_identity_across_shapes_before_actuation():
    ctx = driver._DriverContext(None, [], lambda _: None, tool_names=("transfer","prepare_transfer"))
    ctx.visual_regions = {"A":{}, "B":{}, "C":{}}
    tools = [{"function":{"name":k}} for k in ("prepare_transfer","transfer","read_depth")]
    prompt, available = driver._selection_context(ctx,"move the item",[{"role":"system"}],tools)
    assert "prepare_transfer first" in prompt[0]["content"]
    assert all(t["function"]["name"] != "transfer" for t in available)
    ctx.grasp_plan = "side"
    ctx.measured_candidates = {"A":{"shape":"low"},"B":{"shape":"tall"}}
    await driver._handle_transfer(ctx,"reject",{"source":"A","destination":"C"})
    assert "visible cue" in ctx.messages[-1]["content"]
    assert driver._identity_issue(ctx, "A", "C", {
        "cue": "silver lid", "alternative": "B", "contrast": "brown bottle"
    }) is None
    assert ctx.actions == 0


def test_preview_compares_similar_thickness_or_footprint_and_requires_unique_region():
    points = {"A": ([1, 0, 0], .02), "B": ([0, 0, 0], .04)}
    assert driver._thin_preview(points, [0, 0, 0]) is None
    same_width = {k: {"window_px": 9, "shape": "low"} for k in "AB"}
    assert driver._thin_preview({"A": points["A"]}, [0, 0, 0], same_width) == "A"
    assert driver._thin_preview(points, [0, 0, 0], same_width) == "B"
    assert driver._thin_preview(points, [1, 0, 0], same_width) == "A"
    unequal = {**same_width, "B": {"window_px": 23, "shape": "low"}}
    assert driver._thin_preview(points, [0, 0, 0], unequal) is None
    points["C"] = ([.2, 0, 0], .021)
    assert driver._thin_preview(points, [0, 0, 0]) == "C"
    box = dict(x0=1, x1=9, y0=0, y1=8)
    assert driver._match_region(box, {"D": box}) == "D"
    assert driver._match_region(box, {"D": box, "E": box}) is None


def test_container_destination_excludes_source_location():
    assert driver._container_destination("Pick up a jar and place it in a container")
    assert driver._container_destination("Put the box into a drawer")
    assert driver._container_destination("Put the item on the counter inside the container")
    assert not driver._container_destination("Put the item in front of the counter")
    assert not driver._container_destination("Put the item in the corner on the mat")
    assert not driver._container_destination("Pick the bowl in the corner and place it on a plate")


def test_wrist_refresh_prioritizes_correspondence_then_new_neighbors():
    def patch(x):
        return dict(x0=x, x1=x+10, y0=30, y1=40)

    previous = {"A": patch(20), "B": patch(80), "C": patch(110)}
    measured = {"A": {"shape": "low"}, "B": {"shape": "raised ring"}, "C": {"shape": "tall"}}
    current = {"D": patch(71), "Z": patch(110), "Y": patch(21), "X": patch(79), "Q": patch(35)}
    assert driver._preview_order(previous, measured, "A", current) == ["Y", "X", "Z", "Q", "D"]


def test_small_motion_budget_preserves_depth_and_direct_tools():
    names = ("act", "read_depth", "transfer", "prepare_transfer")
    ctx = driver._DriverContext(None, [], lambda _: None, tool_names=names)
    ctx.visual_regions = {"A": {}}
    ctx.recovery.remaining = 4
    tools = [{"function": {"name": name}} for name in names]
    history = [{"role": "system", "content": "full control"}]
    assert driver._selection_context(ctx, "inspect a patch", history, tools) == (history, tools)


def test_compact_requests_use_current_pinch_height_with_a_nonzero_work_surface():
    ctx = driver._DriverContext(None, [], lambda _: None, tool_names=("transfer", "prepare_transfer"))
    ctx.visual_regions = {"Q": {}}
    history = [{"role": "system", "content": "base"}, {"role": "user", "content": []}]
    for step, world, offset in [(1, 1.174, 0.274), (2, 0.9, 0.0), (3, 0.899, -0.001)]:
        arm = {"ee_pos": [0, 0, world], "ee_z_above_floor_m": offset}
        ctx.grounding.snapshot({"step": step, "proprio": {"arms": {"robot0": arm}}}, {"agentview": "front"})
        ctx.turns = step - 1
        ctx.grasp_plan = "top" if ctx.turns else ""
        ctx.surveyed = step > 1
        brief, _ = driver._selection_context(ctx, "move item", history, [])
        profile = driver.request_profile(brief, [], 0)
        assert profile["height_reference"] == {"robot0": {
            "floor_z_world_m": 0.9, "ee_z_world_m": world, "ee_z_above_floor_m": offset,
        }}
        assert "ee_z_above_floor_m" in str(brief[-1]) and "ee_z_above_floor_m" not in str(history)
    ctx.grounding.snapshot({"step": 4}, {"agentview": "front"})
    brief, _ = driver._selection_context(ctx, "move item", history, [])
    assert "ee_z_above_floor_m" not in str(brief)


def test_selection_sends_only_evidence_for_the_current_decision():
    import hashlib

    from driver.evaluation import request_profile

    names = ("transfer", "prepare_transfer", "read_depth", "finish")
    ctx = driver._DriverContext(None, [], lambda _: None, tool_names=names)
    ctx.visual_regions = {"A": {}, "B": {}}
    ctx.grounding.images = {"agentview": "front"}
    tools = [{"function": {"name": name}} for name in names]
    blocks = []
    for name in ["camera: birdview", "camera: wrist", "camera: wrist_depth", "Birdview candidates (latest)"]:
        blocks += [{"type": "text", "text": name}, {"type": "image_url", "image_url": {"url": name}}]
    history = [{"role": "system", "content": "full"}, {"role": "user", "content": blocks}]
    initial, allowed = driver._selection_context(ctx, "place the packet", history, tools)
    first = request_profile(initial, allowed, 100)
    assert first["views"] == ["agentview"] and first["tools"] == ["prepare_transfer"]
    assert first["prompt_sha256"] == hashlib.sha256(initial[0]["content"].encode()).hexdigest()
    assert len(history[1]["content"]) == 8
    ctx.grasp_plan, ctx.turns = "top", 1
    history += [{"role": "assistant", "tool_calls": [{"id": "one"}]},
                {"role": "tool", "tool_call_id": "one", "content": "measurements"}]
    ready, allowed = driver._selection_context(ctx, "place the packet", history, tools)
    second = request_profile(ready, allowed, 100)
    assert "distinct source, destination and alternative" in ready[0]["content"]
    assert second["views"] == ["agentview", "Birdview candidates"]
    assert second["tools"] == ["transfer", "finish"]
    assert second["prompt_sha256"] != first["prompt_sha256"]
    assert "measurements" in json.dumps(ready) and "wrist_depth" not in json.dumps(ready)
    frame = io.BytesIO()
    Image.new("RGB", (256, 256)).save(frame, format="PNG")
    ctx.grounding.images["agentview"] = base64.b64encode(frame.getvalue()).decode()
    ctx.context_pixels = {"A": (12, 15)}
    spatial, _ = driver._selection_context(ctx, "place the packet", history, tools)
    assert "enclosing edges" in spatial[0]["content"] and "direct support" in spatial[0]["content"]
    assert "3D shape" in spatial[0]["content"] and "support_cue" in spatial[0]["content"]
    assert "enclosing edges" not in ready[0]["content"]
    ctx.direct_control = True
    assert driver._selection_context(ctx, "place the packet", history, tools) == (history, tools)


def test_repeat_open_only_for_incomplete_measured_release():
    assert driver._release_incomplete(0.36, "completed")
    assert driver._release_incomplete(0.36, "partial")
    assert not driver._release_incomplete(0.09, "completed")
    assert not driver._release_incomplete(None, "completed")
    assert not driver._release_incomplete(0.36, "rejected")


def test_server_parameters_pin_local_cli_without_forwarding_arbitrary_paths(monkeypatch):
    from pathlib import Path

    from driver.replay import server_parameters

    monkeypatch.setenv("PYTHONPATH", "unrelated")
    monkeypatch.setenv("MUJOCO_GL", "egl")
    params = server_parameters(["python", "-m", "cli.main", "mcp"])
    assert Path(params.env["PYTHONPATH"]) == Path(__file__).resolve().parents[2] / "src"
    assert params.env["MUJOCO_GL"] == "egl"
    assert "PYTHONPATH" not in server_parameters(["external-server"]).env


async def test_sol_responses_round_trip_preserves_tool_links_and_usage():
    import httpx

    def respond(request):
        assert request.url.path == "/v1/responses"
        payload = json.loads(request.content)
        assert payload["reasoning"]["effort"] == "low"
        assert payload["store"] is False and payload["max_output_tokens"] == 128
        assert payload["tools"][0]["name"] == "status"
        assert payload["input"][0]["content"][0]["image_url"] == "data:image/png;base64,AAAA"
        assert payload["input"][1]["call_id"] == payload["input"][2]["call_id"] == "previous"
        return httpx.Response(
            200,
            json={
                "status": "completed",
                "output": [{"type": "function_call", "call_id": "next", "name": "status", "arguments": "{}"}],
                "usage": {"input_tokens": 22, "output_tokens": 14, "total_tokens": 36},
            },
        )

    tools = [{"type": "function", "function": {"name": "status"}}]
    messages = [
        {
            "role": "user",
            "content": [{"type": "image_url", "image_url": {"url": "data:image/png;base64,AAAA"}}],
        },
        {
            "role": "assistant",
            "tool_calls": [{"id": "previous", "function": {"name": "status", "arguments": "{}"}}],
        },
        {"role": "tool", "tool_call_id": "previous", "content": "{}"},
    ]
    async with httpx.AsyncClient(transport=httpx.MockTransport(respond)) as client:
        reply = await driver._chat(client, "https://example.com/v1", "gpt-6.1-sol", "", messages, tools, 128)
    assert driver._tool_calls(reply["choices"][0])[0]["id"] == "next"
    assert reply["usage"] == {"prompt_tokens": 22, "completion_tokens": 14, "total_tokens": 36}
    assert not driver._sol_reply({"status": "incomplete", "output": [{"type": "function_call"}]})["choices"][
        0
    ]["message"]["tool_calls"]


def test_adaptive_repeated_probes_stop_without_another_read(episode):
    run, calls = episode

    async def chat(*args, **kwargs):
        call = {"id": "one", "function": {"name": "observe", "arguments": "{}"}}
        return {"usage": {"total_tokens": 10}, "choices": [{"message": {"tool_calls": [call]}}]}

    metrics = run(chat, policy="adaptive", extra=("observe",))
    assert metrics["driver_stop_reason"] == "unchanged_observation"
    assert [name for name, _ in calls].count("observe") == 2  # Bootstrap and one new inspection.


def test_adaptive_repeated_invalid_tool_stops(episode):
    run, calls = episode

    async def chat(*args, **kwargs):
        call = {"id": "one", "function": {"name": "unavailable", "arguments": "{}"}}
        return {"usage": {"total_tokens": 10}, "choices": [{"message": {"tool_calls": [call]}}]}

    metrics = run(chat, policy="adaptive")
    assert metrics["driver_stop_reason"] == "repeated_invalid_proposal"
    assert all(name != "act" for name, _ in calls)


@pytest.mark.parametrize("raw", [
    None, "", [], 7, '["act"]', "null", '{"x":', '{"frame":1,"frame":2}',
    '{"arms":{"x":1,"x":2}}', '{"x":NaN}', '{"x":-Infinity}', '{"x":1e9999}',
])
def test_invalid_adaptive_arguments_are_never_empty_commands(episode, raw):
    run, calls = episode
    n = 0

    async def chat(client, url, model, key, messages, tools, **kwargs):
        nonlocal n
        if n:
            previous = [m for m in messages if m["role"] == "assistant"][-1]
            assert previous["tool_calls"][0]["function"]["arguments"] == "{}"
            assert "Invalid JSON" in str(messages)
        n += 1
        reply = {"id": str(n), "function": {"name": "act", "arguments": raw}}
        return {"usage": {"total_tokens": 10}, "choices": [{"message": {"tool_calls": [reply]}}]}

    metrics = run(chat, policy="adaptive")
    assert n == 3 and metrics["driver_stop_reason"] == "repeated_invalid_proposal"
    assert all(name != "act" for name, _ in calls)


def test_reply_reaching_limit_is_recorded_without_execution(episode):
    run, calls = episode

    async def chat(*args, max_tokens):
        action = {"id": "a", "function": {"name": "act", "arguments": "{}"}}
        return {"usage": {"total_tokens": 4000}, "choices": [{"message": {"tool_calls": [action]}}]}

    result = run(chat, 4000)
    assert result["stop_reason"] == "token_budget_exhausted"
    assert not any(tool == "act" for tool, _ in calls)
    request, = result["selection"]["requests"]
    assert request["total_tokens"] == 4000 and len(bytes.fromhex(request["schemas_sha256"])) == 32


def test_schema_digest_changes_if_a_choice_changes_with_the_same_tool_name():
    messages = [{"role": "system", "content": "task"}]

    def profile(choice):
        return driver.request_profile(messages, [
            {"function": {"name": "move", "parameters": {"enum": [choice]}}}
        ], 1)

    assert profile("A")["tools"] == profile("B")["tools"]
    assert profile("A")["schemas_sha256"] != profile("B")["schemas_sha256"]


async def test_luna_planner_only_accepts_text_and_completed_responses():
    import httpx

    def respond(request):
        body = json.loads(request.content)
        assert request.url.path == "/v1/responses"
        assert body["model"] == "gpt-6-luna" and body["reasoning"]["effort"] == "xhigh"
        assert not body["tools"]
        return httpx.Response(200, json={
            "status": "incomplete", "output": [{"type": "message", "content": [
                {"type": "output_text", "text": "Partial plan"}]}],
            "usage": {"input_tokens": 10, "output_tokens": 200, "total_tokens": 210}})

    async with httpx.AsyncClient(transport=httpx.MockTransport(respond)) as client:
        args = (client, "https://example.com/v1", "gpt-6-luna", "")
        reply = await driver._chat(*args, [{"role": "user", "content": "goal"}], [], 200, planning=True)
        assert not reply["choices"] and reply["usage"]["total_tokens"] == 210
        with pytest.raises(ValueError):
            await driver._chat(*args, [{"role": "user", "content": []}], [], 200, planning=True)


@pytest.mark.parametrize("policy,model", [("gear", "gpt-6-luna"), ("principles", "luna-sol")])
async def test_direct_control_rejects_unknown_role_pairs(policy, model):
    with pytest.raises(ValueError, match="--policy gear"):
        await driver.run_llm_episode([], "", model, "", policy=policy)


@pytest.mark.parametrize("size,cost", [((1024, 1024), 4096), ((1024, 512), 4096),
                                       ((1024, 1025), 16384), ((1600, 128), 16384)])
def test_sol_packed_view_budget(size, cost):
    buf = io.BytesIO()
    Image.new("RGB", size).save(buf, format="PNG")
    part = {"image_url": {"url": "data:image/png;base64," + base64.b64encode(buf.getvalue()).decode()}}
    assert driver._image_reserve(part, "gpt-6.1-sol") == cost


def test_sensing_counts_decisions_and_resets_only_on_accepted_motion():
    state = driver.adaptive.State(100)
    read = ("read_depth", {"camera": "front", "region": {"x0": 0}})
    update = driver.agent.sensing_feedback
    update(state, 0, [read, read])
    update(state, 0, [("observe", {})])
    update(state, 0, [("act", {})])
    assert state.sensing_turns == 2 and state.repeated_regions == 1
    update(state, 1, [])
    assert not state.sensing_regions and state.sensing_turns == state.repeated_regions == 0
