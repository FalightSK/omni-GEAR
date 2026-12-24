"""Compact, model-directed client for the isolated RGB MCP interface."""

from __future__ import annotations

import asyncio
import base64
import hashlib
import io
import json
import os
import time
from pathlib import Path

import httpx
from mcp import ClientSession
from mcp.client.stdio import stdio_client
from PIL import Image

from control import depthpro
from control.geometry import height_view
from driver import llm_agent
from driver.adaptive import arguments
from driver.replay import json_text, server_parameters
from recording.artifacts import write_json_atomic
from recording.progress import Progress

POLICIES = ("rgb_direct", "rgb_reach")
PROMPT = (
    "Follow the command using current RGB and measured robot state. Choose your own strategy. "
    "Track the target, distractors and required final conditions across views. "
    "Predict what should change and check the next image and measured displacement. "
    "For free travel you may delegate reach if available. Steer directly near contact. "
    "Contact or a closed gripper alone cannot confirm a grasp. Check whether the object moves "
    "with the hand and remains supported where intended after release, when relevant. "
    "If progress stalls, revise the viewpoint or motion instead of repeating. "
    "image_xy shows world motion near each image center with that camera held fixed. "
    "A moving wrist sees the scene shift oppositely. Directions give no distances. "
    "Use current ee_pos as your reference. act adds world deltas, reach takes absolute world XYZ in meters. "
    "You can act without measuring XYZ. Use RGB for horizontal alignment and small bounded corrections. "
    "For vertical guidance use ee_z_above_floor_m and a rough target height from wrist or overhead. "
    "A gap is only as reliable as your height estimate. Never treat it as a safe travel distance. "
    "Use optional note to replace your working memory with a short hypothesis and next check. "
    "Finish with observed evidence or explain the blockage or clarification needed."
)
INTERFACE = (
    " One tool call per turn. Current RGB is already attached. Observe refreshes once per frame. "
    "views_xywh gives panel left, top, width, height. Position queries need no pixels. "
    "Use current frame. World meters, +Z up. Gripper 0 open, 1 closed. "
    "Omit gripper and rotation to preserve commands. Include every arm in act, zero delta to hold."
)


def model_tools(schemas, layout, arms):
    """Narrow the model interface without changing the MCP wire format."""
    for schema in schemas:
        fn = schema["function"]
        props = fn["parameters"]["properties"]
        if fn["name"] != "finish":
            props["note"] = {"type": "string", "maxLength": 240}
        if fn["name"] == "estimate_position":
            props["arm"]["enum"] = list(arms)
            props["camera"]["enum"] = [name for name in layout if height_view(name)]
            if "pixel" in props:
                for key in ("pixel", "surface_pixel"):
                    props[key].update(minItems=2, maxItems=2)
                continue
            props["target_height_mm"] = {
                "type": "array", "minItems": 2, "maxItems": 2,
                "items": {"type": "number"}, "description": "Estimated [low, high] above surface, mm.",
            }


def displacement(before, after):
    return {arm: [round(y-x, 6) for x, y in zip(before["arms"][arm]["ee_pos"],
                                               pose["ee_pos"], strict=True)]
            for arm, pose in after["arms"].items()}


def panel(result, order):
    """Pack the latest synchronized camera set without resizing point coordinates."""
    images = [Image.open(io.BytesIO(base64.b64decode(p.data))).convert("RGB")
              for p in result.content if p.type == "image"]
    if not images or len(images) != len(order) or len(images) > 4:
        raise ValueError("Incomplete RGB observation")
    w, h = max(i.width for i in images), max(i.height for i in images)
    canvas = Image.new("RGB", (w * min(2, len(images)), h * ((len(images)+1)//2)))
    layout = {}
    for index, (name, image) in enumerate(zip(order, images, strict=True)):
        xy = (index % 2 * w, index // 2 * h)
        canvas.paste(image, xy)
        layout[name] = [*xy, image.width, image.height]
    buf = io.BytesIO()
    canvas.save(buf, "PNG")
    url = "data:image/png;base64," + base64.b64encode(buf.getvalue()).decode()
    return layout, {"type": "image_url", "image_url": {"url": url}}


def parse_call(reply, allow):
    calls = reply["choices"][0]["message"].get("tool_calls") or []
    if len(calls) != 1:
        raise ValueError("expected_one_call")
    fn = calls[0]["function"]
    if fn["name"] not in allow:
        raise ValueError("tool_unavailable")
    args = arguments(fn["arguments"])
    if not isinstance(args, dict):
        raise ValueError("expected_object")
    return fn["name"], args


def validate_usage(usage):
    keys = ("prompt_tokens", "completion_tokens", "total_tokens")
    if not all(type(usage.get(k)) is int and usage[k] >= 0 for k in keys):
        raise ValueError("usage_missing")
    actual = usage["prompt_tokens"] + usage["completion_tokens"]
    if not actual or usage["total_tokens"] != actual:
        raise ValueError("usage_inconsistent")
    cached = (usage.get("prompt_tokens_details") or {}).get("cached_tokens")
    if cached is not None and (type(cached) is not int or not 0 <= cached <= usage["prompt_tokens"]):
        raise ValueError("invalid_cache_accounting")
    return cached


async def run_rgb_episode(server_args, *, base_url, model, api_key, task_instruction,
                          previous_request, policy, episode_tokens, transcript_path):
    return await _run_episode(server_args, base_url=base_url, model=model, api_key=api_key,
                              task_instruction=task_instruction, previous_request=previous_request,
                              policy=policy, episode_tokens=episode_tokens, transcript_path=transcript_path)


async def _run_episode(server_args, *, base_url, model, api_key, task_instruction,
                       previous_request, policy, episode_tokens, transcript_path, offline_chat=None):
    if (policy not in POLICIES or not task_instruction or previous_request
            or model not in ("gpt-6-luna", "gpt-6.1-sol") or llm_agent._wire_model(model) != model):
        raise ValueError("RGB pilot requires an explicit instruction and unprefixed Luna or SOL")
    limit = min(100000, int(episode_tokens or os.getenv("PAI_LLM_EPISODE_TOKENS", "100000")))
    if limit <= 0:
        raise ValueError("RGB pilot needs a positive token limit")
    root = Path(transcript_path).parent
    allow = {"observe", "estimate_position", "act", "finish"}
    if policy == "rgb_reach":
        allow.add("reach")
    events, recent, requests = [], [], []
    progress = Progress(root / "progress.jsonl", console="--live" in server_args)

    def record(kind, **fields):
        entry = {"type": kind, **fields}
        progress.record(entry)
        events.append(entry)
        write_json_atomic(Path(transcript_path), events)

    total = prompt = completion = cached = 0
    cache_known = True
    reason = "turn_limit"
    refreshed = None
    note = ""
    system = PROMPT + INTERFACE
    async with stdio_client(server_parameters(server_args)) as pipes, ClientSession(*pipes) as session:
        await session.initialize()
        tools = (await session.list_tools()).tools
        if {t.name for t in tools} != allow:
            raise ValueError("Unexpected RGB tool contract")
        schemas = [{"type": "function", "function": {"name": t.name, "description": t.description,
                                                     "parameters": t.inputSchema}} for t in tools]
        obs = await session.call_tool("observe", {})
        state = json_text(obs)
        caps = state.pop("capabilities")
        if caps.get("experimental_camera_slide") or caps.get("wrist_view"):
            raise ValueError("Experimental camera controls are excluded from the frozen pilot")
        mode = "L" if depthpro.enabled() else "G"
        if mode == "L":
            if caps["sensing"].get("method") != "depthpro2_b":
                raise ValueError("Unexpected depth provider")
            system = (PROMPT.split("For vertical guidance")[0]
                      + "Optional DepthPro2-B samples two pixels in the same camera. "
                      "If unavailable, use RGB and measured hand height. Repeating a view adds no data. "
                      "Use optional note for your next check. Finish with evidence or a blocker." + INTERFACE)
            system = system.replace("Position queries need no pixels.", "Use camera-local pixels.")
        if caps["protocol_version"] != "pai-control-v2" or caps["sensing"]["mode"] != mode:
            raise ValueError("Unexpected RGB handshake")
        if offline_chat is None and caps.get("reviewed_workspace") is not False:
            raise ValueError("Live inference requires a fixture-free workspace")
        if "reach" in allow and caps.get("reach_configured") is not True:
            raise ValueError("Reach unavailable")
        layout, image = panel(obs, state.pop("camera_order"))
        model_tools(schemas, layout, state["arms"])
        wall = state["budgets"]["wall_seconds"]
        deadline = time.monotonic() + min(180, wall["limit"]) - wall["elapsed"]
        record("starting", policy=policy, model=model, instruction=task_instruction,
               capabilities=caps, layout=layout, tools=schemas)
        async with httpx.AsyncClient() as client:
            for turn in range(1, 121):
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    reason = "wall_clock_budget_exhausted"
                    break
                text = {"command": task_instruction, "limits": caps["control_profile"]["arms"],
                        "views_xywh": layout, "current": state, "recent": recent[-3:],
                        "tokens_left": limit-total, "seconds_left": round(remaining, 1)}
                if note:
                    text["model_note"] = note
                available = [s for s in schemas if s["function"]["name"] != "observe"
                             or refreshed != state["frame"]]
                messages = [{"role": "system", "content": system}, {"role": "user", "content": [
                    {"type": "text", "text": json.dumps(text, separators=(",", ":"))}, image]}]
                reserve = llm_agent._prompt_reserve(messages, available, model)
                reply_cap = min(4096, limit - total - reserve)
                if reply_cap < 512:
                    reason = "token_budget_exhausted"
                    break
                record("request_budget", turn=turn, reserve=reserve, reply_cap=reply_cap)
                start = time.monotonic()
                try:
                    chat = llm_agent._chat if offline_chat is None else offline_chat
                    reply = await asyncio.wait_for(chat(
                        client, base_url, model, api_key, messages, available, max_tokens=reply_cap
                    ), timeout=max(.001, deadline - time.monotonic()))
                    usage = reply.get("usage") or {}
                    hit = validate_usage(usage)
                except (TimeoutError, asyncio.TimeoutError, httpx.HTTPError, ValueError, RuntimeError):
                    reason = "incomplete_usage"
                    record("driver_stop", reason=reason, reserved_tokens=reserve+reply_cap)
                    break
                cache_known &= hit is not None
                cached += hit or 0
                total += usage["total_tokens"]
                prompt += usage["prompt_tokens"]
                completion += usage["completion_tokens"]
                elapsed = round((time.monotonic()-start)*1000, 2)
                requests.append({"turn": turn, "vlm_ms": elapsed, "usage": usage})
                try:
                    name, args = parse_call(reply, {s["function"]["name"] for s in available})
                except (ValueError, KeyError, IndexError, TypeError):
                    reason = "invalid_model_call"
                    record("assistant", turn=turn, usage=usage, tool_calls=[], vlm_ms=elapsed)
                    break
                record("assistant", turn=turn, usage=usage, vlm_ms=elapsed,
                       tool_calls=[{"name": name, "arguments": args}])
                if total > limit or time.monotonic() >= deadline:
                    reason = "token_budget_exhausted" if total > limit else "wall_clock_budget_exhausted"
                    break
                args = args.copy()
                if name != "finish" and "note" in args:
                    value = args.pop("note")
                    if isinstance(value, str):
                        note = value[:240]
                response = await session.call_tool(name, args)
                if response.isError:
                    reason = "invalid_tool_arguments"
                    break
                feedback = json_text(response)
                views = feedback.pop("camera_order", [])
                if views:
                    layout, image = panel(response, views)
                    feedback.pop("capabilities", None)
                    if name == "observe":
                        refreshed = feedback["frame"]
                    elif name in ("act", "reach") and "arms" in feedback:
                        feedback["measured_delta_m"] = displacement(state, feedback)
                    state = feedback
                record("rgb_result", turn=turn, tool=name, feedback=feedback)
                recent.append({"tool": name, "args": args,
                               "feedback": feedback if not views else feedback.get("reason")})
                if name == "finish" or feedback.get("ended"):
                    reason = "finished_by_client" if name == "finish" else "environment_ended"
                    break
        if reason not in ("finished_by_client", "environment_ended"):
            await session.call_tool("finish", {"reason": reason})
        record("complete", reason=reason)

    result = json.loads((root / "result.json").read_bytes())
    actions = result["budgets"]["model_actions"]
    metrics = {"total_tokens": total, "token_limit": limit, "model": model, "policy": policy,
               "prompt_tokens": prompt, "completion_tokens": completion, "turns": len(requests),
               "cached_tokens": cached if cache_known else None, "driver_stop_reason": reason,
               "system_prompt_sha256": hashlib.sha256(system.encode()).hexdigest(),
               "selection": {"requests": requests}, "usage_complete": reason != "incomplete_usage",
               "mean_vlm_ms": sum(r["vlm_ms"] for r in requests)/len(requests) if requests else None}
    write_json_atomic(root / "driver_metrics.json", metrics)
    return {**metrics, "success": result["success"], "reason": result["reason"], "stop_reason": reason,
            "model_actions_used": actions["used"], "model_actions_limit": actions["limit"]}
