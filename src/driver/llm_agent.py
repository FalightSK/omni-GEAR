"""Mini LLM driver: an OpenAI-compatible chat loop driving the harness via MCP.

This is the Phase 2 "built-in driver" in its Milestone-1 form: it spawns the
harness MCP server, feeds the model the task + tool schemas, executes tool
calls, and reports the episode result. Runs inside the single-world sim env
(D-016) — it only needs `mcp` + `httpx` (an mcp dependency).

Configuration (env vars, overridable via CLI flags):
  PAI_LLM_BASE_URL   e.g. https://api.openai.com/v1
  PAI_LLM_MODEL      e.g. gpt-6-luna
  PAI_LLM_API_KEY    (or OPENAI_API_KEY as fallback)

Images are delivered on observations and grasp/release checks (as data URLs in a
follow-up user message — maximally provider-compatible); `act` feedback is
sent text-only with base64 stripped, so context growth stays bounded.
"""

from __future__ import annotations

import asyncio
import base64
import hashlib
import io
import json
import math
import os
import re
import struct
import sys
import time
import uuid
from collections import Counter
from collections.abc import Awaitable, Callable, Mapping
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import httpx
from mcp import ClientSession
from mcp.client.stdio import stdio_client
from PIL import Image, ImageDraw

from control.pose import quat_mul, quat_to_rotmat
from driver import (
    adaptive,
    agent,
    contact_view,
    coordinated,
    dialogue,
    incline,
    model_planned,
    operations,
    planning,
    program,
    stacking,
    stroke,
)
from driver.effects import EffectCheck, wrist_probe
from driver.evaluation import request_profile, selection_audit
from driver.grounding import (
    Grounding,
    between_candidates,
    comparison_sheet,
    crop_image,
    edge_survey_direction,
    front_context,
    front_projections,
    front_sheet,
    front_visibility,
    has_textured_peer,
    inset_patches,
    local_rim,
    matching_rims,
    recessed_contact,
    sweep_windows,
    visual_index,
    xyz,
)
from driver.recovery import Recovery, grasp_limit, grasp_scores
from driver.replay import json_text, server_parameters
from session.reference import format_reference_text

SYSTEM_PROMPT = """You are controlling a robot arm through a tool interface.
Task: {task}

Tools:
- survey: if the wrist hides the source from birdview, call survey first to move the free
  hand aside and refresh the sheet. A tall narrow object may only show a tiny cap from above.
  For a side grasp, first call survey({{}}) to clear the wrist before measuring the cap.
  Recheck letters on the refreshed sheet. A slanted shelf may look flat from above. Use agentview.
- transfer: preferred FIRST call for a visible object and visible placement surface. Select
  source and destination letters on the birdview sheet by appearance AND spatial relations.
  For "between" include both bracketing letters in between. This checks geometry, measures
  depth and runs the whole pick and place, including side grasps on tall items. Set inclined=true
  for a visibly sloped destination. Call alone. Use smaller tools if it stops early.
  For similar packages, compare shape and packaging colors in agentview against the crops.
- observe: camera RGBs + proprioception (first obs below; only call when you need fresh sight).
- servo_to: {{"x", "y", "z", "max_acts": 1..14, "step_limit_m": 0.01..0.05}}.
  Preferred closed-loop travel/lift/carry macro: drives multiple bounded act steps in one turn
  toward (x,y,z) (keeps gripper open pre-grasp and firmly closed while holding; release via act)
  and stops automatically on arrival, collision_or_blocked, or gripper slip.
- grasp_and_verify: {{"close_acts": 3, "lift_m": 0.03}}.
  Preferred close+verify macro: closes gripper=1.0 until settled, then tests a gentle lift and
  reports grasp_result ("held" or "missed_empty").
- act: single bounded step (used directly for delta_quat wrist rotation or fine 1-step tweaks).
- read_depth: {{"camera": "<name>", "region": {{"x0","y0","x1","y1"}}}} (<=24x24 px, max 1024 px).
  Supply label for source and destination. Check crops for identity and compare the same label
  from a second view when ambiguous. Surface overlap supports location only. Approach estimates
  are translation bounds, not collision-free paths. Avoid repeat probes of the same region.
  Returns z_summary, geom_hint (height_span_m, pinch_z, mid_z), applicable_skill, fg_center_xy
  (prefer over center_3d/closest_3d when present), center_3d, closest_3d, rel.*_rel_ee, on_robot.
- status / finish: check status after releasing; NEVER call finish while actions remain unless
  status confirms backend.success == true or you are unrecoverably stuck — if still active,
  observe agentview and nudge or re-grasp the object squarely onto the destination.

Rules:
1. If transfer is unsuitable, call read_depth with candidate (letter)
   instead of region for each visually matched item. Ignore furniture and robot parts. Verify
   relations in the original image using the printed x,y centers. Labels are your hypotheses.
   Localize once, travel via macros: on your FIRST read_depth turn, localize BOTH the grasp
   object AND the placement destination in parallel: first identify each by appearance/color and
   foreground-vs-rear position in agentview, then match its birdview box (top y_px=rear/-X
   near robot base, bottom y_px=front/+X toward viewer in agentview, left x_px=left/-Y,
   right x_px=right/+Y). Use tight ~16x16 px birdview boxes on small objects and ~24x24 px centered on wide
   targets/containers (avoid overlapping the robot arm, and NEVER use oblique agentview
   closest_3d for final grasp XY — confirm XY via birdview/robot0_eye_in_hand)
   so state_notes.saved_targets tracks accurate live rel_ee/dist_xy_m. If read_depth warns
   clipped_edge_box, immediately re-query the shifted ~24x24 px box BEFORE moving. If the target
   object sits under the robot arm/wrist in birdview (or 2 birdview probes warn on_robot=true or
   miss), read_depth it ONCE in agentview for rough XY, lift/shift just ~0.14 m aside (2-3
   acts, e.g. +Y and +0.15 m UP), THEN call observe({{}}) and read_depth(birdview) on the uncovered
   target before approaching (NEVER dive onto oblique agentview XY directly).
   Follow the applicable_skill returned by read_depth. In robot0_eye_in_hand, the black jaws sit
   at the bottom (y_px ~ 170-210) while image center (128,128) is ahead — aim read_depth at the
   object between the jaws if the grasp location is unclear. Use servo_to for travels/lifts/carries.
   observe and status do not advance physics. After an empty close, open and retract first.
   Prefer servo_to over out-of-bounds act commands. Never repeat an unchanged observation.
2. For a confirmed source with geom_hint.contact_xyz, use that exact WALL point instead of the
   center. servo_to 0.10 m above contact_xyz, then servo_to contact_xyz (both step_limit_m=0.04).
   It already includes the offset. Then grasp_and_verify. Keep the object center for placement.
   Otherwise follow applicable_skill geometry (height_span_m < 0.10 = top-down to geom_hint.pinch_z,
   ee_z_above_floor_m ~ 0.02-0.035 m; if concave_rim=true on target/saved_targets, go directly
   to y +- 0.03 m to pinch ONE rim wall on the first try. height_span_m >= 0.10 = rotate 2 pitch-Y
   acts ([0.987,0,-0.16,0], gripper=0.0, never >40 deg tilt) to tilt_deg 30-38 BEFORE descending,
   then 2-stage side entry from target_x-0.055 forward +X to target_x directly at mid_z with
   step_limit_m=0.05 — do NOT hover at top_z+0.08 or higher z first). Wait for grasp_and_verify("held").
3. Recovery & Holds: state_notes.holding_likely=true (gripper_ratio < 0.965 or touching>0)
   indicates possible contact, not object identity. Inspect the post-lift images: verify the requested
   object moved with the jaws and left its original location. If it stayed behind, re-localize and retry.
   lift_supported means wrist texture moved with the gripper during lift. Confirm identity visually
   before carrying. If awaiting_observation, remeasure the same label from two views after lifting.
   A thin rim can read 0.92-0.964. NEVER
   call finish while holding_likely=true without observing or releasing over the target first.
   NEVER repeat a failed pose in state_notes.failed_closes, and resolve precondition_warning /
   collision_or_blocked first. If missed_empty, open, lift within bounds via servo_to, re-probe wrist/depth,
   and fix BOTH XY and Z.
4. Carry & Place: servo_to straight UP (same X,Y, step_limit_m=0.05) clear BEFORE any XY move:
   low/flat objects (height_span_m < 0.10) only need ee_z_above_floor_m ~ 0.15-0.22 m (DO NOT lift
   to 0.48 m); tall objects (height_span_m >= 0.10) lift with step_limit_m=0.05 to exact
   state_notes.carry_world_z (do NOT add extra height once ee_z_above_floor_m >= min_carry_z_above_floor_m).
   Observe after lifting if saved_targets lacks a destination target (if missing a non-grasped
   destination in saved_targets, read_depth a ~24x24 px birdview box on the destination center
   BEFORE carrying — NEVER eyeball carry/place XY), then carry directly to
   place_ee_xy / fg_center_xy / surface_center_xy / saved_targets[].world_xyz using
   step_limit_m=state_notes.carry_step_limit_m (0.05 when gripper_ratio < 0.70, <= 0.04 when < 0.88,
   else <= 0.03) and max_acts=12..14 for moves >= 0.06 m (reserve step_limit_m <= 0.025 only for tiny
   <= 0.04 m nudges after overhead observe()). Do NOT call status() before lowering and releasing
   overhead. Once overhead, call observe() BEFORE lowering: visually check both views that the HELD
   OBJECT sits centered over the target (if already within ~0.03 m of center or clearly over interior,
   lower vertically with step_limit_m=0.05 — only nudge +-0.02-0.04 m if near an edge), then
   servo_to down to target_z + 0.04 m (or +0.08-0.12 m if tall side-held). As soon as that vertical
   servo_to returns reached=true (not blocked), release IMMEDIATELY via act gripper=0.0 without
   calling observe() again in between; only observe before opening if stopped by
   blocked_while_lowering_held. Check the post-release images and status. If unsuccessful, retract
   vertically with jaws open to let the object settle, check status again and recover if necessary."""


_SKILL_CARDS: dict[str, dict[str, Any]] = {
    "low_or_hollow": {
        "skill": "low_or_hollow_top_grasp",
        "when": "height_span_m < 0.10",
        "steps": [
            "Keep top-down wrist (tilt_deg ~ 0, omit delta_quat). If contact_xyz is supplied, "
            "hover 0.10 m above it then descend to contact_xyz exactly. It includes the rim offset.",
            "Otherwise hover first to (target_x, target_y, geom_hint.pinch_z + 0.10) so lateral travel stays "
            "above the object, observe + read_depth in robot0_eye_in_hand, then descend vertically to "
            "(target_x, target_y + 0.03 if concave_rim else target_y, geom_hint.pinch_z).",
            "Call grasp_and_verify(); servo_to straight UP to ee_z_above_floor_m ~ 0.15-0.22 m "
            "(DO NOT lift to 0.48 m), carry to saved_targets[].place_ee_xy (else target_xy), "
            "observe once overhead (if held object looks edge-shifted vs target center, nudge XY "
            "before lowering), lower to target_z+0.04 m, open.",
        ],
    },
    "tall_side": {
        "skill": "tall_side_grasp",
        "when": "height_span_m >= 0.10",
        "steps": [
            "Rotate BEFORE descending: 2 pitch-Y delta_quat acts ([0.987,0,-0.16,0], gripper=0.0 each) "
            "to tilt_deg 30-38 (NEVER >42, prevents rear reach limit; -Y pitches jaws & eye-in-hand +X).",
            "2-stage side entry from -X moving +X directly at geom_hint.mid_z "
            "(NEVER add +0.10 m hover above mid_z): first servo_to (target_x - 0.055, target_y, "
            "geom_hint.mid_z, max_acts=12, step_limit_m=0.05); verify z reached near mid_z BEFORE "
            "advancing +X in stage 2 (if still above mid_z, finish lowering at target_x - 0.055 first), "
            "then servo_to (target_x, target_y, geom_hint.mid_z, max_acts=6, step_limit_m=0.04).",
            "Call grasp_and_verify(), then servo_to straight UP (same X,Y, step_limit_m=0.05) to "
            "state_notes.carry_world_z; once >= min_carry_z_above_floor_m, carry directly to "
            "destination XY (max_acts=12..14, step_limit_m=carry_step_limit_m: 0.05 if < 0.70), "
            "observe overhead, lower (step_limit_m=0.05) to surface_top_z + 0.08 m, and once reached=true "
            "release immediately via act gripper=0.0 (only re-observe if blocked_while_lowering_held).",
        ],
    },
}

_DRIVER_TOOL_SCHEMAS: list[dict[str, Any]] = [
    {
        "type": "function",
        "function": {
            "name": "servo_to",
            "description": (
                "Closed-loop driver macro: drive the gripper toward world (x, y, z) over "
                "1..14 bounded act steps, stopping early on arrival, collision_or_blocked, "
                "or gripper slip. A settling rim grip may use one step for a vertical depth check."
            ),
            "parameters": {
                "type": "object",
                "properties": {
                    "x": {"type": "number"},
                    "y": {"type": "number"},
                    "z": {"type": "number"},
                    "max_acts": {"type": "integer", "minimum": 1, "maximum": 14},
                    "step_limit_m": {
                        "type": "number",
                        "minimum": 0.01,
                        "maximum": 0.05,
                        "description": (
                            "Default 0.05 for travel, lifts, lowering, and solid carries "
                            "(gripper_ratio<0.70); <=0.04 if ratio 0.70..0.88; <=0.025 only for "
                            "tiny <=0.04 m nudges."
                        ),
                    },
                },
                "required": ["x", "y", "z"],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "grasp_and_verify",
            "description": (
                "Closed-loop driver macro: close gripper=1.0 for 2..4 acts until settled, "
                "then lift gently to verify hold ('held' vs 'missed_empty')."
            ),
            "parameters": {
                "type": "object",
                "properties": {
                    "close_acts": {"type": "integer", "minimum": 1, "maximum": 4},
                    "lift_m": {"type": "number", "minimum": 0.01, "maximum": 0.04},
                },
            },
        },
    },
]


def _tool_schemas(tool_list: Any, *, macros: bool = True, grounding: bool = True) -> list[dict[str, Any]]:
    """Build OpenAI function schemas from the server's MCP tool list."""
    schemas = []
    names: set[str] = set()
    for t in getattr(tool_list, "tools", []) or []:
        names.add(t.name)
        schemas.append(
            {
                "type": "function",
                "function": {
                    "name": t.name,
                    "description": t.description or "",
                    "parameters": getattr(t, "inputSchema", None)
                    or {"type": "object", "properties": {}},
                },
            }
        )
    for schema in schemas:
        fn = schema["function"]
        if grounding and fn["name"] == "read_depth":
            params = fn["parameters"]
            if macros:
                params = {**params, "required": [k for k in params.get("required", []) if k != "region"],
                          "properties": {**params.get("properties", {}), "candidate": {
                              "type": "string",
                              "description": "Letter on the current birdview crop sheet instead of region",
                          }}}
            fn["parameters"] = {**params, "properties": {
                **params.get("properties", {}),
                "label": {"type": "string", "description": "Visual hypothesis, reuse across views"},
                "intent": {"type": "string", "enum": ["transport", "push", "pull"],
                           "description": "Set only when designating a new source before interaction"},
                "arm": {"type": "string", "description": "Arm to check, required on multi-arm profiles"},
            }}
    if macros and "act" in names:
        schemas.extend(_DRIVER_TOOL_SCHEMAS)
        if grounding and "read_depth" in names:
            schemas.append(
                {
                    "type": "function",
                    "function": {
                        "name": "prepare_transfer",
                        "description": "Survey the scene. The grasp suggestion is advisory.",
                        "parameters": {
                            "type": "object",
                            "properties": {
                                "grasp": {
                                    "type": "string",
                                    "enum": ["side", "top", "manual"],
                                    "description": "Side for tall items, top for low items.",
                                },
                                "inspect_thin": {
                                    "type": "boolean",
                                    "description": "Request a wrist label view for a flat thin target.",
                                },
                                "inclined": {
                                    "type": "boolean",
                                    "description": "Is the intended support slanted?",
                                },
                            },
                            "required": ["grasp", "inclined"],
                        },
                    },
                }
            )
            schemas.append(
                {
                    "type": "function",
                    "function": {
                        "name": "survey",
                        "description": "Move the empty hand up and aside once if it hides the source.",
                        "parameters": {
                            "type": "object",
                            "properties": {
                                "direction": {
                                    "type": "string",
                                    "enum": ["+Y", "-Y"],
                                    "description": "Choose clear side. Default +Y.",
                                }
                            },
                        },
                    },
                }
            )
            schemas.append(
                {
                    "type": "function",
                    "function": {
                        "name": "transfer",
                        "description": "Pick and place by birdview letters. Call alone.",
                        "parameters": {
                            "type": "object",
                            "properties": {
                                "source": {"type": "string"},
                                "cue": {"type": "string", "description": "Visible distinguishing evidence"},
                                "alternative": {
                                    "type": "string", "description": "Closest rival source letter"
                                },
                                "contrast": {"type": "string", "description": "Alternative cue"},
                                "support_cue": {
                                    "type": "string",
                                    "description": "After stack inspection, describe the visible support",
                                },
                                "uncertain": {"type": "boolean", "description": "Inspect before grasp"},
                                "destination": {"type": "string"},
                                "inclined": {
                                    "type": "boolean",
                                    "description": "Allow placement on a visibly inclined surface",
                                },
                                "between": {
                                    "type": "array",
                                    "items": {"type": "string"},
                                    "minItems": 2,
                                    "maxItems": 2,
                                    "description": "Letters bracketing the requested source",
                                },
                            },
                            "required": ["source", "destination"],
                        },
                    },
                }
            )
    return schemas


def _strip_b64(feedback: dict[str, Any]) -> dict[str, Any]:
    out = dict(feedback)
    obs = dict(out.get("observation") or {})
    obs.pop("cameras_b64", None)
    out["observation"] = obs
    return out


def _annotate_rgb_b64(name: str, b64: str, *, overview=False, compact_wrists=False) -> str:
    """Overlay a subtle 64 px coordinate grid (and wrist crosshair) on RGB frames."""
    if name.endswith("_depth"):
        return b64
    try:
        raw = base64.b64decode(b64)
        img = Image.open(io.BytesIO(raw)).convert("RGBA")
    except (ValueError, OSError):
        return b64
    w, h = img.size
    overlay = Image.new("RGBA", (w, h), (0, 0, 0, 0))
    draw = ImageDraw.Draw(overlay)
    grid_color = (255, 255, 255, 72)
    minor_color = (255, 255, 255, 36)
    tick_color = (255, 255, 255, 130)
    for pos in range(32, max(w, h), 32):
        is_major = pos % 64 == 0
        if pos < w:
            if is_major:
                draw.line([(pos, 0), (pos, h - 1)], fill=grid_color, width=1)
                label = str(pos)
                draw.rectangle([(pos + 1, 1), (pos + 21, 11)], fill=(0, 0, 0, 145))
                draw.text((pos + 2, 1), label, fill=(255, 255, 255, 225))
            else:
                draw.line([(pos, 0), (pos, h - 1)], fill=minor_color, width=1)
                draw.line([(pos, 0), (pos, 4)], fill=tick_color, width=1)
                draw.rectangle([(pos + 1, 1), (pos + 21, 10)], fill=(0, 0, 0, 95))
                draw.text((pos + 2, 0), str(pos), fill=(255, 255, 255, 180))
        if pos < h:
            if is_major:
                draw.line([(0, pos), (w - 1, pos)], fill=grid_color, width=1)
                label = str(pos)
                draw.rectangle([(1, pos + 1), (21, pos + 11)], fill=(0, 0, 0, 145))
                draw.text((2, pos + 1), label, fill=(255, 255, 255, 225))
            else:
                draw.line([(0, pos), (w - 1, pos)], fill=minor_color, width=1)
                draw.line([(0, pos), (4, pos)], fill=tick_color, width=1)
                draw.rectangle([(1, pos + 1), (21, pos + 10)], fill=(0, 0, 0, 95))
                draw.text((2, pos), str(pos), fill=(255, 255, 255, 180))
    if name == "birdview":
        for bx, by, tag in ((max(28, w - 58), 14, "REAR -X"), (max(28, w - 62), max(0, h - 12), "FRONT +X")):
            box = [(bx - 2, by - 1), (min(w - 1, bx + 54), min(h - 1, by + 10))]
            draw.rectangle(box, fill=(0, 0, 0, 150))
            draw.text((bx, by - 1), tag, fill=(255, 220, 120, 235))
    elif name == "robot0_eye_in_hand":
        cx, cy = w // 2, h // 2
        cross = (0, 255, 160, 200)
        draw.line([(cx - 14, cy), (cx - 4, cy)], fill=cross, width=2)
        draw.line([(cx + 4, cy), (cx + 14, cy)], fill=cross, width=2)
        draw.line([(cx, cy - 14), (cx, cy - 4)], fill=cross, width=2)
        draw.line([(cx, cy + 4), (cx, cy + 14)], fill=cross, width=2)
    out = Image.alpha_composite(img, overlay).convert("RGB")
    if overview and (compact_wrists or "eye_in_hand" not in name):
        out.thumbnail((256, 256), Image.Resampling.LANCZOS)
    buf = io.BytesIO()
    out.save(buf, format="PNG")
    return base64.b64encode(buf.getvalue()).decode("ascii")


def _observe_user_content(
    meta: dict[str, Any], images_b64: dict[str, str], *, overview=False, compact_wrists=False
) -> list[dict[str, Any]]:
    content: list[dict[str, Any]] = [
        {"type": "text", "text": "observation: " + json.dumps(meta, ensure_ascii=False)}
    ]
    for name, b64 in images_b64.items():
        if name.endswith("_depth"):
            continue
        annotated = _annotate_rgb_b64(name, b64, overview=overview, compact_wrists=compact_wrists)
        content.append({"type": "text", "text": f"camera: {name}"})
        content.append(
            {"type": "image_url", "image_url": {"url": f"data:image/png;base64,{annotated}"}}
        )
    return content


def _wire_model(model: str) -> str:
    """Apply the optional provider prefix (PAI_LLM_PROVIDER_PREFIX)."""
    prefix = os.environ.get("PAI_LLM_PROVIDER_PREFIX", "")
    if model and "/" not in model and prefix:
        return f"{prefix}/{model}"
    return model


def _request_headers(model: str, api_key: str) -> dict[str, str]:
    headers = {"Authorization": f"Bearer {api_key}"}
    # OpenCode Go routing hint: required for subscription-billed requests
    if model.startswith("opencode-go/"):
        headers["x-opencode-session"] = uuid.uuid4().hex
    return headers


def _build_chat_payload(
    wire_model: str,
    base_url: str,
    messages: list[dict[str, Any]],
    tool_schemas: list[dict[str, Any]],
    max_tokens: int | None = None,
) -> dict[str, Any]:
    tok_lim = max_tokens or int(os.environ.get("PAI_LLM_MAX_TOKENS", "4096"))
    payload: dict[str, Any] = {
        "model": wire_model,
        "messages": messages,
        "tools": tool_schemas,
        "tool_choice": "auto",
    }
    is_openai = "api.openai.com" in base_url.lower() or wire_model.startswith(
        ("gpt-4o", "gpt-4.1", "gpt-5", "gpt-6", "o1", "o3", "o4")
    )
    if is_openai:
        payload["max_completion_tokens"] = tok_lim
    else:
        payload["max_tokens"] = tok_lim
    if wire_model == "gpt-6-luna":
        # Chat Completions supports Luna function calls only without reasoning.
        payload["reasoning_effort"] = "none"
    elif not wire_model.startswith(("o1", "o3", "o4", "gpt-5", "gpt-6")):
        payload["temperature"] = 0.2
    return payload


def _sol_payload(model, messages, tools, limit, *, effort="low"):
    """Translate only the driver's bounded history, without server-side state."""
    items = []
    for msg in messages:
        content = msg.get("content")
        if msg["role"] == "tool":
            items.append({"type": "function_call_output", "call_id": msg["tool_call_id"], "output": content})
            continue
        if isinstance(content, list):
            content = [
                {"type": "input_image", "image_url": part["image_url"]["url"]}
                if part["type"] == "image_url"
                else {"type": "input_text", "text": part["text"]}
                for part in content
            ]
        if content:
            items.append({"role": msg["role"], "content": content})
        for call in msg.get("tool_calls") or []:
            items.append({"type": "function_call", "call_id": call["id"], **call["function"]})
    return {
        "model": model,
        "input": items,
        "store": False,
        "reasoning": {"effort": effort},
        "max_output_tokens": limit or int(os.environ.get("PAI_LLM_MAX_TOKENS", "4096")),
        "tools": [{"type": "function", **tool["function"], "strict": False} for tool in tools],
    }


def _sol_reply(data):
    """Expose completed calls and billed usage in the driver's common format."""
    usage = data.get("usage") or {}
    calls, text = [], []
    for item in data.get("output", []):
        if item["type"] == "function_call" and data.get("status") == "completed":
            calls.append(
                {
                    "type": "function",
                    "id": item["call_id"],
                    "function": {"name": item["name"], "arguments": item["arguments"]},
                }
            )
        elif item["type"] == "message":
            text.extend(p["text"] for p in item["content"] if p["type"] == "output_text")
    return {
        "choices": [{"message": {"tool_calls": calls, "content": "".join(text)}}],
        "usage": {
            "prompt_tokens": usage.get("input_tokens"),
            **({"prompt_tokens_details": usage["input_tokens_details"]}
               if usage.get("input_tokens_details") else {}),
            "completion_tokens": usage.get("output_tokens"),
            "total_tokens": usage.get("total_tokens"),
        }
        if usage.get("output_tokens") is not None
        else {},
    }


class ChatRejected(RuntimeError):
    """Keep a failed request diagnosable without copying a provider response into a run."""

    def __init__(self, response):
        super().__init__(f"chat failed (status {response.status_code})")
        self.details = {}
        try:
            body = response.json()
        except ValueError:
            return
        error = body.get("error") if isinstance(body, dict) else None
        if not isinstance(error, dict):
            return
        # Fields outside this vocabulary can contain input, credentials or gateway HTML.
        for key in ("code", "type"):
            value = error.get(key)
            if isinstance(value, str) and value in {
                "invalid_request_error", "invalid_value", "invalid_type", "invalid_image",
                "unsupported_parameter", "unsupported_value", "context_length_exceeded",
                "invalid_tool_calls", "invalid_function_parameters", "invalid_json_schema",
                "invalid_prompt", "content_filter", "rate_limit_exceeded", "server_error",
            }:
                self.details[key] = value
        field = error.get("param")
        if isinstance(field, str) and re.fullmatch(
            r"(?:messages|input|tools|max_completion_tokens|max_tokens|model|reasoning_effort)"
            r"(?:\[\d{1,4}\]|\.(?:content|function|arguments|name|tool_calls|tool_call_id|image_url|url|"
            r"parameters|type|properties|id)){0,10}", field
        ):
            self.details["param"] = field


async def _chat(
    client: httpx.AsyncClient,
    base_url: str,
    model: str,
    api_key: str,
    messages: list[dict[str, Any]],
    tool_schemas: list[dict[str, Any]],
    max_tokens: int | None = None,
    planning: bool = False,
) -> dict[str, Any]:
    url = base_url.rstrip("/")
    if not url.endswith("/chat/completions"):
        url += "/chat/completions"
    wire = _wire_model(model)
    if planning and (wire != "gpt-6-luna" or tool_schemas
                     or any(not isinstance(m.get("content"), str) for m in messages)):
        raise ValueError("The Luna planner requires text-only input without tools")
    responses = planning or wire == "gpt-6.1-sol"
    if responses:
        url = base_url.rstrip("/").removesuffix("/chat/completions").removesuffix("/responses")
        url += "/responses"
    resp = await client.post(
        url,
        headers=_request_headers(wire, api_key),
        json=_sol_payload(wire, messages, tool_schemas, max_tokens, effort="xhigh" if planning else "low")
        if responses
        else _build_chat_payload(wire, base_url, messages, tool_schemas, max_tokens=max_tokens),
        timeout=300.0,
    )
    if resp.status_code != 200:
        raise ChatRejected(resp)
    try:
        data = resp.json()
        if planning and data.get("status") != "completed":
            return {"choices": [], "usage": _sol_reply(data)["usage"]}
        return _sol_reply(data) if responses else data
    except ValueError as exc:
        raise RuntimeError(
            f"gateway returned non-JSON (status {resp.status_code}): {resp.text[:300]}"
        ) from exc


def _tool_calls(choice: dict[str, Any]) -> list[dict[str, Any]]:
    msg = choice.get("message") or {}
    calls = msg.get("tool_calls") or []
    return [c for c in calls if c.get("function", {}).get("name")]


# -- tool dispatch (v1.2, D-021) ---------------------------------------------
# Module-level handler map so the dispatch is testable without a network.
# Regression guard rationale: in v1.1 the inline `else: status` fallback
# silently answered read_depth calls with session status JSON — attempt 11's
# six depth queries never reached the harness. The map + strict unknown-tool
# path make that class of bug impossible to reintroduce silently.


def _compact_tool_content(raw: Any) -> Any:
    """Shrink old tool JSON payloads while keeping essential pose/outcome facts."""
    if not isinstance(raw, str) or len(raw) < 160:
        return raw
    try:
        d = json.loads(raw)
    except ValueError:
        return raw
    if not isinstance(d, dict):
        return raw
    if "arms" in d and ("observation" in d or "outcome" in d):
        compact: dict[str, Any] = {
            "step": d.get("step"),
            "outcome": d.get("outcome"),
            "arms": {
                k: {
                    fk: (v or {}).get(fk)
                    for fk in ("ee_pos", "ee_z_above_floor_m", "gripper_ratio")
                    if (v or {}).get(fk) is not None
                }
                for k, v in (d.get("arms") or {}).items()
            },
        }
        if d.get("reason") is not None:
            compact["reason"] = d["reason"]
        return json.dumps(compact, ensure_ascii=False)
    if "camera" in d and ("points" in d or "center_3d" in d or "closest_3d" in d):
        compact = {
            k: v
            for k, v in d.items()
            if k not in ("points", "budgets", "camera_pose", "region", "z_summary")
        }
        return json.dumps(compact, ensure_ascii=False)
    if "active" in d and ("handshake" in d or "driver_memory" in d):
        compact = {
            k: v for k, v in d.items() if k not in ("handshake", "driver_memory")
        }
        return json.dumps(compact, ensure_ascii=False)
    return raw


def prune_image_history(
    messages: list[dict[str, Any]],
    max_recent_obs: int = 1,
    max_recent_tools: int = 2,
    max_recent_assistant: int = 4,
) -> list[dict[str, Any]]:
    """Bound context growth without losing state:
    1. Keep the initial visual observation (trimmed to birdview) and the last
       `max_recent_obs` visual observations; strip image_url blocks from older ones.
    2. Keep the last `max_recent_tools` tool responses in full; compact older
       act/depth/status tool JSON payloads.
    3. Keep the last `max_recent_assistant` assistant messages in full; trim long
       reasoning text on older assistant turns while preserving tool_calls.
    """
    if max_recent_obs < 1:
        max_recent_obs = 1
    if max_recent_tools < 1:
        max_recent_tools = 1
    if max_recent_assistant < 1:
        max_recent_assistant = 1
    vis_indices = [
        i
        for i, m in enumerate(messages)
        if m.get("role") == "user"
        and isinstance(m.get("content"), list)
        and any(isinstance(b, dict) and b.get("type") == "image_url" for b in m["content"])
    ]
    # Region details supplement the latest observation rather than evicting it.
    details = [i for i in vis_indices if any(
        block.get("type") == "text" and block.get("text", "").startswith("Detail from ")
        for block in messages[i]["content"] if isinstance(block, dict)
    )]
    vis_indices = [i for i in vis_indices if i not in details]
    keep_vis = (
        set(vis_indices)
        if len(vis_indices) <= 1 + max_recent_obs
        else {vis_indices[0], *vis_indices[-max_recent_obs:]}
    )
    if vis_indices:
        keep_vis.update(i for i in details[-2:] if i > vis_indices[-1])
    vis_indices = sorted(vis_indices + details)
    tool_indices = [i for i, m in enumerate(messages) if m.get("role") == "tool"]
    keep_tools = set(tool_indices[-max_recent_tools:])
    asst_indices = [i for i, m in enumerate(messages) if m.get("role") == "assistant"]
    keep_asst = set(asst_indices[-max_recent_assistant:])

    out: list[dict[str, Any]] = []
    for i, m in enumerate(messages):
        if i in vis_indices and i == vis_indices[0] and len(vis_indices) > 1:
            items = m["content"]
            has_birdview = any(
                isinstance(b, dict) and b.get("text") == "camera: birdview" for b in items
            )
            if has_birdview:
                kept_boot: list[dict[str, Any]] = []
                j = 0
                while j < len(items):
                    block = items[j]
                    if (
                        isinstance(block, dict)
                        and block.get("type") == "text"
                        and str(block.get("text", "")).startswith("camera: ")
                        and j + 1 < len(items)
                        and isinstance(items[j + 1], dict)
                        and items[j + 1].get("type") == "image_url"
                    ):
                        if block.get("text") == "camera: birdview":
                            kept_boot.extend([block, items[j + 1]])
                        j += 2
                        continue
                    kept_boot.append(block)
                    j += 1
                out.append({**m, "content": kept_boot})
                continue
        if i in vis_indices and i not in keep_vis:
            kept_blocks: list[dict[str, Any]] = []
            items = m["content"]
            for j, block in enumerate(items):
                if not isinstance(block, dict):
                    continue
                if block.get("type") == "image_url":
                    continue
                if (
                    block.get("type") == "text"
                    and str(block.get("text", "")).startswith("camera: ")
                    and j + 1 < len(items)
                    and isinstance(items[j + 1], dict)
                    and items[j + 1].get("type") == "image_url"
                ):
                    continue
                kept_blocks.append(block)
            kept_blocks.append(
                {
                    "type": "text",
                    "text": "[earlier camera images omitted; proprioception retained above]",
                }
            )
            out.append({**m, "content": kept_blocks})
        elif i in tool_indices and i not in keep_tools:
            out.append({**m, "content": _compact_tool_content(m.get("content"))})
        elif (
            i in asst_indices
            and i not in keep_asst
            and isinstance(m.get("content"), str)
            and len(m["content"]) > 120
        ):
            out.append({**m, "content": m["content"][:120].rstrip() + "…"})
        else:
            out.append(m)
    return out


@dataclass
class _DriverContext:
    """Mutable state shared by the tool handlers."""

    session: Any  # mcp ClientSession
    messages: list[dict[str, Any]]
    log: Callable[[dict[str, Any]], None]
    tool_names: tuple[str, ...] = ()
    direct_control: bool = False
    assisted: bool = True
    landmarks: dict = field(default_factory=dict)
    points: dict = field(default_factory=dict)
    bind_landmark: bool = False
    binding: str | None = None
    hybrid: bool = False
    paired_points: dict = field(default_factory=dict)
    repeat_count: int = 0
    last_command: tuple | None = None
    closed_at: dict = field(default_factory=dict)
    empty_hands: set[str] = field(default_factory=set)
    last_targets: dict = field(default_factory=dict)
    wrist_references: list | None = None
    relation_depth: dict = field(default_factory=dict)
    selection: str = ""
    motion_memory: list = field(default_factory=list)
    precision_feedback: dict = field(default_factory=dict)
    motion: model_planned.MotionEvidence = field(default_factory=model_planned.MotionEvidence)
    adaptive: adaptive.State | None = None
    turns: int = 0
    actions: int = 0
    grounding: Grounding = field(default_factory=Grounding)
    effect: EffectCheck = field(default_factory=EffectCheck)
    recovery: Recovery = field(default_factory=Recovery)
    current_quat: list[float] | None = None
    phase_actions: Counter = field(default_factory=Counter)
    phase_tokens: Counter = field(default_factory=Counter)
    phase_turns: Counter = field(default_factory=Counter)
    rejected: int = 0
    # Rolling echo of the model's OWN recent findings (D-039): depth reads,
    # action outcomes, and last close, injected into act/status results.
    depth_history: list[dict[str, Any]] = field(default_factory=list)
    action_history: list[dict[str, Any]] = field(default_factory=list)
    saved_targets: list[dict[str, Any]] = field(default_factory=list)
    failed_closes: list[dict[str, Any]] = field(default_factory=list)
    current_ee_pos: list[float] | None = None
    current_tilt_deg: float = 0.0
    current_floor_z: float | None = None
    current_gripper_ratio: float | None = None
    jaw_travel: float | None = None
    paired_regions: dict = field(default_factory=dict)
    observed_arms: dict = field(default_factory=dict)
    candidate_centers: dict = field(default_factory=dict)
    last_close: dict[str, Any] | None = None
    holding_likely: bool = False
    last_act_observation: dict[str, Any] = field(default_factory=dict)
    held_center_offset_xy: list[float] | None = None
    grasped_target_id: str | None = None
    precondition_warning: str | None = None
    consecutive_depth_calls: int = 0
    _seen_depth_key: str = ""
    _target_counter: int = 0
    visual_regions: dict = field(default_factory=dict)
    requires_between: bool = False
    requires_container: bool = False
    surveyed: bool = False
    grasp_plan: str = ""
    inclined: bool = False
    measured_candidates: dict = field(default_factory=dict)
    visibility: dict = field(default_factory=dict)
    front_pixels: dict = field(default_factory=dict)
    context_pixels: dict = field(default_factory=dict)
    inspected_rim: tuple | None = None

    def clear_hold(self) -> None:
        self.holding_likely = False
        self.held_center_offset_xy = None
        self.grasped_target_id = None

    def required_tall_clearance(self) -> float:
        other = [t for t in self.saved_targets if t.get("id") != self.grasped_target_id]
        if self.current_floor_z is not None and other:
            dest_above = max(float(t["world_xyz"][2]) - self.current_floor_z for t in other)
            return round(max(0.34, min(0.46, dest_above + 0.16)), 3)
        return 0.45

    def update_held_offset(self, ee_pos: Any, tilt_deg: float = 0.0) -> None:
        if not self.holding_likely or not isinstance(ee_pos, list) or len(ee_pos) != 3:
            self.held_center_offset_xy = None
            self.grasped_target_id = None
            return
        if self.grasped_target_id is not None:
            return
        gx, gy = float(ee_pos[0]), float(ee_pos[1])
        best_d2 = 0.08 * 0.08
        best_off: list[float] | None = None
        best_id: str | None = None
        for t in self.saved_targets:
            ox = float(t["world_xyz"][0]) - gx
            oy = float(t["world_xyz"][1]) - gy
            d2 = ox * ox + oy * oy
            if d2 < best_d2:
                best_d2 = d2
                best_off = [round(ox, 4), round(oy, 4)]
                best_id = t.get("id")
        self.grasped_target_id = best_id
        # Side-tilted grasps grip symmetrically around target_y; only compensate XY offsets
        # for top-down grasps (e.g. hollow bowl rims pinched off-center).
        if (
            tilt_deg <= 20.0
            and best_off
            and (best_off[0] ** 2 + best_off[1] ** 2) >= 0.015 * 0.015
        ):
            self.held_center_offset_xy = [
                round(max(-0.035, min(0.035, best_off[0])), 4),
                round(max(-0.035, min(0.035, best_off[1])), 4),
            ]

    def note_depth(
        self,
        turn: int,
        camera: str,
        center: Any,
        closest: Any,
        rel: Any,
        on_robot: dict[str, Any] | None = None,
        anchor: Any = None,
        concave_rim: bool = False,
        tall: bool = False,
        label: str | None = None,
        contact: list | None = None,
    ) -> None:
        key = json.dumps({"c": camera, "p": center, "label": label}, sort_keys=True)
        if key == self._seen_depth_key:
            return  # identical re-read: do not grow the history
        self._seen_depth_key = key
        entry: dict[str, Any] = {
            "turn": turn,
            "camera": camera,
            "center_3d": center,
            "closest_3d": closest,
        }
        if isinstance(rel, Mapping) and (
            rel.get("center_3d_rel_ee") is not None or rel.get("closest_3d_rel_ee") is not None
        ):
            entry["rel_ee"] = {
                k: rel.get(k)
                for k in ("center_3d_rel_ee", "closest_3d_rel_ee")
                if rel.get(k) is not None
            }
        if on_robot:
            entry["on_robot"] = on_robot
        self.depth_history.append(entry)
        del self.depth_history[:-4]

        on_arm = bool(
            on_robot and (on_robot.get("center_on_robot") or on_robot.get("closest_on_robot"))
        )
        pt = (
            anchor
            if (isinstance(anchor, list) and len(anchor) == 3)
            else closest
            if (isinstance(closest, list) and len(closest) == 3)
            else center
        )
        above_robot_overhead = (
            camera == "birdview"
            and self.current_ee_pos is not None
            and isinstance(pt, list)
            and len(pt) == 3
            and float(pt[2]) > self.current_ee_pos[2] + 0.08
        )
        void_cutoff = (self.current_floor_z - 0.15) if self.current_floor_z is not None else -0.50
        invalid_void = isinstance(pt, list) and len(pt) == 3 and float(pt[2]) < void_cutoff
        skip_hold_eye_in_hand = bool(
            self.holding_likely
            and camera == "robot0_eye_in_hand"
            and any(t.get("id") != self.grasped_target_id for t in self.saved_targets)
        )
        if (
            not on_arm
            and not above_robot_overhead
            and not invalid_void
            and not skip_hold_eye_in_hand
            and isinstance(pt, list)
            and len(pt) == 3
        ):
            xyz = [round(float(v), 4) for v in pt]
            matched = False
            for t in self.saved_targets:
                if label and t.get("label") and t["label"] != label:
                    continue
                dx = xyz[0] - t["world_xyz"][0]
                dy = xyz[1] - t["world_xyz"][1]
                if dx * dx + dy * dy < 0.055 * 0.055:
                    if not self.holding_likely:
                        if contact:
                            t["contact_xyz"] = contact
                        elif t.get("contact_xyz"):
                            t.pop("contact_xyz")
                        if label:
                            t["label"] = label
                        t["world_xyz"] = xyz
                        t["camera"] = camera
                        t["turn"] = turn
                        if concave_rim:
                            t["concave_rim"] = True
                        if tall:
                            t["tall"] = True
                    matched = True
                    break
            if not matched:
                self._target_counter += 1
                entry_t: dict[str, Any] = {
                    "id": f"t{self._target_counter}",
                    **({"label": label} if label else {}),
                    **({"contact_xyz": contact} if contact else {}),
                    "turn": turn,
                    "camera": camera,
                    "world_xyz": xyz,
                }
                if concave_rim:
                    entry_t["concave_rim"] = True
                if tall:
                    entry_t["tall"] = True
                self.saved_targets.append(entry_t)
                del self.saved_targets[:-6]

    def note_action(self, turn: int, args: dict[str, Any], feedback: dict[str, Any]) -> None:
        arm_cmd = (args.get("arms") or {}).get("robot0") or {}
        arm_fb = (feedback.get("arms") or {}).get("robot0") or {}
        obs_proprio = ((feedback.get("observation") or {}).get("proprio")) or {}
        entry: dict[str, Any] = {
            "turn": turn,
            "outcome": feedback.get("outcome"),
            "delta_pos": arm_cmd.get("delta_pos"),
            "gripper": arm_cmd.get("gripper"),
            "ee_pos": arm_fb.get("ee_pos"),
            "gripper_ratio": arm_fb.get("gripper_ratio"),
        }
        obs_arm = ((obs_proprio.get("arms") or {}).get("robot0")) or {}
        if obs_arm.get("ee_z_above_floor_m") is not None:
            entry["ee_z_above_floor_m"] = obs_arm["ee_z_above_floor_m"]
        ee_fb = arm_fb.get("ee_pos")
        if isinstance(ee_fb, list) and len(ee_fb) == 3:
            self.current_ee_pos = [float(v) for v in ee_fb]
        touching = obs_proprio.get("touching") or feedback.get("touching")
        if touching:
            entry["touching_n"] = len(touching)
        self.action_history.append(entry)
        del self.action_history[:-6]

    def state_notes(self) -> dict[str, Any]:
        if self.direct_control:
            return {}
        notes: dict[str, Any] = {}
        if self.effect.intent:
            notes["effect"] = self.effect.summary()
        if self.saved_targets:
            saved = []
            for t in self.saved_targets[-6:]:
                item: dict[str, Any] = {
                    "id": t["id"],
                    "camera": t["camera"],
                    "world_xyz": t["world_xyz"],
                }
                if t.get("contact_xyz") and not self.holding_likely:
                    item["contact_xyz"] = t["contact_xyz"]
                if t.get("label"):
                    item["label"] = t["label"]
                if t.get("concave_rim"):
                    item["concave_rim"] = True
                if self.current_ee_pos and len(self.current_ee_pos) == 3:
                    rel = [
                        round(t["world_xyz"][k] - self.current_ee_pos[k], 4) for k in range(3)
                    ]
                    item["rel_ee"] = rel
                    item["dist_xy_m"] = round((rel[0] * rel[0] + rel[1] * rel[1]) ** 0.5, 4)
                if (
                    self.holding_likely
                    and self.held_center_offset_xy is not None
                    and t.get("id") != self.grasped_target_id
                ):
                    item["place_ee_xy"] = [
                        round(t["world_xyz"][0] - self.held_center_offset_xy[0], 4),
                        round(t["world_xyz"][1] - self.held_center_offset_xy[1], 4),
                    ]
                saved.append(item)
            notes["saved_targets"] = saved
        if self.holding_likely and self.held_center_offset_xy is not None:
            notes["held_object_center_offset_xy"] = self.held_center_offset_xy
        if self.failed_closes:
            notes["failed_closes"] = self.failed_closes[-3:]
        if self.depth_history:
            notes["recent_depth_reads"] = self.depth_history[-4:]
        if self.action_history:
            notes["recent_actions"] = self.action_history[-4:]
        if self.last_close is not None:
            notes["last_close"] = self.last_close
        if self.holding_likely:
            notes["holding_likely"] = True
            if self.current_gripper_ratio is not None:
                r = self.current_gripper_ratio
                notes["carry_step_limit_m"] = 0.05 if r < 0.70 else (0.04 if r < 0.88 else 0.03)
            over_dest = any(
                isinstance(t.get("dist_xy_m"), (int, float)) and t["dist_xy_m"] <= 0.045
                for t in notes.get("saved_targets") or []
                if t.get("id") != self.grasped_target_id
            )
            if self.current_tilt_deg > 20.0 and not over_dest:
                req_z = self.required_tall_clearance()
                notes["min_carry_z_above_floor_m"] = req_z
                if self.current_floor_z is not None:
                    notes["carry_world_z"] = round(self.current_floor_z + req_z + 0.035, 3)
        if self.precondition_warning:
            notes["precondition_warning"] = self.precondition_warning
        return notes


Handler = Callable[[_DriverContext, str, dict[str, Any]], Awaitable[bool]]


def observe_images_b64(result: Any, meta: dict[str, Any]) -> dict[str, str]:
    """Extract camera images from an MCP observe result (D-023).

    The MCP server sends images as ImageContent blocks (same base64 PNGs the
    session rendered) and the meta JSON separately as text. The blocks carry
    no camera name, so images are matched to names by position: both
    `payload["cameras_b64"]` and `meta["cameras"]` derive from the same
    observation dict in the same iteration order (verified by the e2e test).
    This extraction is the driver's ONLY image path — the v1.2-and-earlier
    handler dropped these blocks silently, so the model never received a
    single image across attempts 1-13 (D-023).
    """
    blocks = getattr(result, "content", None) or []
    image_blocks = [b for b in blocks if getattr(b, "type", None) == "image"]
    cameras = (meta.get("cameras") or {}) if isinstance(meta, dict) else {}
    names = list(cameras.keys()) if isinstance(cameras, dict) else [str(c) for c in cameras]
    images: dict[str, str] = {}
    for i, block in enumerate(image_blocks):
        data = getattr(block, "data", None)
        name = names[i] if i < len(names) else f"image_{i}"
        if data:
            images[name] = data
    return images


def _public_feedback(data):
    """Keep simulator-only labels in recordings, outside the policy context."""
    if isinstance(data, dict):
        return {k: _public_feedback(v) for k, v in data.items()
                if k not in {"other", "center_geom", "closest_geom", "scene_gt", "task_name"}}
    if isinstance(data, list):
        return [_public_feedback(v) for v in data]
    return data


def _indexed_observation(ctx, meta, images):
    if ctx.adaptive:
        if ctx.adaptive.agent_led:
            return agent.observation(ctx, meta, images)
        return adaptive.observation(ctx, meta, images, _observe_user_content)
    if "coordinated_transfer" in ctx.tool_names:
        ctx.observed_arms = dict((meta.get("proprio") or {}).get("arms") or {})
        ctx.paired_regions, panels = coordinated.index_views(images, ctx.observed_arms)
        if panels:
            front = {"agentview": images["agentview"]} if "agentview" in images else {}
            blocks = _observe_user_content(meta, front)
            blocks.append({"type": "text", "text": (
                "Use coordinated_transfer for both hands. Choose arrangement='separate' for "
                "independent placements. For a stack, use arrangement='stack', list the base "
                "first and top second, and give both moves the same overhead destination. "
                "The driver measures the selected regions and rechecks the moved support."
            )})
            blocks.extend(panels)
            ctx.log({"type": "paired_view", "step": meta["step"], "turn": ctx.turns,
                     "regions": {k: {"camera": v.camera, "box": v.box}
                                 for k, v in ctx.paired_regions.items()}})
            return blocks
    if "reaching" in ctx.tool_names:
        return model_planned.observation(ctx, meta, images, _observe_user_content)
    blocks = _observe_user_content(meta, images)
    ctx.visual_regions.clear()
    if ctx.assisted and not ctx.direct_control and "birdview" in images and not ctx.holding_likely:
        index = visual_index(images["birdview"], limit=9 if ctx.requires_between else 15)
        if index:
            ctx.visual_regions, sheet = index
            relations = between_candidates(ctx.visual_regions) if ctx.requires_between else {}
            spatial = " ".join(f"{k} is between {a} and {b}." for k,(a,b) in relations.items())
            blocks.extend([
                {"type": "text", "text": "Birdview candidates (letter, native x,y). Left shows the scene "
                 "and right shows the matching crops. " + spatial + " Use transfer with the letters. "
                 "Letters expire on motion. Use region if absent."},
                {"type": "image_url", "image_url": {"url": f"data:image/png;base64,{sheet}"}},
            ])
    return blocks


def _remember_proprio(ctx: _DriverContext, payload: dict[str, Any]) -> None:
    obs_robot0 = ((payload.get("proprio") or {}).get("arms") or {}).get("robot0") or {}
    ctx.jaw_travel = obs_robot0.get("jaw_travel_m")
    if quat := obs_robot0.get("ee_quat_wxyz"):
        ctx.current_quat = quat
    obs_ee = obs_robot0.get("ee_pos")
    if isinstance(obs_ee, list) and len(obs_ee) == 3:
        ctx.current_ee_pos = [float(v) for v in obs_ee]
        if obs_robot0.get("ee_z_above_floor_m") is not None:
            ctx.current_floor_z = round(float(obs_ee[2]) - float(obs_robot0["ee_z_above_floor_m"]), 4)
    if obs_robot0.get("tilt_deg") is not None:
        ctx.current_tilt_deg = float(obs_robot0["tilt_deg"])
    if obs_robot0.get("gripper_ratio") is not None:
        ctx.current_gripper_ratio = float(obs_robot0["gripper_ratio"])


async def _handle_observe(ctx: _DriverContext, call_id: str, args: dict[str, Any]) -> bool:
    ctx.consecutive_depth_calls = 0
    result = await ctx.session.call_tool("observe", {})
    payload = _public_feedback(json_text(result))
    meta = {
        "step": payload["step"],
        "frame": payload["frame"],
        "proprio": payload["proprio"],
        # names only — file paths are harness-internal noise for the model;
        # the images themselves arrive labeled right below this text
        "cameras": list((payload.get("cameras") or {}).keys()),
    }
    _remember_proprio(ctx, payload)
    if notes := ctx.state_notes():
        meta["driver_memory"] = notes
    images_b64 = observe_images_b64(result, meta)
    if not images_b64 and payload.get("cameras_b64"):
        # fallback: some MCP servers inline the b64 in the meta text payload
        images_b64 = dict(payload["cameras_b64"])
    if ctx.grounding.step != meta["step"]:
        ctx.candidate_centers.clear()
        ctx.measured_candidates.clear()
        ctx.visibility.clear()
        ctx.front_pixels.clear()
        ctx.context_pixels.clear()
        ctx.inspected_rim = None
    ctx.grounding.snapshot(meta, images_b64)
    ctx.log({
        "type": "observe_result",
        "turn": ctx.turns,
        "meta": meta,
        "images": len(images_b64),
        "image_bytes": {k: len(v) for k, v in images_b64.items()},
    })
    ctx.messages.append(
        {
            "role": "tool",
            "tool_call_id": call_id,
            "content": "observation delivered in the next message",
        }
    )
    ctx.messages.append(
        {"role": "user", "content": _indexed_observation(ctx, meta, images_b64)}
    )
    return False


def _is_blocked(
    prev_ee: list[float] | None, post_ee: Any, cmd_dp: Any
) -> bool:
    """Detect stalled or deflected 3D translation (>=1.2 cm command)."""
    if (
        not isinstance(prev_ee, list)
        or len(prev_ee) != 3
        or not isinstance(post_ee, list)
        or len(post_ee) != 3
        or not isinstance(cmd_dp, list)
        or len(cmd_dp) != 3
    ):
        return False
    c_vec = [float(cmd_dp[k]) for k in range(3)]
    r_vec = [float(post_ee[k]) - prev_ee[k] for k in range(3)]
    cmd_sq = sum(c * c for c in c_vec)
    if cmd_sq < 0.012 * 0.012:
        return False
    dot = sum(r * c for r, c in zip(r_vec, c_vec, strict=True))
    if dot < 0.25 * cmd_sq:
        return True
    for c, r in zip(c_vec[:2], r_vec[:2], strict=True):
        if abs(c) >= 0.020 and ((c > 0 and r < -0.008) or (c < 0 and r > 0.008)):
            return True
    return False


def _motion_phase(args: dict, holding: bool, direct: bool) -> str:
    if direct:
        return "direct"
    cmd = (args.get("arms") or {}).get("robot0") or {}
    if holding and cmd.get("gripper") == 0:
        return "release"
    if cmd.get("gripper") == 1 and not any(cmd.get("delta_pos") or []):
        return "close"
    return "transport" if holding else "motion"


def _turn_phase(calls: list, holding: bool, direct: bool) -> str:
    phases = set()
    for call in calls:
        name = call["function"]["name"]
        if name == "act":
            try:
                args = json.loads(call["function"].get("arguments") or "{}")
                phases.add(_motion_phase(args, holding, direct))
            except (TypeError, AttributeError, ValueError):
                phases.add("invalid")
        elif name == "servo_to":
            phases.add("transport" if holding else "motion")
        else:
            phases.add({"read_depth": "localize", "measure": "localize", "observe": "observe",
                        "map_points": "localize", "nudge": "operating", "transfer": "transfer",
                        "push_line": "operating", "press": "operating",
                        "coordinated_transfer": "transfer", "manipulate": "transfer",
                        "inspect_scene": "localize", "position": "motion", "servo_pose": "motion",
                        "grasp_and_verify": "grasp"}.get(name, "other"))
    return next(iter(phases)) if len(phases) == 1 else "mixed" if phases else "other"


async def _step_mcp_act(
    ctx: _DriverContext, args: dict[str, Any], *, phase: str | None = None
) -> tuple[dict[str, Any], bool]:
    """Execute one MCP `act` call, update driver memory, return compact content + stop."""
    reset_step = None
    if ctx.adaptive:
        ctx.adaptive.check(ctx.actions)
        commands = args.get("arms")
        if not isinstance(commands, dict) or not all(isinstance(c, dict) for c in commands.values()):
            raise adaptive.Interrupted("Malformed arm command")
        if reason := ctx.adaptive.monitor.before(ctx, phase, commands):
            raise adaptive.Interrupted(reason)
        if ctx.adaptive.monitor.blocked and ctx.adaptive.monitor.empty_reset(ctx, phase, commands):
            reset_step = ctx.grounding.step
        if issue := planning.conflict(ctx.grounding, commands):
            ctx.log({"type": "path_rejected", "phase": phase, "reason": issue})
            raise adaptive.Interrupted(issue)
    ctx.consecutive_depth_calls = 0
    feedback = json_text(await ctx.session.call_tool("act", {"arms": args.get("arms", {})}))
    feedback = _public_feedback(feedback)
    done = bool(feedback.get("episode_ended")) or feedback.get("reason") in {
        "episode_ended", "native_step_budget_exhausted", "model_action_budget_exhausted",
        "wall_clock_budget_exhausted", "watchdog_timeout",
    }
    limits = feedback.get("budgets") or {}
    ctx.recovery.update(limits)
    for key in ("model_actions", "native_steps"):
        item = limits.get(key, {})
        if item.get("limit") and item.get("used", 0) >= item["limit"]:
            done = True
    phase = phase or _motion_phase(args, ctx.holding_likely, ctx.direct_control)
    if feedback["outcome"] == "rejected":
        ctx.rejected += 1
    else:
        ctx.actions += 1
        ctx.phase_actions[phase] += 1
    ctx.log(
        {
            "type": "act_result",
            "phase": phase,
            "terminal": done,
            "turn": ctx.turns,
            "outcome": feedback["outcome"],
            "reason": feedback.get("reason"),
        }
    )
    ctx.last_act_observation = feedback.get("observation") or {}
    if feedback["outcome"] != "rejected":
        ctx.visual_regions.clear()
        ctx.paired_regions.clear()
        ctx.observed_arms = {}
        ctx.measured_candidates.clear()
        ctx.candidate_centers.clear()
        ctx.visibility.clear()
        ctx.front_pixels.clear()
        ctx.context_pixels.clear()
        ctx.inspected_rim = None
        ctx.effect.motion(args.get("arms") or {}, ctx.grounding.positions, feedback)
        obs = ctx.last_act_observation
        ctx.grounding.snapshot(obs, obs.get("cameras_b64"), moved=True)
        if ctx.adaptive:
            ctx.adaptive.monitor.motion(ctx, phase, args["arms"], done)
            # Jaw tracking can be partial within the measured release tolerance.
            if reset_step is not None and feedback["outcome"] in ("completed", "partial"):
                ctx.adaptive.monitor.confirm_empty_reset(ctx, reset_step)
    obs_proprio = ctx.last_act_observation.get("proprio") or {}
    obs_arms = obs_proprio.get("arms") or {}
    if ctx.direct_control or ctx.effect.intent in ("push", "pull"):
        # Preserve synchronized feedback without robot0-only grasp heuristics or image data.
        content = {k: v for k, v in feedback.items() if k != "observation"}
        content["proprio"] = obs_proprio
        if ctx.effect.intent:
            content["effect"] = ctx.effect.summary()
            if hint := ctx.recovery.advice(ctx.effect.state):
                content["recovery"] = hint
        if "robot0" in ctx.grounding.positions:
            ctx.current_ee_pos = ctx.grounding.positions["robot0"]
        return content, done
    obs_robot0 = obs_arms.get("robot0") or {}
    arm_cmd = (args.get("arms") or {}).get("robot0") or {}
    arm_fb = (feedback.get("arms") or {}).get("robot0") or {}
    ratio = arm_fb.get("gripper_ratio")
    if isinstance(ratio, (int, float)):
        ctx.current_gripper_ratio = float(ratio)
    touching = obs_proprio.get("touching") or feedback.get("touching")
    touch_n = (
        len(touching.get("robot0") or [])
        if isinstance(touching, Mapping)
        else len(touching or [])
    )
    # Track hold state + precondition warnings
    ctx.precondition_warning = None
    try:
        if arm_cmd.get("gripper") == 0.0:
            ctx.clear_hold()
        elif arm_cmd.get("gripper") == 1.0:
            ee_close = arm_fb.get("ee_pos")
            entry: dict[str, Any] = {"turn": ctx.turns, "gripper_ratio": ratio}
            if isinstance(ee_close, list) and len(ee_close) == 3:
                entry["ee_pos"] = [round(float(v), 3) for v in ee_close]
            if obs_robot0.get("ee_z_above_floor_m") is not None:
                entry["ee_z_above_floor_m"] = obs_robot0["ee_z_above_floor_m"]
            if touch_n:
                entry["touching_n"] = touch_n
            ctx.last_close = entry
            if isinstance(ratio, (int, float)) and ratio < 0.965:
                ctx.holding_likely = True
                ctx.update_held_offset(ee_close, float(obs_robot0.get("tilt_deg") or 0.0))
            elif isinstance(ratio, (int, float)) and ratio >= 0.965 and touch_n == 0:
                ctx.clear_hold()
                ctx.failed_closes.append(entry)
                del ctx.failed_closes[:-3]
                ctx.precondition_warning = (
                    "empty_close: ratio>=0.965 with touching=[]; open and re-center XY+Z"
                )
        elif ctx.holding_likely and isinstance(ratio, (int, float)) and ratio >= 0.965 and touch_n == 0:
            ctx.clear_hold()
            ctx.precondition_warning = "slipped_or_empty_carry: object dropped; stop carrying and recover"
        cmd_dp = arm_cmd.get("delta_pos")
        req_clear = round(max(0.28, ctx.required_tall_clearance() - 0.03), 3)
        if (
            ctx.holding_likely
            and isinstance(cmd_dp, list)
            and len(cmd_dp) == 3
            and (abs(float(cmd_dp[0])) > 0.015 or abs(float(cmd_dp[1])) > 0.015)
            and (obs_robot0.get("tilt_deg") or 0.0) > 20.0
            and obs_robot0.get("ee_z_above_floor_m") is not None
            and obs_robot0["ee_z_above_floor_m"] < req_clear
        ):
            ctx.precondition_warning = (
                f"insufficient_clearance: tall angled carry with ee_z_above_floor_m<{req_clear}; "
                "lift higher first"
            )
    except (TypeError, AttributeError):
        pass

    compact_arms: dict[str, Any] = {}
    for arm_id, fb in (feedback.get("arms") or {}).items():
        merged = dict(fb or {})
        obs_arm = obs_arms.get(arm_id) or {}
        for k in ("ee_z_above_floor_m", "tilt_deg"):
            if obs_arm.get(k) is not None:
                merged[k] = obs_arm[k]
        compact_arms[arm_id] = merged
    content: dict[str, Any] = {
        "outcome": feedback.get("outcome"),
        "step": feedback.get("step"),
        "arms": compact_arms,
    }
    if feedback.get("reason") is not None:
        content["reason"] = feedback["reason"]
    if touching:
        content["touching"] = touching
    if feedback.get("budgets"):
        budgets = feedback["budgets"]
        content["budgets"] = (
            {"model_actions": budgets["model_actions"]}
            if "model_actions" in budgets
            else budgets
        )
    prev_ee = list(ctx.current_ee_pos) if ctx.current_ee_pos else None
    post_ee = arm_fb.get("ee_pos")
    if _is_blocked(prev_ee, post_ee, arm_cmd.get("delta_pos")):
        content["collision_or_blocked"] = True
        if ctx.adaptive and ctx.adaptive.agent_led:
            content["tracking"] = {
                "requested_xyz_m": arm_cmd["delta_pos"],
                "measured_xyz_m": [round(a-b, 6) for a, b in zip(post_ee, prev_ee, strict=True)],
                "contact_parts": ctx.grounding.contacts,
                "tilt_deg": obs_robot0.get("tilt_deg"),
                "rotation_limits_rad": {arm: spec.get("max_delta_rot_rad")
                                        for arm, spec in ctx.grounding.limits.items()},
                "note": "Tracking error. Contact and joint feasibility are separate checks. "
                        "No reported contact does not prove free space.",
            }
        content["recovery"] = ctx.recovery.advice("stalled")
    if ctx.effect.intent:
        content["effect"] = ctx.effect.summary()
    if not done and (hint := ctx.recovery.advice(ctx.effect.state)):
        content["recovery"] = hint
    if arm_fb.get("ee_quat_wxyz"):
        ctx.current_quat = arm_fb["ee_quat_wxyz"]
    if isinstance(post_ee, list) and len(post_ee) == 3:
        ctx.current_ee_pos = [float(v) for v in post_ee]
        if obs_robot0.get("ee_z_above_floor_m") is not None:
            ctx.current_floor_z = round(float(post_ee[2]) - float(obs_robot0["ee_z_above_floor_m"]), 4)
    if obs_robot0.get("tilt_deg") is not None:
        ctx.current_tilt_deg = float(obs_robot0["tilt_deg"])
    if obs_robot0.get("gripper_ratio") is not None:
        ctx.current_gripper_ratio = float(obs_robot0["gripper_ratio"])
    notes = ctx.state_notes()
    if notes:
        content["state_notes"] = notes
    ctx.note_action(ctx.turns, args, feedback)
    return content, done


def _show_grasp_check(ctx: _DriverContext, phase: str) -> None:
    """Use the existing act snapshot without a second camera capture or sim step."""
    obs = ctx.last_act_observation
    images = obs.get("cameras_b64")
    if images:
        meta = {"step": obs["step"], "phase": phase, "cameras": list(images)}
        ctx.messages.append({"role": "user", "content": _observe_user_content(meta, images)})


def _increases_tilt(current, delta):
    """A world pitch can either increase or undo an existing tilt."""
    if not current:
        return True
    return quat_to_rotmat(quat_mul(delta, current))[2, 2] < quat_to_rotmat(current)[2, 2]


async def _handle_act(ctx: _DriverContext, call_id: str, args: dict[str, Any], *, phase=None) -> bool:
    if ctx.direct_control or ctx.effect.intent in ("push", "pull"):
        content, done = await _step_mcp_act(ctx, args)
        ctx.messages.append({"role": "tool", "tool_call_id": call_id, "content": json.dumps(content)})
        return done
    arm_cmd = (args.get("arms") or {}).get("robot0") or {}
    dq_cmd = arm_cmd.get("delta_quat")
    dp_cmd = arm_cmd.get("delta_pos")
    if (
        isinstance(dq_cmd, list)
        and len(dq_cmd) == 4
        and abs(float(dq_cmd[2])) > 0.05
        and ctx.current_tilt_deg >= 29.0
        and _increases_tilt(ctx.current_quat, dq_cmd)
        and (
            dp_cmd is None
            or (isinstance(dp_cmd, list) and len(dp_cmd) == 3 and all(abs(float(v)) < 1e-4 for v in dp_cmd))
        )
    ):
        ctx.messages.append(
            {
                "role": "tool",
                "tool_call_id": call_id,
                "content": json.dumps(
                    {
                        "outcome": "rejected",
                        "acts_used": 0,
                        "reason": (
                            f"already_tilted (tilt_deg={round(ctx.current_tilt_deg, 1)} is already in "
                            "the 30-40 deg side-grasp range): do not tilt further. Proceed directly "
                            "to servo_to side approach"
                        ),
                    },
                    ensure_ascii=False,
                ),
            }
        )
        return False
    if (
        arm_cmd.get("gripper") == 0.0
        and ctx.holding_likely
        and ctx.current_ee_pos
        and len(ctx.current_ee_pos) == 3
        and ctx.saved_targets
    ):
        ex, ey, _ = ctx.current_ee_pos
        close_ee = (ctx.last_close or {}).get("ee_pos")
        dests = [
            t
            for t in ctx.saved_targets
            if t.get("id") != ctx.grasped_target_id
            and not (
                ctx.grasped_target_id is None
                and isinstance(close_ee, list)
                and len(close_ee) == 3
                and (float(t["world_xyz"][0]) - close_ee[0]) ** 2
                + (float(t["world_xyz"][1]) - close_ee[1]) ** 2
                < 0.10**2
            )
        ]
        if dests:
            latest_dest = dests[-1]
            lx, ly = float(latest_dest["world_xyz"][0]), float(latest_dest["world_xyz"][1])
            dxy_latest = ((lx - ex) ** 2 + (ly - ey) ** 2) ** 0.5
            min_dxy = min(
                ((float(t["world_xyz"][0]) - ex) ** 2 + (float(t["world_xyz"][1]) - ey) ** 2) ** 0.5
                for t in dests
            )
            last_act_turn = max((a.get("turn", 0) for a in ctx.action_history), default=0)
            fresh_dest = latest_dest.get("turn", 0) >= last_act_turn - 1
            if min_dxy > 0.14 or (dxy_latest > 0.14 and fresh_dest):
                ctx.messages.append(
                    {
                        "role": "tool",
                        "tool_call_id": call_id,
                        "content": json.dumps(
                            {
                                "outcome": "rejected",
                                "acts_used": 0,
                                "reason": (
                                    f"premature_midair_release: still holding_likely=true and "
                                    f"dist_xy={round(dxy_latest, 3)}m away from destination "
                                    f"{[round(lx, 3), round(ly, 3)]}; servo_to over destination XY "
                                    "and lower BEFORE gripper=0.0"
                                ),
                            },
                            ensure_ascii=False,
                        ),
                    }
                )
                return False
    releasing = ctx.holding_likely and arm_cmd.get("gripper") == 0.0
    content, budget_done = await _step_mcp_act(ctx, args, phase=phase)
    if releasing and content.get("outcome") != "rejected":
        content["placement"] = "check status for task completion"
        _show_grasp_check(ctx, "release")
    ctx.messages.append(
        {
            "role": "tool",
            "tool_call_id": call_id,
            "content": json.dumps(content, ensure_ascii=False),
        }
    )
    return budget_done


def _defer_macro(ctx, call_id, reason):
    """Decline only the proposed driver helper. Direct act remains available."""
    ctx.messages.append({"role": "tool", "tool_call_id": call_id, "content": json.dumps({
        "outcome": "rejected", "acts_used": 0, "reason": reason,
        "recovery": ctx.recovery.advice(reason), "alternative": "Use bounded act for direct control.",
    })})
    return False


async def _handle_servo_to(ctx: _DriverContext, call_id: str, args: dict[str, Any]) -> bool:
    try:
        tx, ty, tz = float(args["x"]), float(args["y"]), float(args["z"])
    except (KeyError, TypeError, ValueError):
        ctx.messages.append(
            {
                "role": "tool",
                "tool_call_id": call_id,
                "content": json.dumps({"outcome": "rejected", "reason": "servo_to requires numeric x, y, z"}),
            }
        )
        return False
    if not ctx.current_ee_pos or len(ctx.current_ee_pos) != 3:
        ctx.messages.append(
            {
                "role": "tool",
                "tool_call_id": call_id,
                "content": json.dumps(
                    {"outcome": "rejected", "reason": "current ee_pos unknown; call observe first"}
                ),
            }
        )
        return False
    if ctx.effect.intent in ("push", "pull"):
        return _defer_macro(ctx, call_id, "direct_contact_motion")
    if ctx.effect.state == "source_stationary" and ctx.holding_likely:
        return _defer_macro(ctx, call_id, "source_stationary")
    if ctx.effect.intent == "transport" and ctx.holding_likely and not ctx.effect.carry_supported:
        lateral = max(abs(tx - ctx.current_ee_pos[0]), abs(ty - ctx.current_ee_pos[1]))
        if lateral > 0.012:
            return _defer_macro(ctx, call_id, "uncertain")
    max_acts = max(1, min(14, int(args.get("max_acts", 8))))
    if ctx.recovery.remaining is not None:
        max_acts = min(max_acts, ctx.recovery.remaining)
    bounds = ctx.grounding.limits.get("robot0", {}).get("max_delta_pos_m", [0.05] * 3)
    step_lim = max(0.01, min(0.05, float(args.get("step_limit_m", 0.045))))
    init_z = float(ctx.current_ee_pos[2])
    vertical_lift = (ctx.holding_likely and ctx.current_tilt_deg > 20 and tz > init_z
                     and max(abs(tx-ctx.current_ee_pos[0]), abs(ty-ctx.current_ee_pos[1])) <= 0.012)

    acts_used = 0
    reached = False
    stop_reason = "max_acts"
    last_content: dict[str, Any] = {}
    budget_done = False
    stalled_steps = 0
    z_trim = 0.0
    reach_tol = 0.008 if (not ctx.holding_likely and step_lim <= 0.045) else 0.012

    while acts_used < max_acts:
        cur = ctx.current_ee_pos
        rem = [tx - cur[0], ty - cur[1], tz - cur[2]]
        dist = (rem[0] ** 2 + rem[1] ** 2 + rem[2] ** 2) ** 0.5
        if dist < reach_tol:
            reached = True
            stop_reason = "reached"
            break
        # Do not convert a small drift correction into a lateral carry
        # below the required clearance for an angled grasp.
        xy_limit = min(0.012, step_lim) if vertical_lift else step_lim
        dp = [
            round(max(-xy_limit, min(xy_limit, rem[0])), 4),
            round(max(-xy_limit, min(xy_limit, rem[1])), 4),
            0.0,
        ]
        # Integral Z-sag feedforward while carrying against gravity droop; zero when lowering.
        z_lim = (
            min(0.05, step_lim + 0.015)
            if (ctx.holding_likely and z_trim > 0.0 and rem[2] > 0.003)
            else step_lim
        )
        z_cmd = rem[2] + (z_trim if (ctx.holding_likely and rem[2] > -0.005) else 0.0)
        dp[2] = round(max(-step_lim, min(z_lim, z_cmd)), 4)
        robot_cmd: dict[str, Any] = {
            "delta_pos": [max(-lim, min(lim, value)) for value, lim in zip(dp, bounds, strict=True)],
            "gripper": 1.0 if ctx.holding_likely else 0.0,
        }
        supported = ctx.effect.carry_supported
        last_content, budget_done = await _step_mcp_act(ctx, {"arms": {"robot0": robot_cmd}})
        acts_used += 1
        if budget_done or last_content.get("outcome") == "rejected":
            stop_reason = str(last_content.get("reason") or "rejected")
            break
        if supported and not ctx.effect.carry_supported:
            # A settling rim grip can be tested vertically once. Never exceed
            # the caller's motion limit or resume after an unsupported check.
            if ((ctx.assisted or ctx.adaptive)
                    and acts_used + 1 < max_acts and step_lim >= 0.03 and bounds[2] >= 0.03
                    and not last_content.get("collision_or_blocked")
                    and any(t.get("id") == ctx.grasped_target_id and t.get("concave_rim")
                            for t in ctx.saved_targets)):
                check, budget_done = await _recheck_carry(ctx)
                if check is not None:
                    acts_used += 1
                    last_content = check
                    if not budget_done and ctx.effect.carry_supported:
                        step_lim = 0.03
                        z_trim, stalled_steps = 0.0, 0
                        continue
            stop_reason = "lost_hold_evidence"
            break
        if last_content.get("collision_or_blocked"):
            stop_reason = "collision_or_blocked"
            break
        if ctx.precondition_warning:
            stop_reason = ctx.precondition_warning.split(":", 1)[0]
            break
        new_cur = ctx.current_ee_pos
        if ctx.holding_likely and rem[2] >= 0.0:
            actual_dz = new_cur[2] - cur[2]
            z_lag = tz - new_cur[2]
            if actual_dz < dp[2] - 0.003 and z_lag > 0.004:
                z_trim = min(0.024, z_trim + min(0.008, z_lag * 0.45))
            elif new_cur[2] >= tz - 0.003:
                z_trim *= 0.25
        elif new_cur[2] >= tz:
            z_trim = 0.0
        new_dist = ((tx - new_cur[0]) ** 2 + (ty - new_cur[1]) ** 2 + (tz - new_cur[2]) ** 2) ** 0.5
        if new_dist < reach_tol:
            reached = True
            stop_reason = "reached"
            break
        if dist - new_dist < 0.004:
            stalled_steps += 1
            if stalled_steps >= 2:
                stop_reason = "stalled_or_blocked"
                break
        else:
            stalled_steps = 0

    out = (
        dict(last_content)
        if last_content
        else {"outcome": "completed", "arms": {"robot0": {"ee_pos": ctx.current_ee_pos}}}
    )
    out.update({"acts_used": acts_used, "reached": reached, "stop_reason": stop_reason})
    if stop_reason in ("collision_or_blocked", "stalled_or_blocked") and "recovery" not in out:
        out["recovery"] = ctx.recovery.advice("stalled")
    if (
        reached
        and ctx.holding_likely
        and tz - init_z <= -0.05
        and any(
            (float(t["world_xyz"][0]) - tx) ** 2 + (float(t["world_xyz"][1]) - ty) ** 2 <= 0.06**2
            for t in ctx.saved_targets
            if t.get("id") != ctx.grasped_target_id
        )
    ):
        out["placement_ready"] = (
            "Vertical placement descent reached target Z directly over destination XY; call "
            "act(arms={'robot0': {'delta_pos': [0, 0, 0], 'gripper': 0.0}}) NOW to release "
            "(do NOT call observe or lift back up)."
        )
    if stop_reason in ("collision_or_blocked", "stalled_or_blocked"):
        arm_fb = (out.get("arms") or {}).get("robot0") or {}
        cur_p = arm_fb.get("ee_pos") or ctx.current_ee_pos
        rem_f = [tx - cur_p[0], ty - cur_p[1], tz - cur_p[2]]
        rem_dist = (rem_f[0] ** 2 + rem_f[1] ** 2 + rem_f[2] ** 2) ** 0.5
        z_above = arm_fb.get("ee_z_above_floor_m")
        tilt_val = arm_fb.get("tilt_deg") or 0.0
        if not ctx.holding_likely and tilt_val > 20.0 and rem_dist <= 0.04:
            out["recovery_hint"] = (
                f"tilted_reach_near_target (remaining={round(rem_dist, 3)} m): pre-approach "
                "reached; keep target Y and slide forward +X into (target_x, target_y, mid_z) "
                "instead of lifting or backing -X"
            )
        elif rem_f[2] < -0.012 and isinstance(z_above, (int, float)) and z_above > 0.04:
            if ctx.holding_likely:
                out["recovery_hint"] = (
                    f"blocked_while_lowering_held (ee_z_above_floor_m={z_above}): held bottom may have "
                    "reached placement surface — observe() to verify target alignment before gripper=0.0"
                )
            elif tilt_val > 20.0:
                out["recovery_hint"] = (
                    f"tilted_reach_or_cap_blocked (ee_z_above_floor_m={z_above}): keep target Y and "
                    "slide forward +X into (target_x, target_y, mid_z) rather than backing further -X"
                )
            else:
                out["recovery_hint"] = (
                    f"blocked_while_descending (ee_z_above_floor_m={z_above}): hit rim/top above target z; "
                    "lift +0.03-0.05 m, shift y +-0.03 m for hollow rims or use side-approach if tall"
                )
    ctx.messages.append(
        {"role": "tool", "tool_call_id": call_id, "content": json.dumps(out, ensure_ascii=False)}
    )
    return budget_done


async def _handle_grasp_and_verify(
    ctx: _DriverContext, call_id: str, args: dict[str, Any], *, transferring=False
) -> bool:
    if ctx.effect.intent in ("push", "pull"):
        return _defer_macro(ctx, call_id, "direct_contact_motion")
    if ctx.recovery.repeated(ctx.current_ee_pos, ctx.current_quat):
        return _defer_macro(ctx, call_id, "repeat")
    grasp_pose = ctx.current_ee_pos, ctx.current_quat
    if ctx.current_ee_pos and len(ctx.current_ee_pos) == 3 and ctx.saved_targets:
        ex, ey, ez = ctx.current_ee_pos
        near = [
            t
            for t in ctx.saved_targets
            if (float(t["world_xyz"][0]) - ex) ** 2 + (float(t["world_xyz"][1]) - ey) ** 2 < 0.10 * 0.10
        ]
        if near:
            nearest = min(
                near,
                key=lambda t: (float(t["world_xyz"][0]) - ex) ** 2
                + (float(t["world_xyz"][1]) - ey) ** 2,
            )
            tx, ty, tz = [float(v) for v in nearest["world_xyz"]]
            if ez > tz + 0.065:
                ctx.messages.append(
                    {
                        "role": "tool",
                        "tool_call_id": call_id,
                        "content": json.dumps(
                            {
                                "outcome": "rejected",
                                "acts_used": 0,
                                "reason": (
                                    f"too_high_above_target (ee_z={round(ez, 3)} vs target_z={tz}): "
                                    "servo_to down to target pinch_z/mid_z before calling grasp_and_verify"
                                ),
                            }
                        ),
                    }
                )
                return False
            if (
                ctx.current_tilt_deg > 20.0
                and 0.032 < (tx - ex) <= 0.075
                and abs(ty - ey) <= 0.020
                and nearest.get("tall") is not False
            ):
                ctx.messages.append(
                    {
                        "role": "tool",
                        "tool_call_id": call_id,
                        "content": json.dumps(
                            {
                                "outcome": "rejected",
                                "acts_used": 0,
                                "reason": (
                                    f"still_at_side_preapproach (dx={round(tx - ex, 3)} vs "
                                    f"target_xy={[round(tx, 3), round(ty, 3)]}): "
                                    f"complete Stage 2 servo_to(x={round(tx, 3)}, y={round(ty, 3)}, "
                                    f"z={round(ez, 3)}) forward +X BEFORE calling grasp_and_verify"
                                ),
                            }
                        ),
                    }
                )
                return False
    close_acts = max(1, min(4, int(args.get("close_acts", 3))))
    if ctx.recovery.remaining is not None and ctx.recovery.remaining < close_acts + 2:
        return _defer_macro(ctx, call_id, "low_budget")
    if ctx.recovery.token_headroom is not None and ctx.recovery.token_headroom <= 0:
        return _defer_macro(ctx, call_id, "low_budget")
    bounds = ctx.grounding.limits.get("robot0", {}).get("max_delta_pos_m", [0.05] * 3)
    lift_m = min(bounds[2], max(0.01, min(0.04, float(args.get("lift_m", 0.03)))))
    acts_used = 0
    last_content: dict[str, Any] = {}
    budget_done = False
    empty = False
    prev_ratio: float | None = ctx.current_gripper_ratio
    still_moving = False

    for idx in range(close_acts):
        last_content, budget_done = await _step_mcp_act(
            ctx, {"arms": {"robot0": {"delta_pos": [0.0, 0.0, 0.0], "gripper": 1.0}}}
        )
        acts_used += 1
        if budget_done or last_content.get("outcome") == "rejected":
            still_moving = False
            break
        ratio = ((last_content.get("arms") or {}).get("robot0") or {}).get("gripper_ratio")
        touch = last_content.get("touching")
        if idx >= 1 and isinstance(ratio, (int, float)) and ratio >= 0.965 and not touch:
            empty = True
            still_moving = False
            break
        delta_r = (
            abs(float(ratio) - prev_ratio)
            if isinstance(ratio, (int, float)) and isinstance(prev_ratio, (int, float))
            else None
        )
        # Only stop closing early once jaw travel actually stalls against an object
        # (not while jaws are still closing from 0.0 -> 0.13 -> 0.24).
        if (
            idx >= 1
            and isinstance(ratio, (int, float))
            and delta_r is not None
            and ratio > 0.08
            and (ratio < 0.92 or bool(touch))
            and delta_r <= 0.025
        ):
            still_moving = False
            break
        still_moving = bool(
            isinstance(ratio, (int, float))
            and not touch
            and float(ratio) < 0.965
            and delta_r is not None
            and delta_r > 0.12
        )
        if isinstance(ratio, (int, float)):
            prev_ratio = float(ratio)

    if (
        still_moving
        and not budget_done
        and not empty
        and close_acts < 4
        and last_content.get("outcome") != "rejected"
    ):
        last_content, budget_done = await _step_mcp_act(
            ctx, {"arms": {"robot0": {"delta_pos": [0.0, 0.0, 0.0], "gripper": 1.0}}}
        )
        acts_used += 1
        ratio = ((last_content.get("arms") or {}).get("robot0") or {}).get("gripper_ratio")
        touch = last_content.get("touching")
        if isinstance(ratio, (int, float)) and ratio >= 0.965 and not touch:
            empty = True
        if isinstance(ratio, (int, float)):
            prev_ratio = float(ratio)

    pre_lift_ratio = prev_ratio
    if not budget_done and not empty and last_content.get("outcome") != "rejected":
        camera = f"{ctx.effect.arm}_eye_in_hand"
        region = None
        rim = any(t.get("id") == ctx.grasped_target_id and t.get("concave_rim")
                  for t in ctx.saved_targets)
        # The adaptive policy can use the final pair for lift evidence. A later
        # change of grip still blocks transport if another check cannot fit.
        start_reads = 2 if ctx.adaptive else 4
        if (transferring and ctx.effect.state == "awaiting_observation"
                and ctx.effect.wrist_reference and (ctx.recovery.depth_left or 0) >= start_reads):
            wrist = ctx.grounding.images.get(camera)
            if rim:
                region = wrist_probe(wrist, prefer_texture=True)
            region = region or wrist_probe(wrist)
        before = await _depth_sample(ctx, camera, region) if region else None
        if (before and ctx.adaptive and ctx.adaptive.agent_led and not rim
                and (ctx.recovery.depth_left or 0) >= 2
                and agent.mixed_wrist_depth(before, ctx.current_ee_pos)):
            patch = wrist_probe(ctx.grounding.images.get(camera), prefer_texture=True)
            if patch and patch != region:
                # Start a fresh pair on the same frame before any lift motion.
                region = patch
                before = await _depth_sample(ctx, camera, region)
                ctx.log({"type": "wrist_resample", "turn": ctx.turns, "region": patch})
        # A rim can tilt for two vertical segments before locking into the
        # jaws. A third segment requires evidence of a rise during this lift.
        partial_rise = False
        for attempt in range(3):
            last_content, budget_done = await _step_mcp_act(
                ctx, {"arms": {"robot0": {"delta_pos": [0.0, 0.0, lift_m], "gripper": 1.0}}}
            )
            acts_used += 1
            if (not before or budget_done or ctx.effect.state != "awaiting_observation"
                    or last_content.get("outcome") == "rejected"):
                break
            after = await _depth_sample(ctx, camera, region)
            evidence = ctx.effect.check_lift_depth(
                before, after, ctx.current_gripper_ratio, settling_rim=bool(ctx.adaptive and rim)
            )
            ctx.log({"type": "wrist_depth_lift", "turn": ctx.turns, "evidence": evidence,
                     "patch": region, "start": before.get("center_3d"), "end": after.get("center_3d"),
                     "gripper_ratio": ctx.current_gripper_ratio})
            partial_rise |= evidence == "partial"
            if (attempt == 2 or (attempt and (not rim or not partial_rise or lift_m > 0.035))
                    or evidence == "lift_supported"
                    or (ctx.recovery.depth_left or 0) < (1 if ctx.adaptive else 2)
                    or (ctx.recovery.remaining or 0) < 3):
                break
            if evidence != "partial":
                # A tilting rim can rotate out of its first depth patch. Take
                # a fresh pair on texture near the hand. Do not mix regions.
                if not rim or (not ctx.adaptive and (ctx.recovery.depth_left or 0) < 3):
                    break
                patch = wrist_probe(ctx.grounding.images.get(camera), prefer_texture=True)
                if not patch or (ctx.recovery.depth_left or 0) < 1 + int(patch != region):
                    break
                after = after if patch == region else await _depth_sample(ctx, camera, patch)
                if not ctx.effect.can_resample_lift(
                    ctx.current_gripper_ratio, after, partial_rise=partial_rise
                ):
                    break
                ctx.recovery.events["lift_resample"] += 1
                region = patch
            # Use the next vertical segment of the transfer to check for settled contact.
            ctx.effect.wrist_reference = (ctx.effect.last, ctx.current_gripper_ratio, None)
            before = after

    ratio = ((last_content.get("arms") or {}).get("robot0") or {}).get("gripper_ratio")
    touch = last_content.get("touching")
    snapped_shut_during_lift = (
        not touch
        and isinstance(ratio, (int, float))
        and isinstance(pre_lift_ratio, (int, float))
        and float(ratio) >= 0.82
        and (float(ratio) - pre_lift_ratio) >= 0.25
    )
    held = bool(touch) or (
        isinstance(ratio, (int, float)) and float(ratio) < 0.965 and not snapped_shut_during_lift
    )
    if not held:
        ctx.clear_hold()
        if ctx.effect.intent == "transport" and ctx.effect.start is not None:
            ctx.effect.held = ctx.effect.verified = False
            ctx.effect.mark("slipped" if snapped_shut_during_lift else "empty")
    out = dict(last_content)
    out.update({"acts_used": acts_used, "grasp_result": "held" if held else "missed_empty"})
    if not held and not budget_done and last_content.get("outcome") != "rejected":
        ctx.recovery.failed_close(*grasp_pose)
        out["recovery"] = ctx.recovery.advice("empty")
    out["verification"] = ctx.effect.summary() if ctx.effect.intent else {
        "state": "unverified_contact" if held else "empty"
    }
    if held and not budget_done and last_content.get("outcome") != "rejected":
        _show_grasp_check(ctx, "lift: verify object identity and motion before carrying")
    if held and ctx.held_center_offset_xy is not None:
        out["place_note"] = (
            f"Pinched off-center: object center offset {ctx.held_center_offset_xy} from gripper XY; "
            "carry to saved_targets[].place_ee_xy so the HELD OBJECT lands centered on target."
        )
    ctx.messages.append(
        {"role": "tool", "tool_call_id": call_id, "content": json.dumps(out, ensure_ascii=False)}
    )
    return budget_done


async def _handle_status(ctx: _DriverContext, call_id: str, args: dict[str, Any]) -> bool:
    st = dict(json_text(await ctx.session.call_tool("status", {})))
    ctx.log({"type": "status_result", "turn": ctx.turns, "budgets": st.get("budgets")})
    st.pop("handshake", None)
    st.pop("result", None)
    st = _public_feedback(st)
    notes = ctx.state_notes()
    if notes:
        st["driver_memory"] = notes
    ctx.messages.append(
        {"role": "tool", "tool_call_id": call_id, "content": json.dumps(st, default=str)}
    )
    return st.get("active") is False or bool(st.get("backend", {}).get("success"))


async def _handle_finish(ctx: _DriverContext, call_id: str, args: dict[str, Any]) -> bool:
    if ctx.assisted and ctx.grasp_plan in ("top", "side"):
        if await _handle_status(ctx, call_id, {}):
            return True
        ctx.messages.pop()
        args = {"reason": "native_goal_unconfirmed"}
    if "reaching" in ctx.tool_names or (ctx.adaptive and ctx.adaptive.agent_led):
        ctx.log({"type": "unverified_report", "turn": ctx.turns, "claim": args.get("reason")})
        args = {"reason": "unverified_model_stop"}
    fin = json_text(await ctx.session.call_tool("finish", {"reason": args.get("reason")}))
    ctx.log({"type": "finish", "turn": ctx.turns, "reason": args.get("reason")})
    ctx.messages.append(
        {"role": "tool", "tool_call_id": call_id, "content": json.dumps(fin)}
    )
    return True


async def _handle_read_depth(ctx: _DriverContext, call_id: str, args: dict[str, Any]) -> bool:
    camera, region = args.get("camera"), args.get("region")
    atomic = bool(ctx.adaptive and ctx.adaptive.atomic)
    reference = args.get("reference")
    if atomic and ("reference" in args and (not isinstance(reference, str)
                                          or not reference.strip() or len(reference) > 32)):
        ctx.messages.append({"role": "tool", "tool_call_id": call_id,
                             "content": "Use a nonblank reference of up to 32 characters."})
        return False
    if atomic and (set(args) - {"camera", "region", "reference"} or not isinstance(camera, str)
                   or camera.endswith("_depth") or not ctx.grounding.images.get(camera)):
        ctx.messages.append({"role": "tool", "tool_call_id": call_id,
                             "content": "Use camera and region from the current RGB observation."})
        return False
    if args.get("candidate"):
        tag = str(args["candidate"]).strip().upper()
        if camera != "birdview" or tag not in ctx.visual_regions:
            ctx.messages.append({"role": "tool", "tool_call_id": call_id, "content":
                                 "Expired or unknown candidate. Use an explicit region or observe again."})
            return False
        region = ctx.visual_regions[tag]
        args = {**args, "region": region}
    if not isinstance(camera, str) or not isinstance(region, Mapping):
        # malformed arguments: correct the model WITHOUT an MCP call (the
        # session would reject unknown-camera, but a non-string camera would
        # surface as a protocol error and crash the loop)
        ctx.log({"type": "depth_result", "turn": ctx.turns, "outcome": "rejected",
                 "reason": "malformed_args", "camera": camera, "region": region})
        ctx.messages.append(
            {
                "role": "tool",
                "tool_call_id": call_id,
                "content": (
                    "error: read_depth requires 'camera' (string, one of the observed "
                    "cameras) and 'region' ({\"x0\", \"y0\", \"x1\", \"y1\"} pixel ints, "
                    "at most 32x32 px). Check the observe result for camera names."
                ),
            }
        )
        return False
    ground = ctx.grounding
    key = (camera, json.dumps(region, sort_keys=True))
    cached = key in ground.cache
    if cached:
        payload = ground.cache[key]
    else:
        raw = await ctx.session.call_tool("read_depth", {"camera": camera, "region": region})
        payload = _public_feedback(json_text(raw))
        if (ground.step is not None and payload.get("step") == ground.step
                and payload.get("outcome") == "completed"):
            if len(ground.cache) >= ground.cache_limit:
                ground.cache.pop(next(iter(ground.cache)))
            ground.cache[key] = payload
    ctx.log({
        "type": "depth_result",
        "cached": cached,
        "turn": ctx.turns,
        "camera": camera,
        "region": region,
        "outcome": payload.get("outcome"),
        "reason": payload.get("reason"),
        "center_3d": payload.get("center_3d"),
        "closest_3d": payload.get("closest_3d"),
        "rel": payload.get("rel"),
    })
    compact = dict(payload)
    if not cached:
        ctx.recovery.update(payload.get("budgets") or {})
    if atomic:
        reading = operations.depth_reading(ground, payload)
        reading.update(frame=ctx.adaptive.frame, cached=cached, depth_left=ctx.recovery.depth_left)
        if reference:
            agent.remember_point(ctx.adaptive, reference, camera, region, reading)
        if payload.get("outcome") != "completed":
            reading["reason"] = payload.get("reason")
        ctx.messages.append({"role": "tool", "tool_call_id": call_id, "content": json.dumps(reading)})
        return False
    if cached:
        compact["cached"] = True
        compact.pop("budgets", None)
    pts = compact.pop("points", None)
    compact.pop("camera_pose", None)
    if (ctx.assisted or ctx.adaptive) and payload.get("outcome") == "completed":
        evidence = ground.measure(args.get("label"), camera, payload)
        compact["surface"] = evidence
        if args.get("intent"):
            default_arm = next(iter(ground.positions)) if len(ground.positions) == 1 else None
            ctx.effect.select(args["intent"], args.get("arm", default_arm), evidence, ground)
        elif ctx.effect.intent:
            ctx.effect.check(evidence, ground.generation)
        if ctx.effect.intent:
            compact["effect"] = ctx.effect.summary()
            ctx.log({"type": "effect_check", "turn": ctx.turns, **ctx.effect.summary()})
        reason = ctx.effect.state
        if evidence.get("state") == "occluded":
            reason = "occluded"
        elif evidence.get("agreement") == "conflict":
            reason = "conflict"
        elif cached:
            reason = "duplicate"
        if hint := ctx.recovery.advice(reason):
            compact["recovery"] = hint
        if args.get("label") and not cached:
            crop = crop_image(ground.images.get(camera), region)
            if crop:
                ctx.messages.append({"role": "user", "content": [
                    {"type": "text", "text": f"Detail from {camera}, region {region}. Verify visually."},
                    {"type": "image_url", "image_url": {"url": f"data:image/png;base64,{crop}"}},
                ]})
    if ctx.direct_control or ctx.effect.intent in ("push", "pull"):
        ctx.messages.append({"role": "tool", "tool_call_id": call_id, "content": json.dumps(compact)})
        return False
    anchor_pt: Any = None
    is_concave_rim = False
    is_tall_skill = False
    slanted_uneven = False
    hit_held = False
    clipped_edge = False
    clipped_shift: tuple[int, int] = (0, 0)
    if isinstance(pts, list) and pts:
        zs = sorted(float(p["xyz"][2]) for p in pts if isinstance(p, dict) and len(p.get("xyz") or []) >= 3)
        if zs:
            span = round(zs[-1] - zs[0], 4)
            compact["z_summary"] = {
                "min_z": round(zs[0], 4),
                "median_z": round(zs[len(zs) // 2], 4),
                "max_z": round(zs[-1], 4),
                "n": len(zs),
            }
            closest = payload.get("closest_3d")
            center = payload.get("center_3d")
            top_z = (
                float(closest[2])
                if isinstance(closest, list) and len(closest) == 3
                else zs[-1]
            )
            on_arm = bool(payload.get("center_on_robot") or payload.get("closest_on_robot"))
            base_z = zs[0]
            if (
                not on_arm
                and not (
                    ctx.holding_likely
                    and ctx.current_ee_pos
                    and top_z >= ctx.current_ee_pos[2] - 0.05
                )
                and isinstance(payload.get("full_min_z"), (int, float))
            ):
                base_z = min(base_z, float(payload["full_min_z"]))
                span = round(max(span, top_z - base_z), 4)
            if (
                camera == "birdview"
                and not on_arm
                and not ctx.holding_likely
                and ctx.current_floor_z is not None
                and base_z - ctx.current_floor_z >= 0.06
                and span >= 0.015
                and top_z - ctx.current_floor_z >= 0.10
                and not local_rim(payload, ctx.current_floor_z)
            ):
                base_z = ctx.current_floor_z
                span = round(top_z - base_z, 4)
            pinch_z = round(max(base_z + 0.015, top_z - 0.02), 4)
            mid_z = round(min(top_z - 0.02, base_z + 0.58 * span), 4)
            geom_hint: dict[str, Any] = {
                "height_span_m": span,
                "pinch_z": pinch_z,
                "mid_z": mid_z,
            }
            if isinstance(center, list) and len(center) == 3:
                rim_xy = 0.0
                if isinstance(closest, list) and len(closest) == 3:
                    rim_dx = float(closest[0]) - float(center[0])
                    rim_dy = float(closest[1]) - float(center[1])
                    rim_xy = (rim_dx * rim_dx + rim_dy * rim_dy) ** 0.5
                fg_tall = (
                    [
                        p["xyz"]
                        for p in pts
                        if isinstance(p, dict)
                        and len(p.get("xyz") or []) >= 3
                        and float(p["xyz"][2]) >= zs[0] + 0.50 * span
                    ]
                    if (
                        camera == "birdview"
                        and not ctx.holding_likely
                        and span >= 0.10
                        and float(center[2]) <= zs[0] + 0.015
                        and isinstance(pts, list)
                        and len(pts) >= 4
                    )
                    else []
                )
                reg = args.get("region") or {}
                floor_cnt = sum(1 for v in zs if v <= zs[0] + 0.010)
                top_cap = (
                    ctx.current_ee_pos[2] - 0.05
                    if (ctx.holding_likely and ctx.current_ee_pos is not None)
                    else zs[-1] + 1.0
                )
                fbs = payload.get("fg_border_shift")
                if (
                    camera == "birdview"
                    and not on_arm
                    and float(center[2]) <= zs[0] + 0.015
                    and isinstance(fbs, list)
                    and len(fbs) == 2
                ):
                    clipped_edge = True
                    clipped_shift = (int(fbs[0]), int(fbs[1]))
                elif (
                    camera == "birdview"
                    and len(pts) >= 4
                    and span >= 0.03
                    and (
                        float(center[2]) <= zs[0] + 0.015
                        or (span >= 0.08 and rim_xy >= 0.045 and floor_cnt >= 0.30 * len(zs))
                    )
                ):
                    fg_uv = [
                        (float(p["u"]), float(p["v"]))
                        for p in pts
                        if isinstance(p, dict)
                        and len(p.get("xyz") or []) >= 3
                        and "u" in p
                        and "v" in p
                        and zs[0] + 0.018 < float(p["xyz"][2]) < top_cap
                    ]
                    x0_r, x1_r = float(reg.get("x0", 0)), float(reg.get("x1", 0))
                    y0_r, y1_r = float(reg.get("y0", 0)), float(reg.get("y1", 0))
                    rw_r, rh_r = max(1.0, x1_r - x0_r), max(1.0, y1_r - y0_r)
                    mid_u, mid_v = 0.5 * (x0_r + x1_r), 0.5 * (y0_r + y1_r)
                    in_bounds = bool(fg_uv) and all(
                        x0_r <= u <= x1_r and y0_r <= v <= y1_r for u, v in fg_uv
                    )
                    has_fg_center = (
                        isinstance(payload.get("fg_center_3d"), list)
                        and len(payload["fg_center_3d"]) == 3
                    )
                    fg_not_solid = payload.get("fg_is_solid") is not True
                    upper_cut = zs[0] + 0.50 * span
                    border_clipped = any(
                        isinstance(p, dict)
                        and len(p.get("xyz") or []) >= 3
                        and "u" in p
                        and "v" in p
                        and upper_cut <= float(p["xyz"][2]) < top_cap
                        and (
                            float(p["u"]) <= x0_r
                            or float(p["u"]) >= x1_r
                            or float(p["v"]) <= y0_r
                            or float(p["v"]) >= y1_r
                        )
                        for p in pts
                    )
                    if (
                        in_bounds
                        and x1_r > x0_r
                        and y1_r > y0_r
                        and (not has_fg_center or fg_not_solid or border_clipped)
                    ):
                        fg_mu = sum(u for u, _ in fg_uv) / len(fg_uv)
                        fg_mv = sum(v for _, v in fg_uv) / len(fg_uv)
                        du, dv = fg_mu - mid_u, fg_mv - mid_v
                        if abs(du) >= 0.22 * rw_r or abs(dv) >= 0.22 * rh_r:
                            clipped_edge = True
                            clipped_shift = (round(du * 1.5), round(dv * 1.5))
                if (
                    not clipped_edge
                    and camera == "birdview"
                    and not on_arm
                    and len(pts) >= 4
                    and float(center[2]) <= zs[0] + 0.020
                    and (span > 0.25 or (span > 0.20 and payload.get("fg_is_solid") is False))
                ):
                    clipped_edge = True
                hollow_deep = (
                    not clipped_edge
                    and payload.get("fg_is_solid") is not True
                    and span >= 0.08
                    and rim_xy >= 0.045
                    and float(center[2]) <= zs[0] + 0.25 * span
                )
                if clipped_edge:
                    pass
                elif (
                    camera == "birdview"
                    and not hollow_deep
                    and not (payload.get("center_on_robot") or payload.get("closest_on_robot"))
                    and isinstance(payload.get("fg_center_3d"), list)
                    and len(payload["fg_center_3d"]) == 3
                ):
                    fg3 = payload["fg_center_3d"]
                    anchor_pt = [round(float(fg3[0]), 4), round(float(fg3[1]), 4), pinch_z]
                    compact["fg_center_xy"] = [anchor_pt[0], anchor_pt[1]]
                elif len(fg_tall) >= 2:
                    anchor_pt = [
                        round(sum(float(p[0]) for p in fg_tall) / len(fg_tall), 4),
                        round(sum(float(p[1]) for p in fg_tall) / len(fg_tall), 4),
                        pinch_z,
                    ]
                elif (
                    span < 0.10
                    or (camera == "birdview" and rim_xy >= 0.045)
                    or (
                        camera == "birdview"
                        and not ctx.holding_likely
                        and span >= 0.10
                        and float(center[2]) >= zs[0] + 0.50 * span
                    )
                ):
                    anchor_pt = [round(float(center[0]), 4), round(float(center[1]), 4), pinch_z]
                if (
                    camera == "birdview"
                    and span < 0.10
                    and len(pts) >= 8
                    and isinstance(closest, list)
                    and len(closest) == 3
                ):
                    min_z = zs[0]
                    bg_n = sum(
                        1
                        for p in pts
                        if isinstance(p, dict)
                        and len(p.get("xyz") or []) >= 3
                        and float(p["xyz"][2]) <= min_z + 0.0015
                    )
                    fg_low = [
                        p["xyz"]
                        for p in pts
                        if isinstance(p, dict)
                        and len(p.get("xyz") or []) >= 3
                        and min_z + 0.0015 < float(p["xyz"][2]) <= min_z + 0.025
                    ]
                    fg_high_n = sum(
                        1
                        for p in pts
                        if isinstance(p, dict)
                        and len(p.get("xyz") or []) >= 3
                        and float(p["xyz"][2]) > min_z + 0.025
                    )
                    if (
                        bg_n / len(pts) >= 0.45
                        and len(fg_low) >= 3
                        and fg_high_n <= 2
                    ):
                        fg_mx = round(sum(float(p[0]) for p in fg_low) / len(fg_low), 4)
                        fg_my = round(sum(float(p[1]) for p in fg_low) / len(fg_low), 4)
                        if (fg_mx - float(center[0])) ** 2 + (fg_my - float(center[1])) ** 2 >= 0.025**2:
                            anchor_pt = [fg_mx, fg_my, pinch_z]
                            compact["fg_center_xy"] = [fg_mx, fg_my]
                if (
                    not clipped_edge
                    and span < 0.10
                    and isinstance(closest, list)
                    and len(closest) == 3
                    and rim_xy >= 0.03
                    and float(closest[2]) - float(center[2]) >= 0.025
                ):
                    is_concave_rim = True
                    geom_hint["concave_rim"] = True
                    geom_hint["rim_offset_xy_m"] = round(rim_xy, 4)
                ring = payload.get("raised_ring")
                # The sparse 4x4 grid can alias a narrow rim. Trust the dense
                # fit only when both the aim and foreground agree on its center.
                if ring and clipped_edge and camera == "birdview" and not on_arm:
                    cx, cy = ring["center_xy"]
                    fg = payload.get("fg_center_3d")
                    if fg and all(
                        (p[0] - cx)**2 + (p[1] - cy)**2 < (ring["radius_m"] / 2)**2
                        for p in (center, fg)
                    ):
                        clipped_edge = False
                if (
                    ring and camera == "birdview" and not on_arm and not clipped_edge
                    and not ctx.holding_likely and span < 0.10
                ):
                    if (ctx.assisted and args.get("region") and args.get("intent") == "transport"
                            and (ctx.recovery.depth_left or 0) >= 2
                            and math.dist(center[:2], ring["center_xy"]) > 0.5 * ring["radius_m"]):
                        patch = planning.projected(
                            ctx.grounding, camera, [*ring["center_xy"], ring["top_z"]], 12
                        )
                        if patch:
                            check = await _depth_sample(ctx, camera, patch)
                            if planning.matching_rim(ring, check):
                                ring = check["raised_ring"]
                    radius = ring["radius_m"]
                    x, y = ring["center_xy"]
                    is_concave_rim = True
                    geom_hint["concave_rim"] = True
                    geom_hint["rim_offset_xy_m"] = radius
                    compact["fg_center_xy"] = [x, y]
                    anchor_pt = [x, y, pinch_z]
                    if args.get("intent") == "transport":
                        geom_hint["contact_xyz"] = [
                            x, round(y + 0.62 * radius, 4),
                            round(max(base_z + 0.015, top_z - span * 0.60), 4),
                        ]
            plateau_cnt = sum(1 for v in zs if abs(v - top_z) <= 0.015)
            flat_top_plateau = (
                camera == "birdview"
                and not on_arm
                and isinstance(center, list)
                and len(center) == 3
                and span >= 0.16
                and float(center[2]) >= top_z - 0.015
                and zs[len(zs) // 2] >= top_z - 0.015
                and plateau_cnt >= max(4, int(0.45 * len(zs)))
            )
            is_fixture = (
                not clipped_edge
                and (span > 0.25 or flat_top_plateau)
                and isinstance(center, list)
                and len(center) == 3
                and not on_arm
            )
            slanted_uneven = bool(
                is_fixture
                and not ctx.holding_likely
                and len(pts) >= 4
                and not flat_top_plateau
                and top_z - float(center[2]) >= 0.022
            )
            if slanted_uneven:
                geom_hint.pop("mid_z", None)
                geom_hint.pop("pinch_z", None)
                geom_hint["slanted_drop_m"] = round(top_z - float(center[2]), 4)
            elif is_fixture:
                geom_hint.pop("mid_z", None)
                geom_hint.pop("pinch_z", None)
                geom_hint["is_tall_fixture"] = True
                geom_hint["surface_top_z"] = round(top_z, 4)
                anchor_pt = [round(float(center[0]), 4), round(float(center[1]), 4), round(top_z, 4)]
            if camera == "birdview" and payload.get("fg_span_xy_m"):
                geom_hint["span_x_m"], geom_hint["span_y_m"] = payload["fg_span_xy_m"]
            compact["geom_hint"] = geom_hint
            hit_held = bool(
                ctx.holding_likely
                and ctx.current_ee_pos is not None
                and top_z >= ctx.current_ee_pos[2] - 0.05
            )
            clip_hint = (
                (
                    f"clipped_edge_box: box center hit rim/edge while object/container lies toward "
                    f"(du={clipped_shift[0]:+d}, dv={clipped_shift[1]:+d}) px; re-query a ~24x24 px "
                    "birdview box shifted there so the target is centered before trusting target XY"
                )
                if clipped_shift != (0, 0)
                else (
                    "clipped_edge_box: box center hit floor gap between/beside raised structures while "
                    "tops are >0.20 m higher; re-query a ~24x24 px birdview box centered directly inside "
                    "the solid target top (away from gaps/edges)"
                )
            )
            if ctx.holding_likely:
                if hit_held:
                    compact["warning"] = (
                        "hit_held_object_or_gripper (z near/above ee_z): DO NOT servo to this point; "
                        "use existing saved_targets[].place_ee_xy / surface_center_xy instead"
                    )
                elif clipped_edge:
                    compact["warning"] = clip_hint
                else:
                    compact["phase_note"] = (
                        "holding_likely=true (carry/place phase): center held object over target XY "
                        "and lower vertically before gripper=0.0"
                    )
                    hold_notes = ctx.state_notes()
                    for k in ("carry_step_limit_m", "carry_world_z"):
                        if k in hold_notes:
                            compact[k] = hold_notes[k]
                    if camera == "birdview" and isinstance(center, list) and len(center) == 3:
                        surf_xy = (
                            anchor_pt[:2]
                            if (isinstance(anchor_pt, list) and payload.get("fg_is_solid") is True)
                            else [round(float(center[0]), 4), round(float(center[1]), 4)]
                        )
                        compact["surface_center_xy"] = surf_xy
                        compact["surface_top_z"] = round(top_z, 4)
            elif clipped_edge and not on_arm:
                compact["warning"] = clip_hint
            elif slanted_uneven and not on_arm:
                compact["warning"] = (
                    "uneven_or_slanted_surface: height drops >=0.022 m from top_z to center_3d "
                    "(not a flat horizontal surface); check agentview to confirm destination identity "
                    "and re-query a flat fixture top in birdview (FRONT +X is bottom y_px)"
                )
            elif not on_arm:
                if is_fixture:
                    compact["surface_center_xy"] = [
                        round(float(center[0]), 4),
                        round(float(center[1]), 4),
                    ]
                    compact["surface_top_z"] = round(top_z, 4)
                else:
                    near_tall = False
                    if camera == "robot0_eye_in_hand":
                        probe_xy = (
                            anchor_pt[:2]
                            if isinstance(anchor_pt, list)
                            else (center[:2] if isinstance(center, list) else None)
                        )
                        near_tall = ctx.current_tilt_deg > 20.0 or (
                            isinstance(probe_xy, list)
                            and any(
                                t.get("tall")
                                and (t["world_xyz"][0] - float(probe_xy[0])) ** 2
                                + (t["world_xyz"][1] - float(probe_xy[1])) ** 2
                                < 0.08**2
                                for t in ctx.saved_targets
                            )
                        )
                    is_tall_skill = span >= 0.10 or near_tall
                    if camera == "agentview":
                        compact["warning"] = (
                            "oblique_front_view (+X biased surface, rough XY only): DO NOT approach/grasp "
                            "or infer top-down skill from agentview; move arm clear (>=0.14 m aside and "
                            "+0.15 m UP), call observe({}), then read_depth birdview. Match foreground "
                            "(+X = bottom y_px in birdview) vs rear (-X = top y_px in birdview)!"
                        )
                    else:
                        compact["applicable_skill"] = (
                            _SKILL_CARDS["tall_side"] if is_tall_skill else _SKILL_CARDS["low_or_hollow"]
                        )
            else:
                compact["warning"] = (
                    "probe_hit_robot_arm (on_robot=true): avoid clicking the grey robot arm; "
                    "re-aim a tighter ~16x16 px birdview box away from the arm, use agentview visually "
                    "to disambiguate neighbor objects without moving the arm, and only lift/shift aside "
                    "if the grasp target itself is completely occluded under the wrist"
                )
    if payload.get("outcome") in ("completed", "ok"):
        on_robot = {
            k: payload[k]
            for k in ("center_on_robot", "closest_on_robot")
            if k in payload
        } or None
        conflict = compact.get("surface", {}).get("agreement") == "conflict"
        if conflict:
            compact.pop("applicable_skill", None)
            compact["warning"] = "Views disagree. Re-identify this object before moving."
        ring_key = "tilted_ring" if payload.get("tilted_ring") else "recessed_ring"
        if ((ctx.assisted or ctx.adaptive) and camera == "birdview" and args.get("intent") == "transport"
                and not conflict and not ctx.holding_likely and payload.get(ring_key)):
            wider = _rim_window(region, ctx.grounding.images.get(camera))
            check = {}
            if wider and (ctx.recovery.depth_left or 0) >= 5:
                check = await _depth_sample(ctx, camera, wider)
                ctx.recovery.events["recess_check"] += 1
            hint = recessed_contact(
                payload, check, ctx.current_floor_z, ctx.jaw_travel, ctx.current_gripper_ratio
            )
            ctx.log({"type": "recess_check", "turn": ctx.turns, "kind": ring_key,
                     "inner": payload[ring_key], "outer": check.get(ring_key), "contact": hint})
            if not hint:
                compact["warning"] = "unverified_recess: rim or finger space is uncertain"
                clipped_edge = True
                compact.pop("geom_hint", None)
            else:
                # Preserve the actual highest surface and the original sensor
                # reading. Only the confirmed grasp uses the inner rim.
                compact.pop("warning", None)
                compact["geom_hint"] = hint
                compact["fg_center_xy"] = payload[ring_key]["center_xy"]
                anchor_pt = [*compact["fg_center_xy"], hint["pinch_z"]]
                is_concave_rim = True
                clipped_edge = slanted_uneven = is_tall_skill = False
        if not (conflict or hit_held or clipped_edge or slanted_uneven) and camera != "agentview":
            ctx.note_depth(
                ctx.turns,
                camera,
                payload.get("center_3d"),
                payload.get("closest_3d"),
                payload.get("rel"),
                on_robot=on_robot,
                anchor=anchor_pt,
                concave_rim=is_concave_rim,
                tall=is_tall_skill,
                label=compact.get("surface", {}).get("hypothesis"),
                contact=compact.get("geom_hint", {}).get("contact_xyz"),
            )
    ctx.consecutive_depth_calls += 1
    if ctx.consecutive_depth_calls >= 4:
        compact["hint"] = (
            f"{ctx.consecutive_depth_calls} consecutive read_depth calls without moving; "
            "use saved_targets/closest_3d to act, or call observe first."
        )
    ctx.messages.append(
        {"role": "tool", "tool_call_id": call_id, "content": json.dumps(compact, ensure_ascii=False)}
    )
    return False


async def _handle_survey(ctx, call_id, args):
    """Move an initially empty hand out of the overhead view, then refresh candidates."""
    if ctx.actions or ctx.holding_likely or ctx.direct_control or not ctx.current_ee_pos:
        return _defer_macro(ctx, call_id, "survey_requires_initial_free_hand")
    x, y, z = ctx.current_ee_pos
    ctx.surveyed = True
    direction = -1 if args.get("direction") == "-Y" else 1
    retreat = args.get("direction") == "-X" or (ctx.requires_container and "direction" not in args)
    done = await _handle_servo_to(
        ctx,
        call_id,
        {
            "x": x - 0.14 if retreat else x,
            "y": y if retreat else y + direction * 0.17,
            "z": z + 0.12,
            "step_limit_m": 0.05,
            "max_acts": 5,
        },
    )
    if not done:
        # Keep one matching tool result and append the new visual observation.
        previous = len(ctx.messages)
        await _handle_observe(ctx, call_id, {})
        del ctx.messages[previous]
    return done


def _container_destination(instruction):
    # Qualify the placement verb and exclude spatial descriptions like "in front of".
    clause = re.search(r"\b(?:put|place|drop|set)\b([^.,;]*)", instruction.casefold())
    if not clause:
        return False
    preps = re.findall(
        r"\b(?:in front of|in (?:the )?(?:corner|middle|center|back|front)|into|inside|in|on|onto)\b",
        clause[1],
    )
    return bool(preps and preps[-1] in {"into", "inside", "in"})


def _thin_preview(points, ee, candidates=None):
    """Pick a viewing position for flat items, never an object identity."""
    if not ee:
        return None
    similar = [k for k, (_, h) in points.items()
               if any(j != k and abs(h - other) <= h * 0.2 for j, (_, other) in points.items())]
    if not similar and candidates:
        # Packages with the same visible footprint can differ in thickness.
        similar = [
            k for k in points if k in candidates and any(
                j != k and item["shape"] == "low"
                and abs(item["window_px"] - candidates[k]["window_px"]) <= 2
                for j, item in candidates.items()
            )
        ]
    return min(similar, key=lambda k: sum((a-b)**2 for a,b in zip(ee, points[k][0], strict=True)),
               default=None)


def _match_region(box, regions):
    matches = [k for k, b in regions.items()
               if all(abs(b[d]-box[d]) <= 2 for d in ("x0", "x1", "y0", "y1"))]
    return matches[0] if len(matches) == 1 else None


def _surface_anchor(ground, box):
    """Use one live overhead extremum as a position hint, never an identity."""
    sample = ground.cache.get(("birdview", json.dumps(box, sort_keys=True)), {})
    if (ground.step is None or sample.get("step") != ground.step
            or sample.get("outcome") != "completed" or not sample.get("camera_pose")
            or sample.get("center_on_robot") or sample.get("closest_on_robot")):
        return None
    point = xyz(sample.get("closest_3d"))
    if point:
        return ground.step, sample["camera_pose"], point
    return None


def _rechecked_roles(ctx, previous):
    """Report unique fresh measurements at the two earlier selected locations."""
    matches = {}
    for role, (old_box, old) in zip(("source", "destination"), previous, strict=True):
        tag = _match_region(old_box, ctx.visual_regions)
        if not old or not tag or tag not in ctx.measured_candidates:
            continue
        fresh = _surface_anchor(ctx.grounding, ctx.visual_regions[tag])
        if (fresh and fresh[0] > old[0] and fresh[1] == old[1]
                and math.dist(fresh[2], old[2]) <= 0.005):
            matches[role] = tag
    return matches if len(set(matches.values())) == len(matches) else {}


def _preview_order(boxes, measured, chosen, current):
    """Old regions can prioritize a recheck. They cannot supply current depth."""
    ranked = {}
    for old, item in measured.items():
        tag = _match_region(boxes[old], current)
        if tag is None:
            continue
        if old == chosen:
            ranked[tag] = 0
        elif item["shape"] in {"raised ring", "inclined surface"}:
            ranked[tag] = 1
        elif item["shape"] in {"low", "tall"}:
            ranked[tag] = 2
    target = boxes[chosen]

    def priority(tag):
        box = current[tag]
        distance = sum((box[k] - target[k]) ** 2 for k in ("x0", "y0", "x1", "y1"))
        return ranked.get(tag, 3), distance

    return sorted(current, key=priority)


def _evidence_probe(ctx):
    """Share the observation cache and budget without selecting a manipulation target."""
    probe = _DriverContext(ctx.session, [], ctx.log, current_ee_pos=ctx.current_ee_pos)
    probe.turns, probe.current_floor_z = ctx.turns, ctx.current_floor_z
    probe.grounding, probe.recovery = ctx.grounding, ctx.recovery
    return probe


async def _depth_sample(ctx, camera, patch):
    """Only completed, current-frame depth samples enter the shared cache."""
    probe = _evidence_probe(ctx)
    probe.direct_control = True
    await _handle_read_depth(probe, "probe", {"camera": camera, "region": patch})
    return ctx.grounding.cache.get((camera, json.dumps(patch, sort_keys=True)), {})


async def _recheck_carry(ctx):
    """A settling grip permits one vertical test before any more transport."""
    effect, remaining = ctx.effect, ctx.recovery
    camera = f"{effect.arm}_eye_in_hand"
    ratio = ctx.current_gripper_ratio
    if (effect.state != "uncertain" or not effect.held or effect.lift_ratio is None
            or not ctx.holding_likely or not ctx.current_ee_pos or not isinstance(ratio, (int, float))
            or not 0 < ratio < 0.965 or remaining.events["carry_check"]
            or (remaining.remaining or 0) < 5 or (remaining.depth_left or 0) < 2):
        return None, False
    region = wrist_probe(ctx.grounding.images.get(camera), prefer_texture=True)
    if not region:
        return None, False
    remaining.events["carry_check"] += 1
    before = await _depth_sample(ctx, camera, region)
    if not before or before.get("closest_on_robot") or before.get("center_on_robot"):
        return None, False
    baseline = (tuple(ctx.current_ee_pos), ratio)
    command = {effect.arm: {"delta_pos": [0.0, 0.0, 0.03], "gripper": 1.0}}
    feedback, done = await _step_mcp_act(ctx, {"arms": command})
    if done or feedback["outcome"] == "rejected" or effect.state != "uncertain":
        return feedback, done
    after = await _depth_sample(ctx, camera, region)
    evidence = effect.check_lift_depth(before, after, ctx.current_gripper_ratio, recheck=baseline)
    ctx.log({"type": "carry_check", "turn": ctx.turns, "evidence": evidence})
    if ctx.adaptive and effect.carry_supported:
        ctx.adaptive.monitor.mark(ctx, effect.arm, "grip", "confirmed",
                                  ratio=ctx.current_gripper_ratio, method="vertical depth check")
    feedback["effect"] = effect.summary()
    return feedback, False


async def _measure_candidate(ctx, tag, centers, thin):
    region = ctx.visual_regions[tag]
    probe = _evidence_probe(ctx)
    await _handle_read_depth(probe, "probe", {"camera": "birdview", "region": region})
    data = json.loads(probe.messages[-1]["content"])
    hint = data.get("geom_hint", {})
    height = hint.get("height_span_m", 0)
    if data.get("outcome") != "completed" or data.get("center_on_robot") or data.get("closest_on_robot"):
        kind = "occluded"
    elif hint.get("slanted_drop_m"):
        kind = "inclined surface"
    elif data.get("raised_ring") or data.get("tilted_ring"):
        kind = "raised ring"
    elif height < 0.012:
        kind = "flat"
    elif height < 0.10:
        kind = "low"
    elif height < 0.25 and "mid_z" in hint:
        kind = "tall"
    else:
        kind = "structure"
    if kind in ("low", "tall") and data.get("center_3d"):
        point = data["center_3d"]
        centers[tag] = [*data.get("fg_center_xy", point[:2]), hint.get("mid_z", point[2]-height/2)]
    if kind == "low" and height <= 0.045 and data.get("fg_center_xy") and "pinch_z" in hint:
        thin[tag] = ([*data["fg_center_xy"], hint["pinch_z"]], height)
    ctx.measured_candidates[tag] = {
        "shape": kind, "height_m": height,
        "window_px": region["x1"]-region["x0"]+1,
    }
    if (ctx.adaptive and ctx.adaptive.pick == "top_rim" and kind in ("flat", "low")
            and adaptive.unsupported_rim(data, ctx.grounding.step)):
        ctx.adaptive.rejected_rims.add(tag)
    top = xyz(data.get("closest_3d"))
    arm = ctx.grounding.heights.get("robot0")
    if arm and top and kind not in ("occluded", "structure"):
        ctx.measured_candidates[tag]["ee_z_above_top_m"] = round(arm["ee_z_world_m"] - top[2], 4)
    return data


def _context_centers(ctx):
    """Find live surface anchors for showing the surroundings of a stacked object."""
    centers = {}
    for tag, item in ctx.measured_candidates.items():
        if item["shape"] not in {"raised ring", "inclined surface", "low", "tall"}:
            continue
        key = ("birdview", json.dumps(ctx.visual_regions[tag], sort_keys=True))
        sample = ctx.grounding.cache.get(key, {})
        p = xyz(sample.get("center_3d"))
        if (p and ctx.grounding.step is not None and sample.get("step") == ctx.grounding.step
                and not sample.get("center_on_robot") and not sample.get("closest_on_robot")):
            centers[tag] = p
    return centers


async def _verify_front(ctx, centers, *, priority=None, context_only=False):
    front = ctx.grounding.images.get("agentview")
    reserve = 4
    if context_only:
        # A completed survey no longer needs to reserve a second view.
        reserve = 7 if ctx.recovery.events["edge_survey"] else 11
    if front and centers and (ctx.recovery.depth_left or 0) > reserve:
        probe = _evidence_probe(ctx)
        with Image.open(io.BytesIO(base64.b64decode(front))) as img:
            u, v = img.width//2, img.height//2
        region = dict(x0=u-2, y0=v-2, x1=u+2, y1=v+2)
        await _handle_read_depth(probe, "calibrate", {"camera": "agentview", "region": region})
        key = ("agentview", json.dumps(region, sort_keys=True))
        pose = ctx.grounding.cache.get(key, {}).get("camera_pose")
        boxes = front_projections(img.size, pose, centers)
        visibility = dict.fromkeys(centers, "unverified")
        order = sorted(boxes, key=lambda key: key != priority)
        if context_only:
            order = sorted(order, key=lambda k: ctx.measured_candidates[k]["shape"] in ("low", "tall"))[:3]
        for tag in order:
            x, y = boxes[tag]
            if (ctx.recovery.depth_left or 0) <= reserve:
                break
            patch = dict(x0=max(0, x-2), y0=max(0, y-2), x1=min(img.width-1, x+2), y1=min(img.height-1, y+2))
            await _handle_read_depth(probe, "verify", {"camera": "agentview", "region": patch})
            key = ("agentview", json.dumps(patch, sort_keys=True))
            sample = ctx.grounding.cache.get(key, {})
            visibility[tag] = front_visibility(
                tag, boxes, img.size, centers[tag], sample, ctx.grounding.step
            )
        if context_only:
            # Additional visual context does not authorize a source or exclude
            # other objects from consideration.
            ctx.context_pixels = {k: boxes[k] for k in order if visibility[k] == "visible"}
            ctx.log({"type": "front_context", "step": ctx.grounding.step, "visibility": visibility,
                     "pixels": dict(ctx.context_pixels)})
            return None
        ctx.front_pixels, ctx.visibility = boxes, visibility
        if priority is not None:
            return None
        visible = {k: point for k, point in centers.items() if ctx.visibility[k] == "visible"}
        return front_sheet(front, pose, visible)
    return None


async def _prepare_transfer(ctx, call_id, args, *, resurvey=False, direction=None, recheck=()):
    """Separate visual shape choice from localization, then measure visible candidates."""
    plan = args.get("grasp")
    if (ctx.actions or (ctx.grasp_plan and not resurvey) or ctx.direct_control
            or plan not in ("top", "side", "manual")):
        return _defer_macro(ctx, call_id, "already prepared or invalid grasp")
    ctx.grasp_plan = plan
    ctx.inclined = args.get("inclined") is True
    if plan == "manual":
        ctx.messages.append({"role": "tool", "tool_call_id": call_id, "content": "Use individual tools."})
        return False
    survey = resurvey or plan == "side" or ctx.requires_container
    previous_locations = [(box, _surface_anchor(ctx.grounding, box)) for box in recheck]
    if survey:
        previous = len(ctx.messages)
        if await _handle_survey(ctx, call_id, {"direction": direction} if direction else {}):
            return True
        del ctx.messages[previous]
    thin = {}
    centers = {}
    blocked = set()
    # Probe only live regions and leave depth headroom for corrections.
    regions = ctx.visual_regions.items()
    if len(ctx.visual_regions) > 8 and (plan == "top" or ctx.requires_container) and not ctx.requires_between:
        with Image.open(io.BytesIO(base64.b64decode(ctx.grounding.images["birdview"]))) as overhead:
            w, h = overhead.size
        regions = sorted(regions, key=lambda pair: (
            (pair[1]["x0"]+pair[1]["x1"]-w)**2 + (pair[1]["y0"]+pair[1]["y1"]-h)**2
        ))
    if recheck:
        # A previous location prioritizes a fresh measurement only. The
        # caller must still bind both roles again using the new image.
        priority = {_match_region(box, ctx.visual_regions) for box in recheck}
        regions = sorted(regions, key=lambda pair: pair[0] not in priority)
    for tag, _ in regions:
        # An occluded sweep may need another full set of path windows,
        # plus independent lift evidence. Leave that budget for the route.
        if recheck and len(ctx.measured_candidates) >= 2 and (ctx.recovery.depth_left or 0) <= 9:
            break
        if ctx.recovery.depth_left is None or ctx.recovery.depth_left <= 4:
            break
        if len(ctx.measured_candidates) >= 8:
            # Spend the bounded extension only on incomplete container views.
            if (not ctx.requires_container or len(ctx.measured_candidates) >= 12
                    or (centers and any(c["shape"] == "raised ring"
                                        for c in ctx.measured_candidates.values()))):
                break
        sample = await _measure_candidate(ctx, tag, centers, thin)
        if (not survey and not ctx.requires_between and _can_clear_view(ctx)
                and (move := edge_survey_direction(
                    sample, ctx.current_ee_pos, ctx.current_floor_z, ctx.grounding.step
                )) and has_textured_peer(ctx.grounding.images.get("birdview"), ctx.visual_regions[tag])):
            # Show both the partially hidden item and its rivals before the
            # choice. Do not let a visible neighbor win by default.
            ctx.recovery.events["edge_survey"] += 1
            ctx.log({"type": "edge_survey", "turn": ctx.turns, "step": ctx.grounding.step,
                     "direction": move, "center": sample["center_3d"], "ee": ctx.current_ee_pos})
            return await _prepare_transfer(ctx, call_id, args, resurvey=True, direction=move)
        if ctx.adaptive and not survey and not ctx.requires_between and _can_clear_view(ctx):
            move = adaptive.jaw_survey(ctx, sample)
            edge = edge_survey_direction(
                sample, ctx.current_ee_pos, ctx.current_floor_z, ctx.grounding.step
            )
            # A visible competing object beside a partial surface can win by
            # default if the hand masks the requested rim. Retract away from both.
            protect_edge = bool(edge and centers and ctx.adaptive.pick == "top_rim"
                                and not any(c["shape"] == "raised ring"
                                            for c in ctx.measured_candidates.values()))
            if move or adaptive.obscured(ctx.grounding, sample, blocked, len(ctx.measured_candidates),
                                         protect_edge=protect_edge):
                direction = move or ("-X" if edge else "+Y")
                ctx.log({"type": "jaw_survey" if move else "blocked_view",
                         "turn": ctx.turns, "step": ctx.grounding.step, "blocked": len(blocked),
                         "direction": direction, "width_m": sample.get("geom_hint", {}).get("span_y_m"),
                         "opening_m": ctx.jaw_travel, "closure": ctx.current_gripper_ratio})
                return await _prepare_transfer(ctx, call_id, args, resurvey=True, direction=direction)
    if (ctx.adaptive and not survey and adaptive.needs_rim_view(ctx, blocked)
            and _can_clear_view(ctx)):
        ctx.log({"type": "missing_rim_recheck", "turn": ctx.turns, "step": ctx.grounding.step,
                 "blocked": len(blocked), "depth_left": ctx.recovery.depth_left})
        return await _prepare_transfer(ctx, call_id, args, resurvey=True, direction="+Y")
    preview = None
    wrist_refreshed = False
    detail = []
    if ctx.adaptive and not ctx.requires_between and not ctx.requires_container:
        extra = await adaptive.recover_rims(ctx, _depth_sample)
        if not extra:
            extra = await adaptive.split_supports(ctx, _depth_sample)
        if extra:
            before = ctx.visual_regions.copy()
            ctx.adaptive.additional = extra
            refreshed = _indexed_observation(ctx, {"step": ctx.grounding.step,
                                                   "proprio": {"arms": ctx.observed_arms}},
                                             ctx.grounding.images)
            if not before.items() <= ctx.visual_regions.items():
                raise adaptive.Interrupted("The current image index changed. Inspect again.")
            added = [k for k in ctx.visual_regions if k not in before]
            for tag in added:
                await _measure_candidate(ctx, tag, centers, thin)
            ctx.log({"type": "index_extension", "turn": ctx.turns, "frame": ctx.adaptive.frame,
                     "added": added, "step": ctx.grounding.step})
            if survey and ctx.messages[-1]["role"] == "user":
                ctx.messages[-1] = {"role": "user", "content": refreshed}
            else:
                detail.append({"role": "user", "content": refreshed})
    inspect_flat = args.get("inspect_thin") is True or (plan == "top" and ctx.requires_container)
    if (inspect_flat and not ctx.holding_likely and not ctx.requires_between
            and (ctx.recovery.remaining is None or ctx.recovery.remaining >= 36)
            and "robot0_eye_in_hand" in ctx.grounding.images
            and (chosen := _thin_preview(thin, ctx.current_ee_pos, ctx.measured_candidates))):
        boxes = dict(ctx.visual_regions)
        measured = dict(ctx.measured_candidates)
        (x, y, z), _ = thin[chosen]
        previous = len(ctx.messages)
        if await _handle_servo_to(ctx, call_id, {
            "x": x - 0.16, "y": y, "z": z + 0.19, "max_acts": 5, "step_limit_m": 0.05,
        }):
            return True
        await _handle_observe(ctx, call_id, {})
        detail = [ctx.messages.pop()]
        wrist_refreshed = True
        del ctx.messages[previous:]
        ctx.surveyed = True
        centers = {}
        ctx.measured_candidates.clear()
        # Recheck the new frame, including newly visible alternatives. Leave
        # depth for front correspondence, final localization and lift evidence.
        for tag in _preview_order(boxes, measured, chosen, ctx.visual_regions)[:5]:
            if (ctx.recovery.depth_left or 0) <= 9:
                break
            await _measure_candidate(ctx, tag, centers, {})
        preview = _match_region(boxes[chosen], ctx.visual_regions)
        wrist = ctx.grounding.images.get("robot0_eye_in_hand")
        if preview and wrist and abs(ctx.current_ee_pos[1]-y) < 0.015:
            img = Image.open(io.BytesIO(base64.b64decode(wrist)))
            w, h = img.size
            crop = img.crop((w//4, 0, 3*w//4, h//2)).transpose(Image.Transpose.ROTATE_90)
            buf = io.BytesIO()
            crop.resize((256, 256)).save(buf, format="PNG")
            encoded = base64.b64encode(buf.getvalue()).decode("ascii")
            detail[0]["content"].extend([
                {"type": "text", "text": f"Wrist detail aimed at {preview}. It may be a rival. "
                 "Quote readable text in your cue or contrast. Do not invent text."},
                {"type": "image_url", "image_url": {"url": f"data:image/png;base64,{encoded}"}},
            ])
    ctx.candidate_centers = centers
    if plan == "top" and not ctx.requires_between and not ctx.requires_container:
        anchors = _context_centers(ctx)
        if len(anchors) > 1:
            await _verify_front(ctx, anchors, context_only=True)
    if ctx.requires_container:
        sheet = await _verify_front(ctx, centers)
        if sheet:
            if not detail:
                detail.append({"role": "user", "content": []})
            detail[0]["content"].extend([
                {"type": "text", "text": "Front crops by current letter. Read labels first. Check shape "
                 "at each crop center. Check for occlusion."},
                {"type": "image_url", "image_url": {"url": f"data:image/png;base64,{sheet}"}},
            ])
    evidence = {
        "visibility": dict(ctx.visibility),
        "context_letters": list(ctx.context_pixels),
        "unmeasured": sorted(ctx.visual_regions.keys() - ctx.measured_candidates.keys()),
        "preview": preview,
        "grasp": plan,
        "inclined": ctx.inclined,
        "current_candidates": dict(ctx.measured_candidates),
        "next": "Select from fresh letters. For competing candidates include cue, alternative and contrast.",
    }
    if resurvey:
        evidence["previous_issue"] = "The arm blocked the view. All earlier measurements and letters expired."
        if previous_locations and (matches := _rechecked_roles(ctx, previous_locations)):
            evidence["remeasured_locations"] = matches
            evidence["next"] = ("New labels at previously selected locations agree within 5 mm. "
                                "Check each match against the image and instruction before reselecting. "
                                "A location cannot confirm identity. You can change either choice.")
            ctx.log({"type": "location_recheck", "turn": ctx.turns, "step": ctx.grounding.step,
                     "matches": matches})
    ctx.log({"type": "prepared", "turn": ctx.turns, "step": ctx.grounding.step, **evidence})
    ctx.messages.append({"role": "tool", "tool_call_id": call_id, "content": json.dumps(evidence)})
    if survey and ctx.messages[-2]["role"] == "user":
        refreshed = ctx.messages.pop(-2)
        if not wrist_refreshed:
            if detail:
                refreshed["content"].extend(detail[0]["content"])
            detail = [refreshed]
    ctx.messages.extend(detail)
    return False


def _can_clear_view(ctx):
    recovery = ctx.recovery
    return bool(
        ctx.grasp_plan in ("top", "side") and not ctx.direct_control and ctx.current_ee_pos
        and not ctx.actions and not ctx.holding_likely and not ctx.surveyed and not recovery.refresh_used
        and (recovery.depth_left or 0) >= 6
        and all(recovery.fits(g, ctx.requires_container, reserve=5) for g in ("top", "side"))
    )


def _release_incomplete(ratio, outcome):
    return outcome in ("completed", "partial") and isinstance(ratio, (int, float)) and ratio > 0.15


def _carry_stride(ctx, waypoints):
    """Plan the ascent and traverse together, reserving descent and release."""
    ratio = ctx.current_gripper_ratio
    if (not ctx.effect.carry_supported or ctx.effect.lift_ratio is None
            or not isinstance(ratio, (int, float)) or not 0 < ratio < .965
            or abs(ratio - ctx.effect.lift_ratio) > .03 or len(waypoints) != 3):
        return None
    origin = ctx.current_ee_pos
    spans = []
    for point in waypoints:
        spans.append(max(abs(a-b) for a, b in zip(origin, point, strict=True)))
        origin = point
    available = (ctx.recovery.remaining or 0) - math.ceil(spans[2]/.035) - 1
    slow = sum(math.ceil(s/.035) for s in spans[:2])
    fast = sum(math.ceil(s/.05) for s in spans[:2])
    if fast <= available < slow:
        return .05
    return None


def _top_carry_step(ctx, hint, *, descent=0.0, lateral=0.0):
    """Use more of the available travel only with stable lift evidence."""
    ratio = ctx.current_gripper_ratio
    if (not ctx.effect.carry_supported or ctx.effect.lift_ratio is None
            or not isinstance(ratio, (int, float)) or not 0 < ratio < 0.965):
        return 0.035
    change = abs(ratio - ctx.effect.lift_ratio)
    if change > 0.03:
        # A rim can rotate into a stable pinch. Keep the original slip
        # threshold and require three consecutive settled, closed readings.
        recent = ctx.action_history[-3:]
        if (not hint.get("concave_rim") or change > 0.08 or len(recent) < 3
                or not all(a.get("gripper") == 1 and a.get("outcome") in ("completed", "partial")
                           and isinstance(a.get("gripper_ratio"), (float, int))
                           and abs(a["gripper_ratio"] - ratio) <= 0.005 for a in recent)):
            return 0.035
    if (ctx.grasped_target_id and ctx.held_center_offset_xy is None
            and not hint.get("concave_rim") and ratio < 0.70):
        return 0.045
    if descent > 0.25 and lateral <= 0.012:
        return 0.045
    if lateral > 12 * 0.035:
        return 0.04
    return 0.035


def _carry_z(ctx, contact_z, destination_z, clearance, *, angled):
    """Enforce the same work-surface reference in planning and feedback."""
    target = max(contact_z, destination_z) + clearance
    if angled and ctx.current_floor_z is not None:
        target = max(target, ctx.current_floor_z + ctx.required_tall_clearance())
    return target


def _competitors(ctx, source, dest):
    if ctx.requires_between or not ctx.grasp_plan:
        return []
    plausible = {"low", "tall"}
    if not ctx.requires_container:
        plausible.add("raised ring")
    return [tag for tag, item in ctx.measured_candidates.items()
            if tag not in (source, dest) and item["shape"] in plausible]


def _identity_issue(ctx, source, dest, args):
    check_front = bool(ctx.visibility) or (ctx.requires_container and "agentview" in ctx.grounding.images)
    if check_front and ctx.visibility.get(source) != "visible":
        return "Source is not verified in the front view."
    if ctx.requires_container:
        rings = [tag for tag, item in ctx.measured_candidates.items() if item["shape"] == "raised ring"]
        if rings and dest not in rings:
            return "Check destination against measured rims: " + ", ".join(rings)
    if args.get("uncertain") is True:
        return "Selection unresolved."
    rivals = _competitors(ctx, source, dest)
    if not rivals:
        return None
    alt = str(args.get("alternative", "")).strip().upper()
    cue, contrast = (args.get(key) for key in ("cue", "contrast"))
    evidence = {
        " ".join(value.casefold().split()).strip(" .!?")
        for value in (cue, contrast) if isinstance(value, str)
    }
    # A silhouette can be a useful visual comparison even when its depth
    # window spans a stack or is too wide to grasp. This grants no motion.
    visual_rival = (alt in ctx.visual_regions and alt not in (source, dest)
                    and ctx.measured_candidates.get(alt, {}).get("shape") != "occluded")
    if ((alt not in rivals and not visual_rival) or len(evidence) != 2
            or any(len(v) < 3 or v in {"unknown", "uncertain", "unsure", "none", "n/a", "not sure"}
                   for v in evidence)):
        return f"Give a visible cue and contrast it with one of {rivals}."
    return None


async def _inspect_selection(ctx, call_id, source, issue):
    """Collect missing evidence once. Do not limit reconsideration to the model's shortlist."""
    recovery = ctx.recovery
    if recovery.refresh_used or not any(recovery.fits(g, ctx.requires_container) for g in ("top", "side")):
        recovery.stop_reason = "unresolved_selection"
        return True
    recovery.refresh_used = True
    recovery.events["inspect_selection"] += 1
    centers = ctx.candidate_centers
    if source not in ctx.measured_candidates and (recovery.depth_left or 0) >= 7:
        await _measure_candidate(ctx, source, centers, {})
        if source in centers:
            # Check the new projection against all existing ones, including overlaps.
            await _verify_front(ctx, centers, priority=source)
    evidence = {
        "step": ctx.grounding.step, "requested": source,
        "context_letters": list(ctx.context_pixels),
        "current_candidates": dict(ctx.measured_candidates), "visibility": dict(ctx.visibility),
        "unmeasured": sorted(ctx.visual_regions.keys() - ctx.measured_candidates.keys()),
    }
    ctx.log({"type": "inspection", "turn": ctx.turns, **evidence})
    evidence["previous_issue"] = issue
    evidence["next"] = (
        "Reconsider all letters against the instruction. Visibility checks correspondence only. "
        "Use a supported match or finish if uncertain."
    )
    ctx.messages.append({"role": "tool", "tool_call_id": call_id, "content": json.dumps(evidence)})
    pixels = {**ctx.context_pixels, **ctx.front_pixels}
    visible = {**dict.fromkeys(ctx.context_pixels, "visible"), **ctx.visibility}
    sheet = comparison_sheet(ctx.grounding.images, ctx.visual_regions, pixels, visible)
    if sheet:
        ctx.messages.append({"role": "user", "content": [
            {"type": "text", "text": "All current letters. Left: overhead. Right: matching front view "
             "when available. A blank means missing evidence."},
            {"type": "image_url", "image_url": {"url": f"data:image/png;base64,{sheet}"}},
        ]})
    return False


def _rim_window(box, overhead):
    """Grow symmetrically within the 32-pixel depth limit, preserving the aim."""
    if not overhead or not box:
        return None
    with Image.open(io.BytesIO(base64.b64decode(overhead))) as image:
        expanded = dict(box)
        for axis, size in zip("xy", image.size, strict=True):
            lo, hi = box[axis+"0"], box[axis+"1"]
            pad = min(lo, size-1-hi, (32 - (hi-lo+1)) // 2)
            expanded[axis+"0"], expanded[axis+"1"] = lo-pad, hi+pad
    return expanded if expanded != box else None


def _same_container(original, wider, *, fragment=False):
    ring = wider.get("raised_ring")
    aim = original.get("center_3d")
    if (not ring or not aim or wider.get("outcome") != "completed" or wider.get("warning")
            or wider.get("surface", {}).get("state") != "measured"):
        return False
    # A neighboring rim cannot replace the selected destination.
    radius, center = ring["radius_m"], ring["center_xy"]
    offset = math.dist(aim[:2], center)
    inner = original.get("raised_ring")
    if fragment and inner and abs(inner["top_z"] - ring["top_z"]) > 0.005:
        return False
    if offset < 0.5 * radius:
        return True
    # A clipped arc can look like a small ring near the wall. The two
    # fitted walls must overlap at the same height. Both original points
    # must be inside the broader depression, away from its boundary.
    if not fragment or not inner or len(aim) != 3:
        return False
    gap = math.dist(inner["center_xy"], center)
    return (
        inner["radius_m"] < radius * 0.75
        and aim[2] <= ring["top_z"] - 0.025
        and gap + inner["radius_m"] >= radius
        and max(gap, offset) + 0.01 < radius
    )


async def _inspect_stack(ctx, tag, original):
    """A wide window may span a rim, a shelf below it and the background."""
    if (ctx.recovery.refresh_used or tag not in ctx.context_pixels
            or ctx.grasp_plan != "top" or ctx.holding_likely
            or (ctx.recovery.depth_left or 0) < 8):
        return False
    regions = inset_patches(ctx.visual_regions[tag])
    if not regions:
        return False
    outer, inner = [await _depth_sample(ctx, "birdview", box) for box in regions]
    if not matching_rims(original, outer, inner, ctx.current_floor_z):
        return False
    ctx.inspected_rim = (ctx.grounding.step, tag, regions[-1])
    ctx.recovery.events["stack_inspection"] += 1
    return True


def _support_evidence(args):
    cue = args.get("support_cue")
    if not isinstance(cue, str):
        return False
    cue = " ".join(cue.casefold().split()).strip(" .!?")
    return (len(cue) >= 5 and cue not in {"unknown", "uncertain", "unsure", "not sure"}
            and all(cue != " ".join(str(args.get(k, "")).casefold().split()).strip(" .!?")
                    for k in ("cue", "contrast")))


def _top_entry_x(x, wrist_x, hint):
    """Keep a thin, long part inside the jaws with less reach near the floor."""
    width, length = hint.get("span_y_m"), hint.get("span_x_m")
    if (not width or not length or hint.get("concave_rim")
            or hint.get("height_span_m", 1) >= 0.03 or length < max(0.05, 1.3 * width)):
        return x
    # The closing axis is Y. Stay within the middle third along X.
    offset = min(0.012, length / 6)
    return x + min(offset, max(-offset, wrist_x - x))


def _entry_clearance(hint):
    """Allow the measured half-width plus finger clearance at side entry."""
    width = hint.get("span_x_m")
    return max(0.03, width/2 + 0.012) if width else 0.04


async def _low_route(ctx, obj, goal):
    """Check the overhead corridor before shortening a rim grasp's time in air."""
    ring = obj.get("raised_ring")
    image = ctx.grounding.images.get("birdview")
    if (not ring or not image or not goal.get("center_3d") or ctx.current_floor_z is None
            or obj.get("geom_hint", {}).get("height_span_m", 1) > 0.065):
        return False
    pose = next((data.get("camera_pose") for (camera, _), data in ctx.grounding.cache.items()
                 if camera == "birdview" and data.get("camera_pose")), None)
    ceiling = ctx.current_floor_z + 0.07
    with Image.open(io.BytesIO(base64.b64decode(image))) as frame:
        regions = sweep_windows(frame.size, pose, ring["center_xy"], goal["center_3d"],
                                ring["radius_m"] + 0.008, ceiling)
    if not regions or (ctx.recovery.depth_left or 0) < len(regions) + 3:
        return False
    for region in regions:
        sample = await _depth_sample(ctx, "birdview", region)
        if (not sample or sample.get("center_on_robot") or sample.get("closest_on_robot")
                or not sample.get("closest_3d")
                or not ctx.current_floor_z - 0.01 <= sample["closest_3d"][2] <= ceiling):
            return False
    return True


def _support_window(box, reading):
    """Recheck the same aim inside a shallow, edge-clipped support."""
    center = reading.get("center_3d")
    span = reading.get("geom_hint", {}).get("height_span_m")
    if (not center or span is None or span > 0.025
            or reading.get("surface", {}).get("state") != "measured"
            or reading.get("center_on_robot") or reading.get("closest_on_robot")):
        return None
    half = min(box["x1"]-box["x0"], box["y1"]-box["y0"]) // 4
    if half < 3:
        return None
    x, y = ((box[axis+"0"]+box[axis+"1"]) // 2 for axis in "xy")
    return dict(x0=x-half, x1=x+half, y0=y-half, y1=y+half)


def _same_support(original, inner):
    """The inner patch must be level, at the original aim, above the background."""
    a, b = original.get("center_3d"), inner.get("center_3d")
    floor = original.get("full_min_z")
    return bool(
        a and b and floor is not None and a[2] >= floor + 0.003
        and sum((u-v)**2 for u, v in zip(a, b, strict=True)) <= 0.002**2
        and inner.get("surface", {}).get("state") == "measured"
        and inner.get("geom_hint", {}).get("height_span_m", 1) <= 0.004
        and not inner.get("warning") and inner.get("outcome") == "completed"
    )


async def _handle_transfer(ctx, call_id, args):
    return await _execute_contact(ctx, call_id, args)


async def _execute_contact(ctx, call_id, args):
    """Compose existing assisted tools. A failed precondition returns control immediately."""
    source, dest = (str(args.get(k, "")).upper() for k in ("source", "destination"))
    agent_led = bool(ctx.adaptive and ctx.adaptive.agent_led)
    start = ctx.actions

    def finish(reason, done=False, *, evidence=None):
        ctx.recovery.transfer_cost = max(ctx.recovery.transfer_cost, ctx.actions - start)
        if not done and ctx.actions == start and ctx.grasp_plan in ("top", "side"):
            if ctx.adaptive:
                ctx.adaptive.failures += 1
                ctx.adaptive.last_correction = reason
                if ctx.adaptive.failures >= 3:
                    ctx.recovery.stop_reason = "unresolved_selection"
                    done = True
            else:
                done = ctx.recovery.reject_transfer(ctx.grounding.step)
        report = {
            "stage": reason,
            "accepted_actions": ctx.actions - start,
            "state_notes": ctx.state_notes(),
            "ee_pos": ctx.current_ee_pos,
        }
        if agent_led and evidence:
            report["interruption"] = evidence
        ctx.messages.append({"role": "tool", "tool_call_id": call_id, "content": json.dumps(report)})
        ctx.log(
            {"type": "transfer_result", "stage": reason, "turn": ctx.turns, "actions": ctx.actions - start}
        )
        if ctx.actions > start and not done and not agent_led:
            _show_grasp_check(ctx, reason)
        return done

    if (
        ctx.direct_control
        or ctx.holding_likely
        or ctx.current_tilt_deg > 15
        or source == dest
        or not {source, dest}.issubset(ctx.visual_regions)
    ):
        return finish("need two distinct current candidates and a free top-down gripper")
    if ctx.measured_candidates.get(dest,{}).get("shape") == "inclined surface":
        widths = {tag: item["window_px"] for tag,item in ctx.measured_candidates.items()
                  if item["shape"] == "inclined surface"}
        largest = max(widths, key=widths.get)
        if widths[dest] < 0.5 * widths[largest]:
            return finish(f"Selected a narrow edge. Inspect the broader supporting surface {largest}.")
    if ctx.adaptive and agent.contact_key(ctx, source) in ctx.adaptive.rejected_rims:
        return finish(f"No graspable inner wall at {source}. Recheck the source against the visible "
                      "rims. Keep the destination if correct or change strategy.")
    if dialogue.compact_receiver(ctx, source, dest):
        ctx.adaptive.small_receiver = dest
        ctx.log({"type": "selection_deferred", "turn": ctx.turns, "source": source,
                 "destination": dest, "reason": "two small raised patches"})
        return finish(f"Both {source} and {dest} are small raised patches. Recheck where to place "
                      "the item. Confirm stacking only if the instruction asks for it.")
    if ctx.requires_between or args.get("between"):
        relations = between_candidates(ctx.visual_regions)
        refs = args.get("between")
        if (
            not isinstance(refs, list)
            or len(refs) != 2
            or source not in relations
            or sorted(str(x).upper() for x in refs) != relations[source]
        ):
            return finish(f"check source relation. Middle letter and bracketing pair: {relations}")
    if ctx.grasp_plan in ("side", "top"):
        if not any(ctx.recovery.fits(g, ctx.requires_container) for g in ("side", "top")):
            ctx.recovery.stop_reason = "insufficient_transfer_budget"
            return finish(ctx.recovery.stop_reason, True)
        issue = None if agent_led else _identity_issue(ctx, source, dest, args)
        if issue:
            ctx.log({"type": "selection_deferred", "turn": ctx.turns, "reason": issue})
            return await _inspect_selection(ctx, call_id, source, issue)
    if ctx.recovery.depth_left is not None and ctx.recovery.depth_left < 2:
        return finish("insufficient depth budget")

    async def invoke(handler, params, **kwargs):
        # Internal calls must not produce unmatched model-facing tool replies.
        prior = ctx.messages
        ctx.messages = []
        try:
            done = await handler(ctx, call_id, params, **kwargs)
            reply = next(m["content"] for m in ctx.messages if m["role"] == "tool")
            return done, json.loads(reply)
        finally:
            ctx.messages = prior

    readings = []
    inclined = args.get("inclined", ctx.inclined) is True
    for tag in (source, dest):
        request = {"camera": "birdview", "candidate": tag, "label": f"selection {tag}"}
        if tag == source:
            request["intent"] = "transport"
            if ctx.inspected_rim and ctx.inspected_rim[:2] == (ctx.grounding.step, tag):
                if not _support_evidence(args):
                    ctx.recovery.stop_reason = "unresolved_selection"
                    return finish(ctx.recovery.stop_reason, True)
                del request["candidate"]
                request["region"] = ctx.inspected_rim[-1]
        done, data = await invoke(_handle_read_depth, request)
        warning = str(data.get("warning", ""))
        if (agent_led and tag == source and ctx.grasp_plan == "side" and not done
                and warning.startswith(("clipped_edge_box", "probe_hit_robot_arm"))
                and not data.get("center_on_robot") and (ctx.recovery.depth_left or 0) > 4
                and (inner := agent.inner_window(ctx.visual_regions[tag]))):
            done, check = await invoke(_handle_read_depth, {
                "camera": "birdview", "region": inner, "label": request["label"], "intent": "transport"
            })
            consistent = not done and agent.consistent_center(data, check)
            ctx.log({"type": "center_check", "region": inner, "consistent": consistent})
            if consistent:
                data, warning = check, ""
        if (tag == source and not done and warning.startswith("clipped_edge_box")
                and not data.get("center_on_robot") and not data.get("closest_on_robot")
                and (ctx.recovery.depth_left or 0) > 4
                and (wider := _rim_window(ctx.visual_regions[tag], ctx.grounding.images.get("birdview")))):
            # A split outline can leave just the depression in view. A wider
            # fit must enclose the original aim and provide a graspable wall.
            done, check = await invoke(_handle_read_depth, {
                "camera": "birdview", "region": wider, "label": request["label"], "intent": "transport"
            })
            ctx.recovery.events["source_rim_check"] += 1
            if not done and _same_container(data, check) and check.get("geom_hint", {}).get("contact_xyz"):
                data, warning = check, ""
        if (tag == dest and not ctx.requires_container and not inclined and not done
                and warning.startswith("clipped_edge_box") and (ctx.recovery.depth_left or 0) > 3
                and (inner := _support_window(ctx.visual_regions[tag], data))):
            done, check = await invoke(_handle_read_depth, {
                "camera": "birdview", "region": inner, "label": request["label"]
            })
            ctx.recovery.events["support_check"] += 1
            if not done and _same_support(data, check):
                data, warning = check, ""
        if warning.startswith("probe_hit_robot_arm") and not ctx.actions and not done:
            if agent_led:
                return finish(f"Hand occludes {tag}. Use clear_view if still at the initial pose, "
                              "or reposition and choose a visible window.")
            if _can_clear_view(ctx):
                ctx.recovery.refresh_used = True
                ctx.recovery.events["occlusion_survey"] += 1
                ctx.log({"type": "transfer_result", "stage": "occlusion_survey",
                         "turn": ctx.turns, "actions": 0})
                return await _prepare_transfer(
                    ctx, call_id, {"grasp": ctx.grasp_plan, "inclined": inclined}, resurvey=True,
                    direction="-X" if ctx.adaptive else None,
                    recheck=(ctx.visual_regions[source], ctx.visual_regions[dest]) if ctx.adaptive else (),
                )
            if ctx.grasp_plan:
                ctx.recovery.stop_reason = "unresolved_occlusion"
                return finish(ctx.recovery.stop_reason, True)
            return finish("Wrist occlusion. Call survey({}) now, then transfer with the refreshed letters.")
        if tag == dest and warning.startswith("uneven_or_slanted_surface") and not inclined:
            if agent_led:
                return finish("Uneven landing area. If sloped, select incline. Check the window.")
            if ctx.adaptive:
                ctx.adaptive.slope = dest
                return finish(f"Depth shows a slanted surface at {dest}. Choose place=on_incline "
                              "for this destination or revise the letter.")
            return finish(
                f"Destination is sloped. If intended, retry transfer source={source}, "
                f"destination={dest}, inclined=true. Keep these letters."
            )
        slope = tag == dest and inclined and str(data.get("warning")).startswith("uneven_or_slanted_surface")
        if (
            done
            or data.get("outcome") != "completed"
            or (data.get("warning") and not slope)
            or data.get("surface", {}).get("state") != "measured"
        ):
            if not done and ctx.grasp_plan in ("side", "top"):
                role = "source" if tag == source else "destination"
                problem = warning.partition(":")[0] or "unreliable depth"
                if agent_led:
                    if warning.startswith("clipped_edge_box:"):
                        patch = agent.window_heights(ctx.grounding, "birdview", ctx.visual_regions.get(tag))
                        return finish(f"Check {role} window. Depth suggests an edge or mixed surfaces. "
                                      "Use the image to distinguish the intended surface from neighbors. "
                                      "Do not infer clearance from a single point.", evidence=patch)
                    if tag == source and ctx.grasp_plan == "side":
                        return finish(f"{problem}. Center a tight window on the raised top face. "
                                      "Exclude nearby geometry and the gripper.")
                    return finish(f"Check {role} window. {problem}")
                if (tag == source and warning.startswith("uneven_or_slanted_surface")
                        and await _inspect_stack(ctx, tag, data)):
                    issue = (
                        f"The window at {tag} includes a high support and a separate rim. "
                        "Look at the visible edges, markings and features BELOW each object. "
                        f"Only choose {tag} again if its support matches the instruction. "
                        "Describe the visible support below the source. Finish if uncertain."
                    )
                else:
                    issue = (
                        f"Cannot use {role} {tag} for this motion ({problem}). Check what is directly "
                        "under each candidate in front view. Do not repeat a blocked choice or substitute "
                        "a different object just because it is graspable. Finish if unresolved."
                    )
                ctx.log({"type": "selection_deferred", "turn": ctx.turns, "reason": issue})
                return await _inspect_selection(ctx, call_id, tag, issue)
            return finish(data.get("warning") or "unreliable depth", done)
        readings.append(data)
    obj, goal = readings
    if ctx.adaptive and ctx.adaptive.pick == "top_rim" and not obj.get("geom_hint", {}).get("concave_rim"):
        ctx.adaptive.rejected_rims.add(agent.contact_key(ctx, source))
        rims = [k for k, v in ctx.measured_candidates.items() if v["shape"] == "raised ring"]
        next_tool = "position or operate" if agent_led else "take_control"
        return finish(f"No graspable inner wall measured at {source}. Recheck visible rims {rims}. "
                      f"No pickup attempted. Use {next_tool} for a different grasp.")
    rim = goal.get("raised_ring")
    if ctx.requires_container and (not rim or 2 * rim["radius_m"] < (ctx.jaw_travel or 0)):
        # A small window can fit a partial wall. Require a wider measurement
        # enclosing the selected point before using it for release.
        confirmed = False
        region = _rim_window(ctx.visual_regions[dest], ctx.grounding.images.get("birdview"))
        if region and (ctx.recovery.depth_left or 0) > 2:
            done, wider = await invoke(_handle_read_depth, {
                "camera": "birdview", "region": region, "label": f"selection {dest}"
            })
            ctx.recovery.events["rim_check"] += 1
            confirmed = not done and _same_container(goal, wider, fragment=True)
            ctx.log({"type": "rim_check", "turn": ctx.turns, "selected": dest,
                     "aim": goal.get("center_3d"), "inner": rim, "outer": wider.get("raised_ring"),
                     "warning": wider.get("warning"), "confirmed": confirmed})
            if confirmed:
                goal = wider
        if not confirmed:
            if agent_led:
                return finish("Cannot verify an enclosing rim. Recheck support type and window. "
                              "Use surface only for placement on top of a shallow support.")
            ctx.recovery.stop_reason = "unverified_container"
            return finish("No measured container rim at destination.", True)
    hint = obj.get("geom_hint", {})
    neighbors = []
    if source in ctx.candidate_centers:
        sx, sy, _ = ctx.candidate_centers[source]
        neighbors = [(px - sx, py - sy, ctx.measured_candidates[k]["height_m"])
                     for k, (px, py, _) in ctx.candidate_centers.items() if k != source]
    scores = grasp_scores(hint, ctx.jaw_travel, neighbors)
    feasible = [g for g in scores if ctx.recovery.fits(g, ctx.requires_container)]
    if not feasible:
        ctx.log({"type": "grasp_unavailable", "turn": ctx.turns, "source": source, "hint": hint,
                 "jaw_travel_m": ctx.jaw_travel, "scores": scores, "actions_left": ctx.recovery.remaining})
        if agent_led and not scores:
            patch = agent.window_heights(ctx.grounding, "birdview", ctx.visual_regions.get(source))
            return finish(f"No feasible grasp in this window. {grasp_limit(hint, ctx.jaw_travel)} "
                          "No movement.", evidence=patch)
        ctx.recovery.stop_reason = "insufficient_transfer_budget" if scores else "no_feasible_grasp"
        return finish(ctx.recovery.stop_reason, True)
    if ctx.adaptive:
        strategy = args.get("grasp", ctx.grasp_plan)
        if strategy not in feasible:
            ctx.adaptive.alternatives = {source: feasible}
            return finish(f"Approach unavailable. Feasible alternatives: {feasible}")
    else:
        strategy = max(feasible, key=lambda g: (scores[g], g == ctx.grasp_plan))
    ctx.log({"type": "grasp_choice", "source": source, "destination": dest, "turn": ctx.turns,
             "suggested": ctx.grasp_plan, "selected": strategy, "scores": scores,
             "height_m": hint["height_span_m"], "width_m": hint.get("span_y_m"),
             "jaw_travel_m": ctx.jaw_travel})
    side = strategy == "side"
    goal_span = goal.get("geom_hint", {}).get("height_span_m", 0)
    if goal_span > 0.40 or (goal_span > 0.30 and not slope):
        return finish("inspect destination clearance")
    contact = hint.get("contact_xyz")
    if side and "mid_z" in hint:
        contact = [*obj.get("fg_center_xy", obj["closest_3d"][:2]), hint["mid_z"]]
    if contact is None:
        if hint.get("concave_rim") or "fg_center_xy" not in obj:
            return finish("inspect contact point")
        contact = [*obj["fg_center_xy"], hint["pinch_z"]]
    x, y, z = contact
    if not side and obj.get("fg_is_solid") and ctx.current_ee_pos:
        x = _top_entry_x(x, ctx.current_ee_pos[0], hint)
    if ctx.recovery.repeated((x, y, z), ctx.current_quat):
        return finish("change contact point")
    clearance = 0.15
    low = (not side and not ctx.requires_container and not slope and hint.get("concave_rim")
           and goal_span <= 0.025)
    if ctx.adaptive:
        floor = ctx.current_floor_z
        if floor is None or not goal.get("center_3d"):
            return finish("missing calibrated support")
        width = (obj.get("raised_ring") or {}).get("radius_m", 0.025)
        path = await planning.survey(ctx, _depth_sample, (x, y), goal["center_3d"],
                                     plane=floor, radius=width+0.008, reserve=1, axis_first=True)
        if low and path.peak is not None and path.peak <= floor+0.07:
            clearance = 0.10
        tz = goal["closest_3d"][2] if goal_span >= 0.10 else goal["center_3d"][2]
        load = max(0.01, z-floor)
        recess = obj.get("tilted_ring") or obj.get("recessed_ring")
        reach = planning.rim_reach(recess or obj.get("raised_ring"), hint)
        if recess and reach:
            # The support stays behind. Only the verified inner wall travels.
            load = reach
        if reach and not side and not ctx.requires_container and tz > z + hint["height_span_m"]:
            # The goal itself is elevated. The measured load and highest obstacle
            # set the required lift, without adding the entire generic overflight.
            load = max(load, reach)
            clearance = max(0.05, load + 0.010)
        nominal = _carry_z(ctx, z, tz, clearance, angled=side)
        height, choice = planning.height(
            ctx.grounding, [x, y, z], goal["center_3d"], nominal, path.peak,
            load, ctx.recovery.remaining, 0.05,
        )
        ctx.log({"type": "path_choice", "turn": ctx.turns, "peak": path.peak,
                 "windows": path.windows, "reason": path.reason, "load_depth_m": load, **choice})
        if height is None and path.reason == "occluded path" and not agent_led and _can_clear_view(ctx):
            ctx.recovery.refresh_used = True
            ctx.recovery.events["occlusion_survey"] += 1
            ctx.log({"type": "transfer_result", "stage": "path_survey",
                     "turn": ctx.turns, "actions": 0})
            return await _prepare_transfer(
                ctx, call_id, {"grasp": ctx.grasp_plan, "inclined": inclined}, resurvey=True,
                direction="-X", recheck=(ctx.visual_regions[source], ctx.visual_regions[dest]),
            )
        if height is None:
            return finish(f"Cannot verify transport. {path.reason or choice['rejected']}")
        if choice["selected"] != "nominal":
            clearance = max(clearance, height - max(z, tz))
    elif low and await _low_route(ctx, obj, goal):
        clearance = 0.10
    ctx.log({"type": "route", "clearance_m": clearance, "turn": ctx.turns})
    staging = (x - 0.055, y, z) if side else (x, y, z + 0.10)
    yaw = 0.0
    laydown = None
    if side and ctx.adaptive:
        staging = planning.side_entry(ctx.grounding, (x, y, z), _entry_clearance(hint),
                                      ctx.jaw_travel, hint.get("span_y_m"))
        if agent_led and staging[1] == y:
            # Budget for tracking error before the pinch. The measured clearance
            # required at the actual staging pose stays unchanged.
            staging = (min(staging[0], x - _entry_clearance(hint) - 0.018), y, z)
        if slope:
            key = ("birdview", json.dumps(ctx.visual_regions[dest], sort_keys=True))
            staging, laydown = incline.plan_entry(
                ctx.grounding.cache.get(key, {}), ctx.grounding.step, hint["height_span_m"],
                hint.get("span_y_m"), staging, contact,
            )
            if (agent_led and not laydown and (ctx.recovery.depth_left or 0) > 4
                    and (expanded := _rim_window(ctx.visual_regions[dest],
                                                 ctx.grounding.images.get("birdview")))):
                # Measure the footprint about the same aim. A broader sample must
                # independently pass every plane, reach and load-span check.
                strips = agent.support_strips(ctx.visual_regions[dest], expanded)
                for patch in (expanded, *strips):
                    if (ctx.recovery.depth_left or 0) <= 4:
                        break
                    broad = await _depth_sample(ctx, "birdview", patch)
                    if agent.same_aim(goal, broad):
                        staging, laydown = incline.plan_entry(
                            broad, ctx.grounding.step, hint["height_span_m"], hint.get("span_y_m"),
                            staging, contact,
                        )
                    ctx.log({"type": "support_extent", "region": patch, "accepted": bool(laydown)})
                    if laydown:
                        break
        yaw = planning.entry_yaw(staging, contact)
        ctx.log({"type": "side_entry", "turn": ctx.turns, "staging": staging, "pinch": (x, y, z),
                 "yaw_rad": yaw})

    if side and slope and ctx.adaptive:
        if not laydown:
            return finish("Cannot confirm a broad slope for this load. Inspect or take control.")
        ctx.log({"type": "inclined_placement", "turn": ctx.turns, "slope_deg": laydown.slope_deg,
                 "along": laydown.along, "target": laydown.target, "unload_m": laydown.unload_m})

    async def travel(target, step):
        return await invoke(
            _handle_servo_to, dict(zip(("x", "y", "z"), target, strict=True), max_acts=14, step_limit_m=step)
        )

    if side:
        delta = [0.987, 0.16*math.sin(yaw), -0.16*math.cos(yaw), 0] if yaw else [0.987, 0, -0.16, 0]
        for _ in range(2):
            done, rotation = await invoke(
                _handle_act,
                {
                    "arms": {
                        "robot0": {"gripper": 0.0, "delta_pos": [0, 0, 0], "delta_quat": delta}
                    }
                },
            )
            if done or rotation.get("outcome") == "rejected":
                return finish("rotation interrupted", done)
        if not 25 <= ctx.current_tilt_deg <= 42:
            return finish("inspect approach angle")
    vantage = ctx.current_ee_pos
    approach = [staging, (x, y, z)]
    for waypoint in approach:
        done, motion = await travel(waypoint, 0.05 if side and not ctx.requires_container else 0.04)
        # A staging waypoint only establishes clearance for horizontal entry.
        # The actual grasp waypoint must still converge at normal tolerance.
        px, py, pz = ctx.current_ee_pos
        staged = (
            side
            and waypoint == approach[0]
            and (x-px)*math.cos(yaw) + (y-py)*math.sin(yaw) >= _entry_clearance(hint)
            and abs((y-py)*math.cos(yaw) - (x-px)*math.sin(yaw)) <= 0.012
            and abs(pz - z) <= 0.014
            and not motion.get("touching")
            and motion.get("outcome") != "rejected"
        )
        if done or not (motion.get("reached") or staged):
            ctx.log({
                "type": "approach_stop", "turn": ctx.turns, "stage": waypoint == approach[0],
                "reason": motion.get("stop_reason"), "aim": waypoint, "geometry": hint,
                "residual_m": [round(a-b, 4) for a, b in zip(waypoint, (px, py, pz), strict=True)],
                "contact_parts": [t.get("part") for t in motion.get("touching") or [] if isinstance(t, dict)],
            })
            # Retreat to the last clear vantage before a fresh selection.
            bounds = ctx.grounding.limits.get("robot0", {}).get("max_delta_pos_m")
            reserve = ctx.recovery.retreat_cost(vantage, (px, py, pz), bounds)
            if (not done and motion.get("stop_reason") in ("collision_or_blocked", "stalled_or_blocked")
                    and not any(ctx.recovery.fits(g, ctx.requires_container, reserve=reserve)
                                for g in ("side", "top"))):
                ctx.recovery.stop_reason = "insufficient_transfer_budget"
                return finish("approach interrupted", True)
            evidence = None
            if agent_led and not done:
                evidence = {
                    "stop": motion.get("stop_reason"),
                    "waypoint_xyz_m": list(waypoint),
                    "waypoint_residual_m": [round(a-b, 5) for a, b in
                                            zip(waypoint, (px, py, pz), strict=True)],
                    "planned_contact_xyz_m": [x, y, z],
                    "note": "Previous plan only. Neither pose is verified clear. Recheck current geometry.",
                }
                if motion.get("tracking"):
                    evidence["tracking"] = motion["tracking"]
            return finish("episode ended" if done else "approach interrupted", done, evidence=evidence)
    lift = 0.035 if side and ctx.requires_container else 0.03
    done, grasp = await invoke(_handle_grasp_and_verify, {"close_acts": 3, "lift_m": lift}, transferring=True)
    if done or grasp.get("grasp_result") != "held" or not ctx.effect.carry_supported:
        return finish("inspect lift before transport", done)
    target = next(
        (
            t
            for t in ctx.state_notes().get("saved_targets", [])
            if t.get("label") == f"selection {dest}".casefold()
        ),
        None,
    )
    if slope:
        target = {"world_xyz": goal["center_3d"], "id": "inclined"}
    if not target or target["id"] == ctx.grasped_target_id:
        return finish("remeasure destination")
    tx, ty = target.get("place_ee_xy", target["world_xyz"][:2])
    if ctx.requires_container and goal.get("raised_ring"):
        # The visible foreground may contain only the near wall.
        tx, ty = goal["raised_ring"]["center_xy"]
        dx, dy = ctx.held_center_offset_xy or (0, 0)
        tx, ty = tx - dx, ty - dy
    tz = goal["closest_3d"][2] if goal_span >= 0.10 else goal["center_3d"][2]
    safe = _carry_z(ctx, z, tz, clearance, angled=side)
    release_z = (goal["center_3d"][2] if slope else tz) + (0.10 if side else 0.04)
    unload = 0.0
    if agent_led and not side and not slope and goal_span < 0.10:
        # Leave space below the pinch for the load and finger opening on shallow
        # supports. Deep containers already use the measured upper rim.
        rim_grip = ctx.adaptive.pick == "top_rim"
        clearance = 0.045 if rim_grip else 0.085
        release_z = tz + min(0.120, max(0.070, z - ctx.current_floor_z + clearance))
        if not rim_grip:
            # Start opening during the final short descent, before load contact.
            unload = 0.018
    if side:
        x, y = ctx.current_ee_pos[:2]
    waypoints = [(x, y, safe)]
    if not laydown:
        waypoints.extend(((tx, ty, safe), (tx, ty, release_z)))
    stride = _carry_stride(ctx, waypoints) if agent_led and not side and not slope else None
    for index, waypoint in enumerate(waypoints):
        descent = ctx.current_ee_pos[2] - waypoint[2]
        lateral = max(abs(waypoint[k] - ctx.current_ee_pos[k]) for k in (0, 1))
        step = 0.05 if side else _top_carry_step(ctx, hint, descent=descent, lateral=lateral)
        if stride and index < 2 and ctx.effect.carry_supported:
            step = stride
        done, motion = await travel(waypoint, step)
        if done or not motion.get("reached") or not ctx.holding_likely or not ctx.effect.carry_supported:
            return finish("episode ended" if done else "transport interrupted", done)
    if laydown:
        reason, done = await incline.carry(ctx, laydown, safe, _step_mcp_act)
        if reason:
            return finish(reason, done)
    opening = {"arms": {"robot0": {"gripper": 0.0,
                                  "delta_pos": [0, 0, -laydown.unload_m if laydown else -unload]}}}
    done, release = await invoke(_handle_act, opening)
    # A partial opening can still be in motion at the first aperture reading.
    # Keep the pose fixed for one feedback interval, never repeat the downward unload.
    settle = (agent_led and release.get("outcome") == "partial"
              and (ctx.recovery.remaining or 0) > 0)
    if not done and (settle or _release_incomplete(ctx.current_gripper_ratio, release.get("outcome"))):
        opening["arms"]["robot0"]["delta_pos"] = [0, 0, 0]
        done, release = await invoke(_handle_act, opening, phase="settle" if settle else None)
    if release.get("outcome") == "rejected":
        return finish("release refused", done)
    if ctx.adaptive:
        return finish("release attempted", done)
    status = json_text(await ctx.session.call_tool("status", {}))
    success = any((status.get(key) or {}).get("success") is True for key in ("backend", "result"))
    ctx.log({"type": "placement_check", "turn": ctx.turns, "success": success})
    if success:
        return finish("native success", True)
    ctx.recovery.transfer_cost = max(ctx.recovery.transfer_cost, ctx.actions - start)
    if not ctx.recovery.fits(strategy, ctx.requires_container):
        ctx.recovery.stop_reason = "placement_unverified"
        return finish("native goal unconfirmed", True)
    return finish("native goal unconfirmed", done or not status.get("active", True))


async def _handle_get_briefing(ctx: _DriverContext, call_id: str, args: dict[str, Any]) -> bool:
    payload = json_text(await ctx.session.call_tool("get_briefing", {}))
    ctx.messages.append(
        {"role": "tool", "tool_call_id": call_id, "content": json.dumps(payload, ensure_ascii=False)}
    )
    return False


async def _handle_read_reference(ctx: _DriverContext, call_id: str, args: dict[str, Any]) -> bool:
    payload = json_text(await ctx.session.call_tool("read_reference", {}))
    ctx.log(
        {
            "type": "reference_result",
            "turn": ctx.turns,
            "outcome": payload.get("outcome"),
            "reason": payload.get("reason"),
        }
    )
    ctx.messages.append(
        {"role": "tool", "tool_call_id": call_id, "content": json.dumps(payload, ensure_ascii=False)}
    )
    return False


async def _handle_reachability(ctx, call_id, args):
    return await _adaptive_call(ctx, "check_reachability", call_id, args)


TOOL_HANDLERS: dict[str, Handler] = {
    "check_reachability": _handle_reachability,
    "observe": _handle_observe,
    "act": _handle_act,
    "status": _handle_status,
    "finish": _handle_finish,
    "read_depth": _handle_read_depth,
    "get_briefing": _handle_get_briefing,
    "read_reference": _handle_read_reference,
}

async def _coordinated_transfer(ctx, call_id, args):
    moves = args.get("moves")
    arrangement = args.get("arrangement", "separate")
    if arrangement not in ("separate", "stack"):
        return _defer_macro(ctx, call_id, "unsupported arrangement")
    motion = stacking if arrangement == "stack" else coordinated
    pairs = coordinated.assignment(moves, ctx.grounding.limits, ctx.paired_regions)
    if not pairs:
        return _defer_macro(ctx, call_id, "need one current wrist source per arm and overhead supports")
    depth_needed = 11 if arrangement == "stack" else 8
    if (ctx.recovery.depth_left or 0) < depth_needed or (ctx.recovery.remaining or 0) < 12:
        return _defer_macro(ctx, call_id, "low_budget")

    async def read(region, part):
        data = await _depth_sample(ctx, region.camera, region.patch(part))
        return coordinated.measured_point(data, ctx.grounding.step)

    waypoints, error = await motion.plan(pairs, ctx.observed_arms, read)
    if error:
        ctx.log({"type": "transfer_result", "stage": error, "turn": ctx.turns, "actions": 0})
        return _defer_macro(ctx, call_id, error)
    start = ctx.actions

    async def act(command, phase):
        return await _step_mcp_act(ctx, command, phase=phase)

    def log(checks):
        ctx.log({"type": "paired_lift", "turn": ctx.turns, "checks": checks})

    stage = await motion.execute(pairs, waypoints, ctx.grounding, act, log, read)
    report = {"type": "transfer_result", "turn": ctx.turns, "stage": stage, "actions": ctx.actions-start}
    ctx.log(report)
    ctx.messages.append({"role": "tool", "tool_call_id": call_id, "content": json.dumps(report)})
    # The backend alone evaluates success. Never attempt another grasp after losing a load.
    if stage != "hands opened":
        ctx.recovery.stop_reason = "coordinated_transfer_incomplete"
    return True


async def _execute_program(ctx, call_id, args):
    choice = args.get("plan")
    args = dialogue.expand(ctx, args)
    plan = program.Program.parse(ctx, args)
    ctx.log({"type": "program", "turn": ctx.turns, "frame": ctx.adaptive.frame,
             "schedule": plan.schedule(), "dependency": plan.dependency, "steps": args["steps"]})
    if not ctx.direct_control:
        if ctx.grasp_plan not in ("top", "side"):
            raise adaptive.Interrupted("Use inspect_scene first to measure potential contacts")
        link, = plan.links
        if ctx.requires_container and not ctx.visibility:
            # A late rim choice still requires front correspondence before a grasp.
            await _verify_front(ctx, ctx.candidate_centers, priority=link.source)
        return await _execute_contact(ctx, call_id, {
            **args, "source": link.source, "destination": link.support,
        })
    pairs = plan.pairs(ctx.paired_regions)
    motion = stacking if plan.dependency else coordinated
    if len(pairs) == 2 and not (plan.simultaneous or plan.dependency):
        raise adaptive.Interrupted(
            "For separate targets give both picks then both places, or request one pair at a time. "
            "To place on a moved item use its source letter as the second support."
        )
    needed = 11 if plan.dependency else 4 * len(pairs)
    if (ctx.recovery.depth_left or 0) < needed:
        raise adaptive.Interrupted("Insufficient depth allowance")

    async def read(region, part):
        data = await _depth_sample(ctx, region.camera, region.patch(part))
        return coordinated.measured_point(data, ctx.grounding.step)

    if ctx.adaptive.agent_led and motion is coordinated:
        waypoints, error = await motion.plan(pairs, ctx.observed_arms, read, explain=True)
    else:
        waypoints, error = await motion.plan(pairs, ctx.observed_arms, read)
    if error:
        if (not ctx.adaptive.manual and isinstance(choice, str) and choice in ctx.adaptive.menu
                and error in {"destination outside local transfer workspace",
                              "crossing or closely spaced paths", "insufficient idle arm clearance"}):
            ctx.adaptive.blocked_plans.add(choice)
            ctx.adaptive.paired_retry = (ctx.grounding.generation, ctx.paired_regions.copy())
            ctx.log({"type": "assignment_rejected", "turn": ctx.turns, "frame": ctx.adaptive.frame,
                     "plan": choice, "reason": error})
        raise adaptive.Interrupted(error)
    views = adaptive.support_estimates(ctx, pairs, waypoints) if not plan.dependency else {}
    path_heights = await adaptive.transit(ctx, pairs, waypoints, plan.dependency, _depth_sample)
    monitor = ctx.adaptive.monitor
    monitor.pending = dict(pairs)
    ctx.adaptive.postconditions = views
    return await _run_program(ctx, call_id, motion, pairs, waypoints, plan.schedule(),
                              plan.dependency, read, path_heights)


async def _redirect_program(ctx, call_id, args):
    async def read(region, part):
        data = await _depth_sample(ctx, region.camera, region.patch(part))
        return coordinated.measured_point(data, ctx.grounding.step)

    guard = ctx.adaptive.monitor
    pairs, waypoints, closed = await dialogue.redirect(ctx, args, read)
    heights = await adaptive.transit(ctx, pairs, waypoints, False, _depth_sample)
    for arm, (_, new) in pairs.items():
        guard.loads[arm].target = new
        old, height, allowance = ctx.adaptive.postconditions[arm]
        target = [*waypoints["lower"][arm][:2], waypoints["lower"][arm][2]-0.55*height-0.009]
        ctx.adaptive.postconditions[arm] = (target, height, allowance)
        ctx.log({"type": "revised_goal", "turn": ctx.turns, "frame": ctx.adaptive.frame,
                 "arm": arm, "old": old, "new": target, "region": args["destinations"][arm]})
    guard.blocked = None
    guard.verify_destinations(ctx, required=True)
    if guard.blocked:
        raise adaptive.Interrupted(guard.blocked)
    return await _run_program(ctx, call_id, coordinated, pairs, waypoints, (("place", tuple(pairs)),),
                              False, read, heights, closed)


async def _run_program(ctx, call_id, motion, pairs, waypoints, schedule, dependent, read,
                       path_heights, carrying=None):
    monitor = ctx.adaptive.monitor
    views = ctx.adaptive.postconditions
    ended = False

    async def act(command, phase):
        nonlocal ended
        for arm in ctx.grounding.limits:
            command["arms"].setdefault(arm, {})
        feedback, ended = await _step_mcp_act(ctx, command, phase=phase)
        return feedback, ended

    def checked(checks):
        ctx.log({"type": "paired_lift", "turn": ctx.turns, "checks": checks})
        monitor.lifted(ctx, pairs, waypoints, checks, dependent)
        if monitor.blocked:
            raise adaptive.Interrupted(monitor.blocked)

    proposals = {}

    async def confirm(group):
        if not ended:
            await adaptive.check_tops(ctx, group, pairs, views, _depth_sample, proposals)

    opts = {} if dependent else {"confirm": confirm, "carrying": carrying}
    stage = await motion.execute(pairs, waypoints, ctx.grounding, act, checked, read,
                                 schedule=schedule, path_heights=path_heights, **opts)
    ctx.log({"type": "transfer_result", "turn": ctx.turns, "stage": stage})
    ctx.messages.append({"role": "tool", "tool_call_id": call_id, "content": stage})
    return ended


async def _revise_selection(ctx, call_id, args):
    valid = (not ctx.actions and set(args) == {"step"} and type(args["step"]) is int
             and args["step"] == ctx.grounding.step and bool(ctx.binding or ctx.points))
    if valid:
        ctx.binding = None
        ctx.selection = ""
        ctx.points.clear()
        ctx.landmarks.clear()
    ctx.log({"type": "revise", "turn": ctx.turns, "accepted": valid})
    ctx.messages.append({"role": "tool", "tool_call_id": call_id,
                         "content": "Choose again." if valid else "Cannot revise this observation."})
    return False


async def _measure_regions(ctx, call_id, args):
    source, destination, feature = (args.get(k) for k in ("source","destination","feature"))
    choices = model_planned.sources(
        ctx.visual_regions, ctx.grounding.images.get("birdview"), ctx.relation_depth
    )
    if ctx.bind_landmark:
        if not ctx.binding:
            valid = (set(args) == {"step","destination"}
                     and type(args["step"]) is int and args["step"] == ctx.grounding.step
                     and destination in model_planned.selection_fields(ctx)
                     and model_planned.contact_choices(ctx,destination))
            if valid:
                ctx.binding = destination
            reply = {"constraint": ctx.binding} if valid else {"error":"No matching pair. Try again."}
            ctx.log({"type":"landmark_binding","turn":ctx.turns, **reply})
            ctx.messages.append({"role":"tool","tool_call_id":call_id,"content":json.dumps(reply)})
            return False
        destination = ctx.binding
        contacts = model_planned.contact_choices(ctx,destination)
        if set(args) == {"step","source"} and isinstance(source,str) and source in contacts:
            tag, feature = contacts[source]
            choices = {source:tag}
            args = dict(args,destination=destination,feature=feature)
        else:
            choices = {}
    if (args.keys() != {"step","source","destination","feature"} or type(args["step"]) is not int
            or args["step"] != ctx.grounding.step or not isinstance(source,str) or source not in choices
            or not isinstance(destination,str) or destination not in ctx.visual_regions
            or destination == choices[source] or feature not in ("wall_plus_y","wall_minus_y","surface")):
        reply = {"error": "Choose distinct current source and destination references."}
    else:
        first = choices[source]
        reply = {}
        for k in (first,destination):
            if k in ctx.relation_depth:
                reply[k] = ctx.relation_depth[k]
            else:
                data = await _depth_sample(ctx, "birdview", ctx.visual_regions[k])
                reply[k] = model_planned.measured_reference(ctx.grounding, data)
        ctx.points = model_planned.waypoints(reply[first],reply[destination],feature)
        if ctx.points:
            ctx.landmarks = reply.copy()
            ctx.selection = f"source {source}, contact {feature}, destination {destination}"
        else:
            reply["error"] = "Feature not measured. Inspect the letters or revise the feature."
    ctx.log({"type": "measure", "turn": ctx.turns, "references": reply})
    ctx.messages.append({"role": "tool", "tool_call_id": call_id, "content": json.dumps(reply)})
    return False


async def _planned_call(ctx, name, call_id, args, deadline):
    before = ctx.actions
    ground = ctx.grounding
    arm = next(iter(ground.limits))
    start, grip = ground.positions.get(arm), ground.grip.get(arm)
    wrist = f"{arm}_eye_in_hand"
    old_image = ground.images.get(wrist)
    try:
        command = model_planned.expand(ctx, model_planned.Mode(name), args)
        result, done = await model_planned.execute(
            ctx, model_planned.Mode(name), command, _step_mcp_act, _depth_sample, deadline
        )
    except adaptive.Interrupted as exc:
        result, done = {"interrupted": str(exc)}, False
    event = {"type": "mode_result", "mode": name, "turn": ctx.turns,
             "step": ctx.grounding.step, "actions": ctx.actions - before,
             "expected": args.get("expected",args.get("point")), "result": result}
    if ctx.actions > before and isinstance(args.get("point"),str):
        point = args["point"]
        pos = next(iter(ctx.grounding.positions.values()),None)
        target = args.get("custom_xyz") if point == "custom" else ctx.points.get(point)
        error = round(math.dist(pos,target)*1000) if pos and target else None
        if start and pos:
            event["evidence"] = ctx.motion.update(
                point, target, start, pos, args.get("gripper"),
                (grip, ground.grip.get(arm)), (old_image, ground.images.get(wrist))
            )
        # Both Reaching and Operating/maintain preserve the commanded closure.
        jaw = ctx.motion.effective_jaw(args.get("gripper"))
        ctx.motion_memory.append([name, point, jaw, error])
        del ctx.motion_memory[:-8]
    ctx.log(event)
    if not done and ctx.actions > before:
        await _handle_observe(ctx, call_id, {})
        ctx.messages[-2]["content"] = json.dumps(event)
    else:
        ctx.messages.append({"role": "tool", "tool_call_id": call_id, "content": json.dumps(event)})
    return done


async def _adaptive_call(ctx, name, call_id, args):
    policy = ctx.adaptive
    reach = {}
    start = ctx.actions
    done = False
    prior = len(ctx.messages)
    frame = policy.frame
    try:
        if policy.single_rule is not None and name != "manipulate":
            raise adaptive.Interrupted("Confirm a compatible single-object plan or finish.")
        if name == "select_one":
            policy.begin(ctx, args.get("frame"), ctx.recovery.remaining)
            dialogue.one_attempt(ctx, name, args)
            stage = dialogue.select_one(ctx, args)
        elif name == "take_control":
            policy.manual = True
            stage = ("Direct controls enabled. The survey is current. Use resume_selection "
                     "to return to the measured choices." if policy.can_resume(ctx) else
                     "Direct controls enabled. Inspect before moving if the scene has changed.")
        elif name == "resume_selection":
            if set(args) != {"frame"} or not policy.can_resume(ctx):
                raise adaptive.Interrupted("The previous selection is unavailable.")
            policy.begin(ctx, args["frame"], ctx.recovery.remaining)
            policy.manual = False
            policy.survey = None
            policy.paired_retry = None
            stage = "Inspection complete. Select a source and destination from the current frame."
        elif name == "cancel":
            policy.cancel()
            stage = "cancelled"
        elif name == "position":
            stage, done = await adaptive.position(ctx, args, _step_mcp_act, _depth_sample,
                                                  evidence=reach if policy.agent_led else None)
        elif policy.agent_led and name in ("check_reachability", "plan_motion"):
            policy.begin(ctx, args.get("frame"), ctx.recovery.remaining)
            arm, target = args.get("arm"), args.get("target_xyz")
            if (set(args) != {"frame", "arm", "target_xyz"} or not isinstance(arm, str)
                    or arm not in ctx.grounding.limits or not isinstance(target, list) or len(target) != 3
                    or any(type(x) not in (int, float) or not -10 <= x <= 10 for x in target)):
                raise adaptive.Interrupted("Specify an available arm and three world coordinates in meters.")
            stage = json_text(await ctx.session.call_tool(
                "check_reachability", {"arm": arm, "target_xyz": target}))
            if stage.get("outcome") == "completed":
                if stage.get("step") != ctx.grounding.step:
                    raise adaptive.Interrupted("Stale feasibility evidence.")
                if name == "plan_motion":
                    stage["segment"] = await planning.segment(ctx, arm, target, stage, _depth_sample)
                agent.remember_query(policy, arm, target, stage)
        elif policy.agent_led and name == "servo_path":
            stage, done = await operations.servo_path(ctx, args, _step_mcp_act)
        elif policy.agent_led and name == "servo_pose":
            stage, done = await operations.servo_pose(ctx, args, _step_mcp_act)
        elif policy.agent_led and name == "operate":
            stage, done = await operations.operate(ctx, args, _step_mcp_act)
        elif policy.agent_led and name in ("measure_windows", "inspect_patch"):
            policy.begin(ctx, args.get("frame"), ctx.recovery.remaining)
            prior_keys = set(ctx.grounding.cache)
            measure = operations.measure_windows if name == "measure_windows" else operations.inspect_patch
            stage = await measure(ctx, args, _depth_sample)
            if agent.measurement_progress(ctx, args, stage, prior_keys):
                ctx.log({"type": "measurement_progress", "turn": ctx.turns, "failures": policy.failures})
        elif policy.agent_led and name == "track_patches":
            policy.begin(ctx, args.get("frame"), ctx.recovery.remaining)
            stage = agent.track_patches(ctx, args)
        elif policy.agent_led and name == "clear_view":
            policy.begin(ctx, args.get("frame"), ctx.recovery.remaining)
            if (set(args) != {"frame", "direction"} or args["direction"] not in ("-X", "+Y", "-Y")
                    or ctx.actions or ctx.holding_likely or policy.monitor.loads
                    or not ctx.current_ee_pos or ctx.current_floor_z is None
                    or ctx.current_ee_pos[2] - ctx.current_floor_z < 0.15):
                raise adaptive.Interrupted("Need the initial raised free hand and a valid direction.")
            dialogue.one_attempt(ctx, name, args)
            ctx.direct_control = False
            try:
                done = await _handle_survey(ctx, call_id, args)
                stage = "View shift ended. Inspect current hand pose and image."
            finally:
                ctx.direct_control = True
        elif policy.agent_led and name == "relocate":
            policy.begin(ctx, args.get("frame"), ctx.recovery.remaining)
            view = ctx.grounding.images.get("birdview")
            if not view:
                raise adaptive.Interrupted("No overhead image available.")
            regions = agent.checked_windows(policy, args, coordinated._rgb(view).size)
            dialogue.one_attempt(ctx, name, args)
            ctx.visual_regions = regions
            ctx.direct_control = False
            ctx.grasp_plan = "side" if args["grasp"] == "side" else "top"
            policy.pick = "top_rim" if args["grasp"] == "rim" else args["grasp"]
            ctx.requires_container = args["support"] == "container"
            try:
                done = await _execute_contact(ctx, call_id, dict(
                    source="SOURCE", destination="DESTINATION", grasp=ctx.grasp_plan,
                    inclined=args["support"] == "incline"))
                stage = ctx.messages[prior]["content"]
            finally:
                if ctx.actions > start:
                    policy.source_window = None
                ctx.visual_regions.clear()
                ctx.direct_control = True
                ctx.grasp_plan = policy.pick = None
                ctx.requires_container = False
        elif policy.agent_led and name in ("push_at", "press_at"):
            policy.begin(ctx, args.get("frame"), ctx.recovery.remaining)
            dialogue.one_attempt(ctx, name, args)
            stage, done = await agent.contact(ctx, name, args, _step_mcp_act, _depth_sample)
        elif name in ("press", "push_line"):
            policy.begin(ctx, args.get("frame"), ctx.recovery.remaining)
            dialogue.one_attempt(ctx, name, args)
            stage, done = await stroke.execute(ctx, name, args, _step_mcp_act, _depth_sample)
        elif name in ("manipulate", "inspect_scene", "place_held", "compare"):
            policy.begin(ctx, args.get("frame"), ctx.recovery.remaining)
            dialogue.one_attempt(ctx, name, args)
            if name == "inspect_scene":
                params = program.inspection(ctx, args)
                if params["grasp"] == "side":
                    ctx.requires_container = await dialogue.survey_rims(
                        ctx, "container" if args["place"] == "inside_container" else "surface",
                        _measure_candidate,
                    )
                view = None
                if ctx.requires_between and ctx.grounding.images.get("birdview"):
                    # Refresh labels when a landmark-focused survey changes the crop set.
                    view = _indexed_observation(ctx, {"step": ctx.grounding.step,
                                                      "proprio": {"arms": ctx.observed_arms}},
                                                ctx.grounding.images)
                done = await _prepare_transfer(ctx, call_id, params)
                if not done and ctx.measured_candidates and ctx.visual_regions:
                    policy.survey = (ctx.grounding.generation, ctx.visual_regions.copy())
                if view and not done and ctx.adaptive.frame == frame + 1:
                    ctx.messages.append({"role": "user", "content": view})
            elif name == "compare":
                key = args.get("source")
                if (not isinstance(key, str) or key not in ctx.visual_regions
                        or set(args) != {"frame", "source"} or ctx.recovery.refresh_used):
                    raise adaptive.Interrupted("Select a current source for a single comparison")
                done = await _inspect_selection(ctx, call_id, key, "Review this match against other sources.")
            elif name == "place_held":
                done = await _redirect_program(ctx, call_id, args)
            else:
                done = await _execute_program(ctx, call_id, args)
            stage = next((m["content"] for m in ctx.messages[prior:] if m["role"] == "tool"),
                         ctx.recovery.stop_reason or "interrupted")
        elif name == "act":
            dialogue.one_attempt(ctx, name, args)
            if policy.cancelled:
                raise adaptive.Interrupted("Observe after cancellation")
            policy.check(ctx.actions)
            feedback, done = await _step_mcp_act(ctx, args)
            stage = feedback.get("reason") or feedback["outcome"]
        else:
            raise adaptive.Interrupted("Unknown goal")
        if ctx.actions > start or name == "inspect_scene":
            policy.failures = 0
            policy.last_correction = ""
    except adaptive.Interrupted as exc:
        stage = str(exc)
        policy.last_correction = stage
        if (policy.agent_led and ctx.actions == start and name in {"manipulate", "position", "servo_pose"}
                and args.get("frame") == frame and not stage.startswith("Unchanged proposal")):
            proposal = dialogue.grounded_request(ctx, name, args)
            summary = json.dumps(proposal, separators=(",", ":"))[:320]
            policy.rejected_requests.append(f"{name} {summary} — {stage[:180]}")
            del policy.rejected_requests[:-3]
        partial = isinstance(exc, adaptive.PartialReach) and ctx.actions > start
        policy.failures = 0 if partial else policy.failures + 1
        if policy.failures >= 3:
            ctx.recovery.stop_reason = "repeated_invalid_proposal"
            done = True
        del ctx.messages[prior:]
    except RuntimeError as exc:
        ctx.log({"type": "tool_error", "turn": ctx.turns, "tool": name, "error": str(exc)[:200]})
        del ctx.messages[prior:]
        stage, done = "MCP error", True
    finally:
        policy.stop_at = None
    report = {"type": "adaptive_event", "turn": ctx.turns, "frame": frame,
              "skill": name, "stage": stage, "actions": ctx.actions-start,
              "remaining": ctx.recovery.remaining, "positions": ctx.grounding.positions,
              "effects": policy.monitor.snapshot(ctx.grounding.generation)}
    if reach:
        report["reach"] = {**reach, **adaptive.reach_feedback(ctx, args["arm"], reach["target_xyz_m"])}
    ctx.log(report)
    if not any(m["role"] == "tool" for m in ctx.messages[prior:]):
        ctx.messages.append({"role": "tool", "tool_call_id": call_id, "content": json.dumps(report)})
    if not done and ctx.actions > start and ctx.last_act_observation and frame == policy.frame:
        obs = ctx.last_act_observation
        _remember_proprio(ctx, obs)
        meta = {"step": obs.get("step"), "proprio": obs.get("proprio", {}),
                "cameras": list(ctx.grounding.images)}
        content = _indexed_observation(ctx, meta, ctx.grounding.images)
        ctx.messages.append({"role": "user", "content": content})
    return done


DRIVER_MACRO_HANDLERS: dict[str, Handler] = {
    "coordinated_transfer": _coordinated_transfer,
    "transfer": _handle_transfer,
    "survey": _handle_survey,
    "prepare_transfer": _prepare_transfer,
    "servo_to": _handle_servo_to,
    "grasp_and_verify": _handle_grasp_and_verify,
}


def unknown_tool_message(name: str, tool_names: tuple[str, ...]) -> str:
    """Strict correction for an unregistered tool name (never a substitute)."""
    return f"error: unknown tool {name!r}. Available tools: {', '.join(tool_names)}. Call one of those."


def _selection_views(brief, front, *, preparing):
    """For visual selection keep the front view and current annotated evidence only."""
    if not front:
        return brief
    blocks = [
        {"type": "text", "text": "camera: agentview"},
        {"type": "image_url", "image_url": {"url": f"data:image/png;base64,{front}"}},
    ]
    if preparing:
        return [brief[0], {"role": "user", "content": blocks}]
    labels = ("Birdview candidates (", "Front crops", "Wrist detail", "All current letters")
    for msg in brief:
        if msg["role"] != "user" or not isinstance(msg.get("content"), list):
            continue
        parts = msg["content"]
        for label, image in zip(parts, parts[1:], strict=False):
            if label.get("text", "").startswith(labels) and image.get("type") == "image_url":
                blocks.extend([label, image])
    if not any(p.get("text", "").startswith((labels[0], labels[-1])) for p in blocks):
        return brief
    # Preserve assistant/tool pairs. Move only the latest evidence to the end.
    return [m for m in brief if m["role"] != "user"] + [{"role": "user", "content": blocks}]


def _paired_selection(ctx, instruction, messages, schemas):
    """Offer a visual decision before asking the model to localize by hand."""
    if (not ctx.assisted or not ctx.paired_regions or ctx.actions
            or "read_reference" in ctx.tool_names):
        return messages, schemas
    if ctx.turns:
        # An inspection or a declined proposal needs the original controls.
        # Preserve tool replies but remove superseded sheets of local letters.
        last = max((i for i, msg in enumerate(messages) if msg["role"] == "user"
                    and isinstance(msg.get("content"), list) and any(
                        b.get("text") == "camera: birdview" for b in msg["content"]
                    )), default=0)
        history = [msg for i, msg in enumerate(messages) if i >= last or msg["role"] != "user"]
        hint = (
            "\nUse the latest image letters only. coordinated_transfer measures depth automatically. "
            "For manual read_depth use a small patch, e.g. 7 by 7 pixels. Both endpoints count "
            "toward the 1024 pixel area limit. The labeled panels are resized previews."
        )
        return [dict(history[0], content=history[0]["content"] + hint), *history[1:]], schemas
    if len(messages) != 2 or not ctx.grounding.images.get("agentview"):
        return messages, schemas
    allowed = {"coordinated_transfer", "observe", "finish"}
    if not allowed.issubset(ctx.tool_names):
        return messages, schemas
    prompt = (
        f"Task: {instruction}\n"
        "Choose one tool. For two visible tabletop objects, use coordinated_transfer now. "
        "Match each object in the front view to a letter in its arm's wrist view and choose "
        "the destination letter from birdview. The driver measures depth, checks both grasps "
        "and executes the moves. For stacking, list the base first and the upper object second. "
        "If the images are ambiguous or you need other motions, call observe to inspect with "
        "the full controls, or finish if you cannot proceed."
    )
    return ([{"role": "system", "content": prompt}, messages[1]],
            [tool for tool in schemas if tool["function"]["name"] in allowed])


def _selection_context(ctx, instruction, messages, schemas):
    """Use current images and a short decision prompt before any contact motion."""
    if ctx.adaptive:
        if ctx.adaptive.agent_led:
            return (agent.recovery_context(messages, ctx.adaptive,
                                           seconds_left=ctx.adaptive.deadline-time.monotonic(),
                                           depth_left=ctx.recovery.depth_left),
                    agent.available_tools(schemas, ctx.recovery.depth_left, ctx.adaptive.monitor,
                                          actions=ctx.actions, holding=ctx.holding_likely,
                                          tilt_deg=ctx.current_tilt_deg,
                                          pending_source=ctx.adaptive.pending_source))
        if not ctx.direct_control and ctx.visual_regions and not ctx.adaptive.manual:
            front = ctx.grounding.images.get("agentview")
            if ctx.grasp_plan:
                front = front_context(front, ctx.context_pixels)
            if front:
                messages = _selection_views(messages, front, preparing=not ctx.turns)
        return dialogue.decision(ctx, instruction, messages, schemas)
    if "coordinated_transfer" in ctx.tool_names:
        return _paired_selection(ctx, instruction, messages, schemas)
    if (
        ctx.direct_control
        or not ctx.visual_regions
        or ctx.turns >= 5
        or ctx.grasp_plan == "manual"
        or (ctx.actions and not ctx.surveyed)
        or "transfer" not in ctx.tool_names
        or "read_reference" in ctx.tool_names
        or (not ctx.grasp_plan and not any(
            ctx.recovery.fits(grasp, ctx.requires_container) for grasp in ("top", "side")
        ))
    ):
        return messages, schemas
    prompt = (
        f"Task: {instruction}\n"
        "You select objects for a robot. Use transfer(source, destination) with letters from the "
        "LATEST birdview sheet. Call a single tool. Match the source in the front image by its "
        "shape, appearance and location relative to neighbors. Match it to the overhead view "
        "(rear is up, front down, left stays left). Ignore background and arm parts. "
        "If the task says between, use the middle candidate with the two landmark letters "
        "in the between array. Otherwise omit between. For an inclined support use inclined=true. "
        "A tall narrow item appears as a small circular cap from above. "
        "For packages use color, form and markings to identify the item. Check the destination's "
        "supporting surface, measured heights and window sizes."
    )
    if ctx.requires_container:
        prompt += " A container needs a visible rim. Match the raised ring to the destination."
    if ctx.context_pixels:
        prompt += (
            " The strip below the front view enlarges selected regions with their surroundings. "
            "All letters remain eligible. Look below each object for exposed edges, patterns or markings "
            "of what it rests on. Infer the named support's typical 3D shape and material first. "
            "Find that support in the front view. Check for direct support beneath the object ('on') "
            "or enclosing edges ('in'). In support_cue describe the visible evidence for that shape. "
            "Compare the rival's support in contrast."
        )
    preparing = ctx.turns == 0 and "prepare_transfer" in ctx.tool_names
    if preparing:
        prompt = (
            f"Task: {instruction}\nCall prepare_transfer first. Decide from agentview, without "
            "choosing letters yet. Use side for a tall upright source, top for low objects. "
            "For a flat box or thin packet, request inspect_thin=true to see the label. "
            "Use inclined=true if the intended supporting surface slopes. Choose manual "
            "for a task other than pick and place."
        )
        schemas = [t for t in schemas if t["function"]["name"] == "prepare_transfer"]
    elif ctx.grasp_plan:
        prompt += (
            " Identify the object independently of grasp direction. The driver chooses a feasible approach."
            " Use transfer for a clear match. When there are other objects, give cue (visible marking, "
            "shape or spatial relation), alternative (closest rival source) and contrast (its different "
            "visible feature). Use distinct source, destination and alternative letters. "
            "Match the printed name when readable. Never guess from height alone. "
            "Visibility confirms camera alignment only. For an unmeasured or uncertain source set "
            "uncertain=true for one inspection, then finish if unresolved."
        )
        schemas = [t for t in schemas if t["function"]["name"] in ("transfer", "finish")]
    elif ctx.surveyed:
        prompt += " Survey complete. Select from the refreshed sheet now."
    else:
        prompt += " For tall or occluded sources, call survey({}) BEFORE transfer to get a clear view."
    brief = [{"role": "system", "content": prompt}, *messages[1:]]
    # Omit the older overview after a survey so that stale letters cannot compete.
    if ctx.surveyed:
        brief = [m for i, m in enumerate(brief) if i != 1 or m["role"] != "user"]
    if ctx.recovery.events["occlusion_survey"]:
        # The tool reply to preparation describes the obstructed view. Keep
        # assistant/tool pairs intact, but discard the obsolete measurements.
        starts = {call["id"] for m in brief for call in m.get("tool_calls", [])
                  if call.get("function", {}).get("name") == "prepare_transfer"}
        brief = [{**m, "content": "View expired after survey."} if m.get("tool_call_id") in starts
                 else m for m in brief]
    if preparing or ctx.grasp_plan:
        front = ctx.grounding.images.get("agentview")
        if not preparing:
            front = front_context(front, ctx.context_pixels)
        brief = _selection_views(brief, front, preparing=preparing)
    if ctx.grounding.heights:
        # The compact visual prompt discards the original observation text.
        # Keep the latest measured Z next to the live image, never in cached instructions.
        z_text = "Current pinch center relative to the operating floor (base work surface), +Z up."
        if not preparing:
            z_text += " ee_z_above_top_m is signed (+ above the measured top). Check obstacles separately."
        z_text += "\n" + json.dumps(ctx.grounding.heights, separators=(",", ":"))
        height = {"type": "text", "text": z_text}
        if brief[-1]["role"] == "user" and isinstance(brief[-1].get("content"), list):
            brief[-1] = {**brief[-1], "content": [*brief[-1]["content"], height]}
        else:
            brief.append({"role": "user", "content": [height]})
    return brief, schemas


def _assisted_history(messages, ctx, image_window):
    """Bound old exchanges as complete groups. Keep current images and explicit memory."""
    pruned = prune_image_history(messages, max_recent_obs=image_window)
    # Candidate letters describe only the live snapshot. Keep the initial
    # overview for context, but remove stale sheets including their captions.
    sheets = [
        (i, j) for i, msg in enumerate(pruned)
        if msg["role"] == "user" and isinstance(msg.get("content"), list)
        for j, block in enumerate(msg["content"])
        if block.get("text", "").startswith("Birdview candidates (")
    ]
    for i, j in sheets[:-1] if ctx.visual_regions else sheets:
        blocks = list(pruned[i]["content"])
        del blocks[j:j+2]
        pruned[i] = {**pruned[i], "content": blocks}
    turns = [i for i, msg in enumerate(pruned) if msg["role"] == "assistant"]
    if len(turns) <= 4:
        return pruned
    # Keep instructions and reference, plus images surviving the image window.
    # The server supplies the briefing in the system message.
    out = []
    for i, msg in enumerate(pruned):
        content = msg.get("content")
        if turns[0] <= i < turns[-4]:
            if msg["role"] != "user" or not isinstance(content, list):
                continue
            if not any(block.get("type") == "image_url" for block in content):
                continue
        if msg["role"] == "tool" and isinstance(content, str):
            try:
                data = json.loads(content)
            except ValueError:
                data = None
            if isinstance(data, dict):
                data.pop("state_notes", None)
                data.pop("driver_memory", None)
                msg = {**msg, "content": json.dumps(data, separators=(",", ":"), ensure_ascii=False)}
        out.append(msg)
    notes = ctx.state_notes()
    if notes:
        notes.pop("recent_actions", None)
        notes.pop("recent_depth_reads", None)
        out.append({"role": "user", "content": "Current state_notes: " + json.dumps(
            notes, separators=(",", ":"), ensure_ascii=False
        )})
    return out


def _image_reserve(part: dict[str, Any], model: str) -> int:
    """Bounded camera panels only. Keep the large fallback for unknown inputs."""
    url = (part.get("image_url") or {}).get("url", "")
    prefix = "data:image/png;base64,"
    if model in ("gpt-6-luna", "gpt-6.1-sol") and url.startswith(prefix):
        try:
            header = base64.b64decode(url[len(prefix):len(prefix) + 32], validate=True)
            if len(header) == 24 and header[:8] == b"\x89PNG\r\n\x1a\n" and header[12:16] == b"IHDR":
                w, h = struct.unpack(">II", header[16:])
                if model == "gpt-6-luna" and (w, h) == (256, 256):
                    return 1024
                # Steps 109-110: peak entire SOL input 3,107 tokens across 194 requests.
                if (model == "gpt-6.1-sol" and 0 < w <= 1536 and 0 < h <= 1536
                        and w*h <= 1048576):
                    return 4096
        except ValueError:
            pass
    return 16384


def _prompt_reserve(
    messages: list[dict[str, Any]], schemas: list[dict[str, Any]], model: str = ""
) -> int:
    """Conservative local estimate, not provider-side multimodal metering."""
    reserve = 1024 + len(json.dumps(schemas).encode())
    for message in messages:
        content = message.get("content")
        if isinstance(content, list):
            text_parts = [part for part in content if part.get("type") != "image_url"]
            reserve += sum(
                _image_reserve(part, model) for part in content if part.get("type") == "image_url"
            )
            message = {**message, "content": text_parts}
        reserve += 32 + len(json.dumps(message).encode())
    return reserve


def _fit_atomic_history(messages, tools, model, reserve, remaining):
    """Drop whole older exchanges only to recover a usable late reply."""
    if remaining - reserve >= 512:
        return messages, reserve
    turns = [i for i, msg in enumerate(messages) if msg["role"] == "assistant"]
    for start in turns[1:]:
        candidate = [msg for i, msg in enumerate(messages)
                     if i >= start or msg["role"] not in ("assistant", "tool")]
        revised = _prompt_reserve(candidate, tools, model)
        if remaining - revised >= 512:
            return candidate, revised
    return messages, reserve


def _decision_budget(messages, tools, model, reserve, remaining, spent, turns):
    """Report late-turn headroom without loosening caps or displacing a final short reply."""
    if turns < 3 or not spent or not 512 < remaining-reserve <= 4*spent/turns:
        return messages, reserve
    notice = {"role": "user", "content": (
        f"Driver budget: {remaining} tokens left. Recent mean cost {round(spent/turns)} per turn. "
        f"This request needs about {reserve} tokens reserved before completion. Future costs vary. "
        "Another turn may not fit. Reuse valid measurements. Preserve safety and report uncertainty."
    )}
    updated = [*messages, notice]
    revised = _prompt_reserve(updated, tools, model)
    return (updated, revised) if remaining-revised >= 512 else (messages, reserve)


async def run_llm_episode(
    server_args: list[str],
    base_url: str,
    model: str,
    api_key: str,
    task_instruction: str | None = None,
    previous_request: str | None = None,
    max_turns: int | None = None,
    transcript_path: str | None = None,
    max_image_obs: int | None = None,
    policy: str = "assisted",
    episode_tokens: int | None = None,
) -> dict[str, Any]:
    """Drive one episode: MCP server subprocess + OpenAI-compatible chat loop."""
    if model == model_planned.HYBRID and (
        policy not in ("model_planned", "adaptive") or _wire_model(model) != model
    ):
        raise ValueError("sol-luna requires model_planned or adaptive and an unprefixed provider")
    gear = policy == "gear"
    with_planner = model == agent.GEAR_MODEL
    if (with_planner and not gear) or (
        gear and (model not in (agent.GEAR_MODEL, "gpt-6.1-sol") or _wire_model(model) != model)
    ):
        raise ValueError("Use --policy gear with unprefixed --model luna-sol or gpt-6.1-sol")
    atomic = policy in agent.ATOMIC_POLICIES
    agent_led = atomic or policy == "agent"
    if not atomic and policy not in ("minimal", "assisted", "adaptive", "model_planned", "agent"):
        raise ValueError("Unknown policy")
    token_limit = (
        int(os.environ.get("PAI_LLM_EPISODE_TOKENS", "500000")) if episode_tokens is None else episode_tokens
    )
    if atomic:
        token_limit = min(token_limit, agent.ATOMIC_TOKEN_LIMIT)
    per_call = int(os.environ.get("PAI_LLM_MAX_TOKENS", "4096"))
    if min(token_limit, per_call) <= 0:
        raise ValueError("Episode and completion token limits must be positive")
    params = server_parameters(server_args)
    async with stdio_client(params) as (read, write):
        async with ClientSession(read, write) as session:
            await session.initialize()

            status = json_text(await session.call_tool("status", {}))
            instruction = task_instruction
            if not instruction:
                backend = status.get("backend") or {}
                instruction = backend.get("language_instruction") or status["handshake"]["identity"].get(
                    "task_name"
                ) or status["handshake"]["identity"].get("task", "complete the task")
            budget = status["budgets"]["model_actions"]["limit"]
            arms = status["handshake"]["control_profile"]["arms"]
            wall = status["budgets"].get("wall_seconds", {})
            deadline = time.monotonic() + wall.get("limit", 600) - wall.get("elapsed", 0)
            planned = policy == "model_planned"
            direct = planned or agent_led or policy == "minimal" or set(arms) != {"robot0"}
            tool_schemas = _tool_schemas(
                await session.list_tools(), macros=not direct and policy == "assisted",
                grounding=policy == "assisted"
            )
            if atomic:
                tool_schemas = agent.atomic_tools(tool_schemas, arms)
                if gear:
                    tool_schemas = [t for t in tool_schemas if t["function"]["name"] in agent.GEAR_TOOLS]
            elif policy == "agent":
                tool_schemas = agent.tools(tool_schemas, arms)
            else:
                tool_schemas = [s for s in tool_schemas if s["function"]["name"] != "check_reachability"]
            if policy == "adaptive":
                tool_schemas = adaptive.tools(tool_schemas, arms)
            elif planned:
                tool_schemas = model_planned.tools(tool_schemas, arms)
            capabilities = {tool["function"]["name"] for tool in tool_schemas}
            paired = (policy == "assisted" and len(arms) == 2 and {"act", "read_depth"} <= capabilities
                      and all(a.get("gripper", {}).get("mode") == "ratio" for a in arms.values()))
            if paired:
                tool_schemas.append(coordinated.schema(arms))
            from recording.progress import Progress

            log_path = Path(transcript_path).with_name("progress.jsonl") if transcript_path else None
            progress = Progress(log_path, console="--live" in server_args)
            progress.record({"type": "starting", "reason": f"{model} / {policy}"})
            transcript: list[dict[str, Any]] = []

            def _log(entry: dict[str, Any]) -> None:
                progress.record(entry)
                transcript.append(entry)
                if transcript_path is None:
                    return
                try:
                    with open(transcript_path, "w", encoding="utf-8") as f:
                        json.dump(transcript, f, indent=2, ensure_ascii=False, default=str)
                except OSError:
                    pass

            # v1.1 (D-020): inject the robot briefing BEFORE the first tool call
            briefing = None
            try:
                b = json_text(await session.call_tool("get_briefing", {}))
                briefing = b.get("briefing")
            except Exception:
                briefing = status["handshake"].get("briefing")
            system_text = SYSTEM_PROMPT.format(task=instruction)
            if direct:
                system_text = (
                    f"Task: {instruction}\nControl all arms together using act(arms=...). "
                    "Include every arm ID on each call. Use {} for an arm holding position. "
                    "Use bounded world delta_pos [x,y,z] in meters and gripper 0=open, 1=closed. "
                    "Use observe for images, read_depth for localization and status to verify success. "
                    "Check each arm's feedback before moving again. Finish when successful. "
                    f"Arm IDs and limits: {json.dumps(arms)}"
                )
            if policy == "assisted" and any(t["function"]["name"] == "read_depth" for t in tool_schemas):
                system_text += (
                    "\nFor read_depth, set label and intent (transport, push or pull) on the source "
                    "before interaction. Specify arm for multiple arms. Recheck that label without intent "
                    "after moving, from two views if possible. Verify identity visually. A held result "
                    "indicates jaw evidence only. If source_stationary, suspect a miss or wrong object. "
                    "If uncertain, inspect before carrying. For pushing or pulling use bounded act, "
                    "skip irrelevant grasp or release phases and check the requested effect via status."
                )
            if paired:
                system_text += (
                    "\nFor two tabletop picks with labeled wrist images, call coordinated_transfer once. "
                    "Assign each arm the requested source letter from its own wrist and a support letter "
                    "from birdview. A shared support uses the same destination twice. Check the front "
                    "view and colors. Letters are local to the current observation. If ambiguous, "
                    "inspect or finish. Use direct controls for other tasks."
                )
            if briefing:
                brief_clean = dict(briefing)
                scene = brief_clean.get("scene")
                if isinstance(scene, dict) and isinstance(scene.get("camera_parameters"), dict):
                    scene = dict(scene)
                    scene["camera_parameters"] = {
                        cam: {
                            k: v
                            for k, v in (params or {}).items()
                            if k in ("pos", "image_right_world", "image_up_world")
                        }
                        for cam, params in scene["camera_parameters"].items()
                        if isinstance(params, dict)
                    }
                    brief_clean["scene"] = scene
                system_text += "\n\nRobot briefing (read before planning):\n" + json.dumps(
                    brief_clean, separators=(",", ":"), ensure_ascii=False, default=str
                )

            if atomic:
                system_text = agent.atomic_prompt(arms, policy)
            elif policy == "agent":
                system_text = agent.prompt(arms)
                if "check_reachability" in capabilities:
                    system_text += (
                        " A goal may require multiple operations. A skill rejection only rules out that "
                        "proposal. Use check_reachability for uncertain poses. Decide how to compose "
                        "safe actions yourself. Distinguish incomplete evidence from impossibility."
                    )
            elif policy == "adaptive":
                system_text = adaptive.prompt(instruction, arms)
            elif planned:
                system_text = model_planned.prompt(instruction, arms)
            if briefing and not direct:
                tool_schemas = [t for t in tool_schemas if t["function"]["name"] != "get_briefing"]
            messages: list[dict[str, Any]] = [{"role": "system", "content": system_text}]
            command = (agent.command_message(instruction, previous_request if task_instruction else None)
                       if agent_led else None)
            _log({"type": "system", "content": system_text})
            if command:
                _log({"type": "command", "content": command["content"]})
            tool_names = tuple(s["function"]["name"] for s in tool_schemas)
            ctx = _DriverContext(
                session=session, messages=messages, log=_log, tool_names=tool_names, direct_control=direct
            )
            ctx.hybrid = model == model_planned.HYBRID
            ctx.assisted = policy == "assisted"
            if agent_led or policy == "adaptive":
                ctx.adaptive = adaptive.State(deadline, agent_led=agent_led, atomic=atomic)
            elif not planned:
                words = instruction.casefold().split()
                ctx.requires_between = "between" in words
                ctx.requires_container = _container_destination(instruction)
            ctx.grounding.limits = arms
            ctx.recovery.update(status["budgets"])
            turns = 0
            turn_limit = max_turns or (budget * 3)

            # v1.3 (D-024): pre-fetch the initial observation — the model never
            # starts blind (GPT-GEAR Algorithm 1 step 1). Direct fetch: a
            # bootstrap tool-role message would have no matching assistant
            # tool_call, so only the user message is appended.
            obs_result = await ctx.session.call_tool("observe", {})
            obs_payload = _public_feedback(json_text(obs_result))
            _remember_proprio(ctx, obs_payload)
            obs_meta = {
                "step": obs_payload["step"],
                "frame": obs_payload["frame"],
                "proprio": obs_payload["proprio"],
                "cameras": list((obs_payload.get("cameras") or {}).keys()),
            }
            obs_images = observe_images_b64(obs_result, obs_meta)
            if not obs_images and obs_payload.get("cameras_b64"):
                obs_images = dict(obs_payload["cameras_b64"])
            ctx.grounding.snapshot(obs_meta, obs_images)
            messages.append(
                {"role": "user", "content": _indexed_observation(ctx, obs_meta, obs_images)}
            )
            _log({"type": "observe_result", "turn": 0, "bootstrap": True, "meta": obs_meta,
                  "images": len(obs_images),
                  "image_bytes": {k: len(v) for k, v in obs_images.items()}})

            # v1.3 (D-025): deliver the reference AFTER the initial observation,
            # BEFORE the first act (GPT-GEAR Algorithm 1 step 2)
            if "read_reference" in tool_names:
                ref = json_text(await ctx.session.call_tool("read_reference", {}))
                if ref.get("outcome") == "completed":
                    text = format_reference_text(ref["reference"])
                    messages.append(
                        {
                            "role": "user",
                            "content": (
                                "Reference (prevalidated demonstration context for this "
                                "task — follow the steps in order, adapting to the live "
                                "scene):\n" + text
                            ),
                        }
                    )
                    _log({"type": "reference_delivered", "turn": 0,
                          "steps": len((ref.get("reference") or {}).get("steps") or [])})

            image_window = (
                max_image_obs
                if max_image_obs is not None
                else int(os.environ.get("PAI_LLM_IMAGE_WINDOW", "1"))
            )
            vlm_ms_samples: list[float] = []
            prompt_tokens_total = 0
            completion_tokens_total = 0
            total_tokens_total = 0
            driver_stop = None
            strategy = None

            async with httpx.AsyncClient() as client:
                initially_active = status.get("active", True) and not status.get("backend", {}).get("success")
                while turns < turn_limit and initially_active:
                    if ctx.adaptive:
                        if gear:
                            agent.sensing_feedback(ctx.adaptive, ctx.actions, [])
                        ctx.adaptive.tokens = token_limit - total_tokens_total
                        if not ctx.adaptive.agent_led:
                            await contact_view.survey(ctx, instruction, _depth_sample)
                        pruned = adaptive.history(messages)
                        if atomic:
                            pruned = agent.compact_results(pruned)
                    elif planned:
                        if model_planned.inactive(transcript, turns):
                            driver_stop = "no_motion_progress"
                            break
                        await model_planned.survey_views(ctx, _depth_sample)
                        await model_planned.survey_relations(ctx, instruction, _depth_sample)
                        pruned = model_planned.history(messages)
                    elif direct:
                        pruned = prune_image_history(messages, max_recent_obs=image_window)
                    else:
                        pruned = _assisted_history(messages, ctx, image_window)
                    pruned, request_tools = _selection_context(ctx, instruction, pruned, tool_schemas)
                    if command:
                        pruned = [pruned[0], command, *pruned[1:]]
                    if planned:
                        pruned, request_tools = model_planned.context(ctx,instruction,pruned,request_tools)
                    offered = tuple(t["function"]["name"] for t in request_tools)
                    planning = with_planner and strategy is None
                    if planning:
                        active_model, route = "gpt-6-luna", "plan"
                        pruned, request_tools = agent.gear_request(arms, command), []
                    elif gear:
                        active_model, route = "gpt-6.1-sol", "vision_control"
                        if strategy is not None:
                            pruned.insert(2, {"role": "user", "content": "Advisory plan: " + strategy})
                    else:
                        active_model, route = model_planned.route(model, ctx, transcript)
                    reserve = _prompt_reserve(pruned, request_tools, active_model)
                    if (ctx.adaptive and ctx.adaptive.agent_led
                            and reserve + 4096 > token_limit - total_tokens_total):
                        packed = agent.compact_views(pruned)
                        reduced = _prompt_reserve(packed, request_tools, active_model)
                        if reduced < reserve:
                            _log({"type": "packed_views", "turn": turns+1,
                                  "prior_reserve": reserve, "reserve": reduced})
                            pruned, reserve = packed, reduced
                    if atomic:
                        before = reserve
                        pruned, reserve = _fit_atomic_history(
                            pruned, request_tools, active_model, reserve, token_limit-total_tokens_total)
                        if reserve < before:
                            _log({"type": "trimmed_history", "turn": turns+1,
                                  "prior_reserve": before, "reserve": reserve})
                    if (ctx.hybrid and active_model == "gpt-6.1-sol"
                            and reserve + 512 > token_limit - total_tokens_total):
                        # A late recovery may not fit SOL's conservative image reserve.
                        active_model, route = "gpt-6-luna", "budget_fallback"
                        reserve = _prompt_reserve(pruned, request_tools, active_model)
                    if ctx.adaptive and ctx.adaptive.agent_led:
                        pruned, reserve = _decision_budget(
                            pruned, request_tools, active_model, reserve, token_limit-total_tokens_total,
                            total_tokens_total, turns)
                    _log({"type": "request_budget", "turn": turns + 1, "step": ctx.grounding.step,
                          "reserve": reserve, "remaining": token_limit - total_tokens_total})
                    available = token_limit - total_tokens_total - reserve
                    if available <= 0:
                        driver_stop = "token_budget_exhausted"
                        break
                    turns += 1
                    ctx.turns = turns
                    t0 = time.monotonic()
                    try:
                        resp = await asyncio.wait_for(
                            _chat(
                                client, base_url, active_model, api_key, pruned, request_tools,
                                max_tokens=min(per_call, available),
                                **({"planning": True} if planning else {}),
                            ),
                            timeout=deadline - t0,
                        )
                    except RuntimeError as exc:
                        if not str(exc).startswith("chat failed (status "):
                            raise
                        driver_stop = "chat_http_" + str(exc).split("status ")[1].split(")")[0]
                        _log({"type": "chat_error", "turn": turns, "reason": driver_stop,
                              "request": request_profile(pruned, request_tools, reserve),
                              "roles": [m["role"] for m in pruned],
                              "error": exc.details if isinstance(exc, ChatRejected) else {}})
                        break
                    except asyncio.TimeoutError:
                        driver_stop = "wall_clock_budget_exhausted"
                        break
                    vlm_ms = round((time.monotonic() - t0) * 1000.0, 2)
                    vlm_ms_samples.append(vlm_ms)
                    usage = resp.get("usage") or {}
                    p_tok = int(usage.get("prompt_tokens") or 0)
                    c_tok = int(usage.get("completion_tokens") or 0)
                    t_tok = int(usage.get("total_tokens") or 0)
                    if t_tok <= 0 and (p_tok <= 0 or "completion_tokens" not in usage):
                        driver_stop = "token_usage_unavailable"
                        break
                    t_tok = max(t_tok, p_tok + c_tok)
                    prompt_tokens_total += p_tok
                    completion_tokens_total += c_tok
                    total_tokens_total += t_tok
                    ctx.recovery.token_headroom = token_limit - total_tokens_total - reserve
                    choice = (resp.get("choices") or [{}])[0]
                    calls = _tool_calls(choice)
                    phase = "planning" if planning else _turn_phase(calls, ctx.holding_likely, direct)
                    if planned and len(calls) == 1 and calls[0]["function"]["name"] in (
                        "reaching", "operating"
                    ):
                        phase = calls[0]["function"]["name"]
                    ctx.phase_tokens[phase] += t_tok
                    ctx.phase_turns[phase] += 1
                    _log({
                        "phase": phase,
                        "model": active_model,
                        "route": route,
                        "reasoning_effort": ("xhigh" if planning else
                                             "low" if active_model == "gpt-6.1-sol" else
                                             "none" if active_model == "gpt-6-luna" else None),
                        "cached_tokens": (usage.get("prompt_tokens_details") or {}).get("cached_tokens"),
                        "request_system_sha256": hashlib.sha256(pruned[0]["content"].encode()).hexdigest(),
                        "type": "assistant",
                        "turn": turns,
                        "vlm_ms": vlm_ms,
                        "request": request_profile(pruned, request_tools, reserve),
                        # Receipt replay synthesizes IDs. Their JSON lengths matter at the budget boundary.
                        "call_id_sizes": [len(json.dumps(c.get("id", ""))) - 2 for c in calls],
                        "usage": {"prompt_tokens": p_tok, "completion_tokens": c_tok, "total_tokens": t_tok},
                        "tool_calls": [
                            {"name": c["function"]["name"], "arguments": c["function"].get("arguments")}
                            for c in calls
                        ],
                        "content": (choice.get("message") or {}).get("content"),
                    })
                    if total_tokens_total >= token_limit:
                        # Charge and record the final reply, without executing it.
                        driver_stop = "token_budget_exhausted"
                        break
                    if planning:
                        strategy = ((choice.get("message") or {}).get("content") or "").strip()
                        if calls or not strategy:
                            driver_stop = "invalid_plan"
                            break
                        continue
                    batch = (gear and 2 <= len(calls) <= min(4, ctx.recovery.depth_left or 0)
                             and "read_depth" in offered
                             and all(c["function"]["name"] == "read_depth" for c in calls))
                    if ctx.adaptive and not batch and (
                            len(calls) != 1 or calls[0]["function"]["name"] not in offered):
                        ctx.adaptive.failures += 1
                        if ctx.adaptive.failures >= 3:
                            driver_stop = "repeated_invalid_proposal"
                            break
                    if atomic and any(c["function"]["name"] not in offered for c in calls):
                        messages.append({"role": "user", "content": "Unavailable tool. No action taken."})
                        continue
                    if not calls:
                        text = (choice.get("message") or {}).get("content") or ""
                        messages.append({"role": "assistant", "content": text or "(no tool call)"})
                        messages.append(
                            {
                                "role": "user",
                                "content": "Choose one of the available tools: " + ", ".join(offered),
                            }
                        )
                        continue
                    # Log the original response above. Do not replay thousands of
                    # corrupt tokens to the model or dispatch a partial command.
                    decoded = []
                    history_calls = calls
                    if planned or ctx.adaptive:
                        decoded = [adaptive.arguments(c["function"].get("arguments")) for c in calls]
                        history_calls = [
                            c if args is not None else {**c, "function": {**c["function"], "arguments": "{}"}}
                            for c, args in zip(calls, decoded, strict=True)
                        ]
                    messages.append(
                        {
                            "role": "assistant",
                            "content": choice.get("message", {}).get("content"),
                            "tool_calls": history_calls,
                        }
                    )
                    stop = False
                    replies_start = len(messages)
                    if gear and (batch or len(calls) == 1) and all(a is not None for a in decoded):
                        agent.sensing_feedback(ctx.adaptive, ctx.actions, [
                            (c["function"]["name"], a) for c, a in zip(calls, decoded, strict=True)])
                    if batch and any(a is None or model_planned.depth_issue(
                            ctx.grounding, a.get("camera"), a.get("region")) for a in decoded):
                        for call in calls:
                            messages.append({"role": "tool", "tool_call_id": call["id"],
                                             "content": "Invalid batch. Check RGB regions. No reads."})
                        continue
                    if (planned and "read_depth" in offered
                            and all(c["function"]["name"] == "read_depth" for c in calls)):
                        try:
                            readings = await model_planned.read_regions(ctx, decoded, _depth_sample)
                        except adaptive.Interrupted as exc:
                            ctx.log({"type": "invalid_arguments", "turn": ctx.turns,
                                     "tool": "read_depth", "reason": str(exc)})
                            readings = [{"error": str(exc)}] * len(calls)
                        except RuntimeError as exc:
                            ctx.log({"type": "tool_error", "turn": ctx.turns,
                                     "tool": "read_depth", "error": str(exc)[:200]})
                            driver_stop = "depth_tool_error"
                            break
                        for call, reading in zip(calls, readings, strict=True):
                            messages.append({"role": "tool", "tool_call_id": call.get("id", "read_depth"),
                                             "content": json.dumps(reading)})
                        continue
                    for call_index, call in enumerate(calls):
                        fn = call["function"]
                        name = fn["name"]
                        call_id = call.get("id", name)

                        if (planned or ctx.adaptive) and len(calls) > 1 and not batch:
                            ctx.messages.append({"role": "tool", "tool_call_id": call_id,
                                                 "content": "No actions taken. Submit one decision."})
                            continue

                        if planned:
                            args = decoded[0]
                            if args is None:
                                messages.append({"role": "tool", "tool_call_id": call_id,
                                                 "content": "Invalid JSON. Submit one complete object."})
                                continue
                        elif ctx.adaptive:
                            args = decoded[call_index]
                            if args is None:
                                if name in offered:
                                    ctx.adaptive.failures += 1
                                issue = ("Invalid JSON arguments. No motion. Send one complete object "
                                         "with only the required fields for this frame.")
                                ctx.adaptive.last_correction = issue
                                ctx.log({"type": "invalid_arguments", "turn": ctx.turns, "tool": name})
                                messages.append({"role": "tool", "tool_call_id": call_id, "content": issue})
                                if ctx.adaptive.failures >= 3:
                                    driver_stop = "repeated_invalid_proposal"
                                    stop = True
                                    break
                                continue
                        else:
                            try:
                                args = json.loads(fn.get("arguments") or "{}")
                            except (ValueError, TypeError):
                                args = {}
                            if not isinstance(args, dict):
                                args = {}

                        if (ctx.adaptive and name in {"observe", "read_depth"} and name in offered
                                and ctx.recovery.duplicate(ctx.grounding.step, name, args)):
                            ctx.adaptive.failures += 1
                            if ctx.adaptive.failures >= 2:
                                driver_stop = "unchanged_observation"
                                stop = True
                                break
                            messages.append({"role": "tool", "tool_call_id": call_id,
                                             "content": "No scene change. Use a different probe or goal."})
                            continue
                        if ctx.assisted and not direct and ctx.grasp_plan in ("top", "side"):
                            if ctx.recovery.duplicate(ctx.grounding.step, name, args):
                                driver_stop = "unchanged_observation"
                                stop = True
                                break
                            if ctx.recovery.refresh_used and name not in ("transfer", "finish", "status"):
                                driver_stop = "unresolved_selection"
                                stop = True
                                break
                        # A reply to the visual choice must never execute a stale
                        # motion just because the server supports that tool.
                        handler = TOOL_HANDLERS.get(name) if name in offered else None
                        if handler is None and name in offered:
                            handler = DRIVER_MACRO_HANDLERS.get(name)
                        if ctx.adaptive and name in offered and name in (
                            "act", "position", "cancel", "manipulate", "inspect_scene",
                            "press", "push_line", "push_at", "press_at", "relocate", "clear_view",
                            "track_patches", "operate", "servo_pose", "inspect_patch", "plan_motion",
                            "measure_windows", "servo_path",
                            "place_held", "take_control", "compare", "resume_selection", "select_one",
                        ):
                            if await _adaptive_call(ctx, name, call_id, args):
                                driver_stop = ctx.recovery.stop_reason
                                stop = True
                                break
                            continue
                        if planned and name in ("map_points", "nudge") and name in offered:
                            try:
                                if name == "map_points":
                                    model_planned.map_points(ctx, args)
                                    reply = "Saved static points. Choose a motion."
                                else:
                                    args = model_planned.nudge(ctx, args)
                                    name = "operating"
                                    reply = None
                            except adaptive.Interrupted as exc:
                                reply = str(exc)
                            if reply:
                                messages.append({"role": "tool", "tool_call_id": call_id, "content": reply})
                                continue
                        is_mode = planned and name in ("reaching", "operating") and name in offered
                        if planned and name == "revise" and name in offered:
                            handler = _revise_selection
                        if planned and name == "measure" and name in offered:
                            handler = _measure_regions
                        if handler is None and not is_mode:
                            # v1.2 (D-021): strict dispatch — unknown tool names
                            # get an explicit corrective message, never a silent
                            # substitute (the v1.1 `else: status` fallback once
                            # swallowed read_depth calls that way).
                            ctx.log({"type": "unknown_tool", "turn": ctx.turns, "name": name})
                            ctx.messages.append(
                                {
                                    "role": "tool",
                                    "tool_call_id": call_id,
                                    "content": unknown_tool_message(name, offered),
                                }
                            )
                            continue
                        try:
                            if is_mode:
                                ended = await _planned_call(ctx, name, call_id, args, deadline)
                            else:
                                ended = await handler(ctx, call_id, args)
                            if ended:
                                driver_stop = ctx.recovery.stop_reason
                                stop = True
                                break
                        except RuntimeError as exc:
                            # v1.5 (D-035): a tool-level failure (e.g. acting
                            # into a natively-terminated episode) must end the
                            # loop GRACEFULLY — crashing the driver loses the
                            # session's recorded result (g3/g4: a successful
                            # run recorded as a crash).
                            ctx.log({"type": "tool_error", "turn": ctx.turns,
                                     "tool": name, "error": str(exc)[:200]})
                            ctx.messages.append(
                                {
                                    "role": "tool",
                                    "tool_call_id": call_id,
                                    "content": (
                                        f"error: {str(exc)[:200]} — the episode has ended; "
                                        f"call status to see the final result."
                                    ),
                                }
                            )
                            stop = True
                            break
                    if stop:
                        break
                    # An observe handler also appends a user image message. Keep all
                    # tool replies contiguous before delivering any images in this turn.
                    messages[replies_start:] = sorted(
                        messages[replies_start:], key=lambda message: message["role"] != "tool"
                    )

            if driver_stop:
                _log({"type": "driver_stop", "reason": driver_stop, "total_tokens": total_tokens_total})
            await session.call_tool("finish", {"reason": driver_stop or "driver_loop_end"})
            final = json_text(await session.call_tool("status", {}))
            result = final.get("result", {})
            progress.record({"type": "complete", "reason": (
                f"success={bool(result.get('success'))} / {driver_stop or final.get('stop_reason')}"
            )})
            mean_vlm_ms = (
                round(sum(vlm_ms_samples) / len(vlm_ms_samples), 2) if vlm_ms_samples else None
            )
            metrics = {
                "turns": turns,
                "prompt_tokens": prompt_tokens_total,
                "completion_tokens": completion_tokens_total,
                "total_tokens": total_tokens_total,
                "token_limit": token_limit,
                "model": _wire_model(model),
                "system_prompt_sha256": hashlib.sha256(system_text.encode()).hexdigest(),
                "image_window": image_window,
                "completion_limit": per_call,
                "policy": policy,
                "direct_control": direct,
                "driver_stop_reason": driver_stop,
                "phase_actions": dict(ctx.phase_actions),
                "phase_tokens": dict(ctx.phase_tokens),
                "phase_turns": dict(ctx.phase_turns),
                "rejected_actions": ctx.rejected,
                "effect_transitions": dict(ctx.effect.evidence),
                "recovery_events": dict(ctx.recovery.events),
                "final_effect": ctx.effect.summary(),
                "native_success": bool(result.get("success", False)),
                "selection": selection_audit(
                    transcript, result.get("success"),
                    status["handshake"].get("observation_profile", {}).get("cameras", []),
                ),
                "mean_vlm_ms": mean_vlm_ms,
            }
            if transcript_path is not None:
                try:
                    mpath = Path(transcript_path).parent / "driver_metrics.json"
                    mpath.write_text(json.dumps(metrics, indent=2) + "\n", encoding="utf-8")
                except OSError:
                    pass
            return {
                "success": bool(result.get("success", False)),
                "reason": result.get("reason"),
                "stop_reason": driver_stop or final.get("stop_reason"),
                "model_actions_used": final["budgets"]["model_actions"]["used"],
                "model_actions_limit": final["budgets"]["model_actions"]["limit"],
                **metrics,
            }


def main() -> int:
    """CLI entry (called from `pai drive`)."""
    return 0


if __name__ == "__main__":  # pragma: no cover
    print("use: pai drive ...", file=sys.stderr)
    raise SystemExit(2)
