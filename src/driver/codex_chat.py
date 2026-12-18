"""Codex CLI chat backend: a drop-in for `driver.llm_agent._chat` without an API key.

Each driver turn becomes one non-interactive `codex exec` call that uses the
user's existing Codex login. The OpenAI-style conversation (system prompt,
tool schemas, tool results, camera images) is rendered into one prompt, camera
images are attached with `-i`, and `--output-schema` forces a JSON reply that
is converted back into a Chat Completions response with real token usage.

Codex's own agent tools (shell, browser, apps, ...) are disabled and the user
config is ignored, so each call is a single tool-free model reply.

Environment overrides:
  PAI_CODEX_BIN        codex executable (default: codex)
  PAI_CODEX_REASONING  reasoning effort passed to codex (default: low; empty = codex default)
"""

from __future__ import annotations

import asyncio
import base64
import json
import os
import subprocess
import tempfile
import uuid
from functools import lru_cache
from pathlib import Path
from typing import Any

# Codex features that would let the agent act on its own instead of replying.
# Only names the installed codex reports are passed (unknown names are an error).
_DISABLE_FEATURES = (
    "shell_tool", "unified_exec", "apps", "plugins", "browser_use", "browser_use_external",
    "computer_use", "image_generation", "multi_agent", "goals", "hooks", "view_image",
    "in_app_browser", "tool_suggest", "sleep_tool", "remote_plugin",
)

REPLY_SCHEMA: dict[str, Any] = {
    "type": "object",
    "additionalProperties": False,
    "required": ["content", "tool_calls"],
    "properties": {
        "content": {"type": ["string", "null"]},
        "tool_calls": {
            "type": "array",
            "items": {
                "type": "object",
                "additionalProperties": False,
                "required": ["name", "arguments"],
                "properties": {"name": {"type": "string"}, "arguments": {"type": "string"}},
            },
        },
    },
}

_REPLY_RULES = """\
## How to reply
You are the policy in this conversation. Do not run commands or use any tool of your own.
Reply with exactly one JSON object:
{"content": <short reasoning text or null>,
 "tool_calls": [{"name": <tool name>, "arguments": <JSON object encoded as a string>}]}
Only call tools listed under "Tools", with arguments matching their parameters.
Use an empty tool_calls list only when you intend to stop.
Images are attached in the order of their [image #N] markers."""


def codex_bin() -> str:
    return os.environ.get("PAI_CODEX_BIN") or "codex"


@lru_cache(maxsize=4)
def _known_features(binary: str) -> frozenset[str]:
    try:
        out = subprocess.run(
            [binary, "features", "list"], capture_output=True, text=True, timeout=30, check=False
        ).stdout
    except (OSError, subprocess.SubprocessError):
        return frozenset()
    return frozenset(line.split()[0] for line in out.splitlines() if line.strip())


def _data_url_bytes(url: str) -> tuple[bytes, str] | None:
    if not url.startswith("data:image/") or ";base64," not in url:
        return None
    head, b64 = url.split(",", 1)
    ext = head[len("data:image/"):].split(";", 1)[0] or "png"
    try:
        return base64.b64decode(b64), "jpg" if ext == "jpeg" else ext
    except ValueError:
        return None


def _render_content(content: Any, images: list[tuple[bytes, str]]) -> str:
    """Text of one message; images are collected and replaced by [image #N] markers."""
    if content is None:
        return ""
    if isinstance(content, str):
        return content
    if not isinstance(content, list):
        return json.dumps(content, ensure_ascii=False)
    parts: list[str] = []
    for part in content:
        kind = part.get("type") if isinstance(part, dict) else None
        if kind == "text":
            parts.append(str(part.get("text", "")))
        elif kind == "image_url":
            decoded = _data_url_bytes((part.get("image_url") or {}).get("url", ""))
            if decoded is None:
                parts.append("[image unavailable]")
            else:
                images.append(decoded)
                parts.append(f"[image #{len(images)}]")
        else:
            parts.append(json.dumps(part, ensure_ascii=False))
    return "\n".join(p for p in parts if p)


def render_prompt(
    messages: list[dict[str, Any]], tool_schemas: list[dict[str, Any]]
) -> tuple[str, list[tuple[bytes, str]]]:
    """Render a Chat Completions request as one Codex prompt plus its images (in order)."""
    images: list[tuple[bytes, str]] = []
    tools = [
        {k: fn.get(k) for k in ("name", "description", "parameters") if fn.get(k) is not None}
        for fn in (schema.get("function", schema) for schema in tool_schemas)
    ]
    sections = ["## Tools", json.dumps(tools, ensure_ascii=False), "## Conversation"]
    for msg in messages:
        role = msg.get("role", "user")
        text = _render_content(msg.get("content"), images)
        if role == "assistant":
            calls = [
                f'{c["function"]["name"]}({c["function"].get("arguments") or "{}"}) [id {c.get("id", "?")}]'
                for c in msg.get("tool_calls") or []
                if c.get("function", {}).get("name")
            ]
            if calls:
                text = (text + "\n" if text else "") + "tool calls: " + "; ".join(calls)
            label = "assistant (you)"
        elif role == "tool":
            label = f"tool result [id {msg.get('tool_call_id', '?')}]"
        else:
            label = role
        sections.append(f"### {label}\n{text}")
    sections.append(_REPLY_RULES)
    return "\n\n".join(sections), images


def codex_command(
    binary: str,
    model: str,
    schema_path: Path,
    last_message_path: Path,
    image_paths: list[Path],
    workdir: Path,
    *,
    disable: list[str],
    reasoning: str | None,
) -> list[str]:
    cmd = [binary, "exec"]
    for path in image_paths:
        cmd += ["-i", str(path)]
    cmd += [
        "--json", "--ephemeral", "--skip-git-repo-check", "--ignore-user-config", "--ignore-rules",
        "--sandbox", "read-only", "-c", 'approval_policy="never"',
        "--output-schema", str(schema_path), "-o", str(last_message_path), "-C", str(workdir),
    ]
    if model:
        cmd += ["-m", model]
    if reasoning:
        cmd += ["-c", f'model_reasoning_effort="{reasoning}"']
    for feature in disable:
        cmd += ["--disable", feature]
    return cmd + ["-"]  # prompt on stdin


def to_chat_response(events_jsonl: str, last_message: str) -> dict[str, Any]:
    """Convert `codex exec --json` events + the final message into a Chat Completions dict."""
    usage: dict[str, Any] | None = None
    errors: list[str] = []
    for line in events_jsonl.splitlines():
        try:
            event = json.loads(line)
        except ValueError:
            continue
        kind = event.get("type")
        if kind == "turn.completed":
            usage = event.get("usage") or {}
        elif kind in ("turn.failed", "error"):
            detail = event.get("error") or event.get("message") or event
            errors.append(json.dumps(detail, ensure_ascii=False)[:300])
    if errors:
        raise RuntimeError(f"chat failed (status codex_error): {errors[-1]}")
    try:
        reply = json.loads(last_message)
    except ValueError as exc:
        raise RuntimeError(f"chat failed (status codex_bad_reply): {last_message[:300]!r}") from exc

    tool_calls = []
    for call in reply.get("tool_calls") or []:
        name = str(call.get("name") or "")
        if not name:
            continue
        args = call.get("arguments")
        if not isinstance(args, str):
            args = json.dumps(args if args is not None else {})
        tool_calls.append({
            "id": f"call_{uuid.uuid4().hex[:12]}",
            "type": "function",
            "function": {"name": name, "arguments": args},
        })
    message: dict[str, Any] = {"role": "assistant", "content": reply.get("content")}
    if tool_calls:
        message["tool_calls"] = tool_calls

    usage = usage or {}
    prompt = int(usage.get("input_tokens") or 0)
    completion = int(usage.get("output_tokens") or 0)
    return {
        "choices": [{"message": message, "finish_reason": "tool_calls" if tool_calls else "stop"}],
        "usage": {
            "prompt_tokens": prompt,
            "completion_tokens": completion,
            "total_tokens": prompt + completion,
            "prompt_tokens_details": {"cached_tokens": int(usage.get("cached_input_tokens") or 0)},
        },
    }


async def codex_chat(
    client: Any,
    base_url: str,
    model: str,
    api_key: str,
    messages: list[dict[str, Any]],
    tool_schemas: list[dict[str, Any]],
    max_tokens: int | None = None,
) -> dict[str, Any]:
    """Same signature as `llm_agent._chat`; `client`, `base_url`, `api_key`, `max_tokens` are unused."""
    del client, base_url, api_key, max_tokens
    binary = codex_bin()
    known = _known_features(binary)
    disable = [f for f in _DISABLE_FEATURES if f in known]
    reasoning = os.environ.get("PAI_CODEX_REASONING", "low") or None
    prompt, images = render_prompt(messages, tool_schemas)

    with tempfile.TemporaryDirectory(prefix="pai_codex_") as tmp:
        work = Path(tmp)
        schema_path = work / "reply_schema.json"
        schema_path.write_text(json.dumps(REPLY_SCHEMA), encoding="utf-8")
        last_path = work / "last_message.json"
        image_paths = []
        for i, (data, ext) in enumerate(images, start=1):
            path = work / f"image_{i:02d}.{ext}"
            path.write_bytes(data)
            image_paths.append(path)
        cmd = codex_command(
            binary, model, schema_path, last_path, image_paths, work, disable=disable, reasoning=reasoning
        )
        try:
            proc = await asyncio.create_subprocess_exec(
                *cmd,
                stdin=asyncio.subprocess.PIPE,
                stdout=asyncio.subprocess.PIPE,
                stderr=asyncio.subprocess.PIPE,
            )
        except OSError as exc:
            raise RuntimeError(f"chat failed (status codex_not_found): {exc}") from exc
        try:
            out, err = await proc.communicate(prompt.encode("utf-8"))
        except asyncio.CancelledError:  # driver wall-clock deadline
            proc.kill()
            await proc.wait()
            raise
        if proc.returncode != 0:
            tail = err.decode("utf-8", "replace").strip().splitlines()[-3:]
            raise RuntimeError(f"chat failed (status codex_exit_{proc.returncode}): {' | '.join(tail)}")
        last = last_path.read_text(encoding="utf-8") if last_path.exists() else ""
        return to_chat_response(out.decode("utf-8", "replace"), last)
