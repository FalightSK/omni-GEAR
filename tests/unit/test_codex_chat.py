"""Codex CLI chat backend: prompt rendering, reply conversion, and the subprocess path (fake codex)."""

from __future__ import annotations

import base64
import json
import stat
import sys
from pathlib import Path

import pytest

from cli.codex_drive import codex_config_model, resolve_model
from driver import codex_chat
from driver.codex_chat import codex_command, render_prompt, to_chat_response

pytestmark = pytest.mark.unit

PNG = b"\x89PNG\r\n\x1a\nfake"
PNG_URL = "data:image/png;base64," + base64.b64encode(PNG).decode()
TOOLS = [{"type": "function",
          "function": {"name": "act", "description": "move", "parameters": {"type": "object"}}}]
MESSAGES = [
    {"role": "system", "content": "You control a robot."},
    {"role": "user", "content": [{"type": "text", "text": "Task: pick the bowl"},
                                 {"type": "image_url", "image_url": {"url": PNG_URL}}]},
    {"role": "assistant", "content": None,
     "tool_calls": [{"id": "c1", "type": "function",
                     "function": {"name": "act", "arguments": "{\"x\": 1}"}}]},
    {"role": "tool", "tool_call_id": "c1", "content": "{\"outcome\": \"accepted\"}"},
]
EVENTS = "\n".join([
    json.dumps({"type": "thread.started", "thread_id": "t"}),
    json.dumps({"type": "turn.completed", "usage": {"input_tokens": 900, "cached_input_tokens": 100,
                                                    "output_tokens": 40}}),
])


def test_render_prompt_keeps_roles_tools_calls_and_orders_images():
    prompt, images = render_prompt(MESSAGES, TOOLS)
    assert images == [(PNG, "png")]
    assert "[image #1]" in prompt and "Task: pick the bowl" in prompt
    assert '"name": "act"' in prompt  # tool schema
    assert 'act({"x": 1}) [id c1]' in prompt  # earlier tool call
    assert "tool result [id c1]" in prompt and '"accepted"' in prompt
    assert prompt.index("### system") < prompt.index("### user") < prompt.index("### tool result")


def test_reply_becomes_chat_completion_with_usage():
    reply = json.dumps({"content": "lift", "tool_calls": [{"name": "act", "arguments": "{\"z\": 0.02}"}]})
    resp = to_chat_response(EVENTS, reply)
    msg = resp["choices"][0]["message"]
    assert msg["content"] == "lift"
    assert msg["tool_calls"][0]["function"] == {"name": "act", "arguments": "{\"z\": 0.02}"}
    assert msg["tool_calls"][0]["id"].startswith("call_")
    assert resp["usage"]["prompt_tokens"] == 900 and resp["usage"]["total_tokens"] == 940


def test_empty_tool_calls_and_errors():
    resp = to_chat_response(EVENTS, json.dumps({"content": "done", "tool_calls": []}))
    assert "tool_calls" not in resp["choices"][0]["message"]
    with pytest.raises(RuntimeError, match=r"^chat failed \(status codex_bad_reply\)"):
        to_chat_response(EVENTS, "not json")
    failed = json.dumps({"type": "turn.failed", "error": {"message": "usage limit"}})
    with pytest.raises(RuntimeError, match=r"^chat failed \(status codex_error\).*usage limit"):
        to_chat_response(failed, "")


def test_command_attaches_images_before_flags_and_reads_prompt_from_stdin(tmp_path):
    cmd = codex_command("codex", "gpt-6-luna", tmp_path / "s.json", tmp_path / "o.json",
                        [tmp_path / "a.png", tmp_path / "b.png"], tmp_path,
                        disable=["shell_tool"], reasoning="low")
    assert cmd[:6] == ["codex", "exec", "-i", str(tmp_path / "a.png"), "-i", str(tmp_path / "b.png")]
    assert cmd[-1] == "-"
    for flag in ("--json", "--ephemeral", "--ignore-user-config", "--output-schema"):
        assert flag in cmd
    assert cmd[cmd.index("--sandbox") + 1] == "read-only"
    assert cmd[cmd.index("-m") + 1] == "gpt-6-luna"
    assert cmd[cmd.index("--disable") + 1] == "shell_tool"


FAKE_CODEX = """\
import json, sys
args = sys.argv[1:]
if args[:2] == ["features", "list"]:
    print("shell_tool  stable  true")
    sys.exit(0)
prompt = sys.stdin.read()
images = [args[i + 1] for i, a in enumerate(args) if a == "-i"]
with open(args[args.index("-o") + 1], "w") as f:
    f.write(json.dumps({"content": "saw %d image(s)" % len(images),
                        "tool_calls": [{"name": "act",
                                        "arguments": json.dumps({"prompt_len": len(prompt)})}]}))
print(json.dumps({"type": "turn.completed", "usage": {"input_tokens": 10, "output_tokens": 2}}))
"""


async def test_codex_chat_runs_the_cli_and_returns_a_completion(tmp_path, monkeypatch):
    fake = tmp_path / "codex"
    fake.write_text(f"#!{sys.executable}\n{FAKE_CODEX}", encoding="utf-8")
    fake.chmod(fake.stat().st_mode | stat.S_IEXEC)
    monkeypatch.setenv("PAI_CODEX_BIN", str(fake))
    codex_chat._known_features.cache_clear()

    resp = await codex_chat.codex_chat(None, "", "gpt-6-luna", "", MESSAGES, TOOLS)
    msg = resp["choices"][0]["message"]
    assert msg["content"] == "saw 1 image(s)"
    assert json.loads(msg["tool_calls"][0]["function"]["arguments"])["prompt_len"] > 100
    assert resp["usage"]["total_tokens"] == 12


async def test_codex_chat_failure_maps_to_driver_stop_reason(tmp_path, monkeypatch):
    fake = tmp_path / "codex"
    fake.write_text(f"#!{sys.executable}\nimport sys\nprint('not logged in', file=sys.stderr)\nsys.exit(3)\n")
    fake.chmod(fake.stat().st_mode | stat.S_IEXEC)
    monkeypatch.setenv("PAI_CODEX_BIN", str(fake))
    codex_chat._known_features.cache_clear()
    with pytest.raises(RuntimeError, match=r"^chat failed \(status codex_exit_3\): not logged in"):
        await codex_chat.codex_chat(None, "", "m", "", MESSAGES, TOOLS)


def test_model_resolution_prefers_cli_then_env_then_codex_config(tmp_path, monkeypatch):
    cfg = tmp_path / "config.toml"
    cfg.write_text('model = "gpt-6-luna"\n[profiles.x]\nmodel = "other"\n', encoding="utf-8")
    monkeypatch.delenv("PAI_CODEX_MODEL", raising=False)
    monkeypatch.setenv("PAI_LLM_MODEL", "api-model")
    assert codex_config_model(cfg) == "gpt-6-luna"
    assert resolve_model("cli-model", cfg) == "cli-model"
    assert resolve_model(None, cfg) == "gpt-6-luna"
    monkeypatch.setenv("PAI_CODEX_MODEL", "env-model")
    assert resolve_model(None, cfg) == "env-model"
    monkeypatch.delenv("PAI_CODEX_MODEL")
    assert resolve_model(None, Path(tmp_path / "missing.toml")) == "api-model"


def test_codex_flags_are_split_from_drive_flags_and_model_is_rejected():
    from cli.codex_drive import split_codex_args

    codex_args, rest = split_codex_args(
        ["--env", "libero", "--codex-model", "gpt-6-luna", "--codex-effort", "high", "--out-dir", "o"]
    )
    assert codex_args.codex_model == "gpt-6-luna" and codex_args.codex_effort == "high"
    assert rest == ["--env", "libero", "--out-dir", "o"]
    assert split_codex_args(["--codex-effort="])[0].codex_effort == ""
    for bad in (["--model", "x"], ["--model=x"]):
        with pytest.raises(SystemExit, match="--codex-model"):
            split_codex_args(bad)


async def test_codex_effort_reaches_the_codex_command(tmp_path, monkeypatch):
    fake = tmp_path / "codex"
    fake.write_text(
        f"#!{sys.executable}\n"
        "import json, sys\n"
        "args = sys.argv[1:]\n"
        "if args[:2] == ['features', 'list']: sys.exit(0)\n"
        "sys.stdin.read()\n"
        "effort = [a for a in args if a.startswith('model_reasoning_effort=')]\n"
        "reply = {'content': '|'.join(effort), 'tool_calls': []}\n"
        "open(args[args.index('-o') + 1], 'w').write(json.dumps(reply))\n"
        "print(json.dumps({'type': 'turn.completed', 'usage': {'input_tokens': 1, 'output_tokens': 1}}))\n",
        encoding="utf-8",
    )
    fake.chmod(fake.stat().st_mode | stat.S_IEXEC)
    monkeypatch.setenv("PAI_CODEX_BIN", str(fake))
    codex_chat._known_features.cache_clear()
    monkeypatch.setenv("PAI_CODEX_REASONING", "high")
    resp = await codex_chat.codex_chat(None, "", "m", "", MESSAGES, TOOLS)
    assert resp["choices"][0]["message"]["content"] == 'model_reasoning_effort="high"'
    monkeypatch.setenv("PAI_CODEX_REASONING", "")
    resp = await codex_chat.codex_chat(None, "", "m", "", MESSAGES, TOOLS)
    assert resp["choices"][0]["message"]["content"] == ""
