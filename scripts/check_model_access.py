"""Preflight for `pai drive` model access: validates .env + endpoint capabilities.

Checks (cheap, a few tokens each):
  1. config present in .env / environment
  2. plain chat completion works
  3. tool calling works (function schema accepted and used)
  4. image input works (tiny red PNG accepted and read)

Never prints the API key. Exit 0 only when all needed capabilities pass.
"""

from __future__ import annotations

import base64
import io
import os
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "src"))

from cli.envfile import load_env_file  # noqa: E402


def mask(value: str | None) -> str:
    if not value:
        return "(missing)"
    tail = value[-4:] if len(value) >= 8 else "****"
    return f"len={len(value)} ends ...{tail}"


def red_png_data_url() -> str:
    from PIL import Image

    img = Image.new("RGB", (8, 8), (220, 30, 30))
    buf = io.BytesIO()
    img.save(buf, format="PNG")
    return "data:image/png;base64," + base64.b64encode(buf.getvalue()).decode("ascii")


def post(client, base_url: str, api_key: str, payload: dict, model: str, session_id: str):
    url = base_url.rstrip("/")
    if not url.endswith("/chat/completions"):
        url += "/chat/completions"
    headers = {"Authorization": f"Bearer {api_key}"}
    if model.startswith("opencode-go/"):
        headers["x-opencode-session"] = session_id
    wire_model = model if "/" in model else model  # prefix already applied above
    resp = client.post(url, headers=headers, json={**payload, "model": wire_model}, timeout=180.0)
    return resp


def main() -> int:
    load_env_file()
    base_url = os.environ.get("PAI_LLM_BASE_URL", "")
    model = os.environ.get("PAI_LLM_MODEL", "")
    prefix = os.environ.get("PAI_LLM_PROVIDER_PREFIX", "")
    if model and "/" not in model and prefix:
        model = f"{prefix}/{model}"
    api_key = os.environ.get("PAI_LLM_API_KEY") or os.environ.get("OPENAI_API_KEY") or ""

    print("== model access preflight ==")
    print(f"base_url: {base_url or '(missing)'}")
    print(f"model:    {model or '(missing)'}")
    print(f"api_key:  {mask(api_key)}")
    if not (base_url and model and api_key):
        print("FAIL: incomplete configuration (.env or environment)")
        return 1

    import httpx

    session_id = str(__import__("uuid").uuid4())
    results: list[tuple[str, bool, str]] = []
    MAXTOK = 2048

    with httpx.Client() as client:
        # 1. plain chat
        try:
            resp = post(
                client,
                base_url,
                api_key,
                {
                    "model": model,
                    "messages": [{"role": "user", "content": "Reply with exactly: OK"}],
                    "max_tokens": MAXTOK,
                },
                model,
                session_id,
            )
            if resp.status_code == 200:
                content = (resp.json()["choices"][0]["message"].get("content") or "").strip()
                results.append(("plain chat", True, f"status 200, reply={content[:40]!r}"))
            elif resp.status_code == 400 and "max_tokens" in resp.text:
                resp2 = post(
                    client,
                    base_url,
                    api_key,
                    {
                        "model": model,
                        "messages": [{"role": "user", "content": "Reply with exactly: OK"}],
                        "max_completion_tokens": MAXTOK,
                    },
                    model,
                    session_id,
                )
                if resp2.status_code == 200:
                    content = (resp2.json()["choices"][0]["message"].get("content") or "").strip()
                    results.append(
                        ("plain chat", True, f"status 200 (max_completion_tokens), reply={content[:40]!r}")
                    )
                else:
                    results.append(("plain chat", False, f"status {resp2.status_code}: {resp2.text[:200]}"))
            else:
                results.append(("plain chat", False, f"status {resp.status_code}: {resp.text[:200]}"))
        except Exception as exc:  # noqa: BLE001
            results.append(("plain chat", False, f"error: {exc}"))

        # 2. tool calling
        try:
            resp = post(
                client,
                base_url,
                api_key,
                {
                    "model": model,
                    "messages": [
                        {"role": "user", "content": "Call the ping tool now with pong=true."}
                    ],
                    "tools": [
                        {
                            "type": "function",
                            "function": {
                                "name": "ping",
                                "description": "Reply pong.",
                                "parameters": {
                                    "type": "object",
                                    "properties": {"pong": {"type": "boolean"}},
                                    "required": ["pong"],
                                    "additionalProperties": False,
                                },
                            },
                        }
                    ],
                    "tool_choice": "auto",
                    "max_tokens": MAXTOK,
                },
                model,
                session_id,
            )
            if resp.status_code == 200:
                msg = resp.json()["choices"][0]["message"]
                calls = msg.get("tool_calls") or []
                if calls:
                    fn = calls[0]["function"]
                    results.append(
                        ("tool calling", True, f"called {fn['name']} args={fn.get('arguments')!r}")
                    )
                else:
                    results.append(("tool calling", False, "no tool_calls in response"))
            else:
                results.append(("tool calling", False, f"status {resp.status_code}: {resp.text[:200]}"))
        except Exception as exc:  # noqa: BLE001
            results.append(("tool calling", False, f"error: {exc}"))

        # 3. image input
        try:
            resp = post(
                client,
                base_url,
                api_key,
                {
                    "model": model,
                    "messages": [
                        {
                            "role": "user",
                            "content": [
                                {"type": "text", "text": "What color is this square? One word."},
                                {"type": "image_url", "image_url": {"url": red_png_data_url()}},
                            ],
                        }
                    ],
                    "max_tokens": MAXTOK,
                },
                model,
                session_id,
            )
            if resp.status_code == 200:
                content = (resp.json()["choices"][0]["message"].get("content") or "").strip()
                ok = "red" in content.lower()
                results.append(("image input", ok, f"status 200, reply={content[:40]!r}"))
            else:
                results.append(("image input", False, f"status {resp.status_code}: {resp.text[:200]}"))
        except Exception as exc:  # noqa: BLE001
            results.append(("image input", False, f"error: {exc}"))

    print()
    all_ok = True
    for name, ok, detail in results:
        print(f"[{'PASS' if ok else 'FAIL'}] {name}: {detail}")
        all_ok = all_ok and ok
    print()
    print("READY FOR MILESTONE RUN" if all_ok else "NOT READY — fix the failing checks above")
    return 0 if all_ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
