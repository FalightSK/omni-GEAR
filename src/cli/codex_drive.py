"""`pai drive` through the Codex CLI login instead of an API key.

Usage (`pai drive` options, with --codex-model instead of --model;
--base-url and --api-key-env are ignored):

    python -m cli.codex_drive --env libero --task libero_spatial/0 --out-dir outputs/codex1 \
        --codex-model gpt-6-luna --codex-effort low --max-model-actions 40 --max-wall-seconds 900

Model: --codex-model, else PAI_CODEX_MODEL, else `model` in ~/.codex/config.toml,
else PAI_LLM_MODEL. Effort: --codex-effort, else PAI_CODEX_REASONING, else low.
Requires `codex login` (ChatGPT or API key) beforehand.
The original `pai drive` is unchanged; this module only swaps the driver's chat call.
"""

from __future__ import annotations

import argparse
import os
import re
import subprocess
import sys
from pathlib import Path

_PLACEHOLDER_KEY_ENV = "PAI_CODEX_LOGIN"


def codex_config_model(config_path: Path | None = None) -> str:
    """Top-level `model = "..."` from the Codex config (before any [section])."""
    home = Path(os.environ.get("CODEX_HOME") or Path.home() / ".codex")
    path = config_path or home / "config.toml"
    try:
        text = path.read_text(encoding="utf-8")
    except OSError:
        return ""
    for line in text.splitlines():
        stripped = line.strip()
        if stripped.startswith("["):
            break
        match = re.match(r'model\s*=\s*"([^"]+)"', stripped)
        if match:
            return match.group(1)
    return ""


def resolve_model(cli_model: str | None, config_path: Path | None = None) -> str:
    return (
        cli_model
        or os.environ.get("PAI_CODEX_MODEL")
        or codex_config_model(config_path)
        or os.environ.get("PAI_LLM_MODEL", "")
    )


def codex_options_parser(add_help: bool = False) -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="python -m cli.codex_drive", add_help=add_help,
        description="pai drive through the Codex CLI login. Other options are those of `pai drive`.",
    )
    parser.add_argument(
        "--codex-model", default=None,
        help="model for `codex exec -m` (default: PAI_CODEX_MODEL, ~/.codex/config.toml, PAI_LLM_MODEL)",
    )
    parser.add_argument(
        "--codex-effort", default=None,
        help="reasoning effort, e.g. low, medium, high; '' = codex default "
        "(default: PAI_CODEX_REASONING or low)",
    )
    return parser


def split_codex_args(argv: list[str]) -> tuple[argparse.Namespace, list[str]]:
    """Separate the Codex options from the `pai drive` options."""
    if "--model" in argv or any(a.startswith("--model=") for a in argv):
        raise SystemExit("error: use --codex-model instead of --model with cli.codex_drive")
    return codex_options_parser().parse_known_args(argv)


def _codex_logged_in(binary: str) -> bool:
    try:
        return subprocess.run(
            [binary, "login", "status"], capture_output=True, timeout=30, check=False
        ).returncode == 0
    except (OSError, subprocess.SubprocessError):
        return False


def main(argv: list[str] | None = None) -> int:
    from cli.envfile import load_env_file
    from cli.main import build_parser, cmd_drive
    from driver import codex_chat, llm_agent

    argv = sys.argv[1:] if argv is None else argv
    if "-h" in argv or "--help" in argv:
        codex_options_parser(add_help=True).print_help()
        print("\nOptions of `pai drive` (except --model):\n")
    codex_args, drive_argv = split_codex_args(argv)
    load_env_file()
    args = build_parser().parse_args(["drive", *drive_argv])
    if codex_args.codex_effort is not None:
        os.environ["PAI_CODEX_REASONING"] = codex_args.codex_effort

    binary = codex_chat.codex_bin()
    if not _codex_logged_in(binary):
        print(f"error: `{binary} login status` failed; run `codex login` first", file=sys.stderr)
        return 2
    args.model = resolve_model(codex_args.codex_model)
    if not args.model:
        print("error: no model; pass --codex-model or set `model` in ~/.codex/config.toml", file=sys.stderr)
        return 2

    # The driver requires a key before it starts; Codex authenticates itself.
    os.environ.setdefault(_PLACEHOLDER_KEY_ENV, "codex-cli-login")
    args.api_key_env = _PLACEHOLDER_KEY_ENV
    llm_agent._chat = codex_chat.codex_chat
    effort = os.environ.get("PAI_CODEX_REASONING", "low") or "codex default"
    print(f"pai codex-drive: model={args.model} effort={effort} via {binary} exec (no API key)",
          file=sys.stderr)
    return cmd_drive(args)


if __name__ == "__main__":
    raise SystemExit(main())
