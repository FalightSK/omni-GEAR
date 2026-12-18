"""Minimal .env loader for the `pai` CLI.

Loads `<repo root>/.env` (gitignored) at CLI startup. Values never override
variables already present in the environment. Supported syntax: KEY=VALUE,
`#` comments, surrounding quotes trimmed, blank lines ignored. No expansion.
"""

from __future__ import annotations

import os
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
ENV_FILE = REPO_ROOT / ".env"


def load_env_file(path: Path | None = None) -> dict[str, str]:
    target = Path(path) if path is not None else ENV_FILE
    loaded: dict[str, str] = {}
    if not target.exists():
        return loaded
    for raw in target.read_text(encoding="utf-8").splitlines():
        line = raw.strip()
        if not line or line.startswith("#") or "=" not in line:
            continue
        key, _, value = line.partition("=")
        key = key.strip()
        value = value.strip()
        if len(value) >= 2 and value[0] == value[-1] and value[0] in ("'", '"'):
            value = value[1:-1]
        if key and key not in os.environ:
            os.environ[key] = value
            loaded[key] = value
    return loaded
