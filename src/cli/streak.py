"""A paid gate can pause only at the end of a successful, recorded Luna episode."""

from __future__ import annotations

import hashlib
import json
import os
import sys
from importlib import metadata
from pathlib import Path


def verified_luna(leg):
    usage = leg.get("total_tokens")
    reason = leg.get("stop_reason") or ""
    return (
        leg.get("identity_ok") is True and leg.get("model_used") == "gpt-6-luna"
        and type(usage) is int and 0 < usage <= 75000
        and not reason.startswith(("chat_http_", "episode_failed", "token_usage_unavailable"))
    )


def gate_signature(args):
    """Bind a checkpoint to the code, protocol and public runtime settings."""
    root = Path(__file__).resolve().parents[2]
    settings = {
        k: v for k, v in vars(args).items()
        if k not in {"func", "max_episodes", "resume_capped", "out_root"}
    }
    settings.update(
        python=sys.version,
        packages={k: metadata.version(k) for k in ("mcp", "numpy", "pillow", "httpx")},
        environment={k: os.environ.get(k) for k in (
            "PAI_LLM_BASE_URL", "PAI_LLM_IMAGE_WINDOW", "PAI_LLM_MAX_TOKENS",
            "PAI_LLM_EPISODE_TOKENS", "MUJOCO_GL", "GALLIUM_DRIVER",
        )},
    )
    for package in ("mujoco", "robosuite", "libero"):
        try:
            settings["packages"][package] = metadata.version(package)
        except metadata.PackageNotFoundError:
            # The tool-only environment can exercise checkpoint logic using mocks.
            settings["packages"][package] = None
    digest = hashlib.sha256(json.dumps(settings, sort_keys=True).encode())
    for folder, pattern in (("src", "*.py"), ("configs", "*.yaml")):
        for path in sorted((root / folder).rglob(pattern)):
            digest.update(path.relative_to(root).as_posix().encode())
            digest.update(hashlib.sha256(path.read_bytes()).digest())
    return digest.hexdigest()


def checkpoint(root, signature, legs, limit):
    """Cover the ordered decisions and underlying result receipts, including model usage."""
    digest = hashlib.sha256(json.dumps(legs, sort_keys=True).encode())
    folders = {p for p in root.iterdir() if p.is_dir()}
    for leg in legs:
        path = Path(leg["dir"])
        if path not in folders or path.is_symlink():
            raise ValueError("Unexpected episode folder")
        folders.remove(path)
        for filename in ("result.json", "driver_metrics.json"):
            digest.update(hashlib.sha256((path / filename).read_bytes()).digest())
    if folders:
        raise ValueError("Unaccounted episode folders")
    return {"max_episodes": limit, "signature": signature, "receipts_sha256": digest.hexdigest()}


def resume_capped(root, args, tasks, signature):
    """Refuse changed or incomplete histories before another model request."""
    try:
        report = json.loads((root / "bench_summary.json").read_text(encoding="utf-8"))
        pause, legs = report["budget_pause"], report["legs_detail"]
        previous = pause["max_episodes"]
        if (not 2 <= previous < args.max_episodes or len(legs) != previous - 1
                or report.get("streak_passed") is not False or report.get("sol_check", {}).get("leg")
                or report["task"] != tasks or checkpoint(root, signature, legs, previous) != pause):
            raise ValueError("Settings, allowance or recorded evidence changed")
        for i, leg in enumerate(legs):
            task, state = tasks[i // args.legs], i % args.legs
            directory = root / f"{task.replace('/', '_')}_leg_{state+1:02d}"
            if (leg["leg"] != i+1 or leg["task"] != task or leg["init_state_index"] != state
                    or Path(leg["dir"]) != directory or leg["success"] is not True
                    or not verified_luna(leg)):
                raise ValueError("Unverified prior result")
        return legs
    except (OSError, KeyError, IndexError, TypeError, ValueError, AttributeError) as exc:
        raise SystemExit(f"Cannot resume capped streak: {exc}") from exc
