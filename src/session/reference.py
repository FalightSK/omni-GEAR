"""Reference packages (Phase 2 ICL, D-025): per-task demonstration context.

A reference is per-task CONFIG, not code: a JSON file under configs/references/
with ordered text steps (v0 modality; trajectories/video deferred until demo
infrastructure exists). Loading validates shape and task match — a mismatch is
a config error, never a silent pass-through.
"""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any

from environments.backend import ConfigError

REFERENCE_SCHEMA_VERSION = "pai-reference-v1"
REFERENCE_KINDS = ("text_steps", "text_steps+trajectory")
DEFAULT_REFERENCE_ROOT = Path(__file__).resolve().parents[2] / "configs" / "references"


def load_reference(spec: str, task: str, reference_root: Path | None = None) -> dict[str, Any]:
    """Load and validate a reference package for `task`.

    `spec` is a name (resolved against configs/references/) or a direct path
    to a JSON file.
    """
    path = Path(spec)
    if not path.suffix:  # bare name → configs/references/<name>.json
        path = (reference_root or DEFAULT_REFERENCE_ROOT) / f"{path.name}.json"
    if not path.exists():
        raise ConfigError(f"reference not found: {path}")
    try:
        package = json.loads(path.read_text(encoding="utf-8"))
    except ValueError as exc:
        raise ConfigError(f"reference {path} is not valid JSON: {exc}") from exc
    validate_reference(package, task, source=str(path))
    return package


def validate_reference(package: Any, task: str, source: str = "reference") -> None:
    """Validate the package shape; raises ConfigError on any mismatch."""
    if not isinstance(package, dict):
        raise ConfigError(f"{source}: reference must be a JSON object")
    if package.get("schema_version") != REFERENCE_SCHEMA_VERSION:
        raise ConfigError(
            f"{source}: schema_version must be {REFERENCE_SCHEMA_VERSION!r}, "
            f"got {package.get('schema_version')!r}"
        )
    if package.get("task") != task:
        raise ConfigError(
            f"{source}: reference is for task {package.get('task')!r}, but the episode "
            f"task is {task!r} — refusing to deliver a mismatched reference"
        )
    if package.get("kind") not in REFERENCE_KINDS:
        raise ConfigError(
            f"{source}: kind must be one of {REFERENCE_KINDS}, got {package.get('kind')!r}"
        )
    steps = package.get("steps")
    if not isinstance(steps, list) or not steps:
        raise ConfigError(f"{source}: steps must be a non-empty list")
    for i, step in enumerate(steps):
        if not isinstance(step, dict) or not step.get("title") or not step.get("detail"):
            raise ConfigError(
                f"{source}: steps[{i}] must be an object with non-empty 'title' and 'detail'"
            )
    notes = package.get("notes", [])
    if not isinstance(notes, list) or not all(isinstance(n, str) for n in notes):
        raise ConfigError(f"{source}: notes must be a list of strings")
    trajectory = package.get("trajectory")
    if package.get("kind") == "text_steps+trajectory":
        if not isinstance(trajectory, list) or not trajectory:
            raise ConfigError(f"{source}: kind text_steps+trajectory requires a non-empty trajectory list")
        for i, wp in enumerate(trajectory):
            if not isinstance(wp, dict):
                raise ConfigError(f"{source}: trajectory[{i}] must be an object")
            target = wp.get("target")
            if (
                not isinstance(target, (list, tuple))
                or len(target) != 3
                or not all(isinstance(v, (int, float)) for v in target)
            ):
                raise ConfigError(
                    f"{source}: trajectory[{i}].target must be a 3-number world-frame list"
                )
            gripper = wp.get("gripper")
            if gripper is not None and gripper not in (0.0, 1.0):
                raise ConfigError(
                    f"{source}: trajectory[{i}].gripper must be 0.0, 1.0, or null (hold)"
                )


def format_reference_text(package: dict[str, Any]) -> str:
    """Render the package as compact numbered text for prompt injection."""
    lines = [f"{i}. {s['title']} — {s['detail']}" for i, s in enumerate(package["steps"], 1)]
    for note in package.get("notes", []):
        lines.append(f"Note: {note}")
    trajectory = package.get("trajectory")
    if trajectory:
        lines.append("")
        lines.append(
            "Demonstrated waypoints (world-frame end-effector targets, in order — "
            "for each, command delta_pos = target − your current ee_pos, split "
            "into ≤0.05 m acts; gripper column: 0.0 open / 1.0 closed / hold = "
            "keep the current command):"
        )
        for i, wp in enumerate(trajectory, 1):
            g = wp.get("gripper")
            g_txt = "hold" if g is None else f"{g:.1f}"
            note = f" — {wp['note']}" if wp.get("note") else ""
            lines.append(
                f"  W{i}: target={wp['target']} gripper={g_txt}{note}"
            )
    return "\n".join(lines)
