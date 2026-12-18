"""Offline regression checks for recorded simulator actions. No model or reference access."""

from __future__ import annotations

import hashlib
import json
import math
from pathlib import Path

import numpy as np
from PIL import Image

from environments.registry import load_episode
from recording.events import EventEmitter
from recording.frames import frames_to_png
from session.session import Budgets, Session


def _rotation_deg(a, b):
    # Quaternions q and -q represent the same wrist orientation.
    cosine = abs(np.dot(a, b)) / (np.linalg.norm(a) * np.linalg.norm(b))
    if not np.isfinite(cosine):
        raise ValueError("invalid orientation")
    return math.degrees(2 * math.acos(min(1, cosine)))


def _initial_recaptures(events, first):
    """Find the last writer of each legacy step-zero path before any arm motion."""
    step = first["step"]
    recaptured = {}
    for event in events:
        if event["type"] == "act_accepted":
            break
        if event["type"] != "observation":
            continue
        payload = event["payload"]
        if payload["step"] != step:
            break
        if payload is first:
            continue
        for name, meta in payload["cameras"].items():
            canonical = f"observations/step_{step:06d}_{name}.png"
            if meta["file"] == canonical and first["cameras"].get(name, {}).get("file") == canonical:
                recaptured[name] = meta
    return recaptured


def _camera_report(root, cameras, frames, recaptured):
    report = {}
    encoded = frames_to_png(frames)
    for name, meta in cameras.items():
        path = (root / meta["file"]).resolve()
        if not path.is_relative_to((root / "observations").resolve()):
            raise ValueError("camera path outside observations")
        row = report[name] = {"saved": path.is_file(), "available": name in frames}
        if name not in frames:
            continue
        row["encoded_match"] = hashlib.sha256(encoded[name]).hexdigest() == meta["sha256"]
        if path.is_file():
            data = path.read_bytes()
            digest = hashlib.sha256(data).hexdigest()
            if digest != meta["sha256"]:
                # Legacy recorders reused a filename on observe() without motion.
                # Require an exact, independently logged later write. Never use
                # the replacement pixels to claim a match for the lost capture.
                later = recaptured.get(name)
                if not later or later["sha256"] != digest or later["size"] != len(data):
                    raise ValueError(f"corrupt recorded image: {path}")
                row.update(saved=False, superseded=True, initial_sha256=meta["sha256"],
                           same_step_sha256=digest)
                continue
            with Image.open(path) as image:
                previous = np.asarray(image.convert("RGB"), dtype=float)
            current = frames[name]
            row["pixel_mae"] = (
                float(np.abs(previous - current).mean()) if previous.shape == current.shape else None
            )
    return report


def _stationary_probes(root, events, original):
    """A no-motion recording must still contain a complete, measurable sensor trace."""
    queries = [e["payload"] for e in events if e["type"] == "depth_query"
               and e["payload"].get("outcome") == "completed"]
    if (not queries or len(queries) != original["budgets"]["depth_queries"]["used"]
            or original["budgets"]["native_steps"]["used"] or not any(e["type"] == "result" for e in events)):
        raise ValueError("empty or incomplete sensor recording")
    transcript = json.loads((root / "transcript.json").read_text(encoding="utf-8"))
    readings = [e for e in transcript if e.get("type") == "depth_result" and not e.get("cached")
                and e.get("outcome") == "completed"]
    if len(readings) != len(queries):
        raise ValueError("missing recorded depth measurements")
    for query, reading in zip(queries, readings, strict=True):
        if any(query[k] != reading.get(k) for k in ("camera", "region")):
            raise ValueError("depth query and measurement disagree")
        for name in ("center_3d", "closest_3d"):
            p = reading.get(name)
            if (not isinstance(p, list) or len(p) != 3
                    or not all(isinstance(v, (float, int)) and math.isfinite(v) for v in p)):
                raise ValueError("missing or invalid recorded depth point")
    return iter(readings)


def replay_recording(root: Path, *, legacy_measured_gripper: bool = False) -> dict:
    """Rebuild the recorded simulator and validate every accepted command through Session."""
    handshake = json.loads((root / "handshake.json").read_text(encoding="utf-8"))
    original = json.loads((root / "result.json").read_text(encoding="utf-8"))
    identity = handshake["identity"]
    if original["identity"] != identity:
        raise ValueError("result and handshake identify different episodes")
    env, task = identity["benchmark"], identity["task"]
    if not env.isidentifier() or any(
        not part.isidentifier() and not part.isdigit() for part in task.split("/")
    ):
        raise ValueError("invalid simulator or task identifier")
    with (root / "decisions.jsonl").open(encoding="utf-8") as stream:
        events = [json.loads(line) for line in stream if line.strip()]
    count = sum(event["type"] == "act_accepted" for event in events)
    if count != original["budgets"]["model_actions"]["used"]:
        raise ValueError("incomplete action recording")
    probes = None if count else _stationary_probes(root, events, original)
    bundle = load_episode(
        env,
        task,
        seed=identity["seed"],
        init_state_index=identity.get("init_state_index", 0),
        depth_images=handshake["observation_profile"]["depth_image"],
    )
    try:
        session = Session(bundle.backend, Budgets(**handshake["budgets"]), EventEmitter())
        current = session.handshake_payload()
        for key in ("protocol_version", "control_profile", "observation_profile"):
            if current[key] != handshake[key]:
                raise ValueError(f"incompatible {key}")
        if current["identity"]["task"] != task or current["identity"].get("task_name") != identity.get(
            "task_name"
        ):
            raise ValueError("simulator resolved a different task")
        report = _compare(root, session, events, original, count, legacy_measured_gripper, probes)
        runtime = root / "runtime.json"
        report["config_match"] = None
        if runtime.is_file():
            prior = json.loads(runtime.read_text(encoding="utf-8"))
            report["config_match"] = prior["config_sha256"] == bundle.config_sha256
        return report
    finally:
        bundle.backend.close()


def _compare(root, session, events, original, count, legacy_measured_gripper, probes):
    errors = {"position_m": 0.0, "rotation_deg": 0.0, "gripper_ratio": 0.0}
    report = {
        "scope": "actions" if count else "observation_and_depth",
        "identity": original["identity"],
        "recorded_success": original["success"],
        "legacy_measured_gripper": legacy_measured_gripper,
        "recorded_actions": count,
        "max_error": errors,
        "first_difference": None,
        "contact_checks": 0,
        "contact_differences": 0,
    }

    def difference(reason):
        if report["first_difference"] is None:
            report["first_difference"] = {"after_actions": session.model_actions_used, "reason": reason}

    if probes is not None:
        report.update(depth_checks=0, max_depth_error_m=0.0)
    for event in events:
        kind, payload = event["type"], event["payload"]
        if kind == "observation":
            obs = session.observe()
            if "initial_cameras" not in report:
                report["initial_cameras"] = _camera_report(
                    root, payload["cameras"], session.last_observation.frames,
                    _initial_recaptures(events, payload),
                )
                if probes is not None and (not report["initial_cameras"] or any(
                    not row.get("encoded_match") and row.get("pixel_mae") != 0
                    for row in report["initial_cameras"].values()
                )):
                    difference("initial cameras")
            if "touching" in payload["proprio"]:
                report["contact_checks"] += 1
                if payload["proprio"]["touching"] != obs["proprio"].get("touching"):
                    report["contact_differences"] += 1
                    difference("contacts")
            expected, actual = payload["proprio"]["arms"], obs["proprio"]["arms"]
        elif kind == "depth_query" and probes is not None and payload.get("outcome") == "completed":
            recorded = next(probes)
            current = session.read_depth(payload["camera"], payload["region"])
            if current.get("outcome") != "completed":
                difference("depth unavailable")
                break
            report["depth_checks"] += 1
            for name in ("center_3d", "closest_3d"):
                error = math.dist(recorded[name], current[name])
                if not math.isfinite(error) or error > 0.001:
                    difference(f"depth {name}")
                report["max_depth_error_m"] = max(report["max_depth_error_m"], error)
            continue
        elif kind == "act_accepted":
            if not session.active:
                difference("early termination")
                break
            arms = payload["action"]
            if legacy_measured_gripper and session.last_observation is not None:
                # Historical controller filled omissions with the *current replay*
                # measurement. Never inject a recorded target or alter the live controller.
                current = session.last_observation.proprio["arms"]
                arms = {
                    name: {**cmd, "gripper": current[name]["gripper_ratio"]}
                    if cmd.get("gripper") is None
                    else cmd
                    for name, cmd in arms.items()
                }
            obs = session.act({"arms": arms})
            if obs["outcome"] == "rejected":
                difference(obs["reason"])
                break
            if obs["outcome"] != payload["outcome"]:
                difference("action outcome")
            expected, actual = payload["arms"], obs["arms"]
        else:
            continue
        if obs["step"] != payload["step"]:
            difference("native step")
        for arm, old in expected.items():
            new = actual[arm]
            delta = {
                "position_m": math.dist(old["ee_pos"], new["ee_pos"]),
                "rotation_deg": _rotation_deg(old["ee_quat_wxyz"], new["ee_quat_wxyz"]),
                "gripper_ratio": abs(old["gripper_ratio"] - new["gripper_ratio"]),
            }
            for key, value in delta.items():
                errors[key] = max(errors[key], value)
                if value > (0.1 if key == "rotation_deg" else 0.001):
                    difference(f"{arm} {key}")
    success = bool(session.backend.result()["success"])
    if success != original["success"]:
        difference("task outcome")
    report.update(
        replayed_success=success,
        replayed_actions=session.model_actions_used,
        matched=report["first_difference"] is None and session.model_actions_used == count,
    )
    return report
