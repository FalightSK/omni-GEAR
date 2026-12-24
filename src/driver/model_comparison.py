"""Validate a preregistered matched comparison using receipts only, without running a policy."""

from __future__ import annotations

from collections import Counter
from pathlib import Path

from driver.comparison import validate
from driver.receipts import digest, read


def _require(ok, message):
    if not ok:
        raise ValueError(message)


def _physical(check, replay, scene):
    if check == "protected_transfer":
        selection = scene.get("selective", {})
        protected = selection.get("protected", {})
        return (scene.get("cubes_lifted") == 1 and 0 < scene.get("required_steps", 0)
                <= scene.get("supported_steps", 0)
                and protected.get("robot_contact") is False
                and "first_violation_step" in protected and protected["first_violation_step"] is None
                and 0 <= protected.get("max_displacement_m", 1) <= 0.005)
    if check in ("supported", "shifted", "ordered_stack"):
        if (scene.get("cubes_lifted") != 2 or not 0 < scene.get("required_steps", 0)
                <= scene.get("supported_steps", 0)):
            return False
        if check == "ordered_stack":
            base, top = scene.get("base_ready_at"), scene.get("top_lifted_at")
            return (scene.get("wrong_order") is False and scene.get("base_lifted") is True
                    and type(base) is int and type(top) is int and 0 < base < top)
        if check == "shifted":
            motion = scene.get("pad_motion", {})
            return (motion.get("finished") is True and bool(motion.get("initial_xy"))
                    and bool(motion.get("current_xy")) and motion["initial_xy"] != motion["current_xy"])
        return True
    if check in ("retention", "placement"):
        audit = replay.get(check, {})
        return (audit.get("status") == "measured" and audit.get("passed") is True
                and bool(audit.get("checks")) and all(audit["checks"].values()))
    if check == "spring_return":
        s = scene.get("switches", {})
        order = s.get("order", [])
        events = s.get("events", [])
        if (len(order) != 2 or len(set(order)) != 2 or len(events) != 4 or "violation" not in s
                or s["violation"] is not None or s.get("press_steps", 0) <= 0
                or s.get("return_steps", 0) <= 0):
            return False
        previous = 0
        for i, key in enumerate(order):
            press, release = events[2*i:2*i+2]
            if (press.get("pressed") != key or release.get("released") != key
                    or press["step"] - previous < s["press_steps"]
                    or release["step"] - press["step"] < s["return_steps"]
                    or s["peak_travel_m"][key] < 0.006):
                return False
            previous = release["step"]
        return True
    raise ValueError("Unknown physical check")


def _series(root, protocol, case, model, initial, recordings):
    report, choices, audit, replay = (read(root / (file + ".json"))
                                     for file in ("bench_summary", "choices", "audit", "replay"))
    states = protocol["states"]
    task = case["task"]
    actions = case.get("max_model_actions", protocol["max_model_actions"])
    label = f"{task} {model}"
    _require(not report.get("invalid_record") and report["model"] == model
             and report["task"] == task and report["reference"] is None
             and report["depth_images"] == case["depth_images"]
             and report["required_per_task"] == len(states)
             and choices["revision"] == protocol["revision"]
             and all(protocol[k] == report[k] for k in
                     ("policy", "seed", "episode_tokens", "max_wall_seconds"))
             and actions == report["max_model_actions"],
             f"Protocol mismatch for {label}")
    rows = []
    for i, (leg, choice, trial, rep) in enumerate(zip(
            report["legs_detail"], choices["records"], audit, replay, strict=True)):
        _require(i < len(states) and (not rows or rows[-1]["native"]), f"Unexpected retry for {label}")
        state = states[i]
        identity = trial["identity"]
        tokens = leg["total_tokens"]
        validate({**protocol, "model": model}, {**case, "max_model_actions": actions},
                 report, leg, choice, trial)
        _require(leg["dir"] not in recordings, "Duplicate recording in matched comparison")
        recordings.add(leg["dir"])
        _require(state == leg["init_state_index"], f"Skipped or reordered state for {label}")
        fingerprint = digest([identity, trial["runtime"], trial["initial_cameras"],
                              trial["initial_pose_sha256"], trial["limits"]])
        _require(trial["initial_cameras"] and initial.setdefault(state, fingerprint) == fingerprint,
                 f"Different initial conditions for {label} layout {state}")
        actual = Counter(t["model"] for t in choice["turns"])
        _require(leg["requests"] == sum(actual.values()) and
                 set(actual) <= set(protocol["models"][model]), f"Unexpected routing for {label}")
        native = leg["success"]
        _require(native == choice["success"] == trial["evaluator"]["success"]
                 and rep["recording"] == leg["dir"], f"Different outcomes for {label}")
        matched = (rep["matched"] and rep["config_match"] and not rep["legacy_measured_gripper"]
                   and rep["identity"] == identity and rep["recorded_success"] == rep["replayed_success"]
                   == native and rep["replayed_actions"] == leg["model_actions"])
        verified = native and matched and _physical(case["audit"], rep, trial["evaluator"]["scene"])
        usage = [t["usage"] for t in choice["turns"]]
        rows.append({"state": state, "native": native, "replayed": matched, "verified": verified,
                     "calls": dict(actual), "tokens": tokens, "actions": leg["model_actions"],
                     "input_tokens": sum(u["prompt_tokens"] for u in usage),
                     "output_tokens": sum(u["completion_tokens"] for u in usage),
                     "wall_seconds": leg["wall_seconds"], "stop": leg["stop_reason"]})
    _require(rows and (not rows[-1]["native"] or len(rows) == len(states)), "Incomplete series")
    _require(len(rows) == report["legs"] and report["successes"] == sum(r["native"] for r in rows)
             and report["streak_passed"] == (report["successes"] == len(states)), "Wrong streak totals")
    return rows


def metrics(rows):
    tokens = sum(r["tokens"] for r in rows)
    verified = sum(r["verified"] for r in rows)
    return {"attempts": len(rows), "native": sum(r["native"] for r in rows), "verified": verified,
            "input_tokens": sum(r["input_tokens"] for r in rows),
            "output_tokens": sum(r["output_tokens"] for r in rows),
            "tokens": tokens, "tokens_per_verified": round(tokens / verified, 1) if verified else None,
            "actions": sum(r["actions"] for r in rows),
            "wall_seconds": round(sum(r["wall_seconds"] for r in rows), 3),
            "calls": dict(sum((Counter(r["calls"]) for r in rows), Counter()))}


def compare(root: Path):
    """Count all charges, but compare models only on their shared states for each task."""
    protocol = read(root / "protocol.json")
    states = protocol["states"]
    _require(states == list(range(len(states))) and states, "Expected distinct states starting at zero")
    tasks, all_rows, runs = {}, [], set()
    recordings = set()
    joint = {model: [] for model in protocol["models"]}
    for case in protocol["cases"]:
        initial = {}
        _require(case["task"] not in tasks and set(case["runs"]) == set(joint), "Unmatched case")
        for name in case["runs"].values():
            _require(Path(name).name == name and name not in runs and name not in ("", ".", ".."),
                     "Invalid or duplicate recording directory")
            runs.add(name)
        data = {m: _series(root / name, protocol, case, m, initial, recordings)
                for m, name in case["runs"].items()}
        shared = min(map(len, data.values()))
        for model, rows in data.items():
            joint[model].extend(rows[:shared])
            all_rows.extend(rows)
        tasks[case["task"]] = {
            "common_states": states[:shared],
            "by_model": {m: {**metrics(rows), "skipped": states[len(rows):], "episodes": rows,
                             "passed": len(rows) == len(states) and all(r["verified"] for r in rows)}
                         for m, rows in data.items()},
        }
    total = metrics(all_rows)
    _require(tasks and total["attempts"] <= protocol["maximum_episodes"]
             and total["tokens"] <= protocol["maximum_new_tokens"], "Comparison budget exceeded")
    return {"revision": protocol["revision"], "all_attempts": total, "tasks": tasks,
            "paired": {model: metrics(rows) for model, rows in joint.items()}}
