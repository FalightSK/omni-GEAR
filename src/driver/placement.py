"""Offline placement audit on disposable, strictly matched action replays."""

import math
from dataclasses import asdict

from control.controller import ActionRejected, validate_action


def _released(events, arms):
    """A hold inherits the last command. Every hand that closed must reopen."""
    closed, opened = set(), set()
    for event in events:
        if event["type"] != "act_accepted":
            continue
        for arm, command in event["payload"]["action"].items():
            grip = command.get("gripper")
            if grip is None:
                continue
            if grip > 0.5:
                closed.add(arm)
            if grip == 0 and arm in closed:
                opened.add(arm)
            elif grip != 0:
                opened.discard(arm)
    return bool(closed) and closed == opened and closed <= set(arms)


def _angle(a, b):
    dot = abs(sum(x * y for x, y in zip(a, b, strict=True)))
    if not math.isfinite(dot):
        raise ValueError("invalid rotation")
    return math.degrees(2 * math.acos(min(1.0, dot)))


def assess(samples, released):
    """Conservative endpoint checks for placements with measurable translation."""
    held = [s for s in samples if s["phase"] == "hold"]
    if len(held) < 2 or held[-1]["seconds"] - held[0]["seconds"] < 0.75:
        return {"status": "insufficient_hold", "passed": False}
    names = set(held[0]["bodies"])
    if not names or any(set(s["bodies"]) != names for s in samples):
        return {"status": "missing_bodies", "passed": False}
    position = angle = 0.0
    supported = True
    for name in names:
        states = [s["bodies"][name] for s in held]
        common = set(states[0]["supports"])
        for a in states:
            common.intersection_update(a["supports"])
            for b in states:
                position = max(position, math.dist(a["xyz"], b["xyz"]))
                angle = max(angle, _angle(a["quat"], b["quat"]))
        supported &= bool(common)
    checks = {
        "policy_released": released,
        "goal_persisted": all(s["goal"] for s in samples),
        "open_at_terminal": samples[0]["max_closure"] <= 0.15,
        "open_and_clear": all(s["max_closure"] <= 0.15 and s["min_rise_m"] >= 0.045
                              for s in held),
        "no_robot_contact": not any(body["robot_contact"] for s in held
                                    for body in s["bodies"].values()),
        "load_bearing_support": supported,
        "stable": position <= 0.005 and angle <= 5,
    }
    return {"status": "measured", "passed": all(checks.values()), "checks": checks,
            "hold_seconds": round(held[-1]["seconds"] - held[0]["seconds"], 4),
            "max_drift_m": round(position, 6), "max_turn_deg": round(angle, 4)}


def _retreat(i, current, origin, holding):
    """A commanded rise is not the measured rise. Give lagging hands up to four extra steps."""
    if i <= 3:
        return {a: 0.035 if i > 1 else 0.0 for a in current}
    if i > 7 or holding:
        return {}
    errors = {a: origin[a] + 0.060 - state["ee_pos"][2] for a, state in current.items()}
    if max(errors.values()) <= 0.010:
        return {}
    return {a: min(0.035, max(0.0, error)) for a, error in errors.items()}


def probe_placement(backend, current, events, initial):
    """Score first, then open and withdraw solely to challenge the terminal state."""
    released = _released(events, current)
    report = {"passed": False, "policy_released": released, "samples": []}
    if not initial or not current:
        return {**report, "status": "unavailable"}
    start = backend.placement_snapshot()
    moved = [name for name, body in start["bodies"].items()
             if name in initial["bodies"]
             and math.dist(initial["bodies"][name]["xyz"], body["xyz"]) >= 0.02]
    if not moved:
        return {**report, "status": "no_translated_body"}
    origin = {arm: state["ee_pos"][2] for arm, state in current.items()}
    samples = report["samples"]
    hold_start = None
    for i in range(65):
        rise = _retreat(i, current, origin, hold_start is not None)
        phase = "terminal" if i == 0 else "open" if i == 1 else "withdraw" if rise else "hold"
        if i:
            remaining = backend.native_step_remaining()
            if remaining is None or remaining <= 0:
                return {**report, "status": "horizon"}
            action = {"arms": {a: {"gripper": 0.0, "delta_pos": [0, 0, rise.get(a, 0.0)]}
                               for a in current}}
            try:
                result = backend.execute(validate_action(action, backend.control_profile, current))
            except (RuntimeError, ValueError, ActionRejected) as exc:
                return {**report, "status": "unavailable", "reason": str(exc)}
            current = {a: asdict(state) for a, state in result.arms.items()}
        goal = bool(backend.result()["success"])
        snapshot = backend.placement_snapshot()
        elapsed = round(snapshot["seconds"] - start["seconds"], 6)
        if samples and elapsed <= samples[-1]["seconds"]:
            return {**report, "status": "no_physics_progress"}
        if set(current) != set(origin) or any(s.get("gripper_ratio") is None for s in current.values()):
            return {**report, "status": "missing_feedback"}
        samples.append({
            "phase": phase, "actor": "policy" if i == 0 else "evaluator",
            "seconds": elapsed, "goal": goal,
            "min_rise_m": min(s["ee_pos"][2] - origin[a] for a, s in current.items()),
            "max_closure": max(s["gripper_ratio"] for s in current.values()),
            "bodies": {name: snapshot["bodies"][name] for name in moved},
        })
        if phase == "hold":
            if hold_start is None:
                hold_start = elapsed
            if elapsed - hold_start >= 0.75:
                break
    return {**report, **assess(samples, released)}


def retained(samples):
    """A native predicate alone could still depend on hand pressure."""
    held = [s for s in samples if s["phase"] == "hold"]
    if len(held) < 2 or held[-1]["seconds"] - held[0]["seconds"] < 1.0:
        return {"status": "insufficient_hold", "passed": False}
    checks = {
        "policy_travel": abs(samples[0]["travel_m"]) >= 0.02,
        "goal_persisted": all(s["goal"] for s in samples),
        "clear": all(s["retreat_m"] >= 0.045 and not s["contact"] for s in held),
        "stable": max(s["travel_m"] for s in held) - min(s["travel_m"] for s in held) <= 0.005,
    }
    return {"status": "measured", "passed": all(checks.values()), "checks": checks,
            "hold_seconds": round(held[-1]["seconds"] - held[0]["seconds"], 4)}


def probe_retention(backend, current, events, initial):
    """Reverse the final horizontal push after scoring. Never assist the closing motion."""
    samples = []
    report = {"passed": False, "status": "unavailable", "samples": samples}
    if len(current) != 1 or not initial or not initial.get("slides"):
        return report
    arm, = current
    direction = None
    for event in reversed(events):
        if event["type"] == "act_accepted":
            delta = event["payload"]["action"].get(arm, {}).get("delta_pos")
            if delta and (norm := math.hypot(*delta[:2])) > 0.005:
                direction = [-d / norm for d in delta[:2]]
                break
    if not direction:
        return report
    terminal = backend.placement_snapshot()
    start = initial["slides"]
    key = max(start, key=lambda k: abs(terminal["slides"][k] - start[k]))
    origin = current[arm]["ee_pos"]
    hold = None
    for i in range(65):
        if i:
            if (backend.native_step_remaining() or 0) <= 0:
                return {**report, "status": "horizon"}
            d = 0.033 if i <= 2 else 0.0
            action = {"arms": {arm: {"delta_pos": [d*direction[0], d*direction[1], 0.0]}}}
            try:
                result = backend.execute(validate_action(action, backend.control_profile, current))
            except (RuntimeError, ValueError, ActionRejected) as exc:
                return {**report, "reason": str(exc)}
            current = {arm: asdict(result.arms[arm])}
        snapshot = backend.placement_snapshot()
        elapsed = round(snapshot["seconds"] - terminal["seconds"], 6)
        if samples and elapsed <= samples[-1]["seconds"]:
            return {**report, "status": "no_physics_progress"}
        pos = current[arm]["ee_pos"]
        samples.append({
            "phase": "terminal" if i == 0 else "withdraw" if i <= 2 else "hold",
            "actor": "policy" if i == 0 else "evaluator",
            "seconds": elapsed, "goal": bool(backend.ended()), "contact": snapshot["robot_contact"],
            "retreat_m": sum((pos[j] - origin[j]) * v for j, v in enumerate(direction)),
            "travel_m": snapshot["slides"][key] - start[key],
        })
        if i > 2:
            if hold is None:
                hold = elapsed
            if elapsed - hold >= 1.0:
                break
    return {**report, **retained(samples)}
