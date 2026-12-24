"""Evaluator-only sampling and first-divergence checks for frozen campaigns."""
from __future__ import annotations

import re
from collections import Counter
from pathlib import Path

from cli.protocol import sha
from driver.receipts import audit_trial, read


def source_id():
    """Include new policy modules even when the working tree is ahead of HEAD."""
    files = [Path("pyproject.toml")]
    for folder in ("src", "configs"):
        files.extend(p for p in Path(folder).rglob("*") if p.is_file()
                     and "__pycache__" not in p.parts and ".egg-info" not in str(p))
    manifest = []
    for p in sorted(files, key=Path.as_posix):
        data = p.read_bytes().replace(b"\r\n", b"\n")
        manifest.append(f"{p.as_posix()} {sha(data)}\n")
    return sha("".join(manifest).encode())


def group(suite, task):
    scene = re.match(r"(.+?_SCENE\d+)_", task.name)
    skill = "placement"
    if task.language.startswith(("open ", "close ")):
        skill = "slide"
    elif task.language.startswith("turn "):
        skill = "switch"
    elif "both " in task.language or " and then " in task.language:
        skill = "composition"
    goal = re.sub(r"^(pick up |put |place )", "", task.language)
    goal = re.sub(r" and place it ", " ", goal)
    goal = re.sub(r"\b(the|white|black|box|top of)\b", "", goal)
    goal = re.sub(r"bowl .*? on +plate$", "bowl on plate", goal)
    return scene[1] if scene else suite, " ".join(goal.split()), skill


def partition(tasks, exposed):
    """Reject any overlap on either axis. Sample at most one per scene and goal."""
    scenes, goals = set(), set()
    for key in exposed & tasks.keys():
        scene, goal, _ = tasks[key]
        scenes.add(scene)
        goals.add(goal)
    groups = Counter()
    reserved = []
    for key in sorted(tasks, key=lambda k: sha(("phase-a-v1/" + k).encode())):
        scene, goal, skill = tasks[key]
        if key in exposed:
            status = "exposed"
        elif scene in scenes or goal in goals:
            status = "excluded"
        else:
            status = "reserved"
            reserved.append(key)
            scenes.add(scene)
            goals.add(goal)
        groups[status, skill] += 1
    return {"counts": {f"{s}/{k}": n for (s, k), n in sorted(groups.items())},
            "reserved": len(reserved), "commitment": sha("\n".join(reserved).encode())}


def inventory(exposure):
    from libero.libero import benchmark

    tasks = {}
    for suite in ("libero_goal", "libero_spatial", "libero_object", "libero_90", "libero_10"):
        for i, task in enumerate(benchmark.get_benchmark_dict()[suite]().tasks):
            tasks[f"{suite}/{i}"] = group(suite, task)
    exposed = set().union(*(set(v["ids"]) for v in exposure.values()))
    return {**partition(tasks, exposed), "population": len(tasks),
            "development": {k: tasks[k] for k in sorted(tasks.keys() & exposed)}}


def first_difference(old, new):
    return next((i for i, (a, b) in enumerate(zip(old, new, strict=False), 1) if a != b),
                None if len(old) == len(new) else min(len(old), len(new)) + 1)


def verified(report, probe):
    """Only a custom pad goal can have a different predicate from the native task."""
    if probe not in {"pads", "placement", "retention"}:
        raise ValueError(probe)
    return (report.get("matched") is True and report.get("config_match") is True
            and report.get(probe, {}).get("passed") is True
            and (probe == "pads" or (report.get("recorded_success") is True
                                     and report.get("replayed_success") is True)))


def diagnose(root, evidence):
    rows = []
    for case in read(evidence / "protocol.json")["cases"]:
        name = case["runs"]["gpt-6.1-sol"]
        folder = root / name.split("_")[0]
        original = read(evidence / name / "audit.json")
        records = read(evidence / name / "choices.json")["records"]
        checks = read(folder / "checks.json")
        for i, (old, record, check) in enumerate(zip(original, records, checks, strict=True), 1):
            new = audit_trial(folder / f"{name}_{i}")
            if (check["task"] != case["task"] or check["state"] != record["state"]
                    or check["source"] != (evidence / name).as_posix()):
                raise ValueError(name)
            event = first_difference(old["events"], new["events"])
            row = {
                **check, "first_action_difference": first_difference(old["commands"], new["commands"]),
                "audit_differences": sorted(k for k in old.keys() | new.keys() if old.get(k) != new.get(k)),
                "first_event_difference": event, "prior_turns": len(record["turns"]),
                "prior_stop": record["stop"], "prior_success": record["success"],
            }
            if event:
                for key, events in (("old_event", old["events"]), ("new_event", new["events"])):
                    item = events[event - 1] if event <= len(events) else {}
                    row[key] = item.get("stage", item.get("type"))
            rows.append(row)
    return rows
