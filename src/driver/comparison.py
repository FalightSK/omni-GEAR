"""Offline comparison of complete, preregistered, matched bench reports."""
from __future__ import annotations

import argparse
from collections import Counter
from pathlib import Path
from statistics import mean

from driver.receipts import digest, read
from recording.events import write_json_atomic


def stats(rows):
    """Count every attempt. Null denotes an undefined rate or an absent timer."""
    def average(field):
        values = [r[field] for r in rows if r[field] is not None]
        return round(mean(values), 3) if values else None

    tokens = sum(row["total_tokens"] for row in rows)
    hits = sum(row["success"] for row in rows)
    return {
        "attempts": len(rows), "successes": hits, "rate": round(hits/len(rows), 6) if rows else None,
        "tokens": tokens, "tokens_per_attempt": average("total_tokens"),
        "tokens_per_success": round(tokens/hits, 3) if hits else None,
        "mean_requests": average("requests"), "mean_actions": average("model_actions"),
        "mean_wall_seconds": average("wall_seconds"), "mean_vlm_ms": average("mean_vlm_ms"),
        "mean_sim_ms": average("mean_sim_ms"),
        "episodes_with_sim_timer": sum(row["mean_sim_ms"] is not None for row in rows),
        "stops": dict(Counter(row["stop_reason"] for row in rows)),
    }


def validate(protocol, case, report, leg, trial, audit):
    state = leg["init_state_index"]
    ident = audit["identity"]
    requests = leg["selection"]["requests"]
    tokens = leg["total_tokens"]
    # A normal explicit finish may have no internal driver stop reason.
    # Use exactly the same fallback as bench, retaining both original fields.
    stop = trial["stop"] or audit.get("recorder_stop")
    actions = case["max_model_actions"]
    if not (
        state in protocol["states"] and leg["identity_ok"]
        and ident["benchmark"] == case["env"] == trial["env"]
        and ident["task"] == case["task"] == leg["task"] == trial["task"] == report["task"]
        and ident["init_state_index"] == trial["state"] == state
        and ident["seed"] == report["seed"] == protocol["seed"]
        and report["model"] == protocol["model"] == leg["model_used"]
        and report["reference"] is None and not report.get("invalid_record")
        and report["depth_images"] is case["depth_images"]
        and trial["success"] is leg["success"] is audit["evaluator"]["success"]
        and (stop and stop == leg["stop_reason"]
             and not stop.startswith(("chat_http_", "episode_failed", "token_usage_unavailable")))
        and trial["image_window"] == protocol["image_window"]
        and trial["completion_limit"] == protocol["completion_limit"]
        and 0 < tokens <= report["episode_tokens"] == protocol["episode_tokens"]
        and len(requests) == leg["requests"] == len(trial["turns"]) > 0
        and sum(r["total_tokens"] for r in requests) == tokens
        and all(r["total_tokens"] == t["usage"]["total_tokens"] and len(r["schemas_sha256"]) == 64
                for r, t in zip(requests, trial["turns"], strict=True))
        and report["max_model_actions"] == actions == audit["limits"]["model_actions"]
        and report["max_wall_seconds"] == protocol["max_wall_seconds"] == audit["limits"]["wall_seconds"]
        and 0 <= leg["wall_seconds"] <= report["max_wall_seconds"]
        and len(audit["commands"]) == len(audit["accepted_phases"]) == leg["model_actions"] <= actions
        and digest(audit["commands"]) == trial["actions_sha256"]
        and leg["depth_reads"] <= audit["limits"]["depth_queries"] == protocol["depth_reads"]
        and audit["initial_cameras"] and trial["verified_images"]
    ):
        raise ValueError(f"Invalid evidence for {leg['dir']}")


def initial_images(leg, audit):
    """Load original camera PNGs only for the optional pixel audit, never for inference."""
    import hashlib
    import json

    from PIL import Image

    folder = Path(leg["dir"]).resolve()
    events = (json.loads(line) for line in (folder / "decisions.jsonl").read_bytes().splitlines())
    first = next(e["payload"] for e in events if e["type"] == "observation")
    result = {}
    for camera, sha in audit["initial_cameras"].items():
        path = (folder / first["cameras"][camera]["file"]).resolve()
        if not path.is_relative_to(folder) or hashlib.sha256(path.read_bytes()).hexdigest() != sha:
            raise ValueError("Unverified first frame")
        with Image.open(path) as image:
            result[camera] = image.convert("RGB")
    return result


def image_errors(group, reference):
    """Report mean absolute errors per 8-bit camera channel, including exact matches."""
    from PIL import ImageChops, ImageStat

    images = initial_images(*group[reference])
    errors = {}
    for policy, pair in group.items():
        if policy == reference:
            continue
        for camera, frame in initial_images(*pair).items():
            if images[camera].size != frame.size:
                raise ValueError("Resolution mismatch")
            difference = ImageChops.difference(images[camera], frame)
            errors.setdefault(policy, {})[camera] = round(mean(ImageStat.Stat(difference).mean), 8)
    return errors


def compare(protocol, roots, *, pixels=False):
    """Fail closed on missing pairs, protocol drift, duplicates or a partial state set."""
    policies = protocol["policies"]
    cases = {case["task"]: case for case in protocol["cases"]}
    states = protocol["states"]
    if (len(cases) != len(protocol["cases"]) or not cases or states != [0, 1, 2]
            or len(policies) != 3 or set(policies) != {"minimal", "assisted", "adaptive"}):
        raise ValueError("Expected distinct tasks, three policies and three consecutive states")
    matched = {(task, state): {} for task in cases for state in states}
    runs = set()
    streaks = {}
    for root in roots:
        report, choices, audit = (read(root / name) for name in
                                  ("bench_summary.json", "choices.json", "audit.json"))
        task, policy = report["task"], report["policy"]
        if task not in cases or policy not in policies or protocol["revision"] != choices["revision"]:
            raise ValueError(f"Unexpected task, policy or revision at {root}")
        indices = [row["init_state_index"] for row in report["legs_detail"]]
        if not indices or indices != list(range(report["init_state_index"], indices[0]+len(indices))):
            raise ValueError("Missing or reordered states")
        if report.get("vary_states"):
            if not report.get("states_complete") or "streak_passed" in report:
                raise ValueError("Incomplete comparison batch")
        elif policy != "adaptive" or task in streaks or indices[0] != 0 or report["required_per_task"] != 3:
            raise ValueError("A qualifying streak must be one fresh adaptive batch")
        else:
            flags = [row["success"] for row in report["legs_detail"]]
            passed = indices == states and all(flags)
            if (passed != report["streak_passed"] or (not passed and flags[-1]) or not all(flags[:-1])):
                raise ValueError("Inconsistent streak record")
            streaks[task] = passed
        for leg, trial, item in zip(report["legs_detail"], choices["records"], audit, strict=True):
            validate(protocol, cases[task], report, leg, trial, item)
            group = matched[task, leg["init_state_index"]]
            if policy in group or leg["dir"] in runs:
                raise ValueError(f"Duplicate attempt {leg['dir']}")
            runs.add(leg["dir"])
            group[policy] = leg, item

    checks = []
    for (task, state), group in matched.items():
        if set(group) != set(policies):
            raise ValueError(f"Incomplete comparison for {task} state {state}")
        items = [row[1] for row in group.values()]
        if (len({digest([a["runtime"], a["identity"], a["limits"], a["initial_pose_sha256"]])
                 for a in items}) != 1
                or len({tuple(sorted(a["initial_cameras"])) for a in items}) != 1):
            raise ValueError(f"Unmatched initial conditions for {task} state {state}")
        same = len({digest(a["initial_cameras"]) for a in items}) == 1
        errors = image_errors(group, "adaptive") if pixels else {}
        if any(err > protocol["max_initial_mae"] for row in errors.values() for err in row.values()):
            raise ValueError(f"Initial image discrepancy for {task} state {state}")
        checks.append({"task": task, "state": state, "identical_camera_hashes": same,
                       "initial_mae": errors, "attempts": {p: group[p][0]["dir"] for p in policies}})

    rows = {p: [group[p][0] for group in matched.values()] for p in policies}
    summaries = {p: stats(data) for p, data in rows.items()}
    per_task = {task: {p: stats([group[p][0] for (t, _), group in matched.items() if t == task])
                       for p in policies} for task in cases}
    pairs = {}
    for base in ("minimal", "assisted"):
        common = [group for group in matched.values()
                  if group[base][0]["success"] and group["adaptive"][0]["success"]]
        pairs[base] = {p: stats([group[p][0] for group in common]) for p in (base, "adaptive")}
    primary = [task for task, spec in cases.items() if spec["role"] == "primary"]
    adaptive, minimal = summaries["adaptive"], summaries["minimal"]
    better = (adaptive["successes"] >= minimal["successes"] and adaptive["tokens"] < minimal["tokens"])
    checked = pixels or all(c["identical_camera_hashes"] for c in checks)
    return {
        "protocol_sha256": digest(protocol), "revision": protocol["revision"],
        "summary": summaries, "by_task": per_task, "paired_successes": pairs,
        "adaptive_streaks": {task: streaks.get(task, False) for task in cases},
        "primary_passed": bool(primary) and all(streaks.get(t, False) for t in primary),
        "initial_images_checked": checked, "savings_gate": better if checked else None,
        "token_reduction_fraction": round(1 - adaptive["tokens"]/minimal["tokens"], 6) if checked else None,
        "pairs": checks,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--protocol", type=Path, required=True)
    parser.add_argument("--pixels", action="store_true", help="Read original images for a pixel comparison")
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("roots", nargs="+", type=Path)
    args = parser.parse_args()
    comparison = compare(read(args.protocol), args.roots, pixels=args.pixels)
    write_json_atomic(args.out, comparison)
    print(comparison["summary"])


if __name__ == "__main__":
    main()
