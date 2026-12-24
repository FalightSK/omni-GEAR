"""Archive paid bench results and reproduce recorded decisions with no provider calls.

Run from the project root. Only the simulator and MCP execute during a choice replay.
"""
from __future__ import annotations

import argparse
import asyncio
import csv
import hashlib
import io
import json
import sys
import zipfile
from pathlib import Path
from unittest.mock import patch

from recording.events import write_json_atomic

RECORDS = "records-*.zip"


def read(path):
    """Resolve archived paths without unpacking campaigns into the checkout."""
    if not path.is_file():
        for base in path.parents:
            if base.name != "evidence":
                continue
            key = path.relative_to(base).as_posix()
            for archive_path in sorted(base.glob(RECORDS)):
                with zipfile.ZipFile(archive_path) as bundle:
                    try:
                        return json.loads(bundle.read(key))
                    except KeyError:
                        continue
    return json.loads(path.read_bytes())


def digest(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True, separators=(",", ":")).encode()).hexdigest()


def commands(folder, *, verify=True):
    """Only the accepted MCP commands, ordered exactly as in the recorder."""
    result = []
    files = {}
    for line in (folder / "decisions.jsonl").read_bytes().splitlines():
        event = json.loads(line)
        data = event["payload"]
        if event["type"] == "act_accepted":
            result.append(data["action"])
        if verify:
            for ref in data.get("cameras", {}).values():
                path = (folder / ref["file"]).resolve()
                if not path.is_relative_to(folder.resolve()):
                    raise ValueError("Invalid image reference")
                if path not in files:
                    files[path] = hashlib.sha256(path.read_bytes()).hexdigest()
                if files[path] != ref["sha256"]:
                    raise ValueError(f"Camera digest mismatch at {path}")
    return result, len(files)


def audit_trial(folder):
    """Keep the evaluator's observations separate from the offline policy input."""
    handshake = read(folder / "handshake.json")
    metrics = read(folder / "driver_metrics.json")
    result = read(folder / "result.json")
    transcript = read(folder / "transcript.json")
    events = [json.loads(line) for line in (folder / "decisions.jsonl").read_bytes().splitlines()]
    first = next(e["payload"] for e in events if e["type"] == "observation")
    accepted = [e["payload"] for e in events if e["type"] == "act_accepted"]
    trace = [e for e in transcript if e["type"] in {
        "adaptive_view", "program", "path_choice", "grasp_choice", "safety_stop", "revised_goal",
        "transfer_result", "paired_lift", "selection_deferred", "path_rejected", "effect_check",
        "survey_choice", "jaw_survey", "blocked_view", "grasp_unavailable", "carry_check", "recess_check",
        "index_extension", "invalid_arguments", "side_entry", "approach_stop", "location_recheck",
        "assignment_rejected", "chat_error", "stroke_feedback", "stroke_line", "inclined_placement",
        "contact_survey",
    } or (e["type"] == "effect_observation" and (
        e["state"] == "contradicted" or e["effect"] in ("lift", "release", "support", "persistence")
    ))]
    effects = [e["effects"] for e in transcript if e["type"] == "adaptive_event"]
    return {
        "runtime": read(folder / "runtime.json"),
        "identity": handshake["identity"],
        "limits": handshake["budgets"],
        "initial_pose_sha256": digest(first["proprio"]),
        "initial_cameras": {k: v["sha256"] for k, v in first["cameras"].items()},
        "commands": [e["action"] for e in accepted],
        "steps": [e["step"] for e in accepted],
        "accepted_phases": [e["phase"] for e in transcript
                            if e["type"] == "act_result" and e["outcome"] != "rejected"],
        "rejected": metrics["rejected_actions"],
        "recorder_stop": result.get("stop_reason"),
        "events": trace,
        "last_effects": effects[-1] if effects else {},
        "evaluator": {"success": result["success"], "scene": result.get("scene_gt", {})},
    }


def receipt(leg, report, folder):
    meta = read(folder / "handshake.json")["identity"]
    metrics = read(folder / "driver_metrics.json")
    actual = read(folder / "result.json")
    trace = read(folder / "transcript.json")
    turns = [{k: e[k] for k in ("tool_calls", "content", "usage", "call_id_sizes",
                                "model", "route", "reasoning_effort", "cached_tokens") if k in e}
             for e in trace
             if e["type"] == "assistant"]
    moves, count = commands(folder)
    if (meta["task"] != leg["task"] or meta["seed"] != report["seed"]
            or meta["init_state_index"] != leg["init_state_index"] or not leg["identity_ok"]
            or metrics["policy"] != report["policy"] or metrics["model"] != leg["model_used"]
            or metrics["total_tokens"] != leg["total_tokens"]
            or sum(t["usage"]["total_tokens"] for t in turns) != leg["total_tokens"]
            or leg["total_tokens"] > report["episode_tokens"] or len(moves) != leg["model_actions"]
            or len(moves) > report["max_model_actions"]
            or actual["success"] != leg.get("native_success", leg["success"])
            or metrics["native_success"] != actual["success"]):
        raise ValueError(f"Unreconciled result at {folder}")
    return {"env": meta["benchmark"], "task": meta["task"], "state": meta["init_state_index"],
            "actions_sha256": digest(moves), "verified_images": count,
            "image_window": metrics["image_window"], "completion_limit": metrics["completion_limit"],
            "success": actual["success"], "stop": metrics["driver_stop_reason"], "turns": turns}


def ledger_row(i, total, step, path, model, leg):
    return [i, step, model, leg["task"], leg["init_state_index"],
            str(leg.get("native_success", leg["success"])).lower(),
            leg["phase_actions"].get("release", 0), leg["model_actions"], leg["native_steps"],
            leg["stop_reason"], leg["wall_seconds"], leg["mean_vlm_ms"], leg["mean_sim_ms"],
            leg["total_tokens"], total, path, leg["leg"]]


def recorded_directories(evidence, rows):
    """Resolve original ledger keys after older reports have been reduced to receipts."""
    path = evidence / "historical-receipts.json"
    reports = read(path) if path.exists() else {}
    known = set()
    for row in rows:
        key = row["summary"]
        if key not in reports:
            reports[key] = read(evidence / key)
        known.add(reports[key]["legs_detail"][int(row["leg"]) - 1]["dir"])
    return known


def archive(roots, step, evidence, revision):
    """Validate the entire batch before updating the append-only project ledger."""
    ledger = evidence / "paid-episodes.csv"
    with ledger.open(encoding="utf-8", newline="") as f:
        rows = list(csv.DictReader(f))
    index = len(rows)
    total = int(rows[-1]["cumulative_tokens"]) if rows else 0
    known = recorded_directories(evidence, rows)
    pending = {}
    addition = io.StringIO(newline="")
    writer = csv.writer(addition, lineterminator="\n")
    for root in roots:
        report = read(root / "bench_summary.json")
        dest = evidence / step / root.name
        path = dest / "bench_summary.json"
        if (not dest.resolve().is_relative_to(evidence.resolve()) or dest.exists()
                or dest in pending or report.get("reference")):
            raise ValueError(f"Need a new unassisted-by-reference archive path at {dest}")
        records, audit = [], []
        for leg in report["legs_detail"]:
            folder = Path(leg["dir"])
            if (leg["dir"] in known or folder.resolve().parent != root.resolve()
                    or len(records) + 1 != leg["leg"]):
                raise ValueError(f"Duplicate or invalid recording {folder}")
            known.add(leg["dir"])
            records.append(receipt(leg, report, folder))
            audit.append(audit_trial(folder))
            if digest(audit[-1]["commands"]) != records[-1]["actions_sha256"]:
                raise ValueError(f"Command log changed at {folder}")
            total += leg["total_tokens"]
            index += 1
            writer.writerow(ledger_row(index, total, step, path.relative_to(evidence).as_posix(),
                                       report["model"], leg))
        pending[dest] = {"bench_summary.json": report, "audit.json": audit,
                         "choices.json": {"revision": revision, "records": records}}
        if (root / "replay.json").is_file():
            checks = read(root / "replay.json")
            if [e["recording"] for e in checks] != [leg["dir"] for leg in report["legs_detail"]]:
                raise ValueError("Unmatched replay")
            pending[dest]["replay.json"] = checks
    for dest, batch in pending.items():
        dest.mkdir(parents=True)
        for name, data in batch.items():
            indent = None if name == "audit.json" else 2
            (dest / name).write_bytes((json.dumps(data, indent=indent, ensure_ascii=False) + "\n").encode())
    temp = ledger.with_suffix(".csv.tmp")
    temp.write_bytes(ledger.read_bytes().rstrip(b"\r\n") + b"\n" + addition.getvalue().encode())
    temp.replace(ledger)
    return {"new": index-len(rows), "episodes": index, "total_tokens": total}


def _offline_id(turn, used, index):
    label = f"offline{used}_{index}"
    sizes = turn.get("call_id_sizes")
    if sizes is None:
        return label
    size = sizes[index]
    if type(size) is not int or not 0 <= size <= 4096:
        raise ValueError("Invalid recorded tool identifier length")
    return label.rjust(size, "_")[-size:] if size else ""


async def reproduce(record, report, out):
    """Use the exact calls and usage, never credentials or the provider transport."""
    from driver import llm_agent

    args = [sys.executable, "-m", "cli.main", "mcp", "--transport", "stdio",
            "--env", record["env"], "--task", record["task"], "--seed", str(report["seed"]),
            "--init-state-index", str(record["state"]), "--out-dir", str(out),
            "--max-model-actions", str(report["max_model_actions"]),
            "--max-wall-seconds", str(report["max_wall_seconds"])]
    if record["env"] == "libero":
        args.append("--depth-images")
    if report.get("limit_aware"):
        args.append("--limit-aware")
    if report.get("closed_loop"):
        args.append("--closed-loop")
    replies = iter(record["turns"])
    used = 0
    exhausted = False

    async def offline(*args, **kwargs):
        nonlocal used, exhausted
        turn = next(replies, None)
        if turn is None:
            exhausted = True
            raise RuntimeError("chat failed (status 409)")
        if "model" in turn and turn["model"] != args[2]:
            raise ValueError("Recorded model routing changed")
        used += 1
        calls = [{"id": _offline_id(turn, used, i), "type": "function", "function": fn}
                 for i, fn in enumerate(turn["tool_calls"])]
        return {"usage": turn["usage"], "choices": [{
            "message": {"content": turn["content"], "tool_calls": calls}
        }]}

    if out.exists():
        raise FileExistsError(out)
    with (patch.object(llm_agent, "_chat", offline),
          patch.dict("os.environ", PAI_LLM_MAX_TOKENS=str(record["completion_limit"]))):
        metrics = await llm_agent.run_llm_episode(
            args, "", report["model"], "", policy=report["policy"], episode_tokens=report["episode_tokens"],
            task_instruction=report.get("instruction"),
            max_image_obs=record["image_window"], transcript_path=str(out / "transcript.json"),
        )
    actions, _ = commands(out, verify=False)
    same = digest(actions) == record["actions_sha256"]
    stop = metrics["driver_stop_reason"]
    return {"task": record["task"], "state": record["state"], "actions": len(actions),
            "exact_actions": same, "turns": used, "exhausted": exhausted, "stop": stop,
            "success": metrics["native_success"], "matched": (
                same and not exhausted and used == len(record["turns"])
                and metrics["native_success"] == record["success"] and stop == record["stop"])}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="mode", required=True)
    collect = sub.add_parser("archive")
    collect.add_argument("--step", required=True)
    collect.add_argument("--revision", required=True)
    collect.add_argument("roots", nargs="+", type=Path)
    check = sub.add_parser("reproduce")
    check.add_argument("roots", nargs="+", type=Path)
    check.add_argument("--out", type=Path, required=True)
    paired = sub.add_parser("compare", help="score matched states from an archived campaign")
    paired.add_argument("root", type=Path)
    paired.add_argument("--out", type=Path)
    args = parser.parse_args()
    if args.mode == "compare":
        from driver.model_comparison import compare

        summary = compare(args.root)
        if args.out:
            if args.out.exists():
                raise FileExistsError(args.out)
            write_json_atomic(args.out, summary)
        print(json.dumps(summary, indent=2))
        return 0
    if args.mode == "archive":
        print(archive(args.roots, args.step, Path("docs/evidence"), args.revision))
        return 0
    args.out.mkdir(parents=True)
    results = []
    for root in args.roots:
        report = read(root / "bench_summary.json")
        for i, item in enumerate(read(root / "choices.json")["records"], 1):
            result = asyncio.run(reproduce(item, report, args.out / f"{root.name}_{i}"))
            results.append({"source": root.as_posix(), **result})
            print(result, flush=True)
            write_json_atomic(args.out / "checks.json", results)
    return int(not all(r["matched"] for r in results))


if __name__ == "__main__":
    raise SystemExit(main())
