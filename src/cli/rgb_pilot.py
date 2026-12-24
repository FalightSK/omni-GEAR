"""Sequential, no-retry simulation pilot. Run one reserved leg per invocation."""
import argparse
import csv
import json
import os
import subprocess
import sys
from pathlib import Path

from cli.baseline import source_id, verified
from cli.protocol import sha
from cli.rgb_score import ROOT, component_report

RUN = Path("outputs/rgb-pilot")
LEDGER = ROOT.parent / "paid-episodes.csv"


def schedule(protocol):
    if (len(protocol["cases"]) != 12 or protocol["max_tokens"] != 100000
            or protocol["actions"] != 40 or protocol["seconds"] != 180):
        raise ValueError("changed pilot limits or population")
    for case in protocol["cases"]:
        for label in "BACD":
            model = "gpt-6-luna" if label in "AB" else "gpt-6.1-sol"
            policy = "rgb_reach" if label in "BD" else "rgb_direct"
            yield case, label, model, policy


def read(path):
    return json.loads(path.read_bytes())


def write(path, data):
    with path.open("x", encoding="utf-8") as f:
        json.dump(data, f, indent=2, allow_nan=False)


def next_leg(root, signature, count):
    used = 0
    for n in range(1, count + 1):
        directory = root / f"{n:02}"
        if not directory.exists():
            if any((root / f"{i:02}").exists() for i in range(n+1, count+1)):
                raise ValueError("missing pilot history")
            return n, used
        receipt = read(directory / "receipt.json")
        if receipt["signature"] != signature or receipt["continue"] is not True:
            raise ValueError("stopped or changed campaign")
        tokens = receipt["tokens"]
        if type(tokens) is not int or not 0 < tokens <= 100000:
            raise ValueError("invalid metering")
        used += tokens
    raise ValueError("pilot already complete")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--leg", required=True, type=int)
    args = parser.parse_args()
    protocol = read(ROOT / "protocol.json")
    signature = [source_id(), sha((ROOT / "protocol.json").read_bytes())]
    legs = list(schedule(protocol))
    n, used = next_leg(RUN, signature, len(legs))
    if args.leg != n or used + 100000 > 4800000:
        raise ValueError("incorrect reservation")
    if not all(r["component_pass"] for r in component_report().values()):
        raise ValueError("offline component failure")
    case, label, model, policy = legs[n-1]
    dual = case["probe"] == "pads"
    env = "t701" if dual else "libero"
    if Path(sys.prefix).name != ("mujoco_t701" if dual else "libero"):
        raise ValueError("incorrect simulator environment")
    with LEDGER.open(newline="", encoding="utf-8") as f:
        last = list(csv.DictReader(f))[-1]
    if int(last["episode"]) != 863+n:
        raise ValueError("ledger mismatch")
    from dotenv import dotenv_values

    settings = dotenv_values(".env", interpolate=False)
    if not settings.get("PAI_LLM_API_KEY"):
        raise ValueError("missing API credentials")
    child = dict(os.environ, PAI_LLM_API_KEY=settings["PAI_LLM_API_KEY"],
                 PAI_LLM_BASE_URL="https://api.openai.com/v1", PAI_LLM_IMAGE_WINDOW="1",
                 PAI_LLM_EPISODE_TOKENS="100000", PAI_LLM_PROVIDER_PREFIX="")
    directory = RUN / f"{n:02}"
    directory.mkdir(parents=True)
    write(directory / "start.json", dict(signature=signature, condition=label, case=case, model=model))
    bench = directory / "bench"
    cmd = [sys.executable, "-m", "cli.main", "bench", "--env", env, "--task", case["task"],
           "--instruction", case["instruction"], "--model", model, "--policy", policy,
           "--seed", str(case["seed"]), "--init-state-index", str(case["state"]), "--legs", "1",
           "--max-model-actions", "40", "--max-wall-seconds", "180", "--out-root", str(bench)]
    if dual:
        cmd.append("--limit-aware")
    print("Starting", n, label, case["task"], case["state"], flush=True)
    with (directory / "run.log").open("x") as log:
        subprocess.run(cmd, env=child, stdout=log, stderr=subprocess.STDOUT, check=False)
    summary = bench / "bench_summary.json"
    leg, = read(summary)["legs_detail"]
    path = bench / "leg_01"
    metrics = read(path / "driver_metrics.json")
    tokens = metrics["total_tokens"]
    if type(tokens) is not int or not 0 <= tokens <= 100000:
        raise ValueError("invalid cost")
    with LEDGER.open("a", newline="", encoding="utf-8") as f:
        csv.writer(f, lineterminator="\n").writerow([
            864+n, "rgb-pilot", model, case["task"], case["state"], str(leg["success"]).lower(),
            0, leg["model_actions"], leg["native_steps"], leg["stop_reason"], leg["wall_seconds"],
            leg["mean_vlm_ms"], leg["mean_sim_ms"], tokens, int(last["cumulative_tokens"])+tokens,
            summary.as_posix(), 1])
    if (not metrics["usage_complete"] or not tokens or metrics["cached_tokens"] is None
            or not leg["identity_ok"] or metrics["policy"] != policy or metrics["model"] != model
            or leg["stop_reason"] == "invalid_tool_arguments" or source_id() != signature[0]):
        raise ValueError("campaign stopped for metering, tool or identity review")
    from driver.trajectory import replay_recording

    probe = case["probe"]
    side = "left" if case["state"] % 2 else "right"
    replay = replay_recording(path, **{"probe_" + probe: f"{side}:{side}" if dual else True})
    write(directory / "audit.json", replay)
    events = [json.loads(line) for line in (path / "decisions.jsonl").read_bytes().splitlines()]
    stops = [e["payload"]["reason"] for e in events if e["type"] == "reach_result"]
    ok = (replay["matched"] and replay["config_match"] and not replay["contact_differences"]
          and "contact_changed" not in stops
          and replay.get("pads", {}).get("reason") not in {"hand_separation", "robot_collision"})
    receipt = {"signature": signature, "tokens": tokens, "continue": bool(ok), "condition": label,
               "verified": verified(replay, probe), "turns": metrics["turns"], "reaches": stops}
    write(directory / "receipt.json", receipt)
    print(receipt, flush=True)
    if not ok:
        raise ValueError("replay or contact review required")


if __name__ == "__main__":
    main()
