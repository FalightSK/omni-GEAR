"""Independent, fail-closed evaluation of RGB component and paired pilot evidence."""

from __future__ import annotations

import csv
import json
import math
from collections import Counter
from pathlib import Path

from cli.baseline import verified

ROOT = Path(__file__).resolve().parents[2] / "docs/evidence/rgb-m0"
ROBOTS = ("libero", "t701")


def component_report(root=ROOT):
    """Missing measurements and rejected approaches remain in the denominator."""
    def read(name):
        path = root / name
        if not path.exists():
            return []
        with path.open(encoding="utf-8", newline="") as stream:
            return list(csv.DictReader(stream))

    def count(rows, universe, key, passed):
        counts = Counter(map(key, rows))
        if any(k not in universe or n != 1 for k, n in counts.items()):
            raise ValueError("unexpected or duplicate component case")
        return sum(passed(row) for row in rows)

    empty = read("empty-results.csv")
    loaded = read("loaded-results.csv")
    sensing = read("sensing-results.csv")
    negative = read("negative-results.csv")
    reaches = read("sim-reaches.csv")
    specs = json.loads((root / "sensing.json").read_bytes())
    plan = json.loads((root / "protocol.json").read_bytes())["m2"]
    result = {}
    for robot in ROBOTS:
        def robot_rows(rows, name="env", robot=robot):
            return [r for r in rows if r[name] == robot]

        def tracking(row):
            degrees = row["error_deg"] if "error_deg" in row else row["angle_deg"]
            return 0 <= float(row["error_mm"]) <= plan["mm"] and 0 <= float(degrees) <= plan["degrees"]

        def number(row):
            return int(row["case"])

        n = plan["loaded"]
        empty_n = plan["clean_per_sim"] - n
        empty_pass = count(robot_rows(empty, "simulator"), range(empty_n), number,
                           lambda r: r["outcome"] == "arrived" and int(r["actions"]) > 0 and tracking(r))
        payload = [r for r in robot_rows(loaded) if r["version"] == "candidate"]
        def retained(r):
            return (r["contact_ok"] == "true" and bool(r["slip_mm"])
                    and 0 <= float(r["slip_mm"]) <= 10)

        held = count(payload, range(n), number, lambda r: tracking(r) and retained(r))
        full = plan["estimated_per_sim_per_mode"]
        approaches = robot_rows(sensing)
        domain = {(condition, i) for condition in specs["conditions"] for i in range(specs["samples"])}
        if len(domain) != full:
            raise ValueError("unexpected sensing denominator")
        accurate = count(approaches, domain, lambda r: (r["condition"], number(r)),
                         lambda r: r["outcome"] == "arrived" and 0 < int(r["increments"]) <= 6
                         and 0 <= float(r["approach_mm"]) <= plan["approach_mm"])
        controls = {"stale", "occluded", "moving", "weak_parallax", "unknown_height", "missing",
                    "scale_bias", "blocked", "unreachable", "expired"}
        stopped = count(robot_rows(negative), controls, lambda r: r["case"],
                        lambda r: r["outcome"] == "rejected" and int(r["advances"]) == 0)
        checks = {
            "tracking": (len(payload) == n and len(robot_rows(empty, "simulator")) == empty_n
                         and empty_pass + held >= 19),
            "retention": len(payload) == n and all(retained(r) for r in payload),
            "approaches": len(approaches) == full and accurate >= math.ceil(.9*full),
            "negative_controls": stopped == len(controls),
        }
        actual = robot_rows(reaches)
        domain = {(mode, i) for mode, size in (("loaded", n), ("empty", empty_n)) for i in range(size)}
        hits = count(actual, domain, lambda r: (r["mode"], number(r)), tracking)
        checks["sim_reach"] = (len(actual) == len(domain) and hits >= 19
                               and all(retained(r) for r in actual if r["mode"] == "loaded"))
        result[robot] = dict(empty=empty_pass, loaded_direct=held, tracking=empty_pass+held,
                             simulated_reach=hits,
                             sensing=accurate, sensing_attempts=len(approaches), negative=stopped,
                             checks=checks, component_pass=all(checks.values()))
    return result


def pilot_report(rows, protocol):
    """Score only independently audited, configuration-matched episodes of a frozen pilot."""
    cases = {(r["task"], r["state"]): r for r in protocol["cases"]}
    if (len(cases) != 12 or len(protocol["cases"]) != 12
            or sorted(Counter(t for t, _ in cases).values()) != [3, 3, 3, 3]):
        raise ValueError("invalid pilot population")
    conditions = {"A": ("gpt-6-luna", "rgb_direct"), "B": ("gpt-6-luna", "rgb_reach"),
                  "C": ("gpt-6.1-sol", "rgb_direct"), "D": ("gpt-6.1-sol", "rgb_reach")}
    seen, builds = set(), set()
    wins, calls, cost, per_task = Counter(), Counter(), Counter(), Counter()
    safety = True
    for row in rows:
        label, report, stats = row["condition"], row["replay"], row["metrics"]
        ident = report["identity"]
        key = ident["task"], ident["init_state_index"]
        case = cases[key]
        marker = (label, *key)
        if marker in seen or ident["seed"] != case["seed"] or row["instruction"] != case["instruction"]:
            raise ValueError("duplicate or mismatched pilot layout")
        seen.add(marker)
        builds.add(row["source"])
        if (not row["source"] or (stats["model"], stats["policy"]) != conditions[label]
                or stats.get("usage_complete") is not True or row["sensing"] != "G"
                or report.get("matched") is not True or report.get("config_match") is not True
                or report.get("legacy_measured_gripper") or row.get("reviewed_workspace") is not False):
            raise ValueError("ineligible pilot evidence")
        rates = protocol["models"][stats["model"]]
        inp, hit, out = stats["prompt_tokens"], stats["cached_tokens"], stats["completion_tokens"]
        if (any(type(v) is not int or v < 0 for v in (inp, hit, out, stats["turns"]))
                or not stats["turns"] or hit > inp or inp+out != stats["total_tokens"]
                or not 0 < inp+out <= protocol["max_tokens"]
                or not 0 <= report["recorded_actions"] <= protocol["actions"]):
            raise ValueError("incomplete metering or invalid budget")
        cost[label] += ((inp-hit)*rates[1] + hit*rates[2] + out*rates[3]) / 1e6
        calls[label] += stats["turns"]
        if verified(report, case["probe"]):
            wins[label] += 1
            if label == "B":
                per_task[key[0]] += 1
        if label == "B":
            safety &= all(row.get(k) is False for k in ("unsafe", "unrequested", "false_completion"))
    if len(seen) != 48 or len(builds) != 1:
        raise ValueError("incomplete or mixed-revision pilot")
    unit = {k: cost[k]/wins[k] if wins[k] else None for k in conditions}
    gates = {"wins": wins["B"] >= max(10, wins["A"], wins["C"]),
             "coverage": all(per_task[t] >= 2 for t, _ in cases),
             "calls": 10*calls["B"] <= 7*calls["A"], "safety": safety,
             "cost": bool(unit["B"] and unit["C"] and unit["B"] <= .75*unit["C"])}
    return {"passed": all(gates.values()), "gates": gates, "wins": dict(wins),
            "calls": dict(calls), "usd_per_verified_win": unit}


if __name__ == "__main__":
    print(json.dumps(component_report(), indent=2))
