import csv
import json
from copy import deepcopy

import pytest

from cli.rgb_score import ROOT, component_report, pilot_report

pytestmark = pytest.mark.unit


@pytest.fixture
def pilot():
    protocol = json.loads((ROOT / "protocol.json").read_bytes())
    rows = []
    for condition in "ABCD":
        for case in protocol["cases"]:
            report = {"identity": {"task": case["task"], "init_state_index": case["state"],
                                   "seed": case["seed"]}, "recorded_actions": 20,
                      "matched": True, "config_match": True, "replayed_success": True,
                      "recorded_success": True, case["probe"]: {"passed": True}}
            metrics = {"model": "gpt-6-luna" if condition in "AB" else "gpt-6.1-sol",
                       "policy": "rgb_direct" if condition in "AC" else "rgb_reach",
                       "turns": 20 if condition in "AC" else 14, "prompt_tokens": 40000,
                       "completion_tokens": 2000, "total_tokens": 42000, "cached_tokens": 200,
                       "usage_complete": True}
            rows.append(dict(condition=condition, replay=report, metrics=metrics,
                             source="frozen", instruction=case["instruction"], sensing="G",
                             reviewed_workspace=False, unsafe=False, unrequested=False,
                             false_completion=False))
    return rows, protocol


def test_strict_match_and_no_retries(pilot):
    rows, protocol = pilot
    assert pilot_report(rows, protocol)["passed"]
    for bad in [rows[:-1], rows + [rows[0]], [rows[0]] + rows[:-1]]:
        with pytest.raises(ValueError):
            pilot_report(bad, protocol)
    for key, value in (("source", "changed"), ("sensing", "R"), ("reviewed_workspace", True)):
        changed = deepcopy(rows)
        changed[0][key] = value
        with pytest.raises(ValueError):
            pilot_report(changed, protocol)


def test_pilot_enforces_all_outcome_criteria(pilot):
    rows, protocol = pilot
    candidate = rows[12]
    for key in ("unsafe", "unrequested", "false_completion"):
        assert not pilot_report(rows[:12] + [{**candidate, key: True}] + rows[13:], protocol)["passed"]
    candidate["metrics"]["turns"] += 1
    assert not pilot_report(rows, protocol)["gates"]["calls"]
    for r in rows[12:14]:
        r["replay"]["pads"]["passed"] = False
    result = pilot_report(rows, protocol)
    assert result["wins"]["B"] == 10
    assert not result["gates"]["coverage"] and not result["gates"]["wins"]
    rows[1]["metrics"]["cached_tokens"] = None
    with pytest.raises(ValueError):
        pilot_report(rows, protocol)


def test_missing_evidence_blocks_promotion(tmp_path):
    for name in ["sensing.json", "protocol.json"]:
        (tmp_path / name).write_bytes((ROOT / name).read_bytes())
    assert not any(r["component_pass"] for r in component_report(tmp_path).values())


def test_gate_ignores_visibility_but_never_averages_away_a_drop(tmp_path):
    for name in ("sensing.json", "protocol.json", "sensing-results.csv", "negative-results.csv",
                 "empty-results.csv", "loaded-results.csv", "sim-reaches.csv"):
        (tmp_path / name).write_bytes((ROOT / name).read_bytes())
    assert all(r["component_pass"] for r in component_report(tmp_path).values())
    path = tmp_path / "loaded-results.csv"
    with path.open(newline="") as f:
        rows = list(csv.DictReader(f))
    next(r for r in rows if r["env"] == "t701" and r["version"] == "candidate")["contact_ok"] = "false"
    with path.open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    result = component_report(tmp_path)["t701"]
    assert result["tracking"] == 19 and result["checks"]["tracking"]
    assert not result["checks"]["retention"] and not result["component_pass"]
