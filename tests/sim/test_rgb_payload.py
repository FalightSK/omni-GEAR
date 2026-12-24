"""Loaded reach regression. An independent observer checks the carried body after each probe."""

import json
import math
from pathlib import Path

import pytest

from driver.trajectory import _rotation_deg
from environments.registry import load_episode
from environments.workspace_audit import lift_margin, reset_envelope
from recording.events import EventEmitter
from session.rgb import RGBControl
from session.session import Budgets, Session

pytestmark = pytest.mark.sim
EVIDENCE = Path(__file__).resolve().parents[2] / "docs/evidence"


def held(snapshot):
    return {key: item["xyz"] for key, item in snapshot["bodies"].items()
            if item["robot_contact"] and not item["supports"]}


def difference(a, b):
    return [float(x - y) for x, y in zip(a, b, strict=True)]


@pytest.mark.parametrize("env", ["libero", "t701"])
@pytest.mark.parametrize("case", range(10))
def test_loaded_reach(env, case, tmp_path):
    params = json.loads((EVIDENCE / "rgb-m0/loaded-direct.json").read_bytes())[env]
    audit = json.loads((EVIDENCE / "115" / params["record"] / "audit.json").read_bytes())[0]
    i = audit["identity"]
    arm = params["arm"]
    tracking = i.get("joint_tracking") == "limit_aware_v2"
    b = load_episode(env, i["task"], i["seed"], init_state_index=i["init_state_index"],
                     rgb_only=True, limit_aware=tracking, closed_loop=tracking).backend
    try:
        s = Session(b, Budgets(40, 2000, 180), EventEmitter(), rgb_control=True)
        controller = RGBControl(s)
        obs = controller.observe()
        grip_start = None
        active = set()
        if env == "libero":
            sim = b._env.sim
            geometry = (getattr(sim.model, "_model", sim.model),
                        getattr(sim.data, "_data", sim.data), b._touching_map)
        else:
            geometry = (b._model, b._data, b._robot_geom_ids)
        audit_bounds = reset_envelope(*geometry)
        assert audit_bounds["diameter_bound_m"] > 0
        for cmd in audit["commands"][:params["prefix"]]:
            obs = controller.act(obs["frame"], cmd)
            assert obs["outcome"] != "rejected"
            pads = set(obs["contacts"])
            if len(pads) < 2:
                grip_start = None
            elif pads != active or grip_start is None or set(obs["during"]) - pads:
                grip_start = obs["arms"][arm]
            active = pads
        before = obs["arms"][arm]
        if case == 0:
            print("ENVELOPE", env, json.dumps(dict(audit_bounds, hand_z_m=float(before["ee_pos"][2]))))
        contacts = set(obs["contacts"])
        assert len(contacts) >= 2
        payload = held(b.placement_snapshot())
        assert len(payload) == 1
        key, = payload
        start_gap = reset_envelope(*geometry, held_body=key)
        assert grip_start is not None
        if case == 0:
            print("LIFT", env, json.dumps({
                "lift_mm": float(before["ee_pos"][2] - grip_start["ee_pos"][2]) * 1000,
                "initial_height": grip_start.get("ee_z_above_floor_m"),
                "angle_deg": _rotation_deg(before["ee_quat_wxyz"], grip_start["ee_quat_wxyz"]),
                "contacts": sorted(active),
            }))
        # The policy receives no object ID, position, simulator depth or audit result.
        delta = [v * .001 for v in params["offsets"][case]]
        target = [float(x + dx) for x, dx in zip(before["ee_pos"], delta, strict=True)]
        out = controller.reach(obs["frame"], arm, target, 3)
        assert out["reason"] == "arrived" and out["actions"] >= 1, out["reason"]
        after = out["arms"][arm]
        end = held(b.placement_snapshot())
        end_gap = reset_envelope(*geometry, held_body=key)
        # Post-action diagnostic only. These assumed allowances cannot authorize motion.
        margins = []
        for state in (before, after):
            margins.append(lift_margin(
                float(state["ee_pos"][2] - grip_start["ee_pos"][2]), audit_bounds["reset_top_m"],
                .12 if env == "t701" else .40,
                _rotation_deg(state["ee_quat_wxyz"], grip_start["ee_quat_wxyz"]),
                .010, .005, .003, .005))
        print("SCREEN", json.dumps(dict(env=env, case=case,
              margin_mm=round(1000*min(margins), 3),
              gap_mm=round(1000*min(start_gap["vertical_gap_m"], end_gap["vertical_gap_m"]), 3))))
        displacement = difference(after["ee_pos"], before["ee_pos"])
        error = 1000 * math.dist(displacement, delta)
        angle = _rotation_deg(before["ee_quat_wxyz"], after["ee_quat_wxyz"])
        slip = 1000 * math.dist(difference(end[key], payload[key]), displacement) if key in end else None
        sensors = set(out["contacts"]) == contacts and not set(out["during"]) - contacts
        row = dict(env=env, case=case, error_mm=round(error, 3), angle_deg=round(angle, 3),
                   slip_mm=round(slip, 3) if slip is not None else None, contact_ok=sensors)
        (tmp_path / "loaded.json").write_text(json.dumps(row))
        print("LOADED", json.dumps(row), flush=True)
        assert sensors and slip is not None and slip <= 10
        assert error <= 5 and angle <= 5
        assert not b._last_depth
    finally:
        b.close()
