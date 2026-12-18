"""read_depth + briefing (v1.1, D-019/D-020): validation, budget, payload."""

from __future__ import annotations

import pytest

from recording.artifacts import RecordingSink
from recording.events import EventEmitter
from session.session import Budgets, Session

pytestmark = pytest.mark.unit


def _session(bundle, tmp_path, depth_budget=40):
    emitter = EventEmitter()
    sink = RecordingSink(tmp_path / "out")
    emitter.subscribe(sink.on_event)
    return Session(
        backend=bundle.backend,
        budgets=Budgets(
            model_actions=int(bundle.budgets["model_actions"]),
            native_steps=int(bundle.budgets["native_steps"]),
            wall_seconds=float(bundle.budgets["wall_seconds"]),
            depth_queries=depth_budget,
        ),
        emitter=emitter,
        sink=sink,
        briefing=bundle.briefing,
    )


def test_handshake_includes_briefing_and_depth(session):
    h = session.handshake_payload()
    assert h["briefing"] and "robot" in h["briefing"]
    assert h["observation_profile"]["depth"] is True
    assert h["budgets"]["depth_queries"] == 40


def test_depth_requires_observe_first(session):
    out = session.read_depth("third_person", {"x0": 0, "y0": 0, "x1": 9, "y1": 9})
    assert out["outcome"] == "rejected" and out["reason"] == "observe_first"


def test_depth_unknown_camera(session):
    session.observe()
    out = session.read_depth("birdview", {"x0": 0, "y0": 0, "x1": 9, "y1": 9})
    assert out["outcome"] == "rejected" and out["reason"] == "unknown_camera"


def test_depth_region_validation(session):
    session.observe()
    bad = [
        {"x0": -1, "y0": 0, "x1": 5, "y1": 5},           # outside image
        {"x0": 0, "y0": 0, "x1": 200, "y1": 5},          # outside image
        {"x0": 0, "y0": 0, "x1": 32, "y1": 32},          # too large (33x33 > 32x32 cap)
        {"x0": 5, "y0": 5, "x1": 2, "y1": 8},            # inverted corners
        {"x0": 0, "y0": 0, "x1": 5},                     # missing field
    ]
    for region in bad:
        out = session.read_depth("third_person", region)
        assert out["outcome"] == "rejected", region
        assert out["reason"] in ("bad_region", "region_too_large")


def test_depth_payload_and_3d_roundtrip(session, bundle):
    session.observe()
    # query the cube region: find its pixel via the mock's own projection
    st = bundle.backend.state
    cam = next(c for c in bundle.observation_profile.cameras if c.name == "third_person")
    u = int(round((st.cube_pos[0] + 0.6) / 1.2 * (cam.width - 1)))
    v = int(round((0.6 - st.cube_pos[1]) / 1.2 * (cam.height - 1)))
    out = session.read_depth("third_person", {"x0": u - 3, "y0": v - 3, "x1": u + 3, "y1": v + 3})
    assert out["outcome"] == "completed"
    assert out["depth_stats"]["min_m"] >= 0.0
    # the cube top (z = cube_z + 0.05) must be in the returned center 3D
    cx, cy, cz = out["center_3d"]
    assert abs(cx - st.cube_pos[0]) < 0.02
    assert abs(cy - st.cube_pos[1]) < 0.02
    assert abs(cz - (st.cube_pos[2] + 0.05)) < 0.02
    assert 0 < len(out["points"]) <= 16
    assert "closest_3d" in out  # v1.2: uniform across backends
    # v1.4 (D-026): self-observation flag present and consistent
    assert out["center_on_robot"] is False
    assert out["center_geom"] in ("cube", "floor")
    assert out["closest_on_robot"] is False

    # v1.2 (D-021): EE-relative companion values anchored at the snapshot
    rel = out["rel"]
    assert rel["frame"] == "ee_snapshot" and rel["arm"] == "robot0"
    ee = [float(v) for v in session.last_observation.proprio["arms"]["robot0"]["ee_pos"]]
    assert rel["ee_at_snapshot"]["robot0"] == pytest.approx(ee, abs=1e-6)
    assert rel["center_3d_rel_ee"] == pytest.approx(
        [cx - ee[0], cy - ee[1], cz - ee[2]], abs=1e-6
    )
    assert rel["closest_3d_rel_ee"] == pytest.approx(
        [out["closest_3d"][i] - ee[i] for i in range(3)], abs=1e-6
    )


def test_depth_rel_tracks_snapshot_not_current(session, bundle):
    """v1.2 (D-021): the rel anchor is the EE at the SAVED observation.

    Acting after observe changes the live EE, but read_depth still answers
    from the saved snapshot — rel must stay anchored there (staleness is
    detectable via ee_at_snapshot).
    """
    session.observe()
    st = bundle.backend.state
    cam = next(c for c in bundle.observation_profile.cameras if c.name == "third_person")
    u = int(round((st.cube_pos[0] + 0.6) / 1.2 * (cam.width - 1)))
    v = int(round((0.6 - st.cube_pos[1]) / 1.2 * (cam.height - 1)))
    before = session.read_depth("third_person", {"x0": u - 3, "y0": v - 3, "x1": u + 3, "y1": v + 3})

    session.act({"arms": {"robot0": {"delta_pos": [0.05, 0.0, 0.0], "gripper": 0.0}}})
    session.observe()  # new snapshot, new EE
    after = session.read_depth("third_person", {"x0": u - 3, "y0": v - 3, "x1": u + 3, "y1": v + 3})

    ee_before = before["rel"]["ee_at_snapshot"]["robot0"]
    ee_after = after["rel"]["ee_at_snapshot"]["robot0"]
    assert ee_after[0] == pytest.approx(ee_before[0] + 0.05, abs=1e-6)
    # the same region's world point is unchanged; only the anchor moved
    assert after["center_3d"] == pytest.approx(before["center_3d"], abs=1e-6)
    assert after["rel"]["center_3d_rel_ee"][0] == pytest.approx(
        before["rel"]["center_3d_rel_ee"][0] - 0.05, abs=1e-6
    )


def test_depth_budget_exhaustion(bundle, tmp_path):
    s = _session(bundle, tmp_path, depth_budget=2)
    s.observe()
    region = {"x0": 0, "y0": 0, "x1": 9, "y1": 9}
    assert s.read_depth("third_person", region)["outcome"] == "completed"
    assert s.read_depth("third_person", region)["outcome"] == "completed"
    third = s.read_depth("third_person", region)
    assert third["outcome"] == "rejected"
    assert third["reason"] == "depth_query_budget_exhausted"
    assert s.depth_queries_used == 2  # rejected query consumed nothing extra


def test_depth_disabled_env(tmp_path):
    # an env without depth declared must reject depth queries at the session level
    from pathlib import Path

    from environments.registry import load_episode

    root = Path(__file__).resolve().parents[2] / "configs"
    bundle = load_episode("mock", "mock_pick_place", seed=0, config_root=root)
    object.__setattr__(bundle.backend.observation_profile, "depth", False)
    s = _session(bundle, tmp_path)
    s.observe()
    out = s.read_depth("third_person", {"x0": 0, "y0": 0, "x1": 9, "y1": 9})
    assert out["outcome"] == "rejected" and out["reason"] == "depth_not_available"
