"""Depth geometry, validation and isolation tests."""
from types import SimpleNamespace

import numpy as np
import pytest

from control import depthpro

pytestmark = pytest.mark.unit


@pytest.fixture
def example(monkeypatch):
    camera = dict(width=64, height=64, pos=[0, 0, 1.8], fovy_deg=60,
                  image_right_world=[1, 0, 0], image_up_world=[0, 1, 0])
    obs = SimpleNamespace(frames={"wrist": np.zeros((64, 64, 3), dtype=np.uint8)},
                          proprio={"arms": {"a": {"ee_z_above_floor_m": .1, "ee_pos": [0, 0, .9]}}})
    depth = np.ones((64, 64))
    depth[18:23, 18:23] = .96
    monkeypatch.setattr(depthpro, "predict", lambda *_: depth)
    return (obs, {"wrist": camera}, "a", "wrist", [20, 20], [40, 40]), depth


def test_calibrated_gap_and_missing_scale(example):
    args, depth = example
    assert depthpro.sample_gap(*args)["gap_mm"] == [60., 60.]
    depth *= 4
    result = depthpro.sample_gap(*args)
    assert result["reason"] == "surface_depth_mismatch" and result["gap_mm"] is None


def test_bad_target_does_not_return_distance(example):
    args, depth = example
    depth[20, 20] = np.nan
    assert depthpro.sample_gap(*args)["kind"] == "unavailable"
    depth[18:21, 18:21] = .5
    assert depthpro.sample_gap(*args)["reason"] == "unstable_depth"


@pytest.mark.parametrize("point", [[1, 1], [20, 20], [80, 1], [30.5, 20], [True, 5], None])
def test_invalid_reference_skips_inference(example, monkeypatch, point):
    args, _ = example
    monkeypatch.setattr(depthpro, "predict", lambda *_: pytest.fail("invalid sample"))
    assert depthpro.sample_gap(*args[:-1], point)["kind"] == "unavailable"


def test_shadow_only_reads_selected_recorded_views(tmp_path, monkeypatch):
    from PIL import Image

    frames = tmp_path / "bench/leg_01/observations"
    frames.mkdir(parents=True)
    (tmp_path / "bench/bench_summary.json").write_text("{}")
    for camera in ("robot1_eye_in_hand", "agentview"):
        Image.new("RGB", (8, 8)).save(frames / f"step_000000_{camera}.png")
    before = [p.read_bytes() for p in sorted(frames.iterdir())]
    monkeypatch.setattr(depthpro, "infer", lambda rgb, focal: np.full(rgb.shape[:2], focal))
    cameras = {"robot1_eye_in_hand": dict(width=8, height=8, fovy_deg=90)}
    assert depthpro.shadow(tmp_path, cameras) == 1
    result, = (tmp_path / "shadow-replay").glob("*.npy")
    assert np.allclose(np.load(result), 4)
    assert [p.read_bytes() for p in sorted(frames.iterdir())] == before


def test_shadow_marks_infinite_samples_and_continues(tmp_path, monkeypatch):
    import json

    from PIL import Image

    frames = tmp_path / "bench/leg_01/observations"
    frames.mkdir(parents=True)
    (tmp_path / "bench/bench_summary.json").write_text("{}")
    for i in range(2):
        Image.new("RGB", (8, 8)).save(frames / f"step_{i:06}_birdview.png")
    depth = np.ones((8, 8))
    depth[1, 2] = np.inf
    monkeypatch.setattr(depthpro, "infer", lambda *_: depth)
    assert depthpro.shadow(tmp_path, {"birdview": dict(width=8, height=8, fovy_deg=90)}) == 2
    out = tmp_path / "shadow-replay"
    assert np.isnan(np.load(out / "step_000000_birdview.npy")[1, 2])
    assert all(json.loads(line)["invalid_pixels"] == 1
               for line in (out / "measurements.jsonl").read_text().splitlines())
