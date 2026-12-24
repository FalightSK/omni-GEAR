"""M2 sensor component only. Synthetic landmarks test triangulation, not object recognition."""

import json
from pathlib import Path

import numpy as np
import pytest

from control.geometry import estimate

pytestmark = pytest.mark.unit
PROTOCOL = Path(__file__).resolve().parents[2] / "docs/evidence/rgb-m0/protocol.json"


def project(camera, point):
    """Independent projective fixture for the two fixed cameras."""
    right, up = np.array(camera["image_right_world"]), np.array(camera["image_up_world"])
    mat = np.stack((right, -up, np.cross(right, -up)))
    x, y, z = mat @ (point - camera["pos"])
    assert z > 0
    h = camera["height"]
    f = h * .5 / np.tan(np.deg2rad(camera["fovy_deg"]) / 2)
    return np.rint(np.array([camera["width"], h]) * .5 - .5 + f * np.array([x, y]) / z).astype(int)


@pytest.mark.parametrize("task,center", [
    ("libero_goal/8", [0., 0., .97]),
    ("libero_object/1", [0., 0., .08]),
    ("t701_sort_pads", [.26, 0., .06]),
])
def test_rgb_synthetic_landmarks(task, center):
    cameras = json.loads(PROTOCOL.read_bytes())["calibration"][task]
    rng = np.random.default_rng(148)
    landmarks = np.array(center) + rng.uniform(-1, 1, (10, 3)) * [.045, .09, .025]
    groups = {}
    for mode in ("nominal", "pixel", "calibration"):
        errors = []
        for xyz in landmarks:
            observations = []
            measured = {}
            for name, camera in cameras.items():
                pixel = project(camera, xyz)
                if mode == "pixel":
                    pixel += rng.integers(-1, 2, 2)
                view = dict(camera)
                if mode == "calibration":
                    shift = rng.normal(size=3)
                    view["pos"] = (camera["pos"] + .003 * shift / np.linalg.norm(shift)).tolist()
                measured[name] = view
                observations.append({"camera": name, "pixel": pixel.tolist()})
            sample = estimate(measured, observations)
            if sample["kind"] == "metric":
                errors.append(float(np.linalg.norm(sample["xyz"] - xyz)) * 1000)
        groups[mode] = {"accepted": len(errors), "within_20mm": sum(e <= 20 for e in errors),
                        "median_mm": round(float(np.median(errors)), 2) if errors else None,
                        "p95_mm": round(float(np.percentile(errors, 95)), 2) if errors else None}
    print(task, json.dumps(groups))
    assert groups["nominal"]["within_20mm"] == 10
    assert all(g["within_20mm"] >= 9 for g in groups.values())
